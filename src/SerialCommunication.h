#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <type_traits>

// OSCAR Serial Protocol V1. Call update() frequently from the Arduino loop.
// All public methods and callbacks run on that same thread. No dynamic allocation.
class SerialCommunication
{
public:
    static constexpr size_t MaxFrame = 512; // Includes '@' and '\n'.
    static constexpr uint8_t MaxSamples = 8;
    static constexpr uint8_t MaxArguments = 16;
    static constexpr uint32_t ReceiptTimeoutMs = 500;
    static constexpr uint32_t DefaultExecutionTimeoutMs = 5000;

    struct RequestContext { uint32_t id = 0; uint32_t token = 0; };
    struct Arguments
    {
        const char* const* values;
        uint8_t count;
        const char* operator[](size_t i) const { return i < count ? values[i] : nullptr; }
    };
    struct Response
    {
        uint32_t id;
        const char* status; // Received, Success, Failure
        Arguments args; // For Failure, args[0] is the error name.
    };
    using FunctionHandler = void (*)(RequestContext, Arguments);
    using ResponseHandler = void (*)(const Response&);
    using SampleHandler = void (*)(const char*, uint64_t, float);
    using DebugHandler = void (*)(const char*, const char*);

    explicit SerialCommunication(Stream& serial) : port(serial) {}

    uint32_t sendIntervalMs = 10;
    uint32_t droppedSamples = 0;
    uint32_t rejectedFrames = 0;
    uint32_t droppedControlFrames = 0;
    uint32_t missingDataPackets = 0;
    SampleHandler onSample = nullptr;
    DebugHandler onDebug = nullptr;

    // Names must remain alive for the life of the registration (use string literals).
    bool registerFunction(const char* name, FunctionHandler handler)
    {
        if (!validName(name) || !handler || strcmp(name, "Hello") == 0) return false;
        for (uint8_t i = 0; i < handlerCount; ++i) if (strcmp(handlers[i].name, name) == 0) { handlers[i].fn = handler; return true; }
        if (handlerCount == MaxHandlers) return false;
        handlers[handlerCount++] = {name, handler};
        return true;
    }

    // A sample keeps its original acquisition timestamp, not its transmission time.
    bool addSample(const char* channel, uint64_t timestampUs, float value)
    {
        if (!validName(channel) || !isfinite(value)) { ++droppedSamples; return false; }
        Frame record;
        field(record, ';', channel);
        field(record, ',', timestampUs);
        field(record, ',', value);
        if (!record.ok) { ++droppedSamples; return false; }
        if (sampleCount && batch.len + record.len + 1 > MaxFrame) flushSamples();
        if (!sampleCount)
        {
            batch = Frame();
            batch.append("@D");
            field(batch, ',', nextSequence++);
            batchStarted = millis();
        }
        batch.append(record.bytes);
        ++sampleCount;
        if (sampleCount >= MaxSamples) return flushSamples();
        return true;
    }

    // Flush a partial batch, e.g. immediately before stopping acquisition.
    bool flushSamples()
    {
        if (!sampleCount) return true;
        bool ok = finish(batch) && data.push(batch);
        if (!ok) droppedSamples += sampleCount;
        sampleCount = 0;
        batch = Frame();
        return ok;
    }

    // A copied context can be retained by a calibration state machine.
    bool isRequestActive(RequestContext request) const
    {
        for (const auto& entry : incoming) if (entry.token && entry.id == request.id && entry.token == request.token) return true;
        return false;
    }

    template <typename... T> bool returnSuccess(RequestContext request, const T&... values)
    {
        if (!isRequestActive(request)) return false;
        if (!sendResponse(request.id, "Success", values...)) return false;
        release(request);
        return true;
    }

    template <typename... T> bool returnFailure(RequestContext request, const char* error, const T&... details)
    {
        if (!isRequestActive(request) || !validName(error)) return false;
        if (!sendResponse(request.id, "Failure", error, details...)) return false;
        release(request);
        return true;
    }

    // Optional reverse RPC: Arduino -> Unity. Returns 0 if the request could not be queued.
    // Callback may receive Received, then Success/Failure. Copy any args needed later.
    template <typename... T> uint32_t callFunction(const char* name, ResponseHandler callback, const T&... values)
    {
        return callFunctionWithTimeout(name, DefaultExecutionTimeoutMs, callback, values...);
    }

    template <typename... T> uint32_t callFunctionWithTimeout(const char* name, uint32_t executionTimeoutMs, ResponseHandler callback, const T&... values)
    {
        if (!validName(name) || !executionTimeoutMs || sizeof...(values) > MaxArguments) return 0;
        for (auto& entry : outgoing)
        {
            if (entry.id) continue;
            uint32_t id = nextId++;
            if (!id) id = nextId++;
            Frame frame;
            frame.append("@Q");
            field(frame, ',', id);
            field(frame, ',', name);
            fields(frame, values...);
            if (!queueControl(frame)) return 0;
            entry.id = id;
            entry.started = millis();
            entry.timeout = executionTimeoutMs;
            entry.received = false;
            entry.callback = callback;
            return id;
        }
        return 0;
    }

    // Debug packets go straight to Unity's Console, not into the measurement store.
    bool sendDebug(const char* message, const char* level = "Info")
    {
        if (!validName(level)) return false;
        Frame frame;
        frame.append("@L");
        field(frame, ',', level);
        field(frame, ',', message);
        return queueControl(frame);
    }

    void update()
    {
        // Bound work per iteration so an input flood cannot monopolize sensor polling.
        for (size_t i = 0; i < 1024 && port.available() > 0; ++i)
        {
            int c = port.read();
            if (c < 0) break;
            if (c == '@') { rxLen = 0; receiving = true; }
            if (!receiving) continue;
            if (c == '\n')
            {
                if (rxLen && rx[rxLen - 1] == '\r') --rxLen;
                rx[rxLen] = '\0';
                receiving = false;
                if (!parseFrame(rx)) ++rejectedFrames;
                continue;
            }
            if (rxLen >= MaxFrame - 1) { receiving = false; ++rejectedFrames; continue; }
            if (c == 0 || c > 127) { receiving = false; ++rejectedFrames; continue; }
            rx[rxLen++] = static_cast<char>(c);
        }

        uint32_t now = millis();
        for (auto& entry : outgoing)
        {
            if (!entry.id || now - entry.started < (entry.received ? entry.timeout : ReceiptTimeoutMs)) continue;
            Pending expired = entry;
            entry = Pending();
            const char* error[] = {expired.received ? "ExecutionTimeout" : "ReceiptTimeout"};
            if (expired.callback) expired.callback({expired.id, "Failure", {error, 1}});
        }
        if (sampleCount && now - batchStarted >= sendIntervalMs) flushSamples();

        // A control frame takes priority at the next frame boundary. Never interleave bytes.
        for (uint8_t i = 0; i < 8; ++i)
        {
            if (txOffset == tx.len)
            {
                txOffset = 0;
                if (!control.pop(tx) && !data.pop(tx)) { tx = Frame(); break; }
            }
            int available = port.availableForWrite();
            if (available <= 0) break;
            size_t count = tx.len - txOffset;
            if (count > static_cast<size_t>(available)) count = static_cast<size_t>(available);
            size_t sent = port.write(reinterpret_cast<const uint8_t*>(tx.bytes + txOffset), count);
            txOffset += sent;
            if (sent < count) break;
        }
    }

    // Strict helpers for application command handlers. Do not use atoi() for validation.
    static bool parseUnsigned(const char* text, uint64_t& value)
    {
        if (!text || !*text) return false;
        for (const char* p = text; *p; ++p) if (*p < '0' || *p > '9') return false;
        errno = 0;
        char* end;
        unsigned long long n = strtoull(text, &end, 10);
        if (errno || *end) return false;
        value = n;
        return true;
    }

    static bool parseInteger(const char* text, int64_t& value)
    {
        if (!text || !*text) return false;
        const char* start = text + (*text == '-' || *text == '+');
        if (!*start) return false;
        for (const char* p = start; *p; ++p) if (*p < '0' || *p > '9') return false;
        errno = 0;
        char* end;
        long long n = strtoll(text, &end, 10);
        if (errno || *end) return false;
        value = n;
        return true;
    }

    static bool parseFloat(const char* text, float& value)
    {
        if (!text || !*text) return false;
        for (const char* p = text; *p; ++p) if (!((*p >= '0' && *p <= '9') || *p == '+' || *p == '-' || *p == '.' || *p == 'e' || *p == 'E')) return false;
        char* end;
        float n = strtof(text, &end);
        if (end == text || *end || !isfinite(n)) return false;
        value = n;
        return true;
    }

private:
    static constexpr uint8_t MaxHandlers = 24;
    static constexpr uint8_t MaxPending = 16;
    struct Frame
    {
        char bytes[MaxFrame + 1] = {};
        size_t len = 0;
        bool ok = true;
        void put(char c) { if (len == MaxFrame) { ok = false; return; } bytes[len++] = c; bytes[len] = '\0'; }
        void append(const char* text) { if (!text) { ok = false; return; } while (*text && ok) put(*text++); }
    };

    template <uint8_t N> struct Queue
    {
        Frame items[N];
        uint8_t head = 0, count = 0;
        bool push(const Frame& frame) { if (count == N) return false; items[(head + count) % N] = frame; ++count; return true; }
        bool pop(Frame& frame) { if (!count) return false; frame = items[head]; head = (head + 1) % N; --count; return true; }
        void clear() { head = count = 0; }
    };

    struct Handler { const char* name; FunctionHandler fn; };
    struct Pending { uint32_t id = 0, started = 0, timeout = 0; bool received = false; ResponseHandler callback = nullptr; };
    
    Stream& port;
    Handler handlers[MaxHandlers] = {};
    uint8_t handlerCount = 0;
    RequestContext incoming[MaxPending];
    Pending outgoing[MaxPending];
    Queue<16> control;
    Queue<8> data;
    Frame batch, tx;
    size_t txOffset = 0, rxLen = 0;
    char rx[MaxFrame + 1] = {};
    bool receiving = false;
    uint8_t sampleCount = 0;
    uint32_t nextSequence = 0, nextId = 1, nextToken = 1, batchStarted = 0;
    uint32_t lastSequence = 0;
    bool haveSequence = false;

    static bool validName(const char* name)
    {
        if (!name || !*name || strlen(name) > 64) return false;
        for (const char* p = name; *p; ++p) if (!((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z') || (*p >= '0' && *p <= '9') || *p == '_' || *p == '.' || *p == '-')) return false;
        return true;
    }

    // ASCII wire format. Percent-encode reserved characters and UTF-8 bytes.
    static void encode(Frame& frame, const char* text)
    {
        if (!text) { frame.ok = false; return; }
        const char* hex = "0123456789ABCDEF";
        for (const unsigned char* p = reinterpret_cast<const unsigned char*>(text); *p && frame.ok; ++p)
        {
            if (*p < 32 || *p > 126 || *p == '%' || *p == '@' || *p == ',' || *p == ';') { frame.put('%'); frame.put(hex[*p >> 4]); frame.put(hex[*p & 15]); }
            else frame.put(static_cast<char>(*p));
        }
    }

    static int hexValue(char c)
    {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    }

    static bool decode(char* text)
    {
        char* out = text;
        for (char* p = text; *p; ++p)
        {
            if (*p == '%')
            {
                if (!p[1] || !p[2]) return false;
                int hi = hexValue(p[1]), lo = hexValue(p[2]);
                if (hi < 0 || lo < 0 || (hi == 0 && lo == 0)) return false;
                *out++ = static_cast<char>((hi << 4) | lo);
                p += 2;
            }
            else
            {
                unsigned char c = static_cast<unsigned char>(*p);
                if (c < 32 || c > 126 || c == ';' || c == '@') return false;
                *out++ = *p;
            }
        }
        *out = '\0';
        return true;
    }

    // Split before decoding; an escaped comma or semicolon belongs to a value.
    static int split(char* text, char delimiter, char** parts, size_t capacity)
    {
        size_t count = 0;
        for (char* p = text; ; )
        {
            if (count == capacity) return -1;
            parts[count++] = p;
            char* next = strchr(p, delimiter);
            if (!next) return static_cast<int>(count);
            *next = '\0';
            p = next + 1;
        }
    }

    static void field(Frame& frame, char separator, const char* value) { frame.put(separator); encode(frame, value); }
    static void field(Frame& frame, char separator, const String& value) { field(frame, separator, value.c_str()); }
    static void field(Frame& frame, char separator, bool value) { field(frame, separator, value ? "1" : "0"); }
    template <typename T> static typename std::enable_if<std::is_integral<T>::value && std::is_signed<T>::value>::type field(Frame& frame, char separator, T value)
    {
        char text[32];
        snprintf(text, sizeof(text), "%lld", static_cast<long long>(value));
        field(frame, separator, text);
    }
    template <typename T> static typename std::enable_if<std::is_integral<T>::value && std::is_unsigned<T>::value>::type field(Frame& frame, char separator, T value)
    {
        char text[32];
        snprintf(text, sizeof(text), "%llu", static_cast<unsigned long long>(value));
        field(frame, separator, text);
    }
    static void field(Frame& frame, char separator, double value)
    {
        if (!isfinite(value)) { frame.ok = false; return; }
        char text[32];
        snprintf(text, sizeof(text), "%.17g", value);
        field(frame, separator, text);
    }
    static void field(Frame& frame, char separator, float value)
    {
        if (!isfinite(value)) { frame.ok = false; return; }
        char text[32];
        snprintf(text, sizeof(text), "%.9g", static_cast<double>(value));
        field(frame, separator, text);
    }
    template <typename... T> static void fields(Frame& frame, const T&... values)
    {
        int unused[] = {0, (field(frame, ',', values), 0)...};
        (void)unused;
    }
    static bool finish(Frame& frame) { frame.put('\n'); return frame.ok; }
    bool queueControl(Frame& frame)
    {
        if (finish(frame) && control.push(frame)) return true;
        ++droppedControlFrames;
        return false;
    }
    template <typename... T> bool sendResponse(uint32_t id, const char* status, const T&... values)
    {
        if (sizeof...(values) > MaxArguments) return false;
        Frame frame;
        frame.append("@R");
        field(frame, ',', id);
        field(frame, ',', status);
        fields(frame, values...);
        return queueControl(frame);
    }
    void release(RequestContext request)
    {
        for (auto& entry : incoming) if (entry.id == request.id && entry.token == request.token) { entry = RequestContext(); return; }
    }

    bool parseFrame(char* text)
    {
        if (strlen(text) < 4 || text[0] != '@' || text[2] != ',') return false;
        char type = text[1];
        if (type == 'D')
        {
            char* records[MaxSamples + 1];
            int count = split(text + 3, ';', records, MaxSamples + 1);
            uint64_t sequence;
            if (count < 2 || !parseUnsigned(records[0], sequence) || sequence > UINT32_MAX) return false;
            // Validate every record before delivering any part of a packet.
            struct Sample { const char* name; uint64_t timestamp; float value; } samples[MaxSamples];
            for (int i = 1; i < count; ++i)
            {
                char* parts[3];
                if (split(records[i], ',', parts, 3) != 3 || !decode(parts[0]) || !validName(parts[0]) || !parseUnsigned(parts[1], samples[i - 1].timestamp) || !parseFloat(parts[2], samples[i - 1].value)) return false;
                samples[i - 1].name = parts[0];
            }
            uint32_t seq = static_cast<uint32_t>(sequence);
            uint32_t gap = seq - lastSequence - 1u;
            if (haveSequence && gap && gap < 0x80000000u) missingDataPackets += gap;
            lastSequence = seq;
            haveSequence = true;
            if (onSample) for (int i = 0; i < count - 1; ++i) onSample(samples[i].name, samples[i].timestamp, samples[i].value);
            return true;
        }

        char* parts[MaxArguments + 2];
        int count = split(text + 3, ',', parts, MaxArguments + 2);
        if (count < 2) return false;
        for (int i = 0; i < count; ++i) if (!decode(parts[i])) return false;
        if (type == 'L')
        {
            if (count != 2 || !validName(parts[0])) return false;
            if (onDebug) onDebug(parts[0], parts[1]);
            return true;
        }
        uint64_t parsedId;
        if (!parseUnsigned(parts[0], parsedId) || !parsedId || parsedId > UINT32_MAX || !validName(parts[1])) return false;
        uint32_t id = static_cast<uint32_t>(parsedId);
        Arguments args = {parts + 2, static_cast<uint8_t>(count - 2)};
        if (type == 'R')
        {
            bool receipt = strcmp(parts[1], "Received") == 0;
            bool success = strcmp(parts[1], "Success") == 0;
            bool failure = strcmp(parts[1], "Failure") == 0;
            if ((!receipt && !success && !failure) || (receipt && args.count) || (failure && (!args.count || !validName(args[0])))) return false;
            for (auto& entry : outgoing)
            {
                if (entry.id != id) continue;
                ResponseHandler callback = entry.callback;
                if (receipt) { if (entry.received) return true; entry.received = true; entry.started = millis(); }
                else entry = Pending();
                if (callback) callback({id, parts[1], args});
                return true;
            }
            return true; // Late response to an expired request.
        }
        if (type != 'Q') return false;
        if (strcmp(parts[1], "Hello") == 0)
        {
            if (args.count) { sendResponse(id, "Failure", "InvalidArgument"); return true; }
            // Hello establishes a new session: invalidate old return paths and queued samples.
            control.clear(); data.clear(); batch = Frame(); sampleCount = 0; nextSequence = 0; haveSequence = false;
            if (!txOffset) tx = Frame();
            for (auto& entry : incoming) entry = RequestContext();
            for (auto& entry : outgoing)
            {
                Pending old = entry;
                entry = Pending();
                const char* error[] = {"SessionReset"};
                if (old.id && old.callback) old.callback({old.id, "Failure", {error, 1}});
            }
            sendResponse(id, "Received");
            sendResponse(id, "Success", 1);
            return true;
        }
        for (const auto& entry : incoming) if (entry.token && entry.id == id) return true; // No duplicate execution while pending.
        FunctionHandler handler = nullptr;
        for (uint8_t i = 0; i < handlerCount; ++i) if (strcmp(handlers[i].name, parts[1]) == 0) { handler = handlers[i].fn; break; }
        if (!handler) { sendResponse(id, "Failure", "UnknownFunction"); return true; }
        for (auto& entry : incoming)
        {
            if (entry.token) continue;
            // Reserve space for the receipt and a possible immediate terminal response.
            if (control.count >= 15) { sendResponse(id, "Failure", "Busy"); return true; }
            if (!sendResponse(id, "Received")) return true;
            uint32_t token = nextToken++;
            if (!token) token = nextToken++;
            entry.id = id; entry.token = token;
            handler(entry, args);
            return true;
        }
        sendResponse(id, "Failure", "Busy");
        return true;
    }
};
