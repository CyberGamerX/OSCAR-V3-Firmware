#include <Arduino.h>
#include <Wire.h>
#include <VL6180X.h>
#include <sensorConfig.h>
#include <SerialCommunication.h>
#include <esp_timer.h>
#include <math.h>
#include <stdlib.h>

constexpr uint8_t SENSOR1_ENABLE_PORT = D2;
constexpr uint8_t SENSOR2_ENABLE_PORT = D3;

constexpr uint8_t DEFAULT_ADDRESS = 0x29;
constexpr uint8_t SENSOR1_ADDRESS = 0x30;
constexpr uint8_t SENSOR2_ADDRESS = 0x31;

constexpr uint32_t I2C_FREQUENCY = 400000;

constexpr uint32_t SERIAL_BAUD = 115200;

constexpr uint32_t POLL_INTERVAL_US = 2000;

// Startup Timing Sequence
constexpr uint16_t SERIAL_STARTUP_DELAY_MS = 1000;
constexpr uint16_t SENSOR_RESET_DELAY = 20;
constexpr uint16_t ENABLE_DELAY_MS = 20;

constexpr uint16_t SENSOR_TIMEOUT_MS = 100;

bool acquisitionRunning = false;
uint64_t acquisitionStartUs = 0;

constexpr uint16_t ZERO_SAMPLE_COUNT = 96;
constexpr uint32_t ZERO_TIMEOUT_MS = 3000;

// The OSCAR request must remain available until calibration finishes.
SerialCommunication::RequestContext zeroRequest;
uint32_t zeroStartedMs = 0;

const SensorConfig CONFIG1 =
{
    SENSOR1_ENABLE_PORT,
    SENSOR1_ADDRESS,

    10,         // Measurement period (ms)
    7,         // Max convergence time (ms)
    8,         // Internal averaging register

    1,          // Scaling

    122,         // Hardware offset
    0.0f,       // Software offset (mm)

    4,          // Samples per moving average
    0.5f,      // Exponential moving average alpha

    0.0f,       // Minimum return signal (Mcps)

    -1,         // Max ambient multiplier
    -1,         // Early convergence threshold
    -1,         // Range ignore threshold
    -1,         // Range ignore height
    -1,         // Crosstalk compensation rate
    -1,         // Crosstalk valid height
    -1,         // VHV repeat rate

    true        // Reject invalid measurement status
};

const SensorConfig CONFIG2 =
{
    SENSOR2_ENABLE_PORT,
    SENSOR2_ADDRESS,

    10,         // Measurement period (ms)
    3,         // Max convergence time (ms)
    16,         // Internal averaging register

    1,          // Scaling

    14,         // Hardware offset
    0.0f,       // Software offset (mm)

    16,          // Samples per moving average

    0.0f,       // Minimum return signal (Mcps)

    -1,         // Max ambient multiplier
    -1,         // Early convergence threshold
    -1,         // Range ignore threshold
    -1,         // Range ignore height
    -1,         // Crosstalk compensation rate
    -1,         // Crosstalk valid height
    -1,         // VHV repeat rate

    true        // Reject invalid measurement status
};

VL6180X sensor1;
VL6180X sensor2;

SensorState s1;
SensorState s2;

SerialCommunication communication(Serial);

// Output Enables
constexpr bool OUTPUT_SIGNAL_STRENGTH = false;

// --------------------------------------------------------
// Motor Configuration
// --------------------------------------------------------

constexpr uint8_t MOTOR_PWM_FORWARD_PIN = D9;
constexpr uint8_t MOTOR_PWM_REVERSE_PIN = D10;
constexpr uint8_t MOTOR_ENABLE_PIN = D7;

constexpr uint32_t MOTOR_PWM_FREQUENCY = 500; // Hz
constexpr float MOTOR_MAX_DURATION = 60.0f;   // Seconds

// Temporary PWM limit for initial testing.
// 0.25 = 25% duty cycle; 1.0 = 100%.
constexpr float MOTOR_MAX_OUTPUT = 1.0f;

// --------------------------------------------------------
// Motor State
// --------------------------------------------------------

enum class MotorWaveform : uint8_t
{
    None,
    Step,
    Sine  // Reserved for future implementation
};

struct MotorState
{
    MotorWaveform waveform = MotorWaveform::None;

    float amplitude = 0.0f;

    uint32_t startMs = 0;
    uint32_t durationMs = 0;

    int16_t appliedDuty = 0;
};

MotorState motor;

void disableSensor(const SensorConfig* sensor);
void enableSensor(const SensorConfig* sensor);
bool devicePresent(uint8_t address);
bool initializeSensor(VL6180X &sensor, const SensorConfig* config);
bool pollSensor(VL6180X &sensor, SensorState* state, const SensorConfig &config);

void StartAcquisition(SerialCommunication::RequestContext request, SerialCommunication::Arguments args);
void StopAcquisition(SerialCommunication::RequestContext request, SerialCommunication::Arguments args);
void ZeroSensor(SerialCommunication::RequestContext request, SerialCommunication::Arguments args);
void ProcessZeroSample(SensorState &state, float distance);
void StepInput(SerialCommunication::RequestContext request, SerialCommunication::Arguments args);
void StopMotor(SerialCommunication::RequestContext request, SerialCommunication::Arguments args);

void SetHardwareOffset(SerialCommunication::RequestContext request, SerialCommunication::Arguments args);

void InitializeMotor();
void SetMotorOutput(float amplitude);
void UpdateMotor();
bool ParseMotorFloat(const char* text, float& value);
float GetMotorAmplitude();


void setup() {
    InitializeMotor();

    Serial.begin(SERIAL_BAUD);
    delay(SERIAL_STARTUP_DELAY_MS);

    disableSensor(&CONFIG1);
    // disableSensor(&CONFIG2);
    delay(SENSOR_RESET_DELAY);

    Wire.begin();
    Wire.setClock(I2C_FREQUENCY);

    // --------------------------------------------------------
    // Sensor Initialization
    // --------------------------------------------------------
    if (!initializeSensor(sensor1, &CONFIG1))
    {
        Serial.println("# Sensor1 initialization failed"); // TODO Change

        while (true)
            delay(1000);
    }

//   if (!initializeSensor(sensor2, &CONFIG2))
//   {
//       Serial.println("# Sensor2 initialization failed");

//       while (true) delay(1000);
//   }

    sensor1.startRangeContinuous(CONFIG1.rangePeriodMs);
//   sensor2.startRangeContinuous(CONFIG2.rangePeriodMs);

    communication.sendDebug("Sensors Initialized");

    communication.registerFunction("StartAcquisition", StartAcquisition);
    communication.registerFunction("StopAcquisition", StopAcquisition);
    communication.registerFunction("SetHardwareOffset", SetHardwareOffset);
    communication.registerFunction("ZeroSensor", ZeroSensor);
    communication.registerFunction("StepInput", StepInput);
    communication.registerFunction("StopMotor", StopMotor);
}

uint32_t lastPoll = 0;
uint32_t lastReport = 0;
uint32_t lastCombinedOutput = 0;



void loop()
{
    communication.update();

    UpdateMotor();

    // Abort calibration if valid measurements stop arriving.
    if (s1.zeroInProgress &&
        millis() - zeroStartedMs >= ZERO_TIMEOUT_MS)
    {
        s1.zeroInProgress = false;

        communication.returnFailure(
            zeroRequest,
            "CalibrationTimeout"
        );
    }

    uint32_t now = micros();

    if (POLL_INTERVAL_US == 0 || now - lastPoll >= POLL_INTERVAL_US)
    {
        lastPoll = now;

        if (pollSensor(sensor1, &s1, CONFIG1))
        {
            // Distance after the existing software correction.
            float realDistance =
                (float)s1.rawDistance + CONFIG1.softwareOffset;

            // Collect calibration measurements if requested.
            ProcessZeroSample(s1, realDistance);

            if (acquisitionRunning)
            {
                uint64_t timestampUs =
                    s1.timestampUs - acquisitionStartUs;

                // Zeroed channels.
                float distance = realDistance - s1.zeroOffset;

                float movingAverage = s1.movingAverage - s1.zeroOffset;

                float exponentialAverage = s1.exponentialAverage - s1.zeroOffset;

                // Original corrected distance, unaffected by zero.
                //communication.addSample("Sensor1RealDistance", timestampUs, realDistance);
                communication.addSample("Sensor1Distance", timestampUs, distance);
                //communication.addSample("Sensor1MovingAverage", timestampUs, movingAverage);
                communication.addSample("Sensor1ExponentialAverage", timestampUs, exponentialAverage);

                communication.addSample("MotorAmplitude", timestampUs, GetMotorAmplitude() * 100);
            }
        }
    }

    communication.update();

    UpdateMotor();
}


void disableSensor(const SensorConfig* sensor)
{
    digitalWrite(sensor->cePin, LOW);
    pinMode(sensor->cePin, OUTPUT);
}

void enableSensor(const SensorConfig* sensor)
{
    // Release GPIO0/CE to the breakout pull-up.
    // Note: Pin cannot be set to high, this will cause an overvolt
    pinMode(sensor->cePin, INPUT);
    delay(ENABLE_DELAY_MS);
}

bool initializeSensor(VL6180X &sensor, const SensorConfig* config)
{
    enableSensor(config);

    if (!devicePresent(DEFAULT_ADDRESS))
    {
        Serial.println("# Sensor missing at 0x29"); // TODO Change
        return false;
    }

    sensor.setTimeout(SENSOR_TIMEOUT_MS);

    sensor.init();

    // Assign unique I2C address.
    sensor.setAddress(config->address);
    if (!devicePresent(config->address))
    {
        Serial.println("# Address assignment failed");
        return false;
    }

    sensor.configureDefault();

    sensor.setScaling(config->scaling);

    // --------------------------------------------------------
    // Timing
    // --------------------------------------------------------

    sensor.writeReg(VL6180X::SYSRANGE__MAX_CONVERGENCE_TIME, config->maxConvergenceMs);
    sensor.writeReg(VL6180X::READOUT__AVERAGING_SAMPLE_PERIOD, config->readoutAveraging);

    // --------------------------------------------------------
    // Hardware distance offset
    // --------------------------------------------------------

    sensor.writeReg(VL6180X::SYSRANGE__PART_TO_PART_RANGE_OFFSET, (uint8_t)config->hardwareOffset);

    // --------------------------------------------------------
    // Optional signal rejection settings
    // --------------------------------------------------------

    writeSensorRegister<uint8_t>(sensor, VL6180X::SYSRANGE__MAX_AMBIENT_LEVEL_MULT, config->maxAmbientMultiplier);
    writeSensorRegister<uint16_t>(sensor, VL6180X::SYSRANGE__EARLY_CONVERGENCE_ESTIMATE, config->earlyConvergenceThreshold);
    writeSensorRegister<uint16_t>(sensor, VL6180X::SYSRANGE__RANGE_IGNORE_THRESHOLD, config->rangeIgnoreThreshold);
    writeSensorRegister<uint8_t>(sensor, VL6180X::SYSRANGE__RANGE_IGNORE_VALID_HEIGHT, config->rangeIgnoreHeight);

    // --------------------------------------------------------
    // Crosstalk compensation
    // --------------------------------------------------------

    writeSensorRegister<uint16_t>(sensor, VL6180X::SYSRANGE__CROSSTALK_COMPENSATION_RATE, config->crosstalkRate);
    writeSensorRegister<uint8_t>(sensor, VL6180X::SYSRANGE__CROSSTALK_VALID_HEIGHT, config->crosstalkHeight);

    // --------------------------------------------------------
    // Temperature recalibration
    // --------------------------------------------------------

    writeSensorRegister<uint8_t>(sensor, VL6180X::SYSRANGE__VHV_REPEAT_RATE, config->vhvRepeatRate);

    // --------------------------------------------------------
    // Data-ready interrupt configuration
    // --------------------------------------------------------

    sensor.writeReg(VL6180X::SYSTEM__INTERRUPT_CONFIG_GPIO, 0x04);
    sensor.writeReg(VL6180X::SYSTEM__INTERRUPT_CLEAR, 0x07);

    // --------------------------------------------------------
    // Verify hardware offset
    // --------------------------------------------------------

    int8_t actualOffset = (int8_t)sensor.readReg(VL6180X::SYSRANGE__PART_TO_PART_RANGE_OFFSET);

    return actualOffset == config->hardwareOffset;
}

bool devicePresent(uint8_t address)
{
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

bool pollSensor(VL6180X &sensor, SensorState* state, const SensorConfig &config)
{
    state->polls++;

    uint8_t irq = sensor.readReg(VL6180X::RESULT__INTERRUPT_STATUS_GPIO);

    // Return immediately if no new measurement exists.
    if ((irq & 0x07) != 0x04) return false;

    uint64_t timestamp = esp_timer_get_time();

    state->measurements++;

    // --------------------------------------------------------
    // Read measurement
    // --------------------------------------------------------

    state->status = sensor.readRangeStatus();

    state->rawDistance = sensor.readReg(VL6180X::RESULT__RANGE_VAL) * sensor.getScaling();

    if (OUTPUT_SIGNAL_STRENGTH || config.minSignalMcps > 0.0f)
    {
        uint16_t rawSignal = sensor.readReg16Bit(VL6180X::RESULT__RANGE_RETURN_RATE);

        state->signalMcps = rawSignal / 128.0f;
    }

    // Acknowledge the completed measurement.

    sensor.writeReg(VL6180X::SYSTEM__INTERRUPT_CLEAR, 0x01);

    // --------------------------------------------------------
    // Reject invalid measurements
    // --------------------------------------------------------

    state->fresh = false;

    // Reject invalid measurements before they reach either filter.
    if (config.rejectInvalidStatus && (state->status != VL6180X_ERROR_NONE || state->rawDistance == 255U * sensor.getScaling()))
    {
        state->statusErrors++;
        return false;
    }

    if (config.minSignalMcps > 0.0f && state->signalMcps < config.minSignalMcps)
    {
        state->signalErrors++;
        return false;
    }

    // --------------------------------------------------------
    // Apply software offset
    // --------------------------------------------------------

    float distance = (float)state->rawDistance + config.softwareOffset;

    // --------------------------------------------------------
    // Simple Moving Average (SMA)
    // --------------------------------------------------------

    uint16_t window = constrain(config.samplesPerAverage, 1, MAX_AVERAGE_SAMPLES);

    // Reset the SMA if the configured window size changes.
    if (state->averageWindow != window)
    {
        state->averageWindow = window;
        state->averageCount = 0;
        state->averageIndex = 0;
        state->averageSum = 0.0f;
    }

    // Add samples until the buffer is full.
    if (state->averageCount < window)
    {
        state->averageSum += distance;
        state->averageCount++;
    }
    else
    {
        // Remove the oldest sample before adding the new one.
        state->averageSum += distance - state->averageBuffer[state->averageIndex];
    }

    // Store new sample and advance the circular buffer.
    state->averageBuffer[state->averageIndex] = distance;
    state->averageIndex = (state->averageIndex + 1) % window;

    state->movingAverage = state->averageSum / state->averageCount;

    // --------------------------------------------------------
    // Exponential Moving Average (EMA)
    // --------------------------------------------------------

    float alpha = constrain(config.exponentialAlpha, 0.0f, 1.0f);

    // Initialize EMA from the first valid measurement.
    if (!state->emaInitialized)
    {
        state->exponentialAverage = distance;
        state->emaInitialized = true;
    }
    else
    {
        state->exponentialAverage += alpha * (distance - state->exponentialAverage);
    }

    // --------------------------------------------------------
    // Update sensor state
    // --------------------------------------------------------

    state->lastOutputUs = state->timestampUs == 0 ? 0 : timestamp - state->timestampUs;
    state->timestampUs = timestamp;
    state->valid++;
    state->fresh = true;

    return true;
}

void StartAcquisition(SerialCommunication::RequestContext request, SerialCommunication::Arguments args)
{
    // This command should not receive any arguments.
    if (args.count != 0)
    {
        communication.returnFailure(request, "InvalidArguments");
        return;
    }

    // Prevent starting an acquisition that is already running.
    if (acquisitionRunning)
    {
        communication.returnFailure(request, "AlreadyRunning");
        return;
    }

    // Establish the start of the recording.
    // This allows the graph to start at t = 0.
    acquisitionStartUs = esp_timer_get_time();

    acquisitionRunning = true;

    // Tell Unity that acquisition was started successfully.
    communication.returnSuccess(request);
}

void StopAcquisition(SerialCommunication::RequestContext request, SerialCommunication::Arguments args)
{
    if (args.count != 0)
    {
        communication.returnFailure(request, "InvalidArguments");
        return;
    }

    if (!acquisitionRunning)
    {
        communication.returnFailure(request, "NotRunning");
        return;
    }

    if (s1.zeroInProgress)
    {
        s1.zeroInProgress = false;

        communication.returnFailure(
            zeroRequest,
            "CalibrationCancelled"
        );
    }

    // Stop transmitting new measurements.
    acquisitionRunning = false;

    // Send any samples remaining in the current packet.
    if (!communication.flushSamples())
    {
        communication.sendDebug("Final data flush failed", "Warning");
    }

    // The recording has stopped, even if the final data flush failed.
    communication.returnSuccess(request);
}

void ZeroSensor(SerialCommunication::RequestContext request, SerialCommunication::Arguments args)
{
    if (args.count != 0)
    {
        communication.returnFailure(request, "InvalidArguments");
        return;
    }

    if (!acquisitionRunning)
    {
        communication.returnFailure(request, "NotRunning");
        return;
    }

    if (s1.zeroInProgress)
    {
        communication.returnFailure(request, "CalibrationBusy");
        return;
    }

    // Initialize calibration state for sensor 1.
    s1.zeroSum = 0.0;
    s1.zeroCount = 0;
    s1.zeroInProgress = true;

    // Store the pending request and calibration start time.
    zeroRequest = request;
    zeroStartedMs = millis();
}

void SetHardwareOffset(SerialCommunication::RequestContext request, SerialCommunication::Arguments args)
{
    if (args.count != 2) { communication.returnFailure(request, "InvalidArguments"); return; }

    char* sensorEnd;
    char* offsetEnd;

    long sensorNumber = strtol(args[0], &sensorEnd, 10);
    long offset = strtol(args[1], &offsetEnd, 10);

    if (sensorEnd == args[0] || *sensorEnd != '\0' || offsetEnd == args[1] || *offsetEnd != '\0') { communication.returnFailure(request, "InvalidArguments"); return; }

    if (sensorNumber != 1 && sensorNumber != 2) { communication.returnFailure(request, "InvalidSensor"); return; }
    if (offset < -128 || offset > 127) { communication.returnFailure(request, "OffsetOutOfRange"); return; }

    VL6180X& sensor = sensorNumber == 1 ? sensor1 : sensor2;
    const SensorConfig& config = sensorNumber == 1 ? CONFIG1 : CONFIG2;

    if (!devicePresent(config.address)) { communication.returnFailure(request, "SensorUnavailable"); return; }

    // Write the hardware offset.
    sensor.writeReg(VL6180X::SYSRANGE__PART_TO_PART_RANGE_OFFSET, (uint8_t)(int8_t)offset);

    if (sensor.last_status != 0) { communication.returnFailure(request, "OffsetWriteFailed"); return; }

    // Verify the hardware offset.
    int8_t actualOffset = (int8_t)sensor.readReg(VL6180X::SYSRANGE__PART_TO_PART_RANGE_OFFSET);

    if (sensor.last_status != 0 || actualOffset != offset) { communication.returnFailure(request, "OffsetVerificationFailed"); return; }

    communication.returnSuccess(request, (int)actualOffset);
}


void ProcessZeroSample(SensorState &state, float distance)
{
    if (!state.zeroInProgress)
        return;

    // Accumulate valid distance measurements.
    state.zeroSum += distance;
    state.zeroCount++;

    if (state.zeroCount < ZERO_SAMPLE_COUNT)
        return;

    // Calculate the reference distance from the sample average.
    state.zeroOffset =
        (float)(state.zeroSum / state.zeroCount);

    state.zeroInProgress = false;

    // Report the calculated zero reference to Unity.
    communication.returnSuccess(
        zeroRequest,
        state.zeroOffset
    );
}

void InitializeMotor()
{
    // Keep the motor driver disabled.
    digitalWrite(MOTOR_ENABLE_PIN, LOW);
    pinMode(MOTOR_ENABLE_PIN, OUTPUT);

    pinMode(MOTOR_PWM_FORWARD_PIN, OUTPUT);
    pinMode(MOTOR_PWM_REVERSE_PIN, OUTPUT);

    analogWrite(MOTOR_PWM_FORWARD_PIN, 0);
    analogWrite(MOTOR_PWM_REVERSE_PIN, 0);

    // Configure ESP32 PWM frequency.
    analogWriteFrequency(MOTOR_PWM_FORWARD_PIN, MOTOR_PWM_FREQUENCY);
    analogWriteFrequency(MOTOR_PWM_REVERSE_PIN, MOTOR_PWM_FREQUENCY);

    // ENABLE MOTOR DRIVER ONLY AFTER VERIFYING PWM AND
    // CONFIRMING THE DRIVER HAS AN ACTIVE-HIGH ENABLE.
    digitalWrite(MOTOR_ENABLE_PIN, HIGH);
}

// --------------------------------------------------------
// Motor Output
// --------------------------------------------------------

void SetMotorOutput(float amplitude)
{
    amplitude = constrain(amplitude, -MOTOR_MAX_OUTPUT, MOTOR_MAX_OUTPUT);

    // Convert normalized amplitude to signed 8-bit PWM.
    int16_t duty = (int16_t)roundf(amplitude * 255.0f);

    // Do not rewrite PWM registers unnecessarily.
    if (duty == motor.appliedDuty) return;

    if (duty > 0)
    {
        // Disable reverse before enabling forward.
        analogWrite(MOTOR_PWM_REVERSE_PIN, 0);
        analogWrite(MOTOR_PWM_FORWARD_PIN, duty);
    }
    else if (duty < 0)
    {
        // Disable forward before enabling reverse.
        analogWrite(MOTOR_PWM_FORWARD_PIN, 0);
        analogWrite(MOTOR_PWM_REVERSE_PIN, -duty);
    }
    else
    {
        analogWrite(MOTOR_PWM_FORWARD_PIN, 0);
        analogWrite(MOTOR_PWM_REVERSE_PIN, 0);
    }

    motor.appliedDuty = duty;
}

// --------------------------------------------------------
// Motor Waveform Update (Non-blocking)
// --------------------------------------------------------

void UpdateMotor()
{
    uint32_t now = millis();
    float output = 0.0f;

    switch (motor.waveform)
    {
        case MotorWaveform::Step:
        {
            uint32_t elapsed = now - motor.startMs;

            if (elapsed >= motor.durationMs)
                motor.waveform = MotorWaveform::None;
            else
                output = motor.amplitude;

            break;
        }

        case MotorWaveform::Sine:
        {
            // Future sine waveform calculation goes here.
            break;
        }

        case MotorWaveform::None:
        default:
            break;
    }

    SetMotorOutput(output);
}

// --------------------------------------------------------
// Argument Parsing
// --------------------------------------------------------

bool ParseMotorFloat(const char* text, float& value)
{
    if (!text || !*text) return false;

    char* end = nullptr;
    value = strtof(text, &end);

    return end != text && *end == '\0' && isfinite(value);
}

// --------------------------------------------------------
// OSCAR Serial Functions
// --------------------------------------------------------

void StepInput(SerialCommunication::RequestContext request,
               SerialCommunication::Arguments args)
{
    if (args.count != 2)
    {
        communication.returnFailure(request, "InvalidArguments");
        return;
    }

    float amplitude;
    float duration;

    if (!ParseMotorFloat(args[0], amplitude) ||
        !ParseMotorFloat(args[1], duration))
    {
        communication.returnFailure(request, "InvalidArguments");
        return;
    }

    if (amplitude < -1.0f || amplitude > 1.0f)
    {
        communication.returnFailure(request, "AmplitudeOutOfRange");
        return;
    }

    if (duration < 0.001f || duration > MOTOR_MAX_DURATION)
    {
        communication.returnFailure(request, "DurationOutOfRange");
        return;
    }

    if (motor.waveform != MotorWaveform::None)
    {
        communication.returnFailure(request, "MotorBusy");
        return;
    }

    motor.amplitude = amplitude;
    motor.durationMs = (uint32_t)(duration * 1000.0f);
    motor.startMs = millis();

    motor.waveform = MotorWaveform::Step;

    // Acknowledge immediately, not after completion.
    communication.returnSuccess(request);
}

void StopMotor(SerialCommunication::RequestContext request,
               SerialCommunication::Arguments args)
{
    if (args.count != 0)
    {
        communication.returnFailure(request, "InvalidArguments");
        return;
    }

    motor.waveform = MotorWaveform::None;
    motor.amplitude = 0.0f;

    SetMotorOutput(0.0f);

    communication.returnSuccess(request);
}

float GetMotorAmplitude()
{
    return (float)motor.appliedDuty / 255.0f;
}