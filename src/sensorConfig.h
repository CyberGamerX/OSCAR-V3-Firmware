#pragma once

#include <Arduino.h>
#include <VL6180X.h>
#include <type_traits>
#include <limits>

#define MAX_AVERAGE_SAMPLES 16

struct SensorConfig
{
    uint8_t cePin;
    uint8_t address;

    uint16_t rangePeriodMs;
    uint8_t maxConvergenceMs;
    uint8_t readoutAveraging;

    uint8_t scaling;

    int8_t hardwareOffset;
    float softwareOffset;

    uint16_t samplesPerAverage;
    float exponentialAlpha;

    float minSignalMcps;

    // -1 = preserve default register value
    int16_t maxAmbientMultiplier;
    int32_t earlyConvergenceThreshold;
    int32_t rangeIgnoreThreshold;
    int16_t rangeIgnoreHeight;
    int32_t crosstalkRate;
    int16_t crosstalkHeight;
    int16_t vhvRepeatRate;

    bool rejectInvalidStatus;
};

template <typename T>
bool writeSensorRegister(VL6180X &sensor, uint16_t reg, int64_t value)
{
    // Only allow integer register types of supported sizes.
    static_assert(std::is_integral<T>::value && (sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4), "Unsupported register data type");

    // Validate the value before converting it to the
    // destination type. This prevents overflow or truncation.
    if (value < (std::numeric_limits<T>::min)() || value > (std::numeric_limits<T>::max)())
    {
        Serial.print("# Invalid value for register 0x");
        Serial.println(reg, HEX);

        return false;
    }

    // Select the correct register-writing function
    // based on the size of the requested data type.
    switch (sizeof(T))
    {
        case 1:
            sensor.writeReg(reg, static_cast<uint8_t>(value));
            break;

        case 2:
            sensor.writeReg16Bit(reg, static_cast<uint16_t>(value));
            break;

        case 4:
            sensor.writeReg32Bit(reg, static_cast<uint32_t>(value));
            break;
    }

    return sensor.last_status == 0;
}

struct SensorState
{
    uint16_t rawDistance = 0;

    float signalMcps = 0.0f;

    uint8_t status = 0;

    uint64_t timestampUs = 0;
    uint64_t lastOutputUs = 0;

    bool fresh = false;

    // Diagnostic counters
    uint32_t polls = 0;
    uint32_t measurements = 0;
    uint32_t valid = 0;
    uint32_t statusErrors = 0;
    uint32_t signalErrors = 0;

    // --------------------------------------------------------
    // Software filtering
    // --------------------------------------------------------

    float movingAverage = 0.0f;
    float exponentialAverage = 0.0f;

    // Simple moving average circular buffer.
    float averageBuffer[MAX_AVERAGE_SAMPLES] = {};
    float averageSum = 0.0f;

    uint16_t averageIndex = 0;
    uint16_t averageCount = 0;
    uint16_t averageWindow = 0;

    // EMA initialization.
    bool emaInitialized = false;

    // --------------------------------------------------------
    // Zero calibration
    // --------------------------------------------------------

    // Reference distance determined during zero calibration (mm).
    float zeroOffset = 0.0f;

    // Calibration accumulator.
    double zeroSum = 0.0;
    uint16_t zeroCount = 0;

    // True while collecting zero calibration measurements.
    bool zeroInProgress = false;
};