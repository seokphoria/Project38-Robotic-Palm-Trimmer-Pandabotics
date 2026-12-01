#ifndef PALM_POSITION_MEASUREMENT_H
#define PALM_POSITION_MEASUREMENT_H

#include "SensorCalibration.h"
#include <cstddef>
#include <cstdint>

namespace palm {

// This module validates observations. It never commands an actuator.
// Every timestamp is from the same monotonic millisecond clock.
enum class PositionQuality {
    Valid,
    Missing,
    Disconnected,
    Stale,
    OutOfRange,
    InvalidRaw,
    Uncalibrated,
    InvalidConfiguration,
    DuplicateSample
};

struct PositionChannelConfig {
    const char* channelId;             // Stable identifier; must outlive this object.
    const SensorCalibration* calibration; // Not owned; must outlive this object.
    std::uint32_t maxAgeMs;             // T_sensor; positive and less than 2^31 ms.
    bool requiredForMotion;
};

struct RawPositionSample {
    const char* channelId;
    double raw;
    std::uint32_t timestampMs;
    bool connected;
};

struct PositionReading {
    const char* channelId;
    double positionMm;  // NaN if invalid; an invalid sample is never a valid zero.
    SensorUnit unit;
    std::uint32_t timestampMs;
    PositionQuality quality;

    bool valid() const { return quality == PositionQuality::Valid; }
};

class PositionSensorArray {
public:
    // Configs and their calibrations must remain alive for lifetime of this array.
    PositionSensorArray(const PositionChannelConfig* configs, std::size_t count);
    std::size_t channelCount() const { return count_; }

    // Writes one reading per configured channel, in config order, even when invalid.
    // Returns false only if output buffer/configuration is unusable.
    // Input samples must come from the same timestamp clock as nowMs.
    bool snapshot(const RawPositionSample* samples, std::size_t sampleCount,
                  std::uint32_t nowMs, PositionReading* output,
                  std::size_t outputCapacity) const;

    // Software permission only; hardware safety supervision still required.
    bool requiredChannelsUsable(const PositionReading* readings,
                                std::size_t readingCount) const;

private:
    const PositionChannelConfig* configs_;
    std::size_t count_;
};

struct PositionAccuracyPoint {
    PositionReading measured;
    double referenceMm;
};

struct PositionAccuracyMetrics {
    std::size_t testPoints;
    std::size_t validPoints;
    double maxAbsoluteErrorMm;
    double rmsErrorMm;
    double validSampleFraction;
    bool allWithinTolerance;
};

// E_position is an absolute max-error tolerance. All specified points must
// be valid and within tolerance. Invalid measurements fail acceptance.
bool checkPositionReferenceAccuracy(const PositionAccuracyPoint* points,
                                    std::size_t count, double toleranceMm,
                                    PositionAccuracyMetrics* result);

struct PositionValidationMetrics {
    std::uint32_t totalSamples;
    std::uint32_t validSamples;
    std::uint32_t validationCycles;
    std::uint32_t lastUpdateIntervalMs; // Between validation cycles (not sensor hardware samples).
    std::uint32_t firstInvalidDetectedAtMs;
    bool hasInvalidDetection;
    bool hasPreviousCycle;
    std::uint32_t previousCycleAtMs;

    PositionValidationMetrics();
    void observe(const PositionReading* readings, std::size_t count,
                 std::uint32_t validationTimeMs);
    double validSampleFraction() const;
};

const char* positionQualityName(PositionQuality quality);

} // namespace palm
#endif
