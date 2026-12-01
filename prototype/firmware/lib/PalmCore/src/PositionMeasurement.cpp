#include "PositionMeasurement.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace palm {
namespace {
double nanValue() { return std::numeric_limits<double>::quiet_NaN(); }
bool goodId(const char* id) { return id != nullptr && id[0] != '\0'; }
}

PositionSensorArray::PositionSensorArray(const PositionChannelConfig* configs,
                                         std::size_t count)
    : configs_(configs), count_(count) {}

bool PositionSensorArray::snapshot(const RawPositionSample* samples,
                                   std::size_t sampleCount,
                                   std::uint32_t nowMs,
                                   PositionReading* output,
                                   std::size_t outputCapacity) const {
    if (!configs_ || !count_ || !output || outputCapacity < count_ ||
        (sampleCount && !samples)) return false;

    for (std::size_t i = 0; i < count_; ++i) {
        const PositionChannelConfig& cfg = configs_[i];
        PositionReading& reading = output[i];
        reading = {cfg.channelId, nanValue(), SensorUnit::Millimeters, 0,
                   PositionQuality::Missing};

        if (!goodId(cfg.channelId) || !cfg.calibration || cfg.maxAgeMs == 0 ||
            cfg.maxAgeMs >= 0x80000000u ||
            cfg.calibration->unit() != SensorUnit::Millimeters) {
            reading.quality = PositionQuality::InvalidConfiguration;
            continue;
        }
        bool duplicateConfig = false;
        for (std::size_t j = 0; j < count_; ++j) {
            if (j != i && goodId(configs_[j].channelId) &&
                std::strcmp(cfg.channelId, configs_[j].channelId) == 0)
                duplicateConfig = true;
        }
        if (duplicateConfig) {
            reading.quality = PositionQuality::InvalidConfiguration;
            continue;
        }
        const RawPositionSample* source = nullptr;
        bool duplicated = false;
        for (std::size_t j = 0; j < sampleCount; ++j) {
            if (goodId(samples[j].channelId) &&
                std::strcmp(cfg.channelId, samples[j].channelId) == 0) {
                if (source) duplicated = true;
                else source = &samples[j];
            }
        }
        if (!source) continue;
        reading.timestampMs = source->timestampMs;
        if (duplicated) {
            reading.quality = PositionQuality::DuplicateSample;
            continue;
        }
        if (!source->connected) {
            reading.quality = PositionQuality::Disconnected;
            continue;
        }
        // Unsigned subtraction handles clock wrap, if readings are recent and
        // maxAgeMs < 2^31. Samples from the future are rejected as stale.
        if (static_cast<std::uint32_t>(nowMs - source->timestampMs) > cfg.maxAgeMs) {
            reading.quality = PositionQuality::Stale;
            continue;
        }
        if (!cfg.calibration->valid()) {
            reading.quality = PositionQuality::Uncalibrated;
            continue;
        }
        const Measurement converted = cfg.calibration->convert(source->raw,
                                                                source->timestampMs);
        switch (converted.quality) {
            case MeasurementQuality::Valid:
                reading.positionMm = converted.value;
                reading.quality = PositionQuality::Valid;
                break;
            case MeasurementQuality::RawOutOfRange:
                reading.quality = PositionQuality::OutOfRange;
                break;
            case MeasurementQuality::InvalidRaw:
                reading.quality = PositionQuality::InvalidRaw;
                break;
            case MeasurementQuality::NotCalibrated:
                reading.quality = PositionQuality::Uncalibrated;
                break;
        }
    }
    return true;
}

bool PositionSensorArray::requiredChannelsUsable(const PositionReading* readings,
                                                 std::size_t readingCount) const {
    if (!configs_ || !count_ || !readings || readingCount != count_) return false;
    for (std::size_t i = 0; i < count_; ++i) {
        if (!goodId(configs_[i].channelId) || !configs_[i].calibration ||
            configs_[i].maxAgeMs == 0 || configs_[i].maxAgeMs >= 0x80000000u)
            return false;
        if (configs_[i].requiredForMotion &&
            (configs_[i].calibration->unit() != SensorUnit::Millimeters ||
             !configs_[i].calibration->valid() || !readings[i].valid() ||
             !goodId(readings[i].channelId) ||
             std::strcmp(configs_[i].channelId, readings[i].channelId) != 0))
            return false;
    }
    return true;
}

bool checkPositionReferenceAccuracy(const PositionAccuracyPoint* points,
                                    std::size_t count, double toleranceMm,
                                    PositionAccuracyMetrics* result) {
    if (!result) return false;
    *result = {count, 0, nanValue(), nanValue(), 0.0, false};
    if (!points || !count || !std::isfinite(toleranceMm) || toleranceMm < 0)
        return false;
    double errorSquareSum = 0.0;
    double maxError = 0.0;
    bool allPass = true;
    for (std::size_t i = 0; i < count; ++i) {
        const PositionReading& reading = points[i].measured;
        if (!reading.valid() || reading.unit != SensorUnit::Millimeters ||
            !std::isfinite(reading.positionMm) ||
            !std::isfinite(points[i].referenceMm)) {
            allPass = false;
            continue;
        }
        ++result->validPoints;
        const double error = std::fabs(reading.positionMm - points[i].referenceMm);
        if (error > maxError) maxError = error;
        errorSquareSum += error * error;
        if (!std::isfinite(errorSquareSum) || error > toleranceMm) allPass = false;
    }
    result->validSampleFraction = static_cast<double>(result->validPoints) /
                                  static_cast<double>(count);
    if (!result->validPoints || !std::isfinite(errorSquareSum)) return false;
    result->maxAbsoluteErrorMm = maxError;
    result->rmsErrorMm = std::sqrt(errorSquareSum /
                                   static_cast<double>(result->validPoints));
    result->allWithinTolerance = allPass && result->validPoints == count;
    return result->allWithinTolerance;
}

PositionValidationMetrics::PositionValidationMetrics()
    : totalSamples(0), validSamples(0), validationCycles(0),
      lastUpdateIntervalMs(0), firstInvalidDetectedAtMs(0),
      hasInvalidDetection(false), hasPreviousCycle(false), previousCycleAtMs(0) {}

void PositionValidationMetrics::observe(const PositionReading* readings,
                                        std::size_t count,
                                        std::uint32_t validationTimeMs) {
    if (!readings && count) return;
    if (hasPreviousCycle) lastUpdateIntervalMs = validationTimeMs - previousCycleAtMs;
    previousCycleAtMs = validationTimeMs;
    hasPreviousCycle = true;
    ++validationCycles;
    for (std::size_t i = 0; i < count; ++i) {
        ++totalSamples;
        if (readings[i].valid()) ++validSamples;
        else if (!hasInvalidDetection) {
            hasInvalidDetection = true;
            firstInvalidDetectedAtMs = validationTimeMs;
        }
    }
}

double PositionValidationMetrics::validSampleFraction() const {
    return totalSamples ? static_cast<double>(validSamples) / totalSamples : 0.0;
}

const char* positionQualityName(PositionQuality quality) {
    switch (quality) {
        case PositionQuality::Valid: return "VALID";
        case PositionQuality::Missing: return "MISSING";
        case PositionQuality::Disconnected: return "DISCONNECTED";
        case PositionQuality::Stale: return "STALE";
        case PositionQuality::OutOfRange: return "OUT_OF_RANGE";
        case PositionQuality::InvalidRaw: return "INVALID_RAW";
        case PositionQuality::Uncalibrated: return "UNCALIBRATED";
        case PositionQuality::InvalidConfiguration: return "INVALID_CONFIGURATION";
        case PositionQuality::DuplicateSample: return "DUPLICATE_SAMPLE";
    }
    return "UNKNOWN";
}

} // namespace palm
