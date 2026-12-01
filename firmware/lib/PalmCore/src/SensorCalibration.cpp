#include "SensorCalibration.h"

#include <cmath>
#include <limits>

namespace palm {
namespace {
double invalidValue() { return std::numeric_limits<double>::quiet_NaN(); }
bool finite(double value) { return std::isfinite(value); }
}

SensorCalibration::SensorCalibration(const CalibrationConfig& config)
    : config_(config), valid_(false), slope_(invalidValue()),
      offset_(invalidValue()), residual_(invalidValue()),
      lastStatus_(CalibrationStatus::MissingReferences), rejectionCount_(0) {}

CalibrationStatus SensorCalibration::reject(CalibrationStatus status) {
    valid_ = false;
    slope_ = invalidValue();
    offset_ = invalidValue();
    residual_ = invalidValue();
    lastStatus_ = status;
    ++rejectionCount_;
    return status;
}

CalibrationStatus SensorCalibration::calibrate(const ReferencePoint* points,
                                               std::size_t count) {
    // Immediately disable the channel until this calibration is validated.
    valid_ = false;

    if (!finite(config_.rawMin) || !finite(config_.rawMax) ||
        !finite(config_.referenceMin) || !finite(config_.referenceMax) ||
        !finite(config_.maxResidual) || config_.rawMin >= config_.rawMax ||
        config_.referenceMin >= config_.referenceMax || config_.maxResidual < 0.0) {
        return reject(CalibrationStatus::InvalidConfiguration);
    }
    if (points == nullptr || count < 3) {
        return reject(CalibrationStatus::MissingReferences);
    }

    double meanRaw = 0.0;
    double meanRef = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        if (!finite(points[i].raw) || !finite(points[i].reference) ||
            points[i].raw < config_.rawMin || points[i].raw > config_.rawMax ||
            points[i].reference < config_.referenceMin ||
            points[i].reference > config_.referenceMax) {
            return reject(CalibrationStatus::ReferenceOutOfRange);
        }
        meanRaw += points[i].raw;
        meanRef += points[i].reference;
    }
    meanRaw /= static_cast<double>(count);
    meanRef /= static_cast<double>(count);

    double variance = 0.0;
    double covariance = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double deltaRaw = points[i].raw - meanRaw;
        variance += deltaRaw * deltaRaw;
        covariance += deltaRaw * (points[i].reference - meanRef);
    }
    if (!finite(variance) || variance < 1e-12) {
        return reject(CalibrationStatus::InconsistentReferences);
    }

    const double fittedSlope = covariance / variance;
    const double fittedOffset = meanRef - fittedSlope * meanRaw;
    if (!finite(fittedSlope) || !finite(fittedOffset) ||
        std::fabs(fittedSlope) < 1e-12) {
        return reject(CalibrationStatus::InconsistentReferences);
    }

    double maxError = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double error = std::fabs(fittedSlope * points[i].raw +
                                       fittedOffset - points[i].reference);
        if (!finite(error)) {
            return reject(CalibrationStatus::InconsistentReferences);
        }
        if (error > maxError) maxError = error;
    }
    if (maxError > config_.maxResidual) {
        return reject(CalibrationStatus::ExcessResidual);
    }

    slope_ = fittedSlope;
    offset_ = fittedOffset;
    residual_ = maxError;
    valid_ = true;
    lastStatus_ = CalibrationStatus::Valid;
    return lastStatus_;
}

Measurement SensorCalibration::convert(double raw,
                                       std::uint32_t timestampMs) const {
    Measurement result = {invalidValue(), timestampMs,
                          MeasurementQuality::NotCalibrated, config_.unit};
    if (!valid_) return result;
    if (!finite(raw)) {
        result.quality = MeasurementQuality::InvalidRaw;
        return result;
    }
    if (raw < config_.rawMin || raw > config_.rawMax) {
        result.quality = MeasurementQuality::RawOutOfRange;
        return result;
    }
    const double converted = slope_ * raw + offset_;
    if (!finite(converted) || converted < config_.referenceMin ||
        converted > config_.referenceMax) {
        result.quality = MeasurementQuality::RawOutOfRange;
        return result;
    }
    result.value = converted;
    result.quality = MeasurementQuality::Valid;
    return result;
}

const char* unitName(SensorUnit unit) {
    return unit == SensorUnit::Millimeters ? "mm" : "N";
}
const char* qualityName(MeasurementQuality quality) {
    switch (quality) {
        case MeasurementQuality::Valid: return "VALID";
        case MeasurementQuality::NotCalibrated: return "NOT_CALIBRATED";
        case MeasurementQuality::RawOutOfRange: return "OUT_OF_RANGE";
        case MeasurementQuality::InvalidRaw: return "INVALID_RAW";
    }
    return "UNKNOWN";
}
const char* calibrationStatusName(CalibrationStatus status) {
    switch (status) {
        case CalibrationStatus::Valid: return "VALID";
        case CalibrationStatus::MissingReferences: return "MISSING_REFERENCES";
        case CalibrationStatus::InvalidConfiguration: return "INVALID_CONFIGURATION";
        case CalibrationStatus::ReferenceOutOfRange: return "REFERENCE_OUT_OF_RANGE";
        case CalibrationStatus::InconsistentReferences: return "INCONSISTENT_REFERENCES";
        case CalibrationStatus::ExcessResidual: return "EXCESS_RESIDUAL";
    }
    return "UNKNOWN";
}
}  // namespace palm
