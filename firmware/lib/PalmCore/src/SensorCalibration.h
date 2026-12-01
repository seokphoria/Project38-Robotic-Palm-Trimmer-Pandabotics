#ifndef PALM_SENSOR_CALIBRATION_H
#define PALM_SENSOR_CALIBRATION_H

#include <cstddef>
#include <cstdint>

namespace palm {

enum class SensorUnit { Millimeters, Newtons };
enum class CalibrationStatus {
    Valid,
    MissingReferences,
    InvalidConfiguration,
    ReferenceOutOfRange,
    InconsistentReferences,
    ExcessResidual
};
enum class MeasurementQuality { Valid, NotCalibrated, RawOutOfRange, InvalidRaw };

struct ReferencePoint {
    double raw;
    double reference;  // In the configured unit (mm or N).
};

struct CalibrationConfig {
    SensorUnit unit;
    double rawMin;
    double rawMax;
    double referenceMin;
    double referenceMax;
    double maxResidual;  // Approved absolute error in mm or N.
};

struct Measurement {
    double value;  // NaN if quality is not Valid; never a fake zero.
    std::uint32_t timestampMs;
    MeasurementQuality quality;
    SensorUnit unit;

    bool valid() const { return quality == MeasurementQuality::Valid; }
};

class SensorCalibration {
public:
    explicit SensorCalibration(const CalibrationConfig& config);

    // Fit a linear conversion: physical = slope * raw + offset.
    // Three or more reference points are required to measure a residual.
    // A failed attempt invalidates any previous calibration (fail closed).
    CalibrationStatus calibrate(const ReferencePoint* points, std::size_t count);
    Measurement convert(double raw, std::uint32_t timestampMs) const;

    bool mayUseForAutomaticControl() const { return valid_; }
    bool valid() const { return valid_; }
    double slope() const { return slope_; }
    double offset() const { return offset_; }
    double maxObservedResidual() const { return residual_; }
    SensorUnit unit() const { return config_.unit; }
    CalibrationStatus lastStatus() const { return lastStatus_; }
    unsigned rejectionCount() const { return rejectionCount_; }

private:
    CalibrationStatus reject(CalibrationStatus status);

    CalibrationConfig config_;
    bool valid_;
    double slope_;
    double offset_;
    double residual_;
    CalibrationStatus lastStatus_;
    unsigned rejectionCount_;
};

const char* unitName(SensorUnit unit);
const char* qualityName(MeasurementQuality quality);
const char* calibrationStatusName(CalibrationStatus status);

}  // namespace palm
#endif
