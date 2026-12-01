#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace palm::centering {

struct Vec2 { double x; double y; };
enum class Status {
    Valid, Missing, InvalidQuality, Uncalibrated, NonFinite,
    OutOfRange, InvalidTimestamp, Stale, Unsynchronized,
    DegenerateGeometry, OutsideModelLimits, InvalidSurface
};

// SIMULATION MODEL: three radial range sensors at 0, 120, 240 degrees on a
// circular robot frame. All look inward toward the robot origin. Measurements
// are gap distances in mm to a circular trunk cross-section in the same plane.
// Not an estimator for arbitrary arm extensions, force readings, or tilted trunks.
struct Config {
    double mount_radius_mm = 200.0;
    double deadband_mm = 0.5;
    double min_trunk_radius_mm = 10.0;
    double max_trunk_radius_mm = 140.0;
    double max_offset_mm = 50.0;
    double min_twice_area_mm2 = 1.0;
    std::int64_t max_age_ms = 100;
    std::int64_t max_skew_ms = 10;
};

struct Reading {
    std::optional<double> gap_mm;
    std::int64_t timestamp_ms = 0;
    bool quality_valid = false;
    bool calibrated = false;
};

struct Estimate {
    // Trunk center relative to robot origin: +X right, +Y up in the cross-section.
    Vec2 trunk_center_mm;
    // To center the robot, translate the ROBOT in this direction toward the trunk.
    Vec2 robot_correction_direction;
    double error_mm;
    double trunk_radius_mm;
    bool within_deadband;
    bool correction_needed;
};

struct Result {
    Status status;
    // Invalid results have no estimate; missing data is never a valid zero error.
    std::optional<Estimate> estimate;
};

class CenteringEstimator {
public:
    explicit CenteringEstimator(Config config = {});
    Result evaluate(const std::array<Reading, 3>& readings,
                    std::int64_t now_ms) const;
private:
    Config config_;
};

const char* to_string(Status status) noexcept;

} // namespace palm::centering
