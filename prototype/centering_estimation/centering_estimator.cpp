#include "centering_estimator.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace palm::centering {

CenteringEstimator::CenteringEstimator(Config c) : config_(c) {
    // Computational bounds as well as geometric bounds. These are not robot specs.
    if (!std::isfinite(c.mount_radius_mm) || c.mount_radius_mm <= 0 || c.mount_radius_mm > 1e6 ||
        !std::isfinite(c.deadband_mm) || c.deadband_mm < 0 ||
        !std::isfinite(c.min_trunk_radius_mm) || c.min_trunk_radius_mm <= 0 ||
        !std::isfinite(c.max_trunk_radius_mm) || c.max_trunk_radius_mm < c.min_trunk_radius_mm ||
        !std::isfinite(c.max_offset_mm) || c.max_offset_mm <= 0 ||
        c.max_trunk_radius_mm + c.max_offset_mm >= c.mount_radius_mm ||
        c.deadband_mm > c.max_offset_mm ||
        !std::isfinite(c.min_twice_area_mm2) || c.min_twice_area_mm2 <= 0 ||
        c.max_age_ms <= 0 || c.max_skew_ms < 0 || c.max_skew_ms > c.max_age_ms)
        throw std::invalid_argument("invalid centering model configuration");
}

Result CenteringEstimator::evaluate(const std::array<Reading, 3>& readings,
                                    std::int64_t now_ms) const {
    const auto invalid = [](Status s) { return Result{s, std::nullopt}; };
    if (now_ms < 0) return invalid(Status::InvalidTimestamp);
    std::int64_t oldest = now_ms, newest = 0;
    std::array<Vec2, 3> points{};
    const double root3over2 = std::sqrt(3.0) / 2.0;
    const std::array<Vec2, 3> directions{{{1, 0}, {-0.5, root3over2}, {-0.5, -root3over2}}};
    for (std::size_t i = 0; i < readings.size(); ++i) {
        const auto& r = readings[i];
        if (!r.gap_mm) return invalid(Status::Missing);
        if (!r.quality_valid) return invalid(Status::InvalidQuality);
        if (!r.calibrated) return invalid(Status::Uncalibrated);
        if (!std::isfinite(*r.gap_mm)) return invalid(Status::NonFinite);
        if (*r.gap_mm < 0 || *r.gap_mm > config_.mount_radius_mm)
            return invalid(Status::OutOfRange);
        if (r.timestamp_ms < 0 || r.timestamp_ms > now_ms)
            return invalid(Status::InvalidTimestamp);
        if (now_ms - r.timestamp_ms > config_.max_age_ms) return invalid(Status::Stale);
        oldest = std::min(oldest, r.timestamp_ms);
        newest = std::max(newest, r.timestamp_ms);
        const double radial_distance = config_.mount_radius_mm - *r.gap_mm;
        points[i] = {radial_distance * directions[i].x, radial_distance * directions[i].y};
    }
    if (newest - oldest > config_.max_skew_ms) return invalid(Status::Unsynchronized);

    // Circumcenter of three measured surface points, using translated coordinates.
    // Solve 2*a dot q = |a|^2 and 2*b dot q = |b|^2; center = point0 + q.
    const Vec2 a{points[1].x - points[0].x, points[1].y - points[0].y};
    const Vec2 b{points[2].x - points[0].x, points[2].y - points[0].y};
    const double cross = a.x * b.y - a.y * b.x;
    if (std::abs(cross) < config_.min_twice_area_mm2)
        return invalid(Status::DegenerateGeometry);
    const double aa = a.x*a.x + a.y*a.y;
    const double bb = b.x*b.x + b.y*b.y;
    const Vec2 q{(aa*b.y - bb*a.y)/(2*cross), (a.x*bb - b.x*aa)/(2*cross)};
    const Vec2 center{points[0].x + q.x, points[0].y + q.y};
    const double radius = std::hypot(q.x, q.y);
    const double error = std::hypot(center.x, center.y);
    if (!std::isfinite(radius) || !std::isfinite(error) ||
        radius < config_.min_trunk_radius_mm || radius > config_.max_trunk_radius_mm ||
        error > config_.max_offset_mm)
        return invalid(Status::OutsideModelLimits);

    // A range sensor must report the near surface along its inward ray.
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double outward_dot = (points[i].x - center.x)*directions[i].x +
                                   (points[i].y - center.y)*directions[i].y;
        if (outward_dot <= 0) return invalid(Status::InvalidSurface);
    }
    const bool within = error <= config_.deadband_mm;
    // Deadband suppresses the output direction even when a small residual exists.
    const Vec2 correction = within ? Vec2{0, 0} : Vec2{center.x/error, center.y/error};
    return {Status::Valid, Estimate{center, correction, error, radius, within, !within}};
}

const char* to_string(Status status) noexcept {
    switch (status) {
    case Status::Valid: return "valid";
    case Status::Missing: return "missing required range";
    case Status::InvalidQuality: return "invalid sensor quality";
    case Status::Uncalibrated: return "uncalibrated range";
    case Status::NonFinite: return "non-finite range";
    case Status::OutOfRange: return "range outside model bounds";
    case Status::InvalidTimestamp: return "invalid timestamp";
    case Status::Stale: return "stale range";
    case Status::Unsynchronized: return "sample timestamps too far apart";
    case Status::DegenerateGeometry: return "degenerate surface geometry";
    case Status::OutsideModelLimits: return "fitted circle outside configured model limits";
    case Status::InvalidSurface: return "range is not a near-surface intersection";
    }
    return "unknown";
}

} // namespace palm::centering
