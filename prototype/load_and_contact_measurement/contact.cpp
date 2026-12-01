#include "contact.hpp"
#include <cmath>
#include <stdexcept>
#include <utility>

namespace palm::contact {

ContactMonitor::ContactMonitor(Config config) : config_(std::move(config)) {
    const auto& c = config_;
    const bool known_unit = c.unit == Unit::Newton || c.unit == Unit::Kilopascal;
    if (c.channel_id.empty() || !known_unit || c.max_age_ms <= 0 ||
        !std::isfinite(c.sensor_min) || !std::isfinite(c.sensor_max) ||
        !std::isfinite(c.contact_min) || !std::isfinite(c.contact_max) ||
        c.sensor_min >= c.sensor_max || c.contact_min >= c.contact_max ||
        c.contact_min < c.sensor_min || c.contact_max > c.sensor_max) {
        throw std::invalid_argument("invalid contact channel, units, limits, or freshness setting");
    }
}

Result ContactMonitor::evaluate(const Reading& r, std::int64_t now_ms) const {
    const auto result = [&](Status status, bool valid = false, bool ok = false) {
        return Result{status, valid, ok, r};
    };

    if (r.channel_id != config_.channel_id) return result(Status::WrongChannel);
    if (r.unit != config_.unit) return result(Status::WrongUnit);
    if (!r.value.has_value()) return result(Status::Missing);
    if (!r.quality_valid) return result(Status::InvalidQuality);
    if (!r.calibrated) return result(Status::Uncalibrated);
    if (!std::isfinite(*r.value)) return result(Status::NonFinite);
    // Check before subtracting to avoid negative ages and signed overflow.
    if (now_ms < 0 || r.timestamp_ms < 0 || r.timestamp_ms > now_ms)
        return result(Status::InvalidTimestamp);
    if (now_ms - r.timestamp_ms > config_.max_age_ms)
        return result(Status::Stale);
    if (*r.value < config_.sensor_min || *r.value > config_.sensor_max)
        return result(Status::OutOfSensorRange);

    // Operating and sensor boundaries are inclusive.
    // Low/high operating readings remain valid measurements but fail contact.
    if (*r.value < config_.contact_min)
        return result(Status::InsufficientContact, true);
    if (*r.value > config_.contact_max)
        return result(Status::ExcessiveLoad, true);
    return result(Status::Acceptable, true, true);
}

const char* to_string(Status status) noexcept {
    switch (status) {
    case Status::Acceptable: return "acceptable contact";
    case Status::InsufficientContact: return "insufficient contact";
    case Status::ExcessiveLoad: return "excessive load or pressure";
    case Status::Missing: return "missing reading";
    case Status::InvalidQuality: return "invalid sensor quality";
    case Status::Uncalibrated: return "uncalibrated reading";
    case Status::NonFinite: return "non-finite reading";
    case Status::OutOfSensorRange: return "outside sensor range";
    case Status::Stale: return "stale reading";
    case Status::InvalidTimestamp: return "invalid timestamp";
    case Status::WrongChannel: return "wrong channel";
    case Status::WrongUnit: return "wrong unit";
    }
    return "unknown";
}

const char* to_string(Unit unit) noexcept {
    switch (unit) {
    case Unit::Newton: return "N";
    case Unit::Kilopascal: return "kPa";
    }
    return "unknown";
}

} // namespace palm::contact
