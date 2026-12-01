#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace palm::contact {

enum class Unit { Newton, Kilopascal };

enum class Status {
    Acceptable, InsufficientContact, ExcessiveLoad, Missing,
    InvalidQuality, Uncalibrated, NonFinite, OutOfSensorRange,
    Stale, InvalidTimestamp, WrongChannel, WrongUnit
};

struct Config {
    std::string channel_id;
    Unit unit;
    double sensor_min;
    double sensor_max;
    double contact_min;
    double contact_max;
    std::int64_t max_age_ms;
};

// Value is already calibrated, in the configured engineering units.
// Timestamp and evaluate(now_ms) use the SAME monotonic clock, in milliseconds.
struct Reading {
    std::string channel_id;
    Unit unit = Unit::Newton;
    std::optional<double> value;
    std::int64_t timestamp_ms = 0;
    bool quality_valid = false;
    bool calibrated = false;
};

struct Result {
    Status status;
    bool measurement_valid;
    // Only this channel's contact check; NOT a complete motion authorization
    // or proof that the mechanism supports the robot's weight.
    bool contact_ok;
    Reading reading;
};

class ContactMonitor {
public:
    // Invalid configurations throw std::invalid_argument.
    explicit ContactMonitor(Config config);
    Result evaluate(const Reading& reading, std::int64_t now_ms) const;

private:
    Config config_;
};

const char* to_string(Status status) noexcept;
const char* to_string(Unit unit) noexcept;

} // namespace palm::contact
