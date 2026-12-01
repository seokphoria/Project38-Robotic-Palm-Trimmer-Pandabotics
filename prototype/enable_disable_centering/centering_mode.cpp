#include "centering_mode.hpp"
#include <cmath>
#include <stdexcept>

namespace palm::mode {

CenteringModeController::CenteringModeController(CorrectionGateway& gateway,
                                                std::int64_t max_age)
    : gateway_(gateway), max_age_ms_(max_age) {
    gateway_.cancel_centering_requests();
    if (max_age_ms_ <= 0) throw std::invalid_argument("readiness age limit must be positive");
}

Reason CenteringModeController::check(const Readiness& in, std::int64_t now) const noexcept {
    if (in.emergency_stop) return Reason::EmergencyStop;
    if (in.active_fault) return Reason::ActiveFault;
    if (now < 0 || in.timestamp_ms < 0 || in.timestamp_ms > now) return Reason::InvalidTimestamp;
    if (now - in.timestamp_ms > max_age_ms_) return Reason::StaleReadiness;
    if (!in.calibration_valid) return Reason::InvalidCalibration;
    if (!in.sensors_valid) return Reason::InvalidSensors;
    if (!in.geometry_valid) return Reason::InvalidGeometry;
    if (!in.state_permits_centering) return Reason::StateNotPermitted;
    if (!in.support_ok) return Reason::InsufficientSupport;
    return Reason::None;
}

Result CenteringModeController::result(bool accepted, Reason reason) const noexcept {
    return {accepted, reason, mode_, generation_};
}

void CenteringModeController::suspend(Reason reason) noexcept {
    gateway_.cancel_centering_requests();
    // Each new enable increments the generation, invalidating old queued work.
    mode_ = Mode::Disabled;
    last_reason_ = reason;
}

Result CenteringModeController::enable(const Readiness& in, std::int64_t now) {
    const auto issue = check(in, now);
    if (issue != Reason::None) {
        suspend(issue);
        return result(false, issue);
    }
    if (mode_ != Mode::Enabled) {
        // Never allow generation wrap to make an old token valid again.
        if (generation_ == UINT64_MAX) {
            suspend(Reason::StateNotPermitted);
            return result(false, Reason::StateNotPermitted);
        }
        gateway_.cancel_centering_requests();
        gateway_.reset_centering_history();
        ++generation_;
        mode_ = Mode::Enabled;
    }
    last_reason_ = Reason::None;
    return result(true, Reason::None);
}

Result CenteringModeController::disable() noexcept {
    // Always issue cancellation, including duplicate disable requests.
    suspend(Reason::None);
    return result(true, Reason::None);
}

Result CenteringModeController::tick(const Readiness& in, std::int64_t now) {
    if (mode_ == Mode::Disabled) return result(true, last_reason_);
    const auto issue = check(in, now);
    if (issue != Reason::None) {
        suspend(issue);
        return result(false, issue);
    }
    return result(true, Reason::None);
}

Result CenteringModeController::submit(Correction command, std::uint64_t token,
                                     const Readiness& in, std::int64_t now) {
    if (mode_ == Mode::Disabled) return result(false, Reason::Disabled);
    const auto issue = check(in, now);
    if (issue != Reason::None) {
        suspend(issue);
        return result(false, issue);
    }
    if (token != generation_) return result(false, Reason::StaleRequest);
    if (!std::isfinite(command.x_mm_s) || !std::isfinite(command.y_mm_s)) {
        suspend(Reason::InvalidCommand);
        return result(false, Reason::InvalidCommand);
    }
    gateway_.apply_centering_correction(command);
    return result(true, Reason::None);
}

const char* to_string(Reason reason) noexcept {
    switch (reason) {
    case Reason::None: return "none";
    case Reason::InvalidCalibration: return "invalid calibration";
    case Reason::InvalidSensors: return "invalid required sensors";
    case Reason::InvalidGeometry: return "unavailable geometry model";
    case Reason::StateNotPermitted: return "operating state does not permit centering";
    case Reason::InsufficientSupport: return "insufficient support";
    case Reason::ActiveFault: return "active fault";
    case Reason::EmergencyStop: return "emergency stop";
    case Reason::InvalidTimestamp: return "invalid readiness timestamp";
    case Reason::StaleReadiness: return "stale readiness data";
    case Reason::Disabled: return "automatic centering disabled";
    case Reason::StaleRequest: return "request belongs to an old enable session";
    case Reason::InvalidCommand: return "non-finite correction command";
    }
    return "unknown";
}

} // namespace palm::mode
