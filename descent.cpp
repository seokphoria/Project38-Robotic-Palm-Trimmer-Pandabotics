#include "descent.hpp"
#include <cmath>
#include <stdexcept>

namespace palm::descent {

DescentController::DescentController(MotionBackend& backend, double max_speed_mm_s)
    : backend_(backend), max_speed_mm_s_(max_speed_mm_s) {
    // Request hold even when configuration is rejected.
    backend_.hold();
    if (!std::isfinite(max_speed_mm_s_) || max_speed_mm_s_ <= 0.0)
        throw std::invalid_argument("maximum descent speed must be finite and positive");
}

Reason DescentController::check(const Readiness& in) noexcept {
    if (in.emergency_stop) return Reason::EmergencyStop;
    if (in.active_fault) return Reason::ActiveFault;
    if (!in.communication_ok) return Reason::CommunicationLost;
    if (!in.support_ok) return Reason::InsufficientSupport;
    if (!in.sensors_valid) return Reason::InvalidSensors;
    if (!in.descent_allowed) return Reason::TravelLimit;
    return Reason::None;
}

void DescentController::latch_fault(Reason failure) noexcept {
    backend_.hold();
    speed_mm_s_ = 0.0;
    state_ = State::Fault;
    reason_ = failure;
}

Result DescentController::request_descent(const Readiness& in, double speed) noexcept {
    if (state_ == State::Fault) return {false, Reason::FaultLatched};
    auto failure = check(in);
    if (failure == Reason::None &&
        (!std::isfinite(speed) || speed <= 0.0 || speed > max_speed_mm_s_))
        failure = Reason::InvalidSpeed;
    if (failure != Reason::None) {
        latch_fault(failure);
        return {false, failure};
    }
    if (state_ != State::Descending || speed != speed_mm_s_)
        backend_.start_descent(speed);
    speed_mm_s_ = speed;
    state_ = State::Descending;
    reason_ = Reason::None;
    return {true, Reason::None};
}

void DescentController::request_stop() noexcept {
    backend_.hold();
    speed_mm_s_ = 0.0;
    // Stop must not clear a latched fault.
    if (state_ != State::Fault) {
        state_ = State::Hold;
        reason_ = Reason::None;
    }
}

void DescentController::tick(const Readiness& in) noexcept {
    const auto failure = check(in);
    if (state_ != State::Fault && failure != Reason::None &&
        (state_ == State::Descending || in.emergency_stop || in.active_fault))
        latch_fault(failure);
    // Valid feedback alone never starts or restarts travel.
}

Result DescentController::reset_fault(const Readiness& in) noexcept {
    const auto failure = check(in);
    if (failure != Reason::None) return {false, failure};
    backend_.hold();
    speed_mm_s_ = 0.0;
    state_ = State::Hold;
    reason_ = Reason::None;
    return {true, Reason::None};
}

const char* to_string(State state) noexcept {
    switch (state) {
    case State::Hold: return "HOLD";
    case State::Descending: return "DESCENDING";
    case State::Fault: return "FAULT";
    }
    return "UNKNOWN";
}

const char* to_string(Reason reason) noexcept {
    switch (reason) {
    case Reason::None: return "none";
    case Reason::CommunicationLost: return "communication unavailable";
    case Reason::InsufficientSupport: return "insufficient support";
    case Reason::InvalidSensors: return "invalid required sensors";
    case Reason::TravelLimit: return "descent travel boundary or interlock";
    case Reason::ActiveFault: return "external fault active";
    case Reason::EmergencyStop: return "emergency stop active";
    case Reason::FaultLatched: return "fault reset required";
    case Reason::InvalidSpeed: return "invalid descent speed request";
    }
    return "unknown";
}

} // namespace palm::descent
