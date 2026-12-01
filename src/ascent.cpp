#include "ascent.hpp"

namespace palm {

AscentController::AscentController(MotionBackend& backend) noexcept
    : backend_(backend) {
    backend_.hold();
}

Reason AscentController::check(const Readiness& in) noexcept {
    if (in.emergency_stop) return Reason::EmergencyStop;
    if (in.active_fault) return Reason::ActiveFault;
    if (!in.communication_ok) return Reason::CommunicationLost;
    if (!in.support_ok) return Reason::InsufficientSupport;
    if (!in.sensors_valid) return Reason::InvalidSensors;
    if (!in.ascent_allowed) return Reason::TravelLimit;
    return Reason::None;
}

Result AscentController::request_ascent(const Readiness& in) noexcept {
    if (state_ == State::Fault) return {false, Reason::FaultLatched};
    const auto failure = check(in);
    if (failure != Reason::None) {
        backend_.hold();
        // An unsafe new input also stops any ascent already in progress.
        state_ = State::Fault;
        reason_ = failure;
        return {false, failure};
    }
    if (state_ != State::Ascending) backend_.start_ascent();
    state_ = State::Ascending;
    reason_ = Reason::None;
    return {true, Reason::None};
}

void AscentController::request_stop() noexcept {
    backend_.hold();
    // An ordinary stop must not clear an existing fault.
    if (state_ != State::Fault) {
        state_ = State::Hold;
        reason_ = Reason::None;
    }
}

void AscentController::tick(const Readiness& in) noexcept {
    const auto failure = check(in);
    // Do not latch ordinary not-ready conditions during idle startup.
    // Emergency stop and external faults always latch.
    if (state_ != State::Fault && failure != Reason::None &&
        (state_ == State::Ascending || in.emergency_stop || in.active_fault)) {
        backend_.hold();
        state_ = State::Fault;
        reason_ = failure;
    }
    // Recovered input never starts motion automatically.
}

Result AscentController::reset_fault(const Readiness& in) noexcept {
    const auto failure = check(in);
    if (failure != Reason::None) return {false, failure};
    backend_.hold();
    state_ = State::Hold;
    reason_ = Reason::None;
    return {true, Reason::None};
}

const char* to_string(State state) noexcept {
    switch (state) {
    case State::Hold: return "HOLD";
    case State::Ascending: return "ASCENDING";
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
    case Reason::TravelLimit: return "ascent travel limit";
    case Reason::ActiveFault: return "external fault active";
    case Reason::EmergencyStop: return "emergency stop active";
    case Reason::FaultLatched: return "fault reset required";
    }
    return "unknown";
}

} // namespace palm
