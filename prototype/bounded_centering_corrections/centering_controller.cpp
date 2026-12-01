#include "centering_controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace palm::correction {
namespace {
bool finite(Vec2 v) { return std::isfinite(v.x) && std::isfinite(v.y); }
double norm(Vec2 v) { return std::hypot(v.x, v.y); }
Vec2 scale(Vec2 v, double f) { return {v.x*f, v.y*f}; }
}

CenteringController::CenteringController(Config c) : config_(c) {
    if (!std::isfinite(c.gain_per_s) || c.gain_per_s <= 0 ||
        !std::isfinite(c.deadband_mm) || c.deadband_mm < 0 ||
        !std::isfinite(c.max_speed_mm_s) || c.max_speed_mm_s <= 0 ||
        !std::isfinite(c.max_rate_mm_s2) || c.max_rate_mm_s2 <= 0 ||
        !finite(c.travel_min_mm) || !finite(c.travel_max_mm) ||
        c.travel_min_mm.x >= c.travel_max_mm.x || c.travel_min_mm.y >= c.travel_max_mm.y ||
        !std::isfinite(c.max_dt_s) || c.max_dt_s <= 0 || c.max_age_ms <= 0 ||
        !std::isfinite(c.response_timeout_s) || c.response_timeout_s <= 0 ||
        !std::isfinite(c.min_progress_mm) || c.min_progress_mm <= 0 ||
        !std::isfinite(c.min_monitored_speed_mm_s) || c.min_monitored_speed_mm_s <= 0 ||
        c.min_monitored_speed_mm_s > c.max_speed_mm_s)
        throw std::invalid_argument("invalid centering correction configuration");
}

Reason CenteringController::validate(const Input& in, std::int64_t now) const {
    if (!in.support_ok) return Reason::InsufficientSupport;
    if (!in.motion_allowed) return Reason::MotionBlocked;
    if (!in.estimate_valid || !in.position_valid || !in.error_mm || !in.position_mm ||
        !finite(*in.error_mm) || !finite(*in.position_mm) || !std::isfinite(norm(*in.error_mm)))
        return Reason::InvalidInput;
    if (now < 0 || in.timestamp_ms < 0 || in.timestamp_ms > now) return Reason::InvalidTime;
    if (now - in.timestamp_ms > config_.max_age_ms) return Reason::Stale;
    const auto p = *in.position_mm;
    if (p.x < config_.travel_min_mm.x || p.x > config_.travel_max_mm.x ||
        p.y < config_.travel_min_mm.y || p.y > config_.travel_max_mm.y)
        return Reason::OutsideTravel;
    return Reason::None;
}

Output CenteringController::fail(Reason reason) {
    state_ = State::Fault; fault_ = reason; previous_ = {};
    monitoring_ = false; response_elapsed_s_ = 0;
    return {{}, State::Fault, reason, false, false, false};
}

Output CenteringController::update(const Input& in, std::int64_t now, double dt) {
    if (state_ == State::Fault) return {{}, State::Fault, Reason::FaultLatched};
    const auto issue = validate(in, now);
    if (issue != Reason::None) return fail(issue);
    if (!std::isfinite(dt) || dt <= 0 || dt > config_.max_dt_s) return fail(Reason::InvalidTime);
    const double magnitude = norm(*in.error_mm);
    if (magnitude <= config_.deadband_mm) {
        previous_ = {}; state_ = State::Hold; monitoring_ = false; response_elapsed_s_ = 0;
        return {}; // Immediate hold bypasses normal slew limiting.
    }

    // Evaluate response to the PREVIOUS nonzero command before issuing a new one.
    if (monitoring_) {
        response_elapsed_s_ += dt;
        if (progress_anchor_mm_ - magnitude >= config_.min_progress_mm) {
            progress_anchor_mm_ = magnitude;
            response_elapsed_s_ = 0;
        } else if (response_elapsed_s_ >= config_.response_timeout_s) {
            return fail(Reason::NoResponse);
        }
    }

    Output out;
    out.state = State::Correcting;
    // Compute speed separately to avoid overflowing gain * error components.
    const double desired_speed = config_.gain_per_s*magnitude;
    const double bounded_speed = std::min(desired_speed, config_.max_speed_mm_s);
    out.speed_limited = desired_speed > config_.max_speed_mm_s;
    Vec2 velocity = scale(*in.error_mm, bounded_speed/magnitude);
    const Vec2 change{velocity.x - previous_.x, velocity.y - previous_.y};
    const double change_norm = norm(change);
    const double max_change = config_.max_rate_mm_s2*dt;
    if (change_norm > max_change) {
        const auto limited = scale(change, max_change/change_norm);
        velocity = {previous_.x + limited.x, previous_.y + limited.y};
        out.rate_limited = true;
    }

    // Clip predicted next-step translation to the travel rectangle.
    // Hard travel constraints override slew limits when necessary.
    const auto p = *in.position_mm;
    const Vec2 travel_bounded{
        std::clamp(velocity.x, (config_.travel_min_mm.x-p.x)/dt, (config_.travel_max_mm.x-p.x)/dt),
        std::clamp(velocity.y, (config_.travel_min_mm.y-p.y)/dt, (config_.travel_max_mm.y-p.y)/dt)};
    out.travel_limited = travel_bounded.x != velocity.x || travel_bounded.y != velocity.y;
    velocity = travel_bounded;
    if (!finite(velocity)) return fail(Reason::NumericalError);

    if (norm(velocity) >= config_.min_monitored_speed_mm_s) {
        if (!monitoring_) { progress_anchor_mm_ = magnitude; response_elapsed_s_ = 0; }
        monitoring_ = true;
    } else { monitoring_ = false; response_elapsed_s_ = 0; }
    previous_ = velocity;
    state_ = norm(velocity) > 0 ? State::Correcting : State::Hold;
    out.velocity_mm_s = velocity;
    out.state = state_;
    return out;
}

bool CenteringController::reset_fault(const Input& in, std::int64_t now) {
    if (validate(in, now) != Reason::None) return false;
    state_ = State::Hold; fault_ = Reason::None; previous_ = {};
    monitoring_ = false; response_elapsed_s_ = 0; progress_anchor_mm_ = 0;
    return true; // Does not issue a correction; a fresh update is required.
}

const char* to_string(Reason r) noexcept {
    switch (r) {
    case Reason::None: return "none";
    case Reason::InvalidInput: return "invalid estimate or position";
    case Reason::InvalidTime: return "invalid time or update interval";
    case Reason::Stale: return "stale estimate or position";
    case Reason::InsufficientSupport: return "required support unavailable";
    case Reason::MotionBlocked: return "motion not permitted";
    case Reason::OutsideTravel: return "measured position outside travel limits";
    case Reason::NoResponse: return "insufficient centering response";
    case Reason::FaultLatched: return "explicit fault reset required";
    case Reason::NumericalError: return "non-finite calculated command";
    }
    return "unknown";
}

} // namespace palm::correction
