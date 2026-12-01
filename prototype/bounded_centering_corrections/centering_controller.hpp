#pragma once
#include <cstdint>
#include <optional>

namespace palm::correction {

struct Vec2 { double x = 0; double y = 0; };
struct Config {
    double gain_per_s = 1.0;
    double deadband_mm = 0.5;
    double max_speed_mm_s = 5.0;
    double max_rate_mm_s2 = 10.0;
    Vec2 travel_min_mm{-50, -50};
    Vec2 travel_max_mm{50, 50};
    double max_dt_s = 0.1;
    std::int64_t max_age_ms = 100;
    double response_timeout_s = 1.0;
    double min_progress_mm = 0.1;
    double min_monitored_speed_mm_s = 0.1;
};

struct Input {
    // Vector from robot center to trunk center, from a validated estimator.
    std::optional<Vec2> error_mm;
    // Measured translation of the controlled stage in the same X/Y frame.
    std::optional<Vec2> position_mm;
    std::int64_t timestamp_ms = 0;
    bool estimate_valid = false;
    bool position_valid = false;
    bool support_ok = false;
    bool motion_allowed = false;
};

enum class State { Hold, Correcting, Fault };
enum class Reason {
    None, InvalidInput, InvalidTime, Stale, InsufficientSupport,
    MotionBlocked, OutsideTravel, NoResponse, FaultLatched, NumericalError
};
struct Output {
    Vec2 velocity_mm_s{};
    State state = State::Hold;
    Reason reason = Reason::None;
    bool speed_limited = false;
    bool rate_limited = false;
    bool travel_limited = false;
};

// Abstract planar-translation policy, NOT independent motor/arm commands.
// One single-threaded owner must apply every returned output, including zero.
class CenteringController {
public:
    explicit CenteringController(Config config = {});
    Output update(const Input& input, std::int64_t now_ms, double dt_s);
    bool reset_fault(const Input& input, std::int64_t now_ms);
    State state() const noexcept { return state_; }
    Reason fault_reason() const noexcept { return fault_; }
private:
    Reason validate(const Input& input, std::int64_t now_ms) const;
    Output fail(Reason reason);
    Config config_;
    State state_ = State::Hold;
    Reason fault_ = Reason::None;
    Vec2 previous_{};
    double progress_anchor_mm_ = 0;
    double response_elapsed_s_ = 0;
    bool monitoring_ = false;
};
const char* to_string(Reason reason) noexcept;

} // namespace palm::correction
