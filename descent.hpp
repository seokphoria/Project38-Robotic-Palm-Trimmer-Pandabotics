#pragma once

namespace palm::descent {

enum class State { Hold, Descending, Fault };
enum class Reason {
    None, CommunicationLost, InsufficientSupport, InvalidSensors,
    TravelLimit, ActiveFault, EmergencyStop, FaultLatched, InvalidSpeed
};

// Hardware integration must derive these flags from fresh, calibrated data.
// descent_allowed includes the mechanism's lower travel boundaries/interlocks.
struct Readiness {
    bool communication_ok = false;
    bool support_ok = false;
    bool sensors_valid = false;
    bool descent_allowed = false;
    bool active_fault = false;
    bool emergency_stop = false;
};

struct Result { bool accepted; Reason reason; };

class MotionBackend {
public:
    virtual ~MotionBackend() = default;
    // Positive downward speed target in mm/s; this is a request, not a measured speed.
    virtual void start_descent(double speed_mm_s) noexcept = 0;
    // Stop travel while maintaining support under the reviewed hardware policy.
    // This prototype assumes backend commands succeed promptly.
    virtual void hold() noexcept = 0;
};

class DescentController {
public:
    // Throws std::invalid_argument for a nonpositive or non-finite speed limit.
    DescentController(MotionBackend& backend, double max_speed_mm_s);
    Result request_descent(const Readiness& input, double speed_mm_s) noexcept;
    void request_stop() noexcept;
    // Call periodically from one control thread, including while idle.
    void tick(const Readiness& input) noexcept;
    Result reset_fault(const Readiness& input) noexcept;
    State state() const noexcept { return state_; }
    Reason reason() const noexcept { return reason_; }
    double commanded_speed_mm_s() const noexcept { return speed_mm_s_; }

private:
    static Reason check(const Readiness& input) noexcept;
    void latch_fault(Reason reason) noexcept;
    MotionBackend& backend_;
    double max_speed_mm_s_;
    double speed_mm_s_ = 0.0;
    State state_ = State::Hold;
    Reason reason_ = Reason::None;
};

const char* to_string(State state) noexcept;
const char* to_string(Reason reason) noexcept;

} // namespace palm::descent
