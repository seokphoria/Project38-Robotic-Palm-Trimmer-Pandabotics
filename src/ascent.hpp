#pragma once

namespace palm {

enum class State { Hold, Ascending, Fault };
enum class Reason {
    None, CommunicationLost, InsufficientSupport, InvalidSensors,
    TravelLimit, ActiveFault, EmergencyStop, FaultLatched
};

// A simulated snapshot. Real hardware must determine these conditions from
// calibrated, fresh sensor data and a reviewed support policy.
struct Readiness {
    bool communication_ok = false;
    bool support_ok = false;
    bool sensors_valid = false;
    bool ascent_allowed = false;
    bool active_fault = false;
    bool emergency_stop = false;
};

struct Result {
    bool accepted;
    Reason reason;
};

class MotionBackend {
public:
    virtual ~MotionBackend() = default;
    virtual void start_ascent() noexcept = 0;
    // Stops travel while retaining support under the hardware's hold policy.
    // Does not release a grip. This prototype assumes commands succeed.
    virtual void hold() noexcept = 0;
};

class AscentController {
public:
    explicit AscentController(MotionBackend& backend) noexcept;
    Result request_ascent(const Readiness& input) noexcept;
    void request_stop() noexcept;
    // Call periodically with a fresh snapshot, including when not ascending.
    void tick(const Readiness& input) noexcept;
    Result reset_fault(const Readiness& input) noexcept;
    State state() const noexcept { return state_; }
    Reason reason() const noexcept { return reason_; }

private:
    static Reason check(const Readiness& input) noexcept;
    MotionBackend& backend_;
    State state_ = State::Hold;
    Reason reason_ = Reason::None;
};

const char* to_string(State state) noexcept;
const char* to_string(Reason reason) noexcept;

} // namespace palm
