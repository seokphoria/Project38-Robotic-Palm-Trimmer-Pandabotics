#pragma once
#include <cstdint>

namespace palm::mode {

enum class Mode { Disabled, Enabled };
enum class Reason {
    None, InvalidCalibration, InvalidSensors, InvalidGeometry,
    StateNotPermitted, InsufficientSupport, ActiveFault, EmergencyStop,
    InvalidTimestamp, StaleReadiness, Disabled, StaleRequest, InvalidCommand
};

struct Readiness {
    bool calibration_valid = false;
    bool sensors_valid = false;
    bool geometry_valid = false;
    bool state_permits_centering = false;
    bool support_ok = false;
    bool active_fault = false;
    bool emergency_stop = false;
    // Conservative timestamp: no newer than the oldest required input.
    std::int64_t timestamp_ms = 0;
};

struct Correction { double x_mm_s = 0; double y_mm_s = 0; };
struct Result {
    bool accepted;
    Reason reason;
    Mode mode;
    std::uint64_t generation;
};

class CorrectionGateway {
public:
    virtual ~CorrectionGateway() = default;
    // Must cancel queued/active AUTOMATIC CENTERING requests, request zero
    // centering velocity, and preserve support. Does not disable fault checks
    // or unrelated operator travel controls. Assumed synchronous and successful.
    virtual void cancel_centering_requests() noexcept = 0;
    virtual void reset_centering_history() noexcept = 0;
    // Gateway must still enforce actuator, rate, travel, and support constraints.
    virtual void apply_centering_correction(Correction command) noexcept = 0;
};

// Single-threaded mode gate. All automatic corrections must pass through it.
class CenteringModeController {
public:
    explicit CenteringModeController(CorrectionGateway& gateway,
                                     std::int64_t max_readiness_age_ms = 100);
    Result enable(const Readiness& input, std::int64_t now_ms);
    Result disable() noexcept;
    // Call periodically even when no corrections are being submitted.
    Result tick(const Readiness& input, std::int64_t now_ms);
    // Capture generation when a request is CREATED, not when it is dispatched.
    Result submit(Correction command, std::uint64_t request_generation,
                  const Readiness& input, std::int64_t now_ms);
    Mode mode() const noexcept { return mode_; }
    Reason last_reason() const noexcept { return last_reason_; }
    std::uint64_t generation() const noexcept { return generation_; }
private:
    Reason check(const Readiness& input, std::int64_t now_ms) const noexcept;
    Result result(bool accepted, Reason reason) const noexcept;
    void suspend(Reason reason) noexcept;
    CorrectionGateway& gateway_;
    std::int64_t max_age_ms_;
    Mode mode_ = Mode::Disabled;
    Reason last_reason_ = Reason::None;
    std::uint64_t generation_ = 0;
};

const char* to_string(Reason reason) noexcept;

} // namespace palm::mode
