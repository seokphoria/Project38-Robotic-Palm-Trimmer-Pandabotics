#ifndef PALM_SMOOTH_PID_H
#define PALM_SMOOTH_PID_H

#include <cstdint>

namespace palm {

// This module computes a requested control signal; it does NOT drive hardware.
// The selected variable and units must be configured and checked on each update.
enum class PIDVariable { Position, Force, Pressure };
enum class PIDUnit { Millimeters, Newtons, Kilopascals };

enum class PIDStatus {
    Applied,
    InvalidConfiguration,
    InvalidInterval,
    InvalidReading,
    InvalidTarget,
    UnitMismatch,
    SafetyBlocked,
    NonFiniteComputation
};

struct PIDConfig {
    PIDVariable variable;
    PIDUnit unit;
    double kp;                  // Control units per measurement unit
    double ki;                  // Control units per measurement unit-second
    double kd;                  // Control units-second per measurement unit
    double outputMin;           // Applied output bounds (arbitrary actuator command units)
    double outputMax;
    double integralMin;         // Contribution to output, not accumulated raw error
    double integralMax;
    double derivativeFilterTauSeconds;  // >= 0; filter derivative of measurement
};

struct PIDReading {
    double value;
    PIDUnit unit;
    std::uint32_t timestampMs;
    bool valid;                 // Upstream sensor freshness/quality already validated
};

struct PIDUpdate {
    PIDStatus status;
    bool shouldApply;           // FALSE means downstream must not use a new output
    double output;              // NaN unless shouldApply = true
    double requestedOutput;     // Pre-clamp value; NaN if rejected
    double error;               // NaN if rejected
    double integralContribution; // NaN if rejected
    bool saturated;
    bool integralHeld;          // Conditional integration anti-windup
    std::uint32_t timestampMs;
};

class SmoothPID {
public:
    explicit SmoothPID(const PIDConfig& config);

    // Returns a request, never writes to an actuator. An invalid update has
    // no side effects on the controller state and shouldApply stays false.
    PIDUpdate update(const PIDReading& reading, double target, PIDUnit targetUnit,
                     double intervalSeconds, bool safetyApproved);

    void reset();                // Explicit reset; call when plant is in safe state.
    bool configValid() const { return configurationValid_; }
    bool hasOutput() const { return hasOutput_; }
    double lastAppliedOutput() const { return lastOutput_; }
    double integralContribution() const { return integral_; }

private:
    PIDConfig config_;
    bool configurationValid_;
    bool hasPreviousMeasurement_;
    bool hasOutput_;
    double previousMeasurement_;
    double filteredMeasurementRate_;
    double integral_;
    double lastOutput_;
};

bool pidUnitsMatch(PIDVariable variable, PIDUnit unit);
const char* pidStatusName(PIDStatus status);
const char* pidUnitName(PIDUnit unit);

}  // namespace palm
#endif
