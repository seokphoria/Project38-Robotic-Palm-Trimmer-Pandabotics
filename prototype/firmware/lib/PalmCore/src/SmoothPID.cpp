#include "SmoothPID.h"

#include <cmath>
#include <limits>

namespace palm {
namespace {
double limited(double x, double lower, double upper) {
    return (x < lower) ? lower : ((x > upper) ? upper : x);
}

bool configIsValid(const PIDConfig& c) {
    return pidUnitsMatch(c.variable, c.unit) &&
           std::isfinite(c.kp) && std::isfinite(c.ki) && std::isfinite(c.kd) &&
           c.kp >= 0.0 && c.ki >= 0.0 && c.kd >= 0.0 &&
           (c.kp > 0.0 || c.ki > 0.0 || c.kd > 0.0) &&
           std::isfinite(c.outputMin) && std::isfinite(c.outputMax) &&
           c.outputMin < c.outputMax && c.outputMin <= 0.0 && c.outputMax >= 0.0 &&
           std::isfinite(c.integralMin) && std::isfinite(c.integralMax) &&
           c.integralMin <= 0.0 && c.integralMax >= 0.0 &&
           c.integralMin <= c.integralMax &&
           std::isfinite(c.derivativeFilterTauSeconds) &&
           c.derivativeFilterTauSeconds >= 0.0;
}

PIDUpdate rejected(PIDStatus status, std::uint32_t when) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    return {status, false, nan, nan, nan, nan, false, false, when};
}
}  // namespace

bool pidUnitsMatch(PIDVariable variable, PIDUnit unit) {
    switch (variable) {
        case PIDVariable::Position: return unit == PIDUnit::Millimeters;
        case PIDVariable::Force: return unit == PIDUnit::Newtons;
        case PIDVariable::Pressure: return unit == PIDUnit::Kilopascals;
    }
    return false;
}

SmoothPID::SmoothPID(const PIDConfig& config)
    : config_(config), configurationValid_(configIsValid(config)),
      hasPreviousMeasurement_(false), hasOutput_(false),
      previousMeasurement_(0.0), filteredMeasurementRate_(0.0),
      integral_(0.0), lastOutput_(0.0) {}

void SmoothPID::reset() {
    hasPreviousMeasurement_ = false;
    hasOutput_ = false;
    previousMeasurement_ = 0.0;
    filteredMeasurementRate_ = 0.0;
    integral_ = 0.0;
    lastOutput_ = 0.0;
}

PIDUpdate SmoothPID::update(const PIDReading& reading, double target,
                            PIDUnit targetUnit, double intervalSeconds,
                            bool safetyApproved) {
    if (!configurationValid_)
        return rejected(PIDStatus::InvalidConfiguration, reading.timestampMs);
    if (!std::isfinite(intervalSeconds) || intervalSeconds <= 0.0)
        return rejected(PIDStatus::InvalidInterval, reading.timestampMs);
    if (!reading.valid || !std::isfinite(reading.value))
        return rejected(PIDStatus::InvalidReading, reading.timestampMs);
    if (!std::isfinite(target))
        return rejected(PIDStatus::InvalidTarget, reading.timestampMs);
    if (reading.unit != config_.unit || targetUnit != config_.unit)
        return rejected(PIDStatus::UnitMismatch, reading.timestampMs);
    if (!safetyApproved)
        return rejected(PIDStatus::SafetyBlocked, reading.timestampMs);

    const double error = target - reading.value;
    const double rate = hasPreviousMeasurement_
        ? (reading.value - previousMeasurement_) / intervalSeconds : 0.0;
    // Filter on the derivative of the measurement: a setpoint step does not
    // produce the derivative kick caused by differentiating target error.
    const double filterDenominator = config_.derivativeFilterTauSeconds + intervalSeconds;
    if (!std::isfinite(filterDenominator) || filterDenominator <= 0.0)
        return rejected(PIDStatus::NonFiniteComputation, reading.timestampMs);
    const double alpha = intervalSeconds / filterDenominator;
    const double filteredRate = hasPreviousMeasurement_
        ? filteredMeasurementRate_ + alpha * (rate - filteredMeasurementRate_)
        : 0.0;
    const double proportional = config_.kp * error;
    const double derivative = -config_.kd * filteredRate;
    const double kiTimesError = config_.ki * error;
    const double integralDelta = kiTimesError * intervalSeconds;
    // Detect overflow BEFORE clamping, otherwise infinity could be hidden by
    // the integral bound and appear to be a valid update.
    if (!std::isfinite(kiTimesError) || !std::isfinite(integralDelta))
        return rejected(PIDStatus::NonFiniteComputation, reading.timestampMs);
    const double unclampedIntegral = integral_ + integralDelta;
    if (!std::isfinite(unclampedIntegral))
        return rejected(PIDStatus::NonFiniteComputation, reading.timestampMs);
    const double candidateIntegral = limited(
        unclampedIntegral, config_.integralMin, config_.integralMax);
    const double candidateRequest = proportional + candidateIntegral + derivative;

    if (!std::isfinite(error) || !std::isfinite(rate) ||
        !std::isfinite(filteredRate) || !std::isfinite(proportional) ||
        !std::isfinite(derivative) || !std::isfinite(candidateIntegral) ||
        !std::isfinite(candidateRequest)) {
        return rejected(PIDStatus::NonFiniteComputation, reading.timestampMs);
    }

    // CONDITIONAL INTEGRATION anti-windup: hold the integral if it would
    // drive output further into its saturation. Allow it to unwind when
    // error reverses. Always clamp the integral to explicit finite bounds.
    const bool drivesHigh = candidateRequest > config_.outputMax &&
                            kiTimesError > 0.0;
    const bool drivesLow = candidateRequest < config_.outputMin &&
                           kiTimesError < 0.0;
    const bool holdIntegral = drivesHigh || drivesLow;
    const double newIntegral = holdIntegral ? integral_ : candidateIntegral;
    const double requested = proportional + newIntegral + derivative;
    if (!std::isfinite(requested))
        return rejected(PIDStatus::NonFiniteComputation, reading.timestampMs);
    const double applied = limited(requested, config_.outputMin, config_.outputMax);
    const bool saturated = requested > config_.outputMax || requested < config_.outputMin;

    // Commit state only after every validation and numeric check has passed.
    previousMeasurement_ = reading.value;
    filteredMeasurementRate_ = filteredRate;
    hasPreviousMeasurement_ = true;
    integral_ = newIntegral;
    lastOutput_ = applied;
    hasOutput_ = true;
    return {PIDStatus::Applied, true, applied, requested, error,
            integral_, saturated, holdIntegral, reading.timestampMs};
}

const char* pidStatusName(PIDStatus status) {
    switch (status) {
        case PIDStatus::Applied: return "PID_APPLIED";
        case PIDStatus::InvalidConfiguration: return "PID_CONFIG_INVALID";
        case PIDStatus::InvalidInterval: return "PID_INTERVAL_INVALID";
        case PIDStatus::InvalidReading: return "PID_READING_INVALID";
        case PIDStatus::InvalidTarget: return "PID_TARGET_INVALID";
        case PIDStatus::UnitMismatch: return "PID_UNIT_MISMATCH";
        case PIDStatus::SafetyBlocked: return "PID_SAFETY_BLOCKED";
        case PIDStatus::NonFiniteComputation: return "PID_NUMERIC_INVALID";
    }
    return "PID_UNKNOWN";
}

const char* pidUnitName(PIDUnit unit) {
    switch (unit) {
        case PIDUnit::Millimeters: return "mm";
        case PIDUnit::Newtons: return "N";
        case PIDUnit::Kilopascals: return "kPa";
    }
    return "unknown";
}
}  // namespace palm
