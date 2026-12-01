#include "ControlLogger.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace palm {
namespace {
const char* qualityName(FieldQuality q) {
    switch (q) {
        case FieldQuality::Valid: return "VALID";
        case FieldQuality::Invalid: return "INVALID";
        case FieldQuality::Unavailable: return "UNAVAILABLE";
    }
    return "INVALID";
}

// All field metadata is under firmware control. Reject separators so each CSV
// line always retains the same number of columns.
bool safeToken(const char* token) {
    if (token == nullptr) return false;
    for (const char* p = token; *p; ++p) {
        if (*p == ',' || *p == '\n' || *p == '\r' || *p == '"') return false;
    }
    return true;
}

struct EncodedField {
    char timestamp[24];
    char value[48];
    const char* quality;
};

EncodedField encodeField(const LogField& field) {
    EncodedField result = {{0}, {0}, "INVALID"};
    FieldQuality effectiveQuality = field.quality;
    if (effectiveQuality == FieldQuality::Valid && !std::isfinite(field.value)) {
        effectiveQuality = FieldQuality::Invalid;
    }
    result.quality = qualityName(effectiveQuality);
    if (effectiveQuality != FieldQuality::Unavailable) {
        std::snprintf(result.timestamp, sizeof(result.timestamp), "%lu",
                      static_cast<unsigned long>(field.timestampMs));
    }
    if (effectiveQuality == FieldQuality::Valid) {
        std::snprintf(result.value, sizeof(result.value), "%.6f", field.value);
    }
    return result;
}
}  // namespace

const char* stateName(RobotState state) {
    switch (state) {
        case RobotState::Idle: return "IDLE";
        case RobotState::Calibrating: return "CALIBRATING";
        case RobotState::Climbing: return "CLIMBING";
        case RobotState::Descending: return "DESCENDING";
        case RobotState::Fault: return "FAULT";
        case RobotState::EStop: return "E_STOP";
    }
    return "UNKNOWN";
}

ControlLogger::ControlLogger()
    : recordedSamples_(0), droppedSamples_(0), previousTimestampMs_(0),
      lastIntervalMs_(0), encodedBytes_(0), previousState_(RobotState::Idle),
      hasPreviousSample_(false) {}

const char* ControlLogger::csvHeader() {
    return "sequence,cycle_timestamp_ms,"
           "position_channel,position_unit,position_timestamp_ms,position_quality,position_value,"
           "load_channel,load_unit,load_timestamp_ms,load_quality,load_value,"
           "centering_channel,centering_unit,centering_timestamp_ms,centering_quality,centering_value,"
           "pid_channel,pid_unit,pid_timestamp_ms,pid_quality,pid_value,"
           "robot_state,state_transition,fault_code,dropped_samples_total";
}

bool ControlLogger::encode(const ControlSnapshot& s, char* output,
                           std::size_t capacity) {
    if (output == nullptr || capacity == 0 ||
        !safeToken(s.position.channelId) || !safeToken(s.position.unit) ||
        !safeToken(s.load.channelId) || !safeToken(s.load.unit) ||
        !safeToken(s.centering.channelId) || !safeToken(s.centering.unit) ||
        !safeToken(s.pidOutput.channelId) || !safeToken(s.pidOutput.unit) ||
        !safeToken(s.faultCode)) {
        ++droppedSamples_;
        return false;
    }
    const EncodedField position = encodeField(s.position);
    const EncodedField load = encodeField(s.load);
    const EncodedField centering = encodeField(s.centering);
    const EncodedField pid = encodeField(s.pidOutput);
    const bool transition = !hasPreviousSample_ || s.robotState != previousState_;

    const int n = std::snprintf(
        output, capacity,
        "%lu,%lu,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%lu",
        static_cast<unsigned long>(recordedSamples_ + 1),
        static_cast<unsigned long>(s.cycleTimestampMs),
        s.position.channelId, s.position.unit, position.timestamp,
        position.quality, position.value,
        s.load.channelId, s.load.unit, load.timestamp, load.quality, load.value,
        s.centering.channelId, s.centering.unit, centering.timestamp,
        centering.quality, centering.value,
        s.pidOutput.channelId, s.pidOutput.unit, pid.timestamp, pid.quality,
        pid.value, stateName(s.robotState), transition ? 1 : 0,
        s.faultCode, static_cast<unsigned long>(droppedSamples_));
    if (n < 0 || static_cast<std::size_t>(n) >= capacity) {
        ++droppedSamples_;
        if (capacity > 0) output[0] = '\0';
        return false;
    }

    if (hasPreviousSample_) {
        // Unsigned subtraction tolerates normal uint32_t millis() wrap-around.
        lastIntervalMs_ = s.cycleTimestampMs - previousTimestampMs_;
    }
    previousTimestampMs_ = s.cycleTimestampMs;
    previousState_ = s.robotState;
    hasPreviousSample_ = true;
    ++recordedSamples_;
    encodedBytes_ += static_cast<std::size_t>(n) + 1; // plus newline added by sink
    return true;
}

void ControlLogger::markDropped() { ++droppedSamples_; }

}  // namespace palm
