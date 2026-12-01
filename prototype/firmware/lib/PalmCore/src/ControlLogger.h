#ifndef PALM_CONTROL_LOGGER_H
#define PALM_CONTROL_LOGGER_H

#include <cstddef>
#include <cstdint>

namespace palm {

enum class FieldQuality { Valid, Invalid, Unavailable };
enum class RobotState { Idle, Calibrating, Climbing, Descending, Fault, EStop };

struct LogField {
    const char* channelId;  // Examples: upper_position, lower_load, centering, pid.
    const char* unit;       // Examples: mm, N, mm, pwm.
    std::uint32_t timestampMs;
    double value;
    FieldQuality quality;
};

struct ControlSnapshot {
    std::uint32_t cycleTimestampMs;
    LogField position;
    LogField load;
    LogField centering;
    LogField pidOutput;
    RobotState robotState;
    const char* faultCode;  // Empty string when no fault; no commas/newlines.
};

class ControlLogger {
public:
    ControlLogger();
    static const char* csvHeader();

    // Encode one snapshot into a caller-provided buffer (no heap allocation).
    // A failed encode increments the drop count and does NOT advance sequence.
    // Caller must separately handle/check actual serial, SD or file write success.
    bool encode(const ControlSnapshot& sample, char* buffer, std::size_t capacity);
    void markDropped();  // Call on missed cycle or storage/transmission failure.

    std::uint32_t recordedSamples() const { return recordedSamples_; }
    std::uint32_t droppedSamples() const { return droppedSamples_; }
    std::uint32_t lastSampleIntervalMs() const { return lastIntervalMs_; }
    std::uint64_t encodedBytes() const { return encodedBytes_; }

private:
    std::uint32_t recordedSamples_;
    std::uint32_t droppedSamples_;
    std::uint32_t previousTimestampMs_;
    std::uint32_t lastIntervalMs_;
    std::uint64_t encodedBytes_;
    RobotState previousState_;
    bool hasPreviousSample_;
};

const char* stateName(RobotState state);

}  // namespace palm
#endif
