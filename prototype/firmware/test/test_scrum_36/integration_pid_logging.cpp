#include "fixtures.h"
#include "ControlLogger.h"
#include <string>

// SCRUM-36 --> SCRUM-13: rejected updates are logged as INVALID, not valid zero.
void test_scrum36_integration_valid_and_invalid_pid_output_in_csv() {
    SmoothPID pid(samplePID());
    ControlLogger logger;
    char csv[512];
    const PIDUpdate good = pid.update(reading(4.0, PIDUnit::Millimeters, 1000),
                                       5.0, PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_TRUE(good.shouldApply);
    ControlSnapshot snapshot = {
        1000,
        {"translation_position", "mm", 1000, 4.0, FieldQuality::Valid},
        {"grip_load", "N", 1000, 100.0, FieldQuality::Valid},
        {"center_error", "mm", 1000, 1.0, FieldQuality::Valid},
        {"translation_pid", "cmd", 1000, good.output, FieldQuality::Valid},
        RobotState::Idle, ""
    };
    TEST_ASSERT_TRUE(logger.encode(snapshot, csv, sizeof(csv)));
    TEST_ASSERT_TRUE(std::string(csv).find("translation_pid,cmd,1000,VALID,") != std::string::npos);

    const PIDUpdate rejected = pid.update(reading(9.0, PIDUnit::Millimeters, 1020, false),
                                           5.0, PIDUnit::Millimeters, 0.02, true);
    TEST_ASSERT_FALSE(rejected.shouldApply);
    snapshot.cycleTimestampMs = 1020;
    snapshot.pidOutput.timestampMs = rejected.timestampMs;
    snapshot.pidOutput.value = rejected.output;  // NaN on invalid update
    snapshot.pidOutput.quality = FieldQuality::Invalid;
    snapshot.robotState = RobotState::Fault;
    snapshot.faultCode = pidStatusName(rejected.status);
    TEST_ASSERT_TRUE(logger.encode(snapshot, csv, sizeof(csv)));
    const std::string row(csv);
    TEST_ASSERT_TRUE(row.find("translation_pid,cmd,1020,INVALID,,") != std::string::npos);
    TEST_ASSERT_TRUE(row.find("PID_READING_INVALID") != std::string::npos);
    TEST_ASSERT_TRUE(row.find(",FAULT,") != std::string::npos);
}

#include "PositionMeasurement.h"

// SCRUM-10 --> SCRUM-22 --> SCRUM-36: only calibrated, valid position
// feedback can produce a command. Permission is also checked independently.
void test_scrum36_integration_calibrated_position_and_sensor_disconnect() {
    SensorCalibration calibration({SensorUnit::Millimeters, 0, 1000, 0, 100, 0.5});
    const ReferencePoint refs[] = {{0, 0}, {500, 50}, {1000, 100}};
    TEST_ASSERT_EQUAL_INT((int)CalibrationStatus::Valid,
                          (int)calibration.calibrate(refs, 3));
    const PositionChannelConfig configs[] = {{"translation", &calibration, 50, true}};
    PositionSensorArray array(configs, 1);
    PositionReading observed[1];
    const RawPositionSample raw[] = {{"translation", 500, 1000, true}};
    TEST_ASSERT_TRUE(array.snapshot(raw, 1, 1000, observed, 1));
    TEST_ASSERT_TRUE(array.requiredChannelsUsable(observed, 1));

    SmoothPID pid(samplePID());
    const PIDUpdate good = pid.update(
        {observed[0].positionMm, PIDUnit::Millimeters,
         observed[0].timestampMs, observed[0].valid()},
        55.0, PIDUnit::Millimeters, 0.02,
        array.requiredChannelsUsable(observed, 1));
    TEST_ASSERT_TRUE(good.shouldApply);

    const RawPositionSample disconnected[] = {{"translation", 500, 1020, false}};
    TEST_ASSERT_TRUE(array.snapshot(disconnected, 1, 1020, observed, 1));
    TEST_ASSERT_FALSE(array.requiredChannelsUsable(observed, 1));
    const PIDUpdate bad = pid.update(
        {observed[0].positionMm, PIDUnit::Millimeters,
         observed[0].timestampMs, observed[0].valid()},
        55.0, PIDUnit::Millimeters, 0.02,
        array.requiredChannelsUsable(observed, 1));
    TEST_ASSERT_EQUAL_INT((int)PIDStatus::InvalidReading, (int)bad.status);
    TEST_ASSERT_FALSE(bad.shouldApply);
    TEST_ASSERT_TRUE(std::isnan(bad.output));
}
