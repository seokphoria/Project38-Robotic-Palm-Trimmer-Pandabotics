# SCRUM-22 - Position Measurement

Jira: https://willngo.atlassian.net/jira/browse/SCRUM-22

Implementation: `lib/PalmCore/src/PositionMeasurement.h/.cpp` (uses SCRUM-10 `SensorCalibration`). The sensor array accepts injected raw observations; a later hardware adapter must acquire actual position sensor values. The module does not command actuators.

- **Scenario 1 - acquire configured channels**: `test/test_scrum_22/scenario_1_acquire_channels.cpp` checks channel IDs, mm, timestamps, quality and configuration order for multiple input channels.
- **Scenario 2 - detect unusable data**: `scenario_2_detect_unusable_data.cpp` tests stale (`age > T_sensor`), disconnected, out-of-range, missing, duplicate, uncalibrated and optional readings. `requiredChannelsUsable()` denies the software motion-permission signal when a required channel is invalid.
- **Scenario 3 - check reference accuracy**: `scenario_3_reference_accuracy.cpp` tests points across the simulated range against E_position, with max and RMS error, and invalid sample rejection.

- **Integration with SCRUM-13:** `integration_position_to_logging.cpp` checks that an invalid/stale position is serialized as invalid, faults are identified, and no valid zero is fabricated.

## Metrics

- `PositionAccuracyMetrics.maxAbsoluteErrorMm` / `rmsErrorMm`: across valid reference observations, with acceptance failing if *any* point invalid or exceeds `E_position`.
- `PositionAccuracyMetrics.validSampleFraction`, `PositionValidationMetrics.validSampleFraction()`: valid / all observations.
- `PositionValidationMetrics.lastUpdateIntervalMs`: time between validation cycles (not direct hardware sample cadence).
- `PositionValidationMetrics.firstInvalidDetectedAtMs`: time of first observed invalid reading. For an injected failure at `faultAtMs`, detection delay is `firstInvalidDetectedAtMs - faultAtMs`; the test currently demonstrates 0 ms in deterministic simulation. Real failure onset and time-to-detection require physical test instrumentation.

## Settings to determine with mechanical/electrical teams

- Identifiers and number of required position sensors.
- Raw range, physical position range, reference test points and approved `E_position` in mm.
- Approved freshness limit `T_sensor` in milliseconds and expected sensor update interval.
- Actual sensor interface, disconnection diagnosis and hardware stopping/interlock behavior.

**Important:** `T_sensor=50 ms` and `E_position=0.5 mm` in the tests are example values **only**. Measurements use a common monotonic millisecond clock. A hardware safety supervisor must independently enforce fail-safe motor behavior; this software boolean alone does not prove actuator safety.
