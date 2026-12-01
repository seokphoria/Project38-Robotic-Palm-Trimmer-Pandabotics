# SCRUM-10 - Sensor Calibration

Jira: https://willngo.atlassian.net/jira/browse/SCRUM-10

PlatformIO tests now split by scenario under `test/test_scrum_10/`:

- **Scenario 1:** `scenario_1_calibrate_references.cpp` - reference fit, units and residual limit.
- **Scenario 2:** `scenario_2_reject_bad_references.cpp` - fail closed for missing/inconsistent/out-of-range reference data.
- **Scenario 3:** `scenario_3_convert_with_quality_and_timestamp.cpp` - physical units, timestamps and validity.

The `test_main.cpp` file only registers tests; `fixtures.h` contains shared test setup. Core implementation is `lib/PalmCore/src/SensorCalibration.*`.

Remaining: persistent calibration storage, approved physical tolerances, calibration duration metric, hardware safety enforcement.
