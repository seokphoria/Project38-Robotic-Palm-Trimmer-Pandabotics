# SCRUM-10: Sensor Calibration

- Scenario 1: `test/test_scrum_10/test_main.cpp::test_scrum10_scenario1_calibrate_references` validates millimeter/Newton units, a least-squares linear fit, residual tolerance and valid status.
- Scenario 2: `test_scrum10_scenario2_reject_bad_references` rejects missing, inconsistent and out-of-range references, invalidates previously good coefficients and checks rejection count.
- Scenario 3: `test_scrum10_scenario3_convert_with_quality_and_timestamp` checks converted mm, timestamps, units, invalid raw and quality flags.
- Cross-story test: `test/test_scrum_13/test_main.cpp::test_scrum10_to_scrum13_calibrated_reading_in_csv` verifies a calibrated value reaches CSV with the correct time, unit and validity.

Supported baseline metrics: maximum residual (mm or N), rejection count. Not yet implemented: operator calibration duration, persistence of calibration coefficients/validity across reset, independent held-out calibration validation, integration into hardware motion interlocks. Firmware does not drive actuators.

Jira: https://willngo.atlassian.net/jira/browse/SCRUM-10
