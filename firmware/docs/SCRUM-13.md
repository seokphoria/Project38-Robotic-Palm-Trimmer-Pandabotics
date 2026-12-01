# SCRUM-13: Control Data Logging

- Scenario 1: `test/test_scrum_13/test_main.cpp::test_scrum13_scenario1_complete_record` checks CSV schema, channel IDs, units, sequence, state and timestamps.
- Scenario 2: `test_scrum13_scenario2_invalid_not_zero` checks `UNAVAILABLE`/`INVALID` and that invalid numerical values serialize as blanks, not zero.
- Scenario 3: `test_scrum13_scenario3_state_fault_order_and_drops` checks sequence, state transitions, fault codes, last interval, dropped counter and bounded encoder.
- Cross-story: `test_scrum10_to_scrum13_calibrated_reading_in_csv` checks calibrated sensor data enters logging.

Supported baseline metrics: encoded rows, last interval, encoded bytes and simulated drop counts. Not yet implemented: sink/SD/Serial write acknowledgement, completed export verification, physical file size measurement, missed-cycle detection, calibrated driver inputs, and reboot-resistant fault/drop bookkeeping. `encodedSamples()` is not a durable-record count; the API name is `recordedSamples()` and it counts successful encodes only.

Jira: https://willngo.atlassian.net/jira/browse/SCRUM-13
