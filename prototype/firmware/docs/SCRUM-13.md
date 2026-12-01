# SCRUM-13 - Control Data Logging

Jira: https://willngo.atlassian.net/jira/browse/SCRUM-13

PlatformIO tests split by scenario under `test/test_scrum_13/`:

- **Scenario 1:** `scenario_1_complete_record.cpp` - required CSV columns, channel IDs, units and timestamps.
- **Scenario 2:** `scenario_2_invalid_not_zero.cpp` - invalid/unavailable values serialize as blanks.
- **Scenario 3:** `scenario_3_state_fault_order_and_drops.cpp` - ordering, faults and dropped sample counter.
- **Integration:** `integration_calibration_to_logging.cpp` - cross-story calibrated reading to CSV.

`test_main.cpp` registers test functions; `fixtures.h` shares sample construction and parsing.
Core implementation is `lib/PalmCore/src/ControlLogger.*`.

Remaining: durable storage writes, export and file-size verification, hardware timing and real fault logging.
