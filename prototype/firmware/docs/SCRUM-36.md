# SCRUM-36 — Smooth feedback control

Jira: https://willngo.atlassian.net/jira/browse/SCRUM-36
Priority: Must

## User story
As a controller, I want the PID system to reach the selected position, force,
or pressure target smoothly.

## Delivered code

- `lib/PalmCore/src/SmoothPID.h` and `.cpp`: board-independent PID command
  computation with explicit controlled-variable units, filtered derivative
  **on measurement**, configurable output limits, bounded integral state,
  conditional-integration anti-windup, and fail-closed update validation.
- `test/test_scrum_36/`: standalone Unity suite with separate scenario files.
- `test/test_scrum_36/step_metrics.h`: test-only metric calculations for
  10–90% rise time, settling time, overshoot %, absolute final error,
  and time in saturation. The simulation uses an illustrative first-order plant.

## Acceptance mapping

| Scenario | Acceptance evidence | Test functions |
|---|---|---|
| 1: Track a target | First-order position plant meets specified simulated rise/settle/overshoot/final-error limits; target step has no derivative kick; force and pressure units supported. | `test_scrum36_scenario1_position_step_meets_performance_limits`, `test_scrum36_scenario1_force_pressure_units_and_derivative_setpoint_step` |
| 2: Handle saturation | Applied output always stays within configured bounds; integral does not grow under sustained saturation; reverse response works. | `test_scrum36_scenario2_output_clamp_and_anti_windup`, `test_scrum36_scenario2_recovers_when_error_reverses` |
| 3: Reject invalid update | Bad dt, missing/invalid measurement, invalid config, mismatched units, unapproved control, and numerical overflow produce no new output and do not mutate PID state. | `test_scrum36_scenario3_rejects_nonpositive_dt_and_invalid_reading_without_state_change`, `test_scrum36_scenario3_rejects_configuration_units_target_and_safety`, `test_scrum36_scenario3_numeric_overflow_does_not_look_like_saturation` |
| Integration | Valid and rejected PID updates are encoded by SCRUM-13; calibrated SCRUM-22 position feedback supplies usable measurements; disconnected feedback blocks updates. | `test_scrum36_integration_valid_and_invalid_pid_output_in_csv`, `test_scrum36_integration_calibrated_position_and_sensor_disconnect` |

## Test configuration and metrics

All values are **illustrative test-fixture parameters**, not approved design requirements.

- Simulated controlled variable: translation position (mm).
- Target: 10 mm step from 0 mm.
- Plant: `dy/dt = (u-y)/0.5s`, numerical integration at 20 ms over 5 s.
- PID: `Kp=2.0`, `Ki=4.0`, `Kd=0.15`, derivative filter `tau=0.05s`,
  output `[-20,+20]` command units, integral contribution `[-12,+12]`.
- Acceptance limits (simulation only): 10–90% rise `<=1800 ms`, settling
  to ±0.2 mm `<=3500 ms`, overshoot `<=10%`, final absolute error `<=0.1 mm`.
- Saturation duration is measured from sampled `saturated` flags, summing
  intervals for which the previous step had saturated. Scenario 2 deliberately
  requests sustained saturation and checks every applied command.
- Example test-run measurement: rise **620 ms**, settle **920 ms**,
  overshoot **1.37%**, final error near zero, saturation **0 ms** for the
  scenario-1 step. These numbers are not hardware results.

## Implementation and safety notes

1. `SmoothPID::update()` receives `PIDReading`, target, target unit, `dt` in
   **seconds**, and external software safety authorization. The sensor timestamp
   in the reading must come from the upstream sensor measurement.
2. An update should only be passed to a downstream actuator gateway if
   `PIDUpdate.shouldApply` is true and its status is `Applied`.
3. On a rejected update, output, error, and requested output are NaN, and
   `shouldApply=false`; a rejected update is **not** an output request of zero.
   The previous PID output is retained only for diagnostics; do not replay it
   without a fresh valid update and safety clearance.
4. Caller must verify sensor freshness, quality, and calibration before calling
   the PID (SCRUM-10 / SCRUM-22). This module does not perform timeouts itself.
5. Output clamping here is not a physical travel/rate/gripping safeguard;
   these constraints belong in an independent actuator gateway and hardware
   safety supervisor. Coordinate interfaces with the SCRUM-33 owner during merge.
6. `PIDConfig` assumes a positive-acting plant with nonnegative gains; inverse
   plants require explicit actuator sign mapping or a reviewed controller change.
7. Saturation and final error are not guaranteed for arbitrary plants or gains.
   Calibrate, tune, and validate each real position/load/pressure plant separately.
8. This suite does not drive real actuators, nor does it prove safe climbing.
   Emergency stop, grip retention, power loss behavior, hardware sensor failure,
   and real-time scheduling must be separately validated.

## Run on VS Code / PlatformIO

From `prototype/firmware`:

```powershell
pio test -e native -f test_scrum_36
pio test -e native
```

If GCC/G++ are not visible in the current terminal session, add the installed
MSYS2 UCRT64 `bin` directory to PATH or reopen VS Code after updating Windows
user `Path`. The new suite uses the existing `platformio.ini` and PalmCore lib;
**do not replace your firmware folder or configuration file**.

## Completion status

- Native desktop **GCC + Unity-compatible harness**: nine SCRUM-36 tests passed;
  previous SCRUM-10, SCRUM-13, SCRUM-22 tests also passed (21 total).
- Native **PlatformIO** execution: must still be run on your machine.
- Board-specific compilation, sensor/actuator integration, approved timing
  tolerances, and real plant acceptance: pending.
