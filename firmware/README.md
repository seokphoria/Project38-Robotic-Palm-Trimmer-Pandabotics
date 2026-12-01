# Palm Trimmer firmware - board-independent PlatformIO starter

This `firmware/` directory is intended to sit at the **repository root**, alongside the existing ROS 2 `src/` directory. No actual Arduino/ESP32 hardware is configured or controlled by this project.

## Quick start: VS Code + PlatformIO Native

1. Install VS Code and the **PlatformIO IDE** extension.
2. Install a local GCC/G++ compiler. On Windows use MSYS2 UCRT64 and add `C:\msys64\ucrt64\bin` to your user `Path` environment variable; restart VS Code. Confirm `g++ --version` in the integrated terminal.
3. In VS Code use **File > Open Folder** and select **`<repo>/firmware`**, not the repository root. PlatformIO discovers `platformio.ini` there.
4. Open the **PlatformIO Core CLI** terminal (PlatformIO activity-bar icon > Quick Access > Miscellaneous > PlatformIO Core CLI).
5. Run these commands from `firmware/`:

   ```bash
   pio test -e native
   pio test -e native -f test_scrum_10
   pio test -e native -f test_scrum_13
   pio run -e native -t exec
   ```

The first command executes both PlatformIO Unity suites. The other commands run individual suites. `pio run -e native -t exec` demonstrates a simulated **SCRUM-10 -> SCRUM-13** pipeline and prints CSV to terminal. It is **not actual microcontroller firmware**.

### Optional: original CMake desktop tests

Open a terminal at repository root, with CMake and compiler installed:

```bash
cmake -S firmware -B firmware/build
cmake --build firmware/build
ctest --test-dir firmware/build --output-on-failure
```

These are the original independent C++ assertion-based tests, retained under `desktop_tests/`. They do not depend on PlatformIO or its Unity framework. To **save CSV to a file**, run the CMake `palm_demo` program with an output filename (for example on Linux or Windows using a single-config generator, from repository root):

```bash
./firmware/build/palm_demo example_output.csv
```

On Windows with a Visual Studio multi-config generator, the executable may instead be `firmware\build\Debug\palm_demo.exe`. The PlatformIO Native `exec` target prints CSV in the terminal, but the PlatformIO command itself can print build messages too; do not assume blindly redirecting its entire output creates a clean CSV file.

The native `src/main.cpp` demo includes an invalid position measurement in its third row. That row should show `FAULT`, a fault code, and empty (nonzero-looking) invalid/unavailable sensor/control values.

## Source and test layout

| Folder | Contents |
| --- | --- |
| `platformio.ini` | Native environment (no physical board required) |
| `lib/PalmCore/src/SensorCalibration.h/.cpp` | SCRUM-10 core: least-squares calibration, status, residual threshold, measurement quality, unit and timestamp |
| `lib/PalmCore/src/ControlLogger.h/.cpp` | SCRUM-13 core: bounded CSV encoder, sequence numbers, faults, quality flags, transitions and dropped counter |
| `src/main.cpp` | Desktop-only simulated sensor -> calibration -> logger integration; no actuators |
| `test/test_scrum_10/test_main.cpp` | Three PlatformIO Unity tests for SCRUM-10 scenarios |
| `test/test_scrum_13/test_main.cpp` | Three PlatformIO Unity tests for SCRUM-13 plus one cross-story integration test |
| `desktop_tests/` | Existing CMake/CTest native tests kept as a fallback |
| `examples/demo.cpp` | CMake demonstration that exports a CSV to disk |
| `docs/` | Jira acceptance mapping and remaining hardware tasks |

### Why a `lib/PalmCore/` library?

PlatformIO recommends keeping reusable code in `lib/`, so independent test applications can link it without linking the application `main()`. Source code under `src/main.cpp` is **not** included when `pio test` runs the two isolated suites.

## Board selection and hardware integration later

Once the team identifies an exact microcontroller board and tested sensor models, add an additional PlatformIO environment, sensor driver adapters, radio protocol and a board-specific `setup()` / `loop()` (or other framework entry point). **Do not assume this Native application can be flashed to a microcontroller as-is.** The CSV encoder currently uses `snprintf` floating-point formatting; that commonly needs adaptation on AVR boards such as Uno/Mega. Select approved units, sensor ranges, residual tolerances and sampling intervals from real hardware data.

For a physical robot, explicitly implement and verify fail-safe interlocks, grip-support conditions, actuator disable behavior, hardware emergency stop, power-loss retention, and sensor faults. Passing desktop tests never proves a climbing mechanism is safe.

## Incomplete Jira acceptance criteria (needs hardware/storage integration)

- **SCRUM-10:** Coefficients are stored in RAM and validity is tracked per instance, but **not stored in nonvolatile memory**. Persist and revalidate a versioned calibration record before automatic operation. Calibration elapsed wall-clock time is not measured yet; record this in the technician calibration workflow. Validate against held-out reference measurements.
- **SCRUM-13:** `encode()` only serializes text, and the sample counter counts successfully encoded samples, **not confirmed durable storage**. Implement a Serial/SD/telemetry sink with backpressure/error handling and write-completion checks. Add actual storage export tests and inspect the resulting file size and drop count. Timestamp wraps and restart sessions need end-to-end review.

## Git integration

From repository root:

```bash
git switch -c feature/scrum-10-13-platformio
git add firmware/
git commit -m "SCRUM-10 SCRUM-13: add PlatformIO native tests and CSV demo"
git push -u origin feature/scrum-10-13-platformio
```

Put the commit URL and test output on both Jira cards. Link the same GitHub commit to both stories when it legitimately implements them; create separate task/PR commits if your team requires independent acceptance evidence.
