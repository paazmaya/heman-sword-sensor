# Hardware release gate

Do not publish a hardware release until the automated checks pass and a reviewer
has a passing hardware report for the exact firmware commit and artifact. A
WASM test with mock Bluetooth, an ARM build, and ELF validation are not hardware
results. If the board, phone, or safe measurement setup is unavailable, mark
the affected checks **Pending** and leave the gate open.

## Procedure

1. Record the release commit and firmware artifact SHA-256. Use the actual
   release build for the gate. Follow the README's electrical and flashing
   instructions; stop testing if the supply, wiring, or connectors are not
   rated for the measured load.
2. Attach an SWD probe for RTT logging and capture boot/reset and `imu_stats`
   output. Each `imu_stats,<ok>,<missed>,<worst_gap_us>` row summarizes the
   sample attempts and the largest interval between successful samples in that
   reporting window. While streaming telemetry and repeatedly saving changed
   settings, confirm the 20 Hz target, no missed samples, and a worst gap no
   greater than 100,000 microseconds (two sample periods). Repeat with the blade
   animating; record the observed values, not notification arrival intervals.
3. For motion tuning, also build the same commit with
   `cargo build --locked --release --features embedded,motion-trace --target thumbv7em-none-eabihf`.
   Use this diagnostics build to record raw traces, not for the normal timing
   gate. Extract lines beginning with `imu,` or `gesture,` from the RTT capture:
   - `imu,<uptime_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>`: six signed hardware counts
     before bias correction.
   - `gesture,<uptime_us>,<sequence>,<animation>,<peak_linear_count>`: emitted
     classifications, keyed to the corresponding raw sample timestamp.

   Label idle poses, slow tilts, and at least five isolated examples of each
   supported prop gesture. Each labeled gesture should emit exactly one event
   of the expected type, with no events during the idle and tilt segments.
   Keep captures with the report. The software
   defaults are provisional until checked against labeled board traces; if
   firmware is changed after tuning, rerun the gate for the new artifact.

4. Measure the LED rail with a suitable meter or bench supply. Record peak
   current for full brightness, bright mixed colors, and all-white patterns.
   Compare against a limit chosen beforehand for the actual supply, wiring,
   connectors, and strip. The firmware's current estimate is not a measurement.

## Results template

Copy this section into the release evidence. Keep the artifact and capture
identifiers so someone else can verify the result.

- Firmware commit and artifact SHA-256:
- Board revision, bootloader, and SoftDevice:
- Companion build, phone(s), OS, and browser version(s):
- LED strip/tip, power setup, and predeclared current limit:
- RTT, power measurements, and labeled capture locations:
- Tester and reviewer:

| Check                        | Pass criterion                                                                                                                                                                                                                                               | Result and evidence |
| ---------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------- |
| Boot, reset, and power cycle | Normal boot, reconnect, and correct stored state. Record reset reason/log evidence.                                                                                                                                                                          | Pending             |
| NFC and BLE                  | An unregistered device opens the NFC-triggered pairing window and stops advertising at timeout. Connect and repeat disconnect/reconnect on each supported phone under test.                                                                                  | Pending             |
| Profile persistence          | Save different settings twice. Repeat with power interrupted during a save: the board loads either the last committed profile or the fully committed replacement, never a torn record. After a successful forget, the old profile does not return on reboot. | Pending             |
| IMU timing and storage load  | Pass the timing limits above during telemetry, saves, and LED rendering. Record the worst gap and missed count.                                                                                                                                              | Pending             |
| IMU failure and recovery     | A recoverable sensor failure is visible; sampling resumes and gesture acquisition does not emit a spurious event.                                                                                                                                            | Pending             |
| Gestures and audio           | Each labeled gesture yields one matching event and sound; no false or duplicate events in the labeled trials.                                                                                                                                                | Pending             |
| BLE and LED load             | Controls remain recoverable after queue pressure or a connection loss. Record any dropped telemetry and check for LED frame starvation.                                                                                                                      | Pending             |
| LED power                    | Peak measured current remains within the predeclared hardware budget for all test patterns.                                                                                                                                                                  | Pending             |
| Sustained operation          | At least 24 hours under representative use without unexpected resets or unrecovered faults; attach logs and reset observations.                                                                                                                              | Pending             |

**Release decision:** Pending until the reviewer confirms all applicable checks
passed. Document any exclusions; do not silently treat an untested supported
phone, missing capture, or unavailable power measurement as a pass.
