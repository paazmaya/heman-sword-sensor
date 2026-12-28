# He-Man Sword Sensor

[![Rust CI](https://github.com/paazmaya/heman-sword-sensor/actions/workflows/rust-ci.yml/badge.svg)](https://github.com/paazmaya/heman-sword-sensor/actions/workflows/rust-ci.yml)
[![Coverage](https://sonarcloud.io/api/project_badges/measure?project=paazmaya_heman-sword-sensor&metric=coverage)](https://sonarcloud.io/summary/new_code?id=paazmaya_heman-sword-sensor)

Rust firmware for a **Seeed XIAO nRF52840 Sense** prop: onboard LSM6DS3TR
motion sensing, relative orientation over BLE, and a 129-pixel WS2812B blade
(2.1 m of 60 LEDs/m folded at the tip, plus a 3-pixel tip module).
Embassy runs the hardware tasks; Nordic S140 provides the BLE stack.

**Validation boundary:** host tests and ELF inspection do not establish that the
board boots or that radio, NFC, timing, power, or LEDs work on hardware.
Hardware smoke testing is still required. This is not a safety-certified prop.

## Developer quickstart

Use the pinned Rust toolchain selected by `rust-toolchain.toml`. Host tests need
no board, SoftDevice image, or embedded feature. Run from the repository root:

```sh
rustup component add rustfmt clippy
cargo fmt --all -- --check
cargo check --locked --no-default-features
cargo test --locked
cargo test --locked --features nfc
cargo test --locked --release
cargo test --locked --release --features nfc
cargo clippy --locked --all-targets --features nfc -- -D warnings
RUSTDOCFLAGS='-D warnings -D missing_docs' cargo doc --locked --no-deps --features nfc
cargo test --locked --doc --features nfc
```

## Rust companion PWA

The static companion is an all-Rust Leptos application in [`companion/`](companion).
Trunk compiles it to WebAssembly for HTTPS-only static hosting; no backend or
Node.js toolchain is required. Web Bluetooth works reliably in current
Android/desktop Chromium browsers. iOS support is best effort and depends on
the selected browser exposing the standard Web Bluetooth API.

```sh
rustup target add wasm32-unknown-unknown
cargo install trunk --locked --version 0.22.2
cd companion
trunk serve
trunk build --release
```

Upload the generated `companion/dist/` directory to any HTTPS static host. The
artifact uses relative assets and does not require a provider-specific
configuration. Bluetooth device selection is always initiated by the user.
The app directly exposes connection status, live IMU/orientation data, blade
brightness/animation controls, and original locally synthesized sound effects.
The default sound engine makes no external network request and uses no
franchise recordings.

The companion loads live controls from a correlated device status response.
Browser-local values can be loaded as drafts without changing the sword. A
command whose write or firmware reply times out is not retried automatically:
refresh device settings or reconnect before deciding whether to repeat it.

The optional browser regression suite uses Playwright Test on Node.js 26 and
runs the built companion in Chromium with mocked BLE:

```sh
(cd companion && trunk build --release)
npm --prefix companion/tests ci
(cd companion/tests && npx playwright install --only-shell chromium && npm test)
```

API documentation includes both crates:

```sh
RUSTDOCFLAGS='-D warnings -D missing_docs' \
  cargo doc --locked --workspace --no-deps --features nfc
```

Open [generated API documentation](target/doc/heman_sword_sensor/index.html)
after `cargo doc`; its examples describe the actual public APIs.

For host-library line coverage, install the LLVM coverage and nextest tools:

```sh
rustup component add llvm-tools-preview
cargo install cargo-llvm-cov --locked
cargo install cargo-nextest --locked
mkdir -p coverage
cargo llvm-cov clean --workspace
cargo llvm-cov --locked --no-report -p heman_sword_sensor --features nfc --all-targets nextest
cargo llvm-cov --locked --no-report -p heman-sword-companion --lib nextest
cargo llvm-cov report --locked --lcov --output-path coverage/lcov.info --ignore-filename-regex 'companion/src/(app.rs|ble/browser.rs|audio/browser.rs)' --fail-under-lines 100
```

The CI gate is **100% host-library line coverage** for the firmware and for the
companion's deterministic Rust core. Browser-only Web Bluetooth/Web Audio
adapters are covered by build checks and remain explicit integration boundaries.
NFC-feature tests matter: default features do not exercise all pairing paths.
This is not branch or embedded hardware coverage.

Crash resistance is tested in layers: host tests exercise complete i16 sensor
domains, malformed wire/persistence inputs, timing extremes, queue saturation,
and both debug/release configurations; the embedded CI job builds and checks
the ARM ELF. These checks do not prove a physical board is crash-free. A
passing [hardware release report](docs/hardware-release.md) is required for the
exact firmware artifact before publishing a hardware release. That guide also
describes the opt-in `motion-trace` feature and how to capture tuning data.

Features: default is empty; `nfc` enables host-testable NFC/pairing logic;
`embedded` enables the ARM firmware and hardware dependencies. `std` is currently
an empty compatibility feature, not a simulator or a different runtime.

## Architecture and runtime

The library contains deterministic logic; firmware adapters own peripherals.
Compatibility re-exports in `lib.rs` preserve existing import paths.
Persistence helpers now require an explicit backend and return errors instead
of reporting success without writing. `BondedDeviceFull` encodes the actual
22-byte flash envelope (including magic), and decoding can reject invalid data;
the previous 21-byte helper format was inconsistent with firmware storage.

| Location                                         | Responsibility                                         |
| ------------------------------------------------ | ------------------------------------------------------ |
| `src/lib.rs`                                     | Crate documentation, feature gates, re-exports         |
| `src/sensor.rs`, `src/motion.rs`                 | Sensor codecs/units and gesture rules                  |
| `src/led.rs`, `src/fusion.rs`                    | Animation/PWM encoding and Madgwick orientation        |
| `src/api.rs`, `src/control.rs`                   | BLE wire codecs and command dispatch/outcomes          |
| `src/nfc.rs`, `src/pairing.rs`, `src/storage.rs` | Local tag identity, registration, flash records        |
| `src/main.rs`                                    | Composition, task wiring, IMU sampling and diagnostics |
| `src/firmware/board.rs`, `ble.rs`                | Board/IMU setup and GATT/advertising                   |
| `src/firmware/flash.rs`, `led.rs`, `nfc.rs`      | Ordered storage processing, PWM output, NFC boot gate  |
| `tests/`                                         | Host regressions and protocol/persistence scenarios    |

Boot initializes the board, IMU, SoftDevice, and GATT server. A validated
stored registration enables whitelist advertising immediately; without one,
NFC field activation opens a 30-second pairing window. NFC does not identify
an authenticated phone. The registration-MAC characteristic stores a
self-reported address for later whitelist filtering; Web Bluetooth applications
must not treat that value or the allow-list match as identity proof.

The sampling target is **20 Hz** and LED rendering uses an absolute **50 Hz**
ticker. A separate task owns flash I/O; the IMU loop does not await it.
Notification delivery remains lossy at 10 Hz or 20 Hz. Latest-value
signals overwrite unread telemetry; responses have priority. On reconnect,
latest data and queued events reset, and
a connection epoch prevents stale deferred ACK delivery. BLE notification-buffer
overflow is logged and telemetry skipped, not delivered losslessly.

IMU packets contain raw counts, not SI units. Configured scales are ±2 g and
±245 degrees/s (approximately 0.061 mg/LSB and 8.75 mdps/LSB).
Gesture thresholds operate on gravity-compensated accelerometer counts, not
physical impact or jerk measurements. The detector waits for a usable gravity
reference and emits once per excursion until two quiet samples re-arm it.
Defaults are provisional until measured against real traces from this mounting.

Fusion estimates **relative orientation**, not position. There is no
magnetometer-based absolute yaw reference; yaw drifts. Acceleration includes
gravity. Do not interpret orientation or gesture output as position tracking.
Manual LED mode suppresses motion overrides. A validated profile and stationary
gyro calibration load from the latest committed flash page at boot. Saves
write and verify the inactive page before publishing it. Save, registration,
restore-defaults, and successful gyro calibration can commit runtime settings.
Forget commits a marker before erasing the previous page, so an interrupted
cleanup cannot resurrect the profile. This is not a secure-erase guarantee.
Prototype records are not migrated.
Thrust/slash/impact effects return
to breathing; MotionStop fades to black and remains Off.

For a change, find the domain module above, add a focused regression under
`tests/`, run that test with `--features nfc` where needed, then run the checks
above. Hardware adapter changes also need the embedded build and smoke checks.

## Board wiring and electrical safety

| Function                 | Pin / connection                                            |
| ------------------------ | ----------------------------------------------------------- |
| External WS2812B data    | **D0 / P0.02**, PWM0 output                                 |
| Onboard IMU SDA / SCL    | **P0.07 / P0.27**                                           |
| Onboard IMU power enable | **P1.08**, held high                                        |
| Onboard IMU interrupt    | **P0.11**; not the external LED output                      |
| NFC                      | Dedicated NFC antenna connection; attach a suitable antenna |

The onboard IMU is at I²C address `0x6A`. Its pins are internal board wiring:
do not repurpose them for the strip. Follow Seeed's
[Sense board pin mapping](https://github.com/Seeed-Studio/Adafruit_nRF52_Arduino/blob/master/variants/Seeed_XIAO_nRF52840_Sense/variant.cpp)
and antenna guidance, not generic nRF52840 pin diagrams.

![XIAO nRF52840 Sense front pinout](./XIAO_nRF52840_Sense_front_pinout.png)

The 129-pixel data chain on D0 is ordered guard → tip (pixels `0..63`), the
3-pixel tip module (`63..66`), then tip → guard (`66..129`). Cut the 2.1 m strip
after its 63rd pixel and splice the tip module in: 5 V and GND continuous, strip
DOUT to module DIN, module DOUT to the second half's DIN. Blade effects light both
mirrored sides; the tip module stays dark except during UpwardThrust (ramping to
white) and full-strip effects (impact, solid color). The constants are in
`src/led.rs` (`BLADE_SIDE_LEDS`, `TIP_LEDS`).

```text
                       TIP
             ┌──── 3-LED module ────┐
             │ DIN            DOUT  │
        A DOUT                      B DIN
             │                      │
      Strip A (63 px)         Strip B (63 px)
      arrows point up         arrows point down
             │                      │
        A DIN (guard)          B DOUT (guard)
             ▲                      ✗ leave unconnected
   data: D0 → level shifter → 390 Ω
```

- **Data** enters at one point only: strip A's DIN at the guard. A DOUT feeds the
  tip module DIN, the module DOUT feeds strip B's DIN at the tip. Strip B's DOUT
  at the guard stays unconnected.
- **Power** (5 V and GND from the LED rail) is injected at both guard ends, with
  about 990 µF of bulk capacitance (3 × 330 µF in parallel). At the tip the
  module's 5 V and GND are joined to both strips' 5 V and GND, so power runs
  through the tip as well as the data.
- **Cut** the 2.1 m strip once, at a cut line after the 63rd pixel (about
  1.05 m), and check the printed arrows on each piece before soldering: strip B
  must receive data at the tip end.

- Budget from the strip's rated **0.2 W per LED** (40 mA at 5 V, full white):
  129 pixels are **25.8 W, about 5.2 A**. Details are in the
  [LED power budget](#led-power-budget-02-w-per-led) below. The firmware caps
  the white component of every pixel at `WHITE_CAP` (85/255 per channel, in
  `src/led.rs`), which limits an all-white frame to about **1.7 A**. Saturated
  colors such as the blue and orange effects are not affected. The cap is
  applied before global brightness, so it also limits white or solid colors
  set over BLE.
- Use an appropriately rated **regulated 5 V supply**, wiring, connectors,
  current limiting/fusing, and a **common ground** with the controller.
  Do not power the strip through the board's GPIO or assume its regulator/USB
  path can supply the strip. Feed 5 V/GND into both strip ends (both are at the
  guard) and at the tip module.

### LED power budget (0.2 W per LED)

Assumptions: every pixel, including the tip module, is rated 0.2 W at 5 V with
all three channels at 255 (full white), and draw scales linearly with the sum of
the channel values. These are estimates from the datasheet rating, not
measurements; verify with a USB power meter or bench supply.

| Case                                             | Per pixel       | 129 pixels       | Current at 5 V |
| ------------------------------------------------ | --------------- | ---------------- | -------------- |
| Full white, **no cap** (255, 255, 255)           | 0.200 W (40 mA) | 25.8 W           | 5.16 A         |
| Full white with `WHITE_CAP` (85, 85, 85)         | 0.067 W (13 mA) | 8.6 W            | 1.72 A         |
| Idle breathing, peak (126 blade pixels, tip off) | about 0.063 W   | 7.9 W            | 1.59 A         |
| Idle breathing, average over the 2 s cycle       | about 0.036 W   | 4.6 W            | 0.92 A         |
| Idle breathing, minimum                          | about 0.010 W   | 1.3 W            | 0.26 A         |
| Blue (80, 180, 255), full intensity              | 0.135 W (27 mA) | n/a (few pixels) | n/a            |
| Orange (255, 70, 0), full intensity              | 0.085 W (17 mA) | n/a (few pixels) | n/a            |
| Theoretical worst case after cap (255, 255, 85)  | 0.156 W (31 mA) | 20.1 W           | 4.01 A         |

- The firmware now applies a whole-frame 2.4 A estimate after the white cap and
  global brightness, so arbitrary BLE colors are proportionally reduced when
  their aggregate channel sum exceeds the configured power budget.
- The 2.4 A limit is still an estimate from the pixel rating, not a measured
  current limiter. Verify the supply, wiring, fuse, and frame load on hardware.
- The XIAO draws tens of mA at most and is fed from its own port, so it is not
  part of this budget.
- **Runtime estimate** with a 16800 mAh bank (about 62 Wh at 3.7 V, 75–85 %
  conversion efficiency, so about 47–53 Wh at 5 V): idle breathing at 4.6 W
  lasts about **10–11 hours**, and a constantly capped all-white frame at 8.6 W
  about **5.5–6 hours**.

### Power supply: one 5 V USB power bank, two separate feeds

One power bank (5 V, 16800 mAh class) supplies everything, but the LED
strip and the processor are fed through **separate outputs and separate wiring**
so strip current spikes or an output trip cannot brown out the controller.

| Feed             | From                   | To                                                                  |
| ---------------- | ---------------------- | ------------------------------------------------------------------- |
| LED rail         | Bank USB output port 1 | Strip ends and tip module (5 V/GND), level shifter high-side supply |
| Controller power | Bank USB output port 2 | XIAO USB-C connector (or 5V/GND pads); never both at once           |
| Data reference   | Short GND wire         | XIAO GND to LED-rail GND at the level shifter                       |

- **Bank selection.** Choose a bank with **at least two output ports** that
  hold a plain **5 V** (not only fast-charge 9/12 V), each rated for 2.4 A or
  more, and with an **always-on / low-current mode**. Many banks shut an output
  off below about 50–100 mA, and the idle XIAO draws far less than that.
  Never join the +5 V of two bank ports to share a load: they usually share one
  converter and one overcurrent limit. Feed the strip from one port with two
  wires (one per strip end), not from two ports.
- **Current limit.** A bank port delivers about 2.4–3 A. With the white cap, an
  all-white frame is about 1.7 A, which fits, but the uncapped 5.2 A does not.
  Colors with a high minimum channel can reach about 4 A (see the budget
  table), so keep the global brightness capped with `SetBrightness` if the
  port trips. If a bank port trips, only the strip goes dark; the
  controller stays up. If you need more than one port can supply, use a USB-PD
  bank at 9–12 V and a high-current buck converter to 5 V instead.
- **Wiring.** USB cables use thin conductors and drop too much voltage at
  amps. Use a USB plug-to-bare-wire pigtail for the LED rail with heavy (about
  AWG 18–20), short leads, with a fuse of about 3–4 A in the +5 V lead. A USB-C
  pigtail needs the CC pull-down resistors from a proper breakout; a USB-A
  plug is simpler. At each point where the LED rail is injected, put a bulk
  capacitor across +5 V and GND close to the strip/module. The 1000 µF target
  is at the upper end of Adafruit's 500–1000 µF recommendation for absorbing
  brief supply transients as brightness changes. If you do not have a single
  1000 µF part, three 330 µF capacitors in parallel give 990 µF nominal, close
  enough (and within ordinary capacitor tolerance). Observe electrolytic
  polarity and use parts rated for at least 6.3 V; 10 V or higher gives more
  voltage margin. These capacitors are local transient buffering, not a
  substitute for a supply, wiring, or fuse rated for the strip's current.
  See [Adafruit's NeoPixel power guidance](https://learn.adafruit.com/adafruit-neopixel-uberguide/powering-neopixels).
- **Switch.** Use a two-pole on/off switch that opens the +5 V leads of both
  feeds together, so the controller never drives the data line of an unpowered
  strip. A single-pole switch in the LED rail alone is acceptable only if the
  level shifter is powered from the same switched rail.
- **Do not combine sources.** Do not power the XIAO from the bank and from a
  computer's USB at the same time; unplug the bank feed before connecting USB
  for programming or logging. USB UF2 flashing uses the board's USB-C connector;
  SWD remains optional for recovery and RTT logging.
- **Capacity and size.** 16800 mAh is normally rated at the cell voltage
  (about 3.7 V, roughly 62 Wh); even if it were rated at 5 V it would be about
  84 Wh. Both are under the 100 Wh that most airlines allow in carry-on baggage
  (power banks must go in carry-on, not checked luggage; confirm the Wh rating
  printed on the bank and your airline's rules). At 5 V output expect roughly
  9–10 Ah usable. Secure the bank outside the blade, not inside it, and
  strain-relieve its cables.
- Use a bank with built-in overcurrent, short-circuit, and temperature
  protection from a reputable maker. Software brightness is not an electrical
  current limit.

### Data line

- Use a suitable 3.3 V-to-strip-data **level shifter** (for example 74AHCT125)
  with its high-side supply on the LED rail and low-side supply on the XIAO 3V3
  pin, plus a 390 Ω series resistor close to the first pixel's DIN. This value
  is within the recommended 300–500 Ω range and helps damp cable ringing and
  limit brief input spikes; 330 Ω would also be suitable. At 5 V the WS2812B
  needs ≥ 0.7 × VDD (about 3.5 V) for a high, so the 3.3 V output alone is not
  enough. Keep the data wire short and run it with its ground. See
  [Adafruit's NeoPixel wiring guidance](https://learn.adafruit.com/adafruit-neopixel-uberguide/best-practices).

```text
XIAO D0 ──> level shifter ──> 390 Ω ──> first pixel DIN
                 (common GND with LED supply)

LED +5 V ──┬────────┬────────┬──> strip/module +5 V
           │        │        │
         (+)      (+)      (+)
        330 µF   330 µF   330 µF    electrolytic, each ≥6.3 V
         (−)      (−)      (−)
           │        │        │
LED GND ───┴────────┴────────┴──> strip/module GND
```

The three capacitors are wired **in parallel** at the LED power-injection
point: all positive leads to +5 V and all negative leads to GND. Their nominal
total is 990 µF. Place them near the strip/module power entry.

### Mechanical safety

- Insulate and strain-relieve connections; enclose the power bank and
  electronics. Secure components in a soft, safe prop and avoid striking people
  or objects.

## BLE v1.1 protocol contract

Advertised name: **`He-Man Sword`**.
Service UUID: **`6e400001-b5a3-f393-e0a9-e50e24dcca9e`**.
In this table, `000N` means `6e40000N-b5a3-f393-e0a9-e50e24dcca9e`.
All multi-byte integers are little-endian.

| Characteristic   | UUID   | Properties    | Value                                                                        |
| ---------------- | ------ | ------------- | ---------------------------------------------------------------------------- |
| Sensor           | `0003` | Read, Notify  | 12 bytes: six `i16`, accel XYZ then gyro XYZ                                 |
| Pairing status   | `0004` | Read, Notify  | 1 byte: 0 Idle, 1 Scanning, 2 Authenticating, 3 Success, 4 Failed, 5 Timeout |
| Registration MAC | `0005` | Write         | 6 address bytes, passed directly to the BLE address constructor              |
| Command/event    | `0006` | Write, Notify | Fixed 16-byte TLV packet                                                     |
| Orientation      | `0007` | Read, Notify  | 8 bytes: `i16` Q14 quaternion `[w,x,y,z]`, divide by 16384                   |
| Device info      | `0008` | Read          | 12 bytes: protocol/firmware version, capability bits, status/reset reason    |

Subscribe to command_control **before writing commands**; enable the other CCCDs
as needed. Read/Notify properties do not promise every state transition is notified.
Pairing status reflects the NFC/storage lifecycle, not automatic success on BLE
connection. Sensor/orientation delivery
targets 20 Hz. Registration writes are asynchronous, not proof of persistence.
Address bytes are stack order, not a colon-separated string; clients must account
for their platform's address representation.

### TLV commands and responses (`0006`)

Every write/notification is 16 bytes:
`[opcode:u8, len:u8, transaction_id:u16, payload..., padding...]`.
`len` counts payload bytes only (maximum 12) and must exactly match a length
listed below. Truncated payloads and lengths above 12 are InvalidLength.
The companion uses a rolling 16-bit transaction ID and serializes commands; the
firmware echoes that ID in ACK/status events. IDs correlate packets only and
are not credentials.
Send zero padding; bytes outside the declared payload are ignored, not
authenticated, and do not change the command.

| Opcode | Command             | Payload length | Payload in wire order                                                                 |
| ------ | ------------------- | -------------- | ------------------------------------------------------------------------------------- |
| `01`   | SetLedMode          | 6              | `mode:u8, r:u8, g:u8, b:u8, duration_ms:u16`                                          |
| `02`   | SetBrightness       | 1              | `brightness:u8` (0–255)                                                               |
| `03`   | TriggerAnimation    | 3 or 6         | `animation:u8, duration_ms:u16[, r:u8, g:u8, b:u8]`                                   |
| `04`   | SetThresholds       | 4              | `thrust:i16, impact:i16` in gravity-compensated counts; require `0 < thrust < impact` |
| `05`   | GetStatus           | 0              | Empty; requests ACK and DeviceStatus                                                  |
| `06`   | ClearBondedDevices  | 0              | Empty; erase stored registration and reopen advertising                               |
| `07`   | RegisterApplication | 0              | Persist onboarding completion                                                         |
| `08`   | ForgetApplication   | 0              | Commit a marker so the persisted runtime profile is not loaded                        |
| `09`   | SaveProfile         | 0              | Persist current runtime settings                                                      |
| `0A`   | ResetOrientation    | 0              | Use the current quaternion as display origin                                          |
| `0B`   | CalibrateImu        | 1              | `mode:u8` (currently `0`)                                                             |
| `0C`   | SetTelemetryRate    | 1              | `rate:u8` (`0` = 10 Hz, `1` = 20 Hz)                                                  |
| `0D`   | RestoreDefaults     | 0              | Restore and persist the default runtime profile                                       |

Mode IDs: `0` AutoMotion, `1` ManualOverride (solid RGB).
Animation IDs: `0` Off, `1` IdleBreathing, `2` UpwardThrust,
`3` DownwardSlash, `4` ImpactHit, `5` MotionStop, `6` SolidColor.
Duration is milliseconds; zero selects the animation default/continuous behavior.
For TriggerAnimation, omitted RGB defaults to white; RGB is used only for
SolidColor and ignored for other animation IDs. Both payload forms are accepted
for every valid animation ID.

| Opcode | Event             | Payload length | Payload in wire order                                                                                                  |
| ------ | ----------------- | -------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `80`   | CommandAck        | 2              | `command_opcode:u8, status:u8`                                                                                         |
| `81`   | GestureEvent      | 9              | `animation:u8, sequence:u16, uptime_ms:u32, peak_accel:i16` (absolute gravity-compensated count, saturated at `32767`) |
| `82`   | DeviceStatus      | 8              | `pairing:u8, mode:u8, animation:u8, brightness:u8, thrust:i16, impact:i16`                                             |
| `83`   | CalibrationStatus | 2              | `state:u8, result:u8`                                                                                                  |
| `84`   | ProfileStatus     | 3              | `profile_version:u8, dirty:u8, result:u8`                                                                              |

ACK status codes remain `0` Ok, `1` InvalidOpcode, `2` InvalidLength,
`3` InvalidParam, `4` QueueOrStorageError. These are distinct from pairing-status
codes.
LED ACK success means **queue acceptance**, not rendering; DeviceStatus changes
only after the LED task applies the command. ClearBondedDevices ACK is sent
**after erase completes**, reporting its outcome rather than queue acceptance.
If the response queue is full, the command is logged and refused **before side
effects**; the client must time out/retry. Notifications remain best-effort:
serialize commands, and never treat a missing ACK as success. There is no
delivery guarantee.

Example packets (hex, each exactly 16 bytes):

```text
GetStatus (id 1):  05 00 01 00 00 00 00 00 00 00 00 00 00 00 00 00
Brightness 128:    02 01 02 00 80 00 00 00 00 00 00 00 00 00 00 00
ACK id 2 OK:       80 02 02 00 02 00 00 00 00 00 00 00 00 00 00 00
```

### NFC, registration, and access limitations

“Pairing”/“bond” names here describe an application registration record, **not
cryptographic BLE pairing or encryption**. No phone UID authentication is
implemented: NFCT acts as a tag selected by a reader and the UID is the device's
local tag identity, not the phone's UID. NFC page writes update a **RAM shadow**;
there is no real NFCT tag-memory read/write service.

The timeout/open-advertising fallback is intentional. A self-reported MAC and
local UID comparison do not authenticate a central. Whitelist entries currently
use **RandomStatic** addresses; central private-address resolution and general
phone compatibility are not supported claims. Connected clients can issue
control and ownership-changing commands. Do not rely on this design to protect
secrets or enforce ownership.

## Embedded build, memory, and USB flashing

```sh
rustup target add thumbv7em-none-eabihf
rustup component add llvm-tools-preview
cargo build --locked --release --features embedded --target thumbv7em-none-eabihf
bash scripts/check-firmware.sh target/thumbv7em-none-eabihf/release/heman_sword_sensor
```

`.cargo/config.toml` supplies Cortex-M/defmt linker flags; `memory.x` reserves:

| Region                      | Address range (end exclusive) |
| --------------------------- | ----------------------------- |
| S140 flash reservation      | `0x00000000..0x00027000`      |
| Application flash           | `0x00027000..0x000ED000`      |
| Runtime profile pages (A/B) | `0x000ED000..0x000EF000`      |
| Retained registration page  | `0x000EF000..0x000F0000`      |
| Application RAM             | `0x20010000..0x20040000`      |

The app starts at `0x27000` to match the Seeed XIAO nRF52840 Sense USB
bootloader's S140 7.3.0 layout. The pinned `nrf-softdevice-s140` bindings use
S140 7.0.1 headers from the same API major version. USB flashing assumes the
factory bootloader and its compatible S140 are intact; UF2 updates only the
application, not the bootloader or SoftDevice.

After building and checking the ELF, connect the board with a data-capable USB-C
cable. Quickly press and release the reset button twice (within about
500 milliseconds) to enter UF2 mode; do not hold the button down. macOS should
mount the bootloader as a volume, usually named `XIAO-SENSE`. Find the actual
mount point and verify it contains the bootloader information file:

```sh
ls -1 /Volumes
find /Volumes -maxdepth 2 -name INFO_UF2.TXT -print
```

Use the volume path containing `INFO_UF2.TXT` (the parent directory of the
printed path) when flashing. For example:

```sh
bash scripts/flash-usb.sh target/thumbv7em-none-eabihf/release/heman_sword_sensor "/Volumes/XIAO-SENSE"
```

The script converts the ELF to Intel HEX and then to an nRF52840 UF2 image,
checks the selected volume's `INFO_UF2.TXT`, and streams the image bytes to
`NEW.UF2` without asking macOS to copy extended attributes. Wait for the board
to restart after the write. If the UF2 volume does not appear,
or the bootloader/SoftDevice has been erased or replaced, USB application
flashing is unavailable until a compatible stack and bootloader are restored
over SWD using a supported probe. SWD is also needed to inspect RTT logs emitted
by `defmt-rtt`.

The registration page is **not the last flash page** (that starts at `0xFF000`).
S140 has a conservative **64 KiB RAM reservation** below `0x20010000`;
its configured stack requirement is checked at boot and still needs a real
smoke test. The ELF checker verifies vectors, executable entry/content, load
segments, and reserved-region separation; it cannot prove successful boot.
Storage uses SoftDevice flash operations, not direct NVMC writes while BLE runs.
A single-record erase/write is not power-loss atomic or multi-device storage.
No USB flashing procedure here has been hardware-verified.

## Hardware checks still required

- Confirm IMU identity, stationary gravity/gyro readings and configured scales.
- Measure sampling/fusion timing, including delays during flash operations.
- Exercise BLE reads, subscriptions, commands, queue saturation and reconnects.
- Check NFC reader selection and timeout/open fallback after separate boots.
- Verify registration/update/clear across reboot and injected flash failures.
- Check physical LED direction, terminal frames, MotionStop staying off,
  logic levels, full-load current and temperature with current limiting.

No simulator was added. [Wokwi's supported hardware](https://docs.wokwi.com/getting-started/supported-hardware)
does not include this nRF52840 target; a different-MCU LED demo would not validate
NFCT, S140, flash mapping or board wiring. Prefer deterministic host tests, then
the real-board checks above.
