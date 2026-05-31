# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repository is

APPL110 is a college final-project workspace for an **ELEGOO Smart Robot Car V4.0** plus its companion **ESP32-WROVER camera module**. It is an embedded/Arduino C++ codebase (no host build system, package manager, or test runner). All "code" is Arduino sketches (`.ino`) and supporting `.cpp`/`.h` libraries that are compiled and flashed onto microcontrollers via the Arduino IDE / `arduino-cli`.

There are two distinct microcontrollers, each with its own firmware:

- **Arduino UNO (ATmega328P, AVR)** — drives the motors, servo, ultrasonic sensor, line-tracking IR array, RGB LED, MPU6050 IMU, and IR remote. This is the car's "brain."
- **ESP32-WROVER** — runs a Wi-Fi camera web server and acts as a bridge: it relays JSON commands from a phone app over a TCP socket to the UNO via a hardware serial link (`Serial2`).

## Repository layout — four independent firmware targets

Each top-level directory (and the loose `originlCode` file) is a *separate, standalone* program. They share copied-in library files (`MPU6050*`, `I2Cdev*`, `IRremote*`, `ArduinoJson-v6.11.1.h`, `DeviceDriverSet_xxx0.*`, `ApplicationFunctionSet_xxx0.*`) rather than referencing a shared location, so **the same-named file can differ between directories** — always edit the copy inside the target you are building, never assume they are identical.

- **`originlCode`** — A loose file (no extension) containing a self-contained, hand-written simplified UNO sketch ("Cam Buddy"). It bypasses the `DeviceDriverSet`/`ApplicationFunctionSet` abstraction and talks to pins directly. Pin map and IR codes here **differ from the stock ELEGOO firmware** (e.g. motor STBY on pin 3, pan/tilt servos on 10/11, NEC IR codes like `0xFF629D`). This is the custom project code; treat it as the primary deliverable to extend.
- **`AllActionsDemo/`** — A custom demo sketch built *on top of* the ELEGOO `DeviceDriverSet`/`ApplicationFunctionSet` drivers. Cycles through timed demos (movement, servo scan, ultrasonic, line-tracking, IMU, obstacle avoidance, follow mode) and adds an IR-controlled phone-stand tilt servo on pin 11. Uses non-blocking `millis()` step timing.
- **`SmartRobotCarV4.0_V1_20230201/`** — The **stock ELEGOO factory firmware** for the UNO (comment-stripped in this repo). The `loop()` is a flat dispatch of `ApplicationFunctionSet_*` and `CMD_*` methods. Vendor `README.txt` (Chinese) notes its lineage. Bundled `addLibrary/*.zip` are the required Arduino libraries (FastLED, IRremote, NewPing, pitches).
- **`ESP32_CameraServer_AP_20220120/`** — The ESP32 camera + Wi-Fi access-point firmware. Hosts the camera web UI and the TCP socket bridge to the UNO.

## Architecture: the two-layer driver pattern (ELEGOO firmware)

Both `AllActionsDemo` and `SmartRobotCarV4.0_V1_20230201` follow ELEGOO's layered design. Understanding this is the key to working in those directories:

- **`DeviceDriverSet_xxx0.{h,cpp}`** — Hardware abstraction layer. One C++ class per peripheral: `DeviceDriverSet_Motor`, `DeviceDriverSet_Servo`, `DeviceDriverSet_ULTRASONIC`, `DeviceDriverSet_ITR20001` (line tracking), `DeviceDriverSet_RBGLED` (FastLED), `DeviceDriverSet_Key`, `DeviceDriverSet_Voltage`. **All pin assignments are `#define`d inside this header** — this is the single source of truth for the stock pin map (motor PWMA/PWMB = 5/6, AIN1/BIN1 = 7/8, STBY = 3; line sensors on A0/A1/A2; voltage on A3; RGB LED on 4; key on 2).
- **`ApplicationFunctionSet_xxx0.{h,cpp}`** — Behavior/orchestration layer. Owns the global `Application_FunctionSet` instance, holds shared sensor state (volatile `UltrasoundData_cm`, `TrackingData_*`, etc.) and mode flags, and implements high-level behaviors (`Follow`, `Obstacle`, `Tracking`, `Rocker`, `Standby`) plus the serial-command handlers (`CMD_*`).
- Driver instances (`AppMotor`, `AppServo`, `AppULTRASONIC`, `AppMPU6050getdata`) are defined as globals and pulled into sketches via `extern`.

`DeviceDriverSet_Motor_control(direction_A, speed_A, direction_B, speed_B, controlED)` is the central movement primitive: `direction` is a boolean per side, `speed` is 0–255 PWM, and `controlED` (`0x01`) gates the STBY enable.

## Serial / Wi-Fi command protocol (JSON)

The phone app → ESP32 → UNO control path uses **ArduinoJson v6** messages framed by `{`…`}`.

- The ESP32 (`ESP32_CameraServer_AP_20220120.ino`) accepts a TCP client on port 100, buffers characters between `{` and `}`, treats `{Heartbeat}` specially, and forwards everything else verbatim to `Serial2` (RX=33, TX=4) toward the UNO.
- The UNO parses commands in `ApplicationFunctionSet_SerialPortDataAnalysis()` (`ApplicationFunctionSet_xxx0.cpp`, ~line 1688). The schema: `"N"` = command number (selects behavior), `"H"` = serial/echo id, and `"D1".."D4"` / `"T"` = command-specific data/timer fields. Example: `N:1` is motor control (`D1`=motor select, `D2`=speed, `D3`=direction); `N:4` is per-side speed; `N:5` is servo; the `102` command added `D2` car-speed control (see vendor `README.txt`).

When adding a new remote command, you must touch both ends: a `case` in the UNO's `SerialPortDataAnalysis` switch (and a matching `CMD_*` handler), and ensure the ESP32 bridge passes the frame through unchanged.

## Building, flashing, and running

There is **no `make`, `npm`, lint, or test command** — this is Arduino firmware. Build = compile-and-upload to hardware. The committed `.vscode/arduino.json` files (for the Arduino VS Code extension) record the expected toolchain config; reproduce them with `arduino-cli`:

- **UNO sketches** (`AllActionsDemo`, `SmartRobotCarV4.0_V1_20230201`): board FQBN `arduino:avr:uno`.
  ```
  arduino-cli compile --fqbn arduino:avr:uno <SketchDir>
  arduino-cli upload  --fqbn arduino:avr:uno -p <PORT> <SketchDir>
  ```
- **ESP32 camera sketch**: board FQBN `esp32:esp32:esp32`. **Critical** non-default options (from `Notes.txt` / `arduino.json`): Partition Scheme = **Huge APP (3MB No OTA/1MB SPIFFS)** and **PSRAM enabled**, else the camera build fails or the device won't boot.
  ```
  arduino-cli compile --fqbn esp32:esp32:esp32:PSRAM=enabled,PartitionScheme=huge_app,FlashSize=4M <SketchDir>
  ```
- Serial monitor baud is **9600** for the UNO sketches (`Serial.begin(9600)`).
- Arduino requires the sketch's main `.ino` to share the name of its containing folder. The `arduino.json` files reference older sketch filenames (e.g. `..._20201229.ino`); the actual `.ino` is named after the current folder — build against the real file.

Required libraries for the stock firmware are vendored as zips in `SmartRobotCarV4.0_V1_20230201/addLibrary/` (FastLED, IRremote, NewPing, pitches); install these into the Arduino libraries folder before compiling. `MPU6050`, `I2Cdev`, and `ArduinoJson` are copied directly into each sketch folder.

## Conventions and gotchas specific to this codebase

- **Pin maps are not universal.** `originlCode` uses a different, hand-rolled pin/IR mapping than the `DeviceDriverSet` header. Confirm which file defines the pins for the target you're editing before changing wiring assumptions.
- **IR remote codes appear in two formats.** `originlCode` uses raw NEC hex (`0xFF629D`); `AllActionsDemo` uses decimal long values (`16716015UL`) and pairs them (`_A`/`_B`) to tolerate repeat/alternate frames. Match the existing format in the file.
- The stock UNO firmware uses the **watchdog timer** (`wdt_enable(WDTO_2S)` + `wdt_reset()` each loop). Any long blocking code added to that `loop()` must reset the watchdog or the board will reset.
- Prefer **non-blocking `millis()` step machines** (as in `AllActionsDemo`) over long `delay()` chains when extending behavior, to keep IR/serial polling responsive.
- The ESP32 AP SSID/password are hard-coded in `CameraWebServer_AP.h` (`"APPL-110 Group 5"`, open network).
- `.hex` and `.bin` files committed alongside sketches are prebuilt artifacts; regenerate them from source rather than editing.

## Git workflow

Active development branch for documentation work is `claude/claude-md-docs-8Qlbm`. The repo's default branch is `main`. The GitHub remote is `MickyykciM/appl110`.
