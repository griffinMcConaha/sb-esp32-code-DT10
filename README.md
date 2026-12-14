# SB ESP32 Dispersion Controller (RAIS)

Firmware for the ESP32 that runs the salt/brine ("SB") spreader on the
Robotic Anti-Icing System (RAIS), a University of Akron ECE senior design
robot (team DT10).

The robot's main STM32 controller tells this board how much salt and brine to
spread, as percentages. This board turns those percentages into analog
setpoints for the spreader drives, switches the spreader's auxiliary outputs,
measures what is actually coming out, and reports back to the STM32.

## Where this fits in the system

RAIS is split across three repositories:

| Repository | Role |
| --- | --- |
| [Senior-Design-Project-DT10](https://github.com/griffinMcConaha/Senior-Design-Project-DT10) | STM32F407 robot controller (state machine, sensors, drive, navigation, LoRa) |
| **sb-esp32-code-DT10** (this repo) | ESP32 salt/brine dispersion controller |
| [robot-lora-server](https://github.com/griffinMcConaha/robot-lora-server) | Node.js backend, path planning, mission control, operator dashboard |

The full system diagram and end-to-end mission flow are in the
[system overview](https://github.com/griffinMcConaha/Senior-Design-Project-DT10/blob/main/docs/SYSTEM_OVERVIEW.md).

```
 STM32F407  --UART4 230400 8N1-->  this ESP32  --DAC-->  salt spinner drive (V1)
 (robot brain) <--FLOW:/STATUS:--             --DAC-->  brine pump drive (V2)
                                              --GPIO--> agitator, thrower, Sabertooth relay, vibration motor
                                              <--pulses-- RPM encoder, brine flow meter
```

During an AUTO mission the STM32 sends `SALT:<p>,BRINE:<p>` for each waypoint
(the percentages come from the mission plan built by the server). This board
does not know about missions, GPS or robot state; it only follows the latest
percentages it was given.

## Hardware

- ESP32 module with the two built-in DAC channels (classic ESP32; the ESP32-S2/S3/C3
  families do not have the same DAC pins). The project's VS Code settings target `esp32`.
- 3.3 V logic UART link to the STM32, with a shared ground.

### Pin map (from `main/board_config.h`)

| ESP32 pin | Direction | Function |
| --- | --- | --- |
| GPIO17 | out | UART1 TX → STM32 UART4 RX (PC11) |
| GPIO16 | in | UART1 RX ← STM32 UART4 TX (PC10) |
| GPIO25 (DAC CH0) | analog out | V1: salt spinner speed setpoint |
| GPIO26 (DAC CH1) | analog out | V2: brine flow setpoint |
| GPIO32 | in (pull-up, interrupt) | RPM encoder pulses (600 pulses per revolution) |
| GPIO33 | in (interrupt) | Brine flow meter pulses |
| GPIO13 | out | Brine agitator enable |
| GPIO12 | out | Salt thrower enable (on automatically while commanded salt > 0%) |
| GPIO14 | out | Sabertooth (drive motor controller) power relay, **switched on at boot** |
| GPIO27 | out | Vibration motor enable (follows the salt thrower) |

GPIO12 is an ESP32 strapping pin. If the board fails to boot with the thrower
circuit connected, that pin is the first thing to check.

## Building and flashing

This is a standard ESP-IDF project (CMake, single `main` component).

- **ESP-IDF version:** the code uses the `dac_oneshot` driver, which needs
  ESP-IDF v5.0 or newer. The repo's VS Code settings were set up with v6.0.
- **Target:** `esp32`.

Command line:

```sh
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```

Or use the ESP-IDF VS Code extension (Build, Flash, Monitor).

A dev container (`.devcontainer/`) based on Espressif's ESP-IDF image is
included if you want a ready-made toolchain.

`sdkconfig` is git-ignored, so a fresh clone builds with ESP-IDF's default
configuration. Nothing in the code relies on a non-default `sdkconfig` option
that we could find.

## How it works

`main/main.c` only calls `dispersion_controller_start()`. Everything else is in
`main/dispersion_controller.c`, which starts four FreeRTOS tasks:

| Task | Period | Job |
| --- | --- | --- |
| `stm32_rx_task` | event-driven | Reassembles CR/LF-terminated lines from UART1 and runs the command parser |
| `rpm_task` | 1 s | Converts encoder pulse count to RPM |
| `flow_task` | 1 s window | Converts flow-meter pulse count to a frequency |
| `main_loop_task` | 150 ms | Writes the DAC outputs, runs the startup gate timer, sends the `FLOW:` telemetry line |

Pulse counts are collected by GPIO interrupts and shared with the tasks under
a spinlock.

### Percent → setpoint math

All constants are in `main/board_config.h`.

1. Each percentage is clamped to 0–100.
2. Salt % maps linearly to a spinner speed of 10–90 RPM. Brine % maps linearly
   to a flow target of 700–1300 (flow-meter units). **0% maps to 0**, not to the
   bottom of the range.
3. The targets are turned into voltages with the bench-calibrated formulas
   - `V1 = (RPM + 99.51) / 58.60`
   - `V2 = (FLOW + 1012.37) / 717.01`
4. Each voltage is clamped to 1.65–3.3 V and written to the DAC as
   `code = V / 3.3 × 255`.

Because of the 1.65 V floor, a 0% command still drives each DAC at about
1.65–1.70 V. Whether that means "stopped" depends on the motor drive the DAC
feeds; this is not documented in the code.

### Telemetry math

- Brine flow in L/min = flow-meter frequency (Hz) / 86.
- Brine mL/min = L/min × 1000 / 60.
- **Salt mL/min is not measured.** It is reported as brine mL/min / 9.

### Startup gate

The spreader refuses to dispense until a startup check has finished, so the
brine can be agitated before pumping:

- `STARTUP_CHECK` runs the brine agitator for 180 s, then unlocks dispensing.
- `STARTUP_BYPASS` (or `s` / `S`) unlocks immediately.
- If neither happens, dispensing unlocks by itself 15 s after boot
  (`STARTUP_UNLOCK_TIMEOUT_MS`).

While locked, `SALT/BRINE/PCT/TEST` commands are answered with
`STATUS:ERROR,STARTUP_REQUIRED` and ignored. The STM32 firmware as committed
sends `STARTUP_BYPASS` at boot.

## UART protocol (STM32 ↔ ESP32)

UART1, 230400 baud, 8N1. Every line ends in `\r\n` (either character on its own
also ends a line). Commands are case-sensitive. Lines longer than 255
characters are dropped with `STATUS:ERROR,OVERFLOW`.

### Commands (STM32 → ESP32)

| Command | Effect | Reply |
| --- | --- | --- |
| `SALT:<p>,BRINE:<p>` | Set salt and brine percentages independently | `STATUS:OK` |
| `PCT:<p>` | Set both salt and brine to the same percentage | `STATUS:OK` |
| `TEST SALT <p>` | Salt at `<p>`%, brine 0% | `STATUS:OK` |
| `TEST BRINE <p>` | Brine at `<p>`%, salt 0% | `STATUS:OK` |
| `STARTUP_CHECK` | Start the 180 s agitation check | `STATUS:OK,STARTUP_CHECK_STARTED` (or `..._RUNNING` if already running) |
| `STARTUP_BYPASS`, `s`, `S` | Skip the startup check | `STATUS:OK,STARTUP_CHECK_BYPASSED` |
| `AGITATOR ON` / `AGITATOR OFF` | Force the brine agitator output | `STATUS:OK,AGITATOR:ON` / `:OFF` |
| `THROWER ON` / `THROWER OFF` | Force the salt thrower output | `STATUS:OK,THROWER:ON` / `:OFF` |
| `RELAY ON` / `RELAY OFF` | Switch the Sabertooth power relay | `STATUS:OK,RELAY:ON` / `:OFF` |
| `VIBRATION ON` / `VIBRATION OFF` | Force the vibration motor output | `STATUS:OK,VIBRATION:ON` / `:OFF` |

`<p>` may be a decimal number. Anything else gets `STATUS:ERROR,BAD_CMD`.

Note that `RELAY OFF` cuts power to the robot's drive motor controller.

### Messages (ESP32 → STM32)

- `STATUS:...` replies listed above, plus these unsolicited ones:
  - `STATUS:OK,STARTUP_CHECK_COMPLETE` when the 180 s check ends
  - `STATUS:OK,STARTUP_TIMEOUT_UNLOCK` when the 15 s auto-unlock happens
  - `STATUS:ERROR,STARTUP_REQUIRED` when a dispense command arrives while locked
- Telemetry, every 150 ms:

  ```
  FLOW:SALT:<salt_ml_min>,BRINE:<brine_ml_min>,RPM:<rpm>,LPM:<brine_l_min>,HZ:<flow_hz>,CMD_SALT:<pct>,CMD_BRINE:<pct>
  ```

  The STM32 parses the first three fields.

The ESP32 also prints human-readable debug lines on its USB console (UART0,
ESP-IDF default 115200) for bench testing.

## Configuration

Everything tunable is in `main/board_config.h`:

- Pin mapping and UART settings
- Spinner RPM range and brine flow range
- Calibration offsets and divisors for V1/V2
- DAC voltage limits
- Flow and RPM conversion factors
- Task periods, stack sizes and buffer sizes
- Startup check duration (180 s) and auto-unlock timeout (15 s)

If you rewire the spreader or recalibrate the drives, this is the only file
that should need to change.

## Files

| File | Contents |
| --- | --- |
| `main/main.c` | ESP-IDF entry point; calls `dispersion_controller_start()` |
| `main/dispersion_controller.c` | All runtime logic: UART parsing, tasks, DAC output, GPIO outputs, telemetry |
| `main/dispersion_controller.h` | Public interface (`dispersion_controller_start`) |
| `main/board_config.h` | Pins, timing, calibration and buffer constants |
| `CMakeLists.txt`, `main/CMakeLists.txt` | ESP-IDF build files |
| `.devcontainer/` | Optional ESP-IDF dev container |

## Known limits

- Salt output is not measured; the reported salt mL/min is derived from brine flow.
- There is no closed-loop control. Setpoints are open-loop from calibration; the
  measured RPM and flow are only reported.
- The calibration constants were measured on the team's bench hardware and will
  need redoing for different drives or pumps.
- The startup gate unlocks on its own after 15 s, so a skipped startup check
  does not block dispensing for long.
- There is no command to read the current state back; the STM32 relies on the
  periodic `FLOW:` line, which includes the commanded percentages.
