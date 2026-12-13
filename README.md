# lord_of_the_bots

ESP32 firmware for a **Lord of Robots (LoR) MiniBot** built for the **Sector Siege** 2026 game. The robot is driven by a Bluetooth gamepad and has three timed "autonomous" routines.

Board: [LoR Core V3 (ESP32) datasheet](https://cdn.shopify.com/s/files/1/0705/1755/5499/files/LoR_Core_V3_Engineering_Datasheet_1.pdf?v=1787775063)

Reprogrammable board buttons: A = GPIO35, B = GPIO39, C = GPIO38, D = GPIO37.

> **Status:** syntax-checked only. Driving over Bluetooth, arming and the boost/slow modes were tried on the real robot. The routines and the flipper have **not** been tested on hardware, and all routine timings are guesses. Test with the wheels off the ground first.

## Files

| File | What it is |
| --- | --- |
| `autonomous_v1.ino` | The robot firmware: Bluetooth gamepad drive, arming/failsafe, speed modes, flipper, and 3 timed routines. |

## Setup

1. In the Arduino IDE, add this line to *File > Preferences > Additional boards manager URLs*:
   `https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json`
2. *Tools > Board > Boards Manager*: install **esp32_bluepad32** 4.1.0 (or newer). This is the Bluepad32 gamepad library bundled with an ESP32 core. Do not install Bluepad32 from the Library Manager.
3. Arduino needs a sketch to live in a folder with the same name, so put the file at `autonomous_v1/autonomous_v1.ino`.
4. *Tools > Board > esp32_bluepad32 > ESP32 Dev Module*, pick the COM port, and upload.
5. Open the Serial Monitor at **115200**. You should see `SIEGEBOT BT | PWM=OK ... waiting for controller`.

## Pairing the controller

Put the pad in pairing mode, then wait for `Controller connected` in the Serial Monitor. It reconnects by itself afterwards (press the PS / Xbox button).

- **PS4:** hold SHARE + PS. **PS5:** hold CREATE + PS.
- **Xbox Wireless:** hold the pair button on top.
- **Switch Pro:** hold the sync button on top.

Only the first controller that connects can drive; new pairings are blocked while it is on. To wipe stored pairings, set `FORGET_PAIRED_PADS_ON_BOOT = true`, upload, boot once, then set it back to `false` and upload again.

## Controls

PlayStation names, with Xbox in brackets.

| Input | Action |
| --- | --- |
| PS / Xbox button | Connect the controller |
| **OPTIONS** (Menu) | **Arm** (only with both sticks centred). Rumble means armed |
| **SHARE** (View) | **Disarm**, motors stop |
| Left stick | Drive (up = forward, sideways = turn) |
| Triangle (Y) | Boost mode, 100% output. Press again for normal |
| Cross (A) | Slow mode, 40% output. Press again for normal |
| D-pad up / down | Normal-mode max output, +/- 10% (starts at 30%) |
| D-pad left / right | Choose routine 1, 2 or 3 (the player lights show the number) |
| Square (X) | Start the chosen routine, press again to stop |
| Circle (B) | Fire the flipper by hand |

Light colour (PS pads): red = disarmed, green = normal, purple = boost, blue = slow.

## Routines (timed, no sensors)

The robot has no sensors, so a routine is a fixed script: it only works if you place the robot in the same spot every time, and it drifts with battery level and floor. Tune the numbers in the `R1`, `R2` and `R3` tables near the top of the code. Each step is `{ forward %, turn %, flipper fired, milliseconds }`.

1. **Platform capture:** drive onto a platform, sit 3.5 s (the game needs 3.0 s), back off.
2. **Tile flip:** approach, fire the flipper, reset it, back away.
3. **Endgame park:** drive onto a platform and stay there.

Moving any stick cancels a routine immediately.

## Safety / failsafes

- Boots disarmed with the motors at neutral.
- Losing or switching off the controller stops the motors and disarms the robot. It has to be re-armed after reconnecting.
- Changing the polarity switch (`USER_SW`, GPIO36) while armed disarms the robot.
- Starting a routine needs centred sticks, and any stick movement cancels it.
- A Bluetooth disconnect can take longer to notice than the old 250 ms Wi-Fi timeout. Time it with the wheels raised. For PS4/PS5 pads you can set `INPUT_TIMEOUT_MS = 250` as an extra stop-on-silence watchdog. Leave it at `0` for Xbox pads.
- Sector Siege penalises any robot motion after time 0 (10 points), so stop on time.

## Settings (top of the code)

`SPLIT_ARCADE` (left stick throttle + right stick steering), `INVERT_THROTTLE` / `INVERT_STEERING`, `START_CAP`, `BOOST_CAP`, `SLOW_CAP`, `DEADZONE`, `FLIPPER_SLOT` / `FLIPPER_REST` / `FLIPPER_FIRE`, `INPUT_TIMEOUT_MS`.

The flipper is a **placeholder on motor port 7**. Set `FLIPPER_SLOT` to the port it is really wired to (7-12), or `0` if there is none.

## Hardware map

- Left drive motors: slots 1, 2, 3. Right drive motors: slots 4, 5, 6 (speed-motor ports only, no position servos).
- Output is 50 Hz PWM, 1500 us + 5 us per percent of speed.
- Pins by slot 0-12: `0, 32, 25, 26, 27, 14, 12, 13, 15, 2, 4, 22, 21`.

## Ideas / not built yet

Voice commands (speech-to-text on a phone or laptop sending commands to the robot), distance sensors and a gyro for reliable autonomy, a camera with a vision model, and a web simulation of the Sector Siege arena.
