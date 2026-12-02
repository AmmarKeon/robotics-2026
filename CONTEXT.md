# Robot arm: working context

The current state of the arm: hardware, calibration, limits, firmware, tools and open problems.
Read this before touching the arm. **How we got here** (every test, result and mistake) is in [HISTORY.md](HISTORY.md).
**How to drive it with the keyboard** is in [KEYBOARD_CONTROL.md](KEYBOARD_CONTROL.md).

Goal: a pen glued to the gripper draws **shapes** (lines, squares, circles, polygons) on paper (target A4; currently a notebook about 30% smaller).

Last updated: 2026-12-02.

## Current status (end of this stage)

| Area | State |
|---|---|
| Firmware `arm_draw/arm_draw.ino` | Uploaded and working. 34 no-motion self-tests pass. |
| Channels, directions, limits | All six joints identified and tested (see [Joints](#joints)). |
| Pen | Glued to the gripper. **The gripper servo stays off.** |
| Touch / pen-down | Touch detection by supply voltage works for a real press. After the pen was refitted, the paper is just past elbow 108 (shoulder 120, tilt 48). |
| Keyboard teach + replay (`teach.py`) | Works on the arm: 9 trajectories played with every move accepted. 6 points saved in `teach_points.json`. |
| Inverse-kinematics drawing (`draw.py`) | Plans line/rect/circle/polygon in dry runs. **Not used on paper yet**: a model "lift" test pushed the pen down, so a sign/offset in the model is still wrong for vertical moves. |
| Power | Servos run from the Mega 5V / USB (user's choice). Holding is fine; motion dips the supply to ~4.4 V. |
| Git | Not set up yet. `.gitignore` is ready. |

## Hardware

| Part | Details |
|---|---|
| Arm | Lampatronics "Robotic Arm 5 DOF (Full Kit With Motor)", SKU 39704, 3D printed, based on the HowToMechatronics "DIY Arduino Robot Arm" design. 6 servos = 5 joints + gripper |
| Big servos | 3x MG995: base, shoulder, elbow |
| Small servos | 3x MG90S: wrist twist, wrist tilt, gripper |
| Controller | Arduino Mega 2560, USB on **COM5** |
| Servo driver | PCA9685 16-channel PWM board, I2C address **0x40**. SDA -> Mega pin 20, SCL -> pin 21, VCC -> Mega 5V, GND -> Mega GND |
| Servo power | From the Mega 5V / USB (see [Power](#power)) |
| Arduino tooling | Arduino IDE at `C:\Program Files\Arduino IDE`. Its command-line tool does compile/upload: `C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`, board `arduino:avr:mega`, core arduino:avr 1.8.7 |
| Arduino libraries | Adafruit PWM Servo Driver Library 3.0.3 (+ Adafruit BusIO 1.17.4) |
| Python | `venv\` (Python 3.12.4), `pyserial 3.5` (`requirements.txt`) |

## Joints

Index = position in the `A` command, `J i`, `E i`. Channel = PCA9685 output, verified one channel at a time.

| i | Joint | Ch | Servo | Pulse for 0..180 deg | HOME | Min | Max | Larger angle means |
|---|---|---|---|---|---|---|---|---|
| 0 | base | 1 | MG995 | 500..2500 us | 90 | 55 | 135 | arm turns **left** (seen from behind the arm) |
| 1 | shoulder | 4 | MG995 | 500..2500 us | 135 | 120 | 150 | lower segment tilts **back** (toward vertical; pen comes toward the base) |
| 2 | elbow | 6 | MG995 | 500..2500 us | 90 | 60 | 140 | forearm goes **down** |
| 3 | wrist twist | 8 | MG90S | 500..2400 us | 90 | 45 | 135 | gripper rotates (direction not needed so far) |
| 4 | wrist tilt | 10 | MG90S | 500..2400 us | 90 | 30 | 135 | pen tip goes **up** |
| 5 | gripper | 12 | MG90S | 500..2400 us | 90 | 60 | 120 | **pen glued: never switch this servo on** |

Reference angles:
- base 90 = straight ahead.
- shoulder ~150 = lower segment vertical; 135 = about 15 deg forward (from a side photo, +-5 deg).
- elbow 90 = forearm level when the shoulder is at 135; ~15 = forearm straight in line with the lower segment (fully straight arm: wire danger).
- tilt 90 = gripper in line with the forearm.
- HOME (the `E` start pose) = lower segment ~15 deg forward, forearm level, gripper straight. The arm holds this pose by itself.

Notes:
- Pulse ranges are datasheet-typical, not measured per servo. A 55 deg shoulder command gave roughly 45-60 deg of real motion, so the scale is about right.
- **Servos give no position feedback.** The board only knows the angle it last commanded. A pose set by hand can't be read.
- The channels the user first listed (1, 4, 6, 7, 9, 11) were right for the big servos but **wrong for the small ones** (they are on 8, 10, 12).

## Limits and why

| Limit | Value | Reason |
|---|---|---|
| base right | 55 | at 45 the wires went tight |
| base left | 135 | tested, wires loose |
| shoulder forward | 120 | at ~110 a servo plug was pulled out and the arm fell limp (short wires) |
| shoulder back | 150 | vertical; going further leans the arm backwards |
| elbow up | 60 | below this the arm heads to fully straight and vertical (~15), which the wires can't take |
| elbow down | 140 | not tested further |
| tilt | 30 - 135 | lowered to 30 so the pen can point down at the paper |
| twist | 45 - 135 | not tested further |
| gripper | off | pen glued |

**Weight.** The firmware refuses any pose, or any point on the way to it, that puts more gravity torque on the shoulder, elbow or wrist tilt than it held in tests without strain:

| Servo | Tested OK (model, g*cm) | Limit (`TAU_MAX`) |
|---|---|---|
| shoulder | 2666 (shoulder 110, forearm level) | 2800 |
| elbow | 1410 (forearm level) | 1500 |
| wrist tilt | 300 (gripper level) | 320 |

The real breaking point was never reached. Loads at known poses: HOME = 70 / 94 / 94 %, drawing pose 90 / 120 / 108 / 90 / 48 = 75 / 67 / 24 %. The original designer added a **rubber band at the shoulder** to help that servo; worth copying.

## Geometry and models

### Dimensions (`arm_geometry.json`)

| What | Value | Source |
|---|---|---|
| table -> shoulder pivot (h0) | 13 cm | **estimate** (photo, PCA9685 board as scale, +-15%) |
| base axis -> shoulder pivot, horizontal (d0) | 0 cm | assumed |
| shoulder pivot -> elbow pivot (L1) | **13 cm** | measured ("shoulder") |
| elbow pivot -> wrist-tilt pivot (L2) | **12.5 cm** | measured ("elbow" 9 + "wrist" 3.5) |
| wrist-tilt pivot -> pen tip (L3) | **17.5 cm** | measured: wrist joint -> pen grip 10.5 + grip -> tip 7. Pen 14 cm long, glued in line |
| shoulder vertical | servo 150 | photo |
| forearm in line with lower segment | elbow servo 15 | from the photo pose |
| gripper in line with forearm | tilt servo 90 | photo |

Neither the product page nor the original HowToMechatronics article lists dimensions (they are only in the paid 3D files), so the lengths come from the user's ruler.

### Angle conventions (same in firmware and `kinematics.py`)

Link angles from vertical-up, positive = leaning forward:
- `a1 = 150 - shoulder` (lower segment)
- `a2 = a1 + (elbow - 15)` (forearm)
- `a3 = a2 + (90 - tilt)` (pen; 180 = pointing straight down)

So the pen angle is the sum of the three joints: **to keep the pen angle, tilt changes by (elbow change - shoulder change)**. `teach.py`'s pen-lock and the touch tools use this.

### Firmware weight model

Same angles, masses estimated (upper arm 100 g at 6 cm, forearm 60 g at 6 cm, wrist + gripper + pen 60 g at 5 cm), L1 13, L2 12.5. `T` prints the load for any pose without moving.

### Kinematics model (`kinematics.py`)

Frame: origin on the paper under the base axis, x straight ahead, y left, z up (cm). `forward()` = joint angles -> pen tip; `inverse()` = pen tip + pen angle -> joint angles (refuses unreachable points and joint-limit violations).

Check against reality: at the touch pose 90 / 120 / 113.5 / 53.5 the model puts the pen **0.4 cm** from the paper and **20.8 cm** out from the base axis, pen 15 deg off vertical. But:
- a model "lift the pen 1 cm" move made the pen **press harder**, so something is still off for vertical motion (a sign, or the shoulder/elbow reference angles);
- a 25 deg base sweep drew a line the user measured at 3-4 cm, while 20.8 cm out predicts ~9 cm.

**Treat the model as not calibrated.** `draw.py` has not drawn on paper yet.

## Firmware (`arm_draw/arm_draw.ino`)

Serial 115200 baud, one command per line, exactly one reply line per command (`OK ...` / `ERR ...`). All servos start **limp** after power-up or reset.

| Command | Does |
|---|---|
| `E` | switch on all joints at HOME, one at a time (checks HOME against the weight limit). **Don't use with the pen glued: it also switches the gripper on.** |
| `E i [deg]` | switch on only joint i, at HOME or at `deg` (range-checked). Use this with the pen glued (joints 0-4) |
| `A b s e tw ti g` | move all 6 joints (degrees). Joints that are off must be given their current angle |
| `J i deg` | move one joint (must be on) |
| `V dps` | peak speed of the joint that moves furthest, 1..120 (default 30) |
| `M 0` / `M 1` | easing off / on. `M 1` (default): slow start and stop. `M 0`: constant speed, for streams of small moves (trajectories) |
| `P` | `POS b s e tw ti g EN 111110 GUARD 1` (angles, which joints are on, weight guard) |
| `T [6 angles]` | estimated gravity load of the current or given pose (% of limit and g*cm) |
| `B` | `VCC <mV now> MIN <lowest since last B>`: the Mega's 5V, read with its internal 1.1 V reference (+-10% absolute, drops reliable) |
| `G 0` / `G 1` | weight guard off / on (off only for calibration with the arm supported; resets to on) |
| `R ch us` | raw pulse on any channel 0..15 (500..2500 us, 0 = off). Wiring checks only; bypasses limits |
| `X` | release all servos |
| `!` | emergency stop: works in the middle of a move; releases everything |

Errors: `ERR args`, `ERR number`, `ERR range <joint> <min>..<max>`, `ERR load <joint> <%>`, `ERR load home <joint>`, `ERR not_enabled [joint]`, `ERR too_long`, `ERR unknown`, `ERR stopped`.

Motion: all joints start and finish together (straight line in joint space, **not** in space). Moves block: the reply comes when the move is done. With easing a move takes about 1.57 x distance / V.

At start-up the sketch turns every PCA9685 channel off **before** initialising it (the chip keeps its outputs across an Arduino reset).

Upload (stop `tools/arm_bridge.py` first, it holds COM5; **the upload resets the board and the arm goes limp**):

```powershell
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn arduino:avr:mega -u -p COM5 arm_draw
.\venv\Scripts\python.exe tools\selftest_nomotion.py COM5
```

## Power

Measured with `B`:

| Situation | Mega 5V |
|---|---|
| all servos off | 4.96-4.98 V |
| holding the start pose | 4.77-4.83 V |
| switch-on jumps from a far-away pose | down to 4.0 V |
| switch-on with the arm placed near HOME by hand | 4.69 V |
| moves at V 20 without / with easing | 4.40 V / 4.50 V |
| pen pressing hard into the paper | 4.2-4.3 V steady |

Holding is fine on USB power; motion dips the supply and makes moves slightly jerky. The original design used an external 5 V >= 2 A supply. A separate 5-6 V, 5 A+ supply on the PCA9685 green terminal (removing the Mega 5V -> V+ link, keeping GND shared) would remove the dips. The user prefers the current setup for now.

## Start-up and shut-down (pen glued)

1. The arm is folded when stored. **Opening the serial port resets the Mega and all servos go limp**: support the arm whenever a script connects or the sketch is uploaded.
2. Start the persistent connection so later scripts don't reset the board: `.\venv\Scripts\python.exe tools\arm_bridge.py COM5` (leave it running).
3. **Place the arm by hand close to the angles the board has stored** (after a reset: HOME 90 / 135 / 90 / 90 / 90). The servos jump to the stored angles when switched on.
4. Switch on joints **0-4 only**: `teach.py` key `e`, or `E 0 ..` ... `E 4 ..` (never plain `E`).
5. Shut down: support the arm, send `X` (or Space in `teach.py`), then fold it.

## Tools

| File | Use | Safe with the pen glued? |
|---|---|---|
| `teach.py` | keyboard steering, `p` registers points, `t` plays a trajectory ([guide](KEYBOARD_CONTROL.md)) | yes (never moves the gripper) |
| `draw.py` | shapes with inverse kinematics (`--dry` plans only) | yes, but the model isn't calibrated |
| `kinematics.py` + `arm_geometry.json` | arm model; run `kinematics.py` for a self-check | (no arm) |
| `tools/arm_bridge.py` | keeps one serial connection open, relays commands over local TCP 8765 | yes |
| `tools/arm_send.py` | send commands through the bridge (`"~1.5"` = pause) | yes |
| `tools/pen_touch.py` | lower the pen (elbow + tilt together) until the supply dips | yes |
| `tools/calib_radial.py` | contact pose for several shoulder angles -> `drawing_calib.json` | yes |
| `tools/selftest_nomotion.py` | 34 firmware checks that never move a servo | yes |
| `tools/break_test.py` | step one joint, log load and supply, stop on strain | yes |
| `tools/wiggle.sh` | wiggle raw channels | **no** if a gripper channel is included |
| `tools/i2c_probe/` | read-only I2C scan and PCA9685 register dump (separate sketch, replaces `arm_draw` on the board) | yes (no motion) |
| `tools/serial_read.py` | print what the board sends for N seconds | yes |
| `arm_console.py` | simple interactive console (resets the board on connect) | careful: don't type plain `E` |
| `tools/first_motion.py`, `tools/power_test.py`, `tools/channel_id.py` | early tests | **no: they switch on all 6 joints including the gripper** |
| `backup/arm_draw_original.ino` | the first sketch (broken: pasted twice, 5 servos) | - |

Data files:
- `teach_points.json`: points registered in `teach.py` (joint order base, shoulder, elbow, twist, tilt, gripper).
- `drawing_calib.json`: output of the **first** toward/away calibration run, **unreliable** (the pen was already pressing during that run; see HISTORY.md).

## Known problems and next steps

1. **Kinematics model for vertical moves** is wrong somewhere ("lift" pressed harder). Next: with the pen in the air, move shoulder, elbow and tilt one at a time by a few degrees and note whether the tip goes up/down/toward/away; compare with `kinematics.forward()`; fix the sign or reference angle; then re-check at two touch poses.
2. **Base radius mismatch** (model 20.8 cm vs 3-4 cm line for 25 deg). Measure the distance from the base centre to the pen tip at the drawing pose with a ruler.
3. **Pen-down height after the refit**: run `tools/pen_touch.py 0.5 0.5 150` from a free pose at shoulder 120 to find the exact contact (paper is just past elbow 108, tilt 48).
4. **First real `draw.py` shape**: a 6 cm line across, then a rectangle, inside the user's area: at most 7.5 cm left/right and about 4 cm toward/away from the base, shapes placed toward the base (`--offset -1.5 0`) because the shoulder is at its forward limit.
5. Hardware (optional): rubber band at the shoulder, servo extension leads / glue on the plugs (wire length is the main limit), separate servo power supply.
6. Commit to GitHub (not done yet).
