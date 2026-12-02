# robotics_shrouq: 5-DOF arm that draws

A 3D-printed 5-DOF robot arm (Lampatronics kit, HowToMechatronics design: 3x MG995 + 3x MG90S) driven by an Arduino Mega 2560 through a PCA9685 servo board, with a pen glued to the gripper to draw shapes on paper.

## Documents

| File | What's in it |
|---|---|
| [CONTEXT.md](CONTEXT.md) | **Start here.** Current state: wiring, every joint's channel / direction / limits, calibration, firmware commands, tools, known problems, next steps |
| [KEYBOARD_CONTROL.md](KEYBOARD_CONTROL.md) | How to steer the arm with the keyboard, register points and play trajectories (`teach.py`) |
| [HISTORY.md](HISTORY.md) | Everything that was done, run and tried, with results and lessons |

## Layout

| Path | Contents |
|---|---|
| `arm_draw/arm_draw.ino` | Arduino sketch (serial command protocol, limits, weight guard, smooth moves) |
| `teach.py` | keyboard teach and replay |
| `draw.py`, `kinematics.py`, `arm_geometry.json` | inverse-kinematics shape drawing (not calibrated yet) |
| `tools/` | bridge (persistent serial connection), self-test, touch detection, calibration and test scripts |
| `teach_points.json`, `drawing_calib.json` | saved points / calibration data |
| `backup/` | the original, broken sketch |

## Quick start (Windows)

```powershell
python -m venv venv
.\venv\Scripts\pip install -r requirements.txt
# Arduino library: "Adafruit PWM Servo Driver Library" (Library Manager, or arduino-cli lib install)
# upload the sketch (the arm goes limp: support it)
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn arduino:avr:mega -u -p COM5 arm_draw
.\venv\Scripts\python.exe tools\selftest_nomotion.py COM5
# keep one connection open, then steer
.\venv\Scripts\python.exe tools\arm_bridge.py COM5
.\venv\Scripts\python.exe teach.py
```

Read the start-up procedure in [CONTEXT.md](CONTEXT.md#start-up-and-shut-down-pen-glued) first: the gripper must never be switched on while the pen is glued, and the arm goes limp whenever the board resets.
