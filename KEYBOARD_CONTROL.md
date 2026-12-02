# Moving the arm with the keyboard

How to steer the arm with keys, register points, and play them back as a trajectory, using `teach.py`.
For calibration values and the reasons behind each limit, see [CONTEXT.md](CONTEXT.md).

## Before you start

1. **Arduino plugged in** (USB, COM5) with the current `arm_draw` sketch on it.
2. **Support the arm.** Every servo starts limp after a reset, and opening the serial port resets the board.
3. **Place the arm by hand close to the angles the board has stored**, so nothing jumps when the joints switch on. After a reset the stored angles are the start pose:
   - base 90 (straight ahead)
   - shoulder 135 (lower segment about 15 deg forward of vertical)
   - elbow 90 (forearm level)
   - twist 90, tilt 90 (gripper in line with the forearm)
   - **gripper: never switched on** (the pen is glued to it)

## Starting the program

Open a terminal in `A:\Coding\robotics_shrouq` and run:

```powershell
.\venv\Scripts\python.exe teach.py
```

Options:

| Option | Does |
|---|---|
| `--load` | start with the points saved last time (`teach_points.json`) |
| `--plan` | only print the trajectory of the saved points, don't connect to the arm |

**Connection:** if `tools\arm_bridge.py` is already running, `teach.py` talks through it and the board is **not** reset. Otherwise `teach.py` opens COM5 itself, which **resets the board: the arm goes limp**. Only one program can hold COM5 at a time; close the Arduino IDE's Serial Monitor first.

To run the bridge yourself, in a second terminal (leave it open):

```powershell
.\venv\Scripts\python.exe tools\arm_bridge.py COM5
```

Then press **`e`** in `teach.py` to switch the joints on (base, shoulder, elbow, twist, tilt, one at a time at their stored angles; the gripper stays off).

## Keys

### Moving the joints

| Keys | Joint | What you see |
|---|---|---|
| `a` / `d` | base | arm turns **left** / **right** (seen from behind the arm) |
| `w` / `s` | shoulder | lower segment tilts **back** (toward vertical, pen comes toward the base and up) / **forward** |
| `r` / `f` | elbow | forearm **up** / **down** |
| `u` / `j` | wrist tilt | pen tip **up** / **down** |
| `z` / `c` | wrist twist | gripper rotates one way / the other |

Each press moves one step, quickly (steering always runs at 15 deg/s). **Holding a key** adds the repeats into one bigger move (up to 10 steps), so the arm stops as soon as you let go.

**When a key seems to do nothing, a joint is at its limit.** The end of the status line says which, for example `limit: tilt 135` or `limit: shoulder 120`. Move the other way, or use another joint. With pen-lock on, the elbow keys also need the tilt to move: if the tilt is at its limit, only the elbow moves and the pen angle changes. A pose that would overload a servo is refused with `ERR load ...`.

### Step size and speed

| Keys | Does | Values |
|---|---|---|
| `[` / `]` | smaller / bigger step per key press | 0.25, 0.5, **1**, 2, 5 degrees |
| `-` / `=` | slower / faster **trajectory** (what `t` plays) | 2, 3, **5**, 8, 12, 20, 30 degrees per second |

Bold = the value at start. Steering speed doesn't change with `-` / `=`. Use 0.25-0.5 deg steps near the paper: at the drawing pose 1 deg of base moves the pen about 3.6 mm.

### Keeping the pen angle

| Key | Does |
|---|---|
| `k` | **pen-lock** on/off (starts **on**) |

With pen-lock on, the shoulder and elbow keys also move the wrist tilt so the pen keeps its angle to the paper:
- shoulder back by `d` -> tilt down by `d`
- elbow down by `d` -> tilt up by `d`

Turn it off (`k`) when you want to change the pen angle itself with `u` / `j`.

### Registering points and running the trajectory

| Key | Does |
|---|---|
| `p` | **register** the current pose as the next point (saved to `teach_points.json` right away) |
| `t` | **run the trajectory** through all points, in order (needs **at least 2 points**). **Space** or **Esc** stops it |
| `m` | trajectory shape: **smooth** curve through every point (start) / **straight** lines between points |
| Backspace | delete the last point |
| `n` then `n` | delete all points (press twice to confirm) |

When you press `t`:
1. The arm moves slowly (eased) to the first point. So after steering away, `t` first brings the arm back to point 1: that's expected.
2. It then follows the path at the current speed, all joints moving together, at constant speed (the sketch's `M 0` mode).
3. The path goes exactly through every registered point; between points it is sampled so no joint moves more than about 1 degree per step.

### Power and safety

| Key | Does |
|---|---|
| **Space** | **emergency stop**: stops the current move and releases every servo |
| `x` | release all servos (the arm goes limp: support it first) |
| `e` | switch joints back on at their stored angles (gripper stays off) |
| `h` | show the key list |
| `q` | quit (points stay saved) |

Pulling the USB cable also stops everything immediately.

## The status line

```
ba   90.0 sh  120.0 el  108.0 tw   90.0 ti   48.0 gr   90.0 | on 111110 | step 1 | traj speed 5 | pen-lock ON | smooth | points 3 | limit: tilt 135
```

| Part | Meaning |
|---|---|
| `ba sh el tw ti gr` | base, shoulder, elbow, twist, tilt, gripper angles (degrees, as commanded) |
| `on 111110` | which joints are powered (1 = holding), same order; the last 0 is the gripper |
| `step`, `traj speed` | step size per key press, and the trajectory speed for `t` |
| `pen-lock` | whether shoulder/elbow keys also correct the wrist |
| `smooth` / `lines` | trajectory shape for `t` |
| `points` | how many points are registered |
| last part | messages: a joint at its limit, a refused move, `registered #N`, ... |

The angles are what the script **commanded**. The servos can't report their real position, so if a joint is pushed or slips, the display won't know.

## Joint limits

| Joint | Range (deg) | Why |
|---|---|---|
| base | 55 - 135 | wires go tight at 45 (right) |
| shoulder | 120 - 150 | below ~110 a servo plug was pulled out (short wires) |
| elbow | 60 - 140 | below 60 the arm heads to fully straight and vertical (wires) |
| twist | 45 - 135 | not tested further |
| tilt | 30 - 135 | lowered so the pen can reach the paper |
| gripper | stays off | pen is glued |

The sketch also refuses poses where gravity would overload a servo (weight check), even inside these ranges.

## Example: drawing a square by teaching 4 corners

1. Start `teach.py`, press `e`, and bring the pen just above the paper with `r`/`f` (elbow) and `w`/`s` (shoulder).
2. Lower carefully with 0.25 deg steps (`[` a few times) until the pen just touches.
3. Press `p` (corner 1).
4. Move to the next corner (`a`/`d` sideways, `w`/`s` + `r`/`f` toward or away from the base), keep the pen touching, press `p`. Repeat for corners 2, 3, 4.
5. Move back to corner 1 and press `p` again so the square closes.
6. Press `m` once to switch to **straight lines** (sharp corners), set a slow speed with `-`, then press `t`.

To lift the pen between shapes, register a point slightly above the paper before moving on, and another one above the next start.

## If something goes wrong

| Problem | What to do |
|---|---|
| The arm jumps hard when pressing `e` | The arm was far from the stored angles. Press `x`, support it, place it closer (see the status line), press `e` again. |
| A servo buzzes / the pen presses hard into the paper | Back off with `r` (elbow up) or `u` (tip up), or press Space. A pressing pen makes the servos strain. |
| A key only works once / `limit: ...` | That joint is at its limit; move it the other way or use another joint. |
| `ERR range ...` | That joint is at its limit; move another joint instead. |
| Pressing `t` undoes my moves | `t` always starts by going to point 1. Register at least 2 points first. |
| Moves feel slow / lag behind the keys | Update `teach.py` (steering now runs at 15 deg/s and merges held keys). |
| `ERR load ...` | The pose is too heavy for that servo; bring the arm back toward vertical (`w`). |
| `ERR not_enabled ...` | Press `e` to switch the joints on. |
| "No bridge running: opening COM5 directly" | The board just reset and the arm went limp. Expected without the bridge. |
| Nothing responds | Another program holds COM5 (Arduino IDE Serial Monitor, another script). Close it and restart. |
