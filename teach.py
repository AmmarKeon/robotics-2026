"""Teach and replay: steer the arm with the keyboard, register points with P, and run a smooth
trajectory through all registered points with T.

The servos can't report where they are, so points are the angles this script commanded: steer
the arm to each point with the keys below (moving it by hand while it's on isn't possible, and
moving it while it's off can't be read). Points are saved to teach_points.json after every change.

Run (Windows console):  venv\\Scripts\\python.exe teach.py            (uses tools/arm_bridge.py if it is running)
                        venv\\Scripts\\python.exe teach.py --load     (start with the saved points)
                        venv\\Scripts\\python.exe teach.py --plan     (only print the trajectory of the saved points)
Without a running bridge it opens COM5 itself, which RESETS the board: all servos go limp. Support the arm.

Keys
  a / d   base left / right            w / s   shoulder back / forward
  r / f   elbow up / down              u / j   wrist tilt: pen tip up / down
  z / c   wrist twist + / -
  k       keep pen angle ON/OFF (ON: shoulder and elbow keys also move the wrist so the pen keeps its angle)
  [ / ]   smaller / bigger step        - / =   slower / faster trajectory (steering is always quick)
  p       register the current pose as a point
  t       run the trajectory through all points (needs 2+; Space or Esc stops it)
  m       trajectory shape: smooth curve through the points / straight lines between them
  Backspace  delete the last point     n n    delete all points (press twice)
  e       switch joints on at the current angles (gripper stays off)
  x       release all servos (limp)    Space  emergency stop
  h       this help                    q      quit (points are kept in teach_points.json)
"""
import json
import math
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
POINTS_FILE = os.path.join(HERE, "teach_points.json")
NAMES = ["base", "shoulder", "elbow", "twist", "tilt", "gripper"]
# Same limits as MIN_A / MAX_A in arm_draw/arm_draw.ino (keep in sync)
LIMITS = [(55, 135), (120, 150), (60, 140), (45, 135), (30, 135), (60, 120)]
STEPS = [0.25, 0.5, 1, 2, 5]
SPEEDS = [2, 3, 5, 8, 12, 20, 30]  # trajectory speed (deg/s), changed with - / =
JOG_SPEED = 15                     # speed of key-press moves: fast, so each step finishes quickly
MAX_MERGE = 10                     # a held key adds up to this many steps into one move
TRAJ_MAX_STEP_DEG = 1.0          # trajectory sample spacing (largest joint change per sample)
KEYS = {                         # key: (joint, sign)
    "a": (0, +1), "d": (0, -1),
    "w": (1, +1), "s": (1, -1),
    "r": (2, -1), "f": (2, +1),
    "u": (4, +1), "j": (4, -1),
    "z": (3, +1), "c": (3, -1),
}


# ---------------------------------------------------------------- connection
class Link:
    """Talks to the board through tools/arm_bridge.py if it is running, else opens the port itself."""

    def __init__(self, port="COM5"):
        self.ser = None
        try:
            with socket.create_connection(("127.0.0.1", 8765), timeout=10) as c:
                c.sendall(b"P\n")                     # real command: bridge answers with the pose
                if not c.makefile().readline().startswith("POS"):
                    raise OSError("bridge did not answer")
            self.mode = "bridge"
        except OSError:
            import serial
            print(f"No bridge running: opening {port} directly. The board resets and every servo goes limp.")
            self.ser = serial.Serial(port, 115200, timeout=0.2)
            end = time.time() + 6
            while time.time() < end and self.ser.readline().decode(errors="replace").strip() != "READY":
                pass
            self.mode = "serial"

    def send(self, cmd, timeout=70):
        if self.mode == "bridge":
            with socket.create_connection(("127.0.0.1", 8765), timeout=timeout) as c:
                c.sendall((cmd + "\n").encode())
                return c.makefile().readline().strip()
        self.ser.write((cmd + "\n").encode())
        end = time.time() + timeout
        while time.time() < end:
            line = self.ser.readline().decode(errors="replace").strip()
            if line and line != "STOPPED":
                return line
        return "TIMEOUT"

    def stop(self):
        if self.mode == "bridge":
            return self.send("!")
        self.ser.write(b"!")
        return "sent"


# ---------------------------------------------------------------- trajectory maths
def clamp(q):
    return [min(max(v, lo), hi) for v, (lo, hi) in zip(q, LIMITS)]


def catmull_rom(p0, p1, p2, p3, t):
    """Point on the Catmull-Rom curve between p1 and p2 (passes exactly through every point)."""
    t2, t3 = t * t, t * t * t
    return [0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3)
            for a, b, c, d in zip(p0, p1, p2, p3)]


def trajectory(points, smooth=True, max_step=TRAJ_MAX_STEP_DEG):
    """Joint-space path through all points, sampled so no joint changes more than max_step per sample."""
    if len(points) < 2:
        return [list(p) for p in points]
    path = [list(points[0])]
    for i in range(len(points) - 1):
        p0 = points[max(i - 1, 0)]
        p1, p2 = points[i], points[i + 1]
        p3 = points[min(i + 2, len(points) - 1)]
        span = max(abs(b - a) for a, b in zip(p1, p2))
        n = max(1, math.ceil(span * (1.8 if smooth else 1.0) / max_step))   # curves bulge: sample denser
        for k in range(1, n + 1):
            t = k / n
            q = catmull_rom(p0, p1, p2, p3, t) if smooth else [a + (b - a) * t for a, b in zip(p1, p2)]
            path.append(clamp(q))
        path[-1] = list(p2)            # land exactly on the registered point
    return path


def a_cmd(q):
    return "A " + " ".join(f"{v:.2f}" for v in q)


# ---------------------------------------------------------------- points file
def save_points(points):
    with open(POINTS_FILE, "w") as f:
        json.dump({"joint_order": NAMES, "points": points}, f, indent=1)


def load_points():
    try:
        with open(POINTS_FILE) as f:
            return [list(map(float, p)) for p in json.load(f)["points"]]
    except (OSError, ValueError, KeyError):
        return []


# ---------------------------------------------------------------- arm state
def read_state(link):
    r = link.send("P").split()                     # POS b s e tw ti g EN 111110 GUARD 0
    q = [float(v) for v in r[1:7]]
    en = [c == "1" for c in r[8]]
    return q, en


def run_trajectory(link, points, smooth, speed, has_stream):
    import msvcrt
    path = trajectory(points, smooth)
    print(f"\nTrajectory: {len(points)} points -> {len(path)} moves ({'smooth' if smooth else 'straight'}). "
          "Space/Esc stops.")
    link.send(f"V {min(speed, 10)}")
    r = link.send(a_cmd(path[0]))                  # eased move to the first point
    if not r.startswith("OK"):
        print("first point refused:", r)
        return
    if has_stream:
        link.send("M 0")
    link.send(f"V {speed}")
    try:
        for i, q in enumerate(path[1:], 1):
            if msvcrt.kbhit() and msvcrt.getwch() in (" ", "\x1b"):
                print("stopped by key:", link.stop())
                return
            r = link.send(a_cmd(q))
            if not r.startswith("OK"):
                print(f"move {i} refused: {r}")
                return
        print("trajectory done")
    finally:
        if has_stream:
            link.send("M 1")
        link.send(f"V {JOG_SPEED}")
        while msvcrt.kbhit():                      # drop keys pressed during the run
            msvcrt.getwch()


def jog_target(q, key, step, keep_pen, count=1):
    """New pose for a movement key pressed `count` times, and the joints that hit a limit."""
    j, sign = KEYS[key]
    raw = list(q)
    d = sign * step * count
    raw[j] += d
    if keep_pen and j == 1:
        raw[4] -= d                                # shoulder back -> tilt down keeps the pen angle
    if keep_pen and j == 2:
        raw[4] += d                                # elbow down -> tilt up keeps the pen angle
    t = clamp(raw)
    hit = [f"{NAMES[i]} {t[i]:g}" for i in range(6) if abs(t[i] - raw[i]) > 1e-9]
    return t, hit


def main():
    if "--plan" in sys.argv:
        pts = load_points()
        for smooth in (True, False):
            path = trajectory(pts, smooth)
            print(f"{'smooth' if smooth else 'straight'}: {len(pts)} points -> {len(path)} moves")
        return

    import msvcrt
    link = Link()
    points = load_points() if "--load" in sys.argv else []
    q, en = read_state(link)
    has_stream = link.send("M 1").startswith("OK")
    step_i, speed_i, keep_pen, smooth, clear_armed = 2, 2, True, True, False
    link.send(f"V {JOG_SPEED}")
    print(__doc__.split("Keys")[1])
    print(f"connected via {link.mode}; smooth streaming {'available' if has_stream else 'NOT in this sketch version (moves pause at each step)'}")

    def status(msg=""):
        pose = " ".join(f"{n[:2]} {v:6.1f}" for n, v in zip(NAMES, q))
        on = "".join("1" if e else "0" for e in en)
        sys.stdout.write(f"\r{pose} | on {on} | step {STEPS[step_i]:g} | traj speed {SPEEDS[speed_i]} | "
                         f"pen-lock {'ON' if keep_pen else 'off'} | {'smooth' if smooth else 'lines'} | "
                         f"points {len(points)} | {msg:<34}")
        sys.stdout.flush()

    pending = []                                    # keys read ahead while merging a held key

    def getkey():
        return pending.pop(0) if pending else msvcrt.getwch()

    status()
    while True:
        ch = getkey()
        if ch in ("\x00", "\xe0"):                  # arrow/function key prefix: ignore
            getkey()
            continue
        key = ch.lower()
        if key != "n":
            clear_armed = False
        if ch == " ":
            status(link.stop())
            q, en = read_state(link)
        elif key in KEYS:
            # A held key fills the keyboard buffer: fold the repeats into one bigger move, so the
            # arm stops as soon as the key is released instead of working through a queue.
            count = 1
            while msvcrt.kbhit() and count < MAX_MERGE:
                nxt = msvcrt.getwch()
                if nxt.lower() == key:
                    count += 1
                else:
                    pending.append(nxt)
                    break
            t, hit = jog_target(q, key, STEPS[step_i], keep_pen, count)
            limit_msg = ("limit: " + ", ".join(hit)) if hit else ""
            if all(abs(a - b) < 1e-9 for a, b in zip(t, q)):
                status(limit_msg or "no change")    # nothing can move: don't send anything
                continue
            for i in (0, 1, 2, 3, 4):                 # switch on any joint that is off, at its stored angle
                if not en[i] and t[i] != q[i]:
                    link.send(f"E {i} {q[i]:.2f}")
                    en[i] = True
            r = link.send(a_cmd(t))
            if r.startswith("OK"):
                q = t
                status(limit_msg)
            else:
                status(r[:34])
        elif key == "p":
            points.append([round(v, 2) for v in q])
            save_points(points)
            status(f"registered #{len(points)}")
        elif ch == "\x08":
            if points:
                points.pop()
                save_points(points)
            status("deleted last")
        elif key == "n":
            if clear_armed:
                points = []
                save_points(points)
                clear_armed = False
                status("all points deleted")
            else:
                clear_armed = True
                status("press n again to clear")
        elif key == "t":
            if len(points) < 2:
                status("need 2+ points (press p)")
                continue
            run_trajectory(link, points, smooth, SPEEDS[speed_i], has_stream)
            q, en = read_state(link)
            status()
        elif key == "m":
            smooth = not smooth
            status()
        elif key == "k":
            keep_pen = not keep_pen
            status()
        elif ch in "[]":
            step_i = max(0, min(len(STEPS) - 1, step_i + (1 if ch == "]" else -1)))
            status()
        elif ch in "-=+":
            speed_i = max(0, min(len(SPEEDS) - 1, speed_i + (-1 if ch == "-" else 1)))
            status(f"trajectory speed {SPEEDS[speed_i]}")   # steering keeps JOG_SPEED
        elif key == "e":
            for i in (0, 1, 2, 3, 4):
                if not en[i]:
                    link.send(f"E {i} {q[i]:.2f}")
                    time.sleep(0.4)
            q, en = read_state(link)
            status("joints on")
        elif key == "x":
            link.send("X")
            q, en = read_state(link)
            status("released")
        elif key == "h":
            print("\n" + __doc__.split("Keys")[1])
            status()
        elif key == "q":
            print(f"\nbye. {len(points)} points saved in {POINTS_FILE}")
            return


if __name__ == "__main__":
    main()
