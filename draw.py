"""Draw shapes with the pen using inverse kinematics.

Every shape is turned into a path of points on the paper, cut into STEP_CM pieces; each piece is
one coordinated move of base + shoulder + elbow + wrist tilt (the firmware moves all joints together
and checks limits / weight on the way). The pen keeps the angle set in arm_geometry.json.

Coordinates: cm on the paper, relative to the paper centre. +x = away from the base, +y = left.
The paper centre is given as a joint pose where the pen touches the paper's centre (--center),
so the shape lands where the pen actually is, even if the geometry is slightly off.

Needs a running tools/arm_bridge.py, unless --dry (just computes and checks all joint angles).

Examples:
  venv\\Scripts\\python.exe draw.py --dry line -3 0 3 0
  venv\\Scripts\\python.exe draw.py line -3 0 3 0             (6 cm line across)
  venv\\Scripts\\python.exe draw.py rect 4 3                  (4 x 3 cm rectangle)
  venv\\Scripts\\python.exe draw.py circle 1.5                (radius 1.5 cm)
  venv\\Scripts\\python.exe draw.py polygon 3 1.5             (triangle, radius 1.5 cm)
"""
import argparse
import math
import socket
import sys
import time

import kinematics as K

STEP_CM = 0.2                 # path resolution
DRAW_SPEED_CM_S = 1.0         # pen speed on the paper


def send(cmd):
    with socket.create_connection(("127.0.0.1", 8765), timeout=70) as c:
        c.sendall((cmd + "\n").encode())
        return c.makefile().readline().strip()


def shape_paths(args):
    """List of strokes; each stroke is a list of (x, y) in cm relative to the paper centre."""
    if args.shape == "line":
        x1, y1, x2, y2 = args.params
        return [[(x1, y1), (x2, y2)]]
    if args.shape == "rect":
        w, h = args.params
        return [[(-h / 2, -w / 2), (-h / 2, w / 2), (h / 2, w / 2), (h / 2, -w / 2), (-h / 2, -w / 2)]]
    if args.shape in ("circle", "polygon"):
        n, r = (64, args.params[0]) if args.shape == "circle" else (int(args.params[0]), args.params[1])
        return [[(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n + 1)]]
    raise SystemExit(f"unknown shape {args.shape}")


def densify(stroke):
    out = [stroke[0]]
    for (x1, y1), (x2, y2) in zip(stroke, stroke[1:]):
        n = max(1, math.ceil(math.hypot(x2 - x1, y2 - y1) / STEP_CM))
        out += [(x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n) for k in range(1, n + 1)]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry", action="store_true", help="only compute and check, don't move")
    ap.add_argument("--center", nargs=4, type=float, metavar=("BASE", "SHOULDER", "ELBOW", "TILT"),
                    default=[90, 120, 113.5, 53.5],
                    help="joint pose with the pen touching the paper centre (default: saved light-contact pose)")
    ap.add_argument("--offset", nargs=2, type=float, default=[0, 0], metavar=("DX", "DY"),
                    help="shift the shape (cm): +DX away from the base, +DY to the left")
    ap.add_argument("shape", choices=["line", "rect", "circle", "polygon"])
    ap.add_argument("params", nargs="+", type=float)
    args = ap.parse_args()

    g = K.load_geometry()
    cx, cy, cz, pen = K.forward(g, *args.center)
    cx, cy = cx + args.offset[0], cy + args.offset[1]
    g["pen_angle_deg"] = pen           # keep the pen exactly as it is at the centre pose
    down, up = cz - g["press_cm"], cz + g["lift_cm"]
    print(f"paper centre at x {cx:.2f} y {cy:.2f} z {cz:.2f} cm (model), pen {pen:.1f} deg")

    # plan everything first, so nothing moves if any point is out of reach
    plan = []                           # (command, segment length cm)
    for stroke in shape_paths(args):
        pts = densify(stroke)
        x0, y0 = pts[0]
        plan.append((K.a_command(g, *K.inverse(g, cx + x0, cy + y0, up)), None))
        for i, (x, y) in enumerate(pts):
            seg = 0 if i == 0 else math.hypot(x - pts[i - 1][0], y - pts[i - 1][1])
            plan.append((K.a_command(g, *K.inverse(g, cx + x, cy + y, down)), seg))
        xe, ye = pts[-1]
        plan.append((K.a_command(g, *K.inverse(g, cx + xe, cy + ye, up)), None))

    def angles(cmd):
        return [float(v) for v in cmd.split()[1:]]
    allq = [angles(c) for c, _ in plan]
    for j, name in [(0, "base"), (1, "shoulder"), (2, "elbow"), (4, "tilt")]:
        vals = [q[j] for q in allq]
        print(f"  {name:8} {min(vals):6.1f} .. {max(vals):6.1f}")
    print(f"{len(plan)} moves planned")
    if args.dry:
        for c, _ in plan[:3] + [("...", None)] + plan[-3:]:
            print("  ", c)
        return

    prev = None
    for cmd, seg in plan:
        q = angles(cmd)
        if prev is not None:
            # speed so the pen travels at DRAW_SPEED_CM_S on drawing segments (slow for pen up/down)
            dmax = max(abs(a - b) for a, b in zip(q, prev))
            t = (seg / DRAW_SPEED_CM_S) if seg else 1.0
            v = max(1, min(30, round(dmax * math.pi / 2 / max(t, 0.05))))
            send(f"V {v}")
        r = send(cmd)
        if not r.startswith("OK"):
            print("stopped:", cmd, "->", r)
            send("V 3")
            sys.exit(1)
        prev = q
    print("done")


if __name__ == "__main__":
    try:
        main()
    except K.Unreachable as e:
        print("NOT DRAWN, nothing moved:", e)
        print("Make the shape smaller, or pick a --center pose further from the joint limits.")
        sys.exit(2)
