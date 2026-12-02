"""Forward and inverse kinematics for the arm, in the frame used for drawing.

Frame: origin on the paper (table surface) directly under the base rotation axis.
x = straight ahead (base at base_center), y = to the left, z = up. Units: cm.

Joint conventions (measured, see CONTEXT.md):
  base      larger angle -> turns left
  shoulder  larger angle -> lower segment tilts back (toward vertical / the base side)
  elbow     larger angle -> forearm rotates down
  tilt      larger angle -> pen tip goes up
Link angles are measured from vertical-up, positive = leaning forward:
  a1 = shoulder_up - shoulder            (lower segment)
  a2 = a1 + (elbow - elbow_inline)       (forearm)
  a3 = a2 + (wrist_inline - tilt) + pen_offset   (pen; 180 = pointing straight down)
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def load_geometry(path=os.path.join(HERE, "arm_geometry.json")):
    with open(path) as f:
        return json.load(f)


def _rad(d):
    return math.radians(d)


def forward(g, base, shoulder, elbow, tilt):
    """Joint angles (deg) -> pen tip (x, y, z) in cm and the pen angle a3 (deg)."""
    a1 = g["shoulder_up_deg"] - shoulder
    a2 = a1 + (elbow - g["elbow_inline_deg"])
    a3 = a2 + (g["wrist_inline_deg"] - tilt) + g["pen_offset_deg"]
    r = (g["d0_cm"] + g["L1_cm"] * math.sin(_rad(a1)) + g["L2_cm"] * math.sin(_rad(a2))
         + g["L3_cm"] * math.sin(_rad(a3)))
    z = (g["h0_cm"] + g["L1_cm"] * math.cos(_rad(a1)) + g["L2_cm"] * math.cos(_rad(a2))
         + g["L3_cm"] * math.cos(_rad(a3)))
    th = _rad(base - g["base_center_deg"])
    return r * math.cos(th), r * math.sin(th), z, a3


class Unreachable(ValueError):
    pass


def inverse(g, x, y, z, pen_angle=None):
    """Pen tip (x, y, z) in cm -> joint angles (base, shoulder, elbow, tilt) in deg,
    keeping the pen at pen_angle (deg from vertical-up; default from the geometry file).
    Raises Unreachable if the point is out of reach or outside the joint limits."""
    a3 = g["pen_angle_deg"] if pen_angle is None else pen_angle
    L1, L2, L3 = g["L1_cm"], g["L2_cm"], g["L3_cm"]
    base = g["base_center_deg"] + math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    # wrist pivot, relative to the shoulder pivot (horizontal rw, vertical zw)
    rw = r - g["d0_cm"] - L3 * math.sin(_rad(a3))
    zw = z - g["h0_cm"] - L3 * math.cos(_rad(a3))
    D = math.hypot(rw, zw)
    if D > L1 + L2 - 1e-6 or D < abs(L1 - L2) + 1e-6:
        raise Unreachable(f"wrist pivot {D:.1f} cm from shoulder, arm spans {abs(L1-L2):.1f}..{L1+L2:.1f}")
    gamma = math.atan2(rw, zw)                       # direction shoulder->wrist, from vertical
    beta = math.acos((L1 * L1 + D * D - L2 * L2) / (2 * L1 * D))
    a1 = gamma - beta                                 # elbow bent forward-down ("elbow up" pose)
    ex, ez = L1 * math.sin(a1), L1 * math.cos(a1)
    a2 = math.atan2(rw - ex, zw - ez)
    a1, a2 = math.degrees(a1), math.degrees(a2)
    shoulder = g["shoulder_up_deg"] - a1
    elbow = g["elbow_inline_deg"] + (a2 - a1)
    tilt = g["wrist_inline_deg"] + g["pen_offset_deg"] + a2 - a3
    q = {"base": base, "shoulder": shoulder, "elbow": elbow, "tilt": tilt}
    for name, (lo, hi) in g["limits"].items():
        if not lo - 1e-6 <= q[name] <= hi + 1e-6:
            raise Unreachable(f"{name} {q[name]:.1f} outside {lo}..{hi} for point ({x:.1f}, {y:.1f}, {z:.1f})")
    return base, shoulder, elbow, tilt


def a_command(g, base, shoulder, elbow, tilt):
    """Firmware A command (joint order: base shoulder elbow twist tilt gripper)."""
    vals = [base, shoulder, elbow, g["twist_deg"], tilt, g["gripper_deg"]]
    return "A " + " ".join(f"{v:.1f}" for v in vals)


if __name__ == "__main__":
    # Self-check: inverse(forward(q)) == q, and report where logged contact poses put the pen tip.
    g = load_geometry()
    for q in [(90, 120, 113.5, 53.5), (90, 132, 120.5, 48.5), (100, 126, 118, 51)]:
        x, y, z, a3 = forward(g, *q)
        print(f"forward{q} -> x {x:6.2f} y {y:6.2f} z {z:6.2f} cm, pen {a3:5.1f} deg")
        try:
            back = inverse(g, x, y, z, a3)
            print("   inverse ->", tuple(round(v, 2) for v in back))
        except Unreachable as e:
            print("   inverse: unreachable:", e)
