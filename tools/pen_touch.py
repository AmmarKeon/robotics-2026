"""Touch detection: lowers the pen in small elbow steps while the wrist turns by WRIST_STEP so the
pen keeps its angle. After each step it reads the lowest holding voltage over 1.5 s and compares
it with the free baseline measured at the start (pen in the air). When the
pen presses, the servos strain and the supply dips; it then backs off one step (light contact).
Elbow: a larger angle lowers the forearm. Wrist: a larger angle lifts the pen tip, so +1 elbow
needs +1 wrist to keep the pen angle.  Works through a running arm_bridge.py.
Usage: venv\\Scripts\\python.exe tools\\pen_touch.py [elbow_step 1] [wrist_step 1] [dip_mv 150] [max_steps 15]"""
import socket
import sys
import time

ESTEP = float(sys.argv[1]) if len(sys.argv) > 1 else 1
WSTEP = float(sys.argv[2]) if len(sys.argv) > 2 else 1
DIP = int(sys.argv[3]) if len(sys.argv) > 3 else 150
MAXN = int(sys.argv[4]) if len(sys.argv) > 4 else 15


def send(cmd):
    with socket.create_connection(("127.0.0.1", 8765), timeout=70) as c:
        c.sendall((cmd + "\n").encode())
        return c.makefile().readline().strip()


def hold_min():
    send("B")
    time.sleep(1.5)
    return int(send("B").split()[3])


q = [float(x) for x in send("P").split()[1:7]]
free = hold_min()                      # pen in the air: the no-contact reference
print(f"start {q} | free baseline {free} mV")
for _ in range(MAXN):
    q[2] += ESTEP
    q[4] += WSTEP
    r = send("A " + " ".join(f"{v:g}" for v in q))
    if not r.startswith("OK"):
        print("refused:", r)
        break
    time.sleep(0.7)
    v = hold_min()
    print(f"elbow {q[2]:5.1f} wrist {q[4]:5.1f} | hold min {v} mV ({v - free:+d} vs free)", flush=True)
    if v < free - DIP:
        q[2] -= ESTEP                  # back off one step: light contact
        q[4] -= WSTEP
        send("A " + " ".join(f"{v:g}" for v in q))
        print(f"CONTACT. light-contact pose: {' '.join(f'{v:g}' for v in q)}")
        break
print(send("P"))
