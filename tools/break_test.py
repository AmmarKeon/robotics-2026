"""Breaking-point test for one joint through a running arm_bridge.py. Steps the joint from its
current angle toward END, and at each step logs the model load (T) and the lowest supply voltage
while holding. A straining/stalled servo pulls the USB 5 V down, so if the holding minimum falls
below STALL_MV the joint returns to its start angle and the test stops.
Usage: venv\\Scripts\\python.exe tools\\break_test.py <joint 0..5> <end deg> [step 5] [stall_mv 4500]"""
import socket
import sys
import time

J = int(sys.argv[1])
END = float(sys.argv[2])
STEP = float(sys.argv[3]) if len(sys.argv) > 3 else 5
STALL = int(sys.argv[4]) if len(sys.argv) > 4 else 4500


def send(cmd):
    with socket.create_connection(("127.0.0.1", 8765), timeout=70) as c:
        c.sendall((cmd + "\n").encode())
        return c.makefile().readline().strip()


pos = send("P").split()
start = float(pos[1 + J])
print(f"joint {J}: {start:g} -> {END:g}, step {STEP:g}, stall below {STALL} mV")
send("G 0")
step = STEP if END > start else -STEP
a = start
try:
    while (a + step - END) * step <= 1e-6:
        a += step
        r = send(f"J {J} {a:g}")
        if not r.startswith("OK"):
            print("move refused:", r)
            break
        time.sleep(1.0)
        send("B")                          # reset minimum after the move
        time.sleep(2.5)
        vmin = int(send("B").split()[3])
        load = send("T")
        print(f"{a:6.1f} deg | hold min {vmin} mV | {load}", flush=True)
        if vmin < STALL:
            print("STRAIN detected")
            break
finally:
    print("back to start:", send(f"J {J} {start:g}"))
    print(send("G 1"))
