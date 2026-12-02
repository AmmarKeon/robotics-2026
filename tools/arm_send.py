"""Send commands to a running arm_bridge.py and print each reply. Stops at the first ERR.
Usage: venv\\Scripts\\python.exe tools\\arm_send.py "G 0" "E" "J 1 92" ..."""
import socket
import sys
import time

for cmd in sys.argv[1:]:
    if cmd.startswith("~"):                 # "~1.5" = pause 1.5 s
        time.sleep(float(cmd[1:]))
        continue
    with socket.create_connection(("127.0.0.1", 8765), timeout=70) as c:
        c.sendall((cmd + "\n").encode())
        reply = c.makefile().readline().strip()
    print(f"{cmd:24} -> {reply}")
    if not (reply.startswith(("OK", "POS", "LOAD", "VCC"))):
        sys.exit(1)
