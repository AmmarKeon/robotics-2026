"""Keeps one serial connection to the arm open (opening the port resets the Mega and drops the arm),
and relays one-line commands from local TCP clients (tools/arm_send.py) to it.
Usage: venv\\Scripts\\python.exe tools\\arm_bridge.py [COM5] [port 8765]"""
import socket
import sys
import time

import serial

COM = sys.argv[1] if len(sys.argv) > 1 else "COM5"
TCP = int(sys.argv[2]) if len(sys.argv) > 2 else 8765


def readline(s):
    return s.readline().decode(errors="replace").strip()


def main():
    s = serial.Serial(COM, 115200, timeout=0.2)
    end = time.time() + 5
    while time.time() < end and readline(s) != "READY":
        pass
    print("board READY", flush=True)

    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", TCP))
    srv.listen(1)
    print(f"listening on 127.0.0.1:{TCP}", flush=True)
    while True:
        conn, _ = srv.accept()
        conn.settimeout(5)                   # a client that connects but never sends can't block us
        with conn:
            try:
                cmd = conn.makefile().readline().strip()
            except OSError:                  # client vanished or sent nothing
                continue
            if not cmd:                      # probe / empty connection: nothing to send
                continue
            if cmd == "!":
                s.write(b"!")
                want = ("STOPPED", "ERR stopped")
            else:
                s.write((cmd + "\n").encode())
                want = None
            reply = "TIMEOUT"
            end = time.time() + 60
            while time.time() < end:
                line = readline(s)
                if line and (want is None or line in want):
                    reply = line
                    break
            print(f"{cmd} -> {reply}", flush=True)
            try:
                conn.sendall((reply + "\n").encode())
            except OSError:                  # client gave up waiting; keep serving others
                print("  (client gone before the reply)", flush=True)


if __name__ == "__main__":
    main()
