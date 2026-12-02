"""Interactive console for arm_draw.ino.

Usage:  venv\\Scripts\\python.exe arm_console.py [COM5]
Type commands (E, A ..., J i deg, V n, P, X). Ctrl+C sends the emergency stop '!'.
"""
import sys
import time
import threading

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"


class Arm:
    def __init__(self, port, baud=115200):
        self.s = serial.Serial(port, baud, timeout=0.1)
        self.lock = threading.Lock()
        self._wait_for("READY", timeout=5)   # opening the port resets the Mega

    def _readline(self):
        return self.s.readline().decode(errors="replace").strip()

    def _wait_for(self, word, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = self._readline()
            if line:
                print("<", line)
            if line == word:
                return
        raise TimeoutError(f"no {word} from board")

    def send(self, cmd, timeout=60):
        """Send one command and return its single reply line ('OK...' / 'ERR...' / 'POS...')."""
        with self.lock:
            self.s.write((cmd.strip() + "\n").encode())
            end = time.time() + timeout
            while time.time() < end:
                line = self._readline()
                if line and line != "STOPPED":
                    return line
            raise TimeoutError(f"no reply to {cmd!r}")

    def stop(self):
        self.s.write(b"!")          # bypasses the lock on purpose: must work mid-move
        # Swallow the board's answer to the stop so it isn't mistaken for the next command's reply.
        end = time.time() + 1.5
        while time.time() < end:
            line = self._readline()
            if line:
                print("<", line)
            if line in ("ERR stopped", "STOPPED"):
                return

    def close(self):
        self.s.close()


def main():
    arm = Arm(PORT)
    print("Connected. Ctrl+C = emergency stop, 'quit' to exit (servos are released on exit).")
    try:
        while True:
            try:
                cmd = input("> ").strip()
                if cmd.lower() in ("quit", "exit"):
                    break
                if cmd:
                    print("<", arm.send(cmd))
            except KeyboardInterrupt:
                arm.stop()
                print("\n! emergency stop sent")
    finally:
        try:
            arm.send("X", timeout=2)
        finally:
            arm.close()


if __name__ == "__main__":
    main()
