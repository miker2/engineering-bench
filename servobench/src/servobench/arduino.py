"""Serial connection to the motor_tester sketch on the Arduino."""

import os
import termios
import threading
import time

CENTRE_US = 1500
LIMIT_MIN_US, LIMIT_MAX_US = 450, 2550  # the sketch's limits for the 'p' command
BANNER = "Motor tester"                  # printed by the sketch whenever it starts


DEFAULT_PORT = os.environ.get("MOTOR_TESTER_PORT", "/dev/ttyUSB0")


class NotMotorTester(RuntimeError):
    """Nothing on the port answered like the motor_tester sketch."""


class ArduinoReset(RuntimeError):
    """The board restarted mid-test: usually a stalled servo browning out the supply."""


class MotorTester:
    """Sends commands to motor_tester and watches for unexpected resets.

    Opening the port resets the board, so the constructor waits for it to boot,
    and refuses to carry on unless the sketch announces itself: otherwise
    commands to the wrong serial device would silently go nowhere.
    """

    BOOT_SECONDS = 3.5   # time for the board to restart
    BANNER_TIMEOUT = 6.0

    def __init__(self, port=None):
        port = port or DEFAULT_PORT
        self._fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        attrs = termios.tcgetattr(self._fd)
        attrs[4] = attrs[5] = termios.B115200
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] |= termios.CLOCAL | termios.CREAD
        termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
        self.lines = []
        self._boots = 0
        self._write_lock = threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()
        deadline = time.time() + self.BANNER_TIMEOUT
        while self._boots == 0 and time.time() < deadline:
            time.sleep(0.05)
        if self._boots == 0:
            os.close(self._fd)
            raise NotMotorTester(
                f"no reply from the motor_tester sketch on {port}; is the Arduino on a "
                "different port (see /dev/serial/by-id/), or the sketch not flashed? "
                "Set MOTOR_TESTER_PORT or pass the port.")
        time.sleep(0.2)  # let the rest of the start-up text arrive
        self._expected_boots = self._boots

    def _read(self):
        buf = b""
        while True:
            try:
                chunk = os.read(self._fd, 256)
            except OSError:
                return
            if not chunk:
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.decode(errors="replace").strip()
                self.lines.append(line)
                if BANNER in line:
                    self._boots += 1

    def _send(self, text):
        with self._write_lock:
            os.write(self._fd, text.encode())

    def check(self):
        """Raise ArduinoReset if the board has restarted since we connected."""
        if self._boots > self._expected_boots:
            raise ArduinoReset("the Arduino reset: the servo drew too much current "
                               "(likely stalled against an end stop, or USB power is too weak)")

    def position(self, servo, us):
        """Hold servo 1 or 2 at a pulse width in microseconds."""
        if not LIMIT_MIN_US <= us <= LIMIT_MAX_US:
            raise ValueError(f"{us} us is outside {LIMIT_MIN_US}-{LIMIT_MAX_US}")
        self._send(f"p{servo} {int(us)}\n")

    def sweep(self, servo):
        """Start the sketch's built-in back-and-forth sweep (1000-2000 us)."""
        self._send(str(servo))

    def run_dc_motor(self, motor):
        """Run DC motor 1-4 forward then reverse, repeatedly."""
        self._send("abcd"[motor - 1])

    def run_stepper(self, stepper):
        """Run stepper 1 (M1+M2) or 2 (M3+M4), a turn each way, repeatedly."""
        self._send("xy"[stepper - 1])

    def stop(self):
        """Stop everything and let servos go limp."""
        self._send("0")

    def close(self):
        os.close(self._fd)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            self.stop()
        finally:
            self.close()
