"""
Minimal driver for Feetech STS/SCS serial bus servos (e.g. STS3215)
on a USB bus-servo adapter. No external dependencies.

    from robot.servo_bus import Bus
    bus = Bus()                           # finds the adapter automatically
    bus.read_position(1)                  # -> 0..4095
    bus.read_state(2)                     # -> (position, speed, load in 0.1 % steps)
    bus.set_position(1, 2048, speed=800)  # speed in steps/s
    bus.close()

If the USB link drops (the adapter re-appears, often under a new name such as
/dev/ttyACM1), the bus reconnects by itself, runs the on_reconnect callbacks
(the wheel base uses one to stop the wheels at once) and retries.
"""
import fcntl
import glob
import os
import select
import termios
import threading
import time

INST_PING, INST_READ, INST_WRITE = 0x01, 0x02, 0x03
ADDR_OPERATING_MODE = 33    # 1 byte: 0 = position, 1 = wheel (continuous rotation)
ADDR_TORQUE_ENABLE = 40     # 1 byte
ADDR_ACCEL = 41             # 1 byte, then goal pos(2) / time(2) / speed(2)
ADDR_GOAL_SPEED = 46        # 2 bytes; in wheel mode this is the wheel speed (bit 15 = sign)
ADDR_PRESENT_POSITION = 56  # 2 bytes, then present speed (2) and present load (2)
ADDR_PRESENT_LOAD = 60      # 2 bytes: drive duty in 0.1 % of full power, bit 10 = direction
ADDR_PRESENT_CURRENT = 69   # 2 bytes: motor current, 6.5 mA steps, bit 15 = direction
CURRENT_MA_PER_STEP = 6.5

POS_MIN, POS_MAX, POS_CENTER = 0, 4095, 2048
COUNTS_PER_REV = 4096
SPEED_MAX = 3400            # steps/s (approx. no-load max of STS3215)

BAUDS = {
    115200: termios.B115200, 500000: termios.B500000, 1000000: termios.B1000000,
}

# The adapter's permanent name (its USB serial number), unlike ttyACM0/ttyACM1
ADAPTER_GLOBS = ["/dev/serial/by-id/usb-1a86_*", "/dev/ttyACM*", "/dev/ttyUSB*"]


def counts_to_deg(counts):
    return counts * 360.0 / COUNTS_PER_REV


def find_port():
    """Path of the servo adapter, preferring its permanent /dev/serial/by-id name."""
    for pattern in ADAPTER_GLOBS:
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    raise FileNotFoundError("servo adapter not found - is the USB cable plugged in?")


class Bus:
    def __init__(self, port=None, baud=1000000, reconnect_timeout=3.0):
        self._lock = threading.RLock()
        self.requested_port = port            # None = find automatically each time
        self.baud = baud
        self.reconnect_timeout = reconnect_timeout
        self.on_reconnect = []                # run right after a reconnect; return True
                                              # to cancel retrying the failed command
        self.on_close = []                    # run by close(), before the port closes
                                              # (stops background readers)
        self.reconnects = 0
        self._in_callbacks = False
        self.fd = None
        self._open()

    def _open(self):
        self.port = self.requested_port or find_port()
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            try:   # exclusive access: a second program can't open the port
                fcntl.ioctl(fd, termios.TIOCEXCL)
            except OSError:
                pass
            fcntl.fcntl(fd, fcntl.F_SETFL, fcntl.fcntl(fd, fcntl.F_GETFL) & ~os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = BAUDS[self.baud]
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd = fd

    def close(self):
        """Close the port. The on_close callbacks run first (outside the lock, so a
        background reader can finish its last request)."""
        callbacks, self.on_close = self.on_close, []
        for callback in callbacks:
            try:
                callback()
            except Exception:
                pass
        self._close_port()

    def _close_port(self):
        with self._lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
                self.fd = None

    def _reconnect(self):
        """The link dropped: wait for the adapter to come back and reopen it."""
        self._close_port()
        end = time.time() + self.reconnect_timeout
        while True:
            try:
                self._open()
                break
            except OSError:                   # not back yet (or busy)
                if time.time() > end:
                    raise ConnectionError(
                        f"servo adapter disconnected and did not come back within "
                        f"{self.reconnect_timeout:.0f} s - check the USB cable and servo power")
                time.sleep(0.05)
        self.reconnects += 1
        cancel = False
        if not self._in_callbacks:
            self._in_callbacks = True
            try:
                for callback in self.on_reconnect:
                    cancel = bool(callback()) or cancel
            finally:
                self._in_callbacks = False
        return cancel

    def _read(self, n, timeout=0.02):
        buf, end = b"", time.time() + timeout
        while len(buf) < n:
            left = end - time.time()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                break
            chunk = os.read(self.fd, n - len(buf))
            if not chunk:                     # readable but empty = device gone
                raise OSError("servo adapter returned no data (disconnected?)")
            buf += chunk
        return buf

    def _exchange(self, pkt, sid):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, pkt)
        hdr = self._read(4)                   # FF FF ID LEN
        if len(hdr) < 4 or hdr[:2] != b"\xff\xff" or hdr[2] != sid:
            return None
        rest = self._read(hdr[3])             # ERR + params + CHK
        if len(rest) < hdr[3] or (~sum(hdr[2:] + rest[:-1])) & 0xFF != rest[-1]:
            return None
        return rest[1:-1]

    def _txrx(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
        with self._lock:                      # one request/reply at a time (thread-safe)
            try:
                if self.fd is None:
                    raise OSError("port closed")
                return self._exchange(pkt, sid)
            except (OSError, termios.error):  # USB link dropped
                # raises ConnectionError if it stays gone; a callback can cancel the
                # retry (the wheel base does, so an old speed is never re-sent)
                if self._reconnect():
                    return None
                return self._exchange(pkt, sid)

    def ping(self, sid):
        return self._txrx(sid, INST_PING) is not None

    def scan(self, max_id=20):
        return [i for i in range(1, max_id + 1) if self.ping(i)]

    def read_position(self, sid):
        data = self._txrx(sid, INST_READ, [ADDR_PRESENT_POSITION, 2])
        if not data or len(data) < 2:
            return None
        raw = data[0] | (data[1] << 8)
        return -(raw & 0x7FFF) if raw & 0x8000 else raw  # bit 15 = sign

    def read_state(self, sid):
        """Position, speed and load in one request: (pos, speed, load), or None if no reply.
        speed: steps/s. load: -1000..1000, the drive duty the servo applies in 0.1 %
        of full power (sign = direction). It's not a current measurement, but it rises
        when the joint has to push harder."""
        data = self._txrx(sid, INST_READ, [ADDR_PRESENT_POSITION, 6])
        if not data or len(data) < 6:
            return None
        pos, speed, load = (data[i] | (data[i + 1] << 8) for i in (0, 2, 4))
        pos = -(pos & 0x7FFF) if pos & 0x8000 else pos           # bit 15 = sign
        speed = -(speed & 0x7FFF) if speed & 0x8000 else speed   # bit 15 = sign
        load = -(load & 0x3FF) if load & 0x400 else load & 0x3FF  # bit 10 = sign
        return pos, speed, load

    def read_telemetry(self, sid):
        """Everything about one servo in a single request (registers 56-70), or None if
        no reply: {"pos": counts, "speed": steps/s, "load": 0.1 % steps (signed),
        "voltage": V, "temperature": °C, "current": mA (signed)}."""
        d = self._txrx(sid, INST_READ, [ADDR_PRESENT_POSITION, 15])
        if not d or len(d) < 15:
            return None

        def signed(i, bit):
            raw = d[i] | (d[i + 1] << 8)
            value = raw & ((1 << bit) - 1)
            return -value if raw & (1 << bit) else value
        return {"pos": signed(0, 15), "speed": signed(2, 15), "load": signed(4, 10),
                "voltage": d[6] / 10.0, "temperature": d[7],
                "current": signed(13, 15) * CURRENT_MA_PER_STEP}

    def read_current(self, sid):
        """Motor current in mA (sign = direction), or None if no reply. Read only."""
        data = self._txrx(sid, INST_READ, [ADDR_PRESENT_CURRENT, 2])
        if not data or len(data) < 2:
            return None
        raw = data[0] | (data[1] << 8)
        return (-(raw & 0x7FFF) if raw & 0x8000 else raw) * CURRENT_MA_PER_STEP

    def read_byte(self, sid, addr):
        """Read one 1-byte register (e.g. ADDR_OPERATING_MODE). None if no reply."""
        data = self._txrx(sid, INST_READ, [addr, 1])
        return data[0] if data else None

    def write_byte(self, sid, addr, value):
        self._txrx(sid, INST_WRITE, [addr, int(value) & 0xFF])

    def set_wheel_speed(self, sid, speed):
        """Wheel-mode servos only: spin at speed steps/s (negative = backwards, 0 = stop).
        Uses sign-magnitude: bit 15 is the direction."""
        mag = min(abs(int(speed)), SPEED_MAX)
        raw = mag | 0x8000 if speed < 0 else mag
        self._txrx(sid, INST_WRITE, [ADDR_GOAL_SPEED, raw & 0xFF, raw >> 8])

    def set_torque(self, sid, on):
        self._txrx(sid, INST_WRITE, [ADDR_TORQUE_ENABLE, 1 if on else 0])

    def set_position(self, sid, pos, speed=1000, accel=50):
        """Move to pos (0..4095). speed in steps/s, accel in 100 steps/s^2."""
        pos = max(POS_MIN, min(POS_MAX, int(pos)))
        speed = max(1, min(SPEED_MAX, int(speed)))
        accel = max(0, min(254, int(accel)))
        self._txrx(sid, INST_WRITE, [
            ADDR_ACCEL, accel,
            pos & 0xFF, pos >> 8,       # goal position
            0, 0,                       # goal time (0 = use speed)
            speed & 0xFF, speed >> 8,   # goal speed
        ])
        return pos
