"""
Live terminal graph of every motor's current, so a bump shows up as a spike.

    graph = CurrentGraph(bus, [1, 2, 3, 4, 5, 6, 7, 8, 9], motor_names(cfg)).start()
    print("hello")      # still works: printed text scrolls above the graph
    graph.stop()        # the last graph stays on screen, then a summary

In two terminals: only one program can open the servo bus, so the program that has
it shares the readings instead, and the graph listens:

    share_currents(bus, cfg, "arm_ik.py")      # in the program that has the bus
    CurrentGraph(None, ids, names, listen=8766).start()   # tools/current_graph.py
The program only reads the currents while a graph is listening (it asks every second),
over UDP on this computer only (127.0.0.1).

One row per motor: its average current (the last `smooth` readings) over the last
`seconds`, newest on the right, as bars ▁▂▃▄▅▆▇█. Each row's scale is `scale` mA,
and grows while a bigger value is on screen (the number at the end of the row).

The graph turns red where a motor's current rose more than `jump` mA above its own
level of the last few seconds: a bump, or a move that started suddenly (the graph
can't tell those apart).

It only reads the servos (Present Current, register 69), never commands them, so it
can run inside any program that already owns the bus (the bus is thread-safe).
Stop it before closing the bus.
"""
import csv
import json
import shutil
import socket
import sys
import threading
import time
from collections import deque

from config import JOINT_NAMES
from robot.servo_bus import ADDR_TORQUE_ENABLE

BARS = "▁▂▃▄▅▆▇█"
RED, DIM, BOLD, RESET = "\033[31m", "\033[2m", "\033[1m", "\033[0m"
LEVEL_TIME = 3.0          # s: how fast a motor's "recent level" follows its current
DRAWS_PER_SECOND = 8      # in a terminal; 1 when the output is a file or pipe
LABEL_WIDTH = 26          # "ID name current mA " before the bars
TAIL_WIDTH = 15           # " scale state" after the bars
HELLO_EVERY = 1.0         # s: how often a listening graph asks for readings
REACTION = 1.0            # s: a key press counts for a bump up to this long before it...
EARLY = 0.3               # s: ...or this long after it
HELLO_TIMEOUT = 3.0       # s: a graph that stopped asking gets nothing more


def motor_names(cfg):
    """{servo ID: name} for the arm joints and the wheels."""
    names = dict(JOINT_NAMES)
    for side, sid in cfg["base"]["wheel_ids"].items():
        names[sid] = f"{side} wheel"
    return names


def graph_from_config(bus, cfg, listen=False, **override):
    """A CurrentGraph with the settings of config.json's "graph" section
    (keyword arguments that aren't None replace them). listen: get the readings
    from the program that has the bus, instead of reading `bus`."""
    g = dict(cfg["graph"])
    g.update({key: value for key, value in override.items() if value is not None})
    return CurrentGraph(bus, g["ids"], motor_names(cfg), rate=g["rate"], smooth=g["smooth"],
                        seconds=g["seconds"], scale=g["scale"], jump=g["jump"],
                        listen=g["port"] if listen else None)


def read_currents(bus, ids, with_torque):
    """({sid: mA or None}, {sid: limp or None}) - one reading of every motor."""
    limp = {}
    if with_torque:
        for sid in ids:
            torque = bus.read_byte(sid, ADDR_TORQUE_ENABLE)
            limp[sid] = None if torque is None else torque == 0
    return {sid: bus.read_current(sid) for sid in ids}, limp


class CurrentSharer:
    """Runs in the program that has the servo bus: while a graph in another terminal
    is listening, reads every motor's current `rate` times per second and sends it.
    Stops by itself when the bus closes."""

    def __init__(self, bus, ids, rate, port, program):
        self.bus, self.ids, self.rate, self.program = bus, list(ids), float(rate), program
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))      # fails if another program shares already
        self.sock.setblocking(False)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="current-sharer", daemon=True)
        self._thread.start()
        bus.on_close.append(self.stop)

    def stop(self):
        self._stop.set()
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)
        self.sock.close()

    def _run(self):
        listeners, k, next_t = {}, 0, time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            while True:                              # who is listening?
                try:
                    data, addr = self.sock.recvfrom(64)
                except (BlockingIOError, OSError):
                    break
                if data == b"hello":
                    listeners[addr] = now
            listeners = {a: t for a, t in listeners.items() if now - t < HELLO_TIMEOUT}
            if not listeners or self.bus.fd is None:
                self._stop.wait(0.2)                 # nobody listening: don't touch the bus
                next_t = time.monotonic()
                continue
            try:
                ma, limp = read_currents(self.bus, self.ids, k % max(1, int(self.rate)) == 0)
            except Exception:                        # bus gone: stop sharing quietly
                return
            msg = json.dumps({"program": self.program, "ma": ma, "limp": limp}).encode()
            for addr in listeners:
                try:
                    self.sock.sendto(msg, addr)
                except OSError:
                    pass
            k += 1
            next_t += 1.0 / self.rate
            wait = next_t - time.monotonic()
            if wait > 0:
                self._stop.wait(wait)
            elif wait < -1.0:
                next_t = time.monotonic()


def share_currents(bus, cfg, program):
    """Let `python tools/current_graph.py` in another terminal show this program's motor
    currents. Costs nothing while no graph is open. Returns the sharer, or None."""
    g = cfg["graph"]
    try:
        return CurrentSharer(bus, g["ids"], g["rate"], g["port"], program)
    except OSError:
        return None                              # port taken: just don't share


class _Capture:
    """Stands in for sys.stdout / sys.stderr while the graph is shown. Printed text
    is kept and written above the graph at the next redraw."""

    def __init__(self, graph, real):
        self.graph, self.real = graph, real
        self.encoding = getattr(real, "encoding", "utf-8")

    def write(self, text):
        with self.graph._lock:
            self.graph._pending.append(text)
        return len(text)

    def flush(self):
        pass

    def isatty(self):
        return False

    def fileno(self):
        return self.real.fileno()


class CurrentGraph:
    def __init__(self, bus, ids, names=None, rate=27.0, smooth=8, seconds=10.0,
                 scale=300.0, jump=100.0, out=None, listen=None):
        """bus: read the servos directly. listen: a UDP port instead, to show the readings
        another program shares (share_currents)."""
        self.bus, self.ids = bus, list(ids)
        self.listen = listen
        self.sock, self.source, self._last_packet, self._last_hello = None, None, 0.0, 0.0
        if listen:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("127.0.0.1", 0))
            self.sock.setblocking(False)
        self.names = names or {}
        self.rate, self.smooth, self.seconds = float(rate), int(smooth), float(seconds)
        self.scale, self.jump = float(scale), float(jump)
        self.out = out or sys.stdout
        self.tty = self.out.isatty()
        self.slots = max(1, int(round(self.seconds * self.rate)))  # samples on screen
        self.history = {sid: deque(maxlen=self.slots) for sid in self.ids}  # (mA or None, jumped)
        self.window = {sid: deque(maxlen=self.smooth) for sid in self.ids}
        self.level = {sid: None for sid in self.ids}   # slow average: the "recent level"
        self.now = {sid: None for sid in self.ids}
        self.limp = {sid: None for sid in self.ids}    # holding power off → no current
        self.peak = {sid: 0.0 for sid in self.ids}
        self.jumps = {sid: 0 for sid in self.ids}
        self.in_jump = {sid: False for sid in self.ids}
        self.error = None
        # bump test: you press a key at each real bump (mark), the graph compares
        self.marking = False      # True: the key works (the note line says so)
        self.marks = []           # s since start: your key presses
        self.mark_rise = []       # per mark: {sid: largest rise near it, mA}
        self.jump_starts = []     # (s, sid): when a row turned red
        self.free_rise = {sid: (0.0, None) for sid in self.ids}   # largest rise away from marks
        self._recent = deque()    # (s, {sid: rise}) not yet sorted into near / away from a mark
        self.log, self._log_file = None, None
        self._lock = threading.Lock()
        self._pending = []
        self._block_lines = 0
        self._stop = threading.Event()
        self._thread = None
        self._saved = None
        self.t0 = None

    # ---- start / stop -------------------------------------------------------
    def start(self):
        self.t0 = time.monotonic()
        if self.tty:
            self._saved = (sys.stdout, sys.stderr)
            sys.stdout = _Capture(self, self._saved[0])
            sys.stderr = _Capture(self, self._saved[1])
            self.out.write("\033[?25l")                   # hide the cursor
        self._thread = threading.Thread(target=self._run, name="current-graph", daemon=True)
        self._thread.start()
        return self

    def stop(self):
        """Stop reading (call this before closing the bus), leave the last graph on
        screen and print the peaks."""
        if self._thread is None:
            return
        self._stop.set()
        self._thread.join(timeout=2.0)
        self._thread = None
        if self.sock:
            self.sock.close()
        if self.tty:
            self._draw()
            sys.stdout, sys.stderr = self._saved
            self.out.write("\033[?25h")                   # cursor back
            self.out.flush()
        parts = [f"{self.names.get(sid, sid)} {self.peak[sid]:.0f}"
                 + (f" ({self.jumps[sid]} jump{'s' if self.jumps[sid] > 1 else ''})"
                    if self.jumps[sid] else "")
                 for sid in self.ids]
        print("Highest average current (mA): " + ", ".join(parts), file=self.out, flush=True)
        if self.marking or self.marks:
            print(self.report(), file=self.out, flush=True)
        if self._log_file:
            self._log_file.close()
            print(f"Log: {self._log_file.name}", file=self.out, flush=True)

    # ---- bump test ----------------------------------------------------------
    def start_log(self, path):
        """Write every reading (and every bump you mark) to a CSV file."""
        self._log_file = open(path, "w", newline="")
        self.log = csv.writer(self._log_file)
        self.log.writerow(["t", "event"] + [f"{sid}_{self.names.get(sid, 'motor').replace(' ', '_')}_mA"
                                            for sid in self.ids] + ["red"])

    def mark(self):
        """A real bump just happened (the space key in tools/current_graph.py)."""
        t = time.monotonic() - self.t0
        with self._lock:
            self.marks.append(t)
            self.mark_rise.append({})
            if self.log:
                self.log.writerow([f"{t:.3f}", "bump"] + [""] * (len(self.ids) + 1))
        self._message(f"{t:6.1f} s  bump {len(self.marks)} marked", color=BOLD)

    def _near(self, t):
        """The marks a moment t belongs to: a key pressed up to REACTION s after it
        (or EARLY s before it)."""
        return [i for i, m in enumerate(self.marks) if t - EARLY <= m <= t + REACTION]

    def _sort_out(self, now, final=False):
        """File readings older than REACTION s (no key press can still claim them) under
        the marks they belong to, or as "away from any bump". Call with the lock held."""
        while self._recent and (final or self._recent[0][0] < now - REACTION):
            t, rises = self._recent.popleft()
            near = self._near(t)
            for sid, rise in rises.items():
                for i in near:
                    self.mark_rise[i][sid] = max(rise, self.mark_rise[i].get(sid, rise))
                if not near and rise > self.free_rise[sid][0]:
                    self.free_rise[sid] = (rise, t)

    def report(self):
        """How well the red flags matched the bumps you marked."""
        with self._lock:
            self._sort_out(0.0, final=True)
        name = lambda sid: self.names.get(sid, f"ID {sid}")
        lines = ["", f"Bump test (red = more than {self.jump:g} mA above the recent level):"]
        if not self.marks:
            lines.append("  no bumps marked - press space right after each real bump")
        caught, best = 0, []
        for i, m in enumerate(self.marks):
            flagged = any(i in self._near(t) for t, _ in self.jump_starts)
            caught += flagged
            rises = self.mark_rise[i]
            if rises:
                sid = max(rises, key=rises.get)
                best.append(rises[sid])
                rise_txt = f"largest rise: {name(sid)} {rises[sid]:+.0f} mA"
            else:
                rise_txt = "no readings around it"
            lines.append(f"  bump {i + 1:2d} at {m:6.1f} s   {'flagged' if flagged else 'MISSED ':7s}   {rise_txt}")
        stray = [(t, sid) for t, sid in self.jump_starts if not self._near(t)]
        if self.marks:
            lines.append(f"  caught {caught} of {len(self.marks)} bumps")
        if stray:
            shown = ", ".join(f"{name(sid)} at {t:.1f} s" for t, sid in stray[:5])
            lines.append(f"  red with no bump marked: {len(stray)}  ({shown}{', ...' if len(stray) > 5 else ''})")
        else:
            lines.append("  red with no bump marked: none")
        sid = max(self.ids, key=lambda s: self.free_rise[s][0])
        free, at = self.free_rise[sid]
        if at is not None:
            lines.append(f"  largest rise away from your bumps: {name(sid)} {free:+.0f} mA at {at:.1f} s")
        if best:
            low = min(best)
            if low > free:
                lines.append(f"  → every bump rose more than anything else: a threshold between "
                             f"{free:.0f} and {low:.0f} mA catches them all with no false alarms "
                             f"(try --jump {(free + low) / 2:.0f}, or graph.jump in config.json)")
            else:
                n = sum(b <= free for b in best)
                lines.append(f"  → {n} bump{'s' if n > 1 else ''} rose less than the largest change away "
                             f"from bumps: in this test current alone can't tell them apart")
        return "\n".join(lines)

    # ---- reading ------------------------------------------------------------
    def _run(self):
        period = 1.0 / self.rate
        draw_every = max(1, round(self.rate / (DRAWS_PER_SECOND if self.tty else 1)))
        next_t, k = time.monotonic(), 0
        while not self._stop.is_set():
            if self.listen:
                self._receive()
            elif self.error is None:
                try:
                    self._add(*read_currents(self.bus, self.ids, k % max(1, int(self.rate)) == 0))
                except Exception as e:                  # e.g. USB link gone: keep showing the graph
                    self.error = f"stopped reading: {e}"
            if k % draw_every == 0:
                try:
                    self._draw()
                except Exception as e:                  # never let drawing kill the program
                    self.error = f"drawing failed: {e}"
            k += 1
            next_t += period
            wait = next_t - time.monotonic()
            if wait > 0:
                self._stop.wait(wait)
            elif wait < -1.0:                           # fell far behind: don't try to catch up
                next_t = time.monotonic()

    def _receive(self):
        """Listening: ask for readings now and then, and add every reading that came in."""
        now = time.monotonic()
        if now - self._last_hello >= HELLO_EVERY:
            try:
                self.sock.sendto(b"hello", ("127.0.0.1", self.listen))
            except OSError:
                pass
            self._last_hello = now
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(data)
                ma = {int(sid): v for sid, v in msg["ma"].items()}
                limp = {int(sid): v for sid, v in msg.get("limp", {}).items()}
            except (ValueError, KeyError, TypeError):
                continue
            if self.source != msg.get("program"):
                self.source = msg.get("program")
                self._message(f"showing the motors of {self.source}")
            self._last_packet = now
            self._add(ma, limp)

    def _add(self, readings, limp):
        """One reading of every motor: {sid: mA or None}, {sid: limp or None}."""
        follow = min(1.0, 1.0 / (self.rate * LEVEL_TIME))
        t = time.monotonic() - self.t0
        rises, red = {}, []
        for sid in self.ids:
            if limp.get(sid) is not None:
                self.limp[sid] = limp[sid]
            ma = readings.get(sid)
            if ma is None:
                self.history[sid].append((None, False))
                self.now[sid] = None
                continue
            w = self.window[sid]
            w.append(abs(ma))
            avg = sum(w) / len(w)
            level = avg if self.level[sid] is None else self.level[sid]
            jumped = avg - level > self.jump
            rises[sid] = avg - level
            if jumped:
                red.append(str(sid))
            if jumped and not self.in_jump[sid]:
                self.jumps[sid] += 1
                self.jump_starts.append((t, sid))
                self._message(f"{t:6.1f} s  jump: {self._name(sid)} "
                              f"{avg:.0f} mA, {avg - level:+.0f} above its recent level")
            self.in_jump[sid] = jumped
            self.level[sid] = level + follow * (avg - level)
            self.now[sid] = avg
            self.peak[sid] = max(self.peak[sid], avg)
            self.history[sid].append((avg, jumped))
        with self._lock:
            self._recent.append((t, rises))
            self._sort_out(t)
            if self.log:
                self.log.writerow([f"{t:.3f}", ""] + [f"{self.now[sid]:.0f}" if self.now[sid] is not None
                                                      else "" for sid in self.ids] + [" ".join(red)])

    # ---- drawing ------------------------------------------------------------
    def _name(self, sid):
        return f"{self.names.get(sid, 'motor')} (ID {sid})"

    def _message(self, text, color=RED):
        if self.tty:
            with self._lock:
                self._pending.append((color + text + RESET) + "\n")
        else:
            print(text, file=self.out, flush=True)

    def _row(self, sid, graph_width):
        """(plain text, text with colors) of one motor's row."""
        samples = [(None, False)] * (self.slots - len(self.history[sid])) + list(self.history[sid])
        columns = []
        for c in range(graph_width):                    # each column: several samples
            chunk = samples[c * self.slots // graph_width:(c + 1) * self.slots // graph_width]
            values = [v for v, _ in chunk if v is not None]
            columns.append((max(values) if values else None, any(j for _, j in chunk)))
        top = max([self.scale] + [v for v, _ in columns if v is not None])
        plain, colored = [], []
        for v, jumped in columns:
            ch = " " if v is None else BARS[min(len(BARS) - 1, int(v / top * len(BARS)))]
            plain.append(ch)
            colored.append(RED + ch + RESET if jumped and v is not None else ch)
        now = "   --" if self.now[sid] is None else f"{self.now[sid]:5.0f}"
        state = ("no reply" if self.now[sid] is None and self.history[sid]
                 else "limp" if self.limp[sid] else "")
        label = f"{sid:>2} {self.names.get(sid, 'motor')[:13]:<13} {now} mA "
        tail = f" {top:4.0f} {state}"[:TAIL_WIDTH]
        dim = DIM if self.limp[sid] else ""
        return (label + "".join(plain) + tail,
                dim + label + RESET + "".join(colored) + dim + tail + RESET)

    def _draw(self):
        width, height = shutil.get_terminal_size((100, 30))
        graph_width = max(10, width - LABEL_WIDTH - TAIL_WIDTH - 1)
        elapsed = time.monotonic() - self.t0
        header = (f"Motor current (mA), average of {self.smooth} readings at {self.rate:g}/s"
                  f"   {elapsed:6.1f} s")
        if self.listen:
            if time.monotonic() - self._last_packet < 1.0:
                header += f"   from {self.source}"
            else:
                header += ("   WAITING for a program that uses the servos (arm_ik.py, "
                           "teleop.py, arm_follow.py, collision_sweep.py)")
        axis = (" " * LABEL_WIDTH + f"{'-' + format(self.seconds, 'g') + ' s':<{graph_width - 3}}now"
                + "  scale")
        note = (self.error or f"red = rose more than {self.jump:g} mA above its recent level"
                + (f"   space: mark a real bump ({len(self.marks)} so far)" if self.marking else "")
                + ("   (Ctrl+C to stop)" if self.tty else ""))
        rows = [self._row(sid, graph_width) for sid in self.ids]
        lines = [(header, BOLD + header + RESET), (axis, DIM + axis + RESET)] + rows + \
                [(note, (RED if self.error else DIM) + note + RESET)]
        if not self.tty:
            print("\n".join(plain for plain, _ in lines), file=self.out, flush=True)
            return
        lines = lines[:max(3, height - 2)]              # the block must fit on the screen
        with self._lock:
            text = "".join(self._pending)
            cut = text.rfind("\n") + 1                  # only whole lines; keep the rest
            printed, rest = text[:cut], text[cut:]
            self._pending = [rest] if rest else []
        out = []
        if self._block_lines:
            out.append(f"\r\033[{self._block_lines}A\033[J")   # back to the top of the graph
        out.append(printed)
        for plain, colored in lines:                    # never wider than the terminal
            out.append(colored if len(plain) < width else plain[:width - 1])
            out.append("\n")
        self._block_lines = len(lines)
        self.out.write("".join(out))
        self.out.flush()
