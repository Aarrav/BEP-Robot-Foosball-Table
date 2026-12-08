#!/usr/bin/env python3
"""
foosball_track.py -- read an evdev multitouch digitizer (IR touch frame),
visualise contacts live, log the raw event stream, and replay logs later.

Built for characterising an IR touch frame used as a foosball ball tracker.

Usage:
    python3 foosball_track.py                       # auto-detect, live view
    python3 foosball_track.py --device /dev/input/by-id/usb-IrScreen_cc_0013-event-if00
    python3 foosball_track.py --width-mm 1200 --height-mm 680 --log run1
    python3 foosball_track.py --replay ../logs/run1.evlog

Keys (with the window focused):
    c       clear trail
    l       start/stop logging (live only)
    r       reset statistics
    q       quit
  replay only:
    space   pause / resume
    Right   step one frame (while paused)
    + / -   faster / slower (0.25x .. 8x)
    Home    restart from the beginning

Log format (.evlog, one file per run, written to ../logs by default):
    line 1   "# " followed by a JSON header: device name and ids, the range of
             every ABS axis, the view settings (width/height mm, flips) and the
             start time -- everything needed to replay without the device.
    line 2   column names: sec,usec,type,code,value
    rest     one row per raw evdev event, with its kernel timestamp.
The data part is plain CSV, e.g. pandas.read_csv(path, skiprows=1).
Replay feeds these events through the same decoder as the live view, so a
replay is identical to what was seen live.

Requires: python3-evdev  (pip install evdev), tkinter (python3-tk).
Read access to /dev/input/event*: either run with sudo, or add yourself to
the 'input' group (sudo usermod -aG input $USER, then log out and back in).
"""

import argparse
import json
import statistics
import sys
import threading
import time
from collections import defaultdict, deque
from pathlib import Path
from queue import Empty, Queue

try:
    from evdev import InputDevice, ecodes, list_devices
except ImportError:
    sys.exit("evdev not installed.  pip install evdev")

import tkinter as tk

LOG_DIR = Path(__file__).resolve().parent.parent / "logs"
LOG_FORMAT = "foosball-evlog"
LOG_VERSION = 1

# view settings stored in the log header; on replay the header value is used
# unless the option is given explicitly on the command line
DEFAULTS = {"width_mm": 1200.0, "height_mm": 680.0,
            "flip_x": False, "flip_y": False, "swap_xy": False}

# ----------------------------------------------------------------------------
# device discovery
# ----------------------------------------------------------------------------

def find_device(explicit=None):
    if explicit:
        return InputDevice(explicit)
    candidates = []
    for path in list_devices():
        try:
            dev = InputDevice(path)
        except PermissionError:
            continue
        caps = dev.capabilities()
        abs_codes = {c for c, _ in caps.get(ecodes.EV_ABS, [])}
        # a multitouch digitizer, not a mouse
        if ecodes.ABS_MT_POSITION_X in abs_codes or ecodes.ABS_X in abs_codes:
            if ecodes.EV_REL not in caps:
                candidates.append(dev)
    if not candidates:
        sys.exit("No absolute-pointer device found. Pass --device explicitly.")
    if len(candidates) > 1:
        print("Multiple candidates:")
        for d in candidates:
            print(f"  {d.path}  {d.name}")
        print(f"Using {candidates[0].path}. Override with --device.")
    return candidates[0]


def abs_name(code):
    n = ecodes.ABS.get(code, str(code))
    return n[0] if isinstance(n, list) else n


class DeviceInfo:
    """What the GUI needs to know about the device: from the live device, or
    from a log header when replaying."""

    def __init__(self, name, path, ids, abs_info):
        self.name = name
        self.path = path
        self.ids = ids
        self.abs = abs_info            # {code: {"min": .., "max": .., ...}}

    @classmethod
    def from_device(cls, dev):
        abs_info = {c: {"min": i.min, "max": i.max, "fuzz": i.fuzz,
                        "flat": i.flat, "resolution": i.resolution}
                    for c, i in dev.capabilities().get(ecodes.EV_ABS, [])}
        ids = {"bustype": dev.info.bustype, "vendor": dev.info.vendor,
               "product": dev.info.product, "version": dev.info.version}
        return cls(dev.name, dev.path, ids, abs_info)

    @classmethod
    def from_header(cls, header):
        d = header["device"]
        return cls(d["name"], d["path"], d.get("ids", {}),
                   {int(c): v for c, v in d["abs"].items()})

    def to_header(self):
        return {"name": self.name, "path": self.path, "ids": self.ids,
                "abs": {str(c): dict(v, name=abs_name(c))
                        for c, v in sorted(self.abs.items())}}

    def axis_range(self, code):
        v = self.abs.get(code)
        return (v["min"], v["max"]) if v else None


# ----------------------------------------------------------------------------
# MT type-B decoder -- raw events in, one snapshot per SYN_REPORT out
# ----------------------------------------------------------------------------

class Decoder:
    def __init__(self):
        self.reset()

    def reset(self):
        self.slot = 0
        self.slots = defaultdict(lambda: {"x": None, "y": None, "id": -1,
                                          "major": 0, "minor": 0})
        self.single = {"x": None, "y": None}   # fallback for ABS_X / ABS_Y only
        self.touch = 0
        self.dirty = False
        self.seen = False

    def feed(self, sec, usec, etype, code, value):
        """Returns (ts, live, touch) on a SYN_REPORT that changed something,
        otherwise None."""
        self.seen = True
        if etype == ecodes.EV_ABS:
            slots, slot = self.slots, self.slot
            if code == ecodes.ABS_MT_SLOT:
                self.slot = value
            elif code == ecodes.ABS_MT_TRACKING_ID:
                slots[slot]["id"] = value
                if value == -1:                       # contact lifted
                    slots[slot]["x"] = slots[slot]["y"] = None
            elif code == ecodes.ABS_MT_POSITION_X:
                slots[slot]["x"] = value
            elif code == ecodes.ABS_MT_POSITION_Y:
                slots[slot]["y"] = value
            elif code == ecodes.ABS_MT_TOUCH_MAJOR:
                slots[slot]["major"] = value
            elif code == ecodes.ABS_MT_TOUCH_MINOR:
                slots[slot]["minor"] = value
            elif code == ecodes.ABS_X:
                self.single["x"] = value
            elif code == ecodes.ABS_Y:
                self.single["y"] = value
            self.dirty = True

        elif etype == ecodes.EV_KEY and code == ecodes.BTN_TOUCH:
            self.touch = value
            self.dirty = True

        elif etype == ecodes.EV_SYN and code == ecodes.SYN_REPORT:
            if not self.dirty:
                return None
            ts = sec + usec / 1e6                     # kernel timestamp
            live = {s: dict(v) for s, v in self.slots.items()
                    if v["x"] is not None and v["y"] is not None}
            if not live and self.single["x"] is not None and self.touch:
                live = {0: {"x": self.single["x"], "y": self.single["y"],
                            "id": -2, "major": 0, "minor": 0}}
            self.dirty = False
            return ts, live, self.touch
        return None

    def state_events(self):
        """Events that rebuild the current decoder state from scratch.

        Type-B devices only send values that change, so a log started while a
        contact is down would otherwise miss its position; these events are
        written at the head of such a log."""
        if not self.seen:
            return []
        A = ecodes.EV_ABS
        ev = []
        for s, v in sorted(self.slots.items()):
            if v["id"] < 0:
                continue
            ev += [(A, ecodes.ABS_MT_SLOT, s),
                   (A, ecodes.ABS_MT_TRACKING_ID, v["id"])]
            if v["x"] is not None:
                ev += [(A, ecodes.ABS_MT_POSITION_X, v["x"]),
                       (A, ecodes.ABS_MT_POSITION_Y, v["y"]),
                       (A, ecodes.ABS_MT_TOUCH_MAJOR, v["major"]),
                       (A, ecodes.ABS_MT_TOUCH_MINOR, v["minor"])]
        ev.append((A, ecodes.ABS_MT_SLOT, self.slot))
        if self.single["x"] is not None:
            ev += [(A, ecodes.ABS_X, self.single["x"]),
                   (A, ecodes.ABS_Y, self.single["y"])]
        ev.append((ecodes.EV_KEY, ecodes.BTN_TOUCH, self.touch))
        return ev


# ----------------------------------------------------------------------------
# event log files
# ----------------------------------------------------------------------------

def new_log_path(name, log_dir):
    """Bare names go into log_dir; never overwrite an existing log."""
    p = Path(name or time.strftime("run_%Y%m%d_%H%M%S"))
    if p.suffix != ".evlog":
        p = p.with_name(p.name + ".evlog")
    if p.parent == Path("."):
        p = Path(log_dir) / p
    p.parent.mkdir(parents=True, exist_ok=True)
    stem, n = p.stem, 1
    while p.exists():
        p = p.with_name(f"{stem}_{n}.evlog")
        n += 1
    return p


class EventLog:
    def __init__(self, path, header, flush_every=0.5):
        self.path = Path(path)
        self.f = open(self.path, "x", newline="")
        self.f.write("# " + json.dumps(header) + "\n")
        self.f.write("sec,usec,type,code,value\n")
        self.n = 0
        self.flush_every = flush_every
        self.last_flush = time.monotonic()

    def write(self, sec, usec, etype, code, value):
        self.f.write(f"{sec},{usec},{etype},{code},{value}\n")
        self.n += 1

    def maybe_flush(self):
        now = time.monotonic()
        if now - self.last_flush >= self.flush_every:
            self.f.flush()
            self.last_flush = now

    def close(self):
        self.f.close()


def read_log(path):
    with open(path) as f:
        first = f.readline()
        if not first.startswith("# "):
            sys.exit(f"{path}: not an .evlog file (no header line)")
        header = json.loads(first[2:])
        if header.get("format") != LOG_FORMAT:
            sys.exit(f"{path}: unknown log format {header.get('format')!r}")
        f.readline()                                  # column names
        events = []
        for lineno, line in enumerate(f, start=3):
            line = line.strip()
            if not line:
                continue
            try:
                sec, usec, etype, code, value = (int(v) for v in line.split(","))
            except ValueError:
                # most likely a half-written last line after a crash
                print(f"{path}:{lineno}: skipping malformed line {line!r}")
                continue
            events.append((sec, usec, etype, code, value))
    return header, events


# ----------------------------------------------------------------------------
# event sources -- threads that put ("frame", ts, live, touch), ("error", msg),
# ("reset",) and ("eof",) items on the GUI queue
# ----------------------------------------------------------------------------

class Reader(threading.Thread):
    """Live device. Also writes every raw event to the log while logging."""
    daemon = True

    def __init__(self, dev, out_q):
        super().__init__()
        self.dev = dev
        self.q = out_q
        self.stop_flag = threading.Event()
        self.decoder = Decoder()
        self.log = None
        self.log_lock = threading.Lock()
        self._need_state = False

    def start_log(self, log):
        with self.log_lock:
            self.log = log
            self._need_state = True

    def stop_log(self):
        with self.log_lock:
            log, self.log = self.log, None
        if log:
            log.close()
        return log

    def flush_log(self):
        with self.log_lock:
            if self.log:
                self.log.maybe_flush()

    def stop(self):
        self.stop_flag.set()

    def run(self):
        try:
            for e in self.dev.read_loop():
                if self.stop_flag.is_set():
                    return
                with self.log_lock:
                    if self.log:
                        if self._need_state:
                            for t, c, v in self.decoder.state_events():
                                self.log.write(e.sec, e.usec, t, c, v)
                            self._need_state = False
                        self.log.write(e.sec, e.usec, e.type, e.code, e.value)
                snap = self.decoder.feed(e.sec, e.usec, e.type, e.code, e.value)
                if snap:
                    self.q.put(("frame",) + snap)
        except OSError as exc:
            self.q.put(("error", f"device went away: {exc}"))


class ReplayReader(threading.Thread):
    """Plays a recorded event list back with its original timing."""
    daemon = True
    SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0)

    def __init__(self, events, out_q):
        super().__init__()
        self.events = events
        self.q = out_q
        self.stop_flag = threading.Event()
        self.cv = threading.Condition()
        self.speed = 1.0
        self.paused = False
        self.finished = False
        self._steps = 0
        self._restart = False
        self._reanchor = True
        self.t_first = self._t(0)
        self.duration = self._t(len(events) - 1) - self.t_first
        self.pos = 0.0                  # seconds into the log

    def _t(self, i):
        sec, usec = self.events[i][:2]
        return sec + usec / 1e6

    # -- controls, called from the GUI thread --------------------------------

    def toggle_pause(self):
        with self.cv:
            self.paused = not self.paused
            self._reanchor = True
            self.cv.notify()

    def step(self):
        with self.cv:
            if self.paused:
                self._steps += 1
                self.cv.notify()

    def change_speed(self, direction):
        with self.cv:
            i = self.SPEEDS.index(self.speed) + direction
            self.speed = self.SPEEDS[max(0, min(len(self.SPEEDS) - 1, i))]
            self._reanchor = True
            self.cv.notify()

    def restart(self):
        with self.cv:
            self._restart = True
            self.cv.notify()

    def stop(self):
        self.stop_flag.set()
        with self.cv:
            self.cv.notify()

    # -- playback ------------------------------------------------------------

    def run(self):
        dec = Decoder()
        i, n = 0, len(self.events)
        anchor_t = anchor_wall = 0.0
        while not self.stop_flag.is_set():
            with self.cv:
                if self._restart:
                    self._restart = False
                    dec.reset()
                    i = 0
                    self._steps = 0
                    self.pos = 0.0
                    self.finished = False
                    self._reanchor = True
                    self.q.put(("reset",))
                if i >= n:
                    if not self.finished:
                        self.finished = True
                        self.q.put(("eof",))
                    self.cv.wait(0.1)
                    continue
                if self._reanchor:
                    anchor_t, anchor_wall = self._t(i), time.monotonic()
                    self._reanchor = False
                stepping = self.paused
                if self.paused:
                    if self._steps == 0:
                        self.cv.wait(0.1)
                        continue
                else:
                    due = anchor_wall + (self._t(i) - anchor_t) / self.speed
                    delay = due - time.monotonic()
                    if delay > 0:
                        self.cv.wait(min(delay, 0.05))
                        continue

            snap = dec.feed(*self.events[i])
            self.pos = self._t(i) - self.t_first
            i += 1
            if snap:
                self.q.put(("frame",) + snap)
                if stepping:
                    with self.cv:
                        self._steps = max(0, self._steps - 1)


# ----------------------------------------------------------------------------
# statistics
# ----------------------------------------------------------------------------

class Stats:
    def __init__(self):
        self.reset()

    def reset(self):
        self.intervals = deque(maxlen=3000)
        self.n = 0
        self.dropouts = 0
        self.max_gap = 0.0
        self.last_ts = None
        self.xs = set()
        self.ys = set()
        self.ids_seen = set()
        self.id_changes = 0
        self.max_contacts = 0
        self.major_nonzero = False
        self.t0 = None

    def update(self, ts, live):
        if self.t0 is None:
            self.t0 = ts
        if self.last_ts is not None:
            dt = ts - self.last_ts
            self.intervals.append(dt)
            if dt > self.max_gap:
                self.max_gap = dt
            med = self.median_dt()
            if med and dt > 2.5 * med:
                self.dropouts += 1
        self.last_ts = ts
        self.n += 1
        self.max_contacts = max(self.max_contacts, len(live))
        for s in live.values():
            self.xs.add(s["x"])
            self.ys.add(s["y"])
            if s["major"]:
                self.major_nonzero = True
            if s["id"] >= 0 and s["id"] not in self.ids_seen:
                self.ids_seen.add(s["id"])
                self.id_changes += 1

    def median_dt(self):
        return statistics.median(self.intervals) if self.intervals else None

    def rate(self):
        m = self.median_dt()
        return 1.0 / m if m else 0.0

    def jitter_ms(self):
        if len(self.intervals) < 10:
            return 0.0
        return (max(self.intervals) - min(self.intervals)) * 1000

    def quantum(self, vals):
        """Smallest non-zero step between distinct reported values."""
        if len(vals) < 3:
            return None
        s = sorted(vals)
        diffs = [b - a for a, b in zip(s, s[1:]) if b - a > 0]
        return min(diffs) if diffs else None


# ----------------------------------------------------------------------------
# GUI
# ----------------------------------------------------------------------------

PALETTE = ["#ff4b4b", "#4bc0ff", "#7bff4b", "#ffd24b", "#c56bff",
           "#4bffd2", "#ff8f4b", "#8f9bff", "#ff4bd2", "#b0b0b0"]


class App:
    def __init__(self, root, info, args, dev=None, events=None):
        self.root = root
        self.info_dev = info
        self.args = args
        self.replay = dev is None
        self.q = Queue()
        self.stats = Stats()
        self.trail = deque(maxlen=args.trail)
        self.log = None
        self.last_live = {}
        self.error = None
        self.status = None

        xr = info.axis_range(ecodes.ABS_MT_POSITION_X) or info.axis_range(ecodes.ABS_X)
        yr = info.axis_range(ecodes.ABS_MT_POSITION_Y) or info.axis_range(ecodes.ABS_Y)
        if not xr or not yr:
            sys.exit("Device reports no X/Y axis ranges.")
        self.xmin, self.xmax = xr
        self.ymin, self.ymax = yr

        # counts per mm, assuming the frame spans the given physical size
        self.kx = (self.xmax - self.xmin) / args.width_mm
        self.ky = (self.ymax - self.ymin) / args.height_mm

        # canvas keeps the *physical* aspect ratio, not the logical square one
        self.W = args.canvas_width
        self.H = int(self.W * args.height_mm / args.width_mm)

        if self.replay:
            root.title(f"REPLAY {Path(args.replay).name} -- {info.name}")
        else:
            root.title(f"{info.name} -- {info.path}")
        root.configure(bg="#111318")

        self.canvas = tk.Canvas(root, width=self.W, height=self.H,
                                bg="#0d3b1e", highlightthickness=0)
        self.canvas.pack(padx=10, pady=(10, 4))
        self.draw_pitch()

        self.info = tk.Label(root, text="", font=("DejaVu Sans Mono", 10),
                             justify="left", anchor="w", bg="#111318",
                             fg="#d8dbe0")
        self.info.pack(fill="x", padx=12, pady=(0, 4))

        hint = ("space pause   → step   +/- speed   Home restart   "
                "c clear trail   r reset stats   q quit") if self.replay else \
               "c clear trail   l toggle log   r reset stats   q quit"
        self.hint = tk.Label(root, text=hint, font=("DejaVu Sans", 9),
                             bg="#111318", fg="#6b7280")
        self.hint.pack(fill="x", padx=12, pady=(0, 10))

        root.bind("<Key>", self.on_key)

        if self.replay:
            self.reader = ReplayReader(events, self.q)
        else:
            self.reader = Reader(dev, self.q)
            if args.log is not None:
                self.start_log(args.log)
        self.reader.start()
        self.root.after(16, self.tick)

    # -- drawing -------------------------------------------------------------

    def draw_pitch(self):
        c = self.canvas
        c.create_rectangle(2, 2, self.W - 2, self.H - 2,
                           outline="#2f6b45", width=2)
        c.create_line(self.W / 2, 0, self.W / 2, self.H, fill="#2f6b45")
        c.create_oval(self.W / 2 - 40, self.H / 2 - 40,
                      self.W / 2 + 40, self.H / 2 + 40, outline="#2f6b45")
        if self.args.rods:
            for frac in (0.09, 0.22, 0.41, 0.59, 0.78, 0.91):
                x = frac * self.W
                c.create_line(x, 0, x, self.H, fill="#3d4450", dash=(4, 4))

    def to_px(self, x, y):
        fx = (x - self.xmin) / (self.xmax - self.xmin)
        fy = (y - self.ymin) / (self.ymax - self.ymin)
        if self.args.flip_x:
            fx = 1 - fx
        if self.args.flip_y:
            fy = 1 - fy
        if self.args.swap_xy:
            fx, fy = fy, fx
        return fx * self.W, fy * self.H

    def redraw(self):
        c = self.canvas
        c.delete("dyn")

        pts = list(self.trail)
        for i in range(1, len(pts)):
            (x0, y0, s0), (x1, y1, s1) = pts[i - 1], pts[i]
            if s0 != s1:
                continue
            px0, py0 = self.to_px(x0, y0)
            px1, py1 = self.to_px(x1, y1)
            shade = int(40 + 160 * i / len(pts))
            c.create_line(px0, py0, px1, py1, tags="dyn", width=2,
                          fill=f"#{shade:02x}{shade:02x}{shade:02x}")

        for slot, s in self.last_live.items():
            px, py = self.to_px(s["x"], s["y"])
            col = PALETTE[slot % len(PALETTE)]
            r = 9
            c.create_oval(px - r, py - r, px + r, py + r,
                          fill=col, outline="white", width=2, tags="dyn")
            c.create_text(px, py - 18, text=f"s{slot} id{s['id']}",
                          fill=col, font=("DejaVu Sans Mono", 8), tags="dyn")

    # -- stats panel ---------------------------------------------------------

    def update_info(self):
        st = self.stats
        qx = st.quantum(st.xs)
        qy = st.quantum(st.ys)
        elapsed = (st.last_ts - st.t0) if st.t0 and st.last_ts else 0.0

        if self.last_live:
            s = next(iter(self.last_live.values()))
            pos = (f"x={s['x']:5d} y={s['y']:5d}  "
                   f"({(s['x'] - self.xmin) / self.kx:6.1f}, "
                   f"{(s['y'] - self.ymin) / self.ky:6.1f}) mm  "
                   f"major={s['major']} minor={s['minor']}")
        else:
            pos = "-- no contact --"

        if self.replay:
            rp = self.reader
            mode = (f"REPLAY  {rp.pos:6.1f} / {rp.duration:.1f} s   "
                    f"speed {rp.speed:g}x"
                    f"{'   PAUSED' if rp.paused else ''}")
        elif self.log:
            mode = f"logging: {self.log.path.name} ({self.log.n} events)"
        else:
            mode = "logging: off"

        lines = [
            pos,
            f"reports {st.n:<7d} {st.rate():6.1f} Hz (median)   "
            f"jitter {st.jitter_ms():5.1f} ms   "
            f"max gap {st.max_gap * 1000:6.1f} ms   dropouts {st.dropouts}",
            f"quantum  x {qx} counts ({qx / self.kx:.2f} mm)" if qx
            else "quantum  x ?",
            f"quantum  y {qy} counts ({qy / self.ky:.2f} mm)" if qy
            else "quantum  y ?",
            f"contacts now {len(self.last_live)}  max seen {st.max_contacts}   "
            f"tracking ids used {st.id_changes}   "
            f"TOUCH_MAJOR populated: {'yes' if st.major_nonzero else 'NO'}",
            f"scale  {self.kx:.2f} counts/mm in x, {self.ky:.2f} in y   "
            f"elapsed {elapsed:6.1f} s   {mode}",
        ]
        if self.status:
            lines.append(f"-- {self.status}")
        if self.error:
            lines.append(f"!! {self.error}")
        self.info.config(text="\n".join(lines))

    # -- logging -------------------------------------------------------------

    def start_log(self, name=None):
        path = new_log_path(name, self.args.log_dir)
        header = {
            "format": LOG_FORMAT,
            "version": LOG_VERSION,
            "created": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "device": self.info_dev.to_header(),
            "settings": {k: getattr(self.args, k) for k in DEFAULTS},
        }
        self.log = EventLog(path, header)
        self.reader.start_log(self.log)
        print(f"Logging to {path}")

    def stop_log(self):
        log = self.reader.stop_log()
        self.log = None
        if log:
            print(f"Saved {log.path} ({log.n} events)")

    # -- main loop -----------------------------------------------------------

    def tick(self):
        got = False
        while True:
            try:
                item = self.q.get_nowait()
            except Empty:
                break
            kind = item[0]
            if kind == "frame":
                _, ts, live, _touch = item
                self.stats.update(ts, live)
                for slot, s in live.items():
                    self.trail.append((s["x"], s["y"], slot))
                self.last_live = live
                got = True
            elif kind == "reset":
                self.stats.reset()
                self.trail.clear()
                self.last_live = {}
                self.status = None
                got = True
            elif kind == "eof":
                self.status = "end of log -- Home to restart"
            elif kind == "error":
                self.error = item[1]
                break

        if not self.replay:
            self.reader.flush_log()
        if got or self.error:
            self.redraw()
        self.update_info()
        self.root.after(16, self.tick)

    def on_key(self, event):
        k = event.keysym.lower()
        if k == "q":
            self.quit()
        elif k == "c":
            self.trail.clear()
            self.redraw()
        elif k == "r":
            self.stats.reset()
        elif k == "l" and not self.replay:
            if self.log:
                self.stop_log()
            else:
                self.start_log()
        elif self.replay:
            rp = self.reader
            if k == "space":
                rp.toggle_pause()
            elif k == "right":
                rp.step()
            elif k in ("plus", "equal", "kp_add"):
                rp.change_speed(+1)
            elif k in ("minus", "underscore", "kp_subtract"):
                rp.change_speed(-1)
            elif k == "home":
                rp.restart()

    def quit(self):
        self.reader.stop()
        if not self.replay:
            self.stop_log()
        st = self.stats
        print(f"\n{st.n} reports, median {st.rate():.1f} Hz, "
              f"max gap {st.max_gap * 1000:.1f} ms, dropouts {st.dropouts}")
        qx, qy = st.quantum(st.xs), st.quantum(st.ys)
        if qx:
            print(f"x quantum {qx} counts = {qx / self.kx:.2f} mm")
        if qy:
            print(f"y quantum {qy} counts = {qy / self.ky:.2f} mm")
        self.root.destroy()


# ----------------------------------------------------------------------------

def apply_settings(args, stored):
    """Fill view settings not given on the command line: from the log header
    when replaying, otherwise from DEFAULTS."""
    for k, default in DEFAULTS.items():
        if getattr(args, k) is None:
            setattr(args, k, stored.get(k, default))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--device", help="/dev/input/eventN or a by-id path")
    p.add_argument("--replay", metavar="EVLOG",
                   help="replay a recorded .evlog file instead of reading a device")
    p.add_argument("--log", nargs="?", const="", metavar="NAME",
                   help="start logging immediately; optional file name "
                        "(a bare name goes into --log-dir)")
    p.add_argument("--log-dir", type=Path, default=LOG_DIR,
                   help=f"where logs are written (default {LOG_DIR})")
    p.add_argument("--width-mm", type=float, default=None,
                   help="physical span of the frame along x (default 1200; "
                        "on replay, the value stored in the log)")
    p.add_argument("--height-mm", type=float, default=None,
                   help="physical span of the frame along y (default 680; "
                        "on replay, the value stored in the log)")
    p.add_argument("--canvas-width", type=int, default=900)
    p.add_argument("--trail", type=int, default=400, help="trail length in samples")
    p.add_argument("--flip-x", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--flip-y", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--swap-xy", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--rods", action="store_true", help="draw rod guide lines")
    p.add_argument("--grab", action=argparse.BooleanOptionalAction, default=True,
                   help="take exclusive access to the device so it does not "
                        "also move the system cursor (default on; --no-grab "
                        "to let the desktop see it too)")
    args = p.parse_args()

    dev = events = None
    if args.replay:
        if args.log is not None or args.device:
            p.error("--log and --device cannot be used with --replay")
        header, events = read_log(args.replay)
        if not events:
            sys.exit(f"{args.replay}: no events in log")
        info = DeviceInfo.from_header(header)
        apply_settings(args, header.get("settings", {}))
        dur = (events[-1][0] + events[-1][1] / 1e6) - (events[0][0] + events[0][1] / 1e6)
        print(f"Replaying {args.replay}: {len(events)} events, {dur:.1f} s, "
              f"recorded {header.get('created', '?')} from {info.name}")
    else:
        dev = find_device(args.device)
        info = DeviceInfo.from_device(dev)
        apply_settings(args, {})
        print(f"Using {dev.path}  ({dev.name})")
        if args.grab:
            try:
                dev.grab()
                print("Device grabbed -- cursor will not move "
                      "(use --no-grab to allow it).")
            except OSError as exc:
                print(f"Could not grab device ({exc}); another program may "
                      "have it grabbed. The cursor will still move.")

    root = tk.Tk()
    app = App(root, info, args, dev=dev, events=events)
    root.protocol("WM_DELETE_WINDOW", app.quit)
    root.mainloop()


if __name__ == "__main__":
    main()
