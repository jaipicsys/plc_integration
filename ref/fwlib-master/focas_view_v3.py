#!/usr/bin/env python3
"""Pick a CNC, tick what you want to see, press Read. Read-only. Uses the FANUC FOCAS DLLs.

Windows only. Put these in the same folder as this script:
  Fwlib32.dll, fwlibe1.dll, fwlib30i.dll   (32-bit, so you need 32-bit Python)
  or Fwlib64.dll, fwlibe64.dll, fwlib30i64.dll   (64-bit, so you need 64-bit Python)
Optional: machines.csv (columns name,ip,port) fills the machine list.

  python focas_view.py          window (can log to a CSV file, see "Start logging")
  python focas_view.py --text   terminal only
"""
import csv
import ctypes as C
import datetime as dt
import os
import queue
import re
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
MIN_INTERVAL_MS = 500
DEFAULT_INTERVAL_MS = 1000
LOG_DIR = os.path.join(HERE, "logs")
BITS = struct.calcsize("P") * 8

HINTS = {
    -17: "protocol error: wrong DLL set for this control?",
    -16: "network problem: check IP address, cable and the FOCAS2 port on the CNC",
    -15: "a FANUC DLL is missing or is the wrong bitness",
    -8: "library handle error",
    -7: "CNC/PMC version mismatch",
    -1: "CNC is busy, try again",
    1: "function not available on this control",
    3: "data number or address out of range",
    4: "data type error",
    6: "option not available on this control",
    11: "path error",
}


class FocasError(Exception):
    def __init__(self, function, code):
        hint = HINTS.get(code, "see FANUC FOCAS documentation")
        super().__init__(f"{function} returned {code} ({hint})")
        self.code = code


# Structures as defined in fwlib32.h (checked: sizes and offsets match).
class ODBST(C.Structure):
    _pack_ = 4
    _fields_ = [(n, C.c_short) for n in ("hdck", "tmmode", "aut", "run", "motion",
                                         "mstb", "emergency", "alarm", "edit")]


class ODBACT(C.Structure):
    _pack_ = 4
    _fields_ = [("dummy", C.c_short * 2), ("data", C.c_int32)]


class IODBPSD(C.Structure):
    _pack_ = 4
    _fields_ = [("datano", C.c_short), ("type", C.c_short),
                ("ldata", C.c_int32), ("spare", C.c_ubyte * 120)]


class IODBPMC(C.Structure):
    _pack_ = 4
    _fields_ = [("type_a", C.c_short), ("type_d", C.c_short),
                ("datano_s", C.c_short), ("datano_e", C.c_short),
                ("cdata", C.c_ubyte * 64)]


class ODBPRO(C.Structure):
    _pack_ = 4
    _fields_ = [("dummy", C.c_short * 2), ("data", C.c_short), ("mdata", C.c_short)]


class ODBEXEPRG(C.Structure):
    _pack_ = 4
    _fields_ = [("name", C.c_char * 36), ("o_num", C.c_int32)]


class ODBSYS(C.Structure):
    _pack_ = 4
    _fields_ = [("addinfo", C.c_short), ("max_axis", C.c_short),
                ("cnc_type", C.c_char * 2), ("mt_type", C.c_char * 2),
                ("series", C.c_char * 4), ("version", C.c_char * 4),
                ("axes", C.c_char * 2)]


def load_library():
    if sys.platform != "win32":
        raise RuntimeError("The FANUC DLLs only work on Windows")
    name = "Fwlib64.dll" if BITS == 64 else "Fwlib32.dll"
    path = os.path.join(HERE, name)
    if not os.path.exists(path):
        other = "Fwlib32.dll" if BITS == 64 else "Fwlib64.dll"
        extra = (f" You have {other}, which needs {32 if BITS == 64 else 64}-bit Python."
                 if os.path.exists(os.path.join(HERE, other)) else "")
        raise RuntimeError(f"{name} not found in {HERE}. You are running {BITS}-bit Python.{extra}")
    os.environ["PATH"] = HERE + os.pathsep + os.environ["PATH"]
    os.add_dll_directory(HERE)
    lib = C.WinDLL(path)
    try:                                   # newer library versions want this first
        lib.cnc_startupprocess.restype = C.c_short
        lib.cnc_startupprocess(0, os.path.join(os.environ.get("TEMP", HERE), "focas.log").encode())
    except AttributeError:
        pass
    return lib


class Session:
    """One connection to one CNC. Use with 'with'."""

    def __init__(self, lib, ip, port, timeout=10):
        self.lib, self.ip, self.port, self.timeout, self.handle = lib, ip, port, timeout, None

    def open(self):
        handle = C.c_ushort(0)
        code = self.lib.cnc_allclibhndl3(self.ip.encode(), C.c_ushort(self.port),
                                         C.c_int32(self.timeout), C.byref(handle))
        if code != 0:
            raise FocasError("connect", code)
        self.handle = handle.value
        return self

    def close(self):
        if self.handle is not None:
            self.lib.cnc_freelibhndl(C.c_ushort(self.handle))
            self.handle = None

    __enter__ = open

    def __exit__(self, *_):
        self.close()

    def call(self, name, *args):
        code = getattr(self.lib, name)(C.c_ushort(self.handle), *args)
        if code != 0:
            raise FocasError(name, code)

    def param(self, number):
        buf = IODBPSD()
        self.call("cnc_rdparam", C.c_short(number), C.c_short(0), C.c_short(8), C.byref(buf))
        return buf.ldata

    def pmc(self, section, first, count):
        """PMC bytes. Section 0 = G, 1 = F."""
        buf = IODBPMC()
        self.call("pmc_rdpmcrng", C.c_short(section), C.c_short(0), C.c_ushort(first),
                  C.c_ushort(first + count - 1), C.c_ushort(8 + count), C.byref(buf))
        return list(buf.cdata[:count])

    def status(self):
        buf = ODBST()
        self.call("cnc_statinfo", C.byref(buf))
        return buf

    def actual(self, function):
        buf = ODBACT()
        self.call(function, C.byref(buf))
        return buf.data


def hms(s, ms_param):
    """FANUC stores times as milliseconds plus minutes (in the next parameter)."""
    secs = int(s.param(ms_param + 1) * 60 + s.param(ms_param) / 1000)
    return f"{secs // 3600} h {secs % 3600 // 60:02} min {secs % 60:02} s"


def mode_of(f3):
    names = ((5, "MEMORY"), (4, "REMOTE"), (3, "MDI"), (6, "EDIT"),
             (2, "JOG"), (1, "HANDLE"), (0, "INC"))
    return next((n for bit, n in names if f3 >> bit & 1), "OTHER")


def machine_state(s):
    f0, f1 = s.pmc(1, 0, 2)               # F0, F1: signals from the CNC
    return state_from(f0, f1, s.pmc(0, 8, 1)[0])


def state_from(f0, f1, g8):
    if not g8 & 0x10:
        return "emergency stop"            # G8.4 is 0 during E-stop
    if f1 & 0x01:
        return "alarm"                     # F1.0
    if f0 & 0x20:
        return "running"                   # F0.5 cycle start lamp
    if f0 & 0x10:
        return "feed hold"                 # F0.4
    if f0 & 0x80:
        return "stopped"                   # F0.7 in automatic operation
    return "idle"


def program(s):
    try:
        buf = ODBEXEPRG()
        s.call("cnc_exeprgname", C.byref(buf))
        return buf.name.decode(errors="replace").strip() or f"O{buf.o_num:04}"
    except FocasError:                     # older control: fall back to the number
        buf = ODBPRO()
        s.call("cnc_rdprgnum", C.byref(buf))
        return f"O{buf.mdata:04}"


def _alarm_struct(size):
    class Alarm(C.Structure):
        _pack_ = 4
        _fields_ = [("alm_no", C.c_int32), ("type", C.c_short), ("axis", C.c_short),
                    ("dummy", C.c_short), ("msg_len", C.c_short), ("alm_msg", C.c_char * size)]
    return Alarm


# Newest function first: longer message text. Older controls may only have the later ones.
ALARM_READERS = (("cnc_rdalmmsg3", _alarm_struct(256)),
                 ("cnc_rdalmmsg2", _alarm_struct(64)),
                 ("cnc_rdalmmsg", _alarm_struct(32)))


# Alarm type numbers as I remember them from FANUC's FOCAS documentation (cnc_rdalmmsg).
# Not checked against your manuals: compare with the alarm screen on the CNC.
ALARM_TYPES = {0: "SW", 1: "PW", 2: "IO", 3: "PS", 4: "OT", 5: "OH", 6: "SV", 7: "SR",
               8: "MC", 9: "SP", 10: "DS", 11: "IE", 12: "BG", 13: "SN", 15: "EX", 19: "PC"}


def alarm_code(number, kind):
    letters = ALARM_TYPES.get(kind)
    return f"{letters}{number:04}" if letters else f"{number} (type {kind})"


def read_alarm_messages(s):
    """The CNC's active alarms as a list of dicts. None if this library cannot read them."""
    last = None
    for name, cls in ALARM_READERS:
        buf, num = (cls * 10)(), C.c_short(10)
        try:
            s.call(name, C.c_short(-1), C.byref(num), buf)
        except AttributeError:              # this library version lacks the function
            continue
        except FocasError as e:
            if e.code < 0:
                raise
            last = e
            continue
        return [{"no": a.alm_no, "type": a.type, "axis": a.axis,
                 "code": alarm_code(a.alm_no, a.type),
                 "message": " ".join(a.alm_msg.decode("ascii", "replace").split())}
                for a in buf[:max(0, min(num.value, 10))]]
    if last:
        raise last
    return None


def alarm_text(alarms):
    return " | ".join(f"{a['code']}: {a['message']}" if a["message"] else a["code"]
                      for a in alarms)


def alarm_messages(s):
    """Active alarms as 'code: text | code: text', or 'none'."""
    if not s.pmc(1, 1, 1)[0] & 0x01:       # F1.0 AL: no alarm, so nothing to read
        return "none"
    alarms = read_alarm_messages(s)
    if alarms is None:
        return None
    return alarm_text(alarms) or "alarm active (no message returned)"


def model(s):
    buf = ODBSYS()
    s.call("cnc_sysinfo", C.byref(buf))
    text = lambda b: b.decode(errors="replace").strip()
    return f"{text(buf.cnc_type)} {text(buf.mt_type)} series {text(buf.series)} v{text(buf.version)}"


RUN = {0: "reset", 1: "stop", 2: "hold", 3: "start", 4: "MSTR"}

# Add a line here to offer another value. Each takes the open Session.
ITEMS = {
    "Machine state": machine_state,
    "Mode": lambda s: mode_of(s.pmc(1, 3, 1)[0]),
    "Alarm": lambda s: "YES" if s.pmc(1, 1, 1)[0] & 0x01 else "no",
    "Alarm messages": alarm_messages,
    "Emergency stop": lambda s: "no" if s.pmc(0, 8, 1)[0] & 0x10 else "YES",
    "Parts count (6711)": lambda s: s.param(6711),
    "Parts total (6712)": lambda s: s.param(6712),
    "Parts required (6713)": lambda s: s.param(6713),
    "Program number": program,
    "Feed rate": lambda s: s.actual("cnc_actf"),
    "Spindle speed": lambda s: s.actual("cnc_acts"),
    "Run time total": lambda s: hms(s, 6751),
    "Cutting time total": lambda s: hms(s, 6753),
    "Last cycle time": lambda s: hms(s, 6757),
    "Power-on time": lambda s: f"{s.param(6750) // 60} h {s.param(6750) % 60:02} min",
    "Control model": model,
    "Run status (CNC's own)": lambda s: RUN.get(s.status().run, s.status().run),
}
DEFAULT_ON = ("Machine state", "Parts total (6712)", "Alarm messages")

_lib = None


def get_lib():
    global _lib
    if _lib is None:
        _lib = load_library()
    return _lib


def load_machines():
    path = os.path.join(HERE, "machines.csv")
    if not os.path.exists(path):
        return {}
    with open(path, newline="", encoding="utf-8-sig") as fh:
        return {r["name"].strip(): (r["ip"].strip(), int(r.get("port") or 8193))
                for r in csv.DictReader(fh)}


def read_snapshot(ip, port, names):
    """One connection, one reading. Returns (values, error, alarms, note)."""
    try:
        with Session(get_lib(), ip, port) as session:
            _, values, alarms, note = poll_once(session, names)
        return values, "", alarms, note
    except Exception as e:
        return {}, f"Cannot read: {e}", None, ""


def read_values(ip, port, names):
    values, error, _, _ = read_snapshot(ip, port, names)
    return values, error


class Totals:
    """Adds the time between polls to operating, idle or no-data.

    Each interval is credited to the state seen at the START of it (the last poll).
    Operating = running (cycle start lamp on). Idle = connected but not running,
    which includes feed hold, stopped, alarm and emergency stop. If either end of the
    interval was offline, or the gap is far longer than the interval, it counts as
    no data.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.seconds = {"operating": 0.0, "idle": 0.0, "no_data": 0.0}
            self.last_time = self.last_state = None

    def pause(self):
        """Call when logging stops, so the time while stopped is not counted."""
        with self.lock:
            self.last_time = self.last_state = None

    def add(self, now, state, max_gap):
        with self.lock:
            if self.last_time is not None:
                dt = now - self.last_time
                if dt > max_gap or "offline" in (self.last_state, state):
                    self.seconds["no_data"] += dt
                elif self.last_state == "running":
                    self.seconds["operating"] += dt
                else:
                    self.seconds["idle"] += dt
            self.last_time, self.last_state = now, state
            return dict(self.seconds)


def clock(seconds):
    seconds = int(seconds)
    return f"{seconds // 3600}:{seconds % 3600 // 60:02}:{seconds % 60:02}"


def poll_once(session, names):
    """One reading. Returns (state, {name: value}, alarms, note).

    alarms: list of dicts ([] = none), or None when the details could not be read;
    note then says why. Network errors are raised.
    """
    f0, f1 = session.pmc(1, 0, 2)
    state = state_from(f0, f1, session.pmc(0, 8, 1)[0])
    alarms, note = [], ""
    if f1 & 0x01:                          # F1.0 AL: the CNC has an alarm
        try:
            alarms = read_alarm_messages(session)
            if alarms is None:
                note = "this library version cannot read alarm messages"
            elif not alarms:
                alarms, note = None, "alarm signal is on but the CNC returned no message"
        except FocasError as e:
            if e.code < 0:
                raise
            alarms, note = None, f"alarm details not available (code {e.code})"
    values = {}
    for name in names:
        if name == "Machine state":
            values[name] = state
        elif name == "Alarm messages":
            values[name] = "none" if not f1 & 1 else (alarm_text(alarms) if alarms else note)
        else:
            try:
                value = ITEMS[name](session)
                values[name] = "not available" if value is None else value
            except FocasError as e:
                if e.code < 0:
                    raise                  # connection problem: reconnect
                values[name] = f"not available ({e.code})"
            except Exception:
                values[name] = "not available"
    if "Last cycle time" not in values:    # always shown in the summary panel
        try:
            values["Last cycle time"] = ITEMS["Last cycle time"](session)
        except FocasError as e:
            if e.code < 0:
                raise
            values["Last cycle time"] = f"not available ({e.code})"
        except Exception:
            values["Last cycle time"] = "not available"
    return state, values, alarms, note


class AlarmLog:
    """CSV with one row when an alarm appears and one when it goes away."""
    COLUMNS = ["time", "machine", "event", "code", "alarm_no", "type", "axis",
               "message", "duration_s"]

    def __init__(self, path, label):
        self.label, self.active, self.raised = label, {}, 0
        self.fh = open(path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.fh)
        self.writer.writerow(self.COLUMNS)
        self.fh.flush()

    def _write(self, event, a, duration=""):
        self.writer.writerow([dt.datetime.now().isoformat(sep=" ", timespec="milliseconds"),
                              self.label, event, a["code"], a["no"], a["type"], a["axis"],
                              a["message"], duration])

    def update(self, alarms):
        """alarms: a successful reading. Returns it with a 'since' time added to each."""
        now, wall = time.monotonic(), dt.datetime.now()
        seen, shown = set(), []
        for a in alarms:
            key = (a["no"], a["type"], a["axis"], a["message"])
            seen.add(key)
            if key not in self.active:
                self.active[key] = (now, wall, a)
                self.raised += 1
                self._write("raised", a)
            shown.append({**a, "since": self.active[key][1].strftime("%H:%M:%S")})
        for key in [k for k in self.active if k not in seen]:
            began, _, a = self.active.pop(key)
            self._write("cleared", a, round(now - began, 1))
        self.fh.flush()
        return shown

    def close(self):
        now = time.monotonic()
        for began, _, a in self.active.values():
            self._write("still_active_at_stop", a, round(now - began, 1))
        self.fh.close()


def log_worker(target, label, names, interval_s, totals, out, stop, path, alarm_path):
    """Poll one CNC until 'stop' is set, writing every poll to a CSV file."""
    max_gap = max(5.0, 3 * interval_s)
    session, alarm_log = None, None
    names = [n for n in names if n != "Alarm messages"]   # always logged as "alarms"
    columns = ["time", "machine", "online", "state"] + names + \
              ["alarms", "operating_s", "idle_s", "no_data_s"]
    try:
        alarm_log = AlarmLog(alarm_path, label)
        with open(path, "w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(columns)
            fh.flush()
            next_poll, count = time.monotonic(), 0
            while not stop.is_set():
                started = time.monotonic()
                state, values, error, alarms, note = "offline", {}, "", None, ""
                try:
                    if session is None:
                        session = Session(get_lib(), *target, timeout=3).open()
                    state, values, alarms, note = poll_once(session, names)
                except Exception as e:
                    error = f"{e}"
                    if session is not None:
                        try:
                            session.close()
                        except Exception:
                            pass
                        session = None
                shown = alarm_log.update(alarms) if alarms is not None else None
                now = time.monotonic()
                snap = totals.add(now, state, max_gap)
                count += 1
                alarm_cell = alarm_text(alarms) if alarms else note
                writer.writerow([dt.datetime.now().isoformat(sep=" ", timespec="milliseconds"),
                                 label, 0 if state == "offline" else 1, state]
                                + [values.get(n, "") for n in names]
                                + [alarm_cell, round(snap["operating"], 3), round(snap["idle"], 3),
                                   round(snap["no_data"], 3)])
                fh.flush()
                out.put({"kind": "poll", "state": state, "values": values, "totals": snap,
                         "alarms": shown, "note": note, "raised": alarm_log.raised,
                         "error": error, "count": count,
                         "ms": int((time.monotonic() - started) * 1000)})
                next_poll += interval_s
                if next_poll < time.monotonic():
                    next_poll = time.monotonic()     # fell behind: no burst to catch up
                stop.wait(max(0.0, next_poll - time.monotonic()))
    except Exception as e:                   # e.g. cannot create the log file
        out.put({"kind": "error", "error": f"Logging stopped: {e}"})
    finally:
        if session is not None:
            try:
                session.close()
            except Exception:
                pass
        if alarm_log is not None:
            alarm_log.close()
        totals.pause()
        out.put({"kind": "stopped"})


def text_mode():
    """Same choices as the window, typed in the terminal."""
    machines, names = load_machines(), list(ITEMS)

    def pick_machine():
        for i, m in enumerate(machines, 1):
            print(f"{i:>3}. {m}  {machines[m][0]}")
        while True:
            answer = input("Machine number, or IP address: ").strip()
            if answer.isdigit() and 1 <= int(answer) <= len(machines):
                return list(machines.values())[int(answer) - 1]
            if answer.count(".") == 3:
                return answer, 8193
            print("Please try again")

    def pick_items():
        for i, name in enumerate(names, 1):
            print(f"{i:>3}. {name}")
        while True:
            answer = input("Numbers to show, e.g. 1,6 (Enter = all): ").replace(",", " ").split()
            if not answer:
                return names
            if all(a.isdigit() and 1 <= int(a) <= len(names) for a in answer):
                return [names[int(a) - 1] for a in answer]
            print("Please try again")

    target, chosen = pick_machine(), pick_items()
    while True:
        values, error, alarms, note = read_snapshot(*target, chosen)
        print(f"\n{target[0]}  {dt.datetime.now():%H:%M:%S}")
        for name, value in values.items():
            print(f"  {name:<24}{value}")
        if alarms:
            print("  Active alarms:")
            for a in alarms:
                print(f"    {a['code']}: {a['message']}")
        elif note:
            print("  Alarms:", note)
        if error:
            print(" ", error)
        answer = input("\nEnter = read again, p = parameters, m = machine, q = quit: ").strip().lower()
        if answer == "q":
            return
        if answer == "p":
            chosen = pick_items()
        if answer == "m":
            target = pick_machine()


class App:
    def __init__(self, root):
        self.root, self.machines = root, load_machines()
        self.results, self.totals = queue.Queue(), Totals()
        self.busy, self.stop, self.logging, self.log_path = False, None, False, ""
        root.title("CNC viewer (FOCAS)")
        root.protocol("WM_DELETE_WINDOW", self.close)

        top = ttk.Frame(root, padding=10)
        top.grid(sticky="w", columnspan=2)
        ttk.Label(top, text="Machine").grid(row=0, column=0, padx=(0, 5))
        self.machine = ttk.Combobox(top, values=list(self.machines), state="readonly", width=24)
        self.machine.grid(row=0, column=1)
        self.machine.bind("<<ComboboxSelected>>", self.pick)
        ttk.Label(top, text="IP").grid(row=0, column=2, padx=(12, 5))
        self.ip = tk.StringVar()
        ip_entry = ttk.Entry(top, textvariable=self.ip, width=16)
        ip_entry.grid(row=0, column=3)
        ttk.Label(top, text="Port").grid(row=0, column=4, padx=(12, 5))
        self.port = tk.StringVar(value="8193")
        port_entry = ttk.Entry(top, textvariable=self.port, width=6)
        port_entry.grid(row=0, column=5)

        left = ttk.LabelFrame(root, text="Show / log", padding=10)
        left.grid(row=1, column=0, sticky="ns", padx=10)
        self.chosen, boxes = {}, []
        for name in ITEMS:
            var = tk.BooleanVar(value=name in DEFAULT_ON)
            box = ttk.Checkbutton(left, text=name, variable=var)
            box.pack(anchor="w")
            self.chosen[name] = var
            boxes.append(box)

        self.table = ttk.Treeview(root, columns=("item", "value"), show="headings",
                                  height=len(ITEMS))
        self.table.heading("item", text="Parameter")
        self.table.heading("value", text="Value")
        self.table.column("item", width=190)
        self.table.column("value", width=420)
        self.table.grid(row=1, column=1, sticky="nsew", padx=(0, 10))

        controls = ttk.Frame(root, padding=(10, 8, 10, 0))
        controls.grid(row=2, columnspan=2, sticky="w")
        self.read_button = ttk.Button(controls, text="Read once", command=self.read)
        self.read_button.pack(side="left")
        ttk.Label(controls, text="Interval (ms)").pack(side="left", padx=(20, 5))
        self.interval = tk.StringVar(value=str(DEFAULT_INTERVAL_MS))
        interval_box = ttk.Spinbox(controls, from_=MIN_INTERVAL_MS, to=3600000, increment=100,
                                   textvariable=self.interval, width=8)
        interval_box.pack(side="left")
        self.log_button = ttk.Button(controls, text="Start logging", command=self.toggle_logging)
        self.log_button.pack(side="left", padx=10)
        ttk.Button(controls, text="Reset totals", command=self.reset_totals).pack(side="left")
        self.locked = [self.machine, ip_entry, port_entry, interval_box] + boxes

        self.alarm_frame = ttk.LabelFrame(root, text="Active alarms", padding=6)
        self.alarm_frame.grid(row=3, columnspan=2, sticky="ew", padx=10, pady=(8, 0))
        self.alarm_table = ttk.Treeview(self.alarm_frame, show="headings", height=4,
                                        columns=("code", "message", "axis", "since"))
        for col, title, width in (("code", "Alarm", 110), ("message", "Message", 380),
                                  ("axis", "Axis", 50), ("since", "Since", 80)):
            self.alarm_table.heading(col, text=title)
            self.alarm_table.column(col, width=width, anchor="w")
        self.alarm_table.tag_configure("alarm", foreground="#b00020")
        self.alarm_table.pack(fill="x")

        sums = ttk.LabelFrame(root, text="Summary", padding=10)
        sums.grid(row=4, columnspan=2, sticky="ew", padx=10, pady=8)
        self.sum_labels = {}
        for col, (key, title) in enumerate((("operating", "Operating time"),
                                            ("idle", "Idle time (not running)"),
                                            ("no_data", "No data / offline"),
                                            ("percent", "Operating %"),
                                            ("cycle", "Last cycle time"))):
            ttk.Label(sums, text=title).grid(row=0, column=col, padx=14)
            label = ttk.Label(sums, text="0:00:00" if key in ("operating", "idle", "no_data") else "-",
                              font=("TkDefaultFont", 14, "bold"))
            label.grid(row=1, column=col, padx=14)
            self.sum_labels[key] = label

        hint = "Choose a machine or type an IP, then press Read once or Start logging"
        if not self.machines:
            hint = "machines.csv not found next to this script: type the IP address"
        self.status = ttk.Label(root, text=hint)
        self.status.grid(row=5, columnspan=2, sticky="w", padx=10, pady=(0, 10))
        root.columnconfigure(1, weight=1)
        root.rowconfigure(1, weight=1)
        root.after(200, self.collect)

    def pick(self, _=None):
        ip, port = self.machines[self.machine.get()]
        self.ip.set(ip)
        self.port.set(str(port))
        self.table.delete(*self.table.get_children())
        self.status.config(text="Press Read once or Start logging")

    def target(self):
        ip, port = self.ip.get().strip(), self.port.get().strip()
        names = [n for n, v in self.chosen.items() if v.get()]
        if not ip or not port.isdigit() or not names:
            self.status.config(text="Enter an IP and port, and tick at least one parameter")
            return None
        return (ip, int(port)), names

    def read(self):
        picked = self.target()
        if not picked or self.busy or self.logging:
            return
        target, names = picked
        self.busy = True
        self.status.config(text="Reading...")

        def work():
            values, error, alarms, note = read_snapshot(*target, names)
            shown = None if alarms is None else [{**a, "since": "-"} for a in alarms]
            self.results.put({"kind": "read", "values": values, "error": error,
                              "alarms": shown, "note": note})

        threading.Thread(target=work, daemon=True).start()

    # ---- logging
    def toggle_logging(self):
        if self.logging:
            self.stop.set()
            self.log_button.config(state="disabled")
            self.status.config(text="Stopping...")
            return
        picked = self.target()
        if not picked or self.busy:
            return
        target, names = picked
        try:
            ms = int(float(self.interval.get()))
        except ValueError:
            ms = MIN_INTERVAL_MS
        if ms < MIN_INTERVAL_MS:
            ms = MIN_INTERVAL_MS
        self.interval.set(str(ms))
        label = self.machine.get() or target[0]
        safe = re.sub(r"[^A-Za-z0-9_-]+", "_", label)
        os.makedirs(LOG_DIR, exist_ok=True)
        stamp = f"{dt.datetime.now():%Y%m%d_%H%M%S}"
        self.log_path = os.path.join(LOG_DIR, f"{safe}_{stamp}.csv")
        self.alarm_path = os.path.join(LOG_DIR, f"{safe}_{stamp}_alarms.csv")
        self.stop, self.logging = threading.Event(), True
        self.log_button.config(text="Stop logging")
        self.read_button.state(["disabled"])
        for w in self.locked:
            w.state(["disabled"])
        self.status.config(text=f"Logging every {ms} ms to {self.log_path} (alarms: {os.path.basename(self.alarm_path)})")
        threading.Thread(target=log_worker, daemon=True,
                         args=(target, label, names, ms / 1000, self.totals, self.results,
                               self.stop, self.log_path, self.alarm_path)).start()

    def reset_totals(self):
        self.totals.reset()
        self.show_totals({"operating": 0, "idle": 0, "no_data": 0})

    def show_totals(self, t):
        self.sum_labels["operating"].config(text=clock(t["operating"]))
        self.sum_labels["idle"].config(text=clock(t["idle"]))
        self.sum_labels["no_data"].config(text=clock(t["no_data"]))
        known = t["operating"] + t["idle"]
        self.sum_labels["percent"].config(
            text=f"{100 * t['operating'] / known:.1f} %" if known else "-")

    def show_alarms(self, alarms, note, last_known=False):
        self.alarm_table.delete(*self.alarm_table.get_children())
        title = "Active alarms"
        if alarms:
            title += f" ({len(alarms)})"
            for a in alarms:
                self.alarm_table.insert("", "end", tags=("alarm",), values=(
                    a["code"], a["message"], a["axis"] or "", a.get("since", "-")))
        elif alarms is None and note:
            self.alarm_table.insert("", "end", tags=("alarm",),
                                    values=("ALARM ON", note, "", ""))
        else:
            self.alarm_table.insert("", "end", values=("", "No active alarms", "", ""))
        if last_known:
            title += " - offline, last known"
        self.alarm_frame.config(text=title)

    def show_values(self, values):
        if values.get("Last cycle time"):
            self.sum_labels["cycle"].config(text=values["Last cycle time"])
        self.table.delete(*self.table.get_children())
        for name, value in values.items():
            self.table.insert("", "end", values=(name, value))

    def collect(self):
        while not self.results.empty():
            msg = self.results.get()
            kind = msg["kind"]
            if kind == "read":
                self.busy = False
                self.show_values(msg["values"])
                if not msg["error"]:
                    self.show_alarms(msg["alarms"], msg["note"])
                self.status.config(text=msg["error"] or f"Read at {dt.datetime.now():%H:%M:%S}")
            elif kind == "poll":
                self.show_totals(msg["totals"])
                self.show_values(msg["values"] or {"Machine state": msg["state"]})
                if msg["state"] == "offline":
                    self.alarm_frame.config(text=self.alarm_frame.cget("text").split(" - ")[0]
                                            + " - offline, last known")
                else:
                    self.show_alarms(msg["alarms"], msg["note"])
                note = f"  |  {msg['error']}" if msg["error"] else ""
                self.status.config(text=f"Logging: poll {msg['count']}, {msg['ms']} ms, "
                                        f"alarms raised {msg['raised']}{note}")
            elif kind == "error":
                self.status.config(text=msg["error"])
            elif kind == "stopped":
                self.logging = False
                self.log_button.config(text="Start logging", state="normal")
                self.read_button.state(["!disabled"])
                for w in self.locked:
                    w.state(["!disabled"])
                self.status.config(text=f"Stopped. Saved to {self.log_path} and {os.path.basename(self.alarm_path)}")
        self.root.after(200, self.collect)

    def close(self):
        if self.logging:
            self.stop.set()
            self.root.after(700, self.root.destroy)     # let the file close
        else:
            self.root.destroy()


def window_mode():
    global tk, ttk                        # loaded only here, so --text works without Tk
    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    if "--text" in sys.argv:
        try:
            text_mode()
        except (KeyboardInterrupt, EOFError):
            print()
    else:
        window_mode()
