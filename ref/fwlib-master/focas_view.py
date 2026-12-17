#!/usr/bin/env python3
"""Pick a CNC, tick what you want to see, press Read. Read-only. Uses the FANUC FOCAS DLLs.

Windows only. Put these in the same folder as this script:
  Fwlib32.dll, fwlibe1.dll, fwlib30i.dll   (32-bit, so you need 32-bit Python)
  or Fwlib64.dll, fwlibe64.dll, fwlib30i64.dll   (64-bit, so you need 64-bit Python)
Optional: machines.csv (columns name,ip,port) fills the machine list.

  python focas_view.py          window
  python focas_view.py --text   terminal only
"""
import csv
import ctypes as C
import datetime as dt
import os
import queue
import struct
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
REFRESH_MS = 5000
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

    def __init__(self, lib, ip, port):
        self.lib, self.ip, self.port, self.handle = lib, ip, port, None

    def __enter__(self):
        handle = C.c_ushort(0)
        code = self.lib.cnc_allclibhndl3(self.ip.encode(), C.c_ushort(self.port),
                                         C.c_int32(10), C.byref(handle))
        if code != 0:
            raise FocasError("connect", code)
        self.handle = handle.value
        return self

    def __exit__(self, *_):
        if self.handle is not None:
            self.lib.cnc_freelibhndl(C.c_ushort(self.handle))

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
    if not s.pmc(0, 8, 1)[0] & 0x10:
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
DEFAULT_ON = ("Machine state", "Parts total (6712)")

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


def read_values(ip, port, names):
    """Returns ({name: value}, error message)."""
    values = {}
    try:
        with Session(get_lib(), ip, port) as s:
            for name in names:
                try:
                    value = ITEMS[name](s)
                    values[name] = "not available" if value is None else value
                except FocasError as e:
                    values[name] = f"not available ({e.code})"
                except Exception:
                    values[name] = "not available"
        return values, ""
    except Exception as e:
        return values, f"Cannot read: {e}"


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
        values, error = read_values(*target, chosen)
        print(f"\n{target[0]}  {dt.datetime.now():%H:%M:%S}")
        for name, value in values.items():
            print(f"  {name:<24}{value}")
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
        self.results, self.busy, self.timer = queue.Queue(), False, None
        root.title("CNC viewer (FOCAS)")

        top = ttk.Frame(root, padding=10)
        top.grid(sticky="w", columnspan=2)
        ttk.Label(top, text="Machine").grid(row=0, column=0, padx=(0, 5))
        self.machine = ttk.Combobox(top, values=list(self.machines), state="readonly", width=24)
        self.machine.grid(row=0, column=1)
        self.machine.bind("<<ComboboxSelected>>", self.pick)
        ttk.Label(top, text="IP").grid(row=0, column=2, padx=(12, 5))
        self.ip = tk.StringVar()
        ttk.Entry(top, textvariable=self.ip, width=16).grid(row=0, column=3)
        ttk.Label(top, text="Port").grid(row=0, column=4, padx=(12, 5))
        self.port = tk.StringVar(value="8193")
        ttk.Entry(top, textvariable=self.port, width=6).grid(row=0, column=5)

        left = ttk.LabelFrame(root, text="Show", padding=10)
        left.grid(row=1, column=0, sticky="ns", padx=10)
        self.chosen = {}
        for name in ITEMS:
            var = tk.BooleanVar(value=name in DEFAULT_ON)
            ttk.Checkbutton(left, text=name, variable=var).pack(anchor="w")
            self.chosen[name] = var

        self.table = ttk.Treeview(root, columns=("item", "value"), show="headings",
                                  height=len(ITEMS))
        self.table.heading("item", text="Parameter")
        self.table.heading("value", text="Value")
        self.table.column("item", width=190)
        self.table.column("value", width=260)
        self.table.grid(row=1, column=1, sticky="nsew", padx=(0, 10))

        bottom = ttk.Frame(root, padding=10)
        bottom.grid(row=2, columnspan=2, sticky="w")
        ttk.Button(bottom, text="Read", command=self.read).pack(side="left")
        self.live = tk.BooleanVar()
        ttk.Checkbutton(bottom, text="Refresh every 5 s", variable=self.live,
                        command=self.toggle).pack(side="left", padx=12)
        hint = "Choose a machine or type an IP, then press Read"
        if not self.machines:
            hint = "machines.csv not found next to this script: type the IP, then press Read"
        self.status = ttk.Label(bottom, text=hint)
        self.status.pack(side="left")
        root.columnconfigure(1, weight=1)
        root.rowconfigure(1, weight=1)
        root.after(200, self.collect)

    def pick(self, _=None):
        ip, port = self.machines[self.machine.get()]
        self.ip.set(ip)
        self.port.set(str(port))
        self.table.delete(*self.table.get_children())
        self.status.config(text="Press Read")

    def read(self):
        names = [n for n, v in self.chosen.items() if v.get()]
        ip, port = self.ip.get().strip(), self.port.get().strip()
        if not ip or not port.isdigit() or not names:
            self.status.config(text="Enter an IP and port, and tick at least one parameter")
            return
        if self.busy:
            return
        self.busy = True
        self.status.config(text="Reading...")
        target = (ip, int(port))

        def work():
            self.results.put((target, *read_values(*target, names)))

        threading.Thread(target=work, daemon=True).start()

    def collect(self):
        while not self.results.empty():
            target, values, error = self.results.get()
            self.busy = False
            if target != (self.ip.get().strip(), int(self.port.get() or 0)):
                continue                  # reply for a machine no longer selected
            self.table.delete(*self.table.get_children())
            for name, value in values.items():
                self.table.insert("", "end", values=(name, value))
            self.status.config(text=error or f"Read at {dt.datetime.now():%H:%M:%S}")
        self.root.after(200, self.collect)

    def toggle(self):
        if self.timer:
            self.root.after_cancel(self.timer)
            self.timer = None
        if self.live.get():
            self.repeat()

    def repeat(self):
        self.read()
        self.timer = self.root.after(REFRESH_MS, self.repeat)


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
