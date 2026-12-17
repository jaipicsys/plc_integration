#!/usr/bin/env python3
"""Control panel for a pretend FANUC CNC, for testing focas_view.py with the real FANUC DLLs.

Run this on one PC (or the same laptop). Run the unchanged focas_view.py on the other PC and
point it at this PC's address, port 8193. Then change anything below and watch focas_view.py
follow: machine state, mode, alarms (type, number, text), emergency stop, part counters, cycle
times, feed, spindle, program, control model, and network trouble (cable unplugged, slow answers).

    python focas_net_sim_gui.py

Needs focas_net_sim.py in the same folder. Needs tkinter (included with the normal Windows
Python installer). Read-only: it only ANSWERS read requests and has no write functions.

Everything it answers is what YOU set here, nothing is random. The alarm type letters and
example alarm texts are for testing, they are not copied from a FANUC manual.
"""
import json
import os
import queue
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import focas_net_sim as ns          # noqa: E402

STATES = (("idle", "Idle (nothing running)"), ("running", "Running (cycle start lamp on)"),
          ("hold", "Feed hold"), ("stopped", "Stopped (automatic operation, not running)"))
# F3 bit that the viewer reads as the operating mode (same table as focas_view.py)
MODES = (("MEMORY", 5), ("REMOTE", 4), ("MDI", 3), ("EDIT", 6), ("JOG", 2), ("HANDLE", 1), ("INC", 0))
AUT = {"MDI": 0, "MEMORY": 1, "EDIT": 3, "HANDLE": 4, "JOG": 5, "INC": 4, "REMOTE": 6}
# Alarm type number -> letters, the same table focas_view.py uses to print the code.
ALARM_TYPES = {0: "SW", 1: "PW", 2: "IO", 3: "PS", 4: "OT", 5: "OH", 6: "SV", 7: "SR",
               8: "MC", 9: "SP", 10: "DS", 11: "IE", 12: "BG", 13: "SN", 15: "EX", 19: "PC"}
LETTERS = {v: k for k, v in ALARM_TYPES.items()}
PRESETS = (("PS0010", "IMPROPER G-CODE"), ("SV0401", "SERVO ALARM: X AXIS VRDY OFF"),
           ("SV0417", "SERVO ALARM: X AXIS PARAMETER ERROR"), ("OT0506", "OVERTRAVEL : +X"),
           ("OH0700", "OVERHEAT: CONTROL SIDE"), ("SW0100", "PARAMETER WRITE ENABLE"),
           ("EX1000", "EMERGENCY STOP"), ("IO1234", "EXAMPLE I/O ALARM"))


class Manual:
    """The machine as set by the panel. Shaped like focas_sim.SimCNC, which focas_net_sim.Machine talks to."""

    def __init__(self):
        self.t0 = time.monotonic()
        self.state, self.mode = "idle", "MEMORY"
        self.e_stop, self.e_stop_alarm = False, True
        self.alarms = []                          # (number, type, axis, text)
        self.signal_forced, self.sc = False, type("Sc", (), {"quiet_alarms": False})()
        self.alarm_error = 0                      # 0 = fine, else FOCAS error number returned to the alarm read
        self.counts = {"count": 0, "total": 0, "required": 0}
        self.run_s = self.cut_s = self.last_s = 0
        self.power_min = 0
        self.feed = self.spindle = 0
        self.zero_when_stopped = True
        self.program = 1234
        self.model = (b"0 ", b"M ", b"D4F1", b"0010", b"03")
        self.cable_down, self.latency = False, 0.0

    def now(self):
        return time.monotonic() - self.t0

    def link_up(self, t):
        return not self.cable_down

    def alarms_at(self, t):
        shown = list(self.alarms)
        if self.e_stop and self.e_stop_alarm:
            shown.append((1000, 15, 0, "EMERGENCY STOP"))
        return shown

    def estop(self, t):
        return self.e_stop

    def base_state(self, t):
        return self.state

    def f_byte(self, t, addr):
        if addr == 0:
            return {"running": 0xA0, "hold": 0x90, "stopped": 0x80}.get(self.state, 0)
        if addr == 1:
            return 0x01 if (self.alarms_at(t) or self.signal_forced) else 0
        if addr == 3:
            return 1 << dict(MODES)[self.mode]
        return 0

    def g_byte(self, t, addr):
        return (0x00 if self.e_stop else 0x10) if addr == 8 else 0

    def parameter(self, t, number):
        split = lambda s: (int(s * 1000) % 60000, int(s * 1000) // 60000)   # ms part, minutes part
        table = {6711: self.counts["count"], 6712: self.counts["total"], 6713: self.counts["required"],
                 6750: self.power_min, 6755: 0, 6756: 0}
        for first, seconds in ((6751, self.run_s), (6753, self.cut_s), (6757, self.last_s)):
            table[first], table[first + 1] = split(seconds)
        return table.get(number)

    def viewer_state(self):
        """What focas_view.py will call the machine (same priority as its state_from)."""
        if self.e_stop:
            return "emergency stop"
        if self.alarms or self.signal_forced:
            return "alarm"
        return {"running": "running", "hold": "feed hold", "stopped": "stopped"}.get(self.state, "idle")


class Machine(ns.Machine):
    """focas_net_sim.Machine with answers taken from the panel's settings."""

    def sysinfo(self, t, a, p):
        import struct
        s = self.sim
        return struct.pack(">HH2s2s4s4s2s", 0, self.max_axis, *s.model)

    def status(self, t, a, p):
        import struct
        s = self.sim
        run = {"running": 3, "hold": 2, "stopped": 1}.get(s.state, 0)
        return struct.pack(">7H", AUT.get(s.mode, 1), run, 0, 0, int(s.e_stop), int(bool(s.alarms_at(t) or s.signal_forced)), 0)

    def _speed(self, value):
        import struct
        s = self.sim
        on = s.state == "running" or not s.zero_when_stopped
        return struct.pack(">i", value if on else 0) + bytes(4)

    def actual_feed(self, t, a, p):
        return self._speed(self.sim.feed)

    def actual_speed(self, t, a, p):
        return self._speed(self.sim.spindle)

    def prognum(self, t, a, p):
        import struct
        return struct.pack(">ii", self.sim.program, self.sim.program)

    def exeprg(self, t, a, p):
        import struct
        return struct.pack(">i", self.sim.program) + f"O{self.sim.program:04}".encode().ljust(36, b"\0")

    def alarms(self, t, a, p):
        if self.sim.alarm_error:
            return self.sim.alarm_error
        return super().alarms(t, a, p)


def hms(seconds):
    seconds = int(seconds)
    return f"{seconds // 3600} h {seconds % 3600 // 60:02} min {seconds % 60:02} s"


class App:
    def __init__(self, root):
        self.root = root
        root.title("FANUC CNC simulator - control panel")
        self.sim = Manual()
        self.machine = Machine(self.sim)
        self.server = None
        self.log_q = queue.Queue()
        self.vars = {}
        self.cycle_s = 0.0
        self.prev_active = False
        self.ready = False
        self.last_tick = time.monotonic()

        top = ttk.Frame(root, padding=6)
        top.pack(fill="both", expand=True)
        self.banner = tk.Label(top, anchor="w", font=("TkDefaultFont", 11, "bold"), padx=8, pady=4)
        self.banner.pack(fill="x")
        nb = ttk.Notebook(top)
        nb.pack(fill="both", expand=True, pady=4)
        for title, builder in (("Server", self.tab_server), ("Machine", self.tab_machine),
                               ("Alarms", self.tab_alarms), ("Production", self.tab_production),
                               ("Control && network", self.tab_control)):
            frame = ttk.Frame(nb, padding=10)
            nb.add(frame, text=title.replace("&&", "&"))
            builder(frame)
        self.ready = True
        self.push()
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.tick()

    # ---- helpers
    def var(self, name, kind, value):
        v = {"s": tk.StringVar, "i": tk.IntVar, "b": tk.BooleanVar}[kind](value=value)
        v.trace_add("write", lambda *_: self.push())
        self.vars[name] = v
        return v

    def get(self, name, default=0):
        try:
            return self.vars[name].get()
        except tk.TclError:                  # half-typed number
            return default

    def row(self, parent, r, label, widget_factory, note=""):
        ttk.Label(parent, text=label).grid(row=r, column=0, sticky="w", pady=3, padx=(0, 10))
        w = widget_factory(parent)
        w.grid(row=r, column=1, sticky="w", pady=3)
        if note:
            ttk.Label(parent, text=note, foreground="#555").grid(row=r, column=2, sticky="w", padx=8)
        return w

    def spin(self, name, lo, hi, value, width=9):
        v = self.var(name, "i", value)
        return lambda p: ttk.Spinbox(p, from_=lo, to=hi, textvariable=v, width=width)

    # ---- tabs
    def tab_server(self, f):
        self.var("host", "s", "0.0.0.0")
        self.var("port", "i", 8193)
        self.row(f, 0, "Listen on", lambda p: ttk.Entry(p, textvariable=self.vars["host"], width=16),
                 "0.0.0.0 = every network card of this PC")
        self.row(f, 1, "TCP port", lambda p: ttk.Entry(p, textvariable=self.vars["port"], width=8),
                 "FOCAS default is 8193")
        bar = ttk.Frame(f)
        bar.grid(row=2, column=0, columnspan=3, sticky="w", pady=6)
        self.start_btn = ttk.Button(bar, text="Start server", command=self.start_server)
        self.stop_btn = ttk.Button(bar, text="Stop server", command=self.stop_server, state="disabled")
        self.start_btn.pack(side="left")
        self.stop_btn.pack(side="left", padx=6)
        self.server_status = ttk.Label(f, text="Not running.")
        self.server_status.grid(row=3, column=0, columnspan=3, sticky="w")
        try:
            ips = sorted({i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)})
        except OSError:
            ips = []
        ttk.Label(f, text="This PC's addresses: " + (", ".join(ips) or "unknown (use ipconfig)")).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Label(f, text="Enter one of these in focas_view.py on the other PC (or 127.0.0.1 on this PC).",
                  foreground="#555").grid(row=5, column=0, columnspan=3, sticky="w")
        self.counts_label = ttk.Label(f, text="")
        self.counts_label.grid(row=6, column=0, columnspan=3, sticky="w", pady=6)
        self.log = tk.Text(f, height=12, width=90, state="disabled", wrap="none")
        self.log.grid(row=7, column=0, columnspan=3, sticky="nsew")
        f.rowconfigure(7, weight=1)
        f.columnconfigure(2, weight=1)

    def tab_machine(self, f):
        self.var("state", "s", "idle")
        for i, (key, text) in enumerate(STATES):
            ttk.Radiobutton(f, text=text, value=key, variable=self.vars["state"],
                            command=self.state_changed).grid(row=i, column=0, columnspan=3, sticky="w")
        self.var("mode", "s", "MEMORY")
        self.row(f, 4, "Operating mode", lambda p: ttk.Combobox(p, textvariable=self.vars["mode"], width=12,
                 values=[m for m, _ in MODES], state="readonly"), "what focas_view shows as Mode")
        self.var("e_stop", "b", False)
        self.var("e_stop_alarm", "b", True)
        self.row(f, 5, "Emergency stop", lambda p: ttk.Checkbutton(p, text="pressed", variable=self.vars["e_stop"]),
                 "viewer shows 'emergency stop' (it wins over alarm and running)")
        self.row(f, 6, "", lambda p: ttk.Checkbutton(p, text="also raise alarm EX1000", variable=self.vars["e_stop_alarm"]))
        self.row(f, 7, "Program number O", self.spin("program", 0, 99999999, 1234))
        self.row(f, 8, "Feed rate", self.spin("feed", 0, 100000, 250), "shown while running")
        self.row(f, 9, "Spindle speed", self.spin("spindle", 0, 100000, 1200), "shown while running")
        self.var("zero_stopped", "b", True)
        self.row(f, 10, "", lambda p: ttk.Checkbutton(p, text="report feed and spindle as 0 unless running", variable=self.vars["zero_stopped"]))
        ttk.Label(f, text="A cycle is the time from Running/Feed hold until you pick Idle or Stopped.",
                  foreground="#555").grid(row=11, column=0, columnspan=3, sticky="w", pady=(10, 0))

    def tab_alarms(self, f):
        ttk.Label(f, text="Add an alarm").grid(row=0, column=0, columnspan=6, sticky="w")
        self.var("a_type", "s", "PS")
        self.var("a_no", "i", 10)
        self.var("a_axis", "i", 0)
        self.var("a_text", "s", "IMPROPER G-CODE")
        self.var("a_preset", "s", "")
        ttk.Label(f, text="Type").grid(row=1, column=0, sticky="w")
        ttk.Combobox(f, textvariable=self.vars["a_type"], width=5, state="readonly",
                     values=[ALARM_TYPES[k] for k in sorted(ALARM_TYPES)]).grid(row=1, column=1, sticky="w")
        ttk.Label(f, text="Number").grid(row=1, column=2, sticky="e", padx=(10, 2))
        ttk.Spinbox(f, from_=0, to=99999, textvariable=self.vars["a_no"], width=7).grid(row=1, column=3, sticky="w")
        ttk.Label(f, text="Axis").grid(row=1, column=4, sticky="e", padx=(10, 2))
        ttk.Spinbox(f, from_=0, to=32, textvariable=self.vars["a_axis"], width=4).grid(row=1, column=5, sticky="w")
        ttk.Label(f, text="Message").grid(row=2, column=0, sticky="w", pady=4)
        ttk.Entry(f, textvariable=self.vars["a_text"], width=50).grid(row=2, column=1, columnspan=5, sticky="we")
        ttk.Label(f, text="Example").grid(row=3, column=0, sticky="w")
        combo = ttk.Combobox(f, textvariable=self.vars["a_preset"], width=48, state="readonly",
                             values=[f"{c}  {t}" for c, t in PRESETS])
        combo.grid(row=3, column=1, columnspan=5, sticky="we")
        combo.bind("<<ComboboxSelected>>", self.preset_chosen)
        ttk.Button(f, text="Add alarm", command=self.add_alarm).grid(row=4, column=1, sticky="w", pady=6)
        self.alarm_list = tk.Listbox(f, height=8, width=80, selectmode="extended")
        self.alarm_list.grid(row=5, column=0, columnspan=6, sticky="nsew")
        bar = ttk.Frame(f)
        bar.grid(row=6, column=0, columnspan=6, sticky="w", pady=4)
        ttk.Button(bar, text="Remove selected", command=self.remove_alarm).pack(side="left")
        ttk.Button(bar, text="Clear all", command=self.clear_alarms).pack(side="left", padx=6)
        self.var("forced", "b", False)
        self.var("quiet", "b", False)
        self.var("alarm_err", "s", "no error")
        ttk.Checkbutton(f, text="Alarm signal ON even with no alarm listed (viewer: 'alarm', no text)",
                        variable=self.vars["forced"]).grid(row=7, column=0, columnspan=6, sticky="w")
        ttk.Checkbutton(f, text="Hide the message text: signal on, but the CNC returns no alarm message",
                        variable=self.vars["quiet"]).grid(row=8, column=0, columnspan=6, sticky="w")
        ttk.Label(f, text="Alarm read answers with").grid(row=9, column=0, columnspan=2, sticky="w", pady=4)
        ttk.Combobox(f, textvariable=self.vars["alarm_err"], width=28, state="readonly",
                     values=["no error", "error 1 (function not supported)", "error 3 (number error)"]).grid(
            row=9, column=2, columnspan=4, sticky="w")
        f.rowconfigure(5, weight=1)
        f.columnconfigure(5, weight=1)

    def tab_production(self, f):
        self.row(f, 0, "Parts machined (6711)", self.spin("count", 0, 99999999, 0))
        self.row(f, 1, "Parts total (6712)", self.spin("total", 0, 99999999, 1000))
        self.row(f, 2, "Parts required (6713)", self.spin("required", 0, 99999999, 500))
        bar = ttk.Frame(f)
        bar.grid(row=3, column=0, columnspan=3, sticky="w", pady=6)
        ttk.Button(bar, text="+1 part", command=lambda: self.add_part(self.last_cycle_guess())).pack(side="left")
        ttk.Button(bar, text="Reset counters", command=self.reset_counts).pack(side="left", padx=6)
        self.times = {}
        for i, (name, label, note) in enumerate((("run", "Run time total (seconds)", "param 6751/6752"),
                                                 ("cut", "Cutting time total (seconds)", "param 6753/6754"),
                                                 ("last", "Last cycle time (seconds)", "param 6757/6758"))):
            self.row(f, 4 + i, label, self.spin(name + "_s", 0, 99999999, 0), note)
            self.times[name] = ttk.Label(f, text="")
            self.times[name].grid(row=4 + i, column=3, sticky="w")
        self.row(f, 7, "Power-on time (minutes)", self.spin("power", 0, 99999999, 125), "param 6750")
        self.var("auto_count", "b", True)
        self.var("auto_time", "b", True)
        ttk.Checkbutton(f, text="Count a part (6711 and 6712) and set the last cycle time when a cycle ends",
                        variable=self.vars["auto_count"]).grid(row=8, column=0, columnspan=4, sticky="w", pady=(10, 0))
        ttk.Checkbutton(f, text="Let run time, cutting time and power-on time grow in real time",
                        variable=self.vars["auto_time"]).grid(row=9, column=0, columnspan=4, sticky="w")

    def tab_control(self, f):
        names = (("cnc_type", "CNC type (2 chars)", "0 "), ("mt_type", "Machine type (2 chars)", "M "),
                 ("series", "Series (4 chars)", "D4F1"), ("version", "Version (4 chars)", "0010"),
                 ("axes", "Axes (2 chars)", "03"))
        for i, (key, label, default) in enumerate(names):
            self.var(key, "s", default)
            self.row(f, i, label, lambda p, k=key: ttk.Entry(p, textvariable=self.vars[k], width=8),
                     "shown as Control model" if i == 0 else "")
        self.var("cable", "b", False)
        self.row(f, 6, "Network cable", lambda p: ttk.Checkbutton(p, text="unplugged", variable=self.vars["cable"]),
                 "new connections are refused and open ones are dropped")
        self.row(f, 7, "Answer delay (ms per request)", self.spin("delay", 0, 5000, 0), "tests a slow control")
        bar = ttk.Frame(f)
        bar.grid(row=8, column=0, columnspan=3, sticky="w", pady=14)
        ttk.Button(bar, text="Save settings...", command=self.save).pack(side="left")
        ttk.Button(bar, text="Load settings...", command=self.load).pack(side="left", padx=6)
        ttk.Label(f, text="Settings files hold every value on these tabs, so a test can be repeated.",
                  foreground="#555").grid(row=9, column=0, columnspan=3, sticky="w")

    # ---- reading the panel into the simulated machine (called on every change)
    def push(self):
        if not self.ready:
            return
        s, g = self.sim, self.get
        s.state, s.mode = g("state", s.state), g("mode", s.mode)
        s.e_stop, s.e_stop_alarm = bool(g("e_stop", 0)), bool(g("e_stop_alarm", 1))
        s.signal_forced, s.sc.quiet_alarms = bool(g("forced", 0)), bool(g("quiet", 0))
        err = str(g("alarm_err", "no error"))
        s.alarm_error = 1 if err.startswith("error 1") else 3 if err.startswith("error 3") else 0
        s.counts = {"count": g("count", s.counts["count"]), "total": g("total", s.counts["total"]),
                    "required": g("required", s.counts["required"])}
        s.run_s, s.cut_s, s.last_s = g("run_s", s.run_s), g("cut_s", s.cut_s), g("last_s", s.last_s)
        s.power_min = g("power", s.power_min)
        s.feed, s.spindle, s.program = g("feed", s.feed), g("spindle", s.spindle), g("program", s.program)
        s.zero_when_stopped = bool(g("zero_stopped", 1))
        fit = lambda key, n: str(g(key, "")).encode("ascii", "replace")[:n].ljust(n)
        s.model = (fit("cnc_type", 2), fit("mt_type", 2), fit("series", 4), fit("version", 4), fit("axes", 2))
        s.cable_down, s.latency = bool(g("cable", 0)), max(0, g("delay", 0)) / 1000.0
        self.show_state()

    def show_state(self):
        s = self.sim
        shown = s.viewer_state()
        colours = {"running": "#2e7d32", "alarm": "#c62828", "emergency stop": "#b71c1c",
                   "feed hold": "#ef6c00", "stopped": "#1565c0", "idle": "#555555"}
        extra = "   (cable unplugged)" if s.cable_down else ""
        self.banner.config(text=f"focas_view.py will show:  {shown}{extra}", fg="white",
                           bg=colours.get(shown, "#555555"))
        for key, label in self.times.items():
            label.config(text=hms(self.get(key + "_s")))

    # ---- actions
    def state_changed(self):
        active = self.get("state", "idle") in ("running", "hold")
        if self.prev_active and not active:
            if self.get("auto_count", 0) and self.cycle_s >= 1:
                self.add_part(self.cycle_s)
            self.cycle_s = 0.0
        if not self.prev_active and active:
            self.cycle_s = 0.0
        self.prev_active = active

    def add_part(self, seconds):
        for key in ("count", "total"):
            self.vars[key].set(self.get(key) + 1)
        if seconds:
            self.vars["last_s"].set(int(round(seconds)))

    def last_cycle_guess(self):
        return self.cycle_s if self.cycle_s >= 1 else 0

    def reset_counts(self):
        for key in ("count", "total", "required"):
            self.vars[key].set(0)

    def preset_chosen(self, _=None):
        code, text = PRESETS[[f"{c}  {t}" for c, t in PRESETS].index(self.vars["a_preset"].get())]
        self.vars["a_type"].set(code[:2])
        self.vars["a_no"].set(int(code[2:]))
        self.vars["a_text"].set(text)

    def add_alarm(self):
        kind = LETTERS.get(self.get("a_type", "PS"), 3)
        self.sim.alarms.append((self.get("a_no"), kind, self.get("a_axis"), str(self.get("a_text", ""))))
        self.refresh_alarms()

    def remove_alarm(self):
        for i in sorted(self.alarm_list.curselection(), reverse=True):
            del self.sim.alarms[i]
        self.refresh_alarms()

    def clear_alarms(self):
        self.sim.alarms.clear()
        self.refresh_alarms()

    def refresh_alarms(self):
        self.alarm_list.delete(0, "end")
        for no, kind, axis, text in self.sim.alarms:
            self.alarm_list.insert("end", f"{ALARM_TYPES.get(kind, kind)}{no:04}   axis {axis}   {text}")
        self.show_state()

    # ---- server
    def start_server(self):
        host, port = str(self.get("host", "0.0.0.0")), self.get("port", 8193)
        self.server = ns.Server(self.machine, host, port, verbose=True)
        self.server.log = lambda text: self.log_q.put(text)
        try:
            probe = socket.socket()
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            probe.bind((host, port))
            probe.close()
        except OSError as e:
            messagebox.showerror("Cannot listen", f"{host}:{port}\n{e}\n\nIs another copy running, or the port in use?")
            self.server = None
            return
        threading.Thread(target=self.server.serve, daemon=True).start()
        self.start_btn.config(state="disabled")
        self.stop_btn.config(state="normal")

    def stop_server(self):
        if self.server:
            self.server.stop()
            self.server = None
        self.start_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self.server_status.config(text="Not running.")

    def say(self, text):
        self.log.config(state="normal")
        self.log.insert("end", text + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 1000:
            self.log.delete("1.0", "200.0")
        self.log.see("end")
        self.log.config(state="disabled")

    # ---- save / load
    def save(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("Settings", "*.json")])
        if path:
            data = {k: v.get() for k, v in self.vars.items() if not k.startswith("a_")}
            data["alarms"] = self.sim.alarms
            with open(path, "w") as fh:
                json.dump(data, fh, indent=1)

    def load(self):
        path = filedialog.askopenfilename(filetypes=[("Settings", "*.json")])
        if not path:
            return
        with open(path) as fh:
            data = json.load(fh)
        self.sim.alarms[:] = [tuple(a) for a in data.pop("alarms", [])]
        for key, value in data.items():
            if key in self.vars:
                self.vars[key].set(value)
        self.prev_active = self.get("state", "idle") in ("running", "hold")
        self.refresh_alarms()

    # ---- the clock: grows the counters in real time and drains the log
    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        if self.get("state", "idle") in ("running", "hold"):
            self.cycle_s += dt
        if self.get("auto_time", 0):
            self.frac = getattr(self, "frac", {"run": 0.0, "cut": 0.0, "pow": 0.0})
            if self.get("state", "idle") == "running" and not self.get("e_stop", 0):
                for key, var in (("run", "run_s"), ("cut", "cut_s")):
                    self.frac[key] += dt
                    if self.frac[key] >= 1:
                        whole = int(self.frac[key])
                        self.vars[var].set(self.get(var) + whole)
                        self.frac[key] -= whole
            self.frac["pow"] += dt
            if self.frac["pow"] >= 60:
                self.vars["power"].set(self.get("power") + 1)
                self.frac["pow"] -= 60
        try:
            while True:
                self.say(self.log_q.get_nowait())
        except queue.Empty:
            pass
        if self.server and self.server.listener:
            self.server_status.config(text=f"Listening on {self.server.host}:{self.server.port}   "
                                           f"open connections: {len(self.server.conns)}   "
                                           f"total: {self.server.connections}")
            self.counts_label.config(text="Requests answered: " + (", ".join(
                f"{k} {v}" for k, v in sorted(self.machine.counts.items())) or "none yet"))
            if self.machine.unknown:
                self.counts_label.config(text=self.counts_label.cget("text") + "   NOT understood: " + ", ".join(
                    f"{a}/{b}/{c:#x} x{n}" for (a, b, c), n in self.machine.unknown.items()))
        self.root.after(200, self.tick)

    def close(self):
        self.stop_server()
        self.root.destroy()


def main():
    root = tk.Tk()
    root.geometry("960x640")
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
