#!/usr/bin/env python3
"""Pick a CNC, tick what you want to see, press Read. Read-only.

Needs only pyfanuc.py in the same folder. If machines.csv is there too, it fills
the machine list; otherwise type the IP address.
Usage: python3 cnc_view.py          window
       python3 cnc_view.py --text   terminal only
"""
import csv
import datetime as dt
import os
import queue
import threading
import sys

from pyfanuc import pyfanuc

HERE = os.path.dirname(os.path.abspath(__file__))
REFRESH_MS = 5000


def connect(ip, port):
    cnc = pyfanuc(ip, port)
    if not cnc.connect() or not hasattr(cnc, "sysinfo"):
        close(cnc)
        raise ConnectionError("FOCAS handshake failed")
    cnc.sock.settimeout(3)
    return cnc


def close(cnc):
    try:
        cnc.disconnect()
    except Exception:
        pass
    if cnc.sock:
        cnc.sock.close()


def param(cnc, number):
    reply = cnc.readparam(0, number)
    if not reply or number not in reply or reply[number]["type"] != 3:
        raise ValueError(f"no value for parameter {number}")
    return reply[number]["data"][0]


def pmc(cnc, section, first, count):
    """Read PMC bytes. Section 0 = G, 1 = F."""
    reply = cnc.readpmc(0, section, first, count)
    if not reply or len(reply) < count:
        raise ValueError("PMC read failed")
    return [reply[first + i] for i in range(count)]


def mode_of(f3):
    names = ((5, "MEMORY"), (4, "REMOTE"), (3, "MDI"), (6, "EDIT"),
             (2, "JOG"), (1, "HANDLE"), (0, "INC"))
    return next((n for bit, n in names if f3 >> bit & 1), "OTHER")


def hms(cnc, ms_param):
    """FANUC stores times as milliseconds plus minutes (in the next parameter)."""
    secs = int(param(cnc, ms_param + 1) * 60 + param(cnc, ms_param) / 1000)
    return f"{secs // 3600} h {secs % 3600 // 60:02} min {secs % 60:02} s"


def state(cnc):
    f0, f1 = pmc(cnc, 1, 0, 2)       # F0 and F1: signals from the CNC
    if not pmc(cnc, 0, 8, 1)[0] & 0x10:
        return "emergency stop"      # G8.4 is 0 during E-stop
    if f1 & 0x01:
        return "alarm"
    if f0 & 0x20:
        return "running"             # F0.5 cycle start lamp
    if f0 & 0x10:
        return "feed hold"           # F0.4
    if f0 & 0x80:
        return "stopped"             # F0.7 in automatic operation
    return "idle"


def program(cnc):
    return f"O{cnc.readprognum()['main']:04}"


# Add a line here to offer another value.
ITEMS = {
    "Machine state": state,
    "Mode": lambda c: mode_of(pmc(c, 1, 3, 1)[0]),
    "Alarm": lambda c: "YES" if pmc(c, 1, 1, 1)[0] & 0x01 else "no",
    "Emergency stop": lambda c: "no" if pmc(c, 0, 8, 1)[0] & 0x10 else "YES",
    "Parts count (6711)": lambda c: param(c, 6711),
    "Parts total (6712)": lambda c: param(c, 6712),
    "Parts required (6713)": lambda c: param(c, 6713),
    "Program number": program,
    "Feed rate": lambda c: c.readactfeed(),
    "Spindle speed": lambda c: c.readactspindlespeed(),
    "Run time total": lambda c: hms(c, 6751),
    "Cutting time total": lambda c: hms(c, 6753),
    "Last cycle time": lambda c: hms(c, 6757),
    "Power-on time": lambda c: f"{param(c, 6750) // 60} h {param(c, 6750) % 60:02} min",
}


def load_machines():
    path = os.path.join(HERE, "machines.csv")
    if not os.path.exists(path):
        return {}
    with open(path, newline="", encoding="utf-8-sig") as fh:
        return {r["name"].strip(): (r["ip"].strip(), int(r.get("port") or 8193))
                for r in csv.DictReader(fh)}


def read_values(ip, port, names):
    """Returns ({name: value}, error message)."""
    values, cnc = {}, None
    try:
        for name in names:
            if cnc is None:
                cnc = connect(ip, port)
            try:
                value = ITEMS[name](cnc)
                values[name] = "not available" if value is None else value
            except Exception:
                values[name] = "not available"
                close(cnc)          # reconnect so a late reply is not misread
                cnc = None
        return values, ""
    except Exception as e:
        return values, f"Cannot connect: {type(e).__name__}: {e}"
    finally:
        if cnc:
            close(cnc)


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
        root.title("CNC viewer")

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
            var = tk.BooleanVar(value=name in ("Machine state", "Parts total (6712)"))
            ttk.Checkbutton(left, text=name, variable=var).pack(anchor="w")
            self.chosen[name] = var

        self.table = ttk.Treeview(root, columns=("item", "value"), show="headings",
                                  height=len(ITEMS))
        self.table.heading("item", text="Parameter")
        self.table.heading("value", text="Value")
        self.table.column("item", width=190)
        self.table.column("value", width=220)
        self.table.grid(row=1, column=1, sticky="nsew", padx=(0, 10))

        bottom = ttk.Frame(root, padding=10)
        bottom.grid(row=2, columnspan=2, sticky="w")
        ttk.Button(bottom, text="Read", command=self.read).pack(side="left")
        self.live = tk.BooleanVar()
        ttk.Checkbutton(bottom, text="Refresh every 5 s", variable=self.live,
                        command=self.toggle).pack(side="left", padx=12)
        self.status = ttk.Label(bottom, text="Choose a machine, then press Read")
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
            self.status.config(text="Choose a machine and tick at least one parameter")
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
            # Ignore a reply for a machine that is no longer selected.
            if target != (self.ip.get().strip(), int(self.port.get() or 0)):
                continue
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
    global tk, ttk                  # loaded only here, so --text works without Tk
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
