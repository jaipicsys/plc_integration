#!/usr/bin/env python3
"""A simulated FANUC CNC that stands in for the FOCAS DLLs. Needs no DLL, CNC or Windows.

focas_view.py normally loads Fwlib32.dll. Here it is handed SimLibrary instead, which has the
same function names and fills the same ctypes structures the DLL would. The machine follows a
fixed timeline, so everything the viewer reports can be compared with what really happened.

  python focas_sim.py --gui     open the focas_view window connected to the simulator
  python focas_sim.py --text    the same in the terminal
  python validate_focas_view.py automated checks

What this can show: focas_view.py reads, decodes, logs and totals correctly GIVEN the FANUC
behaviour assumed below (which signal means what, which parameter holds what, how alarm
messages come back). What it cannot show: that a real 0i-F behaves that way. Only a real
machine can show that.
"""
import argparse
import ctypes as C
import importlib.util
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

# FOCAS return codes
EW_OK, EW_FUNC, EW_LENGTH, EW_NUMBER, EW_HANDLE, EW_SOCKET = 0, 1, 2, 3, -8, -16

# The only functions a read-only viewer should ever call.
READ_FUNCTIONS = {"cnc_allclibhndl3", "cnc_freelibhndl", "cnc_rdparam", "pmc_rdpmcrng",
                  "cnc_statinfo", "cnc_actf", "cnc_acts", "cnc_exeprgname", "cnc_rdprgnum",
                  "cnc_sysinfo", "cnc_rdalmmsg", "cnc_rdalmmsg2", "cnc_rdalmmsg3"}
WRITE_LIKE = re.compile(r"^(cnc|pmc)_(wr|set|del|ins|reset|ent|clr|upload|download|dwn|chg|mod)",
                        re.I)

# Structure sizes taken from fwlib32.h (32-bit), checked with a compiler.
EXPECTED_SIZES = {"ODBST": 18, "ODBACT": 8, "ODBPRO": 8, "ODBEXEPRG": 40, "ODBSYS": 18}
ALARM_ELEMENT_SIZE = {256: 268, 64: 76, 32: 44}      # ODBALMMSG3 / ODBALMMSG2 / ODBALMMSG


def _v(x):
    """Value of a ctypes scalar, or the number itself."""
    return getattr(x, "value", x)


def _obj(x):
    """What a ctypes byref() points at."""
    return getattr(x, "_obj", x)


class Scenario:
    """What the machine does, as a timeline in seconds.

    base:      (start, end, "running" | "hold" | "stopped") segments; idle otherwise
    cycles:    (start, end) of each automatic operation; one part counts at each end
    alarms:    (number, type, axis, text, start, end)  end None = until the end
    estops:    (start, end)   emergency stop pressed (also raises an EX1000 alarm)
    link_down: (start, end)   the CNC does not answer on the network
    period:    repeat the timeline after this many seconds (for the GUI demo)
    quiet_alarms: the alarm signal is on but the CNC returns no message text
    """

    def __init__(self, base=(), cycles=(), alarms=(), estops=(), link_down=(),
                 period=None, quiet_alarms=False):
        self.base, self.cycles, self.alarms = list(base), list(cycles), list(alarms)
        self.estops, self.link_down = list(estops), list(link_down)
        self.period, self.quiet_alarms = period, quiet_alarms


def main_scenario(period=None):
    """52 s: three parts, a long alarm, a link drop in the middle of it, an E-stop."""
    return Scenario(
        base=[(2, 6, "running"), (6, 7, "hold"), (7, 9, "running"),        # part 1, 7 s
              (12, 15, "running"), (15, 16, "stopped"), (16, 19, "running"),  # part 2, 7 s
              (43, 49, "running")],                                          # part 3, 6 s
        cycles=[(2, 9), (12, 19), (43, 49)],
        alarms=[(10, 3, 0, "IMPROPER G-CODE", 20, 36),
                (417, 6, 1, "SERVO ALARM: X AXIS PARAMETER ERROR", 28, 34),   # raised during link drop
                (506, 4, 2, "+ OVERTRAVEL AXIS 2", 50.5, None)],
        estops=[(38, 41)],
        link_down=[(26, 31)],
        period=period)


class SimCNC:
    """The machine plus its network interface. Records every call it receives."""

    def __init__(self, scenario, latency=0.0, alarm_api="full", exeprgname=True):
        self.sc, self.latency = scenario, latency
        self.alarm_api = alarm_api            # "full", or "old": no cnc_rdalmmsg3, rdalmmsg2 unsupported
        self.exeprgname = exeprgname          # False: cnc_exeprgname unsupported (older control)
        self.calls, self.served, self.violations, self.unknown = [], [], [], []
        self.open_handles, self.connects = set(), 0
        self.t0 = self.t0_wall = None

    # ---- clock
    def start(self, offset=0.0):
        """Start the machine's clock, offset seconds into its timeline."""
        self.t0 = time.monotonic() - offset
        self.t0_wall = time.time() - offset
        return self

    def now(self):
        return time.monotonic() - self.t0

    def _split(self, t):
        p = self.sc.period
        return (int(t // p), t % p) if p else (0, t)

    # ---- what is true at time t (the answers the viewer is compared with)
    @staticmethod
    def _inside(windows, x):
        return any(a <= x and (b is None or x < b) for a, b in windows)

    def link_up(self, t):
        return not self._inside(self.sc.link_down, self._split(t)[1])

    def estop(self, t):
        return self._inside(self.sc.estops, self._split(t)[1])

    def alarms_at(self, t):
        """Active alarms as (number, type, axis, text), oldest first."""
        tl = self._split(t)[1]
        active = [(start, no, ty, ax, text) for no, ty, ax, text, start, end in self.sc.alarms
                  if start <= tl and (end is None or tl < end)]
        active += [(a, 1000, 15, 0, "EMERGENCY STOP") for a, b in self.sc.estops if a <= tl < b]
        return [x[1:] for x in sorted(active)]

    def base_state(self, t):
        tl = self._split(t)[1]
        for a, b, state in self.sc.base:
            if a <= tl < b:
                return state
        return "idle"

    def state_at(self, t):
        """The state focas_view should report."""
        if not self.link_up(t):
            return "offline"
        if self.estop(t):
            return "emergency stop"
        if self.alarms_at(t):
            return "alarm"
        return {"running": "running", "hold": "feed hold", "stopped": "stopped",
                "idle": "idle"}[self.base_state(t)]

    def cycles_done(self, t):
        loops, tl = self._split(t)
        return loops * len(self.sc.cycles) + sum(1 for a, b in self.sc.cycles if b <= tl)

    def last_cycle_ms(self, t):
        loops, tl = self._split(t)
        done = [b - a for a, b in self.sc.cycles if b <= tl]
        if done:
            return int(round(done[-1] * 1000))
        if loops and self.sc.cycles:
            a, b = self.sc.cycles[-1]
            return int(round((b - a) * 1000))
        return 0

    @staticmethod
    def _overlap(segments, tl):
        return sum(max(0.0, min(b, tl) - a) for a, b in segments)

    def operation_ms(self, t):
        loops, tl = self._split(t)
        per_loop = sum(b - a for a, b in self.sc.cycles)
        return int(round((loops * per_loop + self._overlap(self.sc.cycles, tl)) * 1000))

    def cutting_ms(self, t):
        loops, tl = self._split(t)
        running = [(a, b) for a, b, s in self.sc.base if s == "running"]
        per_loop = sum(b - a for a, b in running)
        return int(round((loops * per_loop + self._overlap(running, tl)) * 1000))

    def bucket_seconds(self, a, b, step=0.01):
        """Operating / idle / no_data seconds between sim times a and b, by stepping."""
        out, changes, last, t = {"operating": 0.0, "idle": 0.0, "no_data": 0.0}, 0, None, a
        while t < b:
            state = self.state_at(t)
            bucket = ("no_data" if state == "offline" else
                      "operating" if state == "running" else "idle")
            out[bucket] += min(step, b - t)
            changes += last is not None and bucket != last
            last, t = bucket, t + step
        return out, changes

    # ---- the signals the CNC would put in its PMC
    def f_byte(self, t, addr):
        if addr == 0:                         # F0.7 OP, F0.5 STL, F0.4 SPL
            return {"running": 0xA0, "hold": 0x90, "stopped": 0x80}.get(self.base_state(t), 0)
        if addr == 1:                         # F1.0 AL
            return 0x01 if self.alarms_at(t) else 0
        if addr == 3:                         # F3.5 MMEM: memory mode
            return 0x20
        return 0

    def g_byte(self, t, addr):
        if addr == 8:                         # G8.4 *ESP: low while emergency stop is pressed
            return 0x00 if self.estop(t) else 0x10
        return 0

    def parameter(self, t, number):
        def split(total_ms):                  # FANUC keeps ms (0-59999) and minutes separately
            return total_ms % 60000, total_ms // 60000
        done = self.cycles_done(t)
        table = {6711: done, 6712: 1000 + done, 6713: 500, 6750: 125 + int(t // 60),
                 6755: 0, 6756: 0}
        for first, total in ((6751, self.operation_ms(t)), (6753, self.cutting_ms(t)),
                             (6757, self.last_cycle_ms(t))):
            table[first], table[first + 1] = split(total)
        return table.get(number)

    # ---- the library entry point
    def exports(self):
        names = set(READ_FUNCTIONS)
        if self.alarm_api == "old":
            names.discard("cnc_rdalmmsg3")
        return names

    def expect(self, condition, message):
        if not condition:
            self.violations.append(message)

    def dispatch(self, name, args):
        t = self.now()
        self.calls.append((t, name))
        if self.latency:
            time.sleep(self.latency)
        if name == "cnc_allclibhndl3":
            return self._connect(t, *args)
        handle = _v(args[0])
        if name == "cnc_freelibhndl":
            if handle not in self.open_handles:
                return EW_HANDLE
            self.open_handles.discard(handle)
            return EW_OK if self.link_up(t) else EW_SOCKET
        if handle not in self.open_handles:
            return EW_HANDLE
        if not self.link_up(t):
            return EW_SOCKET
        return getattr(self, "_h_" + name)(t, *args[1:])

    def _connect(self, t, ip, port, timeout, handle_ref):
        self.expect(isinstance(ip, bytes), "connect: IP address must be passed as bytes")
        self.expect(_v(timeout) > 0, "connect: timeout must be positive")
        if not self.link_up(t):
            return EW_SOCKET
        self.connects += 1
        self.open_handles.add(self.connects)
        _obj(handle_ref).value = self.connects
        return EW_OK

    # ---- the read functions
    def _h_pmc_rdpmcrng(self, t, adr, dtype, start, end, length, buf):
        adr, dtype, start, end, length = (_v(x) for x in (adr, dtype, start, end, length))
        count, obj = end - start + 1, _obj(buf)
        self.expect(adr in (0, 1), f"PMC address type {adr}: only G=0 and F=1 are simulated")
        self.expect(dtype == 0, "PMC data type must be 0 (byte)")
        self.expect(length == 8 + count, f"PMC length argument is {length}, should be {8 + count}")
        self.expect(C.sizeof(obj) >= 8 + count, "PMC buffer is smaller than the data requested")
        if adr not in (0, 1) or not 1 <= count <= len(obj.cdata):
            return EW_NUMBER
        read = self.f_byte if adr == 1 else self.g_byte
        for i in range(count):
            obj.cdata[i] = read(t, start + i)
        obj.type_a, obj.type_d, obj.datano_s, obj.datano_e = adr, dtype, start, end
        if adr == 1 and start == 0:
            self.served.append({"t": t, "state": self.state_at(t),
                                "alarm": bool(self.alarms_at(t)), "estop": self.estop(t)})
        return EW_OK

    def _h_cnc_rdparam(self, t, number, axis, length, buf):
        number, axis, length, obj = _v(number), _v(axis), _v(length), _obj(buf)
        self.expect(axis == 0, f"cnc_rdparam: axis is {axis}, expected 0 for a non-axis parameter")
        self.expect(length == 8, f"cnc_rdparam: length is {length}, expected 8 (4 + one long)")
        self.expect(C.sizeof(obj) >= 8, "cnc_rdparam: buffer smaller than 8 bytes")
        value = self.parameter(t, number)
        if value is None:
            return EW_NUMBER
        obj.datano, obj.type, obj.ldata = number, 0, value
        return EW_OK

    def _check_size(self, obj):
        name = type(obj).__name__
        if name in EXPECTED_SIZES:
            self.expect(C.sizeof(obj) == EXPECTED_SIZES[name],
                        f"{name} is {C.sizeof(obj)} bytes, the header says {EXPECTED_SIZES[name]}")

    def _h_cnc_statinfo(self, t, buf):
        obj = _obj(buf)
        self._check_size(obj)
        base = self.base_state(t)
        obj.aut, obj.run = 1, {"running": 3, "hold": 2, "stopped": 1}.get(base, 0)
        obj.emergency, obj.alarm = int(self.estop(t)), int(bool(self.alarms_at(t)))
        return EW_OK

    def _h_cnc_actf(self, t, buf):
        obj = _obj(buf)
        self._check_size(obj)
        obj.data = 250 if self.base_state(t) == "running" else 0
        return EW_OK

    def _h_cnc_acts(self, t, buf):
        obj = _obj(buf)
        self._check_size(obj)
        obj.data = 1200 if self.base_state(t) == "running" else 0
        return EW_OK

    def _h_cnc_exeprgname(self, t, buf):
        obj = _obj(buf)
        self._check_size(obj)
        if not self.exeprgname:
            return EW_FUNC
        obj.name, obj.o_num = b"O1234", 1234
        return EW_OK

    def _h_cnc_rdprgnum(self, t, buf):
        obj = _obj(buf)
        self._check_size(obj)
        obj.data = obj.mdata = 1234
        return EW_OK

    def _h_cnc_sysinfo(self, t, buf):
        obj = _obj(buf)
        self._check_size(obj)
        obj.addinfo, obj.max_axis = 0, 3
        obj.cnc_type, obj.mt_type, obj.series, obj.version, obj.axes = b"0", b"M", b"D4F1", b"0010", b"03"
        return EW_OK

    def _alarm(self, t, size, kind, num, buf):
        kind, count_ref = _v(kind), _obj(num)
        self.expect(kind == -1, f"alarm read: type is {kind}, expected -1 for all alarms")
        self.expect(count_ref.value >= 1 and len(buf) >= count_ref.value,
                    "alarm read: the buffer holds fewer alarms than the count requested")
        self.expect(C.sizeof(type(buf[0])) == ALARM_ELEMENT_SIZE[size],
                    f"alarm structure is {C.sizeof(type(buf[0]))} bytes, header says "
                    f"{ALARM_ELEMENT_SIZE[size]}")
        active = [] if self.sc.quiet_alarms else self.alarms_at(t)
        count = min(len(active), count_ref.value)
        for i, (no, ty, ax, text) in enumerate(active[:count]):
            data = text.encode("ascii")[:size - 1]          # the DLL truncates to its buffer
            buf[i].alm_no, buf[i].type, buf[i].axis = no, ty, ax
            buf[i].msg_len, buf[i].alm_msg = len(data), data
        count_ref.value = count
        return EW_OK

    def _h_cnc_rdalmmsg3(self, t, kind, num, buf):
        return self._alarm(t, 256, kind, num, buf)

    def _h_cnc_rdalmmsg2(self, t, kind, num, buf):
        if self.alarm_api == "old":
            return EW_FUNC
        return self._alarm(t, 64, kind, num, buf)

    def _h_cnc_rdalmmsg(self, t, kind, num, buf):
        return self._alarm(t, 32, kind, num, buf)

    # ---- what the checks ask afterwards
    def write_attempts(self):
        names = [n for _, n in self.calls] + list(self.unknown)
        return sorted({n for n in names if WRITE_LIKE.match(n)})

    def unexpected_functions(self):
        names = {n for _, n in self.calls} | set(self.unknown)
        return sorted(names - READ_FUNCTIONS)


class SimLibrary:
    """Looks like the loaded DLL to focas_view.py."""

    def __init__(self, sim):
        self._sim = sim

    def __getattr__(self, name):
        sim = self._sim
        if name.startswith("__"):
            raise AttributeError(name)
        if name in sim.exports():
            return lambda *args: sim.dispatch(name, args)
        sim.unknown.append(name)               # not simulated, or deliberately missing
        raise AttributeError(name)


def load_view(path=None):
    """Import focas_view.py, from this folder or from the given path."""
    path = path or os.path.join(HERE, "focas_view.py")
    spec = importlib.util.spec_from_file_location("focas_view", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules["focas_view"] = module
    spec.loader.exec_module(module)
    return module


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gui", action="store_true", help="open the focas_view window")
    ap.add_argument("--text", action="store_true", help="use focas_view's terminal mode")
    ap.add_argument("--view", help="path to focas_view.py if it is not next to this file")
    args = ap.parse_args()
    if not (args.gui or args.text):
        ap.print_help()
        return
    view = load_view(args.view)
    sim = SimCNC(main_scenario(period=55)).start()
    view._lib = SimLibrary(sim)
    print("Simulated CNC running (55 s timeline, repeating). Use any IP, e.g. 127.0.0.1, port 8193.")
    print("Each loop: three parts, three alarms, an E-stop and a 5 s network drop.")
    view.text_mode() if args.text else view.window_mode()


if __name__ == "__main__":
    main()
