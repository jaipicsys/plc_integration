#!/usr/bin/env python3
"""A pretend FANUC CNC on the network, for testing focas_view.py with the real FANUC DLLs.

Run this on ONE PC. Run the unchanged focas_view.py (with the FANUC DLLs) on ANOTHER PC and
point it at this PC's IP address, port 8193.

    python focas_net_sim.py                  # listens on all interfaces, port 8193
    python focas_net_sim.py --port 8193 --verbose

What it does
  * Answers only READ requests. It has no write functions and never changes anything.
  * Plays the same 55 second machine timeline as focas_sim.py: three parts, feed hold,
    alarms (with text), an emergency stop, then it starts again.
  * Prints what the viewer asks for, and prints any request it does not understand in hex.

Needs focas_sim.py in the same folder. Pure Python, no extra packages, any operating system.

HOW SURE IS THIS?  FANUC's network protocol is not published. It was mapped by connecting the
FANUC Linux library to this server and checking what each read function returned. The Windows DLLs
come from the same vendor and should speak the same protocol, but that is not confirmed until you
run it. If a read fails, send the console output of this program: unknown requests are logged.
"""
import argparse
import os
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

HEAD = b"\xa0" * 4
OPEN_REQ, OPEN_RESP, VAR_REQ, VAR_RESP, CLOSE_REQ, CLOSE_RESP = 0x0101, 0x0101, 0x2101, 0x2102, 0x0201, 0x0202

# FOCAS error numbers returned in the status of a reply
EW_FUNC, EW_NUMBER = 1, 3


def frame(ftype, body, version=1):
    return HEAD + struct.pack(">HHH", version, ftype, len(body)) + body


def open_body(paths=1):
    """The reply to the connection handshake: how many paths (channels) the control has."""
    b = bytearray(72)
    struct.pack_into(">HHH", b, 0, 1, 2, 3)
    struct.pack_into(">H", b, 8, paths)
    for i in range(paths):
        struct.pack_into(">H", b, 16 + 8 * i, 0x4D20)      # path type
    return bytes(b)


def recv_exact(conn, n):
    data = b""
    while len(data) < n:
        chunk = conn.recv(n - len(data))
        if not chunk:
            raise EOFError
        data += chunk
    return data


class Machine:
    """What the control answers, from the shared timeline in focas_sim."""

    def __init__(self, sim, max_axis=3):
        self.sim, self.max_axis = sim, max_axis
        self.counts = {}
        self.unknown = {}
        self.lock = threading.Lock()

    def note(self, key):
        with self.lock:
            self.counts[key] = self.counts.get(key, 0) + 1

    # Each handler gets (t, args, payload) and returns reply data, or an int FOCAS error number.
    def sysinfo(self, t, a, p):
        return struct.pack(">HH2s2s4s4s2s", 0, self.max_axis, b"0 ", b"M ", b"D4F1", b"0010", b"03")

    def startup(self, t, a, p):                       # 0x8c: the library's own start-up query
        return b""

    def param(self, t, a, p):                         # 0x8d
        number = a[0]
        value = self.sim.parameter(t, number)
        if value is None:
            return 0 if number == 9153 else EW_NUMBER   # 9153 is asked once at connect time
        return struct.pack(">IhH", number, 0, 3) + struct.pack(">i", value) + bytes(4 * (self.max_axis - 1))

    def status(self, t, a, p):                        # 0x19
        run = {"running": 3, "hold": 2, "stopped": 1}.get(self.sim.base_state(t), 0)
        return struct.pack(">7H", 1, run, 0, 0, int(self.sim.estop(t)),
                           int(bool(self.sim.alarms_at(t))), 0)

    def zero_short(self, t, a, p):                    # 0xe1, 0x98: hdck and tmmode
        return bytes(2)

    def pmc(self, t, a, p):                           # c1=2, 0x8001
        first, last, section, dtype = a[0], a[1], a[2], a[3]
        if section not in (0, 1) or last < first or last - first > 0xFFF:
            return EW_NUMBER
        read = self.sim.f_byte if section == 1 else self.sim.g_byte
        return bytes(read(t, first + i) for i in range(last - first + 1))

    def actual_feed(self, t, a, p):
        return struct.pack(">i", 250 if self.sim.base_state(t) == "running" else 0) + bytes(4)

    def actual_speed(self, t, a, p):
        return struct.pack(">i", 1200 if self.sim.base_state(t) == "running" else 0) + bytes(4)

    def prognum(self, t, a, p):
        return struct.pack(">ii", 1234, 1234)

    def exeprg(self, t, a, p):
        return struct.pack(">i", 1234) + b"O1234".ljust(36, b"\0")

    def alarms(self, t, a, p):                        # 0x23 args: type, max messages, with text, text length
        _kind, maxmsgs, withtext, textlen = a[0], a[1], a[2], a[3]
        textlen = max(0, min(textlen, 1024))
        active = [] if self.sim.sc.quiet_alarms else self.sim.alarms_at(t)
        if maxmsgs > 0:
            active = active[:maxmsgs]
        out = b""
        for no, ty, ax, text in active:
            data = text.encode("ascii")[:max(textlen - 1, 0)] if withtext else b""
            out += struct.pack(">iiii", no, ty, ax, len(data)) + data.ljust(textlen, b"\0")
        return out

    def table(self):
        return {(1, 1, 0x18): ("sysinfo", self.sysinfo), (1, 1, 0x8C): ("startup", self.startup),
                (1, 1, 0x8D): ("parameter", self.param), (1, 1, 0x19): ("status", self.status),
                (1, 1, 0xE1): ("status", self.zero_short), (1, 1, 0x98): ("status", self.zero_short),
                (2, 1, 0x8001): ("pmc", self.pmc), (1, 1, 0x24): ("feed", self.actual_feed),
                (1, 1, 0x25): ("spindle", self.actual_speed), (1, 1, 0x1C): ("program", self.prognum),
                (1, 1, 0xCF): ("program", self.exeprg), (1, 1, 0x23): ("alarms", self.alarms)}


def sub_reply(cmd_bytes, result):
    if isinstance(result, int):                       # an error number
        status = struct.pack(">h", result) + bytes(4)
        return struct.pack(">H", 16) + cmd_bytes + status + struct.pack(">H", 0)
    return struct.pack(">H", 16 + len(result)) + cmd_bytes + bytes(6) + struct.pack(">H", len(result)) + result


class Server:
    def __init__(self, machine, host, port, verbose):
        self.m, self.host, self.port, self.verbose = machine, host, port, verbose
        self.handlers = machine.table()
        self.connections = 0
        self.t0 = time.monotonic()
        self.listener = None
        self.conns = set()

    def log(self, text):
        print(f"[{time.monotonic() - self.t0:7.1f}s] {text}", flush=True)

    def serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(8)
        self.listener = srv
        self.log(f"listening on {self.host}:{self.port}  (Ctrl+C to stop)")
        while True:
            try:
                conn, addr = srv.accept()
            except OSError:                            # stop() closed the listener
                return
            threading.Thread(target=self.client, args=(conn, addr), daemon=True).start()

    def stop(self):
        """Stop listening and drop every open connection."""
        for sock in [self.listener] + list(self.conns):
            try:
                if sock is not None:
                    sock.close()
            except OSError:
                pass
        self.listener = None
        self.conns.clear()

    def client(self, conn, addr):
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connections += 1
        self.conns.add(conn)
        who = f"{addr[0]}:{addr[1]}"
        if not self.m.sim.link_up(self.m.sim.now()):
            self.log(f"{who} refused: the simulated cable is unplugged right now")
            conn.close()
            return
        self.log(f"{who} connected")
        try:
            while True:
                head = recv_exact(conn, 10)
                if head[:4] != HEAD:
                    self.log(f"{who} sent something that is not a FANUC frame: {head.hex()}")
                    return
                version, ftype, length = struct.unpack(">HHH", head[4:])
                body = recv_exact(conn, length)
                t = self.m.sim.now()
                if not self.m.sim.link_up(t):          # cable pulled mid-session: just go silent and drop
                    self.log(f"{who} dropped: the simulated cable was unplugged")
                    return
                if ftype == OPEN_REQ:
                    conn.sendall(frame(OPEN_RESP, open_body(), version))
                elif ftype == CLOSE_REQ:
                    conn.sendall(frame(CLOSE_RESP, b"", version))
                    self.log(f"{who} closed")
                    return
                elif ftype == VAR_REQ:
                    conn.sendall(frame(VAR_RESP, self.answer(t, body, who), version))
                else:
                    self.log(f"{who} UNKNOWN frame type {ftype:#06x}: {body.hex()}")
        except (EOFError, ConnectionError, OSError):
            self.log(f"{who} disconnected")
        finally:
            self.conns.discard(conn)
            conn.close()

    def answer(self, t, body, who):
        delay = getattr(self.m.sim, "latency", 0)         # the GUI can slow the answers down
        if delay:
            time.sleep(delay)
        count = struct.unpack(">H", body[:2])[0]
        pos, out = 2, []
        for _ in range(count):
            size = struct.unpack(">H", body[pos:pos + 2])[0]
            sub = body[pos + 2:pos + size]
            pos += size
            c1, c2, c3 = struct.unpack(">HHH", sub[:6])
            args = struct.unpack(">5i", sub[6:26])
            entry = self.handlers.get((c1, c2, c3))
            if entry is None:
                key = (c1, c2, c3)
                first = key not in self.m.unknown
                self.m.unknown[key] = self.m.unknown.get(key, 0) + 1
                if first:
                    self.log(f"{who} UNKNOWN request {c1}/{c2}/{c3:#x} args={args} payload={sub[26:].hex()}")
                out.append(sub_reply(sub[:6], EW_FUNC))
                continue
            name, handler = entry
            self.m.note(name)
            result = handler(t, args, sub[26:])
            if self.verbose:
                shown = result if isinstance(result, int) else result.hex()
                self.log(f"{who} {name} {c3:#x} args={args[:4]} -> {shown}")
            out.append(sub_reply(sub[:6], result))
        return struct.pack(">H", len(out)) + b"".join(out)


def main():
    ap = argparse.ArgumentParser(description="Pretend FANUC CNC for testing focas_view.py")
    ap.add_argument("--host", default="0.0.0.0", help="address to listen on (default: all)")
    ap.add_argument("--port", type=int, default=8193, help="TCP port (default 8193)")
    ap.add_argument("--once", action="store_true", help="play the 52 s timeline once, then stay idle")
    ap.add_argument("--verbose", action="store_true", help="print every read request")
    args = ap.parse_args()

    import focas_sim as fs                 # the scripted timeline (only this mode needs it)
    sim = fs.SimCNC(fs.main_scenario(period=None if args.once else 55)).start()
    machine = Machine(sim)
    server = Server(machine, args.host, args.port, args.verbose)
    try:
        for ip in sorted({i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)}):
            print(f"  this PC's address: {ip}")
    except OSError:
        pass
    try:
        server.serve()
    except KeyboardInterrupt:
        print("\nstopped. Requests answered:", machine.counts)
        if machine.unknown:
            print("requests NOT understood (send this to be added):",
                  {f"{a}/{b}/{c:#x}": n for (a, b, c), n in machine.unknown.items()})


if __name__ == "__main__":
    main()
