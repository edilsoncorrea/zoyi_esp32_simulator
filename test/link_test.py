"""Checks a running simulator over the network: python test/link_test.py <address>

Standard library only. Takes about 20 seconds.
"""
import base64
import hashlib
import os
import socket
import struct
import sys
import time

HOST = sys.argv[1]
failures = 0


def check(name, good, detail=""):
    global failures
    failures += not good
    print(("ok    " if good else "FAIL  ") + name + (f"  [{detail}]" if detail else ""))


class Tcp:
    def __init__(self):
        self.s = socket.create_connection((HOST, 5025), 5)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.s.settimeout(10)
        self.buffer = b""

    def more(self):
        data = self.s.recv(65536)
        if not data:
            raise ConnectionError("closed")
        self.buffer += data

    def send(self, line):
        self.s.sendall(line.encode() + b"\n")

    def take(self, n):
        while len(self.buffer) < n:
            self.more()
        out, self.buffer = self.buffer[:n], self.buffer[n:]
        return out

    def line(self):
        while b"\n" not in self.buffer:
            self.more()
        out, self.buffer = self.buffer.split(b"\n", 1)
        return out.decode()

    def ask(self, q):
        self.send(q)
        return self.line()

    def block(self, q):
        self.send(q)
        head = self.take(2)
        if head[:1] != b"#":
            raise ValueError(head + self.line().encode())
        data = self.take(int(self.take(int(head[1:]))))
        if self.take(1) != b"\n":
            raise ValueError("no terminator")
        return data

    def close(self):
        self.s.close()


class WebSocket(Tcp):
    def __init__(self, path="/scpi", origin=None):
        self.s = socket.create_connection((HOST, 5026), 5)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.s.settimeout(10)
        self.buffer, self.raw = b"", b""
        key = base64.b64encode(os.urandom(16)).decode()
        extra = f"Origin: {origin}\r\n" if origin else ""
        self.s.sendall((f"GET {path} HTTP/1.1\r\nHost: {HOST}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n{extra}\r\n").encode())
        while b"\r\n\r\n" not in self.raw:
            data = self.s.recv(4096)
            if not data:
                break
            self.raw += data
        head, _, self.raw = self.raw.partition(b"\r\n\r\n")
        self.status = int(head.split()[1])
        want = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
        self.accepted = want in head

    def send(self, line):
        data, mask = line.encode() + b"\n", os.urandom(4)
        self.s.sendall(bytes([0x81, 0x80 | len(data)]) + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data)))

    def need(self, n):
        while len(self.raw) < n:
            data = self.s.recv(65536)
            if not data:
                raise ConnectionError("closed")
            self.raw += data

    def more(self):
        self.need(2)
        size, head = self.raw[1] & 127, 2
        if size == 126:
            self.need(4)
            size, head = struct.unpack(">H", self.raw[2:4])[0], 4
        elif size == 127:
            self.need(10)
            size, head = struct.unpack(">Q", self.raw[2:10])[0], 10
        self.need(head + size)
        self.buffer += self.raw[head:head + size]
        self.raw = self.raw[head + size:]


def reopen(kind, tries=30):
    """The session is freed a moment after the previous client closes."""
    for _ in range(tries):
        try:
            c = kind()
            if getattr(c, "status", 101) == 101 and c.ask("*IDN?"):
                return c
            c.close()
        except OSError:
            pass
        time.sleep(0.1)
    raise TimeoutError("no session")


def common(name, c):
    cap = dict(f.split("=", 1) for f in c.ask("SYST:CAP?").split(","))
    check(f"{name}: identity", cap["MODEL"].startswith("ZT70"), cap["MODEL"])
    times = []
    for _ in range(50):
        t = time.perf_counter()
        c.ask("TIM:SCAL?")
        times.append((time.perf_counter() - t) * 1000)
    times.sort()
    print(f"      {name}: short query, median {times[25]:.1f} ms, slowest {times[-1]:.1f} ms")
    c.send("*RST"); c.send("SIM:CHAN1:SHAP SIN"); c.send("SIM:CHAN1:FREQ 1000"); c.send("TIM:SCAL 5e-4")
    c.send("WAV:POIN 400"); c.send("WAV:POIN:MODE PEAK")
    last, count, repeated, t = -1, 0, 0, time.perf_counter()
    while time.perf_counter() - t < 4:
        body = c.block("WAV:FRAM?")
        sequence = int(body.split(b",", 1)[0])
        repeated += sequence <= last
        last, count = sequence, count + 1
    print(f"      {name}: {count / (time.perf_counter() - t):.1f} frames per second")
    check(f"{name}: new frame each time", not repeated, f"{repeated} repeated")
    check(f"{name}: no errors queued", c.ask("SYST:ERR?").startswith("0,"))


a = reopen(Tcp)
common("TCP", a)
a.send("WAV:POIN 0"); a.send("ACQ:MDEP 524288"); a.ask("WAV:SEQ?"); a.send("STOP")
t = time.perf_counter()
one = a.block("WAV:DATA?")
seconds = time.perf_counter() - t
check("TCP: whole record", len(one) == 524288, f"{len(one)} points, {len(one) / seconds / 1024:.0f} KB/s")
check("TCP: same record twice", hashlib.sha256(one).digest() == hashlib.sha256(a.block("WAV:DATA?")).digest())
t = time.perf_counter()
a.block("WAV:ENV? 400")
print(f"      TCP: envelope of the whole record in {time.perf_counter() - t:.2f} s")

busy = WebSocket()
check("second client refused", busy.status == 409, busy.status)
busy.close()
a.close()

w = reopen(WebSocket)
check("WebSocket: accept key", w.accepted)
common("WebSocket", w)
w.send("SIM:FAUL:DROP 0"); w.send("*IDN?")
try:
    w.line()
    check("dropped link", False)
except (ConnectionError, OSError):
    check("dropped link", True)
w = reopen(WebSocket)
check("reconnects after the drop", True)
w.send("*RST")
w.ask("*OPC?")
w.close()
time.sleep(0.5)
check("wrong path refused", WebSocket("/other").status == 404)
check("web page refused", WebSocket(origin="http://example.com").status == 403)
print("failures:", failures)
sys.exit(failures != 0)
