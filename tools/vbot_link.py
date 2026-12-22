"""BLE link to a Vision Bot (OhStem Yolo UNO / ORC Hub firmware). Runs on Linux (BlueZ) and Windows.

Based on rnd/tools/ble_repl.py and chay_lenh.py of the vision-bot repo (written for Windows with a fixed
address); this copy scans for the robot by name, so it works on any machine.

Protocol (AITT-VN/micropython, ports/esp32/modules/ble.py), Nordic UART service:
  - packet whose first byte is <= 0x04 (Ctrl-A..D) goes straight to the REPL;
  - packet starting with 0x12 puts the rest into the REPL (code upload), 0x13 ends upload mode;
  - packet starting with 0x15 is a user message: the robot stores it in ble.ble._received_msg;
  - robot replies from ble.ble.send() start with 0x15; anything else is REPL output (print).

CLI:
  python tools/vbot_link.py scan
  python tools/vbot_link.py load            # bundle vbot + bench into RAM, then listen
  python tools/vbot_link.py cmd "fwd 30 50" "turn right 90 50"
  python tools/vbot_link.py cmd "time forward 5 1" "trace"   # trace: last run -> results/trace_<time>_cli<n>.csv
Needs: pip install bleak
"""
import asyncio
import io
import os
import sys
import time
import tokenize

TX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
RX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUNDLE_FILES = ["vbot_mdv2.py", "vbot_imu.py", "vbot_sensors.py", "vbot.py", os.path.join("tools", "robot_bench.py")]


def strip_source(src):
    """Drop comments and blank lines so the on-robot compiler needs less RAM (code is unchanged)."""
    toks = [t for t in tokenize.generate_tokens(io.StringIO(src).readline) if t.type != tokenize.COMMENT]
    lines = [l.rstrip() for l in tokenize.untokenize(toks).splitlines()]
    return "\n".join(l for l in lines if l.strip()) + "\n"


def build_bundle(strip=True):
    """vbot_mdv2 + vbot_imu + vbot + robot_bench as ONE script (local imports removed): runs from RAM."""
    parts = []
    for name in BUNDLE_FILES:
        with open(os.path.join(ROOT, name), encoding="utf-8") as f:
            src = f.read()
        src = "\n".join(l for l in src.splitlines() if "# local import" not in l) + "\n"
        parts.append(strip_source(src) if strip else src)
    return "".join(parts)


def _say(s):
    try:
        print(s, flush=True)
    except UnicodeEncodeError:  # old Windows console
        print(s.encode("ascii", "replace").decode(), flush=True)


async def find_robot(name_prefix="ohstem", address=None, timeout=10.0):
    from bleak import BleakScanner
    if address:
        dev = await BleakScanner.find_device_by_address(address, timeout=timeout)
        return [dev] if dev else []
    found = await BleakScanner.discover(timeout=timeout)
    return [d for d in found if (d.name or "").lower().startswith(name_prefix.lower())]


class Link:
    def __init__(self, client, echo=True):
        self.c = client
        self.echo = echo
        self.raw = bytearray()
        self.replies = asyncio.Queue()
        self._line = bytearray()

    def _on(self, _, data):
        data = bytes(data)
        if data[:1] == b"\x15":
            text = data[1:].decode(errors="replace")
            self.replies.put_nowait(text)
            if self.echo:
                _say("   robot> " + text)
            return
        self.raw.extend(data)
        self._line.extend(data)
        while b"\n" in self._line:
            i = self._line.index(b"\n")
            line = self._line[:i].decode(errors="replace").strip("\r\x04")
            del self._line[:i + 1]
            if self.echo and line.strip():
                _say("   robot: " + line)

    async def start(self):
        await self.c.start_notify(RX, self._on)

    async def _wait_raw(self, marker, seconds):
        t = time.time()
        while marker not in self.raw and time.time() - t < seconds:
            await asyncio.sleep(0.05)
        return marker in self.raw

    async def load(self, code):
        """Stop the running program (Ctrl-C) and run `code` from RAM via raw REPL. main.py is not touched."""
        size = max(20, min(180, (getattr(self.c, "mtu_size", 23) or 23) - 4))
        for _ in range(2):
            await self.c.write_gatt_char(TX, b"\x03", response=True)
            await asyncio.sleep(0.3)
        self.raw.clear()
        await self.c.write_gatt_char(TX, b"\x01", response=True)
        if not await self._wait_raw(b"raw REPL", 3):
            raise RuntimeError("không vào được raw REPL")
        await self._wait_raw(b">", 1)
        self.raw.clear()
        data = code.encode("utf-8")
        t = time.time()
        for i in range(0, len(data), size):
            await self.c.write_gatt_char(TX, b"\x12" + data[i:i + size], response=True)
            if i // size % 50 == 0:
                _say("   nạp %d/%d byte" % (i, len(data)))
        await self.c.write_gatt_char(TX, b"\x04", response=True)
        await self.c.write_gatt_char(TX, b"\x13", response=True)
        if not await self._wait_raw(b"OK", 10):
            raise RuntimeError("robot không trả OK sau khi nạp")
        _say("   đã nạp %d byte trong %.1f s (gói %d byte)" % (len(data), time.time() - t, size))

    async def send(self, text):
        await self.c.write_gatt_char(TX, b"\x15" + text.encode("utf-8"), response=False)

    async def ask(self, text, timeout=60.0):
        """Send a command, return the dict parsed from the first 'KQ key=value ...' reply (None on timeout)."""
        while not self.replies.empty():
            self.replies.get_nowait()
        await self.send(text)
        t = time.time()
        while time.time() - t < timeout:
            try:
                s = await asyncio.wait_for(self.replies.get(), 0.5)
            except asyncio.TimeoutError:
                continue
            if s.startswith("KQ"):
                return parse_kq(s)
        return None

    async def ask_trace(self, timeout=30.0):
        """Send "trace", return the rows [(ms, l, r, h, dl, dr), ...] of the last run; None when the robot has no
        trace command (old bench) or the reply did not come in full."""
        while not self.replies.empty():
            self.replies.get_nowait()
        await self.send("trace")
        rows = []
        want = None
        t = time.time()
        while time.time() - t < timeout:
            try:
                s = await asyncio.wait_for(self.replies.get(), 0.5)
            except asyncio.TimeoutError:
                continue
            if not s.startswith("KQ"):
                continue
            d = parse_kq(s)
            if "unknown" in d:
                return None
            if d.get("trace") == "start":
                want = int(d.get("rows", 0))
                rows = []
            elif "tr" in d and want is not None:
                for item in str(d.get("d", "")).split(";"):
                    v = item.split(",")
                    if len(v) == 6:
                        rows.append((int(v[0]), float(v[1]), float(v[2]), float(v[3]), float(v[4]), float(v[5])))
            elif d.get("trace") == "end":
                return rows if want is not None and len(rows) == want else None
        return None

    async def wait_reply(self, key, timeout=30.0):
        t = time.time()
        while time.time() - t < timeout:
            try:
                s = await asyncio.wait_for(self.replies.get(), 0.5)
            except asyncio.TimeoutError:
                continue
            d = parse_kq(s)
            if key in d:
                return d
        return None


def parse_kq(s):
    d = {}
    for part in s[2:].split():
        if "=" in part:
            k, v = part.split("=", 1)
            try:
                d[k] = float(v)
            except ValueError:
                d[k] = v
    return d


_N_TRACE = [0]


def save_trace(rows, path=None):
    """Write the rows of Link.ask_trace() to a CSV (default results/trace_<time>_cli<n>.csv), return the path."""
    if rows is None:
        _say("   không lấy được trace (bench trên robot chưa có lệnh trace?)")
        return None
    if path is None:
        os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
        _N_TRACE[0] += 1
        path = os.path.join(ROOT, "results", "trace_%s_cli%02d.csv" % (time.strftime("%Y%m%d_%H%M%S"), _N_TRACE[0]))
    with open(path, "w", encoding="utf-8") as f:
        f.write("ms,left_deg,right_deg,heading_deg,duty_left,duty_right\n")
        for r in rows:
            f.write("%d,%.1f,%.1f,%.2f,%.1f,%.1f\n" % r)
    _say("   trace: %d dòng -> %s" % (len(rows), path))
    return path


async def connect(name_prefix="ohstem", address=None):
    from bleak import BleakClient
    devs = await find_robot(name_prefix, address)
    if not devs:
        raise RuntimeError("không thấy robot BLE tên '%s...': bật robot, để gần máy, tắt app OhStem đang nối" % name_prefix)
    if len(devs) > 1:
        _say("Thấy nhiều robot:")
        for i, d in enumerate(devs):
            _say("  %d. %s %s" % (i + 1, d.name, d.address))
        k = input("Chọn số: ").strip()
        dev = devs[int(k) - 1]
    else:
        dev = devs[0]
    _say("Nối %s (%s)..." % (dev.name, dev.address))
    client = BleakClient(dev)
    await client.connect()
    link = Link(client)
    await link.start()
    return client, link, dev


async def _cli(argv):
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["scan", "load", "cmd", "bundle"])
    ap.add_argument("commands", nargs="*")
    ap.add_argument("--name", default="ohstem")
    ap.add_argument("--address")
    ap.add_argument("--listen", type=float, default=5)
    a = ap.parse_args(argv)
    if a.action == "bundle":
        sys.stdout.write(build_bundle())
        return
    if a.action == "scan":
        found = await find_robot(a.name, a.address)
        for d in found:
            _say("%s %s" % (d.name, d.address))
        if not found:
            _say("không thấy robot BLE tên '%s...'" % a.name)
        return
    client, link, _ = await connect(a.name, a.address)
    try:
        if a.action == "load":
            await link.load(build_bundle())
            await link.wait_reply("bench", 30)
        for c in a.commands:
            _say(">> " + c)
            if c == "trace":
                save_trace(await link.ask_trace(30))
            else:
                await link.ask(c, 120)
        await asyncio.sleep(a.listen)
    finally:
        await client.disconnect()


if __name__ == "__main__":
    asyncio.run(_cli(sys.argv[1:]))
