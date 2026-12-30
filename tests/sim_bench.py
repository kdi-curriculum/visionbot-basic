"""End-to-end check of tools/run_tests.py + tools/robot_bench.py without a robot.

Run: nice -n 10 python3 tests/sim_bench.py

The robot side (robot_bench.py with vbot.py) runs on the simulation of tests/sim_motion.py; BLE is replaced
by an in-process link; the person at the ruler is replaced by scripted answers. Checks that every Q17 step
runs, the CSV has one row per measurement and the Q18 verdicts follow the typed numbers.
"""
import asyncio
import builtins
import csv
import glob
import os
import shutil
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import sim_motion as S  # noqa: E402  (patches time/asyncio, fakes driver and gyro)
import fake_machine as F  # noqa: E402
import vbot_link  # noqa: E402
import run_tests  # noqa: E402


class FakeBle:
    def __init__(self):
        self._received_msg = None
        self.host = None

    def send(self, s):
        self.host._on(None, b"\x15" + s.encode())


class FakeClient:
    async def disconnect(self):
        pass


class FakeLink(vbot_link.Link):
    def __init__(self, ble):
        super().__init__(FakeClient(), echo=False)
        self.ble = ble
        ble.host = self

    async def load(self, code):
        compile(code, "bundle", "exec")  # the real bundle must at least compile
        ns = {"__name__": "bench"}
        ns.update({k: getattr(S.vbot, k) for k in dir(S.vbot) if not k.startswith("__")})
        ns.update({k: getattr(S.vbot_sensors, k) for k in dir(S.vbot_sensors) if not k.startswith("__")})
        ns["robot"] = S.vbot.VisionBot()
        src = open(os.path.join(ROOT, "tools", "robot_bench.py"), encoding="utf-8").read()
        exec(compile(src, "robot_bench.py", "exec"), ns)
        self.robot = ns["robot"]

    async def send(self, text):
        self.ble._received_msg = ("string", None, text)


def main():
    ble = FakeBle()
    sys.modules["ble"] = types.SimpleNamespace(ble=ble)
    sys.modules["yolo_uno"] = types.SimpleNamespace(run_loop=lambda coro: asyncio.get_event_loop().create_task(coro))
    S.new_robot()  # fresh plant
    link = FakeLink(ble)

    async def fake_connect(name, address):
        await asyncio.sleep(0)
        return FakeClient(), link, types.SimpleNamespace(name="ohstem-sim", address="00:00")

    vbot_link.connect = fake_connect

    # scripted person: Enter for every step, numbers for the ruler (one bad 30 cm, one bad 90 deg)
    answers = {
        "Quãng đường đo bằng thước": iter(["2,5", "5", "20", "50", "68", "30,2", "31,5", "29,8", "100,5", "99", "98,5"]),
        "Lệch ngang": iter(["1", "-2", "4"]),
        "Góc đo bằng thước đo góc": iter(["90", "93", "89", "91", "90", "180", "181", "179", "180", "178", "90", "88", "92"]),
        "Lệch so với vạch ban đầu": iter(["1", "-2", "0", "3,5", "1"]),
    }
    asked = []

    said = []
    orig_say = run_tests.say

    def say(x=""):
        said.append(x)
        orig_say(x)

    run_tests.say = say

    def fake_input(prompt=""):
        asked.append(prompt)
        if "Enter để chạy" in prompt:
            last = said[-1] if said else ""
            S.PLANT.blocked = ["giữ chặt bánh trái" in last, "giữ chặt bánh phải" in last]
        for key, it in answers.items():
            if key in prompt:
                return next(it, "")
        return ""

    builtins.input = fake_input
    out = os.path.join("/dev/shm", "vbot_sim_bench")
    shutil.rmtree(out, ignore_errors=True)
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    rc = loop.run_until_complete(asyncio.wait_for(run_tests.main(["--battery", "full", "--out", out]), 3600))
    files = glob.glob(os.path.join(out, "q17_*.csv"))
    assert rc == 0 and len(files) == 1, (rc, files)
    rows = list(csv.DictReader(open(files[0], encoding="utf-8-sig")))
    by = {}
    for r in rows:
        by.setdefault(r["test"], []).append(r)
    want = {"speed_1": 1, "speed_2": 1, "speed_10": 1, "speed_50": 1, "speed_100": 1, "forward_30": 3, "forward_100": 3,
            "turn_90": 5, "turn_180": 5, "turn_360": 5, "block_left": 1, "block_right": 1,
            "fault_frozen": 1, "fault_weak": 1, "fault_jumpy": 1}
    got = {k: len(v) for k, v in by.items()}
    assert got == want, got
    q = [r["q18_pass"] for r in by["forward_30"]]
    assert q == ["dat", "KHONG DAT", "dat"], q
    q = [r["q18_pass"] for r in by["forward_100"]]
    assert q == ["dat", "dat", "KHONG DAT"], q   # third: lateral 4 cm
    q = [r["q18_pass"] for r in by["turn_90"]]
    assert q == ["dat", "KHONG DAT", "dat", "dat", "dat"], q
    q = [r["q18_pass"] for r in by["turn_360"]]
    assert q == ["dat", "dat", "dat", "KHONG DAT", "dat"], q
    for t in ("speed_1", "speed_2", "speed_10"):
        assert by[t][0]["q18_pass"] == "dat", (t, by[t][0])
    for t in ("block_left", "block_right"):
        assert by[t][0]["robot_result"] == "blocked_" + t.split("_")[1], by[t][0]
        assert by[t][0]["q18_pass"] == "dat"
    for t in ("fault_frozen", "fault_weak", "fault_jumpy"):
        assert by[t][0]["gyro_ok"] == "0" and by[t][0]["q18_pass"] == "dat", by[t][0]
    for r in rows:
        assert r["battery_v"] != "" and r["robot_result"] != "", r
    # every wheel run has its trace file (lệnh bench "trace"), with the samples of that run
    for r in rows:
        assert r["trace_file"].startswith("trace_"), r
        tr = list(csv.DictReader(open(os.path.join(out, r["trace_file"]), encoding="utf-8")))
        assert len(tr) >= 5 and set(tr[0]) == set(run_tests.TRACE_COLS), (r["test"], len(tr))
    tr = list(csv.DictReader(open(os.path.join(out, by["speed_1"][0]["trace_file"]), encoding="utf-8")))
    assert 90 <= len(tr) <= 110 and float(tr[-1]["left_deg"]) - float(tr[0]["left_deg"]) > 40, len(tr)
    n_tr = len(glob.glob(os.path.join(out, "trace_*.csv")))
    assert n_tr == len(rows), (n_tr, len(rows))
    print("PASS sim_bench bước 1: %d dòng CSV, %d câu hỏi, file %s" % (len(rows), len(asked), files[0]))
    for t in ("speed_1", "speed_10", "forward_30", "turn_90", "turn_360", "block_left", "fault_weak"):
        r = by[t][0]
        print("  %-13s %-12s robot %s cm / %s độ, %s ms, still %s/%s, dev %s/%s" % (
            t, r["robot_result"], r["robot_dist_cm"], r["robot_angle_deg"], r["robot_ms"], r["still_l_ms"],
            r["still_r_ms"], r["dev_l_pct"], r["dev_r_pct"]))
    return step2(loop, link, said, out)


def _surface(name, total=15000):
    for n, cr, cg, cb in S.vbot_sensors.BUILTIN:
        if n == name:
            return (int(cr * total), int(cg * total), int(cb * total))


def step2(loop, link, said, out):
    for t in asyncio.all_tasks(loop):   # the step 1 bench loop would still read the BLE messages
        t.cancel()
    loop.run_until_complete(asyncio.sleep(0.01))
    S.new_robot()
    F.WORLD.sonar_pins = (17, 10)  # plugged reversed: the probe must still find it
    asked = []
    surfaces = {"giấy đỏ": _surface("red"), "giấy xanh lá": _surface("green"), "giấy xanh dương": _surface("blue"),
                "nền sa bàn": _surface("white"), "vạch đen": (900, 1000, 800)}

    def fake_input(prompt=""):
        asked.append(prompt)
        last = said[-1] if said else ""
        if "Enter để chạy" in prompt:
            for key, srf in surfaces.items():
                if "lên " + key in last:
                    F.WORLD.surface = srf
            if "nằm trên nền" in last:
                F.WORLD.line_raw = [3900, 3920, 3880, 3910, 3930]
            if "nằm trên vạch" in last:
                F.WORLD.line_raw = [1500, 2100, 1800, 1600, 2300]
            for cm in (10, 30, 50):
                if "cảm biến siêu âm %d cm" % cm in last:
                    F.WORLD.sonar_cm = cm + 0.4
        if "Đặt vật giữa hai càng" in prompt:
            S.PLANT.grip_object = 0.4
        return ""

    builtins.input = fake_input
    shutil.rmtree(out, ignore_errors=True)
    rc = loop.run_until_complete(asyncio.wait_for(run_tests.main(["--battery", "full", "--step", "2", "--out", out]), 3600))
    files = glob.glob(os.path.join(out, "q17s2_*.csv"))
    assert rc == 0 and len(files) == 1, (rc, files)
    rows = list(csv.DictReader(open(files[0], encoding="utf-8-sig")))
    by = {}
    for r in rows:
        by.setdefault(r["test"], []).append(r)
    want = {"grip_open": 3, "grip_close": 3, "grip_object": 1, "sonar_probe": 1, "sonar_10": 1, "sonar_30": 1,
            "sonar_50": 1, "line_floor_led0": 1, "line_floor_led1": 1, "line_line_led0": 1, "line_line_led1": 1}
    for name in ("red", "green", "blue", "floor", "line"):
        want["color_learn_" + name] = 1
        want["color_check_" + name] = 1
    got = {k: len(v) for k, v in by.items()}
    assert got == want, got
    bad = [(r["test"], r["robot_result"], r["data"]) for r in rows if r["q18_pass"] == "KHONG DAT"]
    assert not bad, bad
    assert "pins=17/10" in by["sonar_probe"][0]["data"], by["sonar_probe"][0]
    for cm in (10, 30, 50):
        r = by["sonar_%d" % cm][0]
        got_cm = float(r["data"].split("cm=")[1].split()[0])
        assert abs(got_cm - cm - 0.4) < 0.5 and r["ruler"] == str(cm), r
    assert [r["robot_result"] for r in by["grip_open"]] == ["done", "done", "done"], by["grip_open"]
    for r in by["grip_open"] + by["grip_close"] + by["grip_object"]:   # 2 seconds each, also the same again
        assert 2000 <= float(r["data"].split("grip_ms=")[1].split()[0]) <= 2100, r
    assert all(r["robot"] == "ohstem-sim" for r in rows)
    print("PASS sim_bench bước 2: %d dòng CSV, %d câu hỏi, file %s" % (len(rows), len(asked), files[0]))
    for t in ("grip_open", "grip_object", "sonar_probe", "sonar_30", "color_check_green", "line_line_led1"):
        r = by[t][0]
        print("  %-18s %-8s %s ms  %s" % (t, r["robot_result"], r["robot_ms"], r["data"][:110]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
