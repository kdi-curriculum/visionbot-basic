"""Bộ đo Q17 trên robot thật, chạy từng bước có người đo bằng thước (docs/step1-motion-core.md và
docs/step2-sensors.md, mục "Thử trên robot").

Chạy (Linux hoặc Windows, cần Python 3.9+ và `pip install bleak`):
    python tools/run_tests.py                       # bước 1: hỏi pin đầy hay yếu, chạy đủ các phần
    python tools/run_tests.py --battery low --only turn,straight
    python tools/run_tests.py --step 2              # bước 2: càng, siêu âm, màu, line
    python tools/run_tests.py --step 2 --grip-port M4   # càng cắm cổng M4 (mặc định M3)
    python tools/run_tests.py --no-load             # robot đã chạy bench từ lần trước (không nạp lại)
    python tools/run_tests.py --camera              # webcam đo thay thước, mỗi lượt một video (tools/camera.py)

Script nạp vbot.py + bench vào RAM robot qua BLE (không ghi main.py), rồi với mỗi phép đo:
in việc cần làm, chờ Enter, chạy lệnh, in kết quả robot tự đo, hỏi số đo bằng thước, ghi ngay một dòng CSV
vào results/q17_<giờ>_<pin>.csv. Gõ s để bỏ qua một phép đo, q để dừng (file CSV vẫn giữ các dòng đã đo).

Với --camera [URL] (cam_live.py, mặc định http://127.0.0.1:8765; cần opencv-python-headless, numpy và file hiệu
chỉnh --camera-calib): trước và sau mỗi lượt chụp ảnh, định vị marker trên nóc robot, tự điền quãng tiến, lệch ngang,
góc quay làm số đo (Enter giữ số camera, gõ số thước để thay), quay video results/video/<giờ>_<phần>_<bài>_<lượt>.mp4.
Không có camera hay không thấy marker thì hỏi thước như cũ.

Sau mỗi lượt chạy bánh (fwd, back, turn, time), script lấy log của lượt đó (lệnh bench `trace`: ms, góc bánh trái,
phải, hướng, duty trái, phải) và lưu vào results/trace_<giờ>_<lượt>.csv; cột trace_file của CSV chính ghi tên file.
"""
import argparse
import asyncio
import csv
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vbot_link  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CM_PER_SPEED_S = 12 * math.pi * 6.5 / 360  # tốc độ 1 = 12 độ bánh/giây = 0,68 cm/giây (bánh 65 mm)
SECTIONS = ["speed", "straight", "turn", "block", "fault"]
SECTIONS2 = ["grip", "sonar", "color", "line"]
DATA_SKIP = {"result", "ms", "dist", "angle", "wl", "wr", "gyro", "still_l", "still_r", "dev_l", "dev_r", "bat"}

COLS = ["time", "robot", "battery_label", "battery_v", "section", "test", "rep", "command", "robot_result", "robot_ms",
        "robot_dist_cm", "robot_angle_deg", "wheel_l_deg", "wheel_r_deg", "gyro_ok", "still_l_ms", "still_r_ms",
        "dev_l_pct", "dev_r_pct", "ruler", "ruler_lateral_cm", "q18_limit", "q18_pass", "note", "data", "trace_file"]
# --camera: where ruler / ruler_lateral_cm came from, raw camera numbers (vbot signs: right positive), video file
CAMERA_COLS = ["ruler_source", "camera_forward_cm", "camera_lateral_cm", "camera_heading_deg", "camera_marker_err_pct",
               "camera_note", "video"]
COLS += CAMERA_COLS
TRACE_COLS = ["ms", "left_deg", "right_deg", "heading_deg", "duty_left", "duty_right"]
MOTION_CMDS = ("fwd", "back", "turn", "time")
COLOR_STEPS = [("red", "giấy đỏ"), ("green", "giấy xanh lá"), ("blue", "giấy xanh dương"), ("floor", "nền sa bàn (trắng)"),
               ("line", "vạch đen")]


def say(s=""):
    try:
        print(s, flush=True)
    except UnicodeEncodeError:
        print(s.encode("ascii", "replace").decode(), flush=True)


class Quit(Exception):
    pass


async def ask(prompt):
    s = await asyncio.to_thread(input, prompt)
    return s.strip()


async def wait_enter(what):
    say("")
    say(">>> " + what)
    s = (await ask("    Enter để chạy, s bỏ qua, q dừng: ")).lower()
    if s == "q":
        raise Quit()
    return s != "s"


async def ask_number(prompt):
    while True:
        s = await ask("    " + prompt + " (Enter nếu không đo): ")
        if not s:
            return None
        if s.lower() == "q":
            raise Quit()
        try:
            return float(s.replace(",", "."))
        except ValueError:
            say("    Không đọc được số, gõ lại (ví dụ 30,5)")


def fmt(v):
    if v is None or v == "":
        return ""
    if isinstance(v, float):
        return ("%.2f" % v).rstrip("0").rstrip(".")
    return str(v)


def fmt4(v):
    # vibration numbers (0.0061 g) need 4 decimals
    if isinstance(v, float):
        return ("%.4f" % v).rstrip("0").rstrip(".")
    return str(v)


class Bench:
    cam = None          # camera.BenchCamera with --camera
    grip_port = "M3"    # --grip-port
    _cam_run = False    # the last run() used the camera; cleared by write()
    _sources = ()

    def __init__(self, link, writer, fh, battery, robot="", trace_base=None):
        self.link = link
        self.trace_base = trace_base   # results/trace_<giờ>: + _<lượt>.csv; None: không lấy trace
        self.n_trace = 0
        self.last_trace = ""
        self.robot = robot
        self.w = writer
        self.fh = fh
        self.battery = battery
        self.bat_v = None
        self.rows = []

    async def cmd(self, text, timeout=120):
        say("    gửi: " + text)
        d = await self.link.ask(text, timeout)
        if d is None:
            say("    robot không trả lời trong %d giây" % timeout)
            return {}
        if "bat" in d and d["bat"] > 0:
            self.bat_v = d["bat"]
        return d

    async def save_trace(self):
        rows = await self.link.ask_trace(30)
        if rows is None:
            say("    không lấy được trace (bench cũ trên robot chưa có lệnh trace?): bỏ trace từ giờ")
            self.trace_base = None
            return
        self.n_trace += 1
        path = "%s_%02d.csv" % (self.trace_base, self.n_trace)
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(TRACE_COLS)
            w.writerows(rows)
        self.last_trace = os.path.basename(path)
        say("    trace: %d dòng -> %s" % (len(rows), self.last_trace))

    def write(self, section, test, rep, command, d, ruler=None, lateral=None, limit="", ok=None, note=""):
        row = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"), "robot": self.robot, "battery_label": self.battery,
            "battery_v": fmt(self.bat_v),
            "section": section, "test": test, "rep": rep, "command": command,
            "robot_result": d.get("result", ""), "robot_ms": fmt(d.get("ms")), "robot_dist_cm": fmt(d.get("dist")),
            "robot_angle_deg": fmt(d.get("angle")), "wheel_l_deg": fmt(d.get("wl")), "wheel_r_deg": fmt(d.get("wr")),
            "gyro_ok": fmt(d.get("gyro")), "still_l_ms": fmt(d.get("still_l")), "still_r_ms": fmt(d.get("still_r")),
            "dev_l_pct": fmt(d.get("dev_l")), "dev_r_pct": fmt(d.get("dev_r")), "ruler": fmt(ruler),
            "ruler_lateral_cm": fmt(lateral), "q18_limit": limit,
            "q18_pass": "" if ok is None else ("dat" if ok else "KHONG DAT"), "note": note,
            "data": " ".join("%s=%s" % (k, fmt4(v)) for k, v in d.items() if k not in DATA_SKIP),
            "trace_file": self.last_trace,
        }
        row.update(self.camera_fields())
        self.last_trace = ""
        self.w.writerow(row)
        self.fh.flush()
        self.rows.append(row)
        if ok is not None:
            say("    Q18 (%s): %s" % (limit, "ĐẠT" if ok else "KHÔNG ĐẠT"))

    # ---------------------------------------------------------------- camera (--camera, tools/camera.py)

    async def run(self, section, test, rep, text, timeout=120):
        """cmd() for one measured run; with the camera: locate before and after, one video per run."""
        self._cam_run = False
        self._sources = []
        self.last_trace = ""
        if self.cam is None:
            d = await self.cmd(text, timeout)
        else:
            await asyncio.to_thread(self.cam.begin, section, test, rep)
            try:
                d = await self.cmd(text, timeout)
            finally:
                await asyncio.to_thread(self.cam.end)
                self._cam_run = True
            say("    " + self.cam.summary())
        # the trace comes after the video stopped (sending 800 rows takes a few seconds)
        if d and self.trace_base and text.split()[0] in MOTION_CMDS:
            await self.save_trace()
        return d

    def _cam_motion(self):
        return self.cam.motion if (self.cam is not None and self._cam_run) else None

    def cam_forward(self):
        m = self._cam_motion()
        return None if m is None else round(m["forward"], 2)

    def cam_lateral(self):
        # right positive, like ruler_lateral_cm
        m = self._cam_motion()
        return None if m is None else round(-m["lateral_left"], 2)

    def cam_turn(self, direction, deg):
        # angle turned in the commanded direction, next to deg (the camera sees the heading modulo 360)
        m = self._cam_motion()
        return None if m is None else round(_camera.turned_angle(m["turn_left"], direction, deg), 2)

    async def measure(self, prompt, cam_value):
        """Ruler number; with a camera value, Enter keeps it and a typed number overrides it."""
        if cam_value is None:
            v = await ask_number(prompt)
            if v is not None:
                self._sources.append("ruler")
            return v
        while True:
            s = await ask("    %s: camera %s (Enter giữ số camera, gõ số thước để thay, - nếu không lấy): " % (
                prompt, fmt(cam_value).replace(".", ",")))
            if not s:
                self._sources.append("camera")
                return cam_value
            if s == "-":
                return None
            if s.lower() == "q":
                raise Quit()
            try:
                v = float(s.replace(",", "."))
            except ValueError:
                say("    Không đọc được số, gõ lại (ví dụ 30,5)")
                continue
            self._sources.append("ruler")
            return v

    def camera_fields(self):
        f = dict.fromkeys(CAMERA_COLS, "")
        f["ruler_source"] = "+".join(sorted(set(self._sources)))
        if self.cam is not None and self._cam_run:
            f.update(self.cam.fields())
        self._cam_run = False
        self._sources = []
        return f

    # ---------------------------------------------------------------- sections

    async def speed(self):
        say("\n=== Tốc độ 1, 2, 10, 50, 100 (Q18: tốc độ 1 và 2 không bánh nào đứng yên quá 1 giây; tốc độ 10 lệch tối đa 20%) ===")
        for sp, sec in ((1, 5), (2, 5), (10, 3), (50, 1.5), (100, 1)):
            exp = sp * CM_PER_SPEED_S * sec
            if not await wait_enter("Tốc độ %d trong %s giây (khoảng %.0f cm). Đặt robot trên sàn, phía trước trống ít nhất %.0f cm; "
                                    "dán vạch băng dính ngay dưới trục bánh để đo quãng đường." % (sp, fmt(sec), exp, exp + 20)):
                continue
            c = "time forward %s %d" % (fmt(sec), sp)
            d = await self.run("speed", "speed_%d" % sp, 1, c, 60)
            say("    robot: %s, encoder %.1f cm, bánh trái đứng tối đa %s ms, phải %s ms, lệch tốc độ trái %s%%, phải %s%%" % (
                d.get("result"), d.get("dist", 0), fmt(d.get("still_l")), fmt(d.get("still_r")),
                fmt(d.get("dev_l")), fmt(d.get("dev_r"))))
            ruler = await self.measure("Quãng đường đo bằng thước, từ vạch tới trục bánh (cm)", self.cam_forward())
            note = ""
            if sp in (1, 2):
                note = await ask("    Hai bánh có quay đều suốt lúc chạy không? (Enter nếu có, ghi chú nếu không): ")
            ok = None
            limit = ""
            if sp in (1, 2) and "still_l" in d:
                limit = "không bánh nào đứng quá 1000 ms"
                ok = d["still_l"] < 1000 and d["still_r"] < 1000
            elif sp == 10 and "dev_l" in d:
                limit = "lệch tốc độ <= 20%"
                ok = abs(d["dev_l"]) <= 20 and abs(d["dev_r"]) <= 20
                if ruler is not None:
                    want = exp
                    say("    theo thước: %.1f cm so với lý thuyết %.1f cm (%+.0f%%, gồm cả lúc tăng tốc, giảm tốc)" % (
                        ruler, want, (ruler - want) * 100 / want))
            self.write("speed", "speed_%d" % sp, 1, c, d, ruler, None, limit, ok, note)

    async def straight(self):
        say("\n=== Đi thẳng 30 cm và 100 cm, tốc độ 50 (Q18: 30 cm sai ±1 cm; 100 cm sai ±2 cm, lệch ngang tối đa 3 cm) ===")
        for cm, reps in ((30, 3), (100, 3)):
            for rep in range(1, reps + 1):
                extra = ""
                if cm == 100:
                    extra = " Căng một sợi chỉ hoặc đặt thước dài dọc hướng robot, từ tâm trục bánh ra trước, để đo lệch ngang."
                if not await wait_enter("Đi tới %d cm, lần %d/%d. Đặt robot ở vạch xuất phát (vạch dưới trục bánh), "
                                        "phía trước trống %d cm.%s" % (cm, rep, reps, cm + 20, extra)):
                    continue
                c = "fwd %d 50" % cm
                d = await self.run("straight", "forward_%d" % cm, rep, c, 60)
                say("    robot: %s, encoder %.2f cm, gyro lệch %.1f độ, %s ms" % (
                    d.get("result"), d.get("dist", 0), d.get("angle", 0), fmt(d.get("ms"))))
                ruler = await self.measure("Quãng đường đo bằng thước, từ vạch tới trục bánh (cm)", self.cam_forward())
                lateral = None
                if cm == 100:
                    lateral = await self.measure("Lệch ngang của tâm trục bánh so với đường thẳng (cm, lệch phải dương)",
                                                 self.cam_lateral())
                ok = None
                limit = "±1 cm" if cm == 30 else "±2 cm, lệch ngang <= 3 cm"
                if ruler is not None:
                    ok = abs(ruler - cm) <= (1 if cm == 30 else 2)
                    if cm == 100 and lateral is not None:
                        ok = ok and abs(lateral) <= 3
                self.write("straight", "forward_%d" % cm, rep, c, d, ruler, lateral, limit, ok)

    async def turn(self):
        say("\n=== Quay tại chỗ 90, 180, 360 độ, mỗi góc 5 lần, tốc độ 50 (Q18: 90 và 180 sai ±2 độ; 360 sai ±3 độ) ===")
        say("Cách đo: trước mỗi lần, dán một đoạn băng dính dọc cạnh thân robot (hay đặt thước thẳng sát cạnh thân) làm vạch "
            "hướng ban đầu. Sau khi quay, đặt thước đo góc ở tâm trục bánh, đo góc giữa vạch và cạnh thân robot.")
        for deg in (90, 180, 360):
            for rep in range(1, 6):
                d_name = "right" if rep % 2 else "left"
                vi = "phải" if d_name == "right" else "trái"
                if not await wait_enter("Quay %s %d độ, lần %d/5. Robot đứng yên trên sàn, xa mép sa bàn và đường ron gạch "
                                        "(bánh đa hướng hay kẹt ở ron), đã dán vạch hướng ban đầu." % (vi, deg, rep)):
                    continue
                c = "turn %s %d 50" % (d_name, deg)
                d = await self.run("turn", "turn_%d" % deg, rep, c, 60)
                say("    robot: %s, gyro %.1f độ, %s ms, bánh %s/%s độ, bù trượt học được %s" % (
                    d.get("result"), d.get("angle", 0), fmt(d.get("ms")), fmt(d.get("wl")), fmt(d.get("wr")), fmt(d.get("ratio"))))
                cam = self.cam_turn(d_name, deg)
                if deg == 360:
                    dev = await self.measure("Lệch so với vạch ban đầu (độ; quay quá là dương, thiếu là âm)",
                                             None if cam is None else round(cam - 360, 2))
                    ruler = None if dev is None else 360 + dev
                else:
                    ruler = await self.measure("Góc đo bằng thước đo góc (độ)", cam)
                lim = 3 if deg == 360 else 2
                ok = None if ruler is None else abs(ruler - deg) <= lim
                self.write("turn", "turn_%d" % deg, rep, c, d, ruler, None, "±%d độ" % lim, ok)

    async def block(self):
        say("\n=== Chặn bánh bằng tay (Q3: bánh bị chặn thì dừng sau thời gian tối đa, in lí do) ===")
        for side, vi in (("left", "trái"), ("right", "phải")):
            if not await wait_enter("Dùng tay giữ chặt bánh %s (không cho quay) trong suốt lần chạy. Robot sẽ cố đi tới 30 cm "
                                    "tốc độ 30 rồi phải tự dừng sau khoảng 2 giây." % vi):
                continue
            c = "fwd 30 30"
            d = await self.run("block", "block_%s" % side, 1, c, 30)
            say("    robot: %s sau %s ms (mong đợi blocked_%s, khoảng 2000 đến 3000 ms)" % (d.get("result"), fmt(d.get("ms")), side))
            note = await ask("    Robot có in dòng 'VisionBot: dừng vì bánh ... bị chặn' và nhả bánh không? (Enter nếu có, ghi chú nếu không): ")
            ok = str(d.get("result", "")).startswith("blocked")
            self.write("block", "block_%s" % side, 1, c, d, None, None, "dừng, in lí do", ok, note)

    async def fault(self):
        say("\n=== Giả cảm biến góc hỏng: robot phải chuyển sang quay bằng encoder và in cảnh báo ===")
        say("Lưu ý: chạy phần này sau phần quay để robot đã học hệ số bù trượt; độ chính xác khi quay bằng encoder thấp hơn, "
            "Q18 không đặt mức, chỉ ghi lại.")
        for kind, vi in (("frozen", "số đọc đứng yên"), ("weak", "số đọc chỉ còn 20%, lệch xa encoder"), ("jumpy", "số đọc nhảy")):
            if not await wait_enter("Giả hỏng kiểu '%s' (%s), rồi quay phải 90 độ. Dán vạch hướng ban đầu như phần quay." % (kind, vi)):
                continue
            await self.cmd("fault " + kind, 10)
            c = "turn right 90 50"
            d = await self.run("fault", "fault_%s" % kind, 1, c, 60)
            say("    robot: %s, gyro_ok=%s (mong đợi 0), góc ước theo encoder %.1f độ" % (
                d.get("result"), fmt(d.get("gyro")), d.get("angle", 0)))
            ruler = await self.measure("Góc đo bằng thước đo góc (độ)", self.cam_turn("right", 90))
            note = await ask("    Robot có in 'VisionBot: cảm biến góc hỏng (...)' (kiểu weak: 'cảm biến góc lệch xa ...') không? (Enter nếu có, ghi chú nếu không): ")
            ok = d.get("gyro") == 0 and d.get("ok") == 1
            self.write("fault", "fault_%s" % kind, 1, c, d, ruler, None, "chuyển sang encoder, in cảnh báo", ok, note)
            await self.cmd("fault none", 10)
            say("    Hiệu chỉnh lại cảm biến góc: để robot đứng yên, không chạm vào.")
            await ask("    Enter khi robot đã đứng yên: ")
            await self.cmd("setup", 20)

    # ---------------------------------------------------------------- step 2 (docs/step2-sensors.md)

    async def grip(self):
        say("\n=== Càng kẹp (cổng %s) tự dừng khi bị ghì (Q8, Q9: ngưỡng rung tạm 0,009 g, 2 cửa sổ 100 ms, "
            "tối đa 3,5 giây) ===" % self.grip_port)
        await self.cmd("grip port " + self.grip_port, 10)
        say("Robot đứng yên trên sàn, không chạm vào robot trong lúc càng chạy (tay chạm làm rung, sai số đo).")
        steps = [("open", "mở", "Càng có mở hết không"), ("close", "đóng", "Càng có khép hết không"),
                 ("open", "mở", "Càng có mở hết không"), ("open", "mở lần nữa (đang mở: chỉ siết một nhịp)", "Càng có đứng yên, chỉ siết nhẹ không"),
                 ("close", "đóng", "Càng có khép hết không"), ("close", "đóng lần nữa (đang khép: chỉ siết một nhịp)", "Càng có chỉ siết nhẹ không")]
        for rep, (act, vi, q) in enumerate(steps, 1):
            if not await wait_enter("Càng: %s (bước %d/%d)." % (vi, rep, len(steps))):
                continue
            c = "grip " + act
            d = await self.run("grip", "grip_%s" % act, rep, c, 20)
            say("    robot: %s sau %s ms; rung khi chạy %s..%s g (giữa %s), 2 cửa sổ cuối %s g" % (
                d.get("result"), fmt(d.get("grip_ms")), fmt(d.get("vib_run_min")), fmt(d.get("vib_run_max")),
                fmt(d.get("vib_run_med")), fmt(d.get("vib_end"))))
            note = await ask("    %s? (Enter nếu đúng, ghi chú nếu không): " % q)
            want = ("nudge",) if "lần nữa" in vi else ("gripped",)
            ok = d.get("result") in want and not note
            self.write("grip", "grip_%s" % act, rep, c, d, None, None, "kết quả %s, người xem thấy đúng" % "/".join(want), ok, note)
        if await wait_enter("Kẹp vật: mở càng, đặt một vật nhỏ (hộp giấy, khối gỗ) giữa hai càng, rồi đóng."):
            await self.cmd("grip open", 20)
            await ask("    Đặt vật giữa hai càng rồi Enter: ")
            c = "grip close"
            d = await self.run("grip", "grip_object", 1, c, 20)
            say("    robot: %s sau %s ms, 2 cửa sổ cuối %s g" % (d.get("result"), fmt(d.get("grip_ms")), fmt(d.get("vib_end"))))
            note = await ask("    Càng có giữ chặt vật và tự tắt (hết tiếng kêu) không? (Enter nếu có, ghi chú nếu không): ")
            ok = d.get("result") == "gripped" and not note
            self.write("grip", "grip_object", 1, c, d, None, None, "giữ vật, tự tắt", ok, note)
        say("    Q17: đo phần càng trên ít nhất 2 robot (cột robot trong CSV ghi tên BLE).")

    async def sonar(self):
        say("\n=== Siêu âm: tự dò chân, đo vật cách 10, 30, 50 cm (Q11; Q18 chưa đặt mức, chỉ ghi lại) ===")
        if await wait_enter("Dò chân siêu âm từ đầu (bỏ qua cặp chân đã lưu). Không cần đặt vật."):
            c = "sonar probe"
            d = await self.cmd(c, 20)
            say("    robot: chân Trig/Echo %s, dò %s ms (thử %s)" % (d.get("pins"), fmt(d.get("probe_ms")), d.get("log")))
            ok = d.get("pins") not in (None, "none")
            self.write("sonar", "sonar_probe", 1, c, d, None, None, "tìm thấy chân", ok)
        for cm in (10, 30, 50):
            if not await wait_enter("Đặt vật phẳng (hộp, quyển sách dựng đứng) vuông góc với hướng robot, mặt vật cách mặt "
                                    "cảm biến siêu âm %d cm." % cm):
                continue
            c = "sonar read 5"
            d = await self.cmd(c, 20)
            say("    robot: %s cm (5 lần: %s..%s, hỏng %s)" % (fmt(d.get("cm")), fmt(d.get("min")), fmt(d.get("max")), fmt(d.get("bad"))))
            ruler = await ask_number("Khoảng cách thật đo bằng thước, mặt cảm biến tới vật (cm, Enter nếu đúng %d)" % cm)
            if ruler is None:
                ruler = float(cm)
            self.write("sonar", "sonar_%d" % cm, 1, c, d, ruler, None, "", None)

    async def color(self):
        say("\n=== Màu: học đỏ, xanh lá, xanh dương, nền, vạch rồi kiểm lại (Q12; ngưỡng so màu mặc định) ===")
        say("Đèn trắng của cảm biến line tự bật. Đặt robot để cảm biến màu (dưới thân, cạnh hàng mắt line) nằm giữa mảnh màu.")
        for name, vi in COLOR_STEPS:
            if not await wait_enter("Học màu: đặt cảm biến màu lên %s." % vi):
                continue
            c = "color learn " + name
            d = await self.cmd(c, 10)
            say("    robot: R/G/B %s, tỉ lệ %s, tổng %s, gần màu có sẵn: %s" % (d.get("rgb"), d.get("chroma"), fmt(d.get("sum")), d.get("builtin")))
            self.write("color", "color_learn_%s" % name, 1, c, d, None, None, "", None)
        say("Kiểm lại: đặt lần lượt lên từng màu, robot so với các màu vừa học và với 3 màu có sẵn.")
        for name, vi in COLOR_STEPS:
            if not await wait_enter("Kiểm màu: đặt cảm biến màu lên %s (lệch chỗ cũ một chút)." % vi):
                continue
            c = "color check"
            d = await self.cmd(c, 10)
            want_rgb = name if name in ("red", "green", "blue") else "none"
            say("    robot: khớp màu đã học: %s; khớp màu có sẵn: %s (mong đợi %s và %s)" % (d.get("match"), d.get("rgb_match"), name, want_rgb))
            ok = d.get("match") == name and d.get("rgb_match") == want_rgb
            self.write("color", "color_check_%s" % name, 1, c, d, None, None, "chỉ khớp đúng màu", ok)

    async def line(self):
        say("\n=== Line 5 mắt: đọc từng mắt trên nền và trên vạch, đèn trắng tắt và bật (Q10; ngưỡng analog 3000) ===")
        for where, vi, want in (("floor", "cả 5 mắt nằm trên nền trắng", "0/0/0/0/0"),
                                ("line", "cả 5 mắt nằm trên vạch đen (đặt robot ngang vạch)", "1/1/1/1/1")):
            if not await wait_enter("Line: đặt robot để %s." % vi):
                continue
            for led in (0, 1):
                c = "line led %d" % led
                d = await self.cmd(c, 10)
                say("    robot (đèn trắng %s): số đo %s, thấy vạch %s (mong đợi %s)" % (
                    "bật" if led else "tắt", d.get("raw"), d.get("dig"), want))
                ok = d.get("dig") == want
                self.write("line", "line_%s_led%d" % (where, led), 1, c, d, None, None, "đúng cả 5 mắt", ok)
        note = await ask("    Ghi chú về sàn, vạch (loại giấy, băng dính; Enter nếu không): ")
        if note:
            self.write("line", "line_note", 1, "", {}, None, None, "", None, note)


_camera = None


def open_camera(url, calib, video_dir):
    """camera.BenchCamera, or None (ruler only) when OpenCV, the calibration or the webcam is missing."""
    global _camera
    try:
        import camera as _camera  # noqa: E402  (tools/camera.py, needs opencv-python-headless and numpy)
    except ImportError as e:
        say("Camera: không nạp được tools/camera.py (%s; pip install opencv-python-headless numpy). Đo bằng thước." % e)
        return None
    return _camera.open_bench_camera(url, calib, video_dir, say)


async def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--battery", choices=["full", "low"], help="full: pin đầy khoảng 8 V; low: pin yếu khoảng 6,8 V")
    ap.add_argument("--step", type=int, choices=[1, 2], default=1, help="1: chuyển động (mặc định); 2: càng, siêu âm, màu, line")
    ap.add_argument("--grip-port", choices=["M1", "M2", "M3", "M4"], default="M3", help="cổng động cơ càng (mặc định M3)")
    ap.add_argument("--only", help="các phần, cách nhau dấu phẩy: " + ",".join(SECTIONS + SECTIONS2))
    ap.add_argument("--name", default="ohstem", help="tên BLE của robot bắt đầu bằng (mặc định ohstem)")
    ap.add_argument("--address", help="địa chỉ BLE, nếu không muốn quét")
    ap.add_argument("--no-load", action="store_true", help="không nạp lại (robot đang chạy bench)")
    ap.add_argument("--out", default=os.path.join(ROOT, "results"))
    ap.add_argument("--camera", nargs="?", const="http://127.0.0.1:8765", metavar="URL",
                    help="webcam cam_live.py đo thay thước, quay video mỗi lượt (mặc định http://127.0.0.1:8765)")
    ap.add_argument("--camera-calib", help="file hiệu chỉnh camera (mặc định results/camera_calib.json)")
    a = ap.parse_args(argv)
    default = SECTIONS2 if a.step == 2 else SECTIONS
    sections = default if not a.only else [s.strip() for s in a.only.split(",") if s.strip()]
    for s in sections:
        if s not in SECTIONS + SECTIONS2:
            ap.error("phần không có: %s" % s)
    battery = a.battery
    if not battery:
        k = (await ask("Pin đang đầy (khoảng 8 V) hay yếu (khoảng 6,8 V)? Gõ d hoặc y: ")).lower()
        battery = "low" if k.startswith("y") else "full"
    os.makedirs(a.out, exist_ok=True)
    step2 = all(s in SECTIONS2 for s in sections)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = os.path.join(a.out, "q17%s_%s_%s.csv" % ("s2" if step2 else "", stamp, battery))
    cam = open_camera(a.camera, a.camera_calib, os.path.join(a.out, "video")) if a.camera else None
    say("Bật robot, để gần máy (dưới 3 m), đóng app OhStem nếu đang nối với robot.")
    try:
        client, link, dev = await vbot_link.connect(a.name, a.address)
    except Exception as e:
        say("Không nối được robot: %s" % e)
        return 1
    fh = open(path, "w", newline="", encoding="utf-8-sig")  # utf-8-sig: Excel trên Windows đọc đúng tiếng Việt
    w = csv.DictWriter(fh, fieldnames=COLS)
    w.writeheader()
    b = Bench(link, w, fh, battery, getattr(dev, "name", "") or "", os.path.join(a.out, "trace_" + stamp))
    b.cam = cam
    b.grip_port = a.grip_port
    try:
        if not a.no_load:
            say("Nạp lõi chuyển động vào RAM robot (không ghi main.py; tắt robot là mất)...")
            await link.load(vbot_link.build_bundle())
            if await link.wait_reply("bench", 30) is None:
                say("Không thấy robot báo bench=ready. Xem các dòng 'robot:' ở trên để biết lỗi.")
                return 1
        d = await b.cmd("bat", 10)
        say("Pin: %s V (%s)" % (fmt(d.get("bat")), battery))
        if battery == "full" and d.get("bat", 99) < 7.5:
            say("Chú ý: pin dưới 7,5 V mà đang ghi là pin đầy.")
        if battery == "low" and d.get("bat", 0) > 7.2:
            say("Chú ý: pin trên 7,2 V mà đang ghi là pin yếu.")
        await wait_enter("Hiệu chỉnh cảm biến góc: đặt robot trên sàn, không chạm vào trong khoảng 2 giây.")
        d = await b.cmd("setup", 20)
        say("    gyro=%s, bias=%s" % (fmt(d.get("gyro")), fmt(d.get("bias"))))
        for s in sections:
            await getattr(b, s)()
        say("\nXong các phần: %s." % ", ".join(sections))
    except (Quit, KeyboardInterrupt):
        say("\nDừng theo yêu cầu.")
        try:
            await link.send("stop")
        except Exception:
            pass
    finally:
        try:
            d = await link.ask("bat", 5)
            if d:
                say("Pin cuối: %s V" % fmt(d.get("bat")))
        except Exception:
            pass
        fh.close()
        await client.disconnect()
    n_ok = sum(1 for r in b.rows if r["q18_pass"] == "dat")
    n_bad = sum(1 for r in b.rows if r["q18_pass"] == "KHONG DAT")
    say("Đã ghi %d dòng vào %s (Q18: %d đạt, %d không đạt, còn lại chưa có số đo)." % (len(b.rows), path, n_ok, n_bad))
    if battery == "full":
        say("Lần sau, khi pin còn khoảng 6,8 V, chạy lại với --battery low (thêm --step 2 cho phần càng).")
    return 0


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(encoding="utf-8")
        except Exception:
            pass
    try:
        sys.exit(asyncio.run(main(sys.argv[1:])))
    except KeyboardInterrupt:
        sys.exit(1)
