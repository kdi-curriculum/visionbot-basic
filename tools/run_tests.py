"""Bộ đo Q17 trên robot thật, chạy từng bước có người đo bằng thước (docs/step1-motion-core.md, mục "Thử trên robot").

Chạy (Linux hoặc Windows, cần Python 3.9+ và `pip install bleak`):
    python tools/run_tests.py                       # hỏi pin đầy hay yếu, chạy đủ các phần
    python tools/run_tests.py --battery low --only turn,straight
    python tools/run_tests.py --no-load             # robot đã chạy bench từ lần trước (không nạp lại)

Script nạp vbot.py + bench vào RAM robot qua BLE (không ghi main.py), rồi với mỗi phép đo:
in việc cần làm, chờ Enter, chạy lệnh, in kết quả robot tự đo, hỏi số đo bằng thước, ghi ngay một dòng CSV
vào results/q17_<giờ>_<pin>.csv. Gõ s để bỏ qua một phép đo, q để dừng (file CSV vẫn giữ các dòng đã đo).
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

COLS = ["time", "battery_label", "battery_v", "section", "test", "rep", "command", "robot_result", "robot_ms",
        "robot_dist_cm", "robot_angle_deg", "wheel_l_deg", "wheel_r_deg", "gyro_ok", "still_l_ms", "still_r_ms",
        "dev_l_pct", "dev_r_pct", "ruler", "ruler_lateral_cm", "q18_limit", "q18_pass", "note"]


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


class Bench:
    def __init__(self, link, writer, fh, battery):
        self.link = link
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

    def write(self, section, test, rep, command, d, ruler=None, lateral=None, limit="", ok=None, note=""):
        row = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"), "battery_label": self.battery, "battery_v": fmt(self.bat_v),
            "section": section, "test": test, "rep": rep, "command": command,
            "robot_result": d.get("result", ""), "robot_ms": fmt(d.get("ms")), "robot_dist_cm": fmt(d.get("dist")),
            "robot_angle_deg": fmt(d.get("angle")), "wheel_l_deg": fmt(d.get("wl")), "wheel_r_deg": fmt(d.get("wr")),
            "gyro_ok": fmt(d.get("gyro")), "still_l_ms": fmt(d.get("still_l")), "still_r_ms": fmt(d.get("still_r")),
            "dev_l_pct": fmt(d.get("dev_l")), "dev_r_pct": fmt(d.get("dev_r")), "ruler": fmt(ruler),
            "ruler_lateral_cm": fmt(lateral), "q18_limit": limit,
            "q18_pass": "" if ok is None else ("dat" if ok else "KHONG DAT"), "note": note,
        }
        self.w.writerow(row)
        self.fh.flush()
        self.rows.append(row)
        if ok is not None:
            say("    Q18 (%s): %s" % (limit, "ĐẠT" if ok else "KHÔNG ĐẠT"))

    # ---------------------------------------------------------------- sections

    async def speed(self):
        say("\n=== Tốc độ 1, 2, 10, 50, 100 (Q18: tốc độ 1 và 2 không bánh nào đứng yên quá 1 giây; tốc độ 10 lệch tối đa 20%) ===")
        for sp, sec in ((1, 5), (2, 5), (10, 3), (50, 1.5), (100, 1)):
            exp = sp * CM_PER_SPEED_S * sec
            if not await wait_enter("Tốc độ %d trong %s giây (khoảng %.0f cm). Đặt robot trên sàn, phía trước trống ít nhất %.0f cm; "
                                    "dán vạch băng dính ngay dưới trục bánh để đo quãng đường." % (sp, fmt(sec), exp, exp + 20)):
                continue
            c = "time forward %s %d" % (fmt(sec), sp)
            d = await self.cmd(c, 60)
            say("    robot: %s, encoder %.1f cm, bánh trái đứng tối đa %s ms, phải %s ms, lệch tốc độ trái %s%%, phải %s%%" % (
                d.get("result"), d.get("dist", 0), fmt(d.get("still_l")), fmt(d.get("still_r")),
                fmt(d.get("dev_l")), fmt(d.get("dev_r"))))
            ruler = await ask_number("Quãng đường đo bằng thước, từ vạch tới trục bánh (cm)")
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
                d = await self.cmd(c, 60)
                say("    robot: %s, encoder %.2f cm, gyro lệch %.1f độ, %s ms" % (
                    d.get("result"), d.get("dist", 0), d.get("angle", 0), fmt(d.get("ms"))))
                ruler = await ask_number("Quãng đường đo bằng thước, từ vạch tới trục bánh (cm)")
                lateral = None
                if cm == 100:
                    lateral = await ask_number("Lệch ngang của tâm trục bánh so với đường thẳng (cm, lệch phải dương)")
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
                d = await self.cmd(c, 60)
                say("    robot: %s, gyro %.1f độ, %s ms, bánh %s/%s độ, bù trượt học được %s" % (
                    d.get("result"), d.get("angle", 0), fmt(d.get("ms")), fmt(d.get("wl")), fmt(d.get("wr")), fmt(d.get("ratio"))))
                if deg == 360:
                    dev = await ask_number("Lệch so với vạch ban đầu (độ; quay quá là dương, thiếu là âm)")
                    ruler = None if dev is None else 360 + dev
                else:
                    ruler = await ask_number("Góc đo bằng thước đo góc (độ)")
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
            d = await self.cmd(c, 30)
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
            d = await self.cmd(c, 60)
            say("    robot: %s, gyro_ok=%s (mong đợi 0), góc ước theo encoder %.1f độ" % (
                d.get("result"), fmt(d.get("gyro")), d.get("angle", 0)))
            ruler = await ask_number("Góc đo bằng thước đo góc (độ)")
            note = await ask("    Robot có in 'VisionBot: cảm biến góc hỏng (...)' không? (Enter nếu có, ghi chú nếu không): ")
            ok = d.get("gyro") == 0 and d.get("ok") == 1
            self.write("fault", "fault_%s" % kind, 1, c, d, ruler, None, "chuyển sang encoder, in cảnh báo", ok, note)
            await self.cmd("fault none", 10)
            say("    Hiệu chỉnh lại cảm biến góc: để robot đứng yên, không chạm vào.")
            await ask("    Enter khi robot đã đứng yên: ")
            await self.cmd("setup", 20)


async def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--battery", choices=["full", "low"], help="full: pin đầy khoảng 8 V; low: pin yếu khoảng 6,8 V")
    ap.add_argument("--only", help="các phần, cách nhau dấu phẩy: " + ",".join(SECTIONS))
    ap.add_argument("--name", default="ohstem", help="tên BLE của robot bắt đầu bằng (mặc định ohstem)")
    ap.add_argument("--address", help="địa chỉ BLE, nếu không muốn quét")
    ap.add_argument("--no-load", action="store_true", help="không nạp lại (robot đang chạy bench)")
    ap.add_argument("--out", default=os.path.join(ROOT, "results"))
    a = ap.parse_args(argv)
    sections = SECTIONS if not a.only else [s.strip() for s in a.only.split(",") if s.strip()]
    for s in sections:
        if s not in SECTIONS:
            ap.error("phần không có: %s" % s)
    battery = a.battery
    if not battery:
        k = (await ask("Pin đang đầy (khoảng 8 V) hay yếu (khoảng 6,8 V)? Gõ d hoặc y: ")).lower()
        battery = "low" if k.startswith("y") else "full"
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "q17_%s_%s.csv" % (time.strftime("%Y%m%d_%H%M%S"), battery))
    say("Bật robot, để gần máy (dưới 3 m), đóng app OhStem nếu đang nối với robot.")
    try:
        client, link, dev = await vbot_link.connect(a.name, a.address)
    except Exception as e:
        say("Không nối được robot: %s" % e)
        return 1
    fh = open(path, "w", newline="", encoding="utf-8-sig")  # utf-8-sig: Excel trên Windows đọc đúng tiếng Việt
    w = csv.DictWriter(fh, fieldnames=COLS)
    w.writeheader()
    b = Bench(link, w, fh, battery)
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
        say("Lần sau, khi pin còn khoảng 6,8 V, chạy lại: python tools/run_tests.py --battery low")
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
