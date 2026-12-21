"""Checks of tools/camera.py and the --camera path of tools/run_tests.py on saved webcam images (no webcam, no robot).

Run: nice -n 10 uv run -q --with opencv-python-headless --with numpy python3 tests/sim_camera.py [test_name ...]

tests/data: frames of the ANYKA webcam on the server, 21/12/2026 (recompressed to JPEG quality 85, < 300 KB each)
and the calibration made from calib.jpg that evening (f 1425, k1 -0.40):
  calib.jpg                       tape square, robot inside
  s10_before.jpg, s10_after.jpg   "time forward 3 10": encoder 21.0 cm, camera 23.6 cm (docs/gearbox.md)
  back20_before.jpg, back20_after.jpg   "back 20 30": encoder -19.8 cm, camera -20.4 cm
"""
import asyncio
import csv
import io
import math
import os
import shutil
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DATA = os.path.join(HERE, "data")
sys.path.insert(0, os.path.join(ROOT, "tools"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import camera as C  # noqa: E402

CALIB = os.path.join(DATA, "camera_calib.json")


def img(name):
    return cv2.imread(os.path.join(DATA, name))


def near(a, b, tol):
    return abs(a - b) <= tol


# ---------------------------------------------------------------- camera model, locating

def t_locate_samples():
    cam = C.Camera.load(CALIB)
    b, a = C.locate(cam, img("s10_before.jpg")), C.locate(cam, img("s10_after.jpg"))
    assert b and a, (b, a)
    # numbers of Claude's run with the vision-bot localize.py on the original frames
    assert near(b["x"], 19.1, 0.3) and near(b["y"], 28.4, 0.3), b
    assert near(a["x"], 42.7, 0.3) and near(a["y"], 29.8, 0.3), a
    m = C.delta(b, a)
    assert near(m["forward"], 23.6, 0.3), m
    assert abs(m["lateral_left"]) < 1.0, m
    # heading: recompressing the far frame moved it by 1.4 deg (marker is ~43 px wide there)
    assert abs(m["turn_left"]) < 4, m
    bb, ba = C.locate(cam, img("back20_before.jpg")), C.locate(cam, img("back20_after.jpg"))
    mb = C.delta(bb, ba)
    assert near(mb["forward"], -20.4, 0.4), mb
    return "s10 tiến %.2f cm (encoder 21,0), lùi 20: %.2f cm (encoder -19,8)" % (m["forward"], mb["forward"])


def t_scaled_frame():
    # video frames are 1280x720: locate() scales them back to the calibrated 1920x1080
    cam = C.Camera.load(CALIB)
    full = img("s10_before.jpg")
    p = C.locate(cam, cv2.resize(full, (1280, 720)))
    q = C.locate(cam, full)
    assert p and near(p["x"], q["x"], 0.3) and near(p["y"], q["y"], 0.3), (p, q)
    return "khung 1280x720 lệch %.2f cm" % math.hypot(p["x"] - q["x"], p["y"] - q["y"])


def t_no_marker():
    cam = C.Camera.load(CALIB)
    blank = np.full((1080, 1920, 3), 200, np.uint8)
    assert C.locate(cam, blank) is None
    assert C.locate(cam, None) is None
    return "ảnh không có marker: None"


def t_marker_scale_check():
    cam = C.Camera.load(CALIB)
    errs = []
    for n in ("calib.jpg", "s10_before.jpg", "s10_after.jpg", "back20_before.jpg", "back20_after.jpg"):
        p = C.locate(cam, img(n))
        assert p, n
        assert abs(p["marker_err_pct"]) <= 3.0 and not C.scale_warning(p), (n, p)
        errs.append(p["marker_err_pct"])
    # a wrong marker height scales every side: with the face assumed on the floor the sides read ~10% long
    p = C.locate(cam, img("s10_before.jpg"), marker_height=0.0)
    assert p["marker_err_pct"] > 3.0 and C.scale_warning(p) and "warning" in p, p
    return "cạnh marker lệch %s%% (đạt); giả độ cao 0 cm: %+.1f%%, có cảnh báo" % (
        "/".join("%+.1f" % e for e in errs), p["marker_err_pct"])


def t_calibrate():
    ref = C.Camera.load(CALIB)
    # rough guesses: the stored corners mapped back to the raw image, then moved by up to 12 px
    g = np.float64(ref.corners)
    pts = np.column_stack([(g[:, 0] - C.CX) / ref.f, (g[:, 1] - C.CY) / ref.f, np.ones(4)])
    raw = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), ref.K, ref.D)[0].reshape(-1, 2)
    guess = (raw + np.float64([[8, -6], [-12, 5], [6, 10], [-9, -7]])).tolist()
    tmp = tempfile.mkdtemp(dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
    try:
        src = os.path.join(tmp, "calib.jpg")
        shutil.copy(os.path.join(DATA, "calib.jpg"), src)
        out = os.path.join(tmp, "calib.json")
        j = C.calibrate(src, guess, ref.f, out, log=lambda s: None)
        assert os.path.exists(os.path.join(tmp, "calib_calib.jpg"))
        new = C.Camera.load(out)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    assert near(j["k1"], ref.k1, 0.03), (j["k1"], ref.k1)
    d = max(float(np.linalg.norm(np.float64(p) - q)) for p, q in zip(new.corners, g))
    assert d < 4.0, d
    p, q = C.locate(new, img("s10_after.jpg")), C.locate(ref, img("s10_after.jpg"))
    assert near(p["x"], q["x"], 0.3) and near(p["y"], q["y"], 0.3), (p, q)
    return "k1 %.2f, góc lệch tối đa %.1f px so với hiệu chỉnh gốc" % (j["k1"], d)


def t_turned_angle():
    # camera heading is CCW positive; vbot turns right positive
    assert C.vbot_turn_deg(10) == -10
    assert near(C.turned_angle(88.5, "left", 90), 88.5, 1e-9)
    assert near(C.turned_angle(-91.0, "right", 90), 91.0, 1e-9)
    assert near(C.turned_angle(-179.0, "left", 180), 181.0, 1e-9)    # wrapped: 181 deg left reads -179
    assert near(C.turned_angle(178.0, "right", 180), 182.0, 1e-9)
    assert near(C.turned_angle(-5.0, "right", 360), 365.0, 1e-9)     # 360 right, 5 deg too far
    assert near(C.turned_angle(-2.0, "left", 360), 358.0, 1e-9)
    m = C.delta({"x": 0, "y": 0, "heading": 90}, {"x": -1, "y": 10, "heading": 80})
    assert near(m["forward"], 10, 1e-9) and near(m["lateral_left"], 1, 1e-9) and near(m["turn_left"], -10, 1e-9), m
    return "đổi dấu, quấn góc 180/360 đúng"


# ---------------------------------------------------------------- BenchCamera, run_tests --camera

class FakeWebcam:
    """grab_fn for BenchCamera: frames from one image until switch(), like a webcam over a robot that moved."""

    def __init__(self, first, fail=False):
        self.frame = first
        self.fail = fail
        self.calls = 0

    def switch(self, frame):
        self.frame = frame

    def __call__(self, url, timeout=3.0):
        self.calls += 1
        if self.fail:
            raise OSError("connection refused")
        time.sleep(0.01)
        return self.frame


def _bench_camera(tmp, webcam):
    return C.BenchCamera("http://fake", C.Camera.load(CALIB), tmp, say=lambda s: None, settle_s=0.0, tail_s=0.3,
                         grab_fn=webcam)


def t_bench_camera_video():
    tmp = tempfile.mkdtemp(dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
    try:
        cam = _bench_camera(tmp, FakeWebcam(img("s10_before.jpg")))
        cam.begin("speed", "speed_10", 1)
        time.sleep(0.3)
        cam.grab.switch(img("s10_after.jpg"))
        m = cam.end()
        assert m and near(m["forward"], 23.6, 0.3), m
        f = cam.fields()
        assert f["video"].endswith("_speed_speed_10_1.mp4"), f
        assert near(float(f["camera_forward_cm"]), 23.6, 0.3), f
        assert f["camera_marker_err_pct"] and not f["camera_note"], f
        path = os.path.join(tmp, f["video"])
        v = cv2.VideoCapture(path)
        n = int(v.get(cv2.CAP_PROP_FRAME_COUNT))
        size = (int(v.get(cv2.CAP_PROP_FRAME_WIDTH)), int(v.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        v.release()
        assert size == C.VIDEO_SIZE and n >= 8, (size, n)
        assert "tiến 23" in cam.summary(), cam.summary()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return "video %dx%d, %d khung trong khoảng 0,6 giây; %s" % (size[0], size[1], n, cam.summary())


def t_bench_camera_missing():
    tmp = tempfile.mkdtemp(dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
    try:
        blank = np.full((1080, 1920, 3), 200, np.uint8)
        cam = _bench_camera(tmp, FakeWebcam(img("s10_before.jpg")))
        cam.begin("turn", "turn_90", 2)
        cam.grab.switch(blank)
        assert cam.end() is None
        f = cam.fields()
        assert f["camera_forward_cm"] == "" and "sau: không thấy marker" in f["camera_note"], f
        down = _bench_camera(tmp, FakeWebcam(None, fail=True))
        down.begin("turn", "turn_90", 3)
        assert down.end() is None and "không lấy được ảnh camera" in down.fields()["camera_note"], down.fields()
        assert C.open_bench_camera("http://fake", CALIB, tmp, say=lambda s: None) is None   # no webcam at that URL
        assert C.open_bench_camera("http://fake", os.path.join(tmp, "none.json"), tmp, say=lambda s: None) is None
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return "không thấy marker, không có webcam, thiếu hiệu chỉnh: quay về thước"


class FakeLink:
    def __init__(self, replies):
        self.replies = list(replies)

    async def ask(self, text, timeout):
        return self.replies.pop(0)


def _scripted(answers):
    q = list(answers)

    async def ask(prompt):
        return q.pop(0) if q else ""
    return ask, q


def t_run_tests_speed_with_camera():
    """speed section through run_tests.Bench: camera value by default, a typed ruler number overrides it."""
    import run_tests as RT
    RT.say = lambda s="": None
    RT._camera = C
    tmp = tempfile.mkdtemp(dir="/dev/shm" if os.path.isdir("/dev/shm") else None)
    try:
        before, after = img("s10_before.jpg"), img("s10_after.jpg")
        webcam = FakeWebcam(before)
        cam = _bench_camera(tmp, webcam)
        cam.tail_s = 0.05
        end = cam.end

        def end_and_reset():   # robot moved: show "after" for the end snapshot, "before" for the next run
            webcam.switch(after)
            try:
                return end()
            finally:
                webcam.switch(before)
        cam.end = end_and_reset
        kq = {"result": "done", "ms": 3170, "dist": 21.0, "angle": 0.9, "wl": 373, "wr": 369, "gyro": 1,
              "still_l": 100, "still_r": 50, "dev_l": -1.4, "dev_r": -1.5, "bat": 7.5}
        fh = io.StringIO()
        w = csv.DictWriter(fh, fieldnames=RT.COLS)
        w.writeheader()
        b = RT.Bench(FakeLink([dict(kq) for _ in range(5)]), w, fh, "full", "ohstem-test")
        b.cam = cam
        # speed 1: Enter, keep camera, note; speed 2: Enter, type 6,9, note; 10: keep; 50: "-" (no number); 100: keep
        ask, left = _scripted(["", "", "", "", "6,9", "", "", "", "", "-", "", ""])
        RT.ask = ask
        asyncio.run(b.speed())
        assert not left, left
        rows = list(csv.DictReader(io.StringIO(fh.getvalue())))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    assert [r["test"] for r in rows] == ["speed_1", "speed_2", "speed_10", "speed_50", "speed_100"], rows
    r1, r2, r10, r50 = rows[0], rows[1], rows[2], rows[3]
    assert near(float(r1["ruler"]), 23.6, 0.3) and r1["ruler_source"] == "camera", r1
    assert r2["ruler"] == "6.9" and r2["ruler_source"] == "ruler", r2
    assert near(float(r2["camera_forward_cm"]), 23.6, 0.3), r2   # raw camera number kept next to the override
    assert r50["ruler"] == "" and r50["ruler_source"] == "", r50
    assert all(r["video"].endswith("_speed_%s_1.mp4" % r["test"]) for r in rows), [r["video"] for r in rows]
    assert r10["q18_pass"] == "dat", r10
    return "5 dòng: camera điền sẵn, gõ thước đè được, '-' bỏ số, mỗi dòng một video"


def t_run_tests_without_camera():
    import run_tests as RT
    RT.say = lambda s="": None
    fh = io.StringIO()
    w = csv.DictWriter(fh, fieldnames=RT.COLS)
    w.writeheader()
    b = RT.Bench(FakeLink([{"result": "done", "dist": 30.2, "angle": 0.5, "ms": 1500}] * 3), w, fh, "full")
    ask, left = _scripted(["30,4"])
    RT.ask = ask

    async def one():
        d = await b.run("straight", "forward_30", 1, "fwd 30 50", 60)
        ruler = await b.measure("Quãng đường", b.cam_forward())
        b.write("straight", "forward_30", 1, "fwd 30 50", d, ruler, None, "±1 cm", abs(ruler - 30) <= 1)
    asyncio.run(one())
    rows = list(csv.DictReader(io.StringIO(fh.getvalue())))
    r = rows[0]
    assert r["ruler"] == "30.4" and r["ruler_source"] == "ruler" and r["video"] == "" and r["camera_forward_cm"] == "", r
    return "không --camera: hỏi thước như cũ, cột camera trống"


TESTS = [t_locate_samples, t_scaled_frame, t_no_marker, t_marker_scale_check, t_calibrate, t_turned_angle,
         t_bench_camera_video, t_bench_camera_missing, t_run_tests_speed_with_camera, t_run_tests_without_camera]


def main(names):
    bad = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        t0 = time.time()
        try:
            msg = t()
            print("OK   %-32s %5.1f s  %s" % (t.__name__, time.time() - t0, msg))
        except Exception as e:
            bad += 1
            print("FAIL %-32s %r" % (t.__name__, e))
            import traceback
            traceback.print_exc()
    print("%d lỗi" % bad if bad else "Đạt hết")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
