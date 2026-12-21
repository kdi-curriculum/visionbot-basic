"""Webcam measurement for the robot bench: calibrate the camera on the 60 cm tape square, locate the robot by
its ArUco marker, compute how far it moved and turned, record a labelled video of each run.

Ported from the vision-bot repo (demo/chay-that/localize.py, cam_live.py, 29/11/2026; marker part only, the old
colour-tag fallback is dropped). Needs Python 3.9+, `pip install opencv-python-headless numpy`.

Floor frame (cm): (0, 0) is the tape square corner nearest the webcam on the left of the image, x runs along that
near edge to the right, y away from the webcam; the square is [0, 60] x [0, 60]. Heading in degrees, 0 = +x,
counter-clockwise positive (turning left increases it; vbot.py uses the opposite sign, see `vbot_turn_deg`).
x, y is the middle of the wheel axle, derived from the marker centre.

The webcam is held by cam_live.py (vision-bot repo), which serves the raw 1920x1080 frame at <url>/anh.jpg.

    python tools/camera.py calibrate <img.jpg> TLx,TLy TRx,TRy BRx,BRy BLx,BLy [--f 1425]
        rough corner guesses on the raw image, TL = far left corner; fits the outer tape edges, picks the lens
        distortion k1 that makes the 4 edges straightest, solves the camera pose, writes the calibration JSON
        and <img>_calib.jpg for a visual check.
    python tools/camera.py locate <img.jpg> [...] [--draw]     one JSON line per image
    python tools/camera.py delta <before.jpg> <after.jpg>      forward, lateral, turn between two images
    python tools/camera.py check <img.jpg> [...]               marker side lengths against 4.8 cm
    python tools/camera.py record <out.mp4> --seconds 10 [--url ...] [--label ...]

Calibration file: --calib, else env VBOT_CAMERA_CALIB, else results/camera_calib.json. The vision-bot calibration
(demo/chay-that/localize_calib.json, keys "goc_nan") is read as is.
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CALIB = os.path.join(ROOT, "results", "camera_calib.json")
DEFAULT_URL = "http://127.0.0.1:8765"

SQUARE_CM = 60.0
F_DEFAULT, CX, CY = 1425.0, 960.0, 540.0   # px, raw image 1920x1080 (f measured 29/11 for the ANYKA webcam)

# ArUco DICT_4X4_50 id 7 stuck flat on top of the Control Hub, top edge of the marker towards the robot nose.
MARKER_ID = 7
MARKER_CM = 4.8            # side of the black square
MARKER_HEIGHT_CM = 9.5     # marker face above the floor (Thang measured 95 mm)
MARKER_AHEAD_CM = 5.1      # marker centre is this far ahead of the wheel axle ...
MARKER_LEFT_CM = 0.7       # ... and this far to the left of the robot centre line
MARKER_HEADING_OFFSET = 0.2   # deg: robot heading = marker heading + this
# (29/11 23:40: fitted on the tyre outlines of 13 images, 9 headings, ~1900 points, rms 0.2 cm)
SCALE_WARN_PCT = 3.0       # warn when the marker sides measured on the image differ from 4.8 cm by more than this

VIDEO_SIZE = (1280, 720)
VIDEO_FPS = 20


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- camera model

class Camera:
    """Pinhole camera with one radial distortion term k1, posed from the 4 corners of the tape square."""

    def __init__(self, f=F_DEFAULT, k1=-0.2, corners=None):
        self.f = float(f)
        self.k1 = float(k1)
        self.K = np.float64([[self.f, 0, CX], [0, self.f, CY], [0, 0, 1]])
        self.corners = corners
        self.R = self.T = self.rvec = self.pos = None
        if corners is not None:
            self._pose()

    @classmethod
    def load(cls, path=None):
        path = path or os.environ.get("VBOT_CAMERA_CALIB") or DEFAULT_CALIB
        with open(path, encoding="utf-8") as fh:
            j = json.load(fh)
        corners = j.get("corners_undistorted") or j.get("goc_nan")
        if corners is None:
            raise ValueError("%s: no corners_undistorted (or goc_nan) in calibration" % path)
        return cls(j.get("f", F_DEFAULT), j["k1"], corners)

    @property
    def D(self):
        return np.float64([self.k1, 0, 0, 0])

    def _pose(self):
        obj = np.float64([[0, SQUARE_CM, 0], [SQUARE_CM, SQUARE_CM, 0], [SQUARE_CM, 0, 0], [0, 0, 0]])  # TL TR BR BL
        ok, rv, tv = cv2.solvePnP(obj, np.float64(self.corners).reshape(-1, 1, 2), self.K, None,
                                  flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            raise ValueError("solvePnP failed")
        self.R = cv2.Rodrigues(rv)[0]
        self.T = tv.reshape(3)
        self.rvec = rv
        self.pos = (-self.R.T @ self.T).reshape(3)
        if self.pos[2] < 0:   # IPPE can return the mirrored solution with the camera under the floor
            raise ValueError("camera pose under the floor: check the corner order TL TR BR BL")

    def undistort_points(self, p):
        return cv2.undistortPoints(np.float64(p).reshape(-1, 1, 2), self.K, self.D, P=self.K).reshape(-1, 2)

    def undistort(self, img):
        return cv2.undistort(img, self.K, self.D)

    def floor_from_image(self, p, height=0.0, undistorted=False):
        """Image point (raw unless undistorted=True) of a point at `height` cm -> (x, y) on the floor."""
        q = np.float64(p) if undistorted else self.undistort_points(p)[0]
        d = self.R.T @ np.linalg.solve(self.K, np.array([q[0], q[1], 1.0]))
        s = (height - self.pos[2]) / d[2]
        v = self.pos + s * d
        return float(v[0]), float(v[1])

    def image_from_floor(self, x, y, height=0.0):
        """Floor point -> point on the UNDISTORTED image."""
        p, _ = cv2.projectPoints(np.float64([[x, y, height]]), self.rvec, self.T, self.K, None)
        return p.reshape(2)


# ---------------------------------------------------------------- calibration

def _tape_edge_points(img, guess, search=45):
    """Points on the outer edge of the tape along the 4 sides (raw image). guess: rough corners TL, TR, BR, BL."""
    V = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[..., 2].astype(np.float32)
    h, w = V.shape
    dark = V < cv2.blur(V, (41, 41)) - 25
    g = np.float64(guess)
    c = g.mean(0)
    sides = []
    for i in range(4):
        a, b = g[i], g[(i + 1) % 4]
        u = (b - a) / np.linalg.norm(b - a)
        nrm = np.float64([-u[1], u[0]])
        if np.dot(nrm, (a + b) / 2 - c) < 0:
            nrm = -nrm   # normal pointing out of the square
        pts = []
        for t in np.linspace(0.05, 0.95, 90):
            p0 = a + (b - a) * t
            prof = []
            for s in range(-search, search + 1):
                x, y = (p0 + nrm * s).round().astype(int)
                prof.append(0 <= x < w and 0 <= y < h and bool(dark[y, x]))
            runs, start = [], None
            for j, d in enumerate(prof + [False]):
                if d and start is None:
                    start = j
                if not d and start is not None:
                    runs.append((start - search, j - 1 - search))
                    start = None
            runs = [r for r in runs if 8 <= r[1] - r[0] <= 45]   # tape 1.5-2 cm wide, 15-30 px
            if runs:
                r = min(runs, key=lambda r: 0 if r[0] <= 0 <= r[1] else min(abs(r[0]), abs(r[1])))
                pts.append(p0 + nrm * (r[1] + 0.5))
        sides.append(np.float64(pts))
    return sides


def _fit_line(p):
    vx, vy, x0, y0 = cv2.fitLine(np.float32(p), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
    n = np.float64([-vy, vx])
    r = (p - [x0, y0]) @ n
    return (np.float64([x0, y0]), np.float64([vx, vy])), r


def focal_from_corners(corners):
    """f (px) implied by the homography of the 4 square corners (undistorted image), assuming the principal point
    at the image centre and square pixels. Only meaningful when the camera looks at the square obliquely."""
    H = cv2.getPerspectiveTransform(np.float32([[0, 60], [60, 60], [60, 0], [0, 0]]), np.float32(corners))
    A = np.float64([[1, 0, -CX], [0, 1, -CY], [0, 0, 1]]) @ H
    h1, h2 = A[:, 0], A[:, 1]
    f2 = [-(h1[0] * h2[0] + h1[1] * h2[1]) / (h1[2] * h2[2]),
          -((h1[0] ** 2 + h1[1] ** 2) - (h2[0] ** 2 + h2[1] ** 2)) / (h1[2] ** 2 - h2[2] ** 2)]
    return [math.sqrt(v) if v > 0 else None for v in f2]


def calibrate(image_path, guess, f=F_DEFAULT, out=None, log=print):
    out = out or os.environ.get("VBOT_CAMERA_CALIB") or DEFAULT_CALIB
    img = cv2.imread(image_path)
    if img is None:
        raise ValueError("cannot read " + image_path)
    cam = Camera(f)
    sides = _tape_edge_points(img, guess)
    log("points per side: %s" % [len(s) for s in sides])

    def cost(k1, keep=None):
        cam.k1 = k1
        total, keep_new = 0.0, []
        for i, s in enumerate(sides):
            q = cam.undistort_points(s if keep is None else s[keep[i]])
            _, r = _fit_line(q)
            total += float(np.mean(r ** 2))
            keep_new.append(np.abs(r) < max(3.0, 2.5 * np.median(np.abs(r))))
        return total, keep_new

    _, keep = cost(-0.2)   # drop outliers (robot, objects on the tape)
    sides = [s[k] for s, k in zip(sides, keep)]
    ks = np.arange(-0.45, 0.051, 0.01)
    costs = [cost(k)[0] for k in ks]
    k1 = float(ks[int(np.argmin(costs))])
    log("k1 = %.2f (error %.2f px^2; k1 0: %.2f, -0.2: %.2f)" % (k1, min(costs), cost(0.0)[0], cost(-0.2)[0]))
    cam.k1 = k1
    lines = [_fit_line(cam.undistort_points(s))[0] for s in sides]
    corners = []
    for i in range(4):   # corner i = intersection of side i-1 and side i
        (p1, d1), (p2, d2) = lines[i - 1], lines[i]
        t = np.linalg.solve(np.array([d1, -d2]).T, p2 - p1)
        corners.append((p1 + d1 * t[0]).tolist())
    fc = focal_from_corners(corners)
    log("f used %.0f; f implied by the 4 corners: %s" % (f, [None if v is None else round(v) for v in fc]))
    j = {"f": f, "k1": k1, "corners_undistorted": corners, "image": os.path.basename(image_path),
         "points": [len(s) for s in sides], "f_from_corners": fc}
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(j, fh, indent=1)
    cam = Camera(f, k1, corners)
    u = cam.undistort(img)
    draw(cam, u, None)
    for s in sides:
        for p in cam.undistort_points(s):
            cv2.circle(u, tuple(int(v) for v in p), 2, (0, 0, 255), -1)
    cv2.imwrite(image_path.rsplit(".", 1)[0] + "_calib.jpg", u)
    log("corners (undistorted image): %s" % [[round(v, 1) for v in g] for g in corners])
    log("webcam position (cm): %s -> %s" % ([round(float(v), 1) for v in cam.pos], out))
    return j


# ---------------------------------------------------------------- locating the robot

_detector = None


def _aruco():
    global _detector
    if _detector is None:
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        _detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p)
    return _detector


def locate(cam, img, marker_height=MARKER_HEIGHT_CM):
    """Raw image -> pose dict, or None when marker MARKER_ID is not visible.

    Keys: x, y (wheel axle, cm), heading (deg, CCW +), marker_xy, marker_sides_cm (TL-TR, TR-BR, BR-BL, BL-TL on
    the marker plane), marker_err_pct (mean side vs MARKER_CM), marker_px (centre on the raw image), warning."""
    if img is None:
        return None
    if img.shape[1] != 2 * CX:   # frames scaled down (video): the calibration is for the 1920x1080 raw image
        img = cv2.resize(img, (int(2 * CX), int(2 * CY)))
    corners, ids, _ = _aruco().detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return None
    for c, i in zip(corners, ids.ravel()):
        if i != MARKER_ID:
            continue
        c = c.reshape(4, 2)
        q = cam.undistort_points(c)
        s = np.float64([cam.floor_from_image(p, marker_height, undistorted=True) for p in q])  # TL TR BR BL
        centre = s.mean(0)
        ahead = (s[0] + s[1]) / 2 - (s[3] + s[2]) / 2      # top edge of the marker faces the nose
        hm = math.degrees(math.atan2(ahead[1], ahead[0]))
        h = _wrap(hm + MARKER_HEADING_OFFSET)
        r = math.radians(h)
        sides = [float(np.linalg.norm(s[k] - s[(k + 1) % 4])) for k in range(4)]
        x = centre[0] - MARKER_AHEAD_CM * math.cos(r) + MARKER_LEFT_CM * math.sin(r)
        y = centre[1] - MARKER_AHEAD_CM * math.sin(r) - MARKER_LEFT_CM * math.cos(r)
        err = (sum(sides) / 4 / MARKER_CM - 1) * 100
        out = {"x": round(float(x), 2), "y": round(float(y), 2), "heading": round(h, 2),
               "marker_xy": [round(float(v), 2) for v in centre], "marker_sides_cm": [round(v, 2) for v in sides],
               "marker_err_pct": round(err, 1), "marker_px": [round(float(v), 1) for v in c.mean(0)]}
        w = scale_warning(out)
        if w:
            out["warning"] = w
        return out
    return None


def scale_warning(pose):
    """Text when the marker measured on the image is off 4.8 cm by more than SCALE_WARN_PCT, else ''."""
    if not pose:
        return ""
    if abs(pose["marker_err_pct"]) > SCALE_WARN_PCT:
        return "cạnh marker trung bình %.2f cm, lệch %+.1f%% so với %.1f cm (ngưỡng %.0f%%)" % (
            sum(pose["marker_sides_cm"]) / 4, pose["marker_err_pct"], MARKER_CM, SCALE_WARN_PCT)
    return ""


def delta(before, after):
    """Motion between two poses, in the robot frame at `before`: forward (cm), lateral_left (cm, left +),
    turn_left (deg, CCW +, wrapped to -180..180)."""
    dx, dy = after["x"] - before["x"], after["y"] - before["y"]
    h = math.radians(before["heading"])
    return {"forward": dx * math.cos(h) + dy * math.sin(h),
            "lateral_left": -dx * math.sin(h) + dy * math.cos(h),
            "turn_left": _wrap(after["heading"] - before["heading"])}


def vbot_turn_deg(turn_left):
    """Camera heading change -> vbot.py convention (turning right positive), same sign as robot_angle_deg."""
    return -turn_left


def turned_angle(turn_left, direction, commanded):
    """Angle actually turned in the commanded direction, unwrapped next to `commanded` (90, 180, 360 ...):
    the camera only sees the heading modulo 360, so a 360 degree turn reads as a small change."""
    signed = turn_left if direction == "left" else -turn_left
    return commanded + _wrap(signed - commanded)


# ---------------------------------------------------------------- frames, video

def frame_url(url):
    url = (url or DEFAULT_URL).rstrip("/")
    return url if url.endswith(".jpg") else url + "/anh.jpg"


def grab(url, timeout=3.0):
    """One raw frame from cam_live.py (BGR image); raises on network or decode errors."""
    b = urllib.request.urlopen(frame_url(url), timeout=timeout).read()
    img = cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("bad JPEG from " + frame_url(url))
    return img


class VideoRecorder:
    """Records frames from `url` into an mp4 (1280x720, 20 frames/s, label and clock on top) in a thread.
    Frames are repeated when the webcam is slower than 20 frames/s so the video keeps real time."""

    def __init__(self, url, path, label, max_s=180.0, grab_fn=None):
        self.url, self.path, self.label, self.max_s = url, path, label, max_s
        self.grab = grab_fn or grab
        self.frames = 0
        self.errors = 0
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        self._writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), VIDEO_FPS, VIDEO_SIZE)
        if not self._writer.isOpened():
            raise RuntimeError("cannot open video writer for " + self.path)
        self._t0 = time.time()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def _overlay(self, img):
        f = cv2.resize(img, VIDEO_SIZE)
        cv2.rectangle(f, (0, 0), (VIDEO_SIZE[0], 40), (0, 0, 0), -1)
        cv2.putText(f, "%s   %s   t=%.1fs" % (self.label, time.strftime("%d/%m %H:%M:%S"), time.time() - self._t0),
                    (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        return f

    def _run(self):
        while not self._stop.is_set() and time.time() - self._t0 < self.max_s:
            try:
                f = self._overlay(self.grab(self.url))
                while self.frames < (time.time() - self._t0) * VIDEO_FPS:
                    self._writer.write(f)
                    self.frames += 1
            except Exception:
                self.errors += 1
                if self.errors > 50 and self.frames == 0:
                    break
            self._stop.wait(max(0.0, self.frames / VIDEO_FPS - (time.time() - self._t0)))
        self._writer.release()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(10)
        return self.frames


# ---------------------------------------------------------------- bench helper (tools/run_tests.py --camera)

class BenchCamera:
    """Before/after poses and one video per bench run. All methods block (call them via asyncio.to_thread).

    begin(): locate the robot, start the video. end(): wait for the robot to settle, locate again, stop the
    video, keep the motion in self.motion (None when the camera or the marker was missing) and the CSV fields."""

    def __init__(self, url, cam, video_dir, say=print, settle_s=0.5, tail_s=1.0, grab_fn=None):
        self.url, self.cam, self.video_dir, self.say = url, cam, video_dir, say
        self.settle_s, self.tail_s = settle_s, tail_s
        self.grab = grab_fn or grab
        self._reset()

    def _reset(self):
        self.before = self.after = self.motion = None
        self.rec = None
        self.video = ""
        self.notes = []

    def snapshot(self, tries=3):
        """Pose from up to `tries` frames (motion blur, a hand over the marker): first frame with the marker."""
        last = None
        for _ in range(tries):
            try:
                img = self.grab(self.url)
            except Exception as e:
                last = "không lấy được ảnh camera (%s)" % e
                break
            p = locate(self.cam, img)
            if p is not None:
                return p, ""
            last = "không thấy marker"
            time.sleep(0.1)
        return None, last

    def begin(self, section, test, rep):
        self._reset()
        self.before, why = self.snapshot()
        if why:
            self.notes.append("trước: " + why)
        name = "%s_%s_%s_%s.mp4" % (time.strftime("%Y%m%d_%H%M%S"), section, test, rep)
        try:
            self.rec = VideoRecorder(self.url, os.path.join(self.video_dir, name), "%s %s lượt %s" % (section, test, rep),
                                     grab_fn=self.grab).start()
            self.video = name
        except Exception as e:
            self.notes.append("không quay được video (%s)" % e)

    def end(self):
        time.sleep(self.settle_s)
        self.after, why = self.snapshot()
        if why:
            self.notes.append("sau: " + why)
        if self.rec:
            time.sleep(self.tail_s)
            if self.rec.stop() == 0:
                self.notes.append("video không có khung nào")
        if self.before and self.after:
            self.motion = delta(self.before, self.after)
            for tag, p in (("trước", self.before), ("sau", self.after)):
                w = scale_warning(p)
                if w:
                    self.notes.append("%s: %s" % (tag, w))
        return self.motion

    def marker_err_pct(self):
        errs = [p["marker_err_pct"] for p in (self.before, self.after) if p]
        return max(errs, key=abs) if errs else None

    def summary(self):
        if not self.motion:
            return "camera: không đo được (%s), hỏi số thước" % "; ".join(self.notes or ["không rõ"])
        m = self.motion
        s = "camera: tiến %.1f cm, lệch ngang %.1f cm (phải dương), quay %.1f độ (phải dương), cạnh marker lệch %+.1f%%" % (
            m["forward"], -m["lateral_left"], vbot_turn_deg(m["turn_left"]), self.marker_err_pct())
        if self.notes:
            s += "; " + "; ".join(self.notes)
        return s

    def fields(self):
        """CSV columns of the last run (empty strings when not measured)."""
        m = self.motion
        f = {"camera_forward_cm": "", "camera_lateral_cm": "", "camera_heading_deg": "", "camera_marker_err_pct": "",
             "camera_note": "; ".join(self.notes), "video": self.video}
        if m:
            f.update({"camera_forward_cm": "%.2f" % m["forward"], "camera_lateral_cm": "%.2f" % -m["lateral_left"],
                      "camera_heading_deg": "%.2f" % vbot_turn_deg(m["turn_left"]),
                      "camera_marker_err_pct": "%.1f" % self.marker_err_pct()})
        return f


def open_bench_camera(url, calib, video_dir, say=print):
    """BenchCamera, or None (with a message) when the calibration or the webcam is missing."""
    try:
        cam = Camera.load(calib)
    except Exception as e:
        say("Camera: không đọc được hiệu chỉnh (%s). Chạy `python tools/camera.py calibrate ...` hoặc --camera-calib. "
            "Đo bằng thước." % e)
        return None
    bc = BenchCamera(url, cam, video_dir, say)
    p, why = bc.snapshot()
    if why and why.startswith("không lấy được"):
        say("Camera: %s ở %s. Đo bằng thước." % (why, frame_url(url)))
        return None
    if p is None:
        say("Camera: chưa thấy marker trong ảnh (vẫn dùng camera; lượt nào không thấy marker thì hỏi thước).")
    else:
        say("Camera: robot ở (%.1f; %.1f) cm, hướng %.1f độ, cạnh marker lệch %+.1f%%%s." % (
            p["x"], p["y"], p["heading"], p["marker_err_pct"], (" (" + p["warning"] + ")") if p.get("warning") else ""))
    return bc


# ---------------------------------------------------------------- drawing, CLI

def draw(cam, undistorted, pose):
    for k in range(0, 61, 10):
        cv2.line(undistorted, tuple(np.int32(cam.image_from_floor(k, 0))), tuple(np.int32(cam.image_from_floor(k, 60))),
                 (0, 200, 0), 1)
        cv2.line(undistorted, tuple(np.int32(cam.image_from_floor(0, k))), tuple(np.int32(cam.image_from_floor(60, k))),
                 (0, 200, 0), 1)
    if not pose:
        return undistorted
    p = tuple(np.int32(cam.image_from_floor(pose["x"], pose["y"])))
    cv2.circle(undistorted, p, 8, (0, 0, 255), -1)
    r = math.radians(pose["heading"])
    q = tuple(np.int32(cam.image_from_floor(pose["x"] + 15 * math.cos(r), pose["y"] + 15 * math.sin(r))))
    cv2.arrowedLine(undistorted, p, q, (0, 0, 255), 3, tipLength=0.25)
    cv2.putText(undistorted, "(%.1f, %.1f) %.1f" % (pose["x"], pose["y"], pose["heading"]), (p[0] + 12, p[1] + 30),
                0, 0.8, (0, 0, 255), 2)
    return undistorted


def _corner(s):
    x, y = s.split(",")
    return [float(x), float(y)]


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib", help="calibration JSON (default: env VBOT_CAMERA_CALIB or results/camera_calib.json)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calibrate")
    c.add_argument("image")
    c.add_argument("corners", nargs=4, type=_corner, metavar="X,Y")
    c.add_argument("--f", type=float, default=F_DEFAULT)
    lo = sub.add_parser("locate")
    lo.add_argument("images", nargs="+")
    lo.add_argument("--draw", action="store_true", help="write <img>_pose.jpg")
    d = sub.add_parser("delta")
    d.add_argument("before")
    d.add_argument("after")
    ch = sub.add_parser("check")
    ch.add_argument("images", nargs="+")
    r = sub.add_parser("record")
    r.add_argument("out")
    r.add_argument("--seconds", type=float, default=10)
    r.add_argument("--url", default=DEFAULT_URL)
    r.add_argument("--label", default="")
    a = ap.parse_args(argv)

    if a.cmd == "calibrate":
        calibrate(a.image, a.corners, a.f, a.calib)
        return 0
    if a.cmd == "record":
        rec = VideoRecorder(a.url, a.out, a.label or os.path.basename(a.out)).start()
        try:
            time.sleep(a.seconds)
        except KeyboardInterrupt:
            pass
        print("video %s, %d frames, %d frame errors" % (a.out, rec.stop(), rec.errors))
        return 0
    cam = Camera.load(a.calib)
    if a.cmd == "delta":
        b, af = locate(cam, cv2.imread(a.before)), locate(cam, cv2.imread(a.after))
        if not b or not af:
            print(json.dumps({"error": "marker not found", "before": b, "after": af}))
            return 1
        m = delta(b, af)
        print(json.dumps({"forward_cm": round(m["forward"], 2), "lateral_right_cm": round(-m["lateral_left"], 2),
                          "turn_right_deg": round(vbot_turn_deg(m["turn_left"]), 2), "before": b, "after": af},
                         ensure_ascii=False))
        return 0
    bad = 0
    for path in a.images:
        img = cv2.imread(path)
        p = locate(cam, img)
        if a.cmd == "check":
            if p is None:
                print("%s: không thấy marker" % path)
                bad += 1
                continue
            w = scale_warning(p)
            print("%s: cạnh %s cm, trung bình lệch %+.1f%% %s" % (path, p["marker_sides_cm"], p["marker_err_pct"],
                                                                 ("CẢNH BÁO: " + w) if w else "(đạt, ngưỡng 3%)"))
            bad += bool(w)
            continue
        print(json.dumps(p, ensure_ascii=False))
        if a.draw and img is not None:
            cv2.imwrite(path.rsplit(".", 1)[0] + "_pose.jpg", draw(cam, cam.undistort(img), p))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
