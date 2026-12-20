"""Driver drowsiness detection (pure Python + OpenCV, no ROS needed).

Pipeline per frame:
  1. Face detection        - OpenCV DNN ResNet-10 SSD (models/res10.caffemodel)
  2. 68 facial landmarks   - OpenCV FacemarkLBF        (models/lbfmodel.yaml)
  3. Eye Aspect Ratio (EAR) for both eyes, Mouth Aspect Ratio (MAR) for yawns
  4. Optional eye-state classifier (HOG + SVM) trained on the Kaggle
     "Drowsiness Dataset" (models/eye_state_svm.xml) fused with the EAR vote
  5. Temporal logic: eyes closed continuously for `closed_time` seconds,
     or PERCLOS (fraction of closed frames in a window) too high, or the face
     disappearing for `no_face_time` (head dropped) => DROWSY.
  6. Wake-up: once drowsy, if the face is visible with the eyes OPEN
     continuously for `awake_time` seconds, the driver is awake again =>
     drowsy clears (and with it the alarm); dozing off again re-triggers.

The EAR threshold is calibrated per person during the first seconds
(keep your eyes open and look at the camera).
"""
import os
import time
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np

# 68-point (iBUG 300-W) landmark indices
RIGHT_EYE = list(range(36, 42))   # subject's right eye (left in image)
LEFT_EYE = list(range(42, 48))
MOUTH_INNER = list(range(60, 68))


def default_model_dir():
    """Locate the models folder: installed share dir first, then the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        d = os.path.join(get_package_share_directory('drowsy_car'), 'models')
        if os.path.isdir(d):
            return d
    except Exception:
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'models')


def eye_aspect_ratio(pts):
    """EAR (Soukupova & Cech 2016): (|p2-p6| + |p3-p5|) / (2 |p1-p4|)."""
    a = np.linalg.norm(pts[1] - pts[5])
    b = np.linalg.norm(pts[2] - pts[4])
    c = np.linalg.norm(pts[0] - pts[3])
    return float((a + b) / (2.0 * c + 1e-6))


def mouth_aspect_ratio(pts):
    """MAR on the inner lip contour (points 60..67)."""
    a = np.linalg.norm(pts[1] - pts[7])
    b = np.linalg.norm(pts[2] - pts[6])
    c = np.linalg.norm(pts[3] - pts[5])
    d = np.linalg.norm(pts[0] - pts[4])
    return float((a + b + c) / (3.0 * d + 1e-6))


def crop_eye(gray, pts, scale=1.9):
    """Square eye crop framed like the Kaggle dataset (eye + eyebrow)."""
    x0, y0 = pts.min(axis=0)
    x1, y1 = pts.max(axis=0)
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    side = max(x1 - x0, 1.0) * scale
    cy -= 0.12 * side                       # include the eyebrow like the dataset
    h, w = gray.shape[:2]
    xa, ya = int(max(cx - side / 2, 0)), int(max(cy - side / 2, 0))
    xb, yb = int(min(cx + side / 2, w)), int(min(cy + side / 2, h))
    if xb - xa < 8 or yb - ya < 8:
        return None
    return gray[ya:yb, xa:xb]


LBF_URL = 'https://raw.githubusercontent.com/kurnianggoro/GSOC2017/master/data/lbfmodel.yaml'


def landmark_model_path(model_dir):
    """lbfmodel.yaml is 54 MB, so it is not stored in git: download it once on first use."""
    p = os.path.join(model_dir, 'lbfmodel.yaml')
    if os.path.isfile(p):
        return p
    cache = os.path.join(os.path.expanduser('~'), '.cache', 'drowsy_car')
    p = os.path.join(cache, 'lbfmodel.yaml')
    if not os.path.isfile(p):
        import urllib.request
        os.makedirs(cache, exist_ok=True)
        print(f'[drowsy_car] downloading landmark model (54 MB) to {p} ...', flush=True)
        urllib.request.urlretrieve(LBF_URL, p + '.part')
        os.replace(p + '.part', p)
    return p


class EyeStateClassifier:
    """HOG + SVM open/closed eye classifier (see train_eye_classifier.py)."""
    SIZE = 32

    def __init__(self, model_path):
        self.svm = cv2.ml.SVM_load(model_path)
        self.hog = self.make_hog()

    @classmethod
    def make_hog(cls):
        s = cls.SIZE
        return cv2.HOGDescriptor((s, s), (16, 16), (8, 8), (8, 8), 9)

    @classmethod
    def preprocess(cls, gray_crop):
        img = cv2.resize(gray_crop, (cls.SIZE, cls.SIZE), interpolation=cv2.INTER_AREA)
        return cv2.equalizeHist(img)

    def closed_score(self, gray_crop):
        """Returns ~[0..1], >0.5 means closed."""
        feat = self.hog.compute(self.preprocess(gray_crop)).reshape(1, -1).astype(np.float32)
        _, raw = self.svm.predict(feat, flags=cv2.ml.STAT_MODEL_RAW_OUTPUT)
        # raw is the signed distance to the margin; label 1 = closed.
        # OpenCV's sign convention: negative raw -> class 1 for 2-class SVM.
        d = -float(raw[0, 0])
        return float(1.0 / (1.0 + np.exp(-2.5 * d)))


@dataclass
class DetectorParams:
    closed_time: float = 1.5          # s of continuous eye closure => drowsy
    perclos_window: float = 20.0      # s
    perclos_threshold: float = 0.45   # fraction of closed frames in window => drowsy
    no_face_time: float = 3.0         # s without a face => drowsy (head nodded down)
    no_face_is_drowsy: bool = True
    ear_ratio: float = 0.72           # threshold = ear_ratio * calibrated open-eye EAR
    ear_min_threshold: float = 0.15
    ear_max_threshold: float = 0.30
    default_ear_threshold: float = 0.22
    calibration_time: float = 3.0     # s
    mar_threshold: float = 0.55       # inner-mouth aspect ratio => yawning
    yawn_time: float = 1.0            # s mouth open => one yawn
    use_classifier: bool = True       # fuse the HOG+SVM eye classifier if the model exists
    classifier_weight: float = 0.5
    face_confidence: float = 0.55
    smoothing: float = 0.5            # EMA factor for EAR
    awake_time: float = 2.0           # s of open eyes (face visible) after drowsy => awake again


@dataclass
class DetectorState:
    face: bool = False
    ear: float = 0.0
    mar: float = 0.0
    ear_threshold: float = 0.22
    closed_score: float = 0.0
    eyes_closed: bool = False
    closed_duration: float = 0.0
    perclos: float = 0.0
    yawning: bool = False
    yawn_count: int = 0
    calibrated: bool = False
    calibration_progress: float = 0.0
    drowsy: bool = False
    reason: str = ''
    box: tuple = None
    landmarks: np.ndarray = None
    clf_score: float = -1.0
    fps: float = 0.0
    timestamps: dict = field(default_factory=dict)


class DrowsinessDetector:
    def __init__(self, params=None, model_dir=None, load_models=True):
        self.p = params or DetectorParams()
        self.s = DetectorState(ear_threshold=self.p.default_ear_threshold)
        self.classifier = None
        self.reset()
        self.recalibrate()
        if not load_models:               # temporal logic only (unit tests)
            return
        md = model_dir or default_model_dir()
        self.net = cv2.dnn.readNetFromCaffe(os.path.join(md, 'deploy.prototxt'),
                                            os.path.join(md, 'res10.caffemodel'))
        self.facemark = cv2.face.createFacemarkLBF()
        self.facemark.loadModel(landmark_model_path(md))
        clf_path = os.path.join(md, 'eye_state_svm.xml')
        if self.p.use_classifier and os.path.isfile(clf_path):
            self.classifier = EyeStateClassifier(clf_path)

    # ------------------------------------------------------------------ control
    def reset(self):
        self.s.drowsy = False
        self.s.reason = ''
        self.s.yawn_count = 0
        self._closed_since = None
        self._noface_since = None
        self._mouth_open_since = None
        self._yawn_counted = False
        self._history = deque()           # (t, closed)
        self._ear_ema = None
        self._last_t = None
        self._open_since = None           # eyes open since (while drowsy) -> wake-up
        self._awake_at = None             # time the driver was last detected awake again
        self._t_now = None                # time of the last update_temporal()

    def force_drowsy(self, reason='manual test (d key)'):
        """Declare drowsiness now (test key); clears through the normal wake-up logic."""
        if not self.s.drowsy:
            self.s.drowsy, self.s.reason = True, reason
            self._open_since = None
            self._awake_at = None

    def recalibrate(self):
        self.s.calibrated = False
        self.s.calibration_progress = 0.0
        self._calib = []
        self._calib_start = None

    # ------------------------------------------------------------------ helpers
    def _detect_face(self, frame):
        h, w = frame.shape[:2]
        blob = cv2.dnn.blobFromImage(cv2.resize(frame, (300, 300)), 1.0, (300, 300),
                                     (104.0, 177.0, 123.0))
        self.net.setInput(blob)
        det = self.net.forward()[0, 0]
        i = int(det[:, 2].argmax())
        if det[i, 2] < self.p.face_confidence:
            return None
        x1, y1, x2, y2 = (det[i, 3:7] * [w, h, w, h]).astype(int)
        x1, y1 = max(x1, 0), max(y1, 0)
        x2, y2 = min(x2, w - 1), min(y2, h - 1)
        if x2 - x1 < 40 or y2 - y1 < 40:
            return None
        return (x1, y1, x2 - x1, y2 - y1)

    # ------------------------------------------------------------------ main
    def process(self, frame, now=None):
        now = time.monotonic() if now is None else now
        s = self.s
        if self._last_t is not None:
            dt = max(now - self._last_t, 1e-3)
            s.fps = 0.9 * s.fps + 0.1 * (1.0 / dt) if s.fps else 1.0 / dt
        self._last_t = now

        if not hasattr(self, '_calib'):
            self.recalibrate()

        box = self._detect_face(frame)
        s.face = box is not None
        s.box = box
        s.landmarks = None
        closed = False

        measured = False                  # eyes actually measured on this frame
        if s.face:
            ok, lms = self.facemark.fit(frame, np.array([box]))
            if ok:
                pts = lms[0][0]
                s.landmarks = pts
                ear = 0.5 * (eye_aspect_ratio(pts[LEFT_EYE]) + eye_aspect_ratio(pts[RIGHT_EYE]))
                self._ear_ema = ear if self._ear_ema is None else \
                    self.p.smoothing * ear + (1 - self.p.smoothing) * self._ear_ema
                s.ear = self._ear_ema
                s.mar = mouth_aspect_ratio(pts[MOUTH_INNER])

                # ---- per-person calibration (eyes open)
                if not s.calibrated:
                    if self._calib_start is None:
                        self._calib_start = now
                    self._calib.append(ear)
                    s.calibration_progress = min((now - self._calib_start) / self.p.calibration_time, 1.0)
                    if s.calibration_progress >= 1.0 and len(self._calib) >= 10:
                        base = float(np.median(self._calib))
                        s.ear_threshold = float(np.clip(base * self.p.ear_ratio,
                                                        self.p.ear_min_threshold,
                                                        self.p.ear_max_threshold))
                        s.calibrated = True

                # ---- EAR vote: 0 = clearly open, 1 = clearly closed
                thr = s.ear_threshold
                ear_vote = float(np.clip((thr * 1.15 - s.ear) / (thr * 0.3), 0.0, 1.0))
                score = ear_vote
                s.clf_score = -1.0
                if self.classifier is not None:
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    cs = []
                    for idx in (LEFT_EYE, RIGHT_EYE):
                        crop = crop_eye(gray, pts[idx])
                        if crop is not None:
                            cs.append(self.classifier.closed_score(crop))
                    if cs:
                        s.clf_score = float(np.mean(cs))
                        wgt = self.p.classifier_weight
                        score = (1 - wgt) * ear_vote + wgt * s.clf_score
                s.closed_score = score
                closed = score > 0.5 and s.calibrated
                measured = True

                # ---- yawns
                if s.mar > self.p.mar_threshold:
                    if self._mouth_open_since is None:
                        self._mouth_open_since = now
                    if now - self._mouth_open_since >= self.p.yawn_time and not self._yawn_counted:
                        s.yawn_count += 1
                        self._yawn_counted = True
                    s.yawning = now - self._mouth_open_since >= self.p.yawn_time
                else:
                    self._mouth_open_since = None
                    self._yawn_counted = False
                    s.yawning = False
        else:
            s.yawning = False
        return self.update_temporal(now, s.face, closed, measured)

    def update_temporal(self, now, face, closed, measured=None):
        """Temporal decision from per-frame observations (no image needed).

        face: a face was detected; closed: eyes judged closed on this frame;
        measured: the eyes were actually measured (landmarks found), defaults to `face`.
        """
        s = self.s
        measured = face if measured is None else measured
        self._t_now = now
        if face:
            self._noface_since = None
        elif self._noface_since is None:
            self._noface_since = now

        # ---- continuous closure
        s.eyes_closed = closed
        if closed:
            if self._closed_since is None:
                self._closed_since = now
            s.closed_duration = now - self._closed_since
        else:
            self._closed_since = None
            s.closed_duration = 0.0

        # ---- PERCLOS (only frames where a face was measured)
        if face and s.calibrated:
            self._history.append((now, closed))
        while self._history and now - self._history[0][0] > self.p.perclos_window:
            self._history.popleft()
        if len(self._history) > 30 and now - self._history[0][0] > 0.5 * self.p.perclos_window:
            s.perclos = sum(c for _, c in self._history) / len(self._history)
        else:
            s.perclos = 0.0

        # ---- wake-up: eyes open continuously for awake_time => un-latch
        if s.drowsy:
            if face and measured and s.calibrated and not closed:
                if self._open_since is None:
                    self._open_since = now
                if now - self._open_since >= self.p.awake_time:
                    s.drowsy, s.reason = False, 'driver awake'
                    self._awake_at = now
                    self._open_since = None
                    self._closed_since = None
                    self._noface_since = None
                    self._history.clear()     # old closures must not re-trigger at once
                    s.closed_duration = 0.0
                    s.perclos = 0.0
            else:
                self._open_since = None
            return s

        # ---- decision (latched until the driver is awake again, or reset())
        if s.calibrated:
            if s.closed_duration >= self.p.closed_time:
                s.drowsy, s.reason = True, f'eyes closed {s.closed_duration:.1f}s'
            elif s.perclos >= self.p.perclos_threshold:
                s.drowsy, s.reason = True, f'PERCLOS {s.perclos * 100:.0f}%'
            elif (self.p.no_face_is_drowsy and self._noface_since is not None
                  and now - self._noface_since >= self.p.no_face_time):
                s.drowsy, s.reason = True, 'head down / face lost'
            if s.drowsy:
                self._open_since = None
                self._awake_at = None
        return s

    def awake_progress(self):
        """0..1 progress of the wake-up timer while drowsy."""
        if not self.s.drowsy or self._open_since is None or self._t_now is None:
            return 0.0
        return min((self._t_now - self._open_since) / max(self.p.awake_time, 1e-3), 1.0)

    # ------------------------------------------------------------------ drawing
    def draw(self, frame, extra_lines=(), car_state=None, blinker='off', blink_on=False):
        s = self.s
        out = frame
        h, w = out.shape[:2]
        if s.box is not None:
            x, y, bw, bh = s.box
            cv2.rectangle(out, (x, y), (x + bw, y + bh), (0, 0, 255) if s.drowsy else (0, 200, 0), 2)
        if s.landmarks is not None:
            for idx in (LEFT_EYE, RIGHT_EYE, MOUTH_INNER):
                pts = s.landmarks[idx].astype(np.int32)
                col = (0, 0, 255) if (s.eyes_closed and idx is not MOUTH_INNER) else (0, 255, 255)
                cv2.polylines(out, [pts], True, col, 1, cv2.LINE_AA)

        panel = out.copy()
        cv2.rectangle(panel, (0, 0), (w, 118), (0, 0, 0), -1)
        cv2.addWeighted(panel, 0.55, out, 0.45, 0, out)

        def txt(t, x, y, col=(255, 255, 255), sc=0.55, th=1):
            cv2.putText(out, t, (x, y), cv2.FONT_HERSHEY_SIMPLEX, sc, col, th, cv2.LINE_AA)

        if not s.face:
            txt('NO FACE', 10, 22, (0, 165, 255))
        elif not s.calibrated:
            txt(f'CALIBRATING - keep eyes open  {s.calibration_progress * 100:.0f}%', 10, 22, (0, 255, 255))
        else:
            txt('EYES CLOSED' if s.eyes_closed else 'eyes open', 10, 22,
                (0, 0, 255) if s.eyes_closed else (0, 255, 0))
        clf = f'  svm={s.clf_score:.2f}' if s.clf_score >= 0 else ''
        txt(f'EAR {s.ear:.3f} (thr {s.ear_threshold:.3f})  score={s.closed_score:.2f}{clf}', 10, 44)
        txt(f'closed {s.closed_duration:.1f}/{self.p.closed_time:.1f}s   PERCLOS {s.perclos * 100:.0f}%   '
            f'MAR {s.mar:.2f}  yawns {s.yawn_count}', 10, 66)
        txt(f'{s.fps:.0f} fps', w - 70, 22, (180, 180, 180))
        # closure progress bar
        frac = min(s.closed_duration / self.p.closed_time, 1.0)
        cv2.rectangle(out, (10, 76), (w - 10, 84), (80, 80, 80), 1)
        cv2.rectangle(out, (10, 76), (10 + int((w - 20) * frac), 84), (0, 0, 255), -1)
        y = 106
        if car_state:
            txt(f'CAR: {car_state}', 10, y, (255, 200, 0))
        for i, line in enumerate(extra_lines):
            txt(line, 10, h - 12 - 20 * i, (220, 220, 220), 0.5)

        # blinker arrows
        if blink_on and blinker in ('left', 'hazard'):
            cv2.fillPoly(out, [np.array([[w // 2 - 60, 104], [w // 2 - 30, 90], [w // 2 - 30, 118]])], (0, 165, 255))
        if blink_on and blinker in ('right', 'hazard'):
            cv2.fillPoly(out, [np.array([[w // 2 + 60, 104], [w // 2 + 30, 90], [w // 2 + 30, 118]])], (0, 165, 255))

        if s.drowsy:
            if int(time.monotonic() * 3) % 2 == 0:
                cv2.rectangle(out, (0, 0), (w - 1, h - 1), (0, 0, 255), 12)
            txt('WAKE UP!', w // 2 - 120, h // 2, (0, 0, 255), 1.6, 4)
            txt(s.reason, w // 2 - 110, h // 2 + 36, (0, 0, 255), 0.7, 2)
            prog = self.awake_progress()
            if prog > 0.0:
                txt(f'eyes open - waking up {prog * 100:.0f}%', w // 2 - 120, h // 2 + 66, (0, 255, 0), 0.6, 2)
        elif (self._awake_at is not None and self._t_now is not None
              and self._t_now - self._awake_at < 3.0):
            txt('DRIVER AWAKE - alarm off', w // 2 - 170, h // 2, (0, 255, 0), 1.0, 3)
        return out
