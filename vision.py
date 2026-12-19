"""Webcam capture, sticker sampling and colour classification."""
import cv2
import numpy as np

from geometry import FACES

_ROT = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


class Camera:
    def __init__(self, cam_cfg):
        self.cfg = cam_cfg   # live reference, so calibration edits apply at once
        self.cap = cv2.VideoCapture(cam_cfg["index"], cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(cam_cfg["index"])
        if not self.cap.isOpened():
            raise IOError(f"Cannot open camera {cam_cfg['index']}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cam_cfg["width"])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cam_cfg["height"])
        for _ in range(15):   # let auto exposure settle
            self.cap.read()

    def read(self, flush=None):
        # Drop buffered frames so we get one taken after the cube stopped moving.
        for _ in range(self.cfg["warmup_frames"] if flush is None else flush):
            self.cap.grab()
        ok, frame = self.cap.read()
        if not ok:
            raise IOError("Camera read failed")
        if self.cfg["mirror"]:
            frame = cv2.flip(frame, 1)
        if self.cfg["rotation"] in _ROT:
            frame = cv2.rotate(frame, _ROT[self.cfg["rotation"]])
        zoom = float(self.cfg.get("zoom", 1.0))
        if zoom > 1.0:   # digital zoom: crop the centre and scale it back up
            h, w = frame.shape[:2]
            ch, cw = int(h / zoom), int(w / zoom)
            y0, x0 = (h - ch) // 2, (w - cw) // 2
            frame = cv2.resize(frame[y0:y0 + ch, x0:x0 + cw], (w, h), interpolation=cv2.INTER_LINEAR)
        return frame

    def points(self):
        g = self.cfg["grid"]
        return [[(int(g["cx"] + (c - 1) * g["spacing"]), int(g["cy"] + (r - 1) * g["spacing"]))
                 for c in range(3)] for r in range(3)]

    def sample(self, frame):
        """Median BGR colour around each of the 9 grid points -> 3x3 list."""
        h = self.cfg["grid"]["sample"] // 2
        out = []
        for row in self.points():
            out_row = []
            for x, y in row:
                patch = frame[max(y - h, 0):y + h + 1, max(x - h, 0):x + h + 1]
                out_row.append(np.median(patch.reshape(-1, 3), axis=0))
            out.append(out_row)
        return out

    def draw(self, frame, samples=None):
        img = frame.copy()
        h = self.cfg["grid"]["sample"] // 2
        for r, row in enumerate(self.points()):
            for c, (x, y) in enumerate(row):
                if samples is not None:
                    col = tuple(int(v) for v in samples[r][c])
                    cv2.rectangle(img, (x - h, y - h), (x + h, y + h), col, -1)
                cv2.rectangle(img, (x - h, y - h), (x + h, y + h), (255, 0, 255), 2)
        cv2.putText(img, "TOP", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)
        return img

    def close(self):
        self.cap.release()


def _lab(bgr_list):
    arr = np.clip(np.array(bgr_list, dtype=np.float32), 0, 255).astype(np.uint8).reshape(-1, 1, 3)
    lab = cv2.cvtColor(arr, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(float)
    lab[:, 0] *= 0.5    # care less about brightness: lighting varies across the face
    return lab


def classify(samples):
    """samples: 54 BGR colours in Kociemba facelet order -> facelet string.

    Each sticker gets the face whose centre colour it matches, with exactly
    nine stickers per colour (optimal assignment), which separates red and
    orange far better than nearest-colour matching.
    """
    lab = _lab(samples)
    centres = lab[[i * 9 + 4 for i in range(6)]]
    d = np.linalg.norm(centres[:, None] - centres[None], axis=2)
    np.fill_diagonal(d, np.inf)
    if d.min() < 8:
        raise ValueError("Two centre stickers look the same colour - check lighting/grid.")

    cost = np.linalg.norm(lab[:, None, :] - centres[None, :, :], axis=2)  # 54 x 6
    for i in range(6):   # centres are fixed
        cost[i * 9 + 4, :] = 1e6
        cost[i * 9 + 4, i] = 0
    try:
        from scipy.optimize import linear_sum_assignment
        rows, cols = linear_sum_assignment(np.repeat(cost, 9, axis=1))
        labels = cols // 9
    except ImportError:
        labels = cost.argmin(axis=1)
    out = [""] * 54
    for r, f in zip(range(54), labels):
        out[r] = FACES[f]
    return "".join(out)
