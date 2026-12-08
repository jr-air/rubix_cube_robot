"""Cube geometry: facelet layout, whole-cube orientation tracking, scan planning.

Coordinates: x = robot's right, y = up, z = robot front.
Robot positions are named like faces. Which positions have arms and where the
camera sits is set in robot.py (arms on U, D, L, R; camera behind, at B).

The cube's own faces ("body" faces) are named by where they were when the cube
was loaded. Orientation.M maps body coordinates to robot coordinates.
"""
from collections import deque

import numpy as np

FACES = "URFDLB"   # Kociemba facelet order
OPPOSITE = {"U": "D", "D": "U", "L": "R", "R": "L", "F": "B", "B": "F"}

# Outward normal, then the "right" and "up" directions of each face as it is
# drawn in the standard Kociemba net.
FACE_AXES = {
    "U": ((0, 1, 0), (1, 0, 0), (0, 0, -1)),
    "R": ((1, 0, 0), (0, 0, -1), (0, 1, 0)),
    "F": ((0, 0, 1), (1, 0, 0), (0, 1, 0)),
    "D": ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
    "L": ((-1, 0, 0), (0, 0, 1), (0, 1, 0)),
    "B": ((0, 0, -1), (-1, 0, 0), (0, 1, 0)),
}
NORMAL = {f: np.array(a[0]) for f, a in FACE_AXES.items()}


def roll_options(arm_axes, quarters=(1, -1, 2)):
    """Whole-cube rolls the robot can do: (arm position, quarter turns clockwise
    as seen from that arm). One arm per gripping pair, e.g. ("R", "U")."""
    return [(pos, q) for pos in arm_axes for q in quarters]


def rot(axis, quarter_turns):
    """Rotation of quarter_turns x 90 deg, clockwise seen from outside along axis."""
    a = np.asarray(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    th = -np.pi / 2 * (quarter_turns % 4)
    m = np.eye(3) + np.sin(th) * k + (1 - np.cos(th)) * (k @ k)
    return np.rint(m).astype(int)


def _key(p, n):
    return tuple(int(v) for v in p), tuple(int(v) for v in n)


# Every facelet as (cubie position p, sticker normal n), in Kociemba order.
FACELET_INDEX = {}
FACELET_PN = []
for _f in FACES:
    _n, _right, _up = (np.array(v) for v in FACE_AXES[_f])
    for _r in range(3):
        for _c in range(3):
            _p = _n + (_c - 1) * _right + (1 - _r) * _up
            FACELET_INDEX[_key(_p, _n)] = len(FACELET_PN)
            FACELET_PN.append((_p, _n))


def _normal_to_face(v):
    for f in FACES:
        if np.array_equal(NORMAL[f], v):
            return f
    raise ValueError(v)


def face_turn_permutation(face, q):
    """Map old facelet index -> new index for a body-face turn."""
    r = rot(NORMAL[face], q)
    perm = list(range(54))
    for i, (p, n) in enumerate(FACELET_PN):
        if p @ NORMAL[face] == 1:
            perm[i] = FACELET_INDEX[_key(r @ p, r @ n)]
    return perm


class Orientation:
    def __init__(self, m=None):
        self.M = np.eye(3, dtype=int) if m is None else m.copy()

    def copy(self):
        return Orientation(self.M)

    def key(self):
        return tuple(self.M.flatten())

    def roll(self, pos, q):
        self.M = rot(NORMAL[pos], q) @ self.M

    def position_of(self, face):
        """Robot position currently occupied by a body face."""
        return _normal_to_face(self.M @ NORMAL[face])

    def face_at(self, pos):
        """Body face currently at a robot position."""
        return _normal_to_face(self.M.T @ NORMAL[pos])

    def view(self, pos):
        """3x3 grid of facelet indices seen when looking at robot position pos
        (row 0 = top of image, col 0 = left)."""
        n, right, up = (np.array(v) for v in FACE_AXES[pos])
        mt = self.M.T
        return [[FACELET_INDEX[_key(mt @ (n + (c - 1) * right + (1 - r) * up), mt @ n)]
                 for c in range(3)] for r in range(3)]


def scan_plan(start, camera_pos, rolls):
    """Shortest list of rolls so every face passes in front of the camera."""
    s0 = frozenset([start.face_at(camera_pos)])
    queue = deque([(start.copy(), s0, [])])
    seen = {(start.key(), s0)}
    while queue:
        o, s, path = queue.popleft()
        if len(s) == 6:
            return path
        for pos, q in rolls:
            o2 = o.copy()
            o2.roll(pos, q)
            s2 = s | {o2.face_at(camera_pos)}
            k = (o2.key(), s2)
            if k not in seen:
                seen.add(k)
                queue.append((o2, s2, path + [(pos, q)]))
    raise RuntimeError("no scan plan")


def parse_move(token):
    token = token.strip()
    face = token[0].upper()
    if face not in FACES:
        raise ValueError(f"Bad move: {token}")
    suffix = token[1:]
    q = {"": 1, "'": -1, "2": 2, "2'": 2}.get(suffix)
    if q is None:
        raise ValueError(f"Bad move: {token}")
    return face, q


SOLVED = "".join(f * 9 for f in FACES)


def net(facelets):
    """Printable net of a 54-character facelet string."""
    s = {f: facelets[i * 9:(i + 1) * 9] for i, f in enumerate(FACES)}
    row = lambda f, r: " ".join(s[f][r * 3:r * 3 + 3])
    lines = ["      " + row("U", r) for r in range(3)]
    lines += [" ".join(row(f, r) for f in "LFRB") for r in range(3)]
    lines += ["      " + row("D", r) for r in range(3)]
    return "\n".join(lines)
