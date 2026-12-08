"""Turns cube moves into servo actions for the 4-arm robot.

Arms grip the cube on top (U), bottom (D), left (L) and right (R). Each arm
has a slide servo (extend = gripping, retract = clear) and a turn servo
(ccw / mid / cw). "cw" means the face that arm holds turns clockwise as seen
from that arm's side. Each gripper covers the centre square of its face.
Resting state: all arms extended, grippers at mid.

The camera sits behind the cube and photographs the back (B) face. Front (F)
and back (B) have no arm, so the cube is rolled to reach them.

Every servo command passes through a safety check (_check) that refuses moves
which would drop the cube or turn a gripper into an adjacent one.
"""
import time

import numpy as np

from geometry import FACE_AXES, NORMAL, OPPOSITE, Orientation, parse_move, roll_options, scan_plan

ARMS = ("U", "D", "L", "R")
PERP = {"U": ("L", "R"), "D": ("L", "R"), "L": ("U", "D"), "R": ("U", "D")}
NO_ARM = ("F", "B")
CAMERA_POS = "B"
ROLLS = roll_options(("R", "U"))   # roll with the L+R pair or the U+D pair
SLIDE_POS = ("extend", "retract")


class SafetyError(RuntimeError):
    pass


def blocking_arm(r, c):
    """Which arm's gripper hides camera cell (r, c) when extended, or None.

    A gripper covers the centre square of its own face and pokes out past the
    middle edge sticker of the photographed face next to it.
    """
    if (r == 1) == (c == 1):          # corners and the centre are never hidden
        return None
    n, right, up = (np.array(v) for v in FACE_AXES[CAMERA_POS])
    p = n + (c - 1) * right + (1 - r) * up
    for arm in ARMS:
        if p @ NORMAL[arm] == 1:
            return arm
    return None


class Robot:
    def __init__(self, cfg, maestro, sim=None, fast=False, log=print):
        self.cfg = cfg
        self.maestro = maestro
        self.sim = sim          # CubeSim for dry runs
        self.fast = fast        # skip waits (dry run)
        self.log = log
        self.orient = Orientation()
        self.stats = {"turns": 0, "rolls": 0}
        # Tracked state, used by the safety check. Unknown at power-up,
        # so load_cube() starts by opening everything.
        self.ext = {a: False for a in ARMS}
        self.angle = {a: "mid" for a in ARMS}
        self.loading = False

    # ---- low level -------------------------------------------------------
    def _ch(self, arm, kind):
        return self.cfg["arms"][arm][f"{kind}_channel"]

    def setup(self):
        for arm in ARMS:
            for kind in ("slide", "turn"):
                ch = self._ch(arm, kind)
                self.maestro.set_speed(ch, self.cfg["speed"][kind])
                self.maestro.set_accel(ch, self.cfg["accel"][kind])

    def _check(self, moves):
        slides = {a: n for a, n in moves if n in SLIDE_POS}
        turns = {a: n for a, n in moves if n not in SLIDE_POS}
        if slides and turns:
            raise SafetyError("Slide and turn servos must not move at the same time")

        if slides and not self.loading:
            ext = {a: slides[a] == "extend" if a in slides else self.ext[a] for a in ARMS}
            if not ((ext["U"] and ext["D"]) or (ext["L"] and ext["R"])):
                raise SafetyError(f"{slides} would leave no opposite pair holding the cube")

        for a, name in turns.items():
            if not self.ext[a] or name == self.angle[a]:
                continue                       # retracted grippers turn freely
            opp = OPPOSITE[a]
            blockers = [q for q in PERP[a] if self.ext[q]]
            if opp in turns and self.ext[opp]:  # whole-cube roll
                if blockers:
                    raise SafetyError(f"Rolling with {a}+{opp} while {blockers} still grip the cube")
            else:                               # single face turn
                if not self.ext[opp]:
                    raise SafetyError(f"Turning {a} needs {opp} extended to hold the cube")
                if self.cfg["retract_perpendicular_on_turn"] and blockers:
                    raise SafetyError(f"Turning {a} would hit the {blockers} gripper(s)")

    def _go(self, *moves):
        """moves: (arm, position name). All start together, then we wait."""
        self._check(moves)
        kinds = set()
        for arm, name in moves:
            kind = "slide" if name in SLIDE_POS else "turn"
            us = self.cfg["arms"][arm]["positions"][name]
            self.maestro.set_target(self._ch(arm, kind), us)
            kinds.add(kind)
            if kind == "slide":
                self.ext[arm] = name == "extend"
            else:
                self.angle[arm] = name
        self._wait(kinds)

    def _wait(self, kinds):
        if self.fast:
            return
        deadline = time.time() + self.cfg["move_timeout"]
        time.sleep(0.03)
        while self.maestro.moving() and time.time() < deadline:
            time.sleep(0.01)
        time.sleep(max(self.cfg["settle"][k] for k in kinds))

    def extend(self, *arms):
        self._go(*[(a, "extend") for a in arms])

    def retract(self, *arms):
        self._go(*[(a, "retract") for a in arms])

    def limp(self):
        for arm in ARMS:
            for kind in ("slide", "turn"):
                self.maestro.set_target(self._ch(arm, kind), 0)

    # ---- loading -----------------------------------------------------------
    def load_cube(self, prompt=True):
        self.loading = True
        try:
            self.retract(*ARMS)
            self._go(*[(a, "mid") for a in ARMS])
            if prompt:
                input("Hold the cube in the centre and press Enter (keep holding until all arms close)...")
            self.extend("D")
            self.extend("L", "R")
            self.extend("U")
        finally:
            self.loading = False
        self.orient = Orientation()

    def release_cube(self):
        self.loading = True
        try:
            self.retract(*ARMS)
        finally:
            self.loading = False

    # ---- moves -----------------------------------------------------------
    def turn_face(self, pos, q):
        """Turn the face at robot position pos (U/D/L/R) by q quarter turns.

        The opposite arm holds the cube. With retract_perpendicular_on_turn
        (default), the two adjacent grippers pull clear first so the turning
        layer can't hit them.
        """
        opp = OPPOSITE[pos]
        perp = PERP[pos] if self.cfg["retract_perpendicular_on_turn"] else ()
        if q == 2:   # pre-wind so the half turn is one ccw -> cw sweep
            self.retract(pos)
            self._go((pos, "ccw"))
            self.extend(pos)
        if perp:
            self.retract(*perp)
        self._go((pos, "ccw" if q == -1 else "cw"))
        if perp:
            self.extend(*perp)
        self.retract(pos)
        self._go((pos, "mid"))
        self.extend(pos)
        if self.sim:
            self.sim.turn(self.orient.face_at(pos), q)
        self.stats["turns"] += 1

    def roll(self, pos, q):
        """Roll the whole cube with arm pos and its opposite (q clockwise as seen from pos)."""
        opp, others = OPPOSITE[pos], PERP[pos]
        if q == 2:
            self.retract(pos, opp)
            self._go((pos, "ccw"), (opp, "cw"))
            self.extend(pos, opp)
            self.retract(*others)
            self._go((pos, "cw"), (opp, "ccw"))
        else:
            self.retract(*others)
            self._go((pos, "cw" if q == 1 else "ccw"), (opp, "ccw" if q == 1 else "cw"))
        self.extend(*others)
        self.retract(pos, opp)
        self._go((pos, "mid"), (opp, "mid"))
        self.extend(pos, opp)
        self.orient.roll(pos, q)
        self.stats["rolls"] += 1

    def capture(self, grab):
        """Photograph the back face, once per entry in camera.photos.

        Default: first with L+R pulled back (cube held by U+D), then with U+D
        pulled back (held by L+R). Each sticker is taken from the photos where
        no gripper hides it; corners and centre are averaged over all photos.
        """
        shots = []
        for arms in self.cfg["camera"]["photos"]:
            self.retract(*arms)
            try:
                shots.append((grab(), {a for a in ARMS if self.ext[a]}))
            finally:
                self.extend(*arms)
        out = []
        for r in range(3):
            row = []
            for c in range(3):
                blocker = blocking_arm(r, c)
                clear = [g[r][c] for g, ext in shots if blocker not in ext]
                if not clear:
                    raise SafetyError(f"No photo shows cell ({r},{c}) - the {blocker} arm is "
                                      "extended in every photo; check camera.photos")
                row.append(np.mean(clear, axis=0))
            out.append(row)
        return out

    def scan_plan(self):
        return scan_plan(self.orient, CAMERA_POS, ROLLS)

    def _bring_to_side(self, face, upcoming):
        """Roll so `face` reaches an arm, preferring rolls that also suit the next moves."""
        best = None
        for pos, q in roll_options(("R", "U"), (1, -1)):
            o = self.orient.copy()
            o.roll(pos, q)
            score = 0
            for f in upcoming:
                if o.position_of(f) in NO_ARM:
                    break
                score += 1
            if best is None or score > best[0]:
                best = (score, pos, q)
        self.roll(best[1], best[2])

    def run(self, tokens):
        moves = [parse_move(t) for t in tokens]
        for i, (face, q) in enumerate(moves):
            if self.orient.position_of(face) in NO_ARM:
                self._bring_to_side(face, [f for f, _ in moves[i + 1:i + 4]])
            pos = self.orient.position_of(face)
            suffix = {1: "", -1: "'", 2: "2"}[q]
            self.log(f"  {face}{suffix:<2} -> arm {pos}")
            self.turn_face(pos, q)
