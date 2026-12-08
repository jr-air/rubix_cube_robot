"""Turns cube moves into servo actions for the 4-arm robot.

Arms grip the cube on top (U), bottom (D), left (L) and right (R). Each arm
has a slide servo (extend = gripping, retract = clear) and a turn servo
(ccw / mid / cw). "cw" means the face that arm holds turns clockwise as seen
from that arm's side. Resting state: all arms extended, grippers at mid.
The camera sits behind the cube and photographs the back (B) face.
Front (F) and back (B) faces have no arm, so the cube is rolled to reach them.
"""
import time

from geometry import OPPOSITE, Orientation, parse_move, roll_options, scan_plan

ARMS = ("U", "D", "L", "R")
PERP = {"U": ("L", "R"), "D": ("L", "R"), "L": ("U", "D"), "R": ("U", "D")}
NO_ARM = ("F", "B")
CAMERA_POS = "B"
ROLLS = roll_options(("R", "U"))   # roll with the L+R pair or the U+D pair


class Robot:
    def __init__(self, cfg, maestro, sim=None, fast=False, log=print):
        self.cfg = cfg
        self.maestro = maestro
        self.sim = sim          # CubeSim for dry runs
        self.fast = fast        # skip waits (dry run)
        self.log = log
        self.orient = Orientation()
        self.stats = {"turns": 0, "rolls": 0}

    # ---- low level -------------------------------------------------------
    def _ch(self, arm, kind):
        return self.cfg["arms"][arm][f"{kind}_channel"]

    def setup(self):
        for arm in ARMS:
            for kind in ("slide", "turn"):
                ch = self._ch(arm, kind)
                self.maestro.set_speed(ch, self.cfg["speed"][kind])
                self.maestro.set_accel(ch, self.cfg["accel"][kind])

    def _go(self, *moves):
        """moves: (arm, position name). All start together, then we wait."""
        kinds = set()
        for arm, name in moves:
            kind = "slide" if name in ("extend", "retract") else "turn"
            us = self.cfg["arms"][arm]["positions"][name]
            self.maestro.set_target(self._ch(arm, kind), us)
            kinds.add(kind)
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
        self.retract(*ARMS)
        self._go(*[(a, "mid") for a in ARMS])
        if prompt:
            input("Hold the cube in the centre and press Enter (keep holding until all arms close)...")
        self.extend("D")
        self.extend("L", "R")
        self.extend("U")
        self.orient = Orientation()

    def release_cube(self):
        self.retract(*ARMS)

    # ---- moves -----------------------------------------------------------
    def turn_face(self, pos, q):
        """Turn the face at robot position pos (U/D/L/R) by q quarter turns."""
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
        """Take a picture of the back face. Any arms listed in
        camera.retract_arms are pulled clear first (if they block the view)."""
        arms = tuple(self.cfg["camera"].get("retract_arms", ()))
        if arms:
            self.retract(*arms)
        try:
            return grab()
        finally:
            if arms:
                self.extend(*arms)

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
