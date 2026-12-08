"""Turns cube moves into servo actions for the 4-arm robot.

Each arm (L, R, F, B) has a slide servo (extend = gripping, retract = clear)
and a turn servo (ccw / mid / cw). "cw" means the face that arm holds turns
clockwise as seen from that arm's side. Resting state: all arms extended,
all grippers at mid.
"""
import time

from geometry import FACES, OPPOSITE, Orientation, parse_move

ARMS = ("L", "R", "F", "B")
PERP = {"L": ("F", "B"), "R": ("F", "B"), "F": ("L", "R"), "B": ("L", "R")}
CAMERA_POS = "F"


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
        self.extend("L", "R")
        self.extend("F", "B")
        self.orient = Orientation()

    def release_cube(self):
        self.retract(*ARMS)

    # ---- moves -----------------------------------------------------------
    def turn_face(self, pos, q):
        """Turn the face at robot position pos (L/R/F/B) by q quarter turns."""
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
        """Pull the camera-side arm clear, take a picture, close it again."""
        self.retract(CAMERA_POS)
        try:
            return grab()
        finally:
            self.extend(CAMERA_POS)

    def _bring_to_side(self, face, upcoming):
        """Roll so `face` reaches an arm, preferring rolls that also suit the next moves."""
        best = None
        for pos, q in (("R", 1), ("R", -1), ("F", 1), ("F", -1)):
            o = self.orient.copy()
            o.roll(pos, q)
            score = 0
            for f in upcoming:
                if o.position_of(f) in "UD":
                    break
                score += 1
            if best is None or score > best[0]:
                best = (score, pos, q)
        self.roll(best[1], best[2])

    def run(self, tokens):
        moves = [parse_move(t) for t in tokens]
        for i, (face, q) in enumerate(moves):
            if self.orient.position_of(face) in ("U", "D"):
                self._bring_to_side(face, [f for f, _ in moves[i + 1:i + 4]])
            pos = self.orient.position_of(face)
            suffix = {1: "", -1: "'", 2: "2"}[q]
            self.log(f"  {face}{suffix:<2} -> arm {pos}")
            self.turn_face(pos, q)
