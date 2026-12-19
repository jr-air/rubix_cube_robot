"""Turns cube moves into servo actions for the 4-arm robot.

Arms grip the cube on top (U), bottom (D), left (L) and right (R). Each arm
has a slide servo (extend = gripping, retract = clear) and a turn servo with
three angles: ccw / mid / cw. "cw" means the face that arm holds turns
clockwise as seen from that arm's side.

Gripper angles and collisions
-----------------------------
At "mid" a gripper's jaws run front-to-back. This is the SAFE angle: all four
arms can grip at once when every gripper is at mid (the safe position).
At ccw/cw the jaws run top-bottom (on L/R) or left-right (on U/D) and reach the
edges shared with the neighbouring arms. Two ADJACENT arms (one of U/D and one
of L/R) must never both be gripping while both are off mid, and a gripping arm
may only turn while its gripping neighbours are at mid.

So a face turn happens with the other three arms gripping. Afterwards that arm
stays turned (it does not collide with its mid-angle neighbours) and is reset
only when needed: it retracts, returns to mid, and grips again while the other
three hold the cube. Opposite arms (U+D or L+R) can turn their faces at the
same time.

The cube is always held by at least three arms, except while rolling it and
for photos, when one opposite pair holds it.

The camera sits behind the cube and photographs the back (B) face. Front (F)
and back (B) have no arm, so the cube is rolled to reach them.

Every servo command passes through _check(), which refuses anything that
breaks these rules (SafetyError).
"""
import functools
import sys
import time

import numpy as np

from geometry import FACE_AXES, NORMAL, OPPOSITE, Orientation, parse_move, roll_options, scan_plan

ARMS = ("U", "D", "L", "R")
PERP = {"U": ("L", "R"), "D": ("L", "R"), "L": ("U", "D"), "R": ("U", "D")}
NO_ARM = ("F", "B")
CAMERA_POS = "B"
ROLLS = roll_options(("R", "U"))   # roll with the L+R pair or the U+D pair
SLIDE_POS = ("extend", "retract")
ANGLE = {"ccw": -1, "mid": 0, "cw": 1}
ANGLE_NAME = {v: k for k, v in ANGLE.items()}


class SafetyError(RuntimeError):
    pass


SUFFIX = {1: "", -1: "'", 2: "2"}


def labelled(make_label):
    """Decorator: name what a method is doing, for --step mode."""
    def deco(fn):
        @functools.wraps(fn)
        def wrapper(self, *a, **k):
            self._ctx.append(make_label(self, *a, **k))
            try:
                return fn(self, *a, **k)
            finally:
                self._ctx.pop()
        return wrapper
    return deco


def getkey(prompt):
    """Read one key without needing Enter (falls back to a line when not a terminal)."""
    print(prompt, end="", flush=True)
    if not sys.stdin.isatty():
        return sys.stdin.readline().strip().lower()[:1]
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    print()
    return ch.lower()


def blocking_arm(r, c):
    """Which arm's gripper hides camera cell (r, c) when extended, or None.

    A gripper pokes out past the middle edge sticker of the photographed face
    next to it. Corners and the centre are never hidden.
    """
    if (r == 1) == (c == 1):
        return None
    n, right, up = (np.array(v) for v in FACE_AXES[CAMERA_POS])
    p = n + (c - 1) * right + (1 - r) * up
    for arm in ARMS:
        if p @ NORMAL[arm] == 1:
            return arm
    return None


class Robot:
    def __init__(self, cfg, maestro, sim=None, fast=False, log=print, step=False):
        self.cfg = cfg
        self.maestro = maestro
        self.sim = sim          # CubeSim for dry runs
        self.fast = fast        # skip waits (dry run)
        self.log = log
        self.orient = Orientation()
        self.stats = {"turns": 0, "rolls": 0, "resets": 0}
        # Tracked state for the safety check. Unknown at power-up, so
        # load_cube() starts by opening everything.
        self.ext = {a: False for a in ARMS}
        self.angle = {a: 0 for a in ARMS}
        self.loading = False    # load/unload: holding rule off
        self.two_ok = False     # roll/photo: one opposite pair may hold alone
        self.step = step        # --step: pause before every servo command
        self.step_no = 0
        self._ctx = []          # what the robot is doing, innermost last

    # ---- safety ------------------------------------------------------------
    def _check_adjacent(self, ext, angle, moving=()):
        for a in ("U", "D"):
            for b in ("L", "R"):
                if ext[a] and ext[b]:
                    a_off = angle[a] != 0 or a in moving
                    b_off = angle[b] != 0 or b in moving
                    if a_off and b_off:
                        raise SafetyError(f"{a} and {b} grippers would collide: both gripping "
                                          "with neither at the front/back (mid) angle")

    def _check(self, moves):
        slides = {a: n for a, n in moves if n in SLIDE_POS}
        turns = {a: ANGLE[n] for a, n in moves if n not in SLIDE_POS}
        if slides and turns:
            raise SafetyError("Slide and turn servos must not move at the same time")

        if slides:
            ext = {a: slides[a] == "extend" if a in slides else self.ext[a] for a in ARMS}
            if not self.loading:
                held = [a for a in ARMS if ext[a]]
                pair = len(held) == 2 and OPPOSITE[held[0]] == held[1]
                if len(held) < 3 and not (self.two_ok and pair):
                    raise SafetyError(f"Only {held} would be holding the cube")
            self._check_adjacent(ext, self.angle)

        if turns:
            moving = [a for a, v in turns.items() if self.ext[a] and v != self.angle[a]]
            self._check_adjacent(self.ext, self.angle, moving)
            new = dict(self.angle)
            new.update(turns)
            for a in moving:
                o = OPPOSITE[a]
                holding = [q for q in PERP[a] if self.ext[q]]
                if holding:      # face turn: the other three must grip
                    if len(holding) < 2 or not self.ext[o]:
                        raise SafetyError(f"Turning the {a} face needs the other three arms gripping")
                else:            # roll: opposite arm turns the other way
                    if not (o in moving and new[o] - self.angle[o] == -(new[a] - self.angle[a])):
                        raise SafetyError(f"Rolling the cube with {a} needs {o} turning with it")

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
        if not moves:          # e.g. extend() when every arm is already extended
            return
        self._check(moves)
        if self.step:
            self._pause(moves)
        kinds = set()
        for arm, name in moves:
            kind = "slide" if name in SLIDE_POS else "turn"
            us = self.cfg["arms"][arm]["positions"][name]
            self.maestro.set_target(self._ch(arm, kind), us)
            kinds.add(kind)
            if kind == "slide":
                self.ext[arm] = name == "extend"
            else:
                self.angle[arm] = ANGLE[name]
        self._wait(kinds)

    def state_str(self):
        return "  ".join(f"{a}:{'grip' if self.ext[a] else 'open'}/{ANGLE_NAME[self.angle[a]]}" for a in ARMS)

    def _pause(self, moves):
        self.step_no += 1
        nxt = ", ".join(f"{arm} {'slide' if n in SLIDE_POS else 'turn'} -> {n} "
                        f"({self.cfg['arms'][arm]['positions'][n]} us)" for arm, n in moves)
        print(f"\n[step {self.step_no}] " + (" > ".join(self._ctx) or "-"))
        print(f"   now:  {self.state_str()}")
        print(f"   next: {nxt}")
        key = getkey("   any key = do it,  c = continue without stopping,  q = quit: ")
        if key == "q":
            raise KeyboardInterrupt
        if key == "c":
            self.step = False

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

    @labelled(lambda self, arm, target: f"re-grip {arm} at {ANGLE_NAME[target]}")
    def _set_angle(self, arm, target):
        """Re-grip `arm` at another angle: retract, turn, grip again
        (the other three arms hold the cube meanwhile)."""
        if self.angle[arm] == target:
            return
        if not self.ext[arm]:
            self._go((arm, ANGLE_NAME[target]))
            return
        if target != 0:   # gripping off-mid: gripping neighbours must be at mid
            for q in PERP[arm]:
                if self.ext[q]:
                    self._set_angle(q, 0)
        self.retract(arm)
        self._go((arm, ANGLE_NAME[target]))
        self.extend(arm)
        self.stats["resets"] += 1

    def make_safe(self):
        """Return every gripper to mid, one arm at a time."""
        for a in ARMS:
            self._set_angle(a, 0)

    # ---- loading -----------------------------------------------------------
    @labelled(lambda self, prompt=True: "load cube")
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

    @labelled(lambda self, bottom_delay=None: "release cube")
    def release_cube(self, bottom_delay=None):
        """Open top, left and right; the bottom arm lets go a moment later so
        the cube rests on it and is easy to lift out."""
        delay = self.cfg["release_bottom_delay"] if bottom_delay is None else bottom_delay
        self.loading = True
        try:
            self.retract("U", "L", "R")
            if not self.fast:
                time.sleep(delay)
            self.retract("D")
        finally:
            self.loading = False

    # ---- face turns --------------------------------------------------------
    def _prepare_turn(self, pos, q):
        for a in PERP[pos]:            # neighbours to front/back first
            self._set_angle(a, 0)
        a = self.angle[pos]
        if q == 2:
            if a == 0:
                self._set_angle(pos, -1)   # wind up for a single 180 deg sweep
        elif not -1 <= a + q <= 1:
            self._set_angle(pos, 0)

    @labelled(lambda self, turns: "turn " + " + ".join(
        f"{self.orient.face_at(p)}{SUFFIX[q]} with arm {p}" for p, q in turns))
    def turn_faces(self, turns):
        """Turn one face, or two opposite faces at once: [(pos, q), ...]."""
        for pos, q in turns:
            self._prepare_turn(pos, q)
        targets = []
        for pos, q in turns:
            a = self.angle[pos]
            targets.append((pos, ANGLE_NAME[-a if q == 2 else a + q]))
        self._go(*targets)
        for pos, q in turns:
            if self.sim:
                self.sim.turn(self.orient.face_at(pos), q)
            self.stats["turns"] += 1

    def turn_face(self, pos, q):
        self.turn_faces([(pos, q)])

    # ---- whole-cube rolls ----------------------------------------------------
    def _roll_starts(self, pos, q):
        """Start angles the roll pair needs (keeping current ones if possible)."""
        p, o = self.angle[pos], self.angle[OPPOSITE[pos]]
        if q == 2:
            if p != 0 and o == -p:
                return p, o
            sp = p if p != 0 else (-o if o != 0 else -1)
            return sp, -sp
        return (p if -1 <= p + q <= 1 else 0), (o if -1 <= o - q <= 1 else 0)

    @labelled(lambda self, pos, q: f"roll whole cube with {pos}+{OPPOSITE[pos]} "
              f"({ {1: 'quarter, cw from ' + pos, -1: 'quarter, ccw from ' + pos, 2: 'half'}[q] })")
    def roll(self, pos, q):
        """Roll the whole cube with arm pos and its opposite (q clockwise as seen from pos)."""
        opp, others = OPPOSITE[pos], PERP[pos]
        sp, so = self._roll_starts(pos, q)
        self._set_angle(pos, sp)
        self._set_angle(opp, so)
        tp, to = (-sp, -so) if q == 2 else (sp + q, so - q)
        self.two_ok = True
        try:
            self.retract(*others)
            self._go((pos, ANGLE_NAME[tp]), (opp, ANGLE_NAME[to]), *[(a, "mid") for a in others])
            self.extend(*others)
        finally:
            self.two_ok = False
        self.orient.roll(pos, q)
        self.stats["rolls"] += 1

    def _bring_to_side(self, face, upcoming):
        """Roll so `face` reaches an arm, preferring rolls that suit the next
        moves and need the fewest re-grips."""
        best = None
        for pos, q in roll_options(("R", "U"), (1, -1)):
            o = self.orient.copy()
            o.roll(pos, q)
            score = 0
            for f in upcoming:
                if o.position_of(f) in NO_ARM:
                    break
                score += 1
            sp, so = self._roll_starts(pos, q)
            regrips = (sp != self.angle[pos]) + (so != self.angle[OPPOSITE[pos]])
            key = (score, -regrips)
            if best is None or key > best[0]:
                best = (key, pos, q)
        self.roll(best[1], best[2])

    # ---- camera ------------------------------------------------------------
    def capture(self, grab):
        """Photograph the back face, once per entry in camera.photos.

        Default: L+R pull back (U+D hold), then U+D pull back (L+R hold).
        Pulled-back arms return to mid before gripping again. Each sticker is
        taken from the photos where no gripper hides it.
        """
        shots = []
        for i, arms in enumerate(self.cfg["camera"]["photos"]):
            self.two_ok = True
            self._ctx.append(f"photo {i + 1} of back face ({'+'.join(arms)} open)")
            try:
                self.retract(*arms)
                self._go(*[(a, "mid") for a in arms])
                shots.append((grab(), {a for a in ARMS if self.ext[a]}))
                self.extend(*arms)
            finally:
                self.two_ok = False
                self._ctx.pop()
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

    # ---- solution ------------------------------------------------------------
    def run(self, tokens):
        moves = [parse_move(t) for t in tokens]
        i = 0
        while i < len(moves):
            face, q = moves[i]
            if self.orient.position_of(face) in NO_ARM:
                self._ctx.append(f"move {i + 1}/{len(moves)}: bring face {face} to an arm")
                try:
                    self._bring_to_side(face, [f for f, _ in moves[i + 1:i + 4]])
                finally:
                    self._ctx.pop()
            pos = self.orient.position_of(face)
            batch = [(pos, q)]
            if (self.cfg["parallel_opposite_turns"] and i + 1 < len(moves)
                    and self.orient.position_of(moves[i + 1][0]) == OPPOSITE[pos]):
                batch.append((OPPOSITE[pos], moves[i + 1][1]))
            names = " + ".join(f"{self.orient.face_at(p)}{SUFFIX[qq]}" for p, qq in batch)
            self.log(f"  move {i + 1}/{len(moves)}: " + " + ".join(
                f"{self.orient.face_at(p)}{SUFFIX[qq]} (arm {p})" for p, qq in batch))
            self._ctx.append(f"move {i + 1}/{len(moves)} ({names})")
            try:
                self.turn_faces(batch)
            finally:
                self._ctx.pop()
            i += len(batch)
