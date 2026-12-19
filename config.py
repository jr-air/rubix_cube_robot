"""Load and save config.json (servo positions, timing, camera settings)."""
import copy
import json
import os

CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")
ARMS = ("U", "D", "L", "R")


def _arm(slide_ch, turn_ch):
    return {
        "slide_channel": slide_ch,   # HS-311: pushes the gripper in / pulls it out
        "turn_channel": turn_ch,     # DS3218: turns the gripper
        # Pulse widths in microseconds. Placeholders: run `python3 calibrate.py servos`.
        "positions": {"extend": 1700, "retract": 1300,
                      "ccw": 600, "mid": 1500, "cw": 2400},
    }


DEFAULT = {
    "calibrated": False,
    "serial_port": "/dev/ttyACM0",
    # Arms grip top (U), bottom (D), left (L) and right (R).
    "arms": {"U": _arm(0, 1), "D": _arm(2, 3), "L": _arm(4, 5), "R": _arm(6, 7)},
    # Maestro speed units: 0.25 us per 10 ms (0 = no limit). Accel 0 = no limit.
    "speed": {"slide": 40, "turn": 50},
    "accel": {"slide": 0, "turn": 0},
    # Extra pause (s) after the Maestro reports a move is done. If speed is 0,
    # the Maestro can't tell when the servo arrives, so raise these to ~0.4-0.6.
    "settle": {"slide": 0.12, "turn": 0.15},
    "move_timeout": 3.0,
    # Range the calibration tool lets you move a servo to (us). Must be inside
    # the Maestro's channel min/max, or the Maestro clips the pulse.
    "pulse_limits": {"min": 500, "max": 2500},
    # Turn opposite faces (e.g. U and D) at the same time when the solution
    # has them back to back.
    "parallel_opposite_turns": True,
    # When solved: top, left and right open, then the bottom arm opens this
    # many seconds later so the cube can be lifted off it.
    "release_bottom_delay": 1.5,
    "camera": {
        "index": 0, "width": 640, "height": 480,
        "rotation": 0,        # 0/90/180/270: rotate image so the robot's top is up
        "mirror": False,
        "zoom": 1.0,          # digital zoom (1.0 = off); crops the centre of the image
        "grid": {"cx": 320, "cy": 240, "spacing": 90, "sample": 14},
        "warmup_frames": 5,
        # Camera is behind the cube, facing the back face. One photo per entry:
        # the arms listed pull back for that photo, then grip again.
        "photos": [["L", "R"], ["U", "D"]],
    },
}


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def load(path=CONFIG_PATH):
    if os.path.exists(path):
        with open(path) as f:
            return _merge(DEFAULT, json.load(f))
    return copy.deepcopy(DEFAULT)


def save(cfg, path=CONFIG_PATH):
    with open(path, "w") as f:
        json.dump(cfg, f, indent=2)


MIN_GAP = 50   # us: two positions of one servo closer than this are almost certainly a mistake
NAMES = {"slide": ["extend", "retract"], "turn": ["ccw", "mid", "cw"]}


def check_positions(cfg):
    """Return a list of problems with the saved positions (empty if all look sane)."""
    problems = []
    for arm in ARMS:
        p = cfg["arms"][arm]["positions"]
        for kind, names in NAMES.items():
            for i, a in enumerate(names):
                for b in names[i + 1:]:
                    if abs(p[a] - p[b]) < MIN_GAP:
                        problems.append(f"{arm} {kind}: {a}={p[a]} and {b}={p[b]} are only "
                                        f"{abs(p[a] - p[b])} us apart")
        if not min(p["ccw"], p["cw"]) < p["mid"] < max(p["ccw"], p["cw"]):
            problems.append(f"{arm} turn: mid={p['mid']} must lie between ccw={p['ccw']} and cw={p['cw']}")
    return problems
