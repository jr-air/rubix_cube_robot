#!/usr/bin/env python3
"""Calibration tools.

  python3 calibrate.py servos                  # set every servo position by keyboard
  python3 calibrate.py camera                  # line up the sticker grid (needs a desktop/VNC)
  python3 calibrate.py camera --snapshot       # over SSH: save calib_snapshot.jpg instead
  python3 calibrate.py camera --hold-cube      # robot grips the cube; keys 1/2 open arms as for each photo
"""
import argparse
import curses
import sys

import config
from config import ARMS
from maestro import Maestro
from config import MIN_GAP, NAMES, check_positions

HELP = [
    "Up/Down: pick servo   Left/Right: -/+10us   , .: -/+1us   [ ]: -/+50us   space: send",
    "Slide servo:  e = save EXTEND (gripping cube)   r = save RETRACT (clear of cube)",
    "Turn servo:   a = save CCW   m = save MID   c = save CW",
    "   CW = the face this gripper holds turns clockwise, seen from behind the arm",
    "   looking at the cube. CCW/CW must be exactly 90 deg either side of MID.",
    "g: go to next saved position   x: limp (stop pulses)   w: write config   q: quit",
    "Move the servo to each position FIRST (watch 'now' change), then press its save key.",
]


def servo_ui(stdscr, cfg, maestro):
    curses.curs_set(0)
    stdscr.keypad(True)
    items = [(arm, kind) for arm in ARMS for kind in ("slide", "turn")]
    names = NAMES
    save_keys = {"slide": {"e": "extend", "r": "retract"},
                 "turn": {"a": "ccw", "m": "mid", "c": "cw"}}
    steps = {curses.KEY_LEFT: -10, curses.KEY_RIGHT: 10, ord(","): -1, ord("."): 1,
             ord("["): -50, ord("]"): 50}
    cur = {}
    for arm, kind in items:
        p = cfg["arms"][arm]["positions"]
        cur[(arm, kind)] = p["retract"] if kind == "slide" else p["mid"]
    start = dict(cur)          # value shown when the tool opened, for the "moved" figure
    sent = set()               # servos that have been sent a position this session
    saved_now = {k: {} for k in items}   # positions saved this session
    cycle = {k: 0 for k in items}
    sel, dirty, msg = 0, False, "Start with the cube OUT of the robot."

    while True:
        stdscr.erase()
        for i, line in enumerate(HELP):
            stdscr.addstr(i, 0, line[:curses.COLS - 1])
        top = len(HELP) + 1
        for i, (arm, kind) in enumerate(items):
            ch = cfg["arms"][arm][f"{kind}_channel"]
            pos = cfg["arms"][arm]["positions"]
            saved = "  ".join(f"{n}={pos[n]}" for n in names[kind])
            k = (arm, kind)
            moved = f"({cur[k] - start[k]:+d})" if k in sent else "(not sent)"
            line = f"{'>' if i == sel else ' '} {arm} {kind:<5} ch{ch:<2} now {cur[k]:>5} {moved:<11} {saved}"
            stdscr.addstr(top + i, 0, line[:curses.COLS - 1], curses.A_REVERSE if i == sel else 0)
        stdscr.addstr(top + len(items) + 1, 0, (msg + ("   [unsaved]" if dirty else ""))[:curses.COLS - 1])
        stdscr.refresh()

        key = stdscr.getch()
        arm, kind = items[sel]
        chan = cfg["arms"][arm][f"{kind}_channel"]
        msg = ""
        if key == curses.KEY_UP:
            sel = (sel - 1) % len(items)
        elif key == curses.KEY_DOWN:
            sel = (sel + 1) % len(items)
        elif key in steps:
            lim = cfg["pulse_limits"]
            cur[(arm, kind)] = max(lim["min"], min(lim["max"], cur[(arm, kind)] + steps[key]))
            if cur[(arm, kind)] in (lim["min"], lim["max"]):
                msg = (f"At pulse_limits {lim['min']}-{lim['max']} us (config.json). "
                       "Widen it and the Maestro's channel limits to go further.")
            maestro.set_target(chan, cur[(arm, kind)])
            sent.add((arm, kind))
        elif key == ord(" "):
            maestro.set_target(chan, cur[(arm, kind)])
            sent.add((arm, kind))
        elif key in (ord(k) for k in save_keys[kind]):
            name = save_keys[kind][chr(key)]
            value = cur[(arm, kind)]
            clash = [(n, v) for n, v in saved_now[(arm, kind)].items()
                     if n != name and abs(v - value) < MIN_GAP]
            if (arm, kind) not in sent:
                msg = (f"NOT SAVED: {arm} {kind} hasn't been moved yet. Move it to the "
                       f"{name} position with the arrow keys first.")
            elif clash:
                n, v = clash[0]
                msg = (f"NOT SAVED: {name}={value} is only {abs(v - value)} us from {n}={v}. "
                       f"Move the servo further (use [ ] for 50 us steps).")
            else:
                cfg["arms"][arm]["positions"][name] = value
                saved_now[(arm, kind)][name] = value
                dirty, msg = True, f"Saved {arm} {name} = {value}"
        elif key == ord("g"):
            name = names[kind][cycle[(arm, kind)] % len(names[kind])]
            cycle[(arm, kind)] += 1
            cur[(arm, kind)] = cfg["arms"][arm]["positions"][name]
            maestro.set_target(chan, cur[(arm, kind)])
            sent.add((arm, kind))
            msg = f"Moved to {name} = {cur[(arm, kind)]} us"
        elif key == ord("x"):
            maestro.set_target(chan, 0)
            msg = f"{arm} {kind} limp"
        elif key == ord("w"):
            problems = check_positions(cfg)
            cfg["calibrated"] = not problems
            config.save(cfg)
            dirty = False
            if problems:
                msg = (f"Written, but NOT marked calibrated ({len(problems)} problem(s)). "
                       f"First: {problems[0]}")
            else:
                msg = f"Written to {config.CONFIG_PATH} - all positions look good."
        elif key == ord("q"):
            if dirty:
                msg = "Unsaved changes: press w to write, or Q to quit without saving."
            else:
                return
        elif key == ord("Q"):
            return


def camera_ui(cfg, snapshot, hold_cube):
    import cv2
    from vision import Camera

    robot = None
    if hold_cube:
        from robot import Robot
        robot = Robot(cfg, Maestro(cfg["serial_port"]))
        robot.setup()
        robot.load_cube()

    cam = Camera(cfg["camera"])
    g = cfg["camera"]["grid"]
    try:
        if snapshot:
            frame = cam.read()
            cv2.imwrite("calib_snapshot.jpg", cam.draw(frame, cam.sample(frame)))
            print("Saved calib_snapshot.jpg. Adjust camera.grid in config.json and repeat.")
            return
        # No key here needs Shift: the window library often reports Shift+s as plain "s".
        print("w/a/s/d move grid 2px   i/j/k/l move 10px   - = grid size 2px   , . grid size 20px\n"
              "[ ] box size 2px   ; ' box size 10px   r rotate 90   m mirror   z/x zoom in/out\n"
              "p print colours   v or Enter SAVE   q quit")
        if robot:
            print("1/2: pull back the arms for photo 1 or 2   0: all arms gripping")
        while True:
            frame = cam.read(flush=0)
            img = cam.draw(frame, cam.sample(frame))
            info = (f"grid {g['spacing']}px  box {g['sample']}px  centre ({g['cx']},{g['cy']})  "
                    f"zoom {cfg['camera'].get('zoom', 1.0):.1f}x   v/Enter = save")
            cv2.putText(img, info, (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
            cv2.imshow("calibrate", img)
            k = cv2.waitKey(30) & 0xFF
            if k == 255:
                continue
            c = chr(k).lower()
            moves = {"a": (-2, 0), "d": (2, 0), "w": (0, -2), "s": (0, 2),
                     "j": (-10, 0), "l": (10, 0), "i": (0, -10), "k": (0, 10)}
            if c in moves:
                g["cx"] += moves[c][0]
                g["cy"] += moves[c][1]
            elif c in "=+": g["spacing"] += 2
            elif c in "-_": g["spacing"] = max(10, g["spacing"] - 2)
            elif c in ".>": g["spacing"] += 20
            elif c in ",<": g["spacing"] = max(10, g["spacing"] - 20)
            elif c in "]}": g["sample"] += 2
            elif c in "[{": g["sample"] = max(2, g["sample"] - 2)
            elif c in "'\"": g["sample"] += 10
            elif c in ";:": g["sample"] = max(2, g["sample"] - 10)
            elif c == "r": cfg["camera"]["rotation"] = (cfg["camera"]["rotation"] + 90) % 360
            elif c == "m": cfg["camera"]["mirror"] = not cfg["camera"]["mirror"]
            elif c in "zx":
                z = cfg["camera"].get("zoom", 1.0) + (0.1 if c == "z" else -0.1)
                cfg["camera"]["zoom"] = round(min(4.0, max(1.0, z)), 1)
                print(f"zoom {cfg['camera']['zoom']:.1f}x")
            elif c == "p":
                for row in cam.sample(frame):
                    print("  ".join(f"({int(b)},{int(gg)},{int(r)})" for b, gg, r in row))
            elif c == "v" or k in (10, 13):
                config.save(cfg)
                print(f"Saved to {config.CONFIG_PATH}")
            elif robot and c.isdigit():
                n = int(c)
                robot.extend(*[a for a in ARMS if not robot.ext[a]])
                if 1 <= n <= len(cfg["camera"]["photos"]):
                    robot.two_ok = True
                    robot.retract(*cfg["camera"]["photos"][n - 1])
            elif c == "q":
                break
        cv2.destroyAllWindows()
    finally:
        cam.close()
        if robot:
            robot.extend(*[a for a in ARMS if not robot.ext[a]])
            input("Press Enter to open the arms...")
            robot.release_cube()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["servos", "camera"])
    ap.add_argument("--snapshot", action="store_true")
    ap.add_argument("--hold-cube", action="store_true")
    args = ap.parse_args()
    cfg = config.load()

    if args.what == "servos":
        maestro = Maestro(cfg["serial_port"])
        try:
            curses.wrapper(servo_ui, cfg, maestro)
        finally:
            maestro.close()
    else:
        if args.hold_cube and not cfg["calibrated"]:
            sys.exit("Calibrate the servos first.")
        camera_ui(cfg, args.snapshot, args.hold_cube)


if __name__ == "__main__":
    main()
