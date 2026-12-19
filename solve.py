#!/usr/bin/env python3
"""Scan, solve and execute.

  python3 solve.py                   # full run on the robot
  python3 solve.py --dry-run         # no hardware: virtual cube, prints the plan
  python3 solve.py --moves "R U R' U'"   # just execute moves (testing)
  python3 solve.py --state <54 chars>    # skip scanning, use this facelet string
"""
import argparse
import os
import sys
import time

import config
from geometry import SOLVED, net
from maestro import FakeMaestro, Maestro
from robot import CAMERA_POS, Robot, SafetyError, blocking_arm


def scan(robot, grab):
    samples = [None] * 54
    plan = robot.scan_plan()
    print(f"Scanning: 6 faces x {len(robot.cfg['camera']['photos'])} photos, {len(plan)} rolls")

    def capture():
        grid = robot.capture(grab)
        idx = robot.orient.view(CAMERA_POS)
        for r in range(3):
            for c in range(3):
                samples[idx[r][c]] = grid[r][c]

    capture()
    for pos, q in plan:
        robot.roll(pos, q)
        capture()
    return samples


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="no hardware; simulate a scrambled cube")
    ap.add_argument("--verbose", action="store_true", help="print every servo command (dry run)")
    ap.add_argument("--moves", help="execute these moves and stop")
    ap.add_argument("--state", help="54-char facelet string (URFDLB order) instead of scanning")
    ap.add_argument("--save-dir", default="scans", help="where to save annotated photos")
    ap.add_argument("--step", action="store_true",
                    help="debug: pause before every servo command (any key = go, c = run on, q = quit)")
    args = ap.parse_args()

    cfg = config.load()
    sim = None
    if args.dry_run:
        from sim import CubeSim
        maestro = FakeMaestro(verbose=args.verbose)
        sim = CubeSim()
        print("Virtual scramble:", " ".join(sim.scramble()))
    else:
        if not cfg["calibrated"]:
            sys.exit("Servos not calibrated yet. Run: python3 calibrate.py servos")
        problems = config.check_positions(cfg)
        if problems:
            sys.exit("Servo positions in config.json look wrong:\n  " + "\n  ".join(problems)
                     + "\nRe-run: python3 calibrate.py servos")
        maestro = Maestro(cfg["serial_port"])

    robot = Robot(cfg, maestro, sim=sim, fast=args.dry_run, step=args.step)
    robot.setup()
    try:
        robot.load_cube(prompt=not args.dry_run)
    except KeyboardInterrupt:
        print("\nStopped while loading the cube.")
        return

    finished = False
    try:
        if args.moves:
            robot.run(args.moves.split())
            robot.make_safe()
            return

        t0 = time.time()
        if args.state:
            facelets = args.state.strip().upper()
        else:
            if sim:
                def grab():   # grey out cells hidden by extended grippers
                    hidden = [(r, c) for r in range(3) for c in range(3)
                              if blocking_arm(r, c) and robot.ext[blocking_arm(r, c)]]
                    return sim.view(robot.orient, CAMERA_POS, hidden)
                cam = None
            else:
                import cv2
                from vision import Camera
                cam = Camera(cfg["camera"])
                os.makedirs(args.save_dir, exist_ok=True)
                shot = [0]

                def grab():
                    frame = cam.read()
                    grid = cam.sample(frame)
                    shot[0] += 1
                    cv2.imwrite(os.path.join(args.save_dir, f"photo{shot[0]:02d}.jpg"), cam.draw(frame, grid))
                    return grid
            samples = scan(robot, grab)
            if cam:
                cam.close()
            from vision import classify
            facelets = classify(samples)

        print("Cube state:\n" + net(facelets))
        if facelets == SOLVED:
            print("Already solved.")
            finished = True
            return

        import kociemba
        try:
            solution = kociemba.solve(facelets)
        except ValueError:
            sys.exit("That isn't a valid cube - a colour was probably misread.\n"
                     f"Check the photos in '{args.save_dir}/' and re-run "
                     "`python3 calibrate.py camera`.")
        tokens = solution.split()
        print(f"Solution ({len(tokens)} moves): {solution}")
        robot.run(tokens)
        print(f"Done: {robot.stats['turns']} face turns, {robot.stats['rolls']} rolls, "
              f"{time.time() - t0:.1f} s")
        if sim:
            print("Virtual cube solved:", sim.is_solved())
        finished = True
    except KeyboardInterrupt:
        print("\nStopped. Arms left holding the cube.")
        return
    except SafetyError as e:
        print(f"\nSAFETY STOP: {e}\nNo further servo moves were sent.")
        return
    finally:
        if finished:
            print("Releasing the cube - lift it off the bottom arm.")
            robot.release_cube()
        elif not args.dry_run:
            try:
                input("Press Enter to open the arms (hold the cube)...")
                robot.release_cube()
            except (KeyboardInterrupt, EOFError):
                pass


if __name__ == "__main__":
    main()
