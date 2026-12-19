# 4-arm Rubik's cube robot (Raspberry Pi + Pololu Mini Maestro 18)

Four arms grip the cube on the **top (U), bottom (D), left (L) and right (R)**.
Each has an HS-311 that slides the gripper in or out and a 180° DS3218 that
turns it. Each gripper covers the centre square of its face. The webcam sits
**behind** the cube and photographs the back face twice: once with the left and
right arms pulled back (U+D hold the cube), then with the top and bottom arms
pulled back (L+R hold it). Each edge sticker is read from the photo where no
gripper hides it.
The robot rolls the cube to scan all six faces, solves it with Kociemba's
two-phase algorithm (about 20 moves), then performs the moves. When a move is
on the front or back face, which have no arm, it rolls the cube first.

| File | Purpose |
|---|---|
| `solve.py` | Main program: load, scan, solve, execute |
| `calibrate.py` | Servo positions (keyboard) and camera grid |
| `robot.py` | Moves → servo sequences, cube orientation tracking |
| `geometry.py` | Facelet layout, rotations, scan planning |
| `vision.py` | Camera, sticker sampling, colour matching |
| `maestro.py` | Maestro serial driver |
| `sim.py` | Virtual cube for `--dry-run` |
| `config.json` | Created when you first save calibration |

## 1. One-time Maestro setup (Maestro Control Center, on any PC)

- **Serial Settings → Serial mode: USB Dual Port.**
- **Channel Settings:** the factory pulse limits are 992–2000 µs, and the
  Maestro clamps anything outside them. Set min to 500 and max to 2500 for
  channels 0–7, then **Apply Settings**.
- Default wiring (change in `config.json` if yours differs):
  U slide 0, U turn 1, D slide 2, D turn 3, L slide 4, L turn 5, R slide 6, R turn 7.
  Channels 8–17 are unused. The code also works on a Mini Maestro 12.

![Wiring diagram](docs/wiring.svg)

**Power:** the Maestro has two power inputs.

- **VIN** powers the Maestro's own electronics and accepts 5–16 V.
- **Servo power (VSRV)** is passed straight to the servos, with no regulator.
  Whatever voltage you connect here, every servo gets.

The HS-311 is rated 4.8–6.0 V, and the DS3218 up to about 6.8 V. All 8 servos
share one power rail, so **the servo supply must not exceed 6 V**, even though
VIN accepts up to 16 V. More than 6 V can damage the HS-311s.

Use a 6 V supply rated 10 A or more. A DS3218 can draw over 2 A at stall, so the
Pi and USB can't power the servos. Wire it in one of two ways:

- **One supply (simplest):** connect the 6 V supply to the servo power pins and put the
  blue shorting block on the **VSRV=VIN** pins. That powers the Maestro from the same 6 V.
- **Two supplies:** feed the servo power pins with 6 V and VIN with anything from 5 to 16 V.
  **Remove the VSRV=VIN jumper**, or the higher VIN voltage reaches the servos.

Either way, connect the grounds of the supply, the Maestro and the Pi together.

## 2. Raspberry Pi setup

```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-scipy python3-serial python3-dev build-essential
python3 -m venv --system-site-packages ~/cubeenv
source ~/cubeenv/bin/activate
pip install kociemba
sudo usermod -aG dialout,video $USER     # then log out and back in
```

Run `source ~/cubeenv/bin/activate` in each new terminal before using the scripts.

## 3. Calibrate the servos (do this with the cube OUT)

```bash
python3 calibrate.py servos
```

For each arm:
- **Slide:** find the position where the gripper firmly holds the cube face, and save it with `e`.
  Then find the position where the gripper is fully clear of the cube, even while turning, and save it with `r`.
- **Turn:** save the middle position with `m`. This is the safe angle, with the jaws running
  front-to-back. Then save the position exactly 90° clockwise with `c`,
  and exactly 90° counter-clockwise with `a`. Judge clockwise from the arm's side looking at the cube:
  from above for the top arm, from below for the bottom arm.
  With a 180° servo, these two positions are near the ends of its travel.
- Use `g` to step through the saved positions and check them. Press `w` to write the config.

## 4. Calibrate the camera

With a desktop or VNC session:

```bash
python3 calibrate.py camera --hold-cube
```

The robot grips the cube. Press `1` or `2` to pull back the arms as they will be
for each photo, and `0` to grip with all four. Use `r` to rotate the image (and `m` to mirror it if needed) until
the robot's top arm is at the top of the picture and its left arm is on the picture's right,
as you see it standing behind the robot. Then move and resize the 3×3 grid until
each box sits in the middle of a sticker. Press `v` (or Enter) to save.
Keys: `w`/`a`/`s`/`d` move 2 px, `i`/`j`/`k`/`l` move 10 px, `-`/`=` and `,`/`.` resize the grid
(2 / 20 px), `[`/`]` and `;`/`'` resize the sample boxes (2 / 10 px).
Over SSH, use `--snapshot` instead. Open `calib_snapshot.jpg` and edit
`camera.grid` in `config.json` by hand.

If the cube looks small in the picture, move the camera closer if you can. Otherwise use
`z`/`x` for digital zoom, then line the grid up again.

Colours need no calibration. Each sticker is matched to the face centre colour it is
closest to, with exactly nine stickers per colour. Steady, even lighting still helps a lot.

## 5. Test, then solve

```bash
python3 solve.py --dry-run            # no hardware, virtual scrambled cube
python3 solve.py --moves "R R'"       # watch one arm turn and come back
python3 solve.py --moves "F F'"       # includes a whole-cube roll
python3 solve.py                      # the real thing
python3 solve.py --step               # debug: pause before every servo command
```

`--step` works with any of the above. Before each servo command it shows what the robot is
doing (for example `move 7/21 (R') > turn R' with arm R > re-grip U at mid`), every arm's
state (`grip`/`open` and angle), and which servos will move next. Press any key to do the
step, `c` to run on without stopping, or `q` to stop with the arms holding the cube.

The photos of each scan are saved in `scans/` with the sample boxes drawn on them.
If the program reports an invalid cube, check these photos first.

## Tuning

- `speed` / `accel`: Maestro limits per servo type. Raise them to go faster.
- `settle`: the pause after each move. If `speed` is 0, the Maestro can't report when a servo
  has arrived, so increase this to about 0.4–0.6 s.
- `parallel_opposite_turns` (default `true`): turn opposite faces (U and D, or L and R)
  at the same time when the solution has them back to back.
- `release_bottom_delay` (default 1.5 s): when solved, the top, left and right arms open,
  then the bottom arm opens this much later so you can lift the cube off it.
- `camera.photos`: which arms pull back for each photo. Default `[["L","R"],["U","D"]]`.

## How the arms move safely

- **Safe position:** all four arms gripping with every gripper at **mid** (jaws front-to-back).
- **Collision rule:** a top or bottom arm and a left or right arm (adjacent arms) must never both
  be gripping while both are turned off mid. A gripping arm only turns while its gripping
  neighbours are at mid.
- **Face turn:** the arm turns its face while the other three grip. It then stays turned
  until a neighbour needs to turn. At that point it retracts, returns to mid and grips again,
  while the other three hold the cube. Opposite arms can turn their faces together.
- **Three arms hold the cube** at all times, except during whole-cube rolls and photos,
  when one opposite pair holds it.
- **When solved:** top, left and right open together, then the bottom arm opens after a short delay.

Every servo command is checked against these rules before it's sent. If one would
break a rule, the program stops with `SAFETY STOP` and sends nothing more.

The **retract** position must clear the cube while it rolls. A rolling cube's
corners sweep out about 1.4 times farther than its faces.
