# droneforge

A small quadcopter flight-control stack in C, built for learning: PID, filters, a quad-X mixer, a physics simulator, tests and a live 3D viewer.
Everything runs on a PC (no hardware needed), and the controllers are written so they can later be moved to a microcontroller.

## Quick start
```bash
make test        # all unit and integration tests
make asan        # the same, with AddressSanitizer + UBSan
make fly         # interactive 3D simulator (raylib window, see below)
make run         # flies the demo mission without graphics and writes flight.csv
python3 tools/plot.py flight.csv   # (needs matplotlib) -> flight.png
```

## 3D simulator (`make fly`)

![3D viewer flying the demo mission (2x speed)](docs/viewer.gif)

`make fly` opens a window that runs the same `sim.c` + `ctrl.c` as the tests, in real time
(1 kHz physics and control, 60 FPS drawing). You do not fly the motors directly: the keys move
the **setpoint** (green sphere) and the cascade controller flies the quad there, exactly like
in the closed-loop tests.

The first `make fly` downloads [raylib](https://www.raylib.com/) 5.5 and builds it into `third_party/`
(about 15 s, needs `curl`). On Ubuntu/WSL2 it also needs the X11/OpenGL headers:
```bash
sudo apt install build-essential curl libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libgl1-mesa-dev
```
On Windows 11 + WSL2 the window opens through WSLg, nothing else to set up.

| Key | What it does |
|---|---|
| `T` / `L` | take off to 2 m / land |
| `W` `A` `S` `D` | move the setpoint forward / left / back / right (relative to the nose) |
| `R` / `F` | setpoint up / down |
| `Q` / `E` | yaw left / right |
| `M` | fly the demo mission (the same one as `make run`); any movement key takes over again |
| `G` | wind on/off (constant 1.1 N push, ~11 % of the weight) |
| `K` | kill motor M0 — the controller cannot handle it yet, that is T038 |
| `B` | kick: random rotation, watch the rate loop catch it |
| `Space` | pause |
| `-` / `+` | slower / faster simulated time (x0.125 … x8) |
| `Backspace` | reset |
| `C` | camera: chase (turns with the quad) / free |
| right mouse drag, arrow keys, wheel | orbit and zoom the camera |
| `H` | show/hide the key help |
| `Esc` | quit |

What you see:
- **Quad**: red arms are the front, rotor discs go from grey to orange with the motor output, the yellow line is the total thrust (0.6 m = hover). It is drawn 2.5x larger than the simulated model so it stays visible.
- **Blue tube**: the last 40 s of flight. **Purple**: the mission waypoints (orange = the current one).
- **HUD**: position, velocity and setpoint, the true attitude next to the **estimated** one (watch the estimated yaw drift away from the true one, that is T019), and the four motor outputs with the hover line.

Without a window: `./build/viewer --shot out.png [seconds]` saves one frame of the demo mission, and
`tools/make_gif.sh` records the whole mission as the GIF above (needs `ffmpeg`). Re-record it when
your changes make the quad fly differently.

### Plots instead (`make run`)
`make run` flies the same demo mission headless and writes `flight.csv`; `tools/plot.py` turns it into:

![Demo mission plot](docs/flight.png)

## Layout
| File | What it does |
|---|---|
| `src/vec3.h` | 3D vector, `clampf`, constants |
| `src/pid.[ch]` | PID: derivative on measurement, conditional-integration anti-windup |
| `src/filter.[ch]` | 1st-order LPF, complementary filter, accelerometer → roll/pitch |
| `src/mixer.[ch]` | Quad-X mixer with saturation handling (first reduce authority, then shift) |
| `src/sim.[ch]` | Quadcopter physics (thrust, torques, motor lag, drag, wind) + noisy IMU |
| `src/ctrl.[ch]` | Estimator + cascade: position → velocity → tilt → angle → angular rate → mixer |
| `src/mission.[ch]` | Waypoint list + setpoint generator, the built-in demo mission |
| `src/main.c` | Headless demo: flies the mission, CSV on stdout |
| `viewer/viewer.c` | Interactive 3D simulator (raylib) on top of the same code |
| `tests/` | `minitest.h` + one test file per module; `test_sim.c` has the closed-loop tests (hover, waypoint, wind, yaw, landing) |
| `tools/plot.py` | Plots `flight.csv` (position, attitude, motors) |
| `tools/make_gif.sh` | Records the demo mission in the viewer as `docs/viewer.gif` |
| `docs/` | The GIF and the plot in this README |
| `TASKS.md` | **100 tasks** in C and C++ (each one is also a GitHub issue) |

## Conventions (they matter for every task)
- World: x, y horizontal, **z up**. Body: **x forward, y left, z up**.
- Roll about x: positive = right side down → flies to the right. Pitch about y: positive = nose down → flies forward. Yaw about z: positive = nose turns left.
- Motors (top view): M0 front right, M1 rear right, M2 rear left, M3 front left. M0/M2 spin counter-clockwise, M1/M3 clockwise (seen from above).
- Units: SI (m, s, rad, N, kg). Motor commands are normalized to [0,1].

## Known limitations (on purpose — they are tasks)
- Yaw is estimated only by integrating the gyro, so it slowly drifts because of the gyro bias (no magnetometer) → T019.
- The simulated accelerometer only measures the direction of gravity, no linear acceleration → T020, T017.
- Small-angle approximation and no gyroscopic term → T041, T042.
- Position/velocity come from a "perfect GPS" → T089.

## Working on the tasks
- Every task in `TASKS.md` is a GitHub issue with the same number: **T001 = #1, …, T100 = #100**.
  Labels: language (`lang:C`, `lang:C++`), difficulty (`★ easy`, `★★ medium`, `★★★ hard`), `start-here` (plan for the first 2 weeks), section (`A-math` … `J-cpp`); milestone = section.
- One task = one branch, e.g. `t013-biquad`, and one PR with `Closes #13` in the description.
- Turn the *Done when* criterion of the issue into a test in `tests/` before you close the issue.
- Before a PR: `make test` and `make asan` must pass.

```bash
git switch main && git pull
git switch -c t001-vec3
# 1. write the test first: tests/test_vec3.c  (make test picks up every tests/test_*.c)
# 2. implement until it passes:  src/vec3.h
make test && make asan
git add -A && git commit -m "T001: v3_normalize, v3_lerp, v3_project"
git push -u origin t001-vec3
gh pr create --title "T001: extend Vec3" --body "Closes #1"
```
