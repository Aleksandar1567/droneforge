# droneforge — 100 tasks (C and C++)

Tags: **[C]** / **[C++]** language · ★ easy · ★★ medium · ★★★ hard.
Every task has a **Done when** — a criterion you turn into a test (`tests/test_*.c` or `tests/test_*.cpp`).
Recommended order: sections A → F are the foundation, G–I are the "real" systems, J is C++ architecture.
Coordinate and sign conventions are in `README.md` and `src/mixer.h` — stick to them in every task.

---

## A. Math and basics (10)

- [ ] **T001** [C] ★ — Extend `Vec3`: `v3_normalize`, `v3_lerp`, `v3_project`. *Done when:* normalizing the zero vector does not give NaN, and `|normalize(v)| == 1` for 1000 random vectors.
- [ ] **T002** [C] ★ — `wrap_pi(angle)` and `angle_diff(a,b)` (shortest difference between two angles). *Done when:* `angle_diff(3.1, -3.1)` ≈ −0.083, and the result is always in (−π, π].
- [ ] **T003** [C] ★★ — `Mat3` (3×3) with multiplication, transpose and determinant. *Done when:* `R * R^T == I` for rotation matrices (tol 1e-5).
- [ ] **T004** [C] ★★ — Rotation matrix from Euler angles (ZYX) as a separate function; replace the hand-written math in `sim.c`. *Done when:* all existing tests still pass, and the third column of the matrix matches the `up` vector in `sim.c`.
- [ ] **T005** [C] ★★ — Quaternion: multiplication, conjugate, normalization, rotating a vector. *Done when:* a 90° rotation about z maps (1,0,0) to (0,1,0).
- [ ] **T006** [C] ★★ — Conversions Euler ↔ quaternion ↔ matrix. *Done when:* round-trip error < 1e-5 for 10 000 random orientations (avoid gimbal lock or test it separately).
- [ ] **T007** [C] ★★ — Fixed point Q15.16 (`fx_mul`, `fx_div`, table-based `fx_sin`). *Done when:* error compared to `float` < 0.001 in the range [−100, 100].
- [ ] **T008** [C] ★ — Macros/functions `clamp`, `deadband`, `expo(x, k)`, `map_range`. *Done when:* edge cases are tested (`lo > hi` must assert or swap).
- [ ] **T009** [C] ★★ — CRC-8 and CRC-16/CCITT (with and without a lookup table). *Done when:* the standard test vector `"123456789"` gives 0x29B1 (CCITT-FALSE) for both implementations.
- [ ] **T010** [C] ★ — Unit conversion library: degrees↔radians, m/s↔km/h, `g`↔m/s², mAh↔Ah. *Done when:* tests for every pair and its inverse.

## B. Sensors and filters (10)

- [ ] **T011** [C] ★ — Moving average (ring buffer, O(1) per sample). *Done when:* the result equals a naive average of the last N samples.
- [ ] **T012** [C] ★★ — Median filter (N=3, 5) to remove barometer spikes. *Done when:* a single +100 m outlier does not reach the output.
- [ ] **T013** [C] ★★ — Biquad filter (low-pass, high-pass) with coefficients computed from the cutoff frequency and Q. *Done when:* measured gain at the cutoff ≈ −3 dB (±0.3 dB).
- [ ] **T014** [C] ★★ — Notch filter for motor vibrations (configurable center frequency). *Done when:* a sine at the center frequency is attenuated by > 30 dB, and a sine at 1/4 of that frequency by < 1 dB.
- [ ] **T015** [C] ★★ — Gyro calibration at rest (bias estimate over 2 s). *Done when:* in a simulation with `gyro_bias` ≠ 0 the remaining bias is < 10 % of the original.
- [ ] **T016** [C] ★★★ — 1D Kalman filter for altitude (barometer + vertical acceleration). *Done when:* RMS error is lower than with the barometer alone on the same noisy signal.
- [ ] **T017** [C] ★★★ — Mahony AHRS (quaternion, PI correction from the accelerometer). *Done when:* in a simulation with linear acceleration the tilt error is smaller than with `CompFilter`.
- [ ] **T018** [C] ★★★ — Madgwick filter (gradient descent). *Done when:* it converges from a 90° initial error in < 2 s.
- [ ] **T019** [C] ★★★ — Magnetometer: hard-iron/soft-iron calibration (ellipsoid fit or min/max method) + yaw correction in the estimator. *Done when:* the yaw drift in `flight.csv` disappears (|yaw| < 0.02 rad at the end of the mission).
- [ ] **T020** [C] ★★ — More realistic IMU model in the simulator: the accelerometer feels linear acceleration + vibrations. *Done when:* a test shows that `CompFilter` then gets the attitude wrong (this is the motivation for T017).

## C. Control (10)

- [ ] **T021** [C] ★★ — PID with back-calculation anti-windup (an alternative to the current conditional integration). *Done when:* comparison test: less overshoot after a long saturation.
- [ ] **T022** [C] ★★ — Feed-forward term in the PID (`ff * setpoint_rate`). *Done when:* tracking a ramp has a smaller steady-state error than without FF.
- [ ] **T023** [C] ★★ — Filtered D term (LPF on the derivative). *Done when:* with measurement noise the controller output has < 30 % of the variance it has with an unfiltered D.
- [ ] **T024** [C] ★★ — Trajectory generator: trapezoidal velocity profile (accelerate, cruise, brake) instead of `approach()` in `src/mission.c`. *Done when:* it never exceeds `v_max`/`a_max` and arrives exactly at the target.
- [ ] **T025** [C] ★★★ — Minimum-jerk trajectory between two points. *Done when:* initial/final velocity and acceleration = 0; smooth jerk.
- [ ] **T026** [C] ★★ — "Rates" curves (expo + super rate, like in Betaflight) for RC input. *Done when:* `rate(0)=0`, monotonically increasing, max = configured value.
- [ ] **T027** [C] ★★★ — Auto-tune: relay method → Ziegler–Nichols gains for the rate loop in the simulator. *Done when:* the resulting gains give a stable response (no oscillation after 2 s).
- [ ] **T028** [C] ★★ — Altitude hold from the barometer instead of the "perfect" `pos.z` (uses T016). *Done when:* an integration test hovers within ±0.3 m with barometer noise.
- [ ] **T029** [C] ★★ — Battery voltage sag compensation (throttle scaling by `V_ref/V_bat`). *Done when:* with a dropping voltage the hover altitude stays stable.
- [ ] **T030** [C] ★★★ — LQR for angle+rate (one axis), gains computed offline and embedded as constants. *Done when:* the response to an angle step is comparable to or better than the cascaded PID (measure settling time and overshoot).

## D. Mixer and motors (10)

- [ ] **T031** [C] ★★ — DShot150/300/600 encoder (11-bit throttle + telemetry bit + CRC4) into a 16-bit frame. *Done when:* known vectors pass; the CRC is correct for all values 48..2047.
- [ ] **T032** [C] ★★ — PWM/OneShot125 conversions (µs ↔ [0,1]). *Done when:* round-trip error < 1 µs.
- [ ] **T033** [C] ★★ — Generic mixer with an `N×4` matrix (roll, pitch, yaw, thrust per motor) and quad-X, quad-+, hex, octo configurations. *Done when:* `mixer_quad_x` and the generic mixer give identical output for quad-X.
- [ ] **T034** [C] ★★ — Thrust linearization (thrust ∝ ω² → command ∝ √thrust). *Done when:* in a simulator with a quadratic motor model the throttle response is linear (R² > 0.99).
- [ ] **T035** [C] ★★ — Nonlinear motor model in `sim.c` (thrust ∝ command², asymmetric spin-up/spin-down). *Done when:* the controller still flies stably (all tests pass, re-tuning allowed).
- [ ] **T036** [C] ★★ — Airmode: keep attitude authority even at throttle ≈ 0. *Done when:* at throttle 0 with a roll command, not all motors are 0.
- [ ] **T037** [C] ★★ — Yaw priority: under saturation sacrifice yaw first, then roll/pitch. *Done when:* a saturation test preserves the roll/pitch differences and reduces yaw.
- [ ] **T038** [C] ★★★ — Motor failure detection (one motor at 0) + reaction (e.g. controlled descent on 3 motors, yaw left uncontrolled). *Done when:* a simulated failure ends in a landing without flipping over (|roll|,|pitch| < 1 rad).
- [ ] **T039** [C] ★★ — Motor slew-rate limiter. *Done when:* a 0→1 step rises by at most `max_slew * dt` per step.
- [ ] **T040** [C] ★★ — Tests and visualization of "mixer authority": a plot of how much roll/pitch/yaw torque is available at each throttle. *Done when:* the script `tools/mixer_authority.py` plots it from a CSV produced by a C program.

## E. Simulation (10)

- [ ] **T041** [C] ★★★ — Rigid-body dynamics with quaternions (no small-angle approximation). *Done when:* results match the current simulation for small angles, and it also works correctly at 90° tilt.
- [ ] **T042** [C] ★★★ — Gyroscopic term `ω × Iω` in the rotational dynamics. *Done when:* a test with asymmetric inertias shows the expected precession.
- [ ] **T043** [C] ★★ — RK4 integrator (replacement for semi-implicit Euler). *Done when:* in free fall with drag the error is smaller than Euler's at dt = 10 ms.
- [ ] **T044** [C] ★★ — Ground effect (more thrust near the ground) and ground contact with a spring-damper model. *Done when:* a landing at 2 m/s does not "bounce" more than 5 cm.
- [ ] **T045** [C] ★★★ — Wind: constant + Dryden turbulence (filtered noise). *Done when:* turbulence statistics (variance) match the parameter within ±20 %.
- [ ] **T046** [C] ★★ — Battery model (voltage drops with current and consumed mAh). *Done when:* after N mAh the voltage follows the expected curve; tested together with T029.
- [ ] **T047** [C] ★★★ — Allan variance from simulated gyro data (estimate noise and bias instability). *Done when:* the estimated `gyro_noise` is within 15 % of the configured value.
- [ ] **T048** [C] ★★ — Deterministic replay: same seed → bit-identical log. *Done when:* two runs give the same SHA-256 of the CSV.
- [ ] **T049** [C] ★★ — Binary logger (fixed-size records, header with a version) + reader. *Done when:* round-trip of 1 million records without loss, and the file is > 3× smaller than the CSV.
- [ ] **T050** [C] ★★ — Separate rates: simulation at 1 kHz, controller at 500 Hz, IMU at 1 kHz, GPS at 10 Hz (with delay). *Done when:* the integration tests still pass with the multi-rate loop.

## F. Testing and tools (10)

- [ ] **T051** [C] ★★ — Property-based tests: random inputs for mixer/PID/filters (>10⁵ iterations) with invariants. *Done when:* no NaN/Inf and no outputs outside the allowed range.
- [ ] **T052** [C] ★★ — Fuzzing (libFuzzer or AFL++) for the parser from T072. *Done when:* 10 min of fuzzing without a crash, ASan/UBSan clean.
- [ ] **T053** [C] ★★ — Golden-file regression: `flight.csv` from a fixed seed is compared to a reference (with a tolerance). *Done when:* `make regress` fails when you change a gain.
- [ ] **T054** [C] ★ — Code coverage: `make coverage` (gcov/lcov). *Done when:* the report shows ≥ 90 % line coverage for `src/`.
- [ ] **T055** [C] ★★ — GitHub Actions: build + test + asan with gcc and clang. *Done when:* CI is green on push.
- [ ] **T056** [C] ★ — Static analysis: `cppcheck` and `clang-tidy` in the Makefile. *Done when:* zero warnings in `src/`.
- [ ] **T057** [C] ★★ — Benchmark: how many µs one controller step takes (`clock_gettime`). *Done when:* it prints the median and p99; target < 20 µs/step on your machine.
- [ ] **T058** [C++] ★★ — Move the tests to Catch2 or GoogleTest (call the C code through `extern "C"`). *Done when:* every existing test has a C++ equivalent and passes.
- [ ] **T059** [C] ★★★ — Mutation testing (by hand or with a tool): flip a sign in the mixer/PID and check that at least one test fails. *Done when:* 100 % of the mutations in `mixer.c` and `pid.c` are killed.
- [ ] **T060** [C] ★★★ — HIL stub: the controller talks to the simulator over a pipe/socket (separate processes). *Done when:* the mission from `main.c` gives the same result as in a single process.

## G. Embedded systems (10)

- [ ] **T061** [C] ★★ — Cooperative scheduler: tasks with a period and priority (1 kHz, 500 Hz, 100 Hz, 10 Hz). *Done when:* a test counts the calls per task over 10 s of simulated time (±1 %).
- [ ] **T062** [C] ★★ — Fixed-size memory pool allocator (no `malloc` in flight). *Done when:* O(1) alloc/free, ASan sees no leaks, exhaustion returns `NULL`.
- [ ] **T063** [C] ★★★ — Lock-free SPSC ring buffer with `<stdatomic.h>`. *Done when:* two threads pass 10⁷ messages without loss or duplication (TSan clean).
- [ ] **T064** [C] ★★ — Flight-mode state machine: DISARMED → ARMED → TAKEOFF → HOVER → MISSION → LAND → FAILSAFE. *Done when:* the transition table is tested and illegal transitions are rejected.
- [ ] **T065** [C] ★★ — Arming checks (tilt < 10°, voltage > threshold, calibration done, RC link alive). *Done when:* in a test, each condition on its own blocks arming.
- [ ] **T066** [C] ★★ — Watchdog simulation: if the loop does not "feed" the watchdog within 5 ms, the motors go to a safe state. *Done when:* a test with an intentional "stall" shuts the motors down.
- [ ] **T067** [C] ★★ — Parameters (`param_get/set`) with a CRC and a version, serialized to a binary file. *Done when:* a corrupted byte in the file is detected and the default values are loaded.
- [ ] **T068** [C] ★★ — CLI over stdin/stdout (`set rate_roll.kp 0.06`, `get`, `save`, `arm`). *Done when:* scripted tests change a gain and see the change in the response.
- [ ] **T069** [C] ★★ — Event queue (typed events: LOW_BATT, RC_LOST, GPS_LOST) with handlers. *Done when:* event order and priority are deterministic.
- [ ] **T070** [C] ★★★ — Timing analysis: measure the WCET of every task and show that their sum < period. *Done when:* a script prints the CPU utilization per task and fails if it is > 70 %.

## H. Communication (10)

- [ ] **T071** [C] ★★ — Custom binary protocol (MAVLink-lite): `0xFE | len | seq | msgid | payload | crc16`. *Done when:* pack/unpack round-trip for every message.
- [ ] **T072** [C] ★★★ — Parser as a byte-by-byte state machine, robust to noise and able to resync. *Done when:* garbage injected mid-stream does not break the parser and the next valid packet gets through.
- [ ] **T073** [C] ★★ — Telemetry: ATTITUDE, POSITION, BATTERY, STATUS messages at 10–50 Hz. *Done when:* a ground-station reader reconstructs the flight path from the stream.
- [ ] **T074** [C] ★★ — UDP link simulator ↔ ground station (`sendto`/`recvfrom`). *Done when:* 10 % packet loss (injected on purpose) does not break the link.
- [ ] **T075** [C] ★★ — Ground-station CLI that shows the live status (ASCII HUD). *Done when:* it shows altitude, mode, battery and attitude live.
- [ ] **T076** [C] ★★ — SBUS decoder (25 bytes, 16 channels × 11 bit, failsafe flag). *Done when:* a known vector gives the expected channels.
- [ ] **T077** [C] ★★ — CRSF decoder (CRC8 DVB-S2, type 0x16 RC channels). *Done when:* a test frame is decoded correctly and a bad CRC is rejected.
- [ ] **T078** [C] ★★ — Mapping RC channels → setpoints (throttle, roll, pitch, yaw, mode switch) with deadband and expo. *Done when:* a centered stick gives a 0 setpoint.
- [ ] **T079** [C] ★★ — Link-loss detection + failsafe (after 500 ms: hover, after 5 s: return home and land). *Done when:* a simulated link drop triggers exactly this sequence.
- [ ] **T080** [C] ★★★ — Packet encryption/authentication (HMAC-SHA256 or ChaCha20-Poly1305 from a small library). *Done when:* a modified packet is rejected and a replay (same seq) is rejected.

## I. Navigation and autonomy (10)

- [ ] **T081** [C] ★★ — NMEA parser (`$GPGGA`, `$GPRMC`) with checksum verification. *Done when:* valid examples are parsed and a bad checksum is rejected.
- [ ] **T082** [C] ★★ — Conversion lat/lon/alt → local ENU (flat-earth approximation and ECEF). *Done when:* a point 100 m north gives y ≈ 100 m (±0.1 m).
- [ ] **T083** [C] ★★ — Mission executor: a list of waypoints from a text file (`x y z yaw hold`). *Done when:* `main.c` and the viewer read the mission from a file instead of the built-in `demo_mission` array.
- [ ] **T084** [C] ★★ — Geofence (cylinder + polygon): do not let the drone leave it, reaction = hover/RTH. *Done when:* a waypoint outside the fence is rejected, and flying outward is stopped.
- [ ] **T085** [C] ★★ — Return-to-home: climb to a safe altitude, fly back, land. *Done when:* a test starting 50 m away lands < 1 m from the home point.
- [ ] **T086** [C] ★★★ — Pure pursuit / carrot following for smooth tracking of a polygonal path. *Done when:* cross-track error < 0.3 m on a 10×10 m square.
- [ ] **T087** [C] ★★★ — Obstacle avoidance with potential fields (circular obstacles in 2D). *Done when:* the path goes around an obstacle between start and goal without a collision.
- [ ] **T088** [C] ★★★ — A* planning on a 2D grid (occupancy grid). *Done when:* it finds the optimal path on the given mazes and reports "no path" when there is none.
- [ ] **T089** [C] ★★★ — EKF for position/velocity (GPS 10 Hz + IMU 1 kHz, GPS noise and delay). *Done when:* position RMS error < 50 % of the raw GPS error.
- [ ] **T090** [C] ★★★ — Precision landing on a marker: simulate a camera that returns the marker offset in pixels, and a controller that centers it. *Done when:* it lands within 10 cm of the marker in 20 out of 20 runs (different seeds).

## J. C++ architecture (10)

- [ ] **T091** [C++] ★★ — RAII wrapper around the C library (`class Sim`, `class Controller`) without copying the C code. *Done when:* ASan clean, no manual `free`/`reset` in user code.
- [ ] **T092** [C++] ★★ — `template <size_t N> struct Vec` and `Matrix<R,C>` with `constexpr` operations. *Done when:* `static_assert` checks pass at compile time (e.g. `Matrix<3,3>::identity() * v == v`).
- [ ] **T093** [C++] ★★ — Strong unit types: `Meters`, `Radians`, `Seconds`, `MetersPerSecond`. *Done when:* `Meters + Seconds` does not compile (tested via `static_assert(!std::is_invocable_v<...>)`).
- [ ] **T094** [C++] ★★ — Mode state machine with `std::variant` + `std::visit` instead of `switch`. *Done when:* behavior is identical to the C version from T064 (same test vectors).
- [ ] **T095** [C++] ★★★ — Interfaces as concepts (C++20): `Estimator`, `Controller`, `MotorModel` — swappable implementations. *Done when:* the same mission runs with `CompFilter` and with Mahony without changing the controller.
- [ ] **T096** [C++] ★★★ — EKF with Eigen (state matrices, Jacobians); compare it with your C EKF from T089. *Done when:* results match to 1e-4 on the same data.
- [ ] **T097** [C++] ★★★ — Multithreaded simulation: simulator, controller and logger in separate `std::jthread`s with an SPSC queue. *Done when:* TSan clean; output identical to the single-threaded version.
- [ ] **T098** [C++] ★★ — Python bindings (pybind11) for `Sim` and `Controller` + a `pytest` test. *Done when:* you run a mission from Python and plot the result without a CSV.
- [ ] **T099** [C++] ★★ — Benchmark C vs C++ (Google Benchmark): the same controller step, measure the overhead of the abstractions. *Done when:* the difference is documented; target < 5 % overhead with `-O2`.
- [ ] **T100** [C++] ★★★ — Plugin architecture: the controller as a dynamic library (`dlopen`) with a C ABI and a C++ wrapper. *Done when:* you can change gains/algorithm without recompiling the main program.

---

### Suggested order for the first 2 weeks
1. **T001–T004, T008, T011, T013, T021–T024** — upgrade the math and the controllers on top of the existing code.
2. **T041, T043, T048, T053** — a more realistic simulator + deterministic regression.
3. **T061, T064, T065, T071, T072** — the systems part: scheduler, modes, protocol.
4. **T091–T095** — a first C++ layer over what already works.
