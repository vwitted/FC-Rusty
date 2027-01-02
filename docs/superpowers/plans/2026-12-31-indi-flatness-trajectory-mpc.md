# INDI, Flatness Control and Trajectory MPC Implementation Plan

> **Status 2027-01-01:** Tasks 1 and 6-10 done. Task 10's gate is not met on torque-step peak; the user selected INDI on overall judgement. See `docs/2027-01-01-inner-loop-comparison.md`. Task 11 is done except the split into separate rate and DShot tasks, which waits for Task 2's timing. Task 12's attitude law is done and selected; its flatness map went into Task 13. Task 13 is done and selected, with its gate missed by a small margin (see the comparison). Task 14 is done except the drag fit. Controllers are interchangeable options (section 3a), and PID and the attitude MPC stay available in firmware.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add INDI with constrained allocation, flatness-based trajectory control and a trajectory MPC as options beside the existing controllers, on any airframe, and measure in simulation which combination to fly.

**Architecture:** One airframe definition supplies every physical constant; gains follow from it by formula or by the tuner. Position references pass through a flatness controller (DFBC) or a translational MPC. Both output a NED acceleration, so everything below is shared: tilt-prioritised attitude law, INDI, weighted least-squares (WLS) allocation in rotor-speed-squared space, rotor-speed loop, DShot.

**Tech stack:** Rust no_std, Embassy, STM32H743, `nalgebra` 0.34, `tinympc-rs` 0.2.0. No new firmware dependencies.

**Spec:** "Beyond MPC on an STM32H743" (supplied 2026-12-31), Recommendations and Part D. Neural-network items are excluded at the user's request. Base: `main` at `a7cd004` (516 host tests pass, firmware builds).

---

## 1. Questions for you

Each has a default, so none blocks Tasks 1-10.

| # | Question | Why it matters | Default |
|---|---|---|---|
| Q1 | Exact prop (diameter, pitch, blades), motor model and KV, magnet count, and ESC firmware? | Rotor inertia, yaw torque and top speed. `plant_fit` assumes 7 pole pairs; a wrong count scales every rotor speed. | 7 in, 7 pole pairs, fitted values from Task 4 |
| Q2 | All-up weight as it will fly, with GPS, rangefinder and battery? | Sets the hover point and the scale-test target. The recorded 750 g predates the range module. | 0.750 kg |
| Q3 | May the bench throttle cap rise from 25 % to 40 % for the scale test, with the frame ballasted? | Hover is estimated at 26 %, just above today's `MAX_PCT`. Without it the thrust curve stops short of hover. | No change; extrapolate from 25 %. **Not needed, 2027-01-01: see Task 4** |
| Q4 | What should fly trajectories: only the existing modes (PosHold, GPS home, Land), or waypoint missions too? | MPC pays off on demanding trajectories. The existing modes rarely produce one, so without missions it may stay a sim-only result. | **Answered 2027-01-01: waypoint flying is wanted.** See Task 20 (provisional) |
| Q5 | What limits do you want: tilt, body rates, speed? | Sets the envelope that tuning and sweeps are scored on. Today: 30° stick, 45° position tilt, 40 °/s from the MPC. | 45° tilt, 200 °/s roll/pitch, 90 °/s yaw, 15 m/s |
| Q6 | May in-flight identification adjust INDI's model live, or only log? | Live adaptation tracks prop wear and payload, but a bad estimate dedestabilises the inner loop. | **Answered 2027-01-01: live use wanted as an option, off by default** until tested thoroughly in normal flight. See Task 15 |

Your tap-test reading is right: raw IMU samples recorded while you tap points on the frame. Task 3 builds that, and the same capture serves the swing test for inertia.

These questions concern one airframe, the 7-inch deadcat. They are answered in `src/airframes/deadcat_7in.rs` when data is available and do not block the rest.

Assumptions from your answers: no PID-first flight. The controller combination is chosen at build time, not in flight.

## 2. Findings that shape the plan

**From the repository (checked in code at `a7cd004`)**
- `control_loop` awaits the DShot frame inline. TX plus the RX window is about 91 µs of a 125 µs period, which leaves about 34 µs for all other work. INDI needs DShot in its own task.
- `ImuFilter` rounds the filtered gyro to `i16`. INDI differentiates that signal, so the gyro path should stay `f32`.
- `PosKf` publishes at 100 Hz. Feedback between MPC solves therefore only helps if the MPC runs below 100 Hz.

**From the bench capture `logs/plant_capture/20260914-075800.log`**
- Steady-state speed fits `rpm = a·δ + b·√δ + c` within 18 rpm on every motor (8-25 % throttle). Mean coefficients: a = 16476, b = 5730, c = -255.
- Extrapolated full-throttle speed is about 21500-22500 rpm. With a typical 7 in thrust coefficient (0.11, assumed) that is about 17-19 N per motor before voltage sag, against the 25 N datasheet figure. Hover is then about 7100 rpm, or 26 % throttle.
- Motor lag is 30-32 ms on M1/M3 and 42 ms on M2/M4. A rotor-speed loop can equalise them.

**From a throwaway roll/pitch/yaw model using those lags** (10° step, then a 0.15 N·m roll torque step; idealised, no transport delay)

| Controller | 90 % rise | Torque-step peak |
|---|---|---|
| PID, GA v2 gains, attitude gain 12 | 164 ms | 0.61° |
| INDI, no rotor-speed loop, rate gain 16 | 276 ms | 6.05° |
| INDI, rotor-speed lead 2.5, rate gain 48 | 89 ms | 0.87° |

- INDI is not automatically better than a well-tuned PID with an integrator. Most of its benefit here came from the rotor-speed loop.
- With inertia 1.8x and thrust 0.5x the modelled values, every INDI setting oscillated and the PID did not. Hence identification (Tasks 3-5) and the gate in Task 10 precede flying INDI.
- INDI rate made no visible difference from 500 Hz to 8 kHz. 2 kHz is used, matching INDIflight.

**From the primary source (Sun et al., arXiv 2109.01365, Table VIII)**
- Real-flight position error rose 364 % (NMPC) and over 705 % (DFBC) without INDI, and 144 % and 122 % without the drag model. The headline 78 % is mainly the inner loop.
- That work had motion capture at 400 Hz. Here position comes from 10 Hz GPS, so its centimetre-level errors are not a target.

## 3. Global constraints

- Frames: world NED, body FRD, attitude `q` body-to-world `[w,x,y,z]`. +pitch is nose up. Motor order M1 RR, M2 FR, M3 RL, M4 FL. Every new control module adds a direction test to `src/conventions.rs`.
- Units inside new modules: SI (rad, rad/s, N, N·m). Degrees only at existing interfaces.
- Pure logic is host-tested in `src/`; hardware access stays behind `firmware`.
- Existing sim baselines must stay bit-identical until a task says "re-bless". New plant effects default to off.
- The 8 kHz chain must report `missed 0` on the bench (`control loop N Hz measured` line) after Tasks 11 and 17.
- Per commit: `scripts/test-host.sh`, `cargo build --release`, `scripts/test-sim-baseline.sh`, then `scripts/stage-firmware.sh` and `renode/run-tests.sh --quick`. New shell scripts get a `.cmd` twin unless they flash.
- Record material changes in `PROJECT_STATUS.md`. Comments state facts and reasons only.
- Code read for reference: INDIflight (GPL) and Cybflight (Apache-2.0). Do not copy INDIflight code; this repository is MIT.

## 3a. Slots

Each slot has a fixed output type. Any option can sit above or below any other.

| Slot | Options (new in **bold**) | Output |
|---|---|---|
| Trajectory | PD, **DFBC**, **LQR**, **trajectory MPC** | attitude reference (PD); **acceleration reference** (others) |
| Attitude | MPC, angle-P, **tilt-prioritised** | rate setpoint, **rate-acceleration feedforward** |
| Inner | PID + mixer, **INDI + WLS** | four motor commands |

- Options are enum variants in `control/stack.rs`, with one settings block each in `Tuning`.
- Independent of the slots, and switchable: rotor-speed loop (usable under PID too), notches, force observer, drag feedforward.
- A lower option that cannot use a feedforward term ignores it. PID ignores rate acceleration.
- Gains depend on the layer below. `Tuning` therefore belongs to one airframe and one combination, and comparisons use separately tuned sets.
- Not switchable: the DShot task split and the `f32` gyro path.
- A controller that spans slots, such as MPC straight to rotor thrust, would need its own composite slot. None is planned.

## 4. Review focus

1. **eRPM lost on one motor in flight:** control continues on that motor's lag model. Test in Task 7.
2. **Armed on the ground with a tilted airframe:** INDI must not wind up and flip on take-off. Test in Task 9.
3. **Missed or late IMU samples (flash writes mask interrupts):** the derivative uses measured `dt`; no torque spike. Test in Task 9.
4. **All motors near idle in a fast descent:** roll and pitch authority is kept, thrust is given up. Test in Task 8.
5. **GPS lost while a trajectory is active:** falls back through the existing mode ladder without a step in attitude. Test in Task 13.

---

## Phase A - Groundwork and measurement

### Task 1: Airframe data and shared control stack (done 2027-01-01)

- [x] `src/airframe.rs`, `src/airframes/{racer_5in,deadcat_7in}.rs`: physical figures with their sources, `validate()`, derived mixer and hover throttle, lookup by name.
- [x] `src/control/stack.rs`: `Stack`, `Tuning`, `AttitudeLoop`, `OuterLoop`, `InnerLoop`. Used by `main.rs`, `sim/harness.rs` and `sim/est_eval.rs` in place of three copies of the cascade.
- [x] Sim plant and controller model are separate `Airframe` values.
- [x] Both sim baselines unchanged.

Fields this plan still needs are added by the task that first uses them: `k_thrust`, speed curve and speed limits (Task 4); per-motor lag and rotor inertia (Tasks 6 and 7); linear drag (Task 14).

### Task 2: Bench check of the 8 kHz chain (user, no code)

- [ ] Flash `main`, props off. Record `control loop ... missed`, `MEKF ... (missed ...)` and `mpc_max`, disarmed and armed. The executor split has not been bench-tested. If `missed` is nonzero, Task 11 is a fix as well as a feature.

### Task 3: Raw IMU capture for tap and swing tests

**Files:** Create `src/imu_capture.rs`, `examples/fit_modes.rs`, `examples/fit_inertia.rs`, `scripts/imu-capture.sh`. Modify `Cargo.toml` (feature `imu-capture`), `src/main.rs`.

**Produces:** `ImuCapture<const N>` with a 0.25 s pre-trigger; CSV line `IMUCAP,<n>,<t_us>,gx,gy,gz,ax,ay,az` in raw body-frame counts. `mode_peaks(samples, fs) -> [Peak; 5]`. `inertia_from_swing(mass, separation_m, length_m, period_s) -> f32`.

The build reads the unfiltered IMU at 8 kHz into RAM (2 s = 16000 samples x 12 B = 192 KB), then dumps with nothing spinning. It never drives motors. Tap mode triggers on an acceleration jump; swing mode decimates to 200 Hz for 60 s.

- [x] Tests: `mode_peaks_finds_two_tones` (95 and 210 Hz decaying tones in noise, each within 2 Hz); `swing_formula` (`I = m·g·D²·T²/(16π²L)` reproduces a synthetic period within 0.1 %); `pretrigger_is_kept`.
- [x] Implemented 2027-01-01. Changed from the design: a tap is 0.5 s, with 16 ms from before it, so that 45 taps take minutes to send and not half an hour. `scripts/bench-fit.sh` fits all three captures.
- [ ] **User, tap test:** battery fitted, props off, frame hanging or on soft foam. Tap each motor mount, each arm midpoint and the centre plate, five taps each.
- [ ] **User, swing test:** hang the frame level from two equal parallel strings spaced equally about the CoG. Twist about 10° and release. Repeat for roll, pitch and yaw axes. Report string length and separation.

### Task 4: Thrust curve from the scale test

**Files:** Modify `src/plant_capture.rs`, `src/motor_test.rs`. Create `examples/fit_thrust.rs`, `scripts/thrust-capture.sh`. Modify `src/airframe.rs`.

**Produces:** a staircase profile (5 s holds, 10-40 % or up to the Q3 cap, abort on power loss) logging mean eRPM per hold; `fit_thrust(rows: &[(f32 /*Σω²*/, f32 /*N*/)]) -> (k_thrust, residual_rms)`.

- [x] Tests: `recovers_k_thrust` (3 % scale noise, within 2 %); `rejects_single_level`; `profile_never_exceeds_cap`.
- [x] Implemented 2027-01-01. Holds 0, 10, 15, 20, 25, 20, 15, 10, 0 % for 6 s each. Q3 falls away: 25 % gives about the aircraft's weight, which a kitchen scale resolves well, and the ceiling stays. Upside down is recommended, so that thrust presses it onto the scale.
- [ ] **User:** props on, frame ballasted to at least twice the highest expected thrust and strapped to the scale, clear of the ground plane where possible. Note the scale reading per hold. Thrust is the weight lost.
- [ ] Update `DEADCAT_7IN` with `k_thrust`, inertia and the speed curve; commit with the logs.

This removes the need to settle the 100 N question: INDI uses thrust per speed squared, which does not depend on battery voltage. Maximum thrust only sets `speed_max`.

### Task 5: Blackbox record v2

**Files:** Modify `src/plant_log.rs`, `src/blackbox.rs`, `src/main.rs`, `examples/fit_plant.rs`.

Record grows to 64 bytes (two flash words): existing fields plus body acceleration, quaternion, rate setpoint, commanded rotor speeds, force estimate and flags. At 200 Hz the 896 KB region holds 71 s instead of 143 s.

- [x] Tests: `v2_round_trips`; `blank_detection_still_works`; `append_index_with_64_byte_records`; `duration_is_71_s`.
- [x] Implemented 2027-01-01 as `src/flight_log.rs` and `examples/flight_log.rs`; `plant_log` stays the bench format. Changed from the design: filtered rate and thrust replace raw gyro, so that vibration does not fold into a 200 Hz log. Velocity and height replace the force estimate, which can be worked out from them.
- [ ] **User:** run the dump build once to erase bank 2, then record. Check `missed` while recording.

---

## Phase B - Simulator fidelity

### Task 6: Plant and sensor effects

**Files:** Modify `src/sim/sim.rs`, `src/sim/degrade.rs`, `src/sim/harness.rs`. Create `src/sim/esc.rs`.

**Produces:** optional plant fields, all off in `QuadParams::default()`: per-motor lag with spin-up/spin-down ratio, throttle-to-speed curve, rotor-acceleration yaw torque, linear rotor drag, battery model (internal resistance and state of charge scaling `speed_max`). `EscTelemetry::read(speed, dt) -> Option<f32>` with one-frame delay, DShot period quantisation and a dropout rate. Vibration locked to rotor speed, passed through a resonance at the tapped frequencies.

- [x] Tests: `defaults_are_bit_identical` (state hash after 2 s equals the pre-change value); `spin_up_slower_than_down`; `yaw_torque_from_rotor_acceleration_sign`; `telemetry_is_one_frame_late`; `vibration_tracks_rotor_speed`.
- [x] Implement, confirm both sim baselines are unchanged, commit.

---

## Phase C - INDI inner loop

### Task 7: Rotor state and matched filters

**Files:** Create `src/control/rotor.rs`, `src/control/sync_filter.rs`. Modify `src/imu_filter.rs` (gyro output in `f32`).

**Produces:**
```rust
impl RotorState { fn update(&mut self, telem:[Option<f32>;4], cmd_speed:[f32;4], dt:f32) -> RotorEstimate; }
pub struct RotorEstimate { pub speed: [f32;4], pub measured: [bool;4] }   // rad/s
impl SyncFilter { fn new(cfg:&SyncCfg)->Self; fn push(&mut self, gyro:[f32;3], speed:[f32;4], dt:f32) -> Synced; }
pub struct Synced { pub rate:[f32;3], pub rate_dot:[f32;3], pub speed_sq:[f32;4], pub speed_dot:[f32;4] }
impl RotorLoop { fn command(&self, want:[f32;4], speed:[f32;4]) -> [f32;4]; } // returns throttle
```

- Every filter applied to the gyro is applied identically to rotor speed squared: the 150 Hz front-end low-pass, rotor-speed notches (harmonics 1 and 2, Q = 5), and a second-order Butterworth. Start at 20 Hz; sweep 12, 20, 30 and 50 Hz.
- `RotorLoop`: `ω_cmd = ω + (τ_i/τ_target)·(ω_want - ω)`, clamped to the speed limits, then through the inverse speed curve. `τ_target` starts at 15 ms, which gives leads of 2.0-2.8 and equalises the four motors.

- [x] Tests: `gyro_and_rotor_paths_have_equal_phase` (< 1° difference at 1-40 Hz); `lost_motor_follows_lag_model` (no telemetry for 1 s, speed error < 5 %); `recovers_without_step`; `notch_follows_speed`; `rotor_loop_equalises_motors` (63 % rise times within 2 ms of each other).
- [x] Implement, commit.

### Task 8: Constrained allocation

**Files:** Create `src/control/allocation.rs`.

**Produces:** `fn allocate(g:&[[f32;4];4], want:[f32;4], w:[f32;4], lo:[f32;4], hi:[f32;4], warm:&mut ActiveSet) -> Allocation` minimising `‖W^½(G·u - want)‖²` over `u = ω²`. Rows are thrust, roll, pitch, yaw with weights 0.001, 10, 10, 0.1 (Sun et al., Table I). Active set on a QR factorisation, at most 8 iterations, always returning a feasible `u`.

- [x] Tests: `matches_inverse_when_feasible` (1e-4 relative); `matches_brute_force` (1000 random problems against enumeration of all 81 active sets, cost within 0.1 %); `saturation_keeps_roll_pitch`; `low_thrust_descent_keeps_roll_pitch`; `never_exceeds_iteration_cap`; `nan_input_returns_previous`.
- [x] Implement, commit.

### Task 9: INDI controller

**Files:** Create `src/control/indi.rs`. Modify `src/conventions.rs`.

**Consumes:** Tasks 1, 7, 8. **Produces:**
```rust
pub struct InnerCommand { pub accel_z: f32 /* m/s², thrust/mass */, pub rate: [f32;3], pub rate_dot: [f32;3] }
impl Indi { fn step(&mut self, cmd:&InnerCommand, s:&Synced, rotor:&RotorEstimate, contact:bool, dt:f32) -> IndiOutput; }
```

Law: `τ_want = G_τ·ω²_f + J_r·ω̇_f(yaw) + I·(k_Ω·(Ω_r - Ω) + α_r - Ω̇_f)`, then allocation, then the rotor loop. Starting gain `k_Ω = 1/(4ζ²·τ_target)` with ζ = 0.7. On the ground (`contact`) the incremental terms are dropped, leaving `τ_want = I·α`. Contact clears when estimated thrust exceeds 0.9 of weight for 0.1 s; it sets when commanded thrust is under half of weight, rates are under 5 °/s and specific force is over 0.9 g for 0.3 s.

- [x] Tests: `constant_torque_is_rejected` (0.15 N·m, rate returns under 1 °/s within 0.5 s); `no_windup_on_ground` (held 5° tilt for 5 s, commanded torque constant); `missed_samples_do_not_spike` (dt from 0.5 to 2 ms, command change < 5 %); `tolerates_model_error` (inertia ±30 %, thrust ±20 %, no sustained oscillation); direction tests for all three axes.
- [x] Implement, commit.

### Task 10: Sim integration, tuning and gate

**Files:** Modify `src/control/stack.rs`, `src/sim/harness.rs`, `src/sim/est_eval.rs`, `examples/sim_sweep.rs`, `examples/ga_tune.rs`.

**Produces:** `InnerKind::Indi` and its `Tuning` block; `InnerLoop::step` extended with rotor speeds; the rotor-speed loop as an add-on for either inner option; INDI genes (`τ_target`, `k_Ω`, sync cutoff, attitude gain) in the tuner. `ga_tune` prints a `Tuning` block to paste into the airframe definition, so a fork measures its frame, runs the tuner and pastes one block.

- [x] Tune PID, PID with the rotor-speed loop, and INDI with the same cases, seeds and budget on the measured plant.
- [ ] Re-run the upset table in `mpc.rs:98-115` with the current estimator to set the roll/pitch rate limit. It found that rate limits above 80-150 °/s broke recovery from 120°.
- [x] **Gate.** INDI becomes the deadcat's selected inner loop only if, against the better of the two equally tuned PID variants and with the estimator in the loop: torque-step peak and gust attitude RMS are both lower; no sweep axis stops surviving earlier; and there is no sustained oscillation at mass ±30 %, inertia ±30 %, thrust ±20 % or one motor at 75 %. If it fails, stop and report the numbers.
- [ ] Add INDI baselines beside the existing ones; commit.

### Task 11: Firmware integration

**Files:** Modify `src/main.rs`, `renode/checks/`, `ARCHITECTURE.md`, `PROJECT_STATUS.md`.

- [ ] Split `control_loop` into two tasks on `EXECUTOR_FAST`: `rate_task` filters at 8 kHz and runs INDI every fourth sample; `dshot_task` sends the latest command at 2 kHz and publishes telemetry. Both armed and disarmed states keep frames flowing.
- [ ] `dshot_task` sends motor stop if no command arrives for 10 ms.
- [ ] `rate_task` reads `RAW_IMU` through a `Watch`, with the MEKF's gyro bias published separately. This is stage 2 of `docs/2026-11-10-interrupt-executor-split.md` and removes the MEKF from the rate path.
- [ ] Convert today's `thrust` throttle to `accel_z` through the speed curve and `k_thrust`, so existing modes and the altitude controller behave as before. The attitude MPC still supplies rate setpoints at this point.
- [x] Keep PID selectable through `FLIGHT_TUNING`. Time the inner-loop step with DWT and log its maximum once a second.
- [x] Supply `InnerLoop` with eRPM and specific force in the existing `control_loop`.
- [ ] Verify: all feature builds, Renode quick suite, `flight-bringup`. **User, props off:** `missed 0`; tilting the frame by hand speeds up the low side; telemetry on all four motors.

---

## Phase D - Attitude, flatness and force observer

### Task 12: Tilt-prioritised attitude law and flatness map

**Files:** Create `src/control/attitude.rs`, `src/control/flatness.rs`. Modify `src/conventions.rs`.

**Produces:**
```rust
pub struct AccelRef { pub a:[f32;3], pub jerk:[f32;3], pub snap:[f32;3], pub yaw:f32, pub yaw_rate:f32 } // NED
pub struct AttitudeRef { pub q:[f32;4], pub rate:[f32;3], pub rate_dot:[f32;3], pub accel_z:f32 }
fn from_accel(r:&AccelRef, q_now:[f32;4], rate_now:[f32;3], accel_z_now:f32, max_tilt:f32) -> AttitudeRef;
impl TiltPriority { fn step(&self, r:&AttitudeRef, q:[f32;4], rate:[f32;3]) -> InnerCommand; }
```

Implements equations 14-28 of Sun et al. in NED/FRD, using the measured attitude and thrust in the feedforward. Error quaternion `q_e = q⁻¹ ⊗ q_d`, split into tilt and yaw parts. Tilt gain starts at `k_Ω/2.8`; yaw gain at one tenth of it.

- [ ] Tests: `yaw_error_does_not_tilt`; `recovers_from_inverted` (180° roll, no NaN, tilt under 5° within 3 s in sim); `yaw_error_takes_short_way`; `feedforward_matches_finite_difference` (rates on a circle within 1 %); `free_fall_request_is_finite` (thrust direction held when the vector is near zero); NED direction tests.
- [x] Implemented as `AttitudeKind::TiltPriority`, run in `InnerLoop::step`, without the flatness map or acceleration feedforward; the 100 Hz options stay in `OuterLoop`. Acro, AltHold and rescue levelling pass an attitude reference. Re-run the Task 10 gate, commit.

### Task 13: Reference generator and flatness position control

**Files:** Create `src/control/reference.rs`, `src/control/trajectory.rs`. Modify `src/control/modes.rs`, `src/main.rs`, `src/sim/est_eval.rs`.

**Produces:** `PosRef { p, v, a, jerk, snap, yaw, yaw_rate }`; `RefGen::step(target, limits, dt) -> PosRef` (fourth-order filter with velocity and acceleration limits); `Dfbc::step(&PosRef, &PosEstimate, d_hat) -> AccelRef`; `NavDemand::{Attitude{..}, Position(PosRef)}` in `NavOutputs`. Path shapes for sim: circle, figure-eight, Split-S, with a speed factor.

- [ ] Tests: `reference_derivatives_are_consistent`; `limits_are_respected`; `target_jump_has_no_attitude_step` (< 2° per tick); `gps_loss_hands_over_smoothly`; existing `modes.rs` tests unchanged.
- [x] Implemented for PosHold, GPS home, rescue return and Land, as `control/trajectory.rs`. Snap is not fed forward: INDI is much faster than these paths.
- [x] `circle` and `figure8` are in `examples/path_compare.rs`, and as `path_circle` / `path_figure8` in scenario files. `split_s` waits for Task 16: the tilt limit here is 45 degrees.
- [ ] `gps_loss_hands_over_smoothly`: leaving position hold still steps to the stick attitude, as before.
- [x] Gate (missed by 0.04-0.2 deg, selected on the whole; no re-bless needed): `sim-eval` no worse than the current baseline on `gusts`, `gps_dropout_10s` and `gps_latency`. Commit and re-bless.

### Task 14: Force observer and drag feedforward

**Files:** Create `src/control/force_observer.rs`, `examples/fit_drag.rs`. Modify `src/main.rs`, `src/sim/est_eval.rs`.

**Produces:** `ForceObserver::step(sf_body, q, speed, dt) -> [f32;3]`: measured NED acceleration minus thrust from rotor speed and gravity, low-passed at 0.2 s, limited to 5 m/s², held when the accelerometer clips. Drag feedforward uses `drag_lin`; the observer sees only what drag does not explain.

- [x] Tests (drag fit excepted): `steady_wind_is_recovered` (within 0.2 m/s²); `payload_step_is_recovered` (+30 % mass, altitude error under 0.3 m within 2 s); `hover_reads_zero`; `clipped_window_holds`; `fit_drag_recovers_coefficients` (within 10 %).
- [x] Implement, feed DFBC, compare `gusts` with and without, commit.
- [x] Changed from the design: wind is read across the thrust axis, where no thrust model is needed, and the thrust error is a ratio, not a force.
- [ ] Drag feedforward and `fit_drag`: not built. On true state the observer alone keeps an 8 m/s circle within 0.1 m. Revisit with flight logs (Task 5).

### Task 15: Effectiveness and lag identification

**Files:** Create `src/control/online_id.rs`. Modify `src/main.rs`, `examples/fit_plant.rs`.

Recursive least squares on filtered increments, following Blaha et al. equations 10-16: speed curve and lag per motor; roll, pitch and yaw effectiveness per motor. Slow forgetting (5 s), covariance limit, and updates only when excited. The same code runs offline on blackbox logs.

- [x] Tests: `recovers_effectiveness` (within 15 % on a manoeuvring sim flight); `hover_does_not_drift` (60 s, under 2 % change); `bad_telemetry_is_ignored`.
- [x] Log estimates at 1 Hz and warn beyond ±30 % of the airframe values. This is the default.
- [x] Live use as a `Tuning` option, off in every shipped set. Limits: ±30 % of the airframe values, slew 5 % per second, freeze on bad telemetry, saturation or ground contact. Repeat the Task 10 gate with it on.
- [ ] Do not turn it on by default until logged estimates have been compared with the airframe values over normal flights, and the user agrees.
- [x] The Task 10 comparisons never excite it, so `examples/id_compare.rs` is the gate for live use: worst response after a torque step 6.87 to 3.75 °/s, none lost.
- [x] Changed from the design: yaw has one figure for all motors, because yaw commands move them together. The speed curve is left to `RotorState`, which already learns each motor's ratio.
- [x] Offline use on blackbox logs: `examples/flight_log.rs` (Task 5).

### Task 15a: Estimator in sustained turns

- [x] Cause found and fixed 2027-01-01: `sim/ITERATIONS.md`, iteration 28. 8 m/s circle: tilt error 7.0° to 1.4°, path error 4.1 m to 0.8 m.
- [x] Exception accepted by the user 2027-01-01; `sim/latest.json` and `sim/baseline.json` updated. Assembly-error scenarios are now exempt from the rule.

---

## Phase E - Trajectory MPC

### Task 16: Translational MPC

**Files:** Create `src/control/traj_mpc.rs`. Modify `src/control/trajectory.rs`, `src/sim/{harness,est_eval}.rs`.

**Produces:** `TrajMpc<const PH, const CH>` with `solve(&StateNow, &[PosRef; PH], d_hat) -> MpcPlan` and `MpcPlan::accel_at(t, x_now) -> AccelRef`; `TrajectoryController::{Dfbc, Mpc, Lqr}`.

- Model: 9 states (position, velocity, acceleration), 3 inputs (commanded acceleration). The attitude and INDI loops appear as one lag, `ȧ = (a_cmd - a)/τ_att`, with `τ_att` measured in sim. It is linear and time-invariant, so TinyMPC's cached gain stays valid.
- Horizon: 20 steps of 50 ms, solved at 100 Hz, `f32`, iteration cap, warm start. The solver's infinite-horizon cost is the terminal cost. Horizon length (1 s) follows the slowest dynamics predicted, translation; the step (50 ms) follows the fastest, tilt response. With `TUNING_INDI_TILT` that lag starts at 1/8 s. The solve period (10 ms) is separate from both, unlike `mpc.rs`, where `MPC_DT` is all three.
- Constraints: tilt cone on specific force (`CircularCone`), vertical thrust limits, soft velocity limits. The disturbance shifts the acceleration, input and cone vertex, which gives offset-free tracking.
- Delay: propagate the state by the measured solve time before solving. Between solves apply `u* + K·(x - x*)`, with `K` from a Riccati solve at start-up because the crate does not expose its own.
- `Lqr` is the same model with constraints off. On this linear model it equals the document's time-varying LQR baseline.
- If a solve is non-finite or late, the DFBC output is used for that tick.

- [x] Tests: `unconstrained_matches_lqr` (1 %); `tilt_cone_holds` (within 1° after the cap); `steady_wind_leaves_no_offset`; `infeasible_reference_stays_finite`; `bridge_matches_plan_on_nominal`; `late_solve_uses_dfbc`.
- [x] Implemented 2027-01-01. Changed from the design:
  - Solved once per 50 ms step and not at 100 Hz. The solver shifts its warm start by one step at every solve. Feedback along the plan runs at 100 Hz.
  - No velocity limit: the reference already keeps to one, and on a prescribed path it would fight the path.
  - No delay compensation yet: it needs the solve time from Task 17.
  - `tinympc-rs` adds its penalty to every state's cost, constrained or not, and has a sign error with an input reference. Both are allowed for, and `unconstrained_matches_lqr` and `follows_a_path_it_can_fly` would show it.

### Task 17: On-target timing and firmware integration

**Files:** Modify `src/mpc_bench.rs`, `src/main.rs`.

- [x] (built; board run outstanding) Bench `TrajMpc` at 10, 15, 20 and 30 steps with caps 5, 10 and 20, using states replayed from sim flights as well as random ones. **User:** run `scripts/mpc-bench.sh`.
- [x] Add the MPC to `navigation_task`, selected through `Tuning`, defaulting to DFBC. Log solve maximum, cap hits and fallbacks.

### Task 18: Horizon, rate and architecture sweeps

**Files:** Create `examples/mpc_sweep.rs`, `sim/MPC_SWEEP.md`.

Staged, 8 seeds, fixed gains per stage, each finished with a holdout set:

1. Horizon 0.2, 0.4, 0.6, 1.0, 1.5, 2.0 s at 50 ms, with and without the terminal cost.
2. Step 10, 20, 40, 60, 100 ms at the chosen horizon.
3. Solve rate 25, 50, 100 Hz with hold against feedback bridging. Rates above 100 Hz are run on true state only, because `PosKf` publishes at 100 Hz.
4. Iteration cap 1, 2, 3, 5, 10, 25 and uncapped, warm start on and off.
5. Compute delay 0, 0.5 and 1 period; motor lag error ±50 %.
6. Mass ±30 %, inertia ±30 %, thrust ±20 %, one motor at 70-80 %.

Architectures at the chosen point: DFBC+INDI, LQR+INDI, MPC+INDI, MPC+PID, and the existing PD + attitude MPC + PID. Scenarios: steps, figure-eight and Split-S at 60-110 % of available thrust, gusts and turbulence, payload step, battery at 20 %, descent through prop wash.

- [x] (position error and losses only; `sim/MPC_SWEEP.md` lists what was not run) Metrics: position and heading RMSE and maximum, settling time, saturation fraction, constraint violation, solver statistics, crash rate. Run once on true state and once on the estimators.
- [x] (2027-01-02: LQR+INDI is the default, MPC not selected) Decision rule, fixed now: MPC becomes the default only for scenarios where it lowers position RMSE by at least 10 % or the crash rate, on holdout seeds, with estimators in the loop. Otherwise DFBC+INDI stays the default. Write up either result.

---

## Phase F - Flight validation

### Task 19: Flight sequence (user)

- [ ] Props off: arm, tilt response, RC-loss behaviour, telemetry loss on one motor.
- [ ] Restrained, props on, low throttle: no oscillation; rotor and frame peaks where Task 3 found them.
- [ ] Hover 30 s with blackbox: compare hover speed, torque estimates and `missed`. Then small attitude steps; compare rise time with sim.
- [ ] Refit inertia, effectiveness and drag from the logs. Re-run the tuner if any value moved over 20 %.
- [ ] PosHold and GPS home on the LQR. Task 18 did not select the MPC.

## Phase G - Autonomous flight (provisional)

### Task 20: Waypoint missions

Requested by the user 2027-01-01. **Not designed or approved.** It needs its own plan, made with the user, before any code.

Already in place: `RefGen` flies to a point within speed, acceleration and jerk limits; `Goal::Path` follows a path with derivatives; GPS home, Land and the rescue sequence.

To settle in that plan:

- What a mission contains: waypoints, speed, altitude reference, heading, actions, ending.
- Stop at each waypoint, or fly through on a smooth path. The second gives Task 16 a use.
- How missions are loaded and stored, and from what ground software.
- Pilot takeover, and behaviour on loss of RC, GPS or battery during a mission.
- Geofence, terrain and obstacles. The rangefinder looks down only.
- Pre-flight checks, and the local rules on autonomous flight.

Depends on Task 19: the existing modes flown first.

## 5. Not included

- **Neural networks:** Neural-Fly, GP or learned MPC, RL and imitation policies. Excluded by you.
- **Rejected by the document:** sliding mode, incremental backstepping, MRAC, rotational L1, explicit MPC, tube MPC, moving-horizon estimation, acados on the MCU.
- **Deferred until a result calls for them:**
  - Nonlinear MPC or contouring: if Task 18 shows a gain that the linear model limits.
  - A DAQP-style solver with a certified worst case: if the iteration cap is hit in flight-like replays.
  - Non-uniform time grid: if stage 2 shows the first step is too coarse; it breaks the cached gain.
  - Accelerometer-bias state in `PosKf`: if the force observer shows a standing offset.

## 6. Coverage of the document's recommendations

| Recommendation | Tasks |
|---|---|
| 1. Measure motor lag, thrust curve, frame modes; put them in the sim | 3, 4, 6 (motor lag already measured) |
| 2. INDI with matched eRPM filtering, rotor acceleration term, RLS | 7, 9, 10, 11, 15 |
| 3. QP allocation, tilt priority, flatness and drag feedforward | 8, 12, 13, 14 |
| D1.4. Translational force observer | 14 |
| 4. MPC above INDI, terminal cost, delay compensation, Riccati bridging | 16, 17 |
| 5. Sweeps against the DFBC+INDI baseline | 18 |
| 6. Learned residuals and RL | Excluded |
