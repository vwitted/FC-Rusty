# Inner-loop comparison, 2027-01-01

Simulation only. Airframe `deadcat_7in`, whose thrust and inertia are not
measured. Nothing here has flown.

**Decision:** the firmware flies INDI, chosen by the user.
The plan's gate asked for a lower torque-step peak than the best PID. INDI
does not have one; it was judged the better choice on the whole.

## Sets compared

Named in `src/airframes/deadcat_7in.rs`.

| Set | Inner loop | Origin |
|---|---|---|
| `base` | PID | 200 Hz era gains, flown by the firmware until now |
| `ga_v2` | PID | `ga_tune`, 2026-09-20 |
| `pid_rotor` | PID over the rotor-speed loop | `ga_tune`, GA_ROBUST=1, seed 23, 28 x 16 |
| `indi_base` | INDI | Formula, nothing fitted |
| `indi` | INDI | Scan on the sweep and the GA_ROBUST set |
| `indi_stiff` | INDI | `ga_tune`, as `pid_rotor`, before the integral term |

A plain PID refitted the same way lost a holdout case (44 of 46) and was not
kept.

## Results

Lower is better.

| | ga_v2 | pid_rotor | indi_base | indi | indi_stiff |
|---|---|---|---|---|---|
| Sweep failures of 664, 8 kHz rows | 30 | 34 | 16 | 16 | 29 |
| `ga_tune` robust score, train | 2.58 | 2.22 | | 2.43 | 2.48 |
| `ga_tune` robust score, holdout | 2.66 | 2.37 | | 2.43 | 2.67 |
| Torque step 30 rad/s², peak deg | 0.67 | 0.44 | 1.10 | 0.70 | 0.29 |
| Same, RMS deg | 0.41 | 0.10 | 0.21 | 0.13 | 0.04 |
| Chatter in rotor vibration, % | 3.54 | 2.92 | 0.28 | 0.71 | 3.88 |
| Model-error grid, lost of 54 | 0 | 0 | 0 | 0 | 0 |
| `sim-eval` GPS dropout, tilt-estimate RMS deg | 1.33 | 1.32 | 1.36 | 1.38 | 1.33 |
| `sim-eval` altitude steps, same | 0.79 | 0.75 | 1.69 | 1.65 | 1.13 |

`base` loses 27 of the 54 model-error cases and the aircraft in all 17
`sim-eval` scenarios. The 16 INDI failures are a dead motor and a start at
179 degrees. Model errors are mass and inertia ±30 %, thrust ±20 %, motor lag
x0.7 and x1.4.

## Where INDI loses and wins in the tuner

`GA_DETAIL=1` prints the score of every case. `indi` against `pid_rotor`:

| Case | pid_rotor | indi | Cause |
|---|---|---|---|
| Motor suddenly at 50 % | 2.12 | 3.92 | 4.4 deg kick and heading drift while the rotor loop relearns the motor |
| Motor suddenly at 60 %, 80 %, 85 % | 1.26-1.86 | 2.37-3.43 | Same |
| Low battery, damaged prop | 1.13-1.43 | 1.63-1.94 | Same, milder |
| Steady torque, roll and pitch | 1.43-1.78 | 1.72-2.06 | Lower stiffness |
| Gyro noise 4 and 8 deg/s | 2.37, 3.01 | 1.68, 2.04 | INDI drives the motors a quarter as hard |
| Rotor vibration | 2.01, 2.39 | 1.56, 1.72 | Same |
| Vibration at 80-600 Hz | 2.16-3.52 | 1.54-3.16 | Same |
| Upsets, roll steps | equal | equal | Set by the attitude MPC |

## What the breakdown changed

The first INDI fit scored 3.30. The case list showed why:

- **Heading drift.** RMS 49 degrees with a motor at 50 %, 10-22 degrees in
  strong 20-70 Hz vibration. INDI cancels torque it can measure, but a rotor
  that does not reach its commanded speed leaves a standing rate error. A
  slow integral of rate error removes it. The sweep scores roll and pitch
  only, so it had not shown this.
- **Unbalanced start.** Runs began with four equal rotor speeds, which is not
  hover on a frame with an offset centre of gravity. This cost every case,
  INDI most. Runs now start balanced.
- **Take-off.** Lift is calculated from `max_thrust`. With true thrust at
  60 % of the figure, INDI took itself to be flying on the ground, wound up,
  and left at 13 degrees. It now also needs movement on the accelerometer or
  gyro. Tested at 60-120 % of the figure.

## Other findings

- A 20 degree roll takes 1.75 s with every inner loop, because the attitude
  MPC sets it. With angle-P at 8 1/s it takes 0.24-0.29 s.
- INDI needs the rotor loop to learn each motor's speed against its curve.
  Without that, a low battery left a standing 3 degree tilt.
- INDI pitches on large throttle steps. At 90 % collective the rotor loop has
  no headroom left to equalise the slower front motors.

## Attitude law above INDI

Added the same day. `indi` against `indi_tilt`, which the firmware now flies
(tilt gain 8 1/s, rate limit 120 deg/s).

| | attitude MPC | tilt-prioritised |
|---|---|---|
| 20 deg roll, 90 % rise, s | 1.76 | 0.27 |
| Sweep failures of 664 | 16 | 8 (dead motor only) |
| Upside-down start | lost in 100 m | recovers in 1.3 s, 29 m lost |
| Torque step 30 rad/s², peak deg | 0.70 | 0.87 |
| Hold in 15 m/s wind, attitude RMS deg | 2.56 | 0.90 |
| `airmode_transitions`, tilt-estimate RMS deg | 1.40 | 1.93 |
| `accel_saturation`, tilt-estimate RMS deg | 2.52 | 4.21 |

The last two rows use 16 seeds.

- `airmode_transitions`: the aircraft now reaches the +/-40 degree reversals
  it used to fall short of, and the error grows with the rate limit (3.13 at
  200 deg/s). It rises on true state too, from 1.18 to 1.49.
- `accel_saturation`: 20 g at 237 Hz clips every 10 ms window, and clipped
  windows are discarded, so this is flight without an accelerometer. Tilt
  comes from the gyro and GPS acceleration. With the controllers on true
  state the error is 0.48 degrees under either law, so it needs the closed
  loop to grow. Which part of the loop is responsible was not isolated.
  Position control with feedforward brings it to 1.2. Not pursued further:
  the `MEKF` log line now counts clipped windows (`accel_clip`), which shows
  whether the aircraft ever does this.

The MPC is slow because of its weights, not its horizon. Its terminal cost is
already the infinite-horizon LQR cost, so away from its limits it is an LQR
with a gain of 2.0 1/s. Its rate command is also limited to 40 deg/s.

## Position control above both

`indi_tilt` against `indi_flat`: a smooth
reference whose acceleration and jerk are fed forward
(`control/trajectory.rs`). `path_compare`, six seeds, estimators in the loop.
Distance from the path, RMS, m:

| | PD | with feedforward | the same, on true state |
|---|---|---|---|
| Hold, calm | 0.87 | 0.89 | 0.00 |
| Hold, 15 m/s wind | 2.48 | 2.00 | 2.03 |
| Hold, 22 m/s wind | 4.87 | 3.93 | 4.34 |
| Circle 10 m, 6 m/s | 8.98 | 1.49 | 0.22 |
| Circle 10 m, 8 m/s | 12.48 | 3.62 | 0.33 |
| Figure 8 15 m, 9 m/s | 8.95 | 0.76 | 0.26 |
| Circle 6 m/s, thrust 70 % of the figure | 9.02 | 1.63 | 0.29 |

The PD is only given the point, not its velocity, so moving paths are not
what it was built for. None was lost.

Tilt-estimate RMS, deg, against the plan's gate ("no worse"), 36 seeds:

| | PD | with feedforward |
|---|---|---|
| `gusts` | 0.51 | 0.55 |
| `gps_dropout_10s` | 2.2 | 2.4 |
| `gps_latency` | 0.65 | 0.82 |

**The gate is missed on all three**, by 0.04-0.2 degrees against a limit of
3.0. It was selected on the whole. Firmware leaves position hold when GPS
goes stale, which `gps_dropout_10s` does not model.

- Steady wind leaves an offset. The force observer below removes it.
- On paths the estimator now sets the error: compare the last two columns. In
  a sustained 8 m/s turn its tilt error is 6.6 degrees.

## Force observer

Part of `indi_flat` (`control/force_observer.rs`). Across the thrust axis an
accelerometer reads only outside forces, so wind is measured without using
the thrust figure. Along it, the reading over the thrust expected from rotor
speed gives the error of that figure. Distance from the target, RMS, m:

| | observer off | on | on, true state |
|---|---|---|---|
| Hold, calm | 0.89 | 0.89 | 0.00 |
| Hold, 15 m/s wind | 2.00 | 0.97 | 0.07 |
| Hold, 22 m/s wind | 3.93 | 1.08 | 0.16 |
| Figure 8 at 9 m/s, 8 m/s wind | 0.97 | 0.86 | 0.10 |
| Figure 8 at 9 m/s | 0.76 | 0.85 | 0.05 |
| Circle 10 m, 8 m/s | 3.62 | 4.08 | 0.09 |

- Fast paths get up to 14 % worse with the estimators and several times
  better on true state. The push is rotated by the attitude estimate, so its
  error enters here too. See below.
- `gps_dropout_10s`, 384 seeds: tilt errors over 20 degrees in 16 runs with
  the PD, 10 with the observer off, 16 with it on; over 30 in 0, 1 and 1. No
  aircraft lost. The observer does not change that tail.
- 30 % more mass all at once: within 0.3 m of height after 2 s, true state.

## Estimator in sustained turns

Cause and fix in `sim/ITERATIONS.md`, iteration 28. The magnetometer was
correcting tilt, and the accelerometer, less the GPS acceleration, was
compared with gravity and not with the whole force. `path_compare`, same
aircraft and controllers, before and after:

| | tilt error RMS, deg | path error RMS, m |
|---|---|---|
| Circle 10 m, 8 m/s | 7.05 -> 1.37 | 4.08 -> 0.81 |
| Circle 10 m, 6 m/s | 2.48 -> 0.87 | 1.70 -> 0.62 |
| Figure 8 at 9 m/s | 1.20 -> 0.93 | 0.85 -> 0.83 |
| Hold, calm | 0.46 -> 0.39 | 0.89 -> 0.75 |
| Hold, 15 m/s wind | 0.57 -> 0.90 | 0.97 -> 0.88 |

The magnetometer figures in the sim are placeholders, not measurements.

## In-flight identification

`control/online_id.rs` fits each motor's angular acceleration per thrust, the
yaw figures and each motor's lag, as multiples of the airframe file.
Estimates are logged. Using them (`Tuning::live_id`) is off in every set, and
a test keeps it off.

`id_compare indi_flat`: 30 s of brisk rate commands, then scored. Rate error
RMS, deg/s, over the same 54 model errors:

| | logged only | used |
|---|---|---|
| Manoeuvring, median / worst | 47.3 / 66.7 | 48.1 / 52.7 |
| After a torque step, median / worst | 3.14 / 6.87 | 3.12 / 3.75 |
| Chatter %, median / worst | 0.19 / 0.24 | 0.20 / 0.37 |
| Lost | 0 | 0 |

Used, it makes an aircraft that differs from its file respond like one that
does not. That is slower where the file overstates the inertia: manoeuvring is
over 5 % worse in 18 of 54.

- It needs manoeuvres. Rate commands of 15 deg/s are enough. `sim_sweep`,
  `inner_compare` and `path_compare` give the same numbers with it on and off,
  because they never excite it. They are not a test of it.
- A hover of 60 s teaches nothing, with up to 4 deg/s of gyro noise.
- Vibration of 5 deg/s at 30 Hz, 10 at 50 Hz, or 3 at 110 Hz does not mislead
  it. 15 deg/s at 30 Hz can, by 20-40 %, before the fit is dropped. Used live
  in that case the aircraft stayed under control.

## Trajectory MPC

`control/traj_mpc.rs`, selected as `PositionKind::Mpc` (`indi_mpc`), and its
gain without limits or preview as `PositionKind::Lqr` (`indi_lqr`), which the
firmware now flies. 20 steps of 50 ms, solved every 50 ms, at most 10 iterations.
`path_compare`, distance from the path, RMS, m:

| | feedback | LQR (selected) | MPC |
|---|---|---|---|
| True state: all 13 cases above, largest difference | | 0.01 | 0.02 |
| True state: circle 10 m, 10 m/s (46 deg, limit 45) | 4.21 | 2.14 | 0.94 |
| True state: figure 8 15 m, 14 m/s | 3.07 | 2.29 | 1.22 |
| True state: circle 10 m, 11 m/s (51 deg) | 6.36 | 5.24 | 6.60 |
| Estimators: the same three | 5.39, 3.99, 7.26 | 3.63, 3.42, 6.14 | 4.90, 3.24, 7.37 |

(The last row is in the order of the three above it.)

- On paths within the limits the three are one controller.
- At the limit the MPC has a quarter to two fifths of the feedback's error on
  true state. With the estimators in the loop it is 9 % and 19 % better on
  the first two, with larger peaks (10.4 and 11.6 m against 8.7 and 9.6).
  The LQR is better than the MPC on the circle and 6 % worse on the figure 8.
- Past the limit, at 11 m/s, the MPC is no better than the feedback.
- The existing flight modes stay under 4 m/s² and never reach the limit.
- Whether the MPC replaces the LQR is for plan Task 18 to decide, by its rule.
- tinympc-rs 0.2.0 has a sign error with an input reference
  (`set_initial_conditions`: B·u_ref is subtracted from the reference's
  mismatch, and should be added). `traj_mpc.rs` works around it.
  `control/mpc.rs` gives no input reference and is not affected.

## LQR selected

`ROBUST=1 path_compare`: mass and inertia x0.7-1.3, thrust x0.8-1.2, motor lag
x0.7 and x1.4, all combinations, two seeds, estimators in the loop. Path error
RMS, m, median / worst; then the largest peak. None of the 1080 was lost.

| | feedback | LQR |
|---|---|---|
| Hold in gusts | 0.82 / 0.87, 1.56 | 0.81 / 0.88, 1.59 |
| Circle 10 m, 8 m/s | 0.82 / 1.12, 2.08 | 0.79 / 1.09, 2.03 |
| Figure 8 at 9 m/s | 0.79 / 0.95, 1.47 | 0.82 / 0.98, 1.61 |
| The same, GPS 0.2 s late | 2.06 / 2.36, 5.18 | 2.05 / 2.24, 4.69 |
| Circle 10 m, 10 m/s | 5.68 / 6.24, 11.27 | 3.80 / 4.71, 9.00 |

- The gain at the limit is not from different position and velocity gains. The
  feedback law given the LQR's has 6.35 m there. The LQR also feeds back the
  acceleration the aircraft has, and commands ahead of its lag.
- The lag it assumes matters there and little elsewhere. Half the assumed
  value: 5.33 m at the limit, 0.95 on the circle. Twice: 1.80 and 0.68, but
  the figure 8 has a worst case of 1.22 and a peak of 2.33.

## Limits

- `indi` was picked from about 16 settings using the sweep and both halves of
  the robust set, so no case here is independent of the choice.
- Yaw gains rest on an estimated rotor inertia.
- Vibration amplitudes and the 110 Hz frame mode are assumed.
- INDI's cost on the H743 is not measured. The firmware logs `step max`.

## Reproduce

```
inner_compare ga_v2 pid_rotor indi_base indi indi_stiff
ANGLE_KP=8 inner_compare ...
PLANT=deadcat TUNING=indi sim_sweep --csv
sim_eval --suite sim/scenarios --airframe deadcat --tuning indi
PLANT=deadcat GA_ROBUST=1 INNER=indi GA_POP=28 GA_GENS=16 GA_SEED=23 ga_tune
PLANT=deadcat GA_ROBUST=1 INNER=indi GA_DETAIL=1 GA_EVAL=45,20,4,40,250,0.015 ga_tune
```
