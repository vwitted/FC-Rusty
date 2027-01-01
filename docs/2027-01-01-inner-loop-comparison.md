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

The last two rows use 16 seeds. Both are the estimator's. In the first the
aircraft now reaches the +/-40 degree reversals it used to fall short of, and
the error grows with the rate limit (3.13 at 200 deg/s). In the second, closing the
loop on true attitude gives 0.48 degrees under either law: 20 g of vibration
clips the accelerometer and the position loop then follows the biased
estimate. The scenario's limit is 3.0, so it fails with this set. The PID
sets fail it too, at 6.2-6.7.

The MPC is slow because of its weights, not its horizon. Its terminal cost is
already the infinite-horizon LQR cost, so away from its limits it is an LQR
with a gain of 2.0 1/s. Its rate command is also limited to 40 deg/s.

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
