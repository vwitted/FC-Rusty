# Inner-loop comparison, 2027-01-01

Simulation only. Airframe `deadcat_7in`, whose thrust and inertia are not
measured. Nothing here has flown.

## Sets compared

Named in `src/airframes/deadcat_7in.rs`. `base` is what the firmware flies.

| Set | Inner loop | Origin |
|---|---|---|
| `base` | PID | 200 Hz era gains |
| `ga_v2` | PID | `ga_tune`, 2026-09-20 |
| `pid_rotor` | PID over the rotor-speed loop | `ga_tune`, GA_ROBUST=1, seed 23, 28 x 16 |
| `indi_base` | INDI | Formula, nothing fitted |
| `indi` | INDI | Stiffest of a scan that kept the envelope |
| `indi_stiff` | INDI | `ga_tune`, as `pid_rotor` |

A plain PID refitted the same way lost a holdout case (44 of 46) and was not
kept.

## Results

| | base | ga_v2 | pid_rotor | indi_base | indi | indi_stiff |
|---|---|---|---|---|---|---|
| Sweep failures of 664, 8 kHz rows | not run | 29 | 36 | 16 | 16 | 30 |
| Torque step 30 rad/s², peak deg | limit cycle | 0.67 | 0.44 | 1.14 | 0.67 | 0.29 |
| Same, RMS deg | | 0.41 | 0.10 | 0.39 | 0.21 | 0.07 |
| Chatter in rotor vibration, % | | 3.45 | 2.85 | 0.35 | 0.80 | 3.94 |
| Model-error grid, lost of 54 | 27 | 0 | 0 | 0 | 0 | 0 |
| `sim-eval` GPS dropout, tilt RMS deg | lost | 1.31 | 1.28 | 2.85 | 2.81 | 2.44 |
| `sim-eval` altitude steps, tilt RMS deg | lost | 0.77 | 0.74 | 1.68 | 1.40 | 1.06 |

The 16 failures are a dead motor and a start at 179 degrees. Model errors are
mass and inertia ±30 %, thrust ±20 %, motor lag x0.7 and x1.4.

## Findings

- `base` loses the aircraft in all 17 `sim-eval` scenarios on this airframe.
- INDI at its formula gains has the widest envelope. It alone survives a
  motor at 25 % command and 40 % gyro availability. Stiffer gains trade that
  for torque rejection.
- The plan's gate for selecting INDI is not met: its torque-step peak is not
  below `pid_rotor`. PID remains selected.
- A 20 degree roll takes 1.75 s with every inner loop, because the attitude
  MPC sets it. With angle-P at 8 1/s it takes 0.24-0.29 s. The inner loop is
  not what limits response today.
- INDI needs the rotor loop to learn each motor's speed against its curve.
  Without that, a low battery left a standing 3 degree tilt.
- INDI pitches on large throttle steps. At 90 % collective the rotor loop has
  no headroom left to equalise the slower front motors. This is the
  altitude-step row.

## Limits

- `indi` was chosen on the sweep itself and has no holdout.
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
```
