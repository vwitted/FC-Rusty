# Trajectory MPC: settings and architectures

2027-01-02, `examples/mpc_sweep.rs`, deadcat_7in. Path error, m: RMS over the
seeds / largest peak. A star marks paths at or past the 45 degree tilt limit.

## Decision

**LQR + INDI stays selected.** The rule, fixed beforehand: the MPC replaces
the default only where it lowers position RMSE by 10 % or the crash rate, on
holdout seeds, with the estimators in the loop.

- Nothing crashed under any architecture.
- The MPC meets the 10 % in one of twelve scenarios, the figure 8 at 14 m/s
  (17 %). On the two circles at and past the limit it is 10 % and 7 % worse
  than the LQR. Elsewhere they are within 3 %.
- On true state the MPC has half the LQR's error on the figure 8 at 14 m/s and
  the circle at 10 m/s, and 18 % more on the circle at 11 m/s. The estimators
  take most of the gain away.

## Architectures, seeds 101-116, estimators in the loop

| | feedback + INDI | LQR + INDI | MPC + INDI | MPC + PID | PD + attitude MPC + PID |
|---|---|---|---|---|---|
| figure 8, 9 m/s | 0.87 / 1.8 | 0.84 / 1.7 | 0.86 / 1.7 | 0.84 / 1.6 | 10.31 / 16.7 |
| figure 8, 14 m/s * | 3.65 / 9.8 | 3.21 / 7.8 | 2.65 / 7.4 | 2.65 / 8.0 | 13.55 / 23.1 |
| circle, 10 m/s * | 5.38 / 9.6 | 3.64 / 6.9 | 3.99 / 9.2 | 3.96 / 9.1 | 19.16 / 31.6 |
| circle, 8 m/s | 0.88 / 2.0 | 0.85 / 2.0 | 0.84 / 2.0 | 0.84 / 2.1 | 13.55 / 17.2 |
| circle, 11 m/s * | 7.24 / 13.3 | 6.13 / 11.7 | 6.55 / 14.3 | 6.50 / 14.1 | 17.24 / 32.3 |
| hold, height steps | 0.73 / 1.7 | 0.73 / 1.7 | 0.73 / 1.8 | 0.74 / 1.8 | 0.63 / 1.8 |
| hold, gusts | 0.69 / 1.7 | 0.71 / 1.7 | 0.72 / 1.7 | 0.71 / 1.7 | 0.68 / 2.0 |
| figure 8 9 m/s, gusts | 0.85 / 1.7 | 0.84 / 1.6 | 0.85 / 1.7 | 0.85 / 1.7 | 10.29 / 16.7 |
| figure 8 9 m/s, +30% mass | 0.92 / 2.0 | 0.91 / 2.0 | 0.89 / 1.8 | 0.91 / 1.9 | 10.35 / 16.8 |
| figure 8 9 m/s, weak motor | 0.90 / 1.9 | 0.89 / 2.0 | 0.89 / 2.0 | 0.86 / 1.8 | 10.32 / 16.7 |
| figure 8 9 m/s, battery 20% | 0.92 / 1.9 | 0.89 / 1.8 | 0.91 / 1.9 | 0.91 / 1.9 | 10.31 / 16.7 |
| descent in prop wash | 0.74 / 1.7 | 0.73 / 1.7 | 0.73 / 1.7 | 0.74 / 1.8 | 0.65 / 1.8 |

## The same on true state

| | feedback + INDI | LQR + INDI | MPC + INDI | MPC + PID | PD + attitude MPC + PID |
|---|---|---|---|---|---|
| figure 8, 9 m/s | 0.05 / 0.1 | 0.06 / 0.1 | 0.06 / 0.1 | 0.06 / 0.1 | 10.31 / 15.9 |
| figure 8, 14 m/s * | 2.97 / 5.5 | 2.25 / 3.7 | 1.19 / 2.2 | 1.21 / 2.2 | 13.78 / 23.0 |
| circle, 10 m/s * | 4.08 / 5.3 | 2.00 / 2.7 | 0.92 / 1.1 | 0.93 / 1.1 | 18.86 / 30.8 |
| circle, 8 m/s | 0.09 / 0.1 | 0.08 / 0.1 | 0.09 / 0.1 | 0.08 / 0.1 | 13.11 / 15.4 |
| circle, 11 m/s * | 6.32 / 9.7 | 5.19 / 7.2 | 6.10 / 11.5 | 6.03 / 11.3 | 16.99 / 29.2 |
| hold, height steps | 0.00 / 0.0 | 0.00 / 0.0 | 0.00 / 0.0 | 0.00 / 0.0 | 0.00 / 0.0 |
| hold, gusts | 0.04 / 0.2 | 0.03 / 0.2 | 0.03 / 0.2 | 0.03 / 0.2 | 0.39 / 1.8 |
| figure 8 9 m/s, gusts | 0.09 / 0.3 | 0.09 / 0.4 | 0.10 / 0.4 | 0.09 / 0.4 | 10.29 / 16.8 |
| figure 8 9 m/s, +30% mass | 0.04 / 0.1 | 0.05 / 0.1 | 0.05 / 0.1 | 0.05 / 0.1 | 10.34 / 16.0 |
| figure 8 9 m/s, weak motor | 0.05 / 0.1 | 0.06 / 0.1 | 0.06 / 0.1 | 0.06 / 0.1 | 10.31 / 16.0 |
| figure 8 9 m/s, battery 20% | 0.05 / 0.1 | 0.06 / 0.1 | 0.06 / 0.1 | 0.06 / 0.1 | 10.31 / 15.9 |
| descent in prop wash | 0.00 / 0.0 | 0.00 / 0.0 | 0.00 / 0.0 | 0.00 / 0.0 | 0.00 / 0.0 |

The PD is given only the point and not the path's velocity, so its moving
paths are not a like-for-like comparison.

## Settings, seeds 1-8, estimators in the loop

### Horizon, 50 ms steps

| | 0.2 s | 0.4 s | 0.6 s | 1.0 s | 1.5 s | 2.0 s |
|---|---|---|---|---|---|---|
| figure 8, 9 m/s | 0.83 / 1.6 | 0.83 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 | 0.80 / 1.6 | 0.80 / 1.6 |
| figure 8, 14 m/s * | 3.00 / 8.9 | 2.82 / 8.8 | 2.64 / 7.3 | 2.52 / 6.3 | 2.37 / 5.9 | 2.24 / 5.5 |
| circle, 10 m/s * | 5.03 / 10.8 | 4.82 / 10.4 | 4.55 / 9.9 | 4.05 / 9.3 | 3.67 / 8.7 | 3.53 / 8.4 |

### Step, 1 s horizon (each solved once per step)

| | 30 ms x 40 | 50 ms x 20 | 100 ms x 10 |
|---|---|---|---|
| figure 8, 9 m/s | 0.80 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 |
| figure 8, 14 m/s * | 2.48 / 6.7 | 2.52 / 6.3 | 2.53 / 6.3 |
| circle, 10 m/s * | 3.92 / 9.1 | 4.05 / 9.3 | 3.98 / 9.2 |

### Iteration cap

| | 1 | 2 | 3 | 5 | 10 | 25 | 200 |
|---|---|---|---|---|---|---|---|
| figure 8, 9 m/s | 0.80 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 | 0.81 / 1.6 |
| figure 8, 14 m/s * | 2.47 / 5.9 | 2.48 / 5.9 | 2.51 / 6.1 | 2.51 / 6.1 | 2.52 / 6.3 | 2.54 / 6.4 | 2.56 / 6.5 |
| circle, 10 m/s * | 2.70 / 4.6 | 3.34 / 8.0 | 3.62 / 8.5 | 3.87 / 8.9 | 4.05 / 9.3 | 4.17 / 9.4 | 4.27 / 9.4 |

### Lag assumed, times 0.125 s and 0.05 s

| | LQR x0.5 | MPC x0.5 | LQR x1 | MPC x1 | LQR x1.5 | MPC x1.5 | LQR x2 | MPC x2 | LQR x3 | MPC x3 |
|---|---|---|---|---|---|---|---|---|---|---|
| figure 8, 9 m/s | 0.81 / 1.5 | 0.81 / 1.5 | 0.80 / 1.6 | 0.81 / 1.6 | 0.81 / 1.7 | 0.83 / 1.7 | 0.85 / 1.7 | 0.85 / 1.8 | 0.86 / 1.7 | 0.86 / 1.7 |
| figure 8, 14 m/s * | 3.69 / 8.3 | 3.16 / 10.0 | 3.15 / 7.1 | 2.52 / 6.3 | 2.71 / 6.2 | 2.20 / 5.8 | 2.47 / 5.6 | 2.13 / 4.5 | 2.31 / 5.1 | 2.23 / 4.2 |
| circle, 10 m/s * | 5.05 / 8.4 | 4.57 / 9.6 | 3.63 / 6.3 | 4.05 / 9.3 | 2.30 / 4.6 | 3.20 / 8.8 | 1.42 / 3.0 | 1.76 / 6.9 | 1.21 / 2.4 | 1.20 / 2.5 |

- The horizon matters only at the limit, and there longer is better up to the
  2 s tried. Step length hardly matters.
- With the estimators in the loop, fewer iterations do better at the limit.
  Why was not established. It is not a reason to trust an unconverged solve.
- The lag is a measured quantity: 0.125-0.139 s for tilt steps of 3-20
  degrees, 0.02 s for thrust (`the_lag_assumed_is_the_one_there_is`).
  Assuming more is a different tuning, better at the limit. Over the model
  errors of `ROBUST=1 path_compare`, 1.5 times the lag takes the LQR's median
  on the 10 m/s circle from 3.80 to 2.53 m, and the worst case of the figure 8
  at 9 m/s from 0.98 to 1.26 m. Not adopted: flight modes do not reach the
  limit.

## Not run

- Without the terminal cost: the solver has it built in.
- Solve rates other than one per step, and holding a command between solves:
  the solver shifts its warm start by a step at every solve.
- Compute delay: wants the board's solve time (`scripts/mpc-bench.sh`).
- Split-S: no position mode flies one. Payload step: only constant extra mass.
- Settling time, heading error and saturation were not recorded.
