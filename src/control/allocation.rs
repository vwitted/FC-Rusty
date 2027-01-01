//! Constrained control allocation for four motors.
//!
//! Finds the motor outputs `u` that minimise `‖W^½(G·u - want)‖²` within
//! `lo..=hi`. When everything can be met the answer is the plain inverse.
//! When it cannot, the weights decide what is given up. Clipping an inverse
//! instead lets an excessive thrust demand saturate all four motors and
//! remove attitude control (Sun et al., arXiv 2109.01365, eq. 29-31).
//!
//! Primal active-set method: every iterate is within bounds, so stopping at
//! the iteration cap still returns something that can be flown.

#![allow(dead_code)]

pub const MAX_ITER: usize = 10;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Allocation {
    pub u: [f32; 4],
    pub iterations: usize,
    /// Motors held at a bound.
    pub saturated: [bool; 4],
}

/// `g` maps outputs to [thrust, roll, pitch, yaw]; `start` is where to begin,
/// normally the previous answer. `None` if the inputs are not finite.
pub fn allocate(
    g: &[[f32; 4]; 4],
    want: [f32; 4],
    weight: [f32; 4],
    lo: [f32; 4],
    hi: [f32; 4],
    start: [f32; 4],
) -> Option<Allocation> {
    // Normal equations: h·u = c.
    let mut h = [[0.0f32; 4]; 4];
    let mut c = [0.0f32; 4];
    for i in 0..4 {
        for j in 0..4 {
            h[i][j] = (0..4).map(|r| g[r][i] * weight[r] * g[r][j]).sum();
        }
        c[i] = (0..4).map(|r| g[r][i] * weight[r] * want[r]).sum();
    }
    if !c.iter().chain(h.iter().flatten()).all(|v| v.is_finite()) {
        return None;
    }
    // Keeps the free subproblem solvable whatever the weights.
    let trace = h[0][0] + h[1][1] + h[2][2] + h[3][3];
    for (i, row) in h.iter_mut().enumerate() {
        row[i] += 1e-7 * trace;
    }

    let mut u: [f32; 4] = core::array::from_fn(|i| {
        let s = if start[i].is_finite() { start[i] } else { lo[i] };
        s.clamp(lo[i], hi[i])
    });
    // -1 at the lower bound, +1 at the upper, 0 free.
    let mut at = [0i8; 4];
    let mut iterations = 0;
    while iterations < MAX_ITER {
        iterations += 1;
        let target = solve_free(&h, &c, &u, &at);
        // How far towards the target before a free motor meets a bound.
        let mut step = 1.0f32;
        let mut hit = None;
        for i in 0..4 {
            if at[i] != 0 {
                continue;
            }
            let d = target[i] - u[i];
            let room = if target[i] > hi[i] {
                (hi[i] - u[i]) / d
            } else if target[i] < lo[i] {
                (lo[i] - u[i]) / d
            } else {
                continue;
            };
            if room < step {
                step = room.max(0.0);
                hit = Some((i, if d > 0.0 { 1 } else { -1 }));
            }
        }
        for i in 0..4 {
            if at[i] == 0 {
                u[i] = (u[i] + step * (target[i] - u[i])).clamp(lo[i], hi[i]);
            }
        }
        if let Some((i, side)) = hit {
            at[i] = side;
            u[i] = if side > 0 { hi[i] } else { lo[i] };
            continue;
        }
        // Optimal for this set. Release the motor that most wants to leave
        // its bound; if none does, this is the answer.
        let mut worst = 1e-6 * trace;
        let mut release = None;
        for i in 0..4 {
            if at[i] == 0 {
                continue;
            }
            let gradient: f32 = (0..4).map(|j| h[i][j] * u[j]).sum::<f32>() - c[i];
            let pull = gradient * at[i] as f32;
            if pull > worst {
                worst = pull;
                release = Some(i);
            }
        }
        match release {
            Some(i) => at[i] = 0,
            None => break,
        }
    }
    u.iter().all(|v| v.is_finite()).then(|| Allocation { u, iterations, saturated: at.map(|a| a != 0) })
}

/// Minimiser over the free motors with the rest held, by Gaussian
/// elimination. The matrix is symmetric positive definite, so no pivoting.
fn solve_free(h: &[[f32; 4]; 4], c: &[f32; 4], u: &[f32; 4], at: &[i8; 4]) -> [f32; 4] {
    let mut a = *h;
    let mut b = *c;
    for i in 0..4 {
        if at[i] != 0 {
            for r in 0..4 {
                if r != i {
                    b[r] -= a[r][i] * u[i];
                    a[r][i] = 0.0;
                    a[i][r] = 0.0;
                }
            }
            a[i][i] = 1.0;
            b[i] = u[i];
        }
    }
    for k in 0..4 {
        for r in k + 1..4 {
            let f = a[r][k] / a[k][k];
            for j in k..4 {
                a[r][j] -= f * a[k][j];
            }
            b[r] -= f * b[k];
        }
    }
    let mut x = [0.0f32; 4];
    for k in (0..4).rev() {
        let tail: f32 = (k + 1..4).map(|j| a[k][j] * x[j]).sum();
        x[k] = (b[k] - tail) / a[k][k];
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframe::Airframe;
    use crate::airframes::{ALL, DEADCAT_7IN};
    use crate::sim::sensors::Rng;

    const W: [f32; 4] = [0.001, 10.0, 10.0, 0.1];
    const LO: [f32; 4] = [0.005; 4];
    const HI: [f32; 4] = [1.0; 4];

    fn effectiveness(a: &Airframe) -> [[f32; 4]; 4] {
        let mut g = [[0.0; 4]; 4];
        for m in 0..4 {
            let t = a.motor_torque(m);
            (g[0][m], g[1][m], g[2][m], g[3][m]) = (a.max_thrust / 4.0, t[0], t[1], t[2]);
        }
        g
    }

    fn produced(g: &[[f32; 4]; 4], u: &[f32; 4]) -> [f32; 4] {
        core::array::from_fn(|r| (0..4).map(|i| g[r][i] * u[i]).sum())
    }

    fn cost(g: &[[f32; 4]; 4], u: &[f32; 4], want: &[f32; 4]) -> f64 {
        let p = produced(g, u);
        (0..4).map(|r| W[r] as f64 * (p[r] as f64 - want[r] as f64).powi(2)).sum()
    }

    #[test]
    fn meets_a_feasible_demand() {
        for a in ALL {
            let g = effectiveness(a);
            let want = produced(&g, &[0.10, 0.14, 0.12, 0.08]);
            let r = allocate(&g, want, W, LO, HI, [0.1; 4]).unwrap();
            let got = produced(&g, &r.u);
            for k in 0..4 {
                assert!((got[k] - want[k]).abs() < 2e-3 * (1.0 + want[k].abs()), "{}: {got:?} {want:?}", a.name);
            }
            assert_eq!(r.saturated, [false; 4]);
        }
    }

    /// Against the best of all 81 combinations of low / free / high.
    #[test]
    fn matches_exhaustive_search() {
        let g = effectiveness(&DEADCAT_7IN);
        let mut rng = Rng::new(7);
        let mut capped = 0;
        let n = 2000;
        for _ in 0..n {
            let want = [
                rng.uniform() * 120.0,
                rng.normal() * 3.0,
                rng.normal() * 3.0,
                rng.normal() * 0.5,
            ];
            let start = core::array::from_fn(|_| rng.uniform());
            let r = allocate(&g, want, W, LO, HI, start).unwrap();
            capped += (r.iterations == MAX_ITER) as u32;
            assert!((0..4).all(|i| r.u[i] >= LO[i] && r.u[i] <= HI[i]), "{:?}", r.u);

            let mut h = [[0.0f32; 4]; 4];
            let mut c = [0.0f32; 4];
            for i in 0..4 {
                for j in 0..4 {
                    h[i][j] = (0..4).map(|k| g[k][i] * W[k] * g[k][j]).sum();
                }
                c[i] = (0..4).map(|k| g[k][i] * W[k] * want[k]).sum();
            }
            let mut best = f64::INFINITY;
            for code in 0..81 {
                let at: [i8; 4] = core::array::from_fn(|i| (code / 3i32.pow(i as u32) % 3) as i8 - 1);
                let held = core::array::from_fn(|i| if at[i] < 0 { LO[i] } else { HI[i] });
                let u = solve_free(&h, &c, &held, &at);
                if (0..4).all(|i| u[i] >= LO[i] - 1e-6 && u[i] <= HI[i] + 1e-6) {
                    best = best.min(cost(&g, &u, &want));
                }
            }
            let got = cost(&g, &r.u, &want);
            assert!(got <= best * 1.01 + 1e-4, "{want:?}: {got} vs best {best}");
        }
        assert!(capped * 100 < n, "{capped} of {n} reached the iteration cap");
    }

    /// Asked for more than it has, the aircraft keeps roll and pitch and
    /// gives up thrust: at both ends of the throttle.
    #[test]
    fn saturation_gives_up_thrust_before_roll_and_pitch() {
        let g = effectiveness(&DEADCAT_7IN);
        for thrust in [0.0, 100.0] {
            let want = [thrust, 1.0, -0.8, 0.0];
            let r = allocate(&g, want, W, LO, HI, [0.1; 4]).unwrap();
            let got = produced(&g, &r.u);
            assert!((got[1] - 1.0).abs() < 0.03, "roll {got:?}");
            assert!((got[2] + 0.8).abs() < 0.03, "pitch {got:?}");
        }
    }

    #[test]
    fn rejects_non_finite_input() {
        let g = effectiveness(&DEADCAT_7IN);
        assert!(allocate(&g, [f32::NAN, 0.0, 0.0, 0.0], W, LO, HI, [0.1; 4]).is_none());
        let ok = allocate(&g, [7.0, 0.0, 0.0, 0.0], W, LO, HI, [f32::NAN; 4]).unwrap();
        assert!(ok.u.iter().all(|v| v.is_finite()));
    }
}
