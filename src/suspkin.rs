//! The spring's travel against the wheel's for the suspensions whose spring
//! is not a vertical one at the hub.
//!
//! The game measures each suspension's spring travel its own way (Sept
//! build): double wishbone, old multilink and trailing arm take the hub's
//! height in the body against its design height (FUN_142413280,
//! FUN_142421140, FUN_14242be60) - a vertical spring at the wheel, motion
//! ratio 1. The strut and the strut multilink take the strut's length, top
//! mount on the body to the strut's point on the hub, against that length at
//! the design point (FUN_14241d0a0 / FUN_14241af50 susp+0x530,
//! FUN_142424d80 / FUN_1424223a0 susp+0x5d0). The new multilink takes the
//! coilover's length, car_coilover on the body to bottom_coilover on the hub
//! or on the link / arm marked has_coilover_attached (FUN_142432410, set up in
//! FUN_142431..: the bottom point rides that link at its fraction along it,
//! offset sideways in a body-fixed direction). The double wishbone with a
//! coilover does the same on its lower arm (FUN_1424362e0), which
//! Geometry::motion_ratio already gives.
//!
//! Here the hub is moved through its travel the way ODE's joints hold it -
//! rods (two per A-arm, one per link, the tie rod), and for a strut the
//! slider that keeps the hub on the strut's axis through the top mount
//! (joints susp+0x318 / +0x320) - and the spring's length read at each
//! height: a table of spring compression against wheel travel.

use glam::{DQuat, DVec3, Vec3};

/// How the hub is held: rods between a body point and a hub point, and for a
/// strut the slider (body top mount, hub point on the strut).
#[derive(Clone, Debug, Default)]
pub struct Linkage {
    pub rods: Vec<(Vec3, Vec3)>,
    pub slider: Option<(Vec3, Vec3)>,
}

/// Where the spring's lower end rides.
#[derive(Clone, Copy, Debug)]
pub enum Bottom {
    /// a point on the hub
    Hub(Vec3),
    /// on a rod from body point `a` (an arm: the midpoint of its two body
    /// points) to hub point `h`, the spring's design point `p`
    OnRod { a: Vec3, h: Vec3, p: Vec3 },
}

struct Pose {
    q: DQuat,
    t: DVec3,
}

impl Pose {
    fn at(&self, p: Vec3) -> DVec3 {
        self.q * p.as_dvec3() + self.t
    }
}

fn pose(u: &[f64; 6]) -> Pose {
    Pose { q: DQuat::from_scaled_axis(DVec3::new(u[0], u[1], u[2])), t: DVec3::new(u[3], u[4], u[5]) }
}

impl Linkage {
    /// one degree of freedom left: 5 rods, or 3 rods and the slider
    pub fn ok(&self) -> bool {
        self.rods.len() + if self.slider.is_some() { 2 } else { 0 } == 5
    }

    fn residual(&self, u: &[f64; 6], y: f64, out: &mut Vec<f64>) {
        out.clear();
        let p = pose(u);
        for &(b, h) in &self.rods {
            let l0 = (b - h).as_dvec3().length();
            out.push((p.at(h) - b.as_dvec3()).length() - l0);
        }
        if let Some((top, s)) = self.slider {
            let a = (s - top).as_dvec3().normalize();
            let c = (p.q * a).cross(top.as_dvec3() - p.at(s));
            out.extend([c.x, c.y, c.z]);
        }
        out.push(u[4] - y);
    }

    /// The hub's pose with its centre `y` above the design point.
    fn solve(&self, y: f64, mut u: [f64; 6]) -> Option<[f64; 6]> {
        let mut r = Vec::new();
        let mut rp = Vec::new();
        for _ in 0..40 {
            self.residual(&u, y, &mut r);
            let err: f64 = r.iter().map(|v| v * v).sum();
            if err < 1e-22 {
                return Some(u);
            }
            // Gauss-Newton on a central-difference Jacobian
            let n = r.len();
            let mut j = vec![[0.0f64; 6]; n];
            for c in 0..6 {
                let h = 1e-7;
                let mut up = u;
                up[c] += h;
                self.residual(&up, y, &mut rp);
                let mut um = u;
                um[c] -= h;
                let mut rm = Vec::new();
                self.residual(&um, y, &mut rm);
                for i in 0..n {
                    j[i][c] = (rp[i] - rm[i]) / (2.0 * h);
                }
            }
            let mut a = [[0.0f64; 6]; 6];
            let mut g = [0.0f64; 6];
            for i in 0..n {
                for c in 0..6 {
                    g[c] += j[i][c] * r[i];
                    for d in 0..6 {
                        a[c][d] += j[i][c] * j[i][d];
                    }
                }
            }
            for c in 0..6 {
                a[c][c] += 1e-12;
            }
            let d = solve6(a, g)?;
            for c in 0..6 {
                u[c] -= d[c];
            }
        }
        self.residual(&u, y, &mut r);
        (r.iter().map(|v| v * v).sum::<f64>() < 1e-14).then_some(u)
    }

    /// Spring compression (m, + = shorter than at the design point) against
    /// wheel travel (m, + = the hub up into the body), `n` steps each way of
    /// `step` m. None when the linkage is not one degree of freedom or does
    /// not close.
    pub fn spring_table(&self, top: Vec3, bottom: Bottom, step: f32, n: usize) -> Option<Vec<(f32, f32)>> {
        if !self.ok() {
            return None;
        }
        let len = |u: &[f64; 6]| -> f64 {
            let p = pose(u);
            let b = match bottom {
                Bottom::Hub(h) => p.at(h),
                Bottom::OnRod { a, h, p: bp } => {
                    let (a, h0, bp) = (a.as_dvec3(), h.as_dvec3(), bp.as_dvec3());
                    let line0 = h0 - a;
                    let f = (bp - a).dot(line0) / line0.length_squared();
                    let off = (bp - a) - line0 * f;
                    let d = off.length();
                    let line = p.at(h) - a;
                    let mut side = DVec3::ZERO;
                    if d > 1e-5 {
                        // the offset keeps its direction in the body, square
                        // to the link
                        let dir = off / d;
                        let un = line.normalize();
                        side = (dir - un * dir.dot(un)).normalize_or_zero() * d;
                    }
                    a + line * f + side
                }
            };
            (b - top.as_dvec3()).length()
        };
        let u0 = [0.0; 6];
        let l0 = len(&u0);
        let mut out = vec![(0.0f32, 0.0f32)];
        for dir in [1.0f64, -1.0] {
            let mut u = u0;
            for i in 1..=n {
                let y = dir * step as f64 * i as f64;
                match self.solve(y, u) {
                    Some(v) => {
                        u = v;
                        out.push((y as f32, (l0 - len(&u)) as f32));
                    }
                    None => break,
                }
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        // a usable table reaches both ways and rises with the travel
        let ok = out.len() >= 5 && out.windows(2).all(|w| w[1].1 > w[0].1);
        ok.then_some(out)
    }
}

/// a x = b for a symmetric 6x6 (Gaussian elimination, partial pivoting)
fn solve6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for c in 0..6 {
        let p = (c..6).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-30 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..6 {
            let f = a[r][c] / a[c][c];
            for k in c..6 {
                a[r][k] -= f * a[c][k];
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 6];
    for c in (0..6).rev() {
        let s: f64 = (c + 1..6).map(|k| a[c][k] * x[k]).sum();
        x[c] = (b[c] - s) / a[c][c];
    }
    Some(x)
}

/// The spring's compression and its rate (the motion ratio) at wheel travel
/// `x` from a spring_table; past the ends, straight on at the end's slope.
pub fn comp_at(t: &[(f32, f32)], x: f32) -> (f32, f32) {
    let i = match t.iter().position(|p| p.0 > x) {
        Some(0) => 1,
        Some(i) => i,
        None => t.len() - 1,
    };
    let (a, b) = (t[i - 1], t[i]);
    let m = (b.1 - a.1) / (b.0 - a.0);
    (a.1 + (x - a.0) * m, m)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A strut straight above the hub centre: the spring shortens as the
    /// hub rises, one for one.
    #[test]
    fn vertical_strut_is_one_to_one() {
        let l = Linkage {
            rods: vec![
                (Vec3::new(0.5, 0.0, 0.3), Vec3::new(0.0, 0.0, 0.0)),
                (Vec3::new(0.5, 0.0, -0.3), Vec3::new(0.0, 0.0, 0.0)),
                (Vec3::new(0.5, 0.05, 0.15), Vec3::new(0.0, 0.05, 0.15)),
            ],
            slider: Some((Vec3::new(0.0, 0.6, 0.0), Vec3::new(0.0, 0.1, 0.0))),
        };
        let t = l.spring_table(Vec3::new(0.0, 0.6, 0.0), Bottom::Hub(Vec3::new(0.0, 0.1, 0.0)), 0.01, 3).unwrap();
        let (c, m) = comp_at(&t, 0.0);
        assert!(c.abs() < 1e-5, "{t:?}");
        assert!((m - 1.0).abs() < 0.05, "{t:?}");
    }

    /// The AE86's front strut (rim offset applied): the wheel sits outboard
    /// of the strut's foot, so the strut moves ~0.75 m per metre of wheel.
    #[test]
    fn ae86_strut_motion_ratio() {
        let rim = 0.19;
        let p = |x: f32, y: f32, z: f32| Vec3::new(x - rim, y, z);
        let ball = p(0.285, -0.0938, 0.0);
        let l = Linkage {
            rods: vec![(p(0.55, -0.0088, 0.365), ball), (p(0.55, 0.0212, -0.01), ball), (p(0.55, 0.0712, -0.1), p(0.315, -0.0138, -0.1))],
            slider: Some((p(0.477, 0.5262, -0.018), ball)),
        };
        let t = l.spring_table(p(0.477, 0.5262, -0.018), Bottom::Hub(ball), 0.01, 10).unwrap();
        let (_, m) = comp_at(&t, 0.0);
        assert!((m - 0.748).abs() < 0.01, "{m}");
        let (c, _) = comp_at(&t, 0.1);
        assert!((c - 0.079).abs() < 0.002, "{c}");
    }
}
