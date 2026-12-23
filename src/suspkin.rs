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
    /// the rod the rack moves (its body end slides along x: the tie rod,
    /// the toe rod / link)
    pub tie: Option<usize>,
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

    /// the rods keep their design lengths; the rack's rod's body end sits
    /// `rack` m along x (the game's steer setters move the joint's body
    /// anchor after the joint took its length: 20260907 FUN_14241cea0,
    /// FUN_142424b80, FUN_1424360e0, FUN_142432290)
    fn residual_rack(&self, u: &[f64; 6], y: f64, rack: f64, out: &mut Vec<f64>) {
        out.clear();
        let p = pose(u);
        for (i, &(b, h)) in self.rods.iter().enumerate() {
            let l0 = (b - h).as_dvec3().length();
            let b = b.as_dvec3() + if self.tie == Some(i) { DVec3::X * rack } else { DVec3::ZERO };
            out.push((p.at(h) - b).length() - l0);
        }
        if let Some((top, s)) = self.slider {
            let a = (s - top).as_dvec3().normalize();
            let c = (p.q * a).cross(top.as_dvec3() - p.at(s));
            out.extend([c.x, c.y, c.z]);
        }
        out.push(u[4] - y);
    }

    /// The hub's pose with its centre `y` above the design point.
    pub fn solve(&self, y: f64, u: [f64; 6]) -> Option<[f64; 6]> {
        self.solve_rack(y, 0.0, u)
    }

    /// The hub's pose (scaled axis, translation) with its centre `y` above
    /// the design point and the rack's rod's body end moved `rack` m along
    /// x, from the guess `u`.
    pub fn solve_rack(&self, y: f64, rack: f64, mut u: [f64; 6]) -> Option<[f64; 6]> {
        let mut r = Vec::new();
        let mut rp = Vec::new();
        for _ in 0..40 {
            self.residual_rack(&u, y, rack, &mut r);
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
                self.residual_rack(&up, y, rack, &mut rp);
                let mut um = u;
                um[c] -= h;
                let mut rm = Vec::new();
                self.residual_rack(&um, y, rack, &mut rm);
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
        self.residual_rack(&u, y, rack, &mut r);
        (r.iter().map(|v| v * v).sum::<f64>() < 1e-14).then_some(u)
    }

    /// The hub's rotation for a solved pose.
    pub fn rot(u: &[f64; 6]) -> DQuat {
        DQuat::from_scaled_axis(DVec3::new(u[0], u[1], u[2]))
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

/// The whole hub linkage as the game's joints hold it, for the wheel's pose
/// (yaw and camber) against travel and rack - the cars the rig does not run
/// on its ODE rods (rigwish.rs) take their wheel angles from a table of it.
/// Points wheel-relative, as the data has them (after the rim offset).
#[derive(Clone, Debug)]
pub enum Def {
    /// rods (and a strut's slider); `tie` the rack's rod
    Rods(Linkage),
    /// SuspensionTrailingArm (20260907 ctor 0x142428b90, joints
    /// 0x142429b60): the arm on a hinge through the middle of carHingeInt /
    /// carHingeExt along int - ext; the hub on a hinge to the arm along
    /// tyreTop - tyreBottom whose anchor the game hands over as the wheel
    /// centre in the ARM's frame, i.e. the world origin at build - the
    /// car's centre of mass (see rigwish.rs) - and the toe rod carSteer
    /// (on the arm, or on the body with steer_link_to_body) -> tyreSteer
    Trailing { hi: Vec3, he: Vec3, top: Vec3, bottom: Vec3, car_steer: Vec3, tyre_steer: Vec3, to_body: bool },
}

impl Def {
    /// the same linkage mirrored on x (a left wheel; rigwish's `mir`)
    pub fn mirrored(&self) -> Def {
        let m = |p: Vec3| Vec3::new(-p.x, p.y, p.z);
        match self {
            Def::Rods(l) => Def::Rods(Linkage { rods: l.rods.iter().map(|&(a, b)| (m(a), m(b))).collect(), slider: l.slider.map(|(a, b)| (m(a), m(b))), tie: l.tie }),
            &Def::Trailing { hi, he, top, bottom, car_steer, tyre_steer, to_body } => Def::Trailing { hi: m(hi), he: m(he), top: m(top), bottom: m(bottom), car_steer: m(car_steer), tyre_steer: m(tyre_steer), to_body },
        }
    }

    /// the rack's rod's hub end (its z sets the toe's sign: FUN_142413050)
    pub fn tie_hub(&self) -> Option<Vec3> {
        match self {
            Def::Rods(l) => l.tie.and_then(|i| l.rods.get(i)).map(|r| r.1),
            Def::Trailing { tyre_steer, .. } => Some(*tyre_steer),
        }
    }

    /// The hub's rotation with the wheel centre `y` over its design height
    /// and the rack's rod moved `rack` m along x; `cg` the car's centre of
    /// mass from the wheel centre (the trailing arm's hub hinge runs
    /// through it); `u` the guess, updated.
    pub fn pose(&self, y: f64, rack: f64, cg: Vec3, u: &mut [f64; 6]) -> Option<DQuat> {
        match self {
            Def::Rods(l) => {
                let v = l.solve_rack(y, rack, *u)?;
                *u = v;
                Some(Linkage::rot(&v))
            }
            &Def::Trailing { hi, he, top, bottom, car_steer, tyre_steer, to_body } => {
                let (mid, ax) = ((0.5 * (hi + he)).as_dvec3(), (hi - he).as_dvec3().normalize());
                let (c, kd) = (cg.as_dvec3(), (top - bottom).as_dvec3().normalize());
                let l0 = (tyre_steer - car_steer).as_dvec3().length();
                let cs = car_steer.as_dvec3() + DVec3::X * rack;
                let f = |a: f64, b: f64| -> (DQuat, [f64; 2]) {
                    let ra = DQuat::from_axis_angle(ax, a);
                    let rb = DQuat::from_axis_angle(kd, b);
                    // hub point p: about the hub hinge on the arm, then the arm
                    let hub = |p: DVec3| ra * (rb * (p - c) + c - mid) + mid;
                    let arm = |p: DVec3| ra * (p - mid) + mid;
                    let inner = if to_body { cs } else { arm(cs) };
                    (ra * rb, [hub(DVec3::ZERO).y - y, (hub(tyre_steer.as_dvec3()) - inner).length() - l0])
                };
                let (mut a, mut b) = (u[0], u[1]);
                for _ in 0..30 {
                    let (_, r) = f(a, b);
                    if r[0] * r[0] + r[1] * r[1] < 1e-24 {
                        break;
                    }
                    let h = 1e-7;
                    let (_, ra) = f(a + h, b);
                    let (_, rb) = f(a, b + h);
                    let j = [[(ra[0] - r[0]) / h, (rb[0] - r[0]) / h], [(ra[1] - r[1]) / h, (rb[1] - r[1]) / h]];
                    let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
                    if det.abs() < 1e-18 {
                        return None;
                    }
                    a -= (r[0] * j[1][1] - r[1] * j[0][1]) / det;
                    b -= (j[0][0] * r[1] - j[1][0] * r[0]) / det;
                }
                let (q, r) = f(a, b);
                if r[0] * r[0] + r[1] * r[1] > 1e-14 {
                    return None;
                }
                (u[0], u[1]) = (a, b);
                Some(q)
            }
        }
    }
}

/// The hub's yaw (rad, about the body's up: + turns the nose to +x) and
/// roll (asin of its lateral axis' height) for a rotation.
pub fn yaw_roll(q: DQuat) -> (f64, f64) {
    let f = q * DVec3::Z;
    let l = q * DVec3::X;
    (f.x.atan2(f.z), l.y.clamp(-1.0, 1.0).asin())
}

/// A wheel's yaw and roll over a grid of travel (y) x rack, from Def::pose,
/// bilinear between the points; the rack's metres per radian at the design
/// point.
#[derive(Clone, Debug)]
pub struct KinTab {
    y0: f32,
    dy: f32,
    ny: usize,
    s0: f32,
    ds: f32,
    ns: usize,
    yaw: Vec<f32>,
    roll: Vec<f32>,
    /// rack m per radian of yaw at the design point (sign: the yaw's)
    pub rpr: f32,
    /// grid points that did not close (filled from a neighbour)
    pub misses: usize,
}

impl KinTab {
    /// `y` over ylo..yhi (widened to take in the design point, 0) every
    /// `dy`, the rack +-smax in `ns` (odd) points.
    pub fn build(def: &Def, cg: Vec3, ylo: f32, yhi: f32, dy: f32, smax: f32, ns: usize) -> Option<KinTab> {
        let ns = ns | 1;
        let (ylo, yhi) = (ylo.min(-dy), yhi.max(dy));
        // the design point on a grid line
        let (i_lo, i_hi) = ((ylo / dy).floor() as i64, (yhi / dy).ceil() as i64);
        let ny = (i_hi - i_lo + 1) as usize;
        let ymin = i_lo as f32 * dy;
        let ds = 2.0 * smax / (ns - 1) as f32;
        let mut u0 = [0.0; 6];
        def.pose(0.0, 0.0, cg, &mut u0)?;
        let h = 1e-4;
        let (mut up, mut um) = (u0, u0);
        let yp = yaw_roll(def.pose(0.0, h, cg, &mut up)?).0;
        let ym = yaw_roll(def.pose(0.0, -h, cg, &mut um)?).0;
        let rpr = if (yp - ym).abs() > 1e-12 { (2.0 * h / (yp - ym)) as f32 } else { 0.0 };
        let mut yaw = vec![f32::NAN; ny * ns];
        let mut roll = vec![f32::NAN; ny * ns];
        let (cy, cs) = ((-i_lo) as usize, ns / 2);
        let mut misses = 0;
        // out from the design point along the rack at y = 0, then along y
        // from each, each solve warm-started from its neighbour's
        let order = |c: usize, n: usize| -> Vec<usize> { (c..n).chain((0..c).rev()).collect() };
        let mut row0: Vec<Option<[f64; 6]>> = vec![None; ns];
        for &j in &order(cs, ns) {
            let start = if j >= cs { if j == cs { Some(u0) } else { row0[j - 1] } } else { row0[j + 1] };
            let mut u = start.unwrap_or(u0);
            let s = -smax + ds * j as f32;
            if def.pose(0.0, s as f64, cg, &mut u).is_some() {
                row0[j] = Some(u);
            }
        }
        for j in 0..ns {
            let s = -smax + ds * j as f32;
            let Some(base) = row0[j] else {
                misses += ny;
                continue;
            };
            for dir in [1i64, -1] {
                let mut u = base;
                let mut i = cy as i64;
                while i >= 0 && (i as usize) < ny {
                    let y = ymin + dy * i as f32;
                    match def.pose(y as f64, s as f64, cg, &mut u) {
                        Some(q) => {
                            let (a, r) = yaw_roll(q);
                            yaw[i as usize * ns + j] = a as f32;
                            roll[i as usize * ns + j] = r as f32;
                        }
                        None => {
                            // past where it closes: the rest of this column
                            // takes the last good point
                            misses += 1;
                            break;
                        }
                    }
                    i += dir;
                }
            }
        }
        // fill holes from the nearest good point in the column, then row
        for v in [&mut yaw, &mut roll] {
            for j in 0..ns {
                for i in 0..ny {
                    if v[i * ns + j].is_nan() {
                        let near = (0..ny).filter(|&k| !v[k * ns + j].is_nan()).min_by_key(|&k| (k as i64 - i as i64).abs());
                        if let Some(k) = near {
                            v[i * ns + j] = v[k * ns + j];
                        }
                    }
                }
            }
            for i in 0..ny {
                for j in 0..ns {
                    if v[i * ns + j].is_nan() {
                        let near = (0..ns).filter(|&k| !v[i * ns + k].is_nan()).min_by_key(|&k| (k as i64 - j as i64).abs());
                        if let Some(k) = near {
                            v[i * ns + j] = v[i * ns + k];
                        }
                    }
                }
            }
        }
        if yaw.iter().any(|v| v.is_nan()) {
            return None;
        }
        Some(KinTab { y0: ymin, dy, ny, s0: -smax, ds, ns, yaw, roll, rpr, misses })
    }

    /// (yaw, roll) at travel `y` and rack `s`, clamped to the grid
    pub fn at(&self, y: f32, s: f32) -> (f32, f32) {
        let fy = ((y - self.y0) / self.dy).clamp(0.0, (self.ny - 1) as f32);
        let fs = ((s - self.s0) / self.ds).clamp(0.0, (self.ns - 1) as f32);
        let (i, j) = ((fy as usize).min(self.ny - 2), (fs as usize).min(self.ns - 2));
        let (ty, ts) = (fy - i as f32, fs - j as f32);
        let g = |v: &[f32]| {
            let a = v[i * self.ns + j] * (1.0 - ts) + v[i * self.ns + j + 1] * ts;
            let b = v[(i + 1) * self.ns + j] * (1.0 - ts) + v[(i + 1) * self.ns + j + 1] * ts;
            a * (1.0 - ty) + b * ty
        };
        (g(&self.yaw), g(&self.roll))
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
            tie: None,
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
            tie: None,
        };
        let t = l.spring_table(p(0.477, 0.5262, -0.018), Bottom::Hub(ball), 0.01, 10).unwrap();
        let (_, m) = comp_at(&t, 0.0);
        assert!((m - 0.748).abs() < 0.01, "{m}");
        let (c, _) = comp_at(&t, 0.1);
        assert!((c - 0.079).abs() < 0.002, "{c}");
    }
}
