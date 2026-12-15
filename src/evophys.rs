//! AC EVO's suspension, diff and brake models, as the client exe runs them
//! (L:/evoview_work/q/SPEC_PHYS.md). Each part reads its own protobuf
//! message, the same fields the game's init copies:
//!
//! - Coilover (CoiloverData): spring + progressive rate + helper spring +
//!   collar, two bump stops, a two-way two-speed damper. Coilover::force is
//!   fn 0x1421f2d20, the damper 0x1421f1a00, a bump stop 0x1421f3280/3130.
//! - Anti-roll bar (ARBData): F = k (z_right - z_left) between the hubs,
//!   fn 0x142201450.
//! - Differential (DifferentialData): fn 0x1420e9540, by type.
//! - Brakes (BrakesData): fn 0x1420d5f00 per wheel.
//!
//! Sign convention: travel `x` and velocity `v` are positive in compression
//! (bump); forces are positive pushing the wheel away from the body.

use crate::proto::fields;

fn f32_at(d: &[u8], a: usize, b: usize, want: u32) -> Option<f32> {
    let mut hit = None;
    fields(d, a, b, |f, v| {
        if f == want {
            hit = Some(v.f32());
        }
    });
    hit
}

fn sub(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, a, b, |f, v| {
        if f == want && hit.is_none() {
            hit = v.range();
        }
    });
    hit
}

/// BumpStopData {1 Range, 2 Reference, 3 Force, 4 Gamma, 5 length, 6 damping}
#[derive(Clone, Copy, Debug, Default)]
pub struct BumpStop {
    /// free travel before the stop touches, m
    pub range: f32,
    /// the travel into the stop at which it pushes `force`
    pub reference: f32,
    pub force: f32,
    pub gamma: f32,
    pub length: f32,
    /// N per m/s while engaged
    pub damping: f32,
}

impl BumpStop {
    fn read(d: &[u8], a: usize, b: usize) -> BumpStop {
        let g = |f| f32_at(d, a, b, f).unwrap_or(0.0);
        BumpStop { range: g(1), reference: g(2), force: g(3), gamma: g(4), length: g(5), damping: g(6) }
    }

    /// force at `depth` metres into the stop (fn 0x1421f3280; 20261209
    /// FUN_142689750): force x (depth / reference)^gamma, the depth held at
    /// the stop's length when that is > 0 (the stop is solid past it: its
    /// force stops growing), gamma as it is (0 = a constant force).
    /// EVOVIEW_STOP_CAP_OLD=1: no length cap, gamma 0 read as 1 (as before)
    fn push(&self, depth: f32) -> f32 {
        if self.force > 0.0 && self.reference > 0.0 {
            if stop_cap_old() {
                return self.force * (depth / self.reference).powf(if self.gamma > 0.0 { self.gamma } else { 1.0 });
            }
            let d = if self.length > 0.0 { self.length.min(depth) } else { depth };
            self.force * (d / self.reference).powf(self.gamma)
        } else {
            0.0
        }
    }
}

/// EVOVIEW_STOP_CAP_OLD=1: bump stops without the 20261209 length cap
pub fn stop_cap_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_STOP_CAP_OLD").is_some())
}

/// DampersData: slow / fast bump and rebound, N per m/s, and the speeds
/// where the fast slope takes over.
#[derive(Clone, Copy, Debug, Default)]
pub struct Damper {
    pub slow_bump: f32,
    pub slow_rebound: f32,
    pub fast_bump: f32,
    pub fast_rebound: f32,
    pub fast_threshold_bump: f32,
    pub fast_threshold_rebound: f32,
    /// A LUT damper (DampersData f13 lut_list, set by the setup's clicks,
    /// carphys::damper_lut): shaft speed (m/s, + bump) -> force, in place
    /// of the two slopes. Leaked once per car load so the coilover stays Copy.
    pub lut: Option<&'static [(f32, f32)]>,
    /// DampersData f14 damper_lut_scale. GUESS: a force multiplier (where the
    /// game applies it is not decoded; 1.3 on the 296 GT3, 1.0 the Mustang)
    pub lut_scale: f32,
    /// The setup screen's damper (rigcar.rs `setup_damp`): on the forced
    /// flat plane the game flags every coilover (20260907
    /// str__Forced_flat_plane_set_at_Y_142230060 -> suspension vt+0x70 ->
    /// coil+0x118 = 1) and its damper (20260907 FUN_1423f6210, 20261209
    /// FUN_142686c40) is then linear, -c v, c = coil+0x120 (Dec +0x11c):
    /// 2 sqrt(k m_s), the spring's slope at the travel on the sprung mass
    /// share (20260907 FUN_1423f7970, 20261209 FUN_142689c60). None: the
    /// data's damper.
    pub setup_c: Option<f32>,
}

impl Damper {
    fn read(d: &[u8], a: usize, b: usize) -> Damper {
        let two = |f: u32| sub(d, a, b, f).map(|(c, e)| (f32_at(d, c, e, 1).unwrap_or(0.0), f32_at(d, c, e, 2).unwrap_or(0.0))).unwrap_or_default();
        let (fast, slow) = (two(1), two(2));
        Damper {
            slow_bump: slow.0,
            slow_rebound: slow.1,
            fast_bump: fast.0,
            fast_rebound: fast.1,
            fast_threshold_bump: f32_at(d, a, b, 3).unwrap_or(0.0),
            fast_threshold_rebound: f32_at(d, a, b, 4).unwrap_or(0.0),
            lut: None,
            lut_scale: f32_at(d, a, b, 14).filter(|s| *s > 0.0).unwrap_or(1.0),
            setup_c: None,
        }
    }

    /// Damping force at shaft speed `v` (positive = bump), opposing the
    /// motion (fn 0x1421f1a00, without the LUT / active-damper paths).
    pub fn force(&self, v: f32) -> f32 {
        if let Some(c) = self.setup_c {
            return -c * v;
        }
        if let Some(l) = self.lut.filter(|l| l.len() >= 2) {
            let x = v.clamp(l[0].0, l[l.len() - 1].0);
            let i = l.partition_point(|p| p.0 < x).clamp(1, l.len() - 1);
            let (a, b) = (l[i - 1], l[i]);
            let t = (x - a.0) / (b.0 - a.0).max(1e-6);
            return (a.1 + (b.1 - a.1) * t) * self.lut_scale;
        }
        if v > 0.0 {
            let t = self.fast_threshold_bump;
            if t < v {
                -self.slow_bump * t - (v - t) * self.fast_bump
            } else {
                -self.slow_bump * v
            }
        } else {
            let t = self.fast_threshold_rebound;
            if t < -v {
                self.slow_rebound * t - (t + v) * self.fast_rebound
            } else {
                -self.slow_rebound * v
            }
        }
    }
}

/// CoiloverData {1 springRate, 2 progressiveSpringRate, 3 bumpStopUp,
/// 4 bumpStopDown, 5 collar_position, 6 damper, 7 helperK, 8 helperRange}
#[derive(Clone, Copy, Debug, Default)]
pub struct Coilover {
    pub k: f32,
    pub k_prog: f32,
    pub collar: f32,
    pub helper_k: f32,
    pub helper_range: f32,
    pub stop_up: BumpStop,
    pub stop_down: BumpStop,
    pub damper: Damper,
}

impl Coilover {
    pub fn read(d: &[u8], a: usize, b: usize) -> Coilover {
        let g = |f| f32_at(d, a, b, f).unwrap_or(0.0);
        let stop = |f| sub(d, a, b, f).map(|(c, e)| BumpStop::read(d, c, e)).unwrap_or_default();
        Coilover {
            k: g(1),
            k_prog: g(2),
            collar: g(5),
            helper_k: g(7),
            helper_range: g(8),
            stop_up: stop(3),
            stop_down: stop(4),
            damper: sub(d, a, b, 6).map(|(c, e)| Damper::read(d, c, e)).unwrap_or_default(),
        }
    }

    /// The stops' solid part at travel `x` (m, + compression): what the
    /// coilover step leaves in coil+0x2e8 (bump) / +0x2ec (droop)
    /// (20261209 FUN_1426892f0; 20260907 FUN_1423f7540 +0x1d8 / +0x1dc):
    /// -1, or past a stop's range the travel beyond range + length - the
    /// depth of the contact the suspension makes when it is > 0.0001
    /// (rigwish::Links::set_stops). In f64 as the game, kept as f32.
    pub fn stop_depths(&self, x: f32) -> (f32, f32) {
        let x = x as f64;
        let (mut up, mut down) = (-1.0f32, -1.0f32);
        let r = self.stop_up.range as f64;
        if r < x {
            up = ((x - r) - self.stop_up.length as f64) as f32;
        }
        // (the loader keeps the droop range negated: coil+0x150 = -range)
        let r = -(self.stop_down.range as f64);
        if x < r {
            down = (-((x - r) + self.stop_down.length as f64)) as f32;
        }
        (up, down)
    }

    /// (spring, damping) force at travel `x` and speed `v` (fn 0x1421f2d20).
    /// The spring part never pulls; the bump stops add to both.
    pub fn force(&self, x: f32, v: f32) -> (f32, f32) {
        let c = x + self.collar;
        let mut spring = if c <= 0.0 {
            (self.helper_range + c) * self.helper_k
        } else {
            (c * self.k_prog + self.k) * c + self.helper_k * self.helper_range
        }
        .max(0.0);
        let mut damp = -self.damper.force(v);
        // bump stop: up (compression) past +range; down (droop) past -range
        let up = self.stop_up.range;
        if up < x {
            let f = self.stop_up.push(x - up);
            let dv = v * self.stop_up.damping;
            if 0.0 < dv + f {
                spring += f;
                damp += dv;
            }
        }
        let down = -self.stop_down.range;
        if x < down {
            let f = -self.stop_down.push(down - x);
            let dv = v * self.stop_down.damping;
            if dv + f < 0.0 {
                spring += f;
                damp += dv;
            }
        }
        (spring, damp)
    }
}

/// ARBData.stiffness: the bar's force on each hub, N (left, right).
pub fn arb_forces(k: f32, z_left: f32, z_right: f32) -> (f32, f32) {
    let dz = z_right - z_left;
    (k * dz, -k * dz)
}

/// EVOVIEW_DIFF_RAMP=0: ignore the setup's ramp-angle diff (the plain
/// power / coast fractions, 0 on the F40 LM: an open diff + preload)
fn ramp_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_DIFF_RAMP").map_or(true, |v| v != "0"))
}

/// EVOVIEW_DIFF_TYPES_OLD=1: DifferentialType 4 (EpicyclicLSD) locks as a
/// Torsen and 5 (TorqueVectoring) as a plain LSD, as evoview first had it
pub fn diff_types_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_DIFF_TYPES_OLD").is_some())
}

/// EVOVIEW_TORSEN_FX=1: the 2WD Torsen reads the tyres' Fx (N) and holds
/// bias x the smaller one whatever the two sides' difference, as evoview
/// first had it (the game: the tyres' feedback torque, N m, capped at the
/// difference)
pub fn torsen_fx() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_TORSEN_FX").is_some())
}

/// DifferentialData.type (enum DifferentialType). The axle diff step
/// FUN_1422e7180 (20261209 FUN_142548dc0, the same cases) switches on it:
/// 0 LSD (ramps / power-coast fractions + preload, thermal and rpm-diff mu
/// curves; FUN_1422e94b0 applies it), 1 spool (both sides = the carrier),
/// 2 Torsen and 3 EpicyclicTorsen alike (the sides' feedback-torque
/// difference, clamped to +- bias x the smaller side), 4 EpicyclicLSD
/// (power / coast fraction + preload with no ramps or curves, applied by
/// FUN_1422e9830 weighted by its own front_share), 5 TorqueVectoring (two
/// clutches to a 1.5x overdriven carrier, their torques written by the
/// left / right lock controllers - FUN_1422e9940). The centre diff step
/// FUN_1422e8720 has cases 0-4 only (a type-5 centre does nothing).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum DiffKind {
    /// clutch-pack LSD: preload + power / coast ramp on the input torque
    #[default]
    Lsd,
    Spool,
    /// torque-bias (Torsen, EpicyclicTorsen): the lighter-loaded side x TBR
    Tbr,
    /// EpicyclicLSD (4): power / coast fraction + preload, no ramps
    EpiLsd,
    /// TorqueVectoring (5): open but for its controller-driven clutches
    Vector,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Diff {
    pub kind: DiffKind,
    pub power: f32,
    pub coast: f32,
    pub preload: f32,
    pub tbr_power: f32,
    pub tbr_coast: f32,
    /// the clutch-pack ramp model (DifferentialData f14..f19, diff+0x18..
    /// +0x2c after the init FUN_1422e1160): power / coast ramp angles
    /// (rad), ramp and friction radii (m), the plates' friction
    /// coefficient and number of faces. Used only once a setup turns it
    /// on (`ramp`, car+0x9d4: FUN_142231810 sets it when the setup's
    /// power and coast ramp angles are both > 0, and writes the setup's
    /// faces and angles over the data's)
    pub ramp: bool,
    pub ramp_power: f32,
    pub ramp_coast: f32,
    pub ramp_r: f32,
    pub fric_r: f32,
    pub fric_mu: f32,
    pub faces: f32,
    /// the plates' heat (FUN_1422e1160 -> diff+0x80, a thermal body):
    /// f5 thermal_capacity J/K (0: 500), f6 surface m^2 (0: 0.3), f7
    /// heat_transfer_coeff (0: 30); `temp` deg C (25 at the drivetrain's
    /// reset FUN_1422e5c10 -> FUN_1423f0270)
    pub therm_cap: f32,
    pub therm_surface: f32,
    pub therm_htc: f32,
    pub temp: f32,
    /// f20 thermal_performance_curve (deg C -> mu factor) and f21
    /// mu_rpm_diff_curve (side-to-side rpm -> mu factor), the paths kept
    /// by `read` until carphys loads them (common_phsx/lsd/*.curve)
    pub mu_temp: Curve16,
    pub mu_rpm: Curve16,
}

/// A small curve that keeps `Diff` Copy: up to 16 points, the game's
/// linear lookup clamped at the ends (FUN_142762960)
#[derive(Clone, Copy, Debug, Default)]
pub struct Curve16 {
    pub n: usize,
    pub p: [(f32, f32); 16],
}

impl Curve16 {
    pub fn from(l: &[(f32, f32)]) -> Curve16 {
        let mut c = Curve16::default();
        for (k, x) in l.iter().take(16).enumerate() {
            c.p[k] = *x;
            c.n = k + 1;
        }
        c
    }

    pub fn at(&self, x: f32) -> f32 {
        let l = &self.p[..self.n];
        match l.len() {
            0 => 0.0,
            _ if x <= l[0].0 => l[0].1,
            _ => {
                for w in l.windows(2) {
                    if x <= w[1].0 {
                        return (w[1].1 - w[0].1) * (x - w[0].0) / (w[1].0 - w[0].0) + w[0].1;
                    }
                }
                l[l.len() - 1].1
            }
        }
    }
}

/// EVOVIEW_DIFF_THERMAL_OFF=1: the ramp LSD's plates keep the data's mu
/// (no thermal or rpm-difference curve), as evoview had it
pub fn diff_thermal_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_DIFF_THERMAL_OFF").map_or(true, |v| v == "0"))
}

impl Diff {
    /// DifferentialData {1 power, 2 coast, 3 preload, 4 type, 11/12 tbr}
    pub fn read(d: &[u8], a: usize, b: usize) -> Diff {
        let g = |f| f32_at(d, a, b, f).unwrap_or(0.0);
        let mut ty = 0u64;
        fields(d, a, b, |f, v| {
            if f == 4 {
                if let crate::proto::Val::Varint(x) = v {
                    ty = x;
                }
            }
        });
        let (power, coast) = (g(1), g(2));
        // the init turns any diff with both ramps >= 1 into a spool
        let kind = if power >= 1.0 && coast >= 1.0 {
            DiffKind::Spool
        } else {
            match ty {
                1 => DiffKind::Spool,
                2 | 3 => DiffKind::Tbr,
                4 => DiffKind::EpiLsd,
                5 => DiffKind::Vector,
                _ => DiffKind::Lsd,
            }
        };
        let rad = std::f32::consts::PI / 180.0;
        Diff {
            kind, power, coast, preload: g(3), tbr_power: g(11), tbr_coast: g(12),
            ramp: false, ramp_power: g(14) * rad, ramp_coast: g(15) * rad, ramp_r: g(16), fric_r: g(17), fric_mu: g(18),
            // (int) of the float, as the init stores it
            faces: g(19).trunc(),
            therm_cap: Some(g(5)).filter(|x| *x != 0.0).unwrap_or(500.0),
            therm_surface: Some(g(6)).filter(|x| *x != 0.0).unwrap_or(0.3),
            therm_htc: Some(g(7)).filter(|x| *x != 0.0).unwrap_or(30.0),
            temp: 25.0,
            mu_temp: Curve16::default(),
            mu_rpm: Curve16::default(),
        }
    }

    /// DifferentialData f20 / f21: the curve paths (empty when unset)
    pub fn curve_paths(d: &[u8], a: usize, b: usize) -> (String, String) {
        let (mut t, mut r) = (String::new(), String::new());
        fields(d, a, b, |f, v| {
            if let (20 | 21, Some((x, y))) = (f, v.range()) {
                let s = String::from_utf8_lossy(&d[x..y]).into_owned();
                if f == 20 { t = s } else { r = s }
            }
        });
        (t, r)
    }

    /// The plates' mu (FUN_1422e7180 case 0, 20261209 FUN_142548dc0): the
    /// data's friction_coefficient (diff+0x28 -> +0x194), x the thermal
    /// curve at the plates' temperature and x the rpm curve at the two
    /// sides' speed difference |dw| x 60 / 2 pi, each only when the car
    /// has it (FUN_142761940 = its point count)
    pub fn mu(&self, dw: f32) -> f32 {
        let mut mu = self.fric_mu;
        if diff_thermal_on() {
            if self.mu_temp.n > 0 {
                mu *= self.mu_temp.at(self.temp);
            }
            if self.mu_rpm.n > 0 {
                mu *= self.mu_rpm.at(dw.abs() / 6.28318 * 60.0);
            }
        }
        mu
    }

    /// The plates' heat after the lock (FUN_1422e7180 case 0, every step,
    /// ramps or not): + |lock x dw| x dt / capacity (FUN_1423f0320), then
    /// convection (FUN_1423f0340) + (min(speed / 80, 1) x htc + 5) x
    /// (ambient - T) x surface x dt / capacity; speed in m/s (the car's,
    /// FUN_142225f00), ambient the session's air (PhysicsEngine+0x3a8)
    pub fn heat(&mut self, lock: f32, dw: f32, speed: f32, ambient: f32, dt: f32) {
        self.temp += (lock * dw).abs() * dt / self.therm_cap;
        let k = (speed / 80.0).clamp(0.0, 1.0) * self.therm_htc + 5.0;
        self.temp += k * (ambient - self.temp) * self.therm_surface * dt / self.therm_cap;
    }

    /// Locking torque the diff can hold between the two sides, N m.
    /// `t_in` = input (driveshaft) torque, + driving; `t_left` / `t_right`
    /// = the tyre-side torques (for a torque-bias diff).
    pub fn lock(&self, t_in: f32, t_left: f32, t_right: f32) -> f32 {
        self.lock_dw(t_in, t_left, t_right, 0.0)
    }

    /// `lock` with the sides' speed difference (rad/s, for the ramp LSD's
    /// rpm-difference mu curve)
    pub fn lock_dw(&self, t_in: f32, t_left: f32, t_right: f32, dw: f32) -> f32 {
        match self.kind {
            DiffKind::Spool => f32::INFINITY,
            // FUN_1422e7180 cases 2 / 3: bias x the smaller side's torque,
            // but never more than the two sides' difference (the game
            // clamps |T_l - T_r| x sign(dw) to +- bias x min)
            DiffKind::Tbr => {
                let b = t_left.abs().min(t_right.abs()) * if t_in > 0.0 { self.tbr_power } else { self.tbr_coast };
                if torsen_fx() { b } else { b.min((t_left - t_right).abs()) }
            }
            DiffKind::EpiLsd if diff_types_old() => {
                t_left.abs().min(t_right.abs()) * if t_in > 0.0 { self.tbr_power } else { self.tbr_coast }
            }
            // case 5: only the left / right lock controllers (DrivetrainData
            // f50 / f51) drive its clutches; no car has them, so it is open
            DiffKind::Vector if !diff_types_old() => 0.0,
            // FUN_1422e6a10 case 0: with the ramp flag the plates' lock is
            // |input| x faces x mu x friction radius / (tan(ramp) x ramp
            // radius), the power ramp driving, the coast ramp otherwise
            DiffKind::Lsd if self.ramp && ramp_on() => {
                let a = if t_in > 0.0 { self.ramp_power } else { self.ramp_coast };
                let den = a.tan() * self.ramp_r;
                let k = if den > 0.0 { self.faces * self.mu(dw) * self.fric_r / den } else { 0.0 };
                t_in.abs() * k + self.preload
            }
            // case 4 (EpicyclicLSD) and case 0 without the ramps
            DiffKind::Lsd | DiffKind::EpiLsd | DiffKind::Vector => {
                (if t_in > 0.0 { self.power * t_in } else { (self.coast * t_in).abs() }) + self.preload
            }
        }
    }

    /// The torque it applies against the side-to-side speed difference
    /// (`dw` = left - right, rad/s): smoothed sign, as the game does.
    pub fn torque(&self, t_in: f32, dw: f32, t_left: f32, t_right: f32) -> f32 {
        let l = self.lock(t_in, t_left, t_right);
        if l.is_infinite() {
            return 0.0;
        }
        -(dw / (dw.abs() + 0.01)) * l
    }
}

/// BrakesData {1 totalTorque, 2 frontBias (%), 3 handBrakeTorque, 6/7
/// front/rear BrakeDiscData[], 12/13 front/rear compound path[]}
#[derive(Clone, Debug)]
pub struct Brakes {
    pub total: f32,
    pub front_bias: f32,
    pub handbrake: f32,
    /// the disc compounds, front and rear (inline f6 / f7, first entry)
    pub discs: [Option<BrakeDisc>; 2],
    /// f12 / f13: a .brakes file each, which replaces the inline compound
    pub disc_paths: [Option<String>; 2],
    /// the setup's brake ducts FL FR RL RR (CarSetup f1 f3 f3[]): each
    /// replaces its disc's coolTransfer (fn 0x1422d2fe0)
    pub ducts: Vec<f32>,
    /// EBB (brake step FUN_1422d3410): f10 ebbMode 0 off / 1 internal
    /// (load split) / 2 controller absolute / 3 controller relative
    pub ebb_mode: u32,
    /// f11 ebbFrontMultiplier (mode 1), f15 ebbMinSpeed km/h
    pub ebb_mult: f32,
    pub ebb_min_kmh: f32,
    /// f16 controllersEbb (else f8 controllerEbb); the electronics' ebb
    /// setting picks one (FUN_1422d3110)
    pub ebb_ctrls: Vec<DynCtrl>,
    pub ebb_ix: usize,
    /// f14 torqueControllerEbb: the total torque's multiplier (modes 2/3)
    pub ebb_torque: Option<DynCtrl>,
    /// f9 steerBrakeController: brake torque vectoring, N m on one rear
    /// wheel (FUN_1422d3410: >= 0 the game's RR, < 0 its RL)
    pub steer_brake: Option<DynCtrl>,
    /// the front share's limits (brake system +0x3f0 / +0x3f4): the brake
    /// step FUN_142535110 clamps every step's bias to them, the EBB's
    /// included; every setup bias write clamps to the same pair. Taken from
    /// the car's setup limits (front_bias min / max %), else 0..1.
    pub bias_lim: (f32, f32),
    /// EVOVIEW_EBB_OLD=1: the EBB as evoview ran it before the brake
    /// cross-check (mode 1's multiplier as the data has it, the bias only
    /// clamped to 0..1)
    pub ebb_old: bool,
    /// BrakesData f1 as read (the brake system's +0x410; the setup's
    /// power scales `total`, not this)
    pub data_total: f32,
}

impl Default for Brakes {
    // the game's own fallbacks (fn 0x1420d4c70): 2000 N m, 70 % front
    fn default() -> Self {
        Brakes { total: 2000.0, front_bias: 0.7, handbrake: 0.0, discs: [None, None], disc_paths: [None, None], ducts: Vec::new(),
                 ebb_mode: 0, ebb_mult: 1.0, ebb_min_kmh: 0.0, ebb_ctrls: Vec::new(), ebb_ix: 0, ebb_torque: None, steer_brake: None,
                 bias_lim: (0.0, 1.0), ebb_old: false, data_total: 2000.0 }
    }
}

/// What the brake path takes each step besides the pedal, wheels in
/// evoview's order FR FL RR RL unless said otherwise.
#[derive(Clone, Copy, Debug, Default)]
pub struct BrakeIn {
    pub pedal: f32,
    /// handbrake input 0..1
    pub hb: f32,
    pub kmh: f32,
    pub air: f32,
    pub dt: f32,
    /// the session's wear rate (0 = none)
    pub wear: f32,
    pub omega: [f32; 4],
    pub wet: [f32; 4],
    /// the EBB's torque multiplier this step
    pub ebb_tm: f32,
    /// ABS multipliers, the game's order FL FR RL RR (None: no ABS)
    pub abs: Option<[f32; 4]>,
    /// the steer-brake controller's torque (+ the game's RR, - its RL)
    pub steer_brake: Option<f32>,
    /// ESP brake commands 0..1, the game's order FL FR RL RR
    pub esp: Option<[f32; 4]>,
    /// EDL: the driven pair (ours) and the torque added to each
    pub edl: Option<([usize; 2], [f32; 2])>,
    /// EVOVIEW_BRAKE_HEAT_SEPT=1: the handbrake summed into the pedal's
    /// torque from the start (old path only)
    pub hb_sept: bool,
}

/// The game's wheel order FL FR RL RR for each of ours FR FL RR RL.
const GAME_OF: [usize; 4] = [1, 0, 3, 2];

/// BrakeDiscData (a .brakes file, or BrakesData f6/f7): one disc + pad.
/// Defaults are the game's record (fn 0x1422d22f0) for a car without one.
#[derive(Clone, Debug)]
pub struct BrakeDisc {
    /// 1 convection W/K per m^2 at rest (the setup's brake duct replaces it)
    pub cool_transfer: f32,
    /// 2 share of the friction power that heats the disc
    pub torque_k: f32,
    /// 3 convection gain per km/h
    pub cool_speed: f32,
    /// 4 extra convection per unit of wetness
    pub rain_cool: f32,
    pub emissivity: f32,
    /// 6 disc area, m^2
    pub surface: f32,
    /// 7 deg C above which wear grows with the cube of the temperature
    pub t_ref_wear: f32,
    /// 8 / 9 heat capacities (J/K) of the surface and of the core
    pub cap: f32,
    pub core_cap: f32,
    /// 10 / 11 surface-core conduction W/(m K) over a thickness m
    pub conductivity: f32,
    pub thickness: f32,
    /// 12 pad friction against disc temperature (deg C -> torque factor)
    pub perf_path: String,
    pub perf: Vec<(f32, f32)>,
    /// 13-16 below this pad thickness (mm) the pad loses grip and area
    pub perf_decrease_mm: f32,
    pub gamma_mm: f32,
    pub mu_reduction_mm: f32,
    pub area_reduction_mm: f32,
    /// 17-20 mm, and mm per unit of wear work
    pub pad_mm: f32,
    pub disc_mm: f32,
    pub disc_rate: f32,
    pub pad_rate: f32,
}

impl Default for BrakeDisc {
    fn default() -> Self {
        BrakeDisc {
            cool_transfer: 0.8, torque_k: 0.6, cool_speed: 0.8, rain_cool: 0.8, emissivity: 0.7, surface: 0.4,
            t_ref_wear: 600.0, cap: 100.0, core_cap: 1600.0, conductivity: 38.0, thickness: 0.02,
            perf_path: String::new(), perf: Vec::new(),
            perf_decrease_mm: 15.0, gamma_mm: 1.5, mu_reduction_mm: 0.01, area_reduction_mm: 0.15,
            pad_mm: 30.0, disc_mm: 30.0, disc_rate: 0.2, pad_rate: 0.2,
        }
    }
}

impl BrakeDisc {
    pub fn read(d: &[u8], a: usize, b: usize) -> BrakeDisc {
        let mut o = BrakeDisc::default();
        // proto3: a field the file lacks is 0 in the game
        let g = |f| f32_at(d, a, b, f).unwrap_or(0.0);
        o.cool_transfer = g(1);
        o.torque_k = g(2);
        o.cool_speed = g(3);
        o.rain_cool = g(4);
        o.emissivity = g(5);
        o.surface = g(6);
        o.t_ref_wear = g(7);
        o.cap = g(8);
        o.core_cap = g(9);
        o.conductivity = g(10);
        o.thickness = g(11);
        fields(d, a, b, |f, v| {
            if f == 12 {
                if let Some((x, y)) = v.range() {
                    o.perf_path = String::from_utf8_lossy(&d[x..y]).into_owned();
                }
            }
        });
        o.perf_decrease_mm = g(13);
        o.gamma_mm = g(14);
        o.mu_reduction_mm = g(15);
        o.area_reduction_mm = g(16);
        o.pad_mm = g(17);
        o.disc_mm = g(18);
        o.disc_rate = g(19);
        o.pad_rate = g(20);
        o
    }

    /// the pad's grip at `t` deg C: the curve, linear between points,
    /// clamped at the ends; no curve (under two points) = 1
    pub fn perf_at(&self, t: f32) -> f32 {
        let c = &self.perf;
        if c.len() < 2 {
            return 1.0;
        }
        if t <= c[0].0 {
            return c[0].1;
        }
        for w in c.windows(2) {
            if t <= w[1].0 {
                let f = (t - w[0].0) / (w[1].0 - w[0].0).max(1e-6);
                return w[0].1 + (w[1].1 - w[0].1) * f;
            }
        }
        c[c.len() - 1].1
    }
}

/// One brake's live state (brake system +0x360 + i*0x18): surface and core
/// temperature deg C, pad and disc thickness mm, and its convection
/// coefficient (+0x8f0: surface x cool transfer, or x the setup's duct).
#[derive(Clone, Copy, Debug)]
pub struct BrakeHeat {
    pub t: f32,
    pub core: f32,
    pub pad: f64,
    pub disc: f64,
    pub conv: f32,
}

impl BrakeHeat {
    pub fn new(d: &BrakeDisc, air: f32, duct: Option<f32>) -> BrakeHeat {
        BrakeHeat { t: air, core: air, pad: d.pad_mm as f64, disc: d.disc_mm as f64, conv: d.surface * duct.unwrap_or(d.cool_transfer) }
    }

    /// The disc's radiated power, W (FUN_1422d2100; the tyre beside it takes
    /// a share, tyretherm brake_transfer).
    pub fn radiation(&self, d: &BrakeDisc, air: f32) -> f32 {
        let (t, a) = ((self.t + 273.15).powi(2), (air + 273.15).powi(2));
        (t * t - a * a) * 5.67e-8 * d.emissivity * d.surface
    }

    /// The pedal's torque factor for a worn pad (fn 0x1422d2ed0): under
    /// perfDecreaseMM the pedal curve bends, x^((perf - pad) gamma + 1).
    pub fn pedal(&self, d: &BrakeDisc, x: f32) -> f32 {
        let x = x.clamp(0.0, 1.0);
        let pd = d.perf_decrease_mm as f64;
        if self.pad < pd {
            x.powf((pd - self.pad) as f32 * d.gamma_mm + 1.0)
        } else {
            x
        }
    }

    /// One step of fn 0x1422d3960 (heat) and 0x1422d3da0 (wear). `torque`
    /// is the brake's torque this step (scaled here by the pad's grip, as
    /// the game does), `omega` the wheel's spin rad/s, `kmh` the car's
    /// speed, `wet` the wheel's wetness, `wear` the session's wear rate
    /// (0 = none). `hb` is the handbrake's torque on this wheel, `None` for
    /// evoview's older form (the handbrake summed into `torque`, faded and
    /// heating with it, wear after the fade). With `Some`, the December
    /// form (FUN_142535de0): the wear (FUN_1425359a0) first, on the pedal
    /// torque as the brake step wrote it (wheel+0x1c40, no handbrake); then
    /// the heat (FUN_142535560) fades that torque in place and heats with
    /// |w| x max(the faded torque, the handbrake's wheel+0x1c48) x k, only
    /// while |w| > 0.2 rad/s. The handbrake itself is never faded.
    pub fn step(&mut self, d: &BrakeDisc, torque: &mut f32, hb: Option<f32>, omega: f32, kmh: f32, air: f32, wet: f32, wear: f32, dt: f32) {
        if hb.is_some() {
            self.wear(d, *torque, omega, wear, dt);
        }
        let pd = d.perf_decrease_mm as f64;
        let mut area = 1.0f32;
        if pd <= self.pad {
            *torque *= d.perf_at(self.t);
        } else if self.pad <= 0.0 {
            *torque = 0.0;
        } else {
            let x = (pd - self.pad) as f32;
            area = (1.0 - x * d.area_reduction_mm).max(0.3);
            *torque *= (d.perf_at(self.t) - x * d.mu_reduction_mm).max(0.1);
        }
        let h = (d.rain_cool * d.surface * wet + self.conv) * (kmh * d.cool_speed + 1.0);
        let mut q = (air - self.t) * h * area;
        let (ta, td) = ((air + 273.15).powi(2), (self.t + 273.15).powi(2));
        q += (ta * ta - td * td) * 5.67e-8 * d.emissivity * d.surface * area;
        match hb {
            None => q += omega.abs() * *torque * d.torque_k,
            Some(h) if omega.abs() > 0.2 => q += omega.abs() * torque.max(h) * d.torque_k,
            Some(_) => {}
        }
        let cond = if d.thickness > 0.0 { (self.core - self.t) * d.conductivity * d.surface / d.thickness * area } else { 0.0 };
        q += cond;
        if d.core_cap > 0.0 {
            self.core -= cond * dt / d.core_cap;
        }
        if d.cap > 0.0 {
            self.t += dt * q / d.cap;
        }
        if hb.is_none() {
            self.wear(d, *torque, omega, wear, dt);
        }
    }

    /// Pad and disc wear (fn 0x1422d3da0 / FUN_1425359a0).
    fn wear(&mut self, d: &BrakeDisc, torque: f32, omega: f32, wear: f32, dt: f32) {
        if wear > 0.0 {
            let r = self.t / d.t_ref_wear.max(1.0);
            let hot = (r * r * r - 1.0).max(0.0) * wear;
            let w = omega.abs() as f64 * (hot + wear) as f64 * dt as f64 * 2.5e-7 * torque as f64;
            if self.disc > 0.0 {
                self.disc -= (d.disc_rate as f64 * w) as f32 as f64;
            }
            if self.pad > 0.0 {
                self.pad -= (d.pad_rate as f64 * w) as f32 as f64;
            }
        }
    }
}

impl Brakes {
    pub fn read(d: &[u8], a: usize, b: usize) -> Brakes {
        let mut out = Brakes::default();
        if let Some(t) = f32_at(d, a, b, 1).filter(|v| *v > 0.0) {
            out.total = t;
        }
        out.data_total = out.total;
        // front bias in %; the Giulia GTAm, Delta Integrale and 190E store a
        // fraction (0.75) - their stock setups carry the % the game uses
        if let Some(p) = f32_at(d, a, b, 2).filter(|v| *v > 0.0) {
            out.front_bias = if p <= 1.0 { p } else { p * 0.01 };
        }
        out.handbrake = f32_at(d, a, b, 3).unwrap_or(0.0);
        let mut single = None;
        fields(d, a, b, |f, v| match (f, v) {
            (10, crate::proto::Val::Varint(m)) => out.ebb_mode = m as u32,
            (11, crate::proto::Val::F32(x)) if x > 0.0 => out.ebb_mult = x,
            (15, crate::proto::Val::F32(x)) => out.ebb_min_kmh = x,
            (8, crate::proto::Val::Bytes(x, y)) => single = Some(DynCtrl::read(d, x, y)),
            (16, crate::proto::Val::Bytes(x, y)) => out.ebb_ctrls.push(DynCtrl::read(d, x, y)),
            (14, crate::proto::Val::Bytes(x, y)) => out.ebb_torque = Some(DynCtrl::read(d, x, y)).filter(|c| !c.is_empty()),
            (9, crate::proto::Val::Bytes(x, y)) => out.steer_brake = Some(DynCtrl::read(d, x, y)).filter(|c| !c.is_empty()),
            _ => {}
        });
        if out.ebb_ctrls.is_empty() {
            out.ebb_ctrls.extend(single.filter(|c| !c.is_empty()));
        }
        for (ax, (fc, fp)) in [(6u32, 12u32), (7, 13)].into_iter().enumerate() {
            if let Some((x, y)) = sub(d, a, b, fc) {
                out.discs[ax] = Some(BrakeDisc::read(d, x, y));
            }
            if let Some((x, y)) = sub(d, a, b, fp) {
                let t = String::from_utf8_lossy(&d[x..y]).into_owned();
                if !t.is_empty() {
                    out.disc_paths[ax] = Some(t);
                }
            }
        }
        out
    }

    /// The EBB's front share and torque multiplier this step, as the brake
    /// step FUN_1422d3410: below ebbMinSpeed the setup's bias; mode 1 the
    /// front axle's load share x ebbFrontMultiplier (above 10 km/h, at
    /// most 1); mode 2 the controller's value; mode 3 the bias + it.
    /// `base` the setup's bias, `fz_front`/`fz_total` the tyre loads.
    /// Mode 1's multiplier is at least 1.1 (the init FUN_1425347a0: max(
    /// ebbFrontMultiplier, 1.1); the NSX-R's 0.9 runs as 1.1), and the
    /// result is clamped to `bias_lim` (FUN_142535110), unless `ebb_old`.
    pub fn ebb(&mut self, base: f32, kmh: f32, fz_front: f32, fz_total: f32, inp: &CtrlInputs) -> (f32, f32) {
        let (mut cv, mut tv) = (None, None);
        if kmh > self.ebb_min_kmh && matches!(self.ebb_mode, 2 | 3) {
            let ix = self.ebb_ix.min(self.ebb_ctrls.len().saturating_sub(1));
            if let Some(c) = self.ebb_ctrls.get_mut(ix) {
                cv = Some(c.step(inp));
            }
            if let Some(c) = self.ebb_torque.as_mut() {
                tv = Some(c.step(inp));
            }
        }
        self.ebb_with(base, kmh, fz_front, fz_total, cv, tv)
    }

    /// `ebb` with the controllers' outputs given (`ctrl` the bias
    /// controller's, `torque` torqueControllerEbb's). The torque controller
    /// replaces the total torque (mode 2) or adds to it (mode 3), for this
    /// step only (FUN_142535110 keeps it in a local): returned as the
    /// multiplier of the data's total. EVOVIEW_EBB_OLD: its value itself
    /// (mode 2) or 1 + it (mode 3). No car in the fleet runs one.
    pub fn ebb_with(&self, base: f32, kmh: f32, fz_front: f32, fz_total: f32, ctrl: Option<f32>, torque: Option<f32>) -> (f32, f32) {
        let mut bias = base;
        let mut tm = 1.0;
        if kmh > self.ebb_min_kmh {
            let mult = if self.ebb_old { self.ebb_mult } else { self.ebb_mult.max(1.1) };
            match self.ebb_mode {
                1 => {
                    bias = if fz_total > 0.0 && kmh > 10.0 { (fz_front / fz_total * mult).min(1.0).max(0.0) } else { base };
                }
                2 | 3 => {
                    if let Some(v) = ctrl {
                        bias = if self.ebb_mode == 2 { v } else { base + v };
                    }
                    if let Some(v) = torque {
                        let d = self.data_total.max(1e-3);
                        tm = match (self.ebb_old, self.ebb_mode) {
                            (true, 2) => v,
                            (true, _) => 1.0 + v,
                            (false, 2) => v / d,
                            (false, _) => (d + v) / d,
                        };
                    }
                }
                _ => {}
            }
        }
        if self.ebb_old {
            (bias.clamp(0.0, 1.0), tm)
        } else {
            (bias.max(self.bias_lim.0).min(self.bias_lim.1), tm)
        }
    }

    /// The four wheels' brake torques this step, N m (ours FR FL RR RL),
    /// with the discs stepped (heat, fade, wear) on the way.
    ///
    /// The game's path (20261209), `old` false:
    ///  1. the brake step FUN_142535110: front = p_f x total x bias, rear =
    ///     max(p_r x total x (1 - bias) - the ERS's rear correction, 0)
    ///     with p = pedal^(e + 1), e = (perfDecreaseMM - pad) x gamma under
    ///     perfDecreaseMM (FUN_142534ad0) - the FRONT LEFT pad's for both
    ///     fronts and the REAR LEFT's for both rears; the steer-brake
    ///     controller added on one rear; the handbrake apart (wheel+0x1c48)
    ///  2. EDL (FUN_1426977d0) adds to its pair
    ///  3. ESP (FUN_142631e30) per wheel through FUN_142534ce0: max(torque,
    ///     x^(e + 1) x total) - total torque x the setup's power, NO axle
    ///     share (the ESP's own commands carry it where it wants one)
    ///  4. the discs (FUN_142535de0): wear on that torque, then the fade
    ///     scales it in place and the disc heats with max(it, handbrake)
    ///  5. the wheel (FUN_142624350, as FUN_1426274f0 reads it): max(the
    ///     handbrake's, ABS multiplier x it) - the ABS cut is applied last
    ///     and on everything, and never reaches the disc's heat or wear.
    ///
    /// `old` (EVOVIEW_BRAKE_PATH_OLD=1): evoview's path before the brake
    /// cross-check: the ABS cut on the pedal's share only, before the
    /// discs (so it cooled them), ESP x the axle's share, each wheel's own
    /// pad for its pedal curve, the handbrake summed.
    pub fn wheel_torques(&self, heat: &mut [Option<(BrakeDisc, BrakeHeat)>; 4], i: &BrakeIn, old: bool) -> [f32; 4] {
        if old {
            return self.wheel_torques_old(heat, i);
        }
        let hb_t = self.torques(0.0, i.hb);
        let tm = i.ebb_tm.max(0.0);
        // the pedal curve's exponent of a wheel's pad (0 without a disc
        // model: the game's flag +0x400 is set for the player's car)
        let ex = |heat: &[Option<(BrakeDisc, BrakeHeat)>; 4], k: usize| -> f32 {
            match heat[k].as_ref() {
                Some((d, h)) => {
                    let x = d.perf_decrease_mm as f64 - h.pad;
                    if x <= 0.0 { 0.0 } else { x as f32 * d.gamma_mm }
                }
                None => 0.0,
            }
        };
        let p = i.pedal;
        let (pf, pr) = if heat.iter().any(|h| h.is_some()) {
            (p.powf(ex(heat, 1) + 1.0), p.powf(ex(heat, 3) + 1.0))
        } else {
            (p, p)
        };
        let f = pf * self.total * tm * self.front_bias;
        let r = (pr * self.total * tm * (1.0 - self.front_bias)).max(0.0);
        let mut t = [f, f, r, r];
        if let Some(v) = i.steer_brake {
            if v >= 0.0 {
                t[2] += v;
            } else {
                t[3] -= v;
            }
        }
        if let Some((pair, add)) = i.edl {
            t[pair[0]] += add[0];
            t[pair[1]] += add[1];
        }
        if let Some(cmd) = i.esp {
            for k in 0..4 {
                let x = cmd[GAME_OF[k]].min(1.0).max(0.0);
                let e = if heat[k].is_some() { ex(heat, k) } else { 0.0 };
                t[k] = t[k].max(x.powf(e + 1.0) * self.total);
            }
        }
        for k in 0..4 {
            if let Some((d, h)) = heat[k].as_mut() {
                h.step(d, &mut t[k], Some(hb_t[k]), i.omega[k], i.kmh, i.air, i.wet[k], i.wear, i.dt);
            }
        }
        let m = i.abs.unwrap_or([1.0; 4]);
        [0, 1, 2, 3].map(|k| hb_t[k].max(m[GAME_OF[k]] * t[k]))
    }

    fn wheel_torques_old(&self, heat: &mut [Option<(BrakeDisc, BrakeHeat)>; 4], i: &BrakeIn) -> [f32; 4] {
        let brake_in = i.pedal;
        let hb_apart = !i.hb_sept;
        let hb_t = if hb_apart { self.torques(0.0, i.hb) } else { [0.0; 4] };
        let mut brakes = self.torques(brake_in, if hb_apart { 0.0 } else { i.hb });
        if i.ebb_tm != 1.0 {
            for t in brakes.iter_mut() {
                *t *= i.ebb_tm.max(0.0);
            }
        }
        if let Some(m) = i.abs {
            let pedal = self.torques(brake_in, 0.0);
            for (k, gi) in [(0usize, 1usize), (1, 0), (2, 3), (3, 2)] {
                brakes[k] -= pedal[k] * (1.0 - m[gi]);
            }
        }
        if let Some(v) = i.steer_brake {
            if v >= 0.0 {
                brakes[2] += v;
            } else {
                brakes[3] -= v;
            }
        }
        if let Some(cmd) = i.esp {
            let full = self.torques(1.0, 0.0);
            for (k, gi) in [(0usize, 1usize), (1, 0), (2, 3), (3, 2)] {
                let x = cmd[gi].clamp(0.0, 1.0);
                if x > 0.0 {
                    brakes[k] = brakes[k].max(full[k] * x);
                }
            }
        }
        if let Some((pair, add)) = i.edl {
            brakes[pair[0]] += add[0];
            brakes[pair[1]] += add[1];
        }
        for k in 0..4 {
            if let Some((d, h)) = heat[k].as_mut() {
                if brake_in > 0.0 && h.pad < d.perf_decrease_mm as f64 {
                    let ped = self.torques(brake_in, 0.0)[k];
                    brakes[k] -= ped * (1.0 - h.pedal(d, brake_in) / brake_in);
                }
                h.step(d, &mut brakes[k], hb_apart.then_some(hb_t[k]), i.omega[k], i.kmh, i.air, i.wet[k], i.wear, i.dt);
            }
        }
        for k in 0..4 {
            brakes[k] += hb_t[k];
        }
        brakes
    }

    /// Brake torque on each wheel FL FR RL RR, N m. Each wheel gets the
    /// whole total x its axle's share (not half of it), as fn 0x1420d5f00.
    pub fn torques(&self, pedal: f32, handbrake: f32) -> [f32; 4] {
        let p = pedal.clamp(0.0, 1.0);
        let f = p * self.total * self.front_bias;
        let r = (p * self.total * (1.0 - self.front_bias)).max(0.0) + handbrake.clamp(0.0, 1.0) * self.handbrake;
        [f, f, r, r]
    }
}

/// ABS as the game runs it (ABS_V2: ctor 0x142194f00, step 0x142195300,
/// wheel test 0x142194e60). CarData f7 ElectronicsData f2 ABSData {1
/// settings[] {1 minSlipRatio, 2 maxSlipRatio, 3 refSlipAngle deg, 4
/// cutLevel, 5 maxTorqueVariation}, 2 frequency Hz, 3 channels 1/2/4, 4
/// minSpeedKmh}. Level 0 is "off" (min slip <= 0); the setup's
/// ElectronicsSettings f3 picks the level (default 1).
#[derive(Clone, Debug, Default)]
pub struct Abs {
    pub levels: Vec<[f32; 5]>,
    pub frequency: f32,
    pub channels: i32,
    pub min_speed: f32,
    pub level: usize,
    timer: f32,
    /// per wheel brake multiplier, FL FR RL RR
    pub mult: [f32; 4],
    pub active: bool,
    /// EVOVIEW_ABS_OLD=1: the update as evoview ran it before the brake
    /// cross-check (all four reset, then the partner limit on this
    /// update's values; active on any wheel)
    pub old: bool,
}

impl Abs {
    pub fn read(d: &[u8], a: usize, b: usize) -> Abs {
        let mut out = Abs { frequency: 50.0, channels: 4, mult: [1.0; 4], level: 1, ..Default::default() };
        fields(d, a, b, |f, v| match f {
            1 => {
                if let Some((x, y)) = v.range() {
                    let g = |n| f32_at(d, x, y, n).unwrap_or(0.0);
                    out.levels.push([g(1), g(2), g(3).to_radians(), g(4), g(5)]);
                }
            }
            2 => out.frequency = v.f32(),
            3 => out.channels = v.f32() as i32,
            4 => out.min_speed = v.f32() / 3.6,
            _ => {}
        });
        out
    }

    /// One update. `sr` / `alpha` per wheel FL FR RL RR (braking slip < 0),
    /// `speed` m/s, `pedal` 0..1. Holds its multipliers between updates.
    pub fn step(&mut self, dt: f32, speed: f32, pedal: f32, sr: [f32; 4], alpha: [f32; 4]) {
        self.timer += dt;
        if self.frequency > 0.0 && self.timer < 1.0 / self.frequency {
            return;
        }
        self.timer = 0.0;
        let lv = self.levels.get(self.level.min(self.levels.len().saturating_sub(1))).copied();
        let on = matches!(lv, Some(l) if l[0] > 0.0) && speed > self.min_speed && pedal >= 0.01;
        if !self.old && self.channels == 4 {
            // FUN_142630790 (channels 4): each wheel in turn FL FR RL RR, 1
            // or the cut, then held to within maxTorqueVariation of its
            // axle partner as the partner stands NOW - for FL and RL that
            // is the partner's value from the last update. The test
            // (FUN_1426302f0) in doubles: sr < -(t (min - max) + max), t =
            // clamp(|alpha| / refSlipAngle) (a NaN t - 0 / 0 - never
            // trips). Active: FL or RL under 0.95 with the pedal down.
            let Some(l) = lv.filter(|_| on) else {
                self.mult = [1.0; 4];
                self.active = false;
                return;
            };
            let trig = |k: usize| {
                if sr[k] > 0.0 {
                    return false;
                }
                let q = alpha[k].abs() as f64 / l[2] as f64;
                let t = if q.is_nan() { q } else { q.max(0.0).min(1.0) };
                (sr[k] as f64) < -(t * (l[0] as f64 - l[1] as f64) + l[1] as f64)
            };
            for k in 0..4 {
                if !trig(k) {
                    self.mult[k] = 1.0;
                    continue;
                }
                self.mult[k] = l[3];
                let o = k ^ 1;
                let (mk, mo) = (self.mult[k] as f64, self.mult[o] as f64);
                if (((mk - mo) / mo) as f32) < -l[4] {
                    self.mult[k] = ((1.0 - l[4] as f64) * mo) as f32;
                }
            }
            self.active = (self.mult[0] < 0.95 || self.mult[2] < 0.95) && pedal > 0.0;
            return;
        }
        self.mult = [1.0; 4];
        self.active = false;
        let Some(l) = lv.filter(|_| on) else { return };
        // the slip it allows: max straight on, min at the reference angle
        let trig = |k: usize| {
            let t = if l[2] > 0.0 { (alpha[k].abs() / l[2]).clamp(0.0, 1.0) } else { 0.0 };
            sr[k] < -(t * (l[0] - l[1]) + l[1])
        };
        let cut = l[3];
        match self.channels {
            1 => {
                let f = if trig(0) || trig(1) { cut } else { 1.0 };
                let r = if trig(2) || trig(3) { cut } else { 1.0 };
                self.mult = [f.min(r); 4];
            }
            2 => {
                let f = if trig(0) || trig(1) { cut } else { 1.0 };
                let r = if trig(2) || trig(3) { cut } else { 1.0 };
                self.mult = [f, f, r, r];
            }
            _ => {
                for k in 0..4 {
                    if trig(k) {
                        self.mult[k] = cut;
                    }
                }
                // a wheel may not drop more than maxTorqueVariation below
                // its axle partner
                for k in 0..4 {
                    let o = k ^ 1;
                    if self.mult[k] < 1.0 && (self.mult[k] - self.mult[o]) / self.mult[o] < -l[4] {
                        self.mult[k] = (1.0 - l[4]) * self.mult[o];
                    }
                }
            }
        }
        self.active = self.mult.iter().any(|m| *m < 0.95);
    }
}

/// Traction control as the game runs it (Sept build: init 0x142381590,
/// level 0x1423818a0, TC2 level 0x142381a40, TC2 cut 0x142381930, step
/// 0x142381b30 from the car step 0x142236d40; Dec build: init 0x142633100,
/// level 0x142633410, TC2 level 0x1426335b0, TC2 cut 0x1426334a0, step
/// 0x1426336a0 from the car step 0x14247a350, object at car+0x1a68).
/// CarData f7 ElectronicsData f1 TCData {1 hasTC2, 2 frequencyHz, 3
/// minSpeedKmh, 4 gearChangeTime, 5 minCutLevel, 6 maxCutLevel, 7
/// settings[] {1 minSlipRatio, 2 maxSlipRatio, 3 refSlipAngleDeg, 4
/// engineCutLevel, 5 angularACCgain, 6 oversteerGain, 7
/// slipAngleActivationDeg}}. The setup's tc1 picks the level (default 1;
/// level 0 is off); on a hasTC2 car the setup's tc2 sets the cut level
/// instead of the level's own: min + (max - min) x tc2 / levels.
/// gearChangeTime is copied into the object (tc+0x2c) and read by nothing
/// in either build. Out: a throttle multiplier, 1 - (x^2 (c + 1) - c), x =
/// slip / allowed slip (max straight on, min at the reference angle), c the
/// cut level; past the activation angle c = clamp(c - oversteerGain x
/// oversteer - clamp(angularACCgain x |yaw accel|), 0, 1).
#[derive(Clone, Debug, Default)]
pub struct Tc {
    pub levels: Vec<[f32; 7]>,
    pub frequency: f32,
    pub min_speed: f32,
    pub level: usize,
    /// f1 hasTC2, f5 minCutLevel, f6 maxCutLevel, f4 gearChangeTime (s;
    /// unused by the game)
    pub has_tc2: bool,
    pub min_cut: f32,
    pub max_cut: f32,
    pub gear_change_time: f32,
    /// the setup's tc2 (the cut index on a hasTC2 car)
    pub tc2: usize,
    timer: f32,
    pub mult: f32,
    /// the step's own state (tc+0 active, tc+0x64 the stored multiplier)
    active: bool,
    stored: f32,
}

/// EVOVIEW_TC_FLOOR_OLD=1: evoview's TC as before - off under max(minSpeed,
/// 1.5 m/s), and between its 1 / frequencyHz evaluations the last
/// multiplier held whatever it was. The game (default): only minSpeedKmh,
/// and between evaluations the multiplier is 1 unless the last one cut
/// (<= 0.98), see `Tc::step`.
pub fn tc_floor_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TC_FLOOR_OLD").is_ok_and(|v| v != "0"))
}

impl Tc {
    pub fn read(d: &[u8], a: usize, b: usize) -> Tc {
        let mut out = Tc { frequency: 50.0, mult: 1.0, stored: 1.0, level: 1, ..Default::default() };
        fields(d, a, b, |f, v| match f {
            7 => {
                if let Some((x, y)) = v.range() {
                    let g = |n| f32_at(d, x, y, n).unwrap_or(0.0);
                    // the init (FUN_142633100) turns the two angles to radians
                    // with its own 0.017453 (DAT_143481000), a hair under
                    // pi / 180: a slip angle right at the activation angle
                    // is past it. EVOVIEW_TC_DEG_OLD=1: pi / 180
                    let rad = |d: f32| if crate::envc::var_os("EVOVIEW_TC_DEG_OLD").is_some() { d.to_radians() } else { d * 0.017453 };
                    out.levels.push([g(1), g(2), rad(g(3)), g(4), g(5), g(6), rad(g(7))]);
                }
            }
            1 => out.has_tc2 = v.f32() != 0.0,
            2 => out.frequency = v.f32(),
            3 => out.min_speed = v.f32() / 3.6,
            4 => out.gear_change_time = v.f32(),
            5 => out.min_cut = v.f32(),
            6 => out.max_cut = v.f32(),
            _ => {}
        });
        out
    }

    /// The cut level in force: on a hasTC2 car the tc2 knob's (fn
    /// 0x142381930 / Dec 0x1426334a0: min + (max - min) x tc2 / levels, an
    /// index past the last level ignored, keeping the last valid one: here
    /// the level's own), else the level's engineCutLevel.
    /// EVOVIEW_TC_NO_TC2=1: always the level's own (the old behaviour).
    pub fn cut_level(&self, l: &[f32; 7]) -> f32 {
        let n = self.levels.len();
        if self.has_tc2 && self.tc2 < n && crate::envc::var_os("EVOVIEW_TC_NO_TC2").is_none() {
            self.min_cut + (self.max_cut - self.min_cut) * self.tc2 as f32 / n as f32
        } else {
            l[3]
        }
    }

    /// `sr` the driven wheels' worst slip ratio, `alpha` their largest slip
    /// angle (rad), `throttle` 0..1, `oversteer` |a_RL + a_RR| - |a_FL +
    /// a_FR| (rad), `yaw_acc` |yaw acceleration| (rad/s^2), as the car step
    /// passes them. EVOVIEW_TC_NO_OVERSTEER=1: the cut level stays the
    /// level's past the activation angle too (the old behaviour).
    pub fn step(&mut self, dt: f32, speed: f32, sr: f32, alpha: f32, throttle: f32, oversteer: f32, yaw_acc: f32) -> f32 {
        if self.level == 0 {
            self.mult = 1.0;
            return 1.0;
        }
        let Some(l) = self.levels.get(self.level.min(self.levels.len().saturating_sub(1))).copied() else { return 1.0 };
        if tc_floor_old() {
            // a slip ratio means nothing at a standstill; with no minSpeedKmh in
            // its data (the 296 GT3) the cut sat at 0 % and a stopped car could
            // never pull away again
            if l[0] <= 0.0 || speed < self.min_speed.max(1.5) {
                self.mult = 1.0;
                return 1.0;
            }
            self.timer += dt;
            if self.frequency > 0.0 && self.timer < 1.0 / self.frequency {
                return self.mult;
            }
        } else {
            // The game's step (20261209 FUN_1426336a0, 20260907
            // FUN_142381b30) writes the engine's gas multiplier
            // (engine+0x438 = car+0xfb8), which the engine step
            // FUN_14262e920 resets to 1 after every use. Under minSpeedKmh
            // (no other floor) it resets its timer and goes inactive,
            // writing nothing: 1. Between its 1 / frequencyHz evaluations it
            // writes its stored multiplier only while active (the last one
            // <= 0.98): else 1. An evaluation with level data minSlip <= 0
            // writes nothing.
            if speed < self.min_speed {
                self.timer = 0.0;
                self.active = false;
                self.mult = 1.0;
                return 1.0;
            }
            self.timer += dt;
            if self.frequency > 0.0 && self.timer < 1.0 / self.frequency {
                self.mult = if self.active { self.stored } else { 1.0 };
                return self.mult;
            }
            self.timer = 0.0;
            if l[0] <= 0.0 {
                self.active = false;
                self.mult = 1.0;
                return 1.0;
            }
        }
        self.timer = 0.0;
        let t = if l[2] > 0.0 { (alpha.abs() / l[2]).clamp(0.0, 1.0) } else { 0.0 };
        let mut c = self.cut_level(&l);
        if alpha > l[6] && crate::envc::var_os("EVOVIEW_TC_NO_OVERSTEER").is_none() {
            c = (c - l[5] * oversteer - (l[4] * yaw_acc).clamp(0.0, 1.0)).clamp(0.0, 1.0);
        }
        let mut m = 1.0;
        if throttle > 0.1 {
            let x = sr / (t * (l[0] - l[1]) + l[1]);
            m = (1.0 - (x * x * (c + 1.0) - c)).clamp(0.0, 1.0);
        }
        self.mult = m;
        self.stored = m;
        self.active = m <= 0.98;
        m
    }
}

/// ESP as the game runs it, the player's car only (step FUN_142380300,
/// init FUN_14237fe90, level FUN_142380240, wheel lever FUN_14237faa0).
/// CarData f7 ElectronicsData f4 ESPData {1 frequencyHz, 2 minSpeedKmh, 3
/// settings[] ESPSettingsData}; the setup's ElectronicsSettings f6 esc picks
/// the level (default 0; a level with gain 0 is off). Wheels here in the
/// game's order FL FR RL RR; yaw and steer positive turning right.
///
/// Every 1 / frequency s: target yaw = steer (normalised) x lerp(steer_gain
/// -> min_steer_gain by speed / steer_gain_max_speed); err = target - yaw;
/// intensity = clamp(|err| gain). Past the dead zone it brakes the inner
/// rear (x oversteer_gain, only while the rears' slip sum < max_slip_ratio)
/// or the outer front (x understeer_gain), each / its yaw lever arm (m);
/// a rear correction past brake_perc_activation also brakes the rest at
/// brake_perc of the axle's share. The command eases in at filter_gain
/// ((1 - f) 1.3333 / 0.003 per s, x 0.003 a step) and goes to the brakes as
/// a pedal (max with the driver's).
#[derive(Clone, Debug, Default)]
pub struct Esp {
    /// gain, steer_gain, steer_gain_max_speed, min_steer_gain,
    /// oversteer_gain, understeer_gain, max_slip_ratio, dead_zone, filter
    /// rate, brake_perc, brake_perc_activation
    pub levels: Vec<[f32; 11]>,
    pub period: f32,
    pub min_kmh: f32,
    pub level: usize,
    timer: f32,
    raw: [f32; 4],
    /// the brake commands 0..1 being applied, FL FR RL RR
    pub out: [f32; 4],
}

impl Esp {
    pub fn read(d: &[u8], a: usize, b: usize) -> Esp {
        let mut out = Esp::default();
        fields(d, a, b, |f, v| match f {
            1 => {
                let hz = v.f32();
                out.period = if hz > 0.0 { 1.0 / hz } else { 0.0 };
            }
            2 => out.min_kmh = v.f32(),
            3 => {
                if let Some((x, y)) = v.range() {
                    let g = |n| f32_at(d, x, y, n).unwrap_or(0.0);
                    out.levels.push([g(1), g(2), g(13), g(12), g(3), g(4), g(5), g(6), (1.0 - g(8)) * 1.3333334 / 0.003, g(10), g(11)]);
                }
            }
            _ => {}
        });
        out
    }

    /// One physics step: `kmh` speed, `steer` -1..1 and `yaw` rad/s (both +
    /// turning right), `rear_slip` the rear wheels' slip ratios summed,
    /// `arm` each wheel's yaw lever (m, 0 = braking it would not help),
    /// `bias` the front brake share. Returns the brake commands.
    pub fn step(&mut self, dt: f32, kmh: f32, steer: f32, yaw: f32, rear_slip: f32, arm: [f32; 4], bias: f32) -> [f32; 4] {
        let Some(l) = self.levels.get(self.level).copied() else { return [0.0; 4] };
        self.timer += dt;
        if self.timer < self.period {
            return self.out;
        }
        self.timer = 0.0;
        self.raw = [0.0; 4];
        let c1 = |x: f32| x.min(1.0).max(0.0);
        if l[0] > 0.0 && kmh > self.min_kmh {
            let t = if l[2] > 0.0 { (kmh / l[2]).clamp(0.0, 1.0) } else { 1.0 };
            let target = (t * (l[3] - l[1]) + l[1]) * steer;
            let err = target - yaw;
            let f = c1(err.abs() * l[0]);
            let (dz, max_slip) = (l[7], l[6]);
            let mut set = |raw: &mut [f32; 4], i: usize, amount: f32| {
                if arm[i] > 0.0 {
                    raw[i] = amount / arm[i];
                }
            };
            let mut iv = -1i32;
            let mut done = false;
            if yaw <= 0.0 {
                if err < -dz && rear_slip < max_slip {
                    iv = 2;
                    set(&mut self.raw, 2, f * l[4]);
                }
                if dz < err {
                    set(&mut self.raw, 1, f * l[5]);
                    done = true;
                }
            } else {
                if dz < err && rear_slip < max_slip {
                    iv = 3;
                    set(&mut self.raw, 3, f * l[4]);
                }
                if err < -dz {
                    set(&mut self.raw, 0, f * l[5]);
                    done = true;
                }
            }
            if !done && iv >= 2 && err.abs() > l[10] {
                let v = self.raw[iv as usize];
                let base = if v <= 0.0 { c1(f) } else { c1(v) };
                self.raw[0] = base * l[9] * bias;
                self.raw[1] = base * l[9] * bias;
                for i in [2usize, 3] {
                    if v <= 0.0 {
                        self.raw[i] = c1(f) * l[9] * (1.0 - bias);
                    } else if iv as usize != i {
                        self.raw[i] = c1(v) * l[9] * (1.0 - bias);
                    }
                }
            }
        }
        let k = (l[8] * 0.003).clamp(0.0, 1.0);
        for i in 0..4 {
            self.out[i] += k * (self.raw[i] - self.out[i]);
        }
        self.out
    }
}

/// EDL as the game runs it (init 0x142405b10, step 0x142405de0, called
/// from the car step above minspeed km/h). CarData f7 ElectronicsData f3
/// EDLData {1 active, 2 braketorquepower, 3 braketorquecoast, 4
/// deadzonecoast, 5 deadzonepower, 6 maxspinpower, 7 maxspincoast, 8
/// minspeed}. On the driven pair (rears, fronts on a front-driven car):
/// r = max|w| / min|w| - 1; the faster wheel gets
/// clamp((r - deadzone) / (maxspin - deadzone)) x braketorque added to its
/// brake (power side while the engine drives, coast side otherwise).
#[derive(Clone, Copy, Debug, Default)]
pub struct Edl {
    pub torque: [f32; 2],
    pub dead: [f32; 2],
    pub gain: [f32; 2],
    pub min_kmh: f32,
}

impl Edl {
    pub fn read(d: &[u8], a: usize, b: usize) -> Option<Edl> {
        let mut active = false;
        let mut v = [0.0f32; 9];
        fields(d, a, b, |f, x| match f {
            1 => active = x.f32() != 0.0,
            2..=8 => v[f as usize] = x.f32(),
            _ => {}
        });
        let g = |max: f32, dz: f32| if max > dz { 1.0 / (max - dz) } else { 0.0 };
        active.then(|| Edl { torque: [v[2], v[3]], dead: [v[5], v[4]], gain: [g(v[6], v[5]), g(v[7], v[4])], min_kmh: v[8] })
    }

    /// `w` the driven pair's wheel speeds; `power` the engine drives. The
    /// brake torque to add to each of the pair.
    pub fn step(&self, kmh: f32, w: [f32; 2], power: bool) -> [f32; 2] {
        let (a, b) = (w[0].abs(), w[1].abs());
        if kmh <= self.min_kmh || a == 0.0 || b == 0.0 {
            return [0.0; 2];
        }
        let i = if power { 0 } else { 1 };
        let r = a.max(b) / a.min(b) - 1.0;
        let x = ((r - self.dead[i]) * self.gain[i]).clamp(0.0, 1.0) * self.torque[i];
        if a <= b { [0.0, x] } else { [x, 0.0] }
    }
}

/// The game's launch control (EngineData f19 StartECUAssistData; the
/// object at car+0x1940, Sept car+0x1938). Init FUN_14269e8d0 (Sept
/// FUN_14240cf10), step FUN_14269ea90 (Sept FUN_14240d090), called every
/// step from the car step ahead of the drivetrain and TC; state getter
/// FUN_14269e8c0. Present when slip_ratio_target or gain > 0 - nothing in
/// the setup or the assists switches it: it is armed by the pedals.
///  - IDLE -> HOLD_RPM: in 1st or 2nd, the pit limiter not acting, throttle
///    > 0.1, brake > 0.3, under 1 km/h, |steer| < 0.2 of lock. For at least
///    50 steps it holds the clutch open and cuts the engine (the engine's
///    cut counter, engine+0x374) whenever the revs reach rpm_limiter.
///  - HOLD_RPM -> LAUNCH once the 50 steps are up: brake < 0.3, throttle >
///    0.9, |steer| < 0.2. Back to IDLE instead on throttle < 0.6, |steer| >
///    0.3 or out of 1st / 2nd.
///  - LAUNCH, at least 100 steps, until the pit limiter, speed >
///    speedRangeKHM, |steer| > 0.3, brake > 0.35 or throttle < 0.6. TC is
///    skipped while it runs (its gas multiplier, engine+0x438, is the
///    launch control's), so is the driveline torsion, and the auto-clutch
///    leaves the clutch alone. The target is the speed rpm_limiter gives in
///    this gear at 0.95 of the tyre's radius:
///    - use_clutch off: gas x= clamp(clamp01(1 - (rpm - minimum) /
///      rpmRange) x gain + throttle), the rpm_limiter cut; IDLE at 0.9 of
///      the target.
///    - use_clutch on: below 0.75 of the target the clutch is an integrator
///      (from 0.2) of the driven wheels' mean slip ratio error against
///      slip_ratio_target, rate clutch_gain x 2 pi / max(1, ratio x the
///      engine's full-throttle torque at its revs (engine+0x290, not cut)
///      / its peak (+0x444)); the ERS deploys clamp01((rpm_limiter - rpm) /
///      rpm_limiter x ers_gain); the rpm_limiter cut below 0.7 of the
///      target. From 0.75 on (latched) the clutch is the driver's and the
///      gas multiplier clamp01(throttle + clamp(err x gas_gain, -1, 0)).
/// Defaults (car ctor 0x142449d8b): rpmRange 1500, speedRangeKHM 40,
/// rpm_limiter 5000, clutch_gain 4, ers_gain 2, gas_gain 2.5 - each taken
/// from the data only when > 0. The cut lasts max(1, 1000 / limiter_cycles
/// / 3) steps (5 when limiter_cycles is 0). The Sept build had no ERS term,
/// gas_gain in the ers_gain slot, its clutch integrator the other way up
/// (- err) and a stop condition that also left on a gear outside 1st / 2nd.
#[derive(Clone, Debug, Default)]
pub struct LaunchCtl {
    pub gain: f32,
    pub use_clutch: bool,
    pub rpm_range: f32,
    pub speed_kmh: f32,
    pub rpm: f32,
    pub slip_target: f32,
    pub clutch_gain: f32,
    pub ers_gain: f32,
    pub gas_gain: f32,
    /// the engine cut per hit, steps
    pub cut_steps: i32,
    /// EngineData f5 minimum, as the data has it
    pub minimum: f32,
    /// 0 IDLE, 1 HOLD_RPM, 2 LAUNCH
    pub state: u8,
    timer: i32,
    latched: bool,
    integ: f32,
}

/// What the launch control reads each step.
#[derive(Clone, Copy, Debug, Default)]
pub struct LcIn {
    /// evoview's gear (-1 R, 0 N, 1 first...)
    pub gear: i32,
    pub pit_limiter: bool,
    pub throttle: f32,
    pub brake: f32,
    /// steer / lock, -1..1
    pub steer: f32,
    pub kmh: f32,
    pub rpm: f32,
    /// the drivetrain's total ratio (gear x final)
    pub ratio: f32,
    /// the rear tyre's radius, m
    pub radius: f32,
    /// the driven wheels' mean slip ratio (0 with none)
    pub slip: f32,
    /// the engine's full-throttle torque at its revs and its peak, N m
    pub torque: f32,
    pub peak_torque: f32,
    pub has_ers: bool,
    pub dt: f32,
}

/// What it writes this step (None: leaves alone).
#[derive(Clone, Copy, Debug, Default)]
pub struct LcOut {
    /// cut the engine for cut_steps steps
    pub cut: bool,
    /// the clutch (1 engaged)
    pub clutch: Option<f32>,
    /// the engine's gas multiplier (in place of TC's)
    pub gas: Option<f32>,
    /// the ERS deploy fraction
    pub ers: Option<f32>,
}

impl LaunchCtl {
    /// `a..b` the StartECUAssistData message, `minimum` EngineData f5.
    pub fn read(d: &[u8], a: usize, b: usize, minimum: f32) -> Option<LaunchCtl> {
        let mut v = [0.0f32; 11];
        let mut cycles = 0i64;
        fields(d, a, b, |f, x| match f {
            5 => cycles = x.f32() as i64,
            1..=10 => v[f as usize] = x.f32(),
            _ => {}
        });
        let pos = |x: f32, def: f32| if x > 0.0 { x } else { def };
        let cut_steps = if cycles > 0 { ((1000 / cycles) / 3).max(1) as i32 } else { 5 };
        (v[6] > 0.0 || v[2] > 0.0).then(|| LaunchCtl {
            gain: v[2],
            use_clutch: v[7] != 0.0,
            rpm_range: pos(v[1], 1500.0),
            speed_kmh: pos(v[3], 40.0),
            rpm: pos(v[4], 5000.0),
            slip_target: v[6],
            clutch_gain: pos(v[8], 4.0),
            ers_gain: pos(v[10], 2.0),
            gas_gain: pos(v[9], 2.5),
            cut_steps,
            minimum,
            ..Default::default()
        })
    }

    pub fn step(&mut self, i: &LcIn) -> LcOut {
        let mut o = LcOut::default();
        let x = i.steer.abs();
        let gear_ok = (i.gear == 1 || i.gear == 2) && !i.pit_limiter;
        let arm = gear_ok && i.throttle > 0.1 && i.kmh < 1.0 && i.brake > 0.3 && x < 0.2;
        let go = gear_ok && i.brake < 0.3 && i.throttle > 0.9 && x < 0.2;
        let cancel = !gear_ok || x > 0.3 || i.throttle < 0.6;
        let stop = i.pit_limiter || i.kmh > self.speed_kmh || x > 0.3 || i.brake > 0.35 || i.throttle < 0.6;
        let log = |s: &str| if crate::envc::var_os("EVOVIEW_LC_QUIET").is_none() { println!("Launch control: switched to {s}") };
        match self.state {
            0 if arm => {
                self.state = 1;
                self.integ = 0.0;
                self.timer = 50;
                self.latched = false;
                log("HOLD_RPM");
            }
            1 if self.timer < 0 => {
                if go {
                    self.state = 2;
                    self.timer = 100;
                    self.integ = 0.2;
                    log("LAUNCH");
                }
                if cancel {
                    self.state = 0;
                    self.latched = false;
                }
            }
            2 if self.timer < 0 && stop => {
                self.state = 0;
                self.latched = false;
                log(if i.kmh <= self.speed_kmh { "IDLE, deactivated" } else { "IDLE, speed range reached" });
            }
            _ => {}
        }
        match self.state {
            0 => self.integ = 0.0,
            1 => {
                self.timer -= 1;
                o.cut = i.rpm >= self.rpm;
                if i.has_ers {
                    o.ers = Some(0.0);
                }
                o.clutch = Some(0.0);
            }
            _ => {
                self.timer -= 1;
                let target = self.rpm / i.ratio * (i.radius * 0.95) * std::f32::consts::TAU / 60.0 * 3.6;
                if !self.use_clutch {
                    if target * 0.9 <= i.kmh {
                        self.state = 0;
                    } else {
                        let k = (1.0 - (i.rpm - self.minimum) / self.rpm_range).clamp(0.0, 1.0);
                        o.gas = Some((k * self.gain + i.throttle).clamp(0.0, 1.0));
                        o.cut = i.rpm >= self.rpm;
                    }
                } else {
                    let err = self.slip_target - i.slip;
                    if target * 0.75 <= i.kmh || self.latched {
                        self.latched = true;
                        let add = if err < 0.0 { (err * self.gas_gain).max(-1.0).min(0.0) } else { 0.0 };
                        o.gas = Some((add + i.throttle).clamp(0.0, 1.0));
                    } else {
                        let den = (i.ratio * i.torque / i.peak_torque).max(1.0);
                        self.integ = (self.integ + self.clutch_gain * std::f32::consts::TAU / den * err * i.dt).clamp(0.0, 1.0);
                        o.clutch = Some(self.integ);
                        if i.has_ers {
                            o.ers = Some(((self.rpm - i.rpm).max(0.0) / self.rpm * self.ers_gain).clamp(0.0, 1.0));
                        }
                        o.cut = i.rpm >= self.rpm && i.kmh < target * 0.7;
                    }
                }
            }
        }
        o
    }
}

/// The game's DynamicControllerData (init 0x1423ec0b0, step 0x1423ec990,
/// inputs 0x1423ecbe0): stages {1 inputVar, 2 combinatorMode, 3 lut, 4
/// filterGain, 5 upLimit, 6 downLimit, 7 currentValue, 8 constValue}. Per
/// stage: v = Const ? constValue : lut(input); eased toward at
/// clamp(0.003 (1 - filterGain) 1.3333 / 0.003) unless within 0.001; then
/// Add / Mult into the total (Undefined zeroes it), clamped to [down, up]
/// when either is set. The total starts at 0.
#[derive(Clone, Debug, Default)]
pub struct DynCtrl {
    pub stages: Vec<CtrlStage>,
}

#[derive(Clone, Debug, Default)]
pub struct CtrlStage {
    pub input: u32,
    pub mode: u32,
    pub lut_path: String,
    pub lut: Vec<(f32, f32)>,
    pub rate: f32,
    pub up: f32,
    pub down: f32,
    pub cur: f32,
    pub konst: f32,
}

/// The controllers' inputs, indexed by DynamicControllerStageData.Input:
/// 1 brake, 2 gas, 3 latG, 4 lonG, 5 steer, 6 speed km/h, 7 gear, 10..13
/// slip angle (deg) front/rear avg, front/rear max, 14 oversteer (rear avg
/// - front avg slip angle, deg), 15 rear / front wheel speed, 16 steer
/// deg, 18 rpm, 19 wheel steer deg, 20/21 load share left/right, 22..24
/// rear travel mm (avg, L, R), 25..28 slip ratio front/rear avg, max.
/// Signs as the game's: latG + left (car x), the steer ones + right.
#[derive(Clone, Copy, Debug)]
pub struct CtrlInputs(pub [f32; 33]);

impl DynCtrl {
    pub fn read(d: &[u8], a: usize, b: usize) -> DynCtrl {
        let mut out = DynCtrl::default();
        fields(d, a, b, |f, v| {
            if let (2, Some((x, y))) = (f, v.range()) {
                let mut st = CtrlStage::default();
                let mut filter = 0.0;
                fields(d, x, y, |g, u| match g {
                    1 => st.input = u.f32() as u32,
                    2 => st.mode = u.f32() as u32,
                    3 => {
                        if let Some((m, n)) = u.range() {
                            st.lut_path = String::from_utf8_lossy(&d[m..n]).into_owned();
                        }
                    }
                    4 => filter = u.f32(),
                    5 => st.up = u.f32(),
                    6 => st.down = u.f32(),
                    7 => st.cur = u.f32(),
                    8 => st.konst = u.f32(),
                    _ => {}
                });
                st.rate = (1.0 - filter) * 1.3333334 / 0.003;
                out.stages.push(st);
            }
        });
        out
    }

    pub fn is_empty(&self) -> bool {
        self.stages.is_empty()
    }

    pub fn step(&mut self, inp: &CtrlInputs) -> f32 {
        let mut acc = 0.0f32;
        for st in &mut self.stages {
            let mut v = if st.input == 17 {
                st.konst
            } else {
                let x = inp.0.get(st.input as usize).copied().unwrap_or(0.0);
                lut_lin(&st.lut, x)
            };
            let dv = v - st.cur;
            if dv.abs() >= 0.001 {
                v = (0.003 * st.rate).clamp(0.0, 1.0) * dv + st.cur;
            }
            st.cur = v;
            acc = match st.mode {
                1 => acc + v,
                2 => acc * v,
                _ => 0.0,
            };
            if st.up != 0.0 || st.down != 0.0 {
                acc = acc.max(st.down).min(st.up);
            }
        }
        acc
    }
}

fn lut_lin(l: &[(f32, f32)], x: f32) -> f32 {
    match l.len() {
        0 => 0.0,
        1 => l[0].1,
        _ => {
            if x <= l[0].0 {
                return l[0].1;
            }
            for w in l.windows(2) {
                if x <= w[1].0 {
                    let t = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-6);
                    return w[0].1 + (w[1].1 - w[0].1) * t;
                }
            }
            l[l.len() - 1].1
        }
    }
}

/// An AWD drivetrain as its data has it: DrivetrainData f15
/// AWDDifferentialsData {1 frontDiff, 3 centerDiff, 2 rearDiff} (centre
/// f13 front_share) and f45 AWDVectoringClutch {1 position, 2 preload, 3
/// controllers}.
///
/// The game keeps a table of four clutches, one per wheel (FL FR RL RR),
/// each between that wheel's shaft and the gearbox output shaft (init
/// FUN_1422e3e00; 20261209 build FUN_1425459b0). All four start locked;
/// an AWD (tractionType 3) opens the two front ones, an AWDF (4) the two
/// rear ones. A data clutch's `position` is its index in that table - the
/// wheel, 0 FL, 1 FR, 2 RL, 3 RR - and only a clutch with controllers is
/// switched on: its slip torque (FUN_1422e99a0) is controller x dw /
/// (|dw| + 1), dw the box output's speed minus the wheel's. The preload is
/// stored and then overwritten by the controller's first output. A
/// FourWD (2) never steps the clutches.
#[derive(Clone, Debug, Default)]
pub struct Awd {
    pub front: Option<Diff>,
    pub centre: Option<Diff>,
    pub rear: Option<Diff>,
    pub front_share: f32,
    /// the centre diff's DifferentialType as the data has it (0 LSD, 1
    /// Spool, 2 Torsen, 3 EpicyclicTorsen, 4 EpicyclicLSD)
    pub centre_ty: u32,
    pub clutches: Vec<AwdClutch>,
}

#[derive(Clone, Debug, Default)]
pub struct AwdClutch {
    pub pos: u32,
    pub preload: f32,
    pub ctrl: DynCtrl,
    /// the last lock torque, N m
    pub lock: f32,
    /// the slip torque on the wheel, N m: worked out at the end of one
    /// step, applied at the start of the next (clutch +0xc)
    pub torque: f32,
}

impl Awd {
    /// An epicyclic centre diff's (type 3 / 4) front : rear torque ratio,
    /// share / (1 - share), as the loader keeps it (FUN_1422e1160, diff
    /// +0x10); None for the others, which split evenly.
    pub fn epicyclic(&self) -> Option<f64> {
        let spool = self.centre.map_or(false, |c| c.kind == DiffKind::Spool);
        ((self.centre_ty == 3 || self.centre_ty == 4) && !spool && self.front_share > 0.0 && self.front_share < 1.0)
            .then(|| (self.front_share / (1.0 - self.front_share)) as f64)
    }

    /// `dd` the DrivetrainData message
    pub fn read(d: &[u8], a: usize, b: usize) -> Option<Awd> {
        Awd::read_fields(d, a, b, 15, 45)
    }

    /// the diffs (AWDDifferentialsData) at field `fd`, the clutches at `fc`
    /// (DrivetrainData 15 / 45; PerformanceModeData 13 / 4)
    pub fn read_fields(d: &[u8], a: usize, b: usize, fd: u32, fc: u32) -> Option<Awd> {
        let mut out = Awd::default();
        let mut any = false;
        fields(d, a, b, |f, v| {
            let Some((x, y)) = v.range() else { return };
            match f {
                _ if f == fd => {
                    any = true;
                    fields(d, x, y, |g, u| {
                        let Some((m, n)) = u.range() else { return };
                        let df = Diff::read(d, m, n);
                        match g {
                            1 => out.front = Some(df),
                            2 => out.rear = Some(df),
                            3 => {
                                out.front_share = f32_at(d, m, n, 13).unwrap_or(0.0);
                                out.centre_ty = f32_at(d, m, n, 4).unwrap_or(0.0) as u32;
                                out.centre = Some(df);
                            }
                            _ => {}
                        }
                    });
                }
                _ if f == fc => {
                    any = true;
                    let mut c = AwdClutch { pos: f32_at(d, x, y, 1).unwrap_or(0.0) as u32, preload: f32_at(d, x, y, 2).unwrap_or(0.0), ..Default::default() };
                    fields(d, x, y, |g, u| {
                        if let (3, Some((m, n))) = (g, u.range()) {
                            c.ctrl = DynCtrl::read(d, m, n);
                        }
                    });
                    out.clutches.push(c);
                }
                _ => {}
            }
        });
        any.then_some(out)
    }
}

/// Driveline torsion (DrivetrainData f46 stiffness, f47 damping_ratio, f102
/// max_torsion_deg, f103 non_linear_model, f104 stiffness_mult), the game's
/// FUN_1422dff90. The drivetrain itself stays rigid; this is one twist mode
/// laid over it, in the propshaft's frame (after the box, before the final
/// drive): the wheels' side (wheels + box shaft, / final^2) against the
/// engine's (engine + clutch, x gear^2). Each step it is driven by the mean
/// of the two ends' torques and hands back speed changes for both sides
/// that cancel in angular momentum.
#[derive(Clone, Debug, Default)]
pub struct Torsion {
    /// N m / rad
    pub stiffness: f32,
    /// the loader clamps it to 0 ..= 0.4 (FUN_1422e3430)
    pub damping: f32,
    /// rad; past it the non-linear spring is stiffness x stiffness_mult
    pub max_torsion: f32,
    pub non_linear: bool,
    pub stiffness_mult: f32,
    /// twist and its rate (drivetrain +0x1238 / +0x1248)
    pub x: f64,
    pub v: f64,
    /// the engine side's angle and speed from the twist (+0x1218 / +0x1220)
    th_e: f64,
    w_e: f64,
    /// 0.15 s of 0.9 damping after the TC or a driving aid cut in (+0x1258)
    timer: f32,
    /// the box input's speed over the wheels' (x ratio) since the last
    /// change of ratio, rad/s, and that ratio
    pub offset: f64,
    gear: f32,
    /// the wheel side's inertia over the engine side's at the last step
    ke: f64,
    /// the largest twist (rad) and box-input offset (rad/s) seen, for the pad test
    pub peak: (f64, f64),
    /// the twist's torque on the engine side (drivetrain +0x1250), N m:
    /// the engine side's change of speed over the step times its inertia
    /// through the gear, times the gear. The game's car sound sends it
    /// raw as the engine event's `torque` (read only by carsound.rs).
    pub torque: f64,
}

impl Torsion {
    /// `dd` the DrivetrainData message; None without a stiffness.
    pub fn read(d: &[u8], a: usize, b: usize) -> Option<Torsion> {
        let mut t = Torsion::default();
        fields(d, a, b, |f, v| match f {
            46 => t.stiffness = v.f32(),
            47 => t.damping = v.f32().clamp(0.0, 0.4),
            102 => t.max_torsion = v.f32() * 0.017453,
            103 => t.non_linear = v.f32() != 0.0,
            104 => t.stiffness_mult = v.f32(),
            _ => {}
        });
        (t.stiffness > 0.0).then_some(t)
    }

    /// Out of gear: the game zeroes the whole state.
    pub fn reset(&mut self) {
        self.x = 0.0;
        self.v = 0.0;
        self.th_e = 0.0;
        self.w_e = 0.0;
        self.timer = 0.0;
        self.offset = 0.0;
        self.torque = 0.0;
    }

    /// The box input's speed over the driven wheels' through the ratio,
    /// rad/s. The game keeps that speed (drivetrain +0x2d0) as a state of its
    /// own: the twist's engine-side deltas go on it, the wheel-side ones on
    /// the wheels, so the two drift apart by the engine side's share less
    /// the wheels' twist rate through the gear.
    pub fn root(&self) -> f32 {
        self.offset as f32
    }

    /// A new ratio: the game then brings the box input and the shafts back
    /// in line (FUN_1422e5270 / FUN_1422e53e0 / FUN_1422e5520, called when
    /// drivetrain +0x2e0 differs from the last step's) - the only time it
    /// does. The twist itself carries over.
    pub fn set_gear(&mut self, gear: f32) {
        if gear != self.gear {
            self.gear = gear;
            self.offset = 0.0;
        }
    }

    /// The non-linear spring (the lambda at FUN_1422deb10): a step in
    /// stiffness past max_torsion, not a knee.
    fn spring(&self, x: f64) -> f64 {
        if x.abs() < self.max_torsion as f64 {
            self.stiffness as f64 * x
        } else {
            (self.stiffness_mult * self.stiffness) as f64 * x
        }
    }

    /// One step, in gear. `aid`: the TC (or a driving aid) is cutting;
    /// `t_in`: the engine's torque with the clutch locked, the clutch's slip
    /// torque (as the engine feels it) otherwise; `t_wheels` / `i_wheels`:
    /// the driven wheels' summed ground torque and inertia (+ the box
    /// shaft's); `i_eng`: engine + clutch inertia; `gear` / `fin`: the
    /// gear's and the final drive's ratios. Returns the speed to add at the
    /// box input (engine side) and at each driven wheel.
    ///
    /// `tyre_g` is not the game's: the driven tyres' summed d torque / d
    /// spin (N m s / rad). The game feeds the wheels' ground torque back
    /// explicitly, a step late; its tyres stand that. Here the tyres are
    /// stiff in spin at walking pace (the wheels' own update is implicit in
    /// the same slope) and the explicit loop rang at a standstill: wheels
    /// turning backwards with the clutch open, launches lost to the hop. So
    /// the ground's answer to the wheel-side delta is taken inside the step
    /// (backward Euler on that one term); 0 leaves the game's step as it is.
    ///
    /// `carry`: the first port's handling of a DCT's change of ratio under
    /// twist (below); false is the game's.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, dt: f64, aid: bool, t_in: f32, t_wheels: f64, i_wheels: f64, i_eng: f64, gear: f32, fin: f32, tyre_g: f64, carry: bool) -> (f64, f64) {
        if aid {
            self.timer = 0.15;
        }
        self.timer = (self.timer as f64 - dt) as f32;
        let zeta = if self.timer >= 0.0 { 0.9 } else { self.damping as f64 };
        let ie = i_eng * (gear * gear) as f64;
        let iw = i_wheels / (fin * fin) as f64;
        let wn = ((1.0 / iw + 1.0 / ie) * self.stiffness as f64).sqrt();
        let force = t_wheels / fin as f64 - (gear * t_in) as f64;
        let m = iw + iw;
        let (x0, v0) = (self.x, self.v);
        // the engine side's angle is the twist through the two inertias'
        // ratio, and that ratio is the gear's: a DCT changes gear under
        // twist (every other box passes through neutral, which zeroes the
        // state). The game (FUN_1422dff90 / FUN_142541b80) takes the angle
        // afresh from the new ratio, so its rate - and the box input - reads
        // the step for one step, and gives it back on the next. With
        // `carry` (EVOVIEW_TORSION_OLD) the angle is carried over instead.
        if carry && self.ke != iw / ie {
            self.ke = iw / ie;
            self.th_e = self.ke * -x0;
        }
        let (x, v) = if !self.non_linear {
            // FUN_1422e4490: two implicit half steps of x'' = a - 2 z wn x' - wn^2 x
            let a = force / m;
            let h = dt * 0.5;
            let w2 = wn * wn;
            let g = ((zeta + zeta) * wn + h * w2) * h;
            let v1 = ((a - w2 * x0) * h + v0) / (g + 1.0);
            let x1 = h * v1 + x0;
            let v2 = ((a - w2 * x1) * h * 0.666667 + (v1 * 1.3333 - v0 / 3.0)) / (g * 0.666667 + 1.0);
            let x2 = v2 * h + x1;
            (x2, (x2 - x0) / dt)
        } else {
            // FUN_1422e45d0: RK4 of m x'' = F - c x' - spring(x)
            let c = (m + m) * wn * zeta;
            let acc = |x: f64, v: f64| (force - v * c - self.spring(x)) / m;
            let h = dt * 0.5;
            let k1 = acc(x0, v0);
            let va = h * k1 + v0;
            let k2 = acc(h * v0 + x0, va);
            let vb = k2 * h + v0;
            let k3 = acc(va * h + x0, vb);
            let vc = k3 * dt + v0;
            let k4 = acc(vb * dt + x0, vc);
            ((va + va + v0 + vb + vb + vc) * (dt / 6.0) + x0, (k4 + k2 + k2 + k1 + k3 + k3) * (dt / 6.0) + v0)
        };
        let (x, v) = if tyre_g > 0.0 {
            let k = 1.0 / (1.0 + tyre_g / (fin * fin) as f64 * dt / m);
            let vk = v0 + (v - v0) * k;
            (x - (v - vk) * dt, vk)
        } else {
            (x, v)
        };
        let th_e = iw / ie * -x;
        let w_e = (th_e - self.th_e) / dt;
        let d_eng = (w_e - self.w_e) * gear as f64;
        // FUN_1422dff90: +0x1250 = (w_e - w_e') x (i_eng gear^2) / dt x gear
        self.torque = (w_e - self.w_e) * ie / dt * gear as f64;
        let d_wheel = (v - v0) / fin as f64;
        self.x = x;
        self.v = v;
        self.th_e = th_e;
        self.w_e = w_e;
        self.offset += d_eng - (v - v0) * gear as f64;
        self.peak = (self.peak.0.max(x.abs()), self.peak.1.max(self.offset.abs()));
        (d_eng, d_wheel)
    }
}

/// One curve of the active dampers' controller (DamperVariantProto, built by
/// FUN_1426aa760 in the 20261209 exe): speed in, force out, same sign as the
/// speed for a damper that resists (positive = bump).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DamperCurve {
    /// f1 poly3 {1 a3, 2 a2, 3 a1, 4 k} / f2 poly5 {1 a5 .. 5 a1, 6 k}:
    /// k + a1 v + a2 v^2 + .. (FUN_1426a8200 / FUN_1426a8240), stored k first
    Poly([f64; 6]),
    /// f3 piece_wise {1 fast {1 bump, 2 rebound}, 2 slow, 3 fast_threshold_bump,
    /// 4 fast_threshold_rebound} (FUN_1426a7f20): the slow slope up to the
    /// threshold, the fast slope past it; rebound is the negative side
    Piecewise { slow: [f64; 2], fast: [f64; 2], thr: [f64; 2] },
}

impl DamperCurve {
    /// None: no variant set (the game throws "Damper variant not defined")
    /// or f4 damper_lut_data, which no stock car uses and is not ported.
    fn read(d: &[u8], a: usize, b: usize) -> Option<DamperCurve> {
        let g = |r: (usize, usize), f: u32| f32_at(d, r.0, r.1, f).unwrap_or(0.0) as f64;
        if let Some(r) = sub(d, a, b, 1) {
            return Some(DamperCurve::Poly([g(r, 4), g(r, 3), g(r, 2), g(r, 1), 0.0, 0.0]));
        }
        if let Some(r) = sub(d, a, b, 2) {
            return Some(DamperCurve::Poly([g(r, 6), g(r, 5), g(r, 4), g(r, 3), g(r, 2), g(r, 1)]));
        }
        let r = sub(d, a, b, 3)?;
        let two = |f: u32| sub(d, r.0, r.1, f).map(|q| [g(q, 1), g(q, 2)]).unwrap_or_default();
        Some(DamperCurve::Piecewise { slow: two(2), fast: two(1), thr: [g(r, 3), g(r, 4)] })
    }

    pub fn eval(&self, v: f64) -> f64 {
        match *self {
            DamperCurve::Poly(p) => p.iter().rev().fold(0.0, |acc, c| acc * v + c),
            DamperCurve::Piecewise { slow, fast, thr } => {
                if v < 0.0 {
                    let t = -thr[1];
                    if v < t { (v - t) * fast[1] + t * slow[1] } else { v * slow[1] }
                } else if v > thr[0] {
                    (v - thr[0]) * fast[0] + thr[0] * slow[0]
                } else {
                    v * slow[0]
                }
            }
        }
    }
}

/// SuspensionsData f60 dampers_controller (DampersController {1 wheel_gain,
/// 2 heave_gain, 3 pitch_gain, 4 roll_gain, 5 front, 6 rear}; an axle is
/// DamperControllerData {20 base, 21 heave, 22 roll, 23 pitch, 24 max,
/// 25 min, 26 motion_ratio}): the active dampers of a car whose two
/// coilovers both set f10 has_active_damper (20261209 exe: built by
/// FUN_1426a9510 / FUN_1426a8bd0 at car+0x6238, stepped by FUN_1426a99e0).
/// The controller's force replaces the coilover's own damper, and the bump
/// stops' damping with it; the springs and the stops' springs stay.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActiveDampers {
    /// wheel, heave, roll, pitch gains as the data has them
    pub gains: [f64; 4],
    /// the performance mode's multiplier on all four (PerformanceModeData
    /// f15 active_damper_settings {1 gain}; 1 without one - FUN_1426a9910)
    pub gain: f64,
    /// front / rear motion_ratio (1 unless the data's is above 0)
    pub mr: [f64; 2],
    /// per axle: base, heave, roll, pitch, max, min
    pub curves: [[DamperCurve; 6]; 2],
}

impl ActiveDampers {
    /// Err: why the car stays passive.
    pub fn read(d: &[u8], a: usize, b: usize) -> Result<ActiveDampers, String> {
        let g = |f: u32| f32_at(d, a, b, f).unwrap_or(0.0) as f64;
        let mut mr = [1.0; 2];
        let mut curves = [[DamperCurve::Poly([0.0; 6]); 6]; 2];
        for ax in 0..2 {
            let (x, y) = sub(d, a, b, 5 + ax as u32).ok_or("dampers_controller without both axles")?;
            if let Some(m) = f32_at(d, x, y, 26).filter(|m| *m > 0.0) {
                mr[ax] = m as f64;
            }
            for (i, c) in curves[ax].iter_mut().enumerate() {
                *c = sub(d, x, y, 20 + i as u32)
                    .and_then(|(p, q)| DamperCurve::read(d, p, q))
                    .ok_or_else(|| format!("dampers_controller axle {ax} curve {i}: no poly3 / poly5 / piece_wise variant"))?;
            }
        }
        Ok(ActiveDampers { gains: [g(1), g(2), g(4), g(3)], gain: 1.0, mr, curves })
    }

    /// The four dampers' forces (N, on the coilover's line, positive pushes
    /// the wheel down like the spring), FL FR RL RR, from each hub's
    /// vertical speed against the chassis (m/s along the chassis' up, bump
    /// positive: suspension status +0x10) and the chassis' own roll and
    /// pitch rates (rad/s about its forward and left axes; right side down
    /// and nose down positive). FUN_1426a82d0:
    ///   base(v) x wheel_gain + heave(mean v) x heave_gain
    ///   + roll(-rate left, +rate right) x roll_gain
    ///   + pitch(rate) x pitch_gain on the fronts, - .. on the rears,
    /// then held between min(v x mr^2) and max(v x mr^2) (FUN_1426a8680).
    pub fn forces(&self, v: [f32; 4], roll: f32, pitch: f32) -> [f32; 4] {
        let v = v.map(|x| x as f64);
        let mut out = [0.0f32; 4];
        for i in 0..4 {
            out[i] = self.one(i, v, roll as f64, pitch as f64) as f32;
        }
        out
    }

    /// Each damper's slope against its own wheel's speed (N per m/s, at
    /// least 0), for the rig's implicit damper step: the game steps the
    /// controller explicitly, this only keeps a stiff curve stable at our
    /// step. Central difference over +-1 mm/s (the other wheels held).
    pub fn rates(&self, v: [f32; 4], roll: f32, pitch: f32) -> [f32; 4] {
        const H: f64 = 1e-3;
        let v = v.map(|x| x as f64);
        let mut out = [0.0f32; 4];
        for i in 0..4 {
            let (mut a, mut b) = (v, v);
            a[i] += H;
            b[i] -= H;
            let d = (self.one(i, a, roll as f64, pitch as f64) - self.one(i, b, roll as f64, pitch as f64)) / (2.0 * H);
            out[i] = d.max(0.0) as f32;
        }
        out
    }

    fn one(&self, i: usize, v: [f64; 4], roll: f64, pitch: f64) -> f64 {
        let g = self.gains.map(|x| x * self.gain);
        let heave = (v[0] + v[1] + v[2] + v[3]) * 0.25;
        let ax = i / 2;
        let c = &self.curves[ax];
        let sum = c[0].eval(v[i]) * g[0]
            + c[1].eval(heave) * g[1]
            + c[2].eval(if i % 2 == 0 { -roll } else { roll }) * g[2]
            + c[3].eval(pitch) * if ax == 0 { g[3] } else { -g[3] };
        let vm = v[i] * self.mr[ax] * self.mr[ax];
        let (hi, lo) = (c[4].eval(vm), c[5].eval(vm));
        if v[i] < 0.0 { sum.min(lo).max(hi) } else { sum.max(lo).min(hi) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The RS 6's front axle on both axles (dampers_controller, 20261209).
    fn rs6_front() -> ActiveDampers {
        let pw = |sb, sr, fb, fr, t| DamperCurve::Piecewise { slow: [sb, sr], fast: [fb, fr], thr: [t, t] };
        let axle = [
            DamperCurve::Poly([0.0, 3210.2, 3.873, 49.864, 0.0, 0.0]),
            DamperCurve::Poly([0.0, 3749.4, -308.59, -736.0, 0.0, 0.0]),
            pw(9000.0, 10000.0, 2000.0, 1920.0, 0.02),
            pw(5000.0, 10000.0, 4000.0, 10500.0, 0.05),
            pw(22500.0, 22500.0, 1500.0, 1500.0, 0.09),
            DamperCurve::Poly([0.0, 1064.0, 57.078, 29.895, 0.0, 0.0]),
        ];
        ActiveDampers { gains: [1.0, 1.0, 1.4, 1.4], gain: 1.0, mr: [1.0; 2], curves: [axle; 2] }
    }

    #[test]
    fn active_damper_curves() {
        let ad = rs6_front();
        // piece-wise: slow slope to the threshold, fast slope past it,
        // rebound on the negative side
        assert!((ad.curves[0][2].eval(0.01) - 90.0).abs() < 1e-9);
        assert!((ad.curves[0][2].eval(0.12) - (0.02 * 9000.0 + 0.1 * 2000.0)).abs() < 1e-9);
        assert!((ad.curves[0][2].eval(-0.12) + (0.02 * 10000.0 + 0.1 * 1920.0)).abs() < 1e-9);
        // polynomial: k + a1 v + a2 v^2 + a3 v^3
        let v = 0.1f64;
        assert!((ad.curves[0][0].eval(v) - (3210.2 * v + 3.873 * v * v + 49.864 * v * v * v)).abs() < 1e-9);
    }

    #[test]
    fn active_damper_forces() {
        let ad = rs6_front();
        // one wheel in bump, body still: base(v) + heave(v / 4), inside the
        // min / max band; the other three get the heave term but are held
        // to their own band, which is zero at rest
        let f = ad.forces([0.1, 0.0, 0.0, 0.0], 0.0, 0.0);
        let want = ad.curves[0][0].eval(0.1) + ad.curves[0][1].eval(0.025);
        assert!((f[0] as f64 - want).abs() < 0.01, "{f:?} {want}");
        assert_eq!(&f[1..], &[0.0, 0.0, 0.0]);
        // body rolling right side down with the wheels following: left in
        // rebound, right in bump, and the roll term adds to both
        let f = ad.forces([-0.05, 0.05, -0.05, 0.05], 0.1, 0.0);
        let base = ad.curves[0][0].eval(0.05);
        assert!(f[1] as f64 > base && f[1] > 0.0 && f[0] < 0.0, "{f:?}");
        // nose diving: the pitch term has the fronts' sign flipped at the rear
        let a = ad.forces([0.05; 4], 0.0, 0.0);
        let b = ad.forces([0.05; 4], 0.0, 0.02);
        assert!(b[0] > a[0] && b[2] < a[2], "{a:?} {b:?}");
        // never outside the band: a big roll rate saturates at max(v)
        let f = ad.forces([0.01; 4], 5.0, 0.0);
        assert!((f[1] as f64 - ad.curves[0][4].eval(0.01)).abs() < 0.01, "{f:?}");
        // the performance mode's gain scales the sum, not the band
        let mut soft = ad;
        soft.gain = 0.0;
        let f = soft.forces([0.1; 4], 0.0, 0.0);
        assert!((f[0] as f64 - ad.curves[0][5].eval(0.1)).abs() < 0.01, "{f:?}");
        // the rig's implicit rate: the slope against the wheel's own speed,
        // base + a quarter of heave inside the band
        let v = 0.05f64;
        let want = 3210.2 + 2.0 * 3.873 * v + 3.0 * 49.864 * v * v
            + 0.25 * (3749.4 - 2.0 * 308.59 * v * 0.25 - 3.0 * 736.0 * (v * 0.25) * (v * 0.25));
        let r = ad.rates([v as f32, 0.0, 0.0, 0.0], 0.0, 0.0);
        assert!((r[0] as f64 - want).abs() < 2.0, "{r:?} {want}");
    }

    fn twist(non_linear: bool) -> Torsion {
        Torsion { stiffness: 400.0, damping: 0.3, max_torsion: 6.0 * 0.017453, non_linear, stiffness_mult: 3.0, ..Default::default() }
    }

    #[test]
    fn torsion_read_clamps_damping() {
        // f46 stiffness 600, f47 damping_ratio 10 (the loader clamps to 0.4),
        // f102 max_torsion_deg 5, f103 non_linear_model, f104 stiffness_mult 3
        let mut d = Vec::new();
        for (f, v) in [(46u32, 600.0f32), (47, 10.0), (102, 5.0), (104, 3.0)] {
            let key = (f << 3) | 5;
            d.extend(if key < 128 { vec![key as u8] } else { vec![(key & 0x7f) as u8 | 0x80, (key >> 7) as u8] });
            d.extend(v.to_le_bytes());
        }
        d.extend([((103u32 << 3) & 0x7f) as u8 | 0x80, (103u32 << 3 >> 7) as u8, 1]);
        let t = Torsion::read(&d, 0, d.len()).unwrap();
        assert_eq!((t.stiffness, t.damping, t.stiffness_mult, t.non_linear), (600.0, 0.4, 3.0, true));
        assert!((t.max_torsion - 5.0 * 0.017453).abs() < 1e-6);
        assert!(Torsion::read(&d[6..], 0, d.len() - 6).is_none(), "no stiffness, no torsion");
    }

    #[test]
    fn torsion_conserves_momentum_and_settles() {
        // 2 wheels of 1.2 + a 0.02 box shaft, engine + clutch 0.2, 2nd gear
        let (iw, ie, gear, fin) = (2.42f64, 0.2f64, 2.1f32, 3.6f32);
        let mut t = twist(false);
        let (mut eng, mut wheel) = (0.0f64, 0.0f64);
        for i in 0..2000 {
            // 300 N m at the crank, the tyres pushing back with the same at the shaft
            let (de, dw) = t.step(0.003, false, 300.0, -(300.0 * gear * fin) as f64, iw, ie, gear, fin, 0.0, false);
            // the two sides' angular momentum in the propshaft's frame cancels
            let (lw, le) = (iw / (fin * fin) as f64 * dw * fin as f64, ie * (gear * gear) as f64 * de / gear as f64);
            assert!((lw + le).abs() < 1e-9 * (1.0 + lw.abs()), "step {i}: {lw} {le}");
            eng += de;
            wheel += dw;
        }
        // settled: no speed left on either side, the twist where the spring
        // (in the game's reduced form) holds the mean torque
        assert!(eng.abs() < 1e-6 && wheel.abs() < 1e-6 && t.v.abs() < 1e-6, "{eng} {wheel} {}", t.v);
        let (iws, ies) = (iw / (fin * fin) as f64, ie * (gear * gear) as f64);
        let want = -(300.0 * gear) as f64 / (iws * (1.0 / iws + 1.0 / ies) * 400.0);
        assert!((t.x - want).abs() < 1e-6, "{} {want}", t.x);
        assert!(t.peak.0 > t.x.abs(), "it overshoots on the way (damping 0.3)");
        // a new ratio realigns the box input with the wheels; the twist stays
        t.step(0.003, false, 0.0, 0.0, iw, ie, gear, fin, 0.0, false);
        assert!(t.offset != 0.0);
        let x = t.x;
        t.set_gear(1.4);
        assert_eq!((t.offset, t.x), (0.0, x));
        t.reset();
        assert_eq!((t.x, t.v, t.offset), (0.0, 0.0, 0.0));
    }

    #[test]
    fn torsion_dct_change_spikes_the_box_input_one_step() {
        // a DCT changing gear under twist: the game takes the engine side's
        // angle afresh from the new ratio, so the box input gets the step in
        // it for one step and gives it back on the next; the first port
        // (carry) carried the angle over instead
        let (iw, ie, fin) = (2.42f64, 0.2f64, 3.6f32);
        for carry in [false, true] {
            let mut t = twist(false);
            for _ in 0..2000 {
                t.step(0.003, false, 300.0, -(300.0 * 2.1 * fin) as f64, iw, ie, 2.1, fin, 0.0, carry);
            }
            let (a, _) = t.step(0.003, false, 300.0, -(300.0 * 2.1 * fin) as f64, iw, ie, 1.6, fin, 0.0, carry);
            let (b, _) = t.step(0.003, false, 300.0, -(300.0 * 2.1 * fin) as f64, iw, ie, 1.6, fin, 0.0, carry);
            if carry {
                assert!(a.abs() < 5.0 && b.abs() < 5.0, "{a} {b}");
            } else {
                assert!(a.abs() > 10.0 && (a + b).abs() < 0.05 * a.abs(), "{a} {b}");
            }
        }
    }

    #[test]
    fn torsion_non_linear_stiffens_past_the_limit() {
        let (iw, ie, gear, fin) = (2.42f64, 0.2f64, 2.1f32, 3.6f32);
        let run = |tq: f32| {
            let mut t = twist(true);
            for _ in 0..4000 {
                t.step(0.003, false, tq, -(tq * gear * fin) as f64, iw, ie, gear, fin, 0.0, false);
            }
            (t.x, t.v)
        };
        // m x'' = F - c x' - spring(x): at rest the spring holds F = 2 r T
        let (x, v) = run(5.0);
        assert!(v.abs() < 1e-6 && (x + 2.0 * 2.1 * 5.0 / 400.0).abs() < 1e-5, "{x} {v}");
        assert!(x.abs() < 6.0 * 0.017453);
        // past max_torsion the whole spring is stiffness x mult (a step, as in the exe)
        let (x, v) = run(60.0);
        assert!(v.abs() < 1e-6 && (x + 2.0 * 2.1 * 60.0 / 1200.0).abs() < 1e-5, "{x} {v}");
        // the TC cutting: 0.15 s of 0.9 damping, then the car's own
        let mut t = twist(true);
        t.step(0.003, true, 0.0, 0.0, iw, ie, gear, fin, 0.0, false);
        assert!((t.timer - 0.147).abs() < 1e-6);
    }

    fn coil() -> Coilover {
        Coilover {
            k: 100_000.0,
            k_prog: 0.0,
            collar: 0.0,
            helper_k: 0.0,
            helper_range: 0.0,
            stop_up: BumpStop { range: 0.05, reference: 0.01, force: 5000.0, gamma: 2.0, length: 0.02, damping: 0.0 },
            stop_down: BumpStop::default(),
            damper: Damper { slow_bump: 4000.0, slow_rebound: 8000.0, fast_bump: 2000.0, fast_rebound: 4000.0, fast_threshold_bump: 0.1, fast_threshold_rebound: 0.1, lut: None, lut_scale: 1.0, setup_c: None },
        }
    }

    #[test]
    fn spring_linear_then_bump_stop() {
        let c = coil();
        assert!((c.force(0.02, 0.0).0 - 2000.0).abs() < 1e-3);
        // 1 cm into the stop = its reference: + 5000 N
        assert!((c.force(0.06, 0.0).0 - (6000.0 + 5000.0)).abs() < 1e-2);
        assert_eq!(c.force(-0.01, 0.0).0, 0.0);
    }

    #[test]
    fn damper_two_speed_and_opposes() {
        let d = coil().damper;
        assert!((d.force(0.05) + 200.0).abs() < 1e-3);
        // past the knee: slow x knee + fast x the rest
        assert!((d.force(0.2) + (400.0 + 200.0)).abs() < 1e-3);
        assert!((d.force(-0.05) - 400.0).abs() < 1e-3);
        assert!((d.force(-0.2) - (800.0 + 400.0)).abs() < 1e-3);
    }

    #[test]
    fn damper_lut_interpolates_and_clamps() {
        static L: [(f32, f32); 3] = [(-6.0, 6000.0), (0.0, 0.0), (6.0, -12000.0)];
        let d = Damper { lut: Some(&L), lut_scale: 1.0, ..Default::default() };
        assert!((d.force(3.0) + 6000.0).abs() < 1e-2);
        assert!((d.force(-3.0) - 3000.0).abs() < 1e-2);
        assert!((d.force(9.0) + 12000.0).abs() < 1e-2);
    }

    #[test]
    fn lsd_ramps_and_brakes_split() {
        let df = Diff { kind: DiffKind::Lsd, power: 0.3, coast: 0.2, preload: 50.0, ..Default::default() };
        assert!((df.lock(1000.0, 0.0, 0.0) - 350.0).abs() < 1e-3);
        assert!((df.lock(-1000.0, 0.0, 0.0) - 250.0).abs() < 1e-3);
        let b = Brakes { total: 3000.0, front_bias: 0.6, handbrake: 1000.0, ..Default::default() };
        let t = b.torques(1.0, 1.0);
        assert!((t[0] - 1800.0).abs() < 1e-3 && (t[3] - 2200.0).abs() < 1e-3);
    }

    #[test]
    fn disc_heat_december_gate_and_handbrake() {
        let d = BrakeDisc::default();
        let heat = |hb: Option<f32>, tq: f32, w: f32| {
            let mut h = BrakeHeat::new(&d, 20.0, None);
            let mut t = tq;
            h.step(&d, &mut t, hb, w, 0.0, 20.0, 0.0, 0.0, 0.01);
            h.t
        };
        // a locked wheel: the older form heats, the December one not
        assert!(heat(None, 1000.0, 0.1) > 20.0);
        assert!((heat(Some(0.0), 1000.0, 0.1) - 20.0).abs() < 1e-4);
        // the handbrake alone heats the disc (max with the pedal's)
        let a = heat(Some(800.0), 0.0, 50.0);
        assert!(a > 20.0 && (a - heat(Some(0.0), 800.0, 50.0)).abs() < 1e-4);
    }
}

/// ERS (CarData f15 ERSData; loader FUN_14238dc20, step FUN_14238eac0,
/// crank torque FUN_14238db90 / regen FUN_14238da70):
///  - the controller picked by defaultPowerControllerIndex (rear, and front
///    for front motors) gives a power fraction -1..1; input 31 is the
///    battery's charge fraction
///  - > 0 deploys: torqueLut(engine rpm) x it is added to the engine's
///    output torque (after the throttle mix); the battery pays omega x
///    torque less the MGU-H's power; no deploy at or below idle, out of
///    gear, with an empty battery or past maxKjPerLap
///  - < 0 recovers: coastLut(rpm) x it x 0.5 joins the coast torque (x (1 -
///    throttle) in the engine's mix); the battery gains half the power, up
///    to maxChargeKjPerLap
///  - hasButtonOverride: the boost button (on the throttle) forces 1
///  - front motors (ERSFrontMotors): torqueLut(front wheel rpm) x the front
///    controller, split left / right by load x torqueVectoringBias
#[derive(Clone, Debug, Default)]
pub struct Ers {
    pub torque_path: String,
    pub coast_path: String,
    pub torque_lut: Vec<(f32, f32)>,
    pub coast_lut: Vec<(f32, f32)>,
    /// J
    pub capacity: f32,
    pub charge: f32,
    pub max_deploy_lap: f32,
    pub max_charge_lap: f32,
    pub deployed_lap: f32,
    pub charged_lap: f32,
    pub heat_perc: f32,
    /// W
    pub heat_w: f32,
    pub index: usize,
    pub button_override: bool,
    pub button: bool,
    pub rear: Vec<DynCtrl>,
    pub front: Vec<DynCtrl>,
    pub front_path: String,
    pub front_lut: Vec<(f32, f32)>,
    pub tv_bias: f32,
    /// this step: the rear controller's output, crank torque (N m, + deploy,
    /// - regen) and the front wheels' torques (left, right)
    pub out: f32,
    pub out_front: f32,
    pub torque: f32,
    pub front_torque: [f32; 2],
    /// the launch control's deploy fraction this step (FUN_142640300 writes
    /// the ERS's +0x3f8 after its own step, so it stands in for the
    /// controller's past the battery / idle / gear checks)
    pub lc_override: Option<f32>,
}

impl Ers {
    pub fn read(d: &[u8], a: usize, b: usize) -> Option<Ers> {
        let mut e = Ers::default();
        let text = |r: (usize, usize)| String::from_utf8_lossy(&d[r.0..r.1]).into_owned();
        fields(d, a, b, |f, v| match (f, v) {
            (2, crate::proto::Val::Bytes(x, y)) => e.torque_path = text((x, y)),
            (3, crate::proto::Val::Bytes(x, y)) => e.coast_path = text((x, y)),
            (4, v) => e.capacity = v.f32() * 1000.0,
            (5, v) => e.button_override = v.f32() != 0.0,
            (6, v) => e.max_deploy_lap = v.f32() * 1000.0,
            (18, v) => e.max_charge_lap = v.f32() * 1000.0,
            (7, v) => e.heat_perc = v.f32(),
            (8, v) => e.heat_w = v.f32() * 1000.0,
            (9, crate::proto::Val::Varint(i)) => e.index = i as usize,
            (11, crate::proto::Val::Bytes(x, y)) => e.front.push(DynCtrl::read(d, x, y)),
            (12, crate::proto::Val::Bytes(x, y)) => e.rear.push(DynCtrl::read(d, x, y)),
            (17, crate::proto::Val::Bytes(x, y)) => fields(d, x, y, |g, w| match (g, w) {
                (1, crate::proto::Val::Bytes(p, q)) => e.front_path = text((p, q)),
                (3, w) => e.tv_bias = w.f32(),
                _ => {}
            }),
            _ => {}
        });
        e.charge = e.capacity;
        (e.capacity > 0.0 && !e.torque_path.is_empty() && !e.rear.is_empty()).then_some(e)
    }

    pub fn soc(&self) -> f32 {
        if self.capacity > 0.0 { self.charge / self.capacity } else { 0.0 }
    }

    pub fn new_lap(&mut self) {
        self.deployed_lap = 0.0;
        self.charged_lap = 0.0;
    }

    /// One step. `rpm` / `w` the engine's, `idle` its idle rpm, `in_gear`,
    /// `thr` the throttle, `limiter` the engine's limit (the MGU-H's share),
    /// `front_w` the front wheels' mean spin (rad/s) and `load` their loads.
    /// Returns (deploy torque on the crank, regen torque for the coast mix).
    pub fn step(&mut self, inp: &CtrlInputs, dt: f32, rpm: f32, w: f32, idle: f32, in_gear: bool, thr: f32,
                limiter: f32, front_w: f32, load: [f32; 2]) -> (f32, f32) {
        if crate::envc::var_os("EVOVIEW_ERS_SEPT").is_some() {
            self.step_sept(inp, dt, rpm, w, idle, in_gear, thr, limiter, front_w, load)
        } else {
            self.step_dec(inp, dt, rpm, w, idle, in_gear, thr, limiter, front_w, load)
        }
    }

    /// The December step (FUN_1426407e0). The front motors run first, on
    /// the front controller (+0x2c0, stored at +0x3fc) as it comes out:
    /// torqueLut(front rpm) x it, either sign (a negative output brakes the
    /// fronts and recovers), and their power joins the crank's (omega x the
    /// ERS torque) before the recovery / deploy split. Recovery then credits
    /// max(-that power x 0.5, 0) + the MGU-H's heat unless the battery or
    /// the lap's charge allowance (<= since December) is full. The battery,
    /// lap-limit and idle / gear gates then zero both controllers (one
    /// 8-byte store over +0x3f8 / +0x3fc), but the front torques are already
    /// on the wheels: the gates only decide whether the battery pays. When
    /// either controller is still > 0 the battery pays max(power - the heat
    /// not yet credited, 0) dt for rear and front together; short of charge
    /// both controllers are scaled by what was left, which shortens the
    /// crank's deploy (FUN_14238db90 reads +0x3f8 after this) while the
    /// front torques of this step stand. The lap's deploy tally counts the
    /// front power twice (once in the front block, once in the deploy).
    fn step_dec(&mut self, inp: &CtrlInputs, dt: f32, rpm: f32, w: f32, idle: f32, in_gear: bool, thr: f32,
                limiter: f32, front_w: f32, load: [f32; 2]) -> (f32, f32) {
        let ix = self.index.min(self.rear.len().saturating_sub(1));
        let mut c = self.rear.get_mut(ix).map_or(0.0, |c| c.step(inp));
        let ixf = self.index.min(self.front.len().saturating_sub(1));
        let mut cf = self.front.get_mut(ixf).map_or(0.0, |c| c.step(inp));
        let heat = (rpm / limiter.max(1.0)).clamp(0.0, 1.0) * thr * self.heat_w * self.heat_perc;
        if self.button_override && self.button && thr > 0.0 {
            c = 1.0;
            cf = cf.max(1.0);
        }
        self.out_front = cf;
        // the front motors, ahead of every gate
        let mut front = [0.0f32; 2];
        if !self.front_lut.is_empty() && load[0] + load[1] > 0.0 {
            let t = lut_lin(&self.front_lut, front_w * 60.0 / std::f32::consts::TAU) * cf;
            let s = ((load[0] / (load[0] + load[1]) - 0.5) * self.tv_bias + 0.5).clamp(0.0, 1.0);
            front = [t * s, t * (1.0 - s)];
        }
        let pf = (front[0] + front[1]) * front_w;
        self.deployed_lap += pf * dt;
        let full = self.charge >= self.capacity;
        let lap_full = self.max_charge_lap > 0.0 && self.charged_lap >= self.max_charge_lap;
        let lap_out = self.max_deploy_lap > 0.0 && self.deployed_lap >= self.max_deploy_lap;
        // the gates (evaluated on the charge before this step's credit;
        // the crank's torque is this step's here, the game's last step's)
        if c > 0.0 && (self.charge <= 0.0 || lap_out) {
            c = 0.0;
            cf = 0.0;
        }
        if rpm <= idle || !in_gear {
            c = c.min(0.0);
            cf = 0.0;
        }
        if let Some(o) = self.lc_override {
            c = o;
        }
        let mut regen = 0.0;
        if c < 0.0 && !full && !lap_full && !self.coast_lut.is_empty() {
            regen = lut_lin(&self.coast_lut, rpm) * c * 0.5;
        }
        let mut deploy = if c > 0.0 { lut_lin(&self.torque_lut, rpm) * c } else { 0.0 };
        let p = (deploy + regen) * w + pf;
        let mut heat_in = 0.0;
        if !full && !lap_full {
            let got = (-p * 0.5).max(0.0) * dt;
            self.charged_lap += got;
            heat_in = heat;
            self.charge = (self.charge + got + heat * dt).min(self.capacity);
        }
        if c > 0.0 || cf > 0.0 {
            let e = (p - (heat - heat_in)).max(0.0) * dt;
            self.deployed_lap += (p - heat).max(0.0) * dt;
            if e > self.charge {
                deploy *= self.charge / e;
                self.charge = 0.0;
            } else {
                self.charge -= e;
            }
        }
        self.out = c;
        self.torque = deploy + regen;
        self.front_torque = front;
        (deploy, regen)
    }

    /// The September order (FUN_14238eac0) as evoview ran it before the
    /// December port: front motors only on a positive front output, cut
    /// with the rear by the battery / lap / idle gates, the battery paying
    /// for the pair after the gates. EVOVIEW_ERS_SEPT=1.
    fn step_sept(&mut self, inp: &CtrlInputs, dt: f32, rpm: f32, w: f32, idle: f32, in_gear: bool, thr: f32,
                 limiter: f32, front_w: f32, load: [f32; 2]) -> (f32, f32) {
        let ix = self.index.min(self.rear.len().saturating_sub(1));
        let mut c = self.rear.get_mut(ix).map_or(0.0, |c| c.step(inp));
        let ixf = self.index.min(self.front.len().saturating_sub(1));
        let mut cf = self.front.get_mut(ixf).map_or(0.0, |c| c.step(inp));
        // the MGU-H: heat into power with the throttle open
        let heat = (rpm / limiter.max(1.0)).clamp(0.0, 1.0) * thr * self.heat_w * self.heat_perc;
        if self.button_override && self.button && thr > 0.0 {
            c = 1.0;
            cf = cf.max(1.0);
        }
        let lap_out = self.max_deploy_lap > 0.0 && self.deployed_lap > self.max_deploy_lap;
        if c > 0.0 && (self.charge <= 0.0 || lap_out) {
            c = 0.0;
            cf = cf.min(0.0);
        }
        if rpm <= idle || !in_gear {
            c = c.min(0.0);
            cf = cf.min(0.0);
        }
        // recovery (the game's FUN_14238da70: only below a full battery)
        let mut regen = 0.0;
        let full = self.charge >= self.capacity;
        let lap_full = self.max_charge_lap > 0.0 && self.charged_lap > self.max_charge_lap;
        if c < 0.0 && !full && !lap_full && !self.coast_lut.is_empty() {
            regen = lut_lin(&self.coast_lut, rpm) * c * 0.5;
            let got = (-regen * w * 0.5).max(0.0) * dt;
            self.charged_lap += got;
            self.charge = (self.charge + got + heat * dt).min(self.capacity);
        } else if !full {
            self.charge = (self.charge + heat * dt).min(self.capacity);
        }
        if let Some(o) = self.lc_override {
            c = o;
        }
        // deploy
        let mut deploy = if c > 0.0 { lut_lin(&self.torque_lut, rpm) * c } else { 0.0 };
        let mut front = [0.0f32; 2];
        if cf > 0.0 && !self.front_lut.is_empty() {
            let t = lut_lin(&self.front_lut, front_w * 60.0 / std::f32::consts::TAU) * cf;
            let s = if load[0] + load[1] > 0.0 { ((load[0] / (load[0] + load[1]) - 0.5) * self.tv_bias + 0.5).clamp(0.0, 1.0) } else { 0.5 };
            front = [t * s, t * (1.0 - s)];
        }
        let p = (deploy * w + (front[0] + front[1]) * front_w - heat).max(0.0) * dt;
        if p > 0.0 {
            if p > self.charge {
                let k = self.charge / p;
                deploy *= k;
                front = front.map(|x| x * k);
                self.charge = 0.0;
            } else {
                self.charge -= p;
            }
            self.deployed_lap += p;
        }
        self.out = c;
        self.out_front = cf;
        self.torque = deploy + regen;
        self.front_torque = front;
        (deploy, regen)
    }
}

/// An electric car's battery (EngineData f50 BatteryProtoData; the engine's
/// object at +0x328: init FUN_1423fac70, step FUN_1423facb0, thermal
/// FUN_1423fae20). Charge in kWh, temperature in C (starts at 25).
#[derive(Clone, Debug, Default)]
pub struct Battery {
    pub capacity: f32,
    dis_eff0: f32,
    chg_eff0: f32,
    loss_per_deg: f32,
    conv: f32,
    conv_forced: f32,
    thermal_cap: f32,
    pub max_t: f32,
    pub min_t: f32,
    pub temp: f32,
    pub charge: f32,
    chg_eff: f32,
    dis_eff: f32,
    pub charging: bool,
}

impl Battery {
    pub fn read(d: &[u8], a: usize, b: usize) -> Option<Battery> {
        let mut x = Battery { temp: 25.0, ..Default::default() };
        fields(d, a, b, |f, v| {
            let y = v.f32();
            match f {
                1 => x.capacity = y,
                2 => x.dis_eff0 = y,
                3 => x.chg_eff0 = y,
                4 => x.loss_per_deg = y,
                5 => x.conv = y,
                6 => x.conv_forced = y,
                7 => x.thermal_cap = y,
                8 => x.max_t = y,
                9 => x.min_t = y,
                _ => {}
            }
        });
        if x.capacity <= 0.0 || x.thermal_cap <= 0.0 {
            return None;
        }
        x.charge = x.capacity;
        x.dis_eff = x.dis_eff0;
        x.chg_eff = x.chg_eff0;
        Some(x)
    }

    /// One step with `kw` asked of the pack (> 0 drawn, < 0 put back) for
    /// `dt` s; returns the power the pack gives. Over max_t the power is
    /// x 0.85, past max_t + 5 x 0.55 again; the losses, |kW s / efficiency
    /// - kW s|, heat it over thermal_Capacity and convection (plus a
    /// speed-forced part) cools it to the air. An empty pack gives 0. The
    /// game divides the charge put back by the efficiency too.
    pub fn step(&mut self, dt: f32, kw: f32, air: f32, speed_ms: f32) -> f32 {
        let t0 = self.temp;
        let mut p = kw;
        if self.max_t < t0 {
            p *= 0.85;
        }
        if self.max_t + 5.0 < t0 {
            p *= 0.55;
        }
        let e = p * dt;
        let drawn;
        if e < 0.0 {
            drawn = e / self.chg_eff.max(1e-3);
            self.charge -= e / 3600.0 / self.chg_eff.max(1e-3);
            self.charging = true;
        } else {
            self.charge -= e / 3600.0 / self.dis_eff.max(1e-3);
            if self.charge < 0.0 {
                p = 0.0;
                drawn = 0.0;
            } else {
                drawn = e / self.dis_eff.max(1e-3);
            }
            self.charging = false;
        }
        let e = if p == 0.0 { 0.0 } else { e };
        let heat = (drawn - e).abs() / self.thermal_cap;
        let t = t0 + heat;
        self.temp = t - ((speed_ms * self.conv_forced + self.conv) * (t - air)) / self.thermal_cap;
        self.thermal(dt, air);
        p
    }

    /// FUN_1423fae20: the efficiencies start from the data's; above max_t a
    /// 2 kW cooler runs (drawing on the pack, cooling 30x the forced rate)
    /// and every degree over costs temp_Eff_Loss_Per_Deg; under min_t an
    /// 8 kW heater runs and every degree under costs the same
    fn thermal(&mut self, dt: f32, air: f32) {
        let (d0, c0) = (self.dis_eff0, self.chg_eff0);
        self.chg_eff = c0;
        self.dis_eff = d0;
        let mut t = self.temp;
        if self.max_t < t {
            let e = dt + dt;
            self.charge -= e / 3600.0 / d0.max(1e-3);
            t = (e / d0.max(1e-3) - e).abs() / self.thermal_cap + (t - (t - air) * self.conv_forced * 30.0 / self.thermal_cap);
            let l = (t - self.max_t) * self.loss_per_deg;
            self.chg_eff = c0 - l;
            self.dis_eff = d0 - l;
            self.temp = t;
        }
        if t < self.min_t {
            self.charge -= dt * 8.0 / 3600.0;
            t += (dt * 8.0).abs() / self.thermal_cap;
            self.temp = t;
            let l = (t - self.min_t) * self.loss_per_deg;
            self.chg_eff = c0 + l;
            self.dis_eff = d0 + l;
        }
    }
}
