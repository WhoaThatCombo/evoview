//! The game's offline AI driver (AIDriverEvo), its core ported: steering,
//! target speed, the braking point and the throttle. EVOVIEW_AI=game puts it
//! in charge of the racing-line driver's car (--drive-test, the race's
//! opponents); without it evoview's own line driver (trackdrive.rs
//! LineDriver) drives as before. docs/AI_PARITY.md has the whole
//! transcription with the addresses (20261209, 20260907 twins in brackets).
//!
//! Per AI tick (the game: every 3rd physics step with dt x 3, about the
//! rate test_run asks for controls at, 1/120 s):
//!   - steering [FUN_142278940] (20261209 not located): the line point L = max(0.665
//!     v, 5) m on (FUN_1424bb6e0 [FUN_14247b920], global +0x90 [+0x8c]),
//!     its bearing in the car's frame asin(x / |(x, z)|) times K = 7 /
//!     (0.028 W), W the road-wheel lock in degrees (steer_lock /
//!     steerRatio, [FUN_1424776f0]); a PID (kp 0.67 x steer_gain, ki 0, kd
//!     0.03, [FUN_1427659e0]) on it, clamped +-0.9, then held to the front
//!     tyres' slip window (above 30 km/h) and a rate limit of 0.3 / (0.028
//!     W) a tick;
//!   - the target speed [FUN_14226f070]: the radius through three line
//!     points 8..20 m apart ([FUN_14233fa20]) 0.1 v + 2 m on, v = sqrt(R g
//!     (mu(v) grip + tan camber)) ([FUN_14287d7e0]), mu(v) the car's
//!     .aicardata lateral g ([FUN_1423b1f50]), then x sqrt(push^1.7 x
//!     global +0x74) ([FUN_1424771c0]; +0x74 = 0.95 in 20261209 FUN_14255f800,
//!     its 20260907 twin +0x5c = 1.0);
//!   - the braking point [FUN_14226cc70]: a braking run simulated from the
//!     car along the line (1 m steps to 10 m, 2 to 50, 3 to 100, 4 to 150,
//!     6 to 300 m), at each point the corner speed (the radius x the same
//!     0.95 again) against the simulated speed; the first one below it is
//!     the brake target and the brake is (v - target) x 0.55;
//!   - the throttle [FUN_142274df0]: 0 while a brake target stands, else
//!     1.5 x (v_target - v) x push (the drive-to-traction ratio taken as 1);
//!   - the gears: the car's own autoshifter (global +9 = 1 [FUN_142277740]).

use glam::Vec3;

/// g as the game writes it
pub const G: f32 = 9.806;
/// the global settings (20261209 FUN_14255f800 [FUN_1423cb310])
pub const LOOKAHEAD_K: f32 = 0.665;
pub const LOOKAHEAD_MIN: f32 = 5.0;
pub const STEER_KP: f32 = 0.67;
pub const STEER_KD: f32 = 0.03;
/// the time constant of its rate, s (20261209: +0xb48, ctor 0x1424c2110)
const STEER_TAU: f32 = 0.02;
pub const STEER_K: f32 = 7.0;
pub const PUSH_GAMMA: f32 = 1.7;

/// The target-speed multiplier, global +0x74 (20261209 0.95; 20260907
/// +0x5c 1.0). EVOVIEW_AI_SPEED_K overrides.
pub fn speed_k() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AI_SPEED_K").ok().and_then(|v| v.parse().ok()).unwrap_or(0.95))
}

/// The second pass's transcription fixes (2026-12-15), each with its
/// switch; `=0` restores the first port.
#[derive(Clone, Copy, Debug)]
pub struct Fixes {
    /// EVOVIEW_AI_HINT_CAP: pedals.brake_hint capped at 0.93 (20261209 AI
    /// car data loader at 0x1424cb86e: min(0.93, hint) when the global byte
    /// +0x160 is set, which its ctor FUN_14255f800 sets; 20260907's twin
    /// +0x1c8 is 0)
    pub hint_cap: bool,
    /// EVOVIEW_AI_BRAKE_SCALE: the capabilities' braking multiplier caps[7]
    /// = push x 0.9 for a car with a braking curve, push x 1.5 (global
    /// +0xd4) without (loader 0x1424cb90a..0x1424cb99b [0x14226ff51]), and
    /// the braking g's own sqrt(push) ([FUN_142475d10]) and payload grip
    /// ([FUN_1423b1740] p3 / p4)
    pub brake_scale: bool,
    /// EVOVIEW_AI_DECEL_CAP: the braking run's deceleration at most 2.1 x
    /// (front + rear wheel's brake force at full pedal) / mass ([FUN_14226cc70]
    /// local_14c = [FUN_1424034e0] / [FUN_142226990])
    pub decel_cap: bool,
    /// EVOVIEW_AI_LOCK_MU: the lock pedal from the tyre's peak friction at
    /// its load ([FUN_142403680] -> [FUN_14236e570] D(Fz)), not the car's
    /// low-speed lateral g
    pub lock_mu: bool,
    /// EVOVIEW_AI_HERMITE: the steering aims at a point on the cubic
    /// Hermite curve from the car (along its velocity, turned on by the
    /// yaw rate x 0.443 s) to the look-ahead point (along the line), at t =
    /// 0.666, with a slow pull back toward the line ([FUN_14226e440] ->
    /// [FUN_1423b26d0], 20261209 FUN_142664cd0; tangent scales 0.45 /
    /// 1 / 0.45; direction from [FUN_1424781e0]) - not the look-ahead
    /// point itself
    pub hermite: bool,
    /// EVOVIEW_AI_AIM_EDGE: that aim kept inside the track's edge less half
    /// the car's width ([FUN_14226e440], DAT_145c94400 = 1: the aim's
    /// nearest line point, its payload's side widths, the excess pushed back
    /// along up x tangent)
    pub aim_edge: bool,
    /// EVOVIEW_AI_RAW_LINE: the AI drives the ideal line as the file has it
    /// (the game's spline, the one its payloads describe), not evoview's
    /// line moved off grass and walls for its own line driver
    pub raw_line: bool,
    /// EVOVIEW_AI_GAS_GAIN: the throttle's gain 1.5 / the traction ratio
    /// ([FUN_142274df0] -> [FUN_142403f50]: full-throttle drive force over
    /// the driven tyres' grip)
    pub gas_gain: bool,
    /// EVOVIEW_AI_GAS_SLIP=1 (off by default): that gain also / the largest
    /// wheel slip when over 1.5 (car+0x8e28..0x8e40: each wheel's +0x3c8
    /// smoothed at dt x 8 - taken here as the tyre's normalised slip, an
    /// identification not checked in the exe)
    pub gas_slip: bool,
    /// its own gears (aigear.rs), not the car's auto-shifter
    pub gears: bool,
    /// the game's help for its AI's tyres (`ai_grip`)
    pub grip: bool,
    /// EVOVIEW_AI_PAY_RADIUS: the line's own per-point radius (payload f2,
    /// capped at 9999 m) instead of the three-point circle, as the
    /// 20261209 reference lap FUN_1426748a0 builds its corner speeds
    pub pay_radius: bool,
    /// EVOVIEW_AI_SLIP_CAP: the 20261209 drive's wheelspin cap on the gas
    /// (FUN_1424d06a0 0x1424d0944..0x1424d0c7c, 0x1424d271c..): per axle
    /// the load-weighted mean of each tyre's relaxed slip ratio (tyre+0x3b0)
    /// x v / max(v, 10), clamped 0..1, smoothed with a 20 ms rise / 80 ms
    /// fall (AI +0xc60 front / +0xc64 rear); the driven axle's (the larger
    /// on AWD) over 0.06 caps the gas at clamp01(1 - (s - 0.06) x 30)
    pub slip_cap: bool,
    /// EVOVIEW_AI_GAS_TYRES: no more gas than the driven tyres have grip for
    /// beside the corner's
    pub gas_tyres: bool,
    /// EVOVIEW_AI_YAW: the 20261209 steering's yaw-rate term (FUN_1424cc2a0,
    /// on while the global byte +0x1d4 = 1, which the ctor FUN_14255f800
    /// sets), added to the PID's output: the yaw rate of the arc from the
    /// axles' midpoint through the look-ahead point (2 v lat / d^2) less
    /// the car's, times L / v + front_slip_deg_per_g (rad) x v / (g x the
    /// load factor), clamped to the road-wheel lock, faded in over 10..20
    /// m/s
    pub yaw: bool,
    /// EVOVIEW_AI_NO_RATE: the 20261209 steering limiter (FUN_1424c85d0) has
    /// no per-tick rate limit (20260907 [FUN_142278940]: 0.3 / (0.028 W) a
    /// tick); its clamp starts at 0.9 and opens toward 1.0 at 0.11 / s while
    /// the steer stays on one side
    pub no_rate: bool,
    /// EVOVIEW_AI_GAS_FF: the throttle's feedforward, the throttle that
    /// holds the present speed against the drag (20261209 FUN_142693250,
    /// 20260907 [FUN_1424018a0] added in [FUN_142274df0]), added to the
    /// speed-error term
    pub gas_ff: bool,
    /// EVOVIEW_AI_SS_FF: how much of the 20261209 steady-state steering term.
    /// ⚠ OURS: an AC1 car, whose slip angles per g are guessed from its class
    /// (`CarAi::guessed`), takes 0.6 to 108 km/h and less and less to 216, with
    /// the curve that ends short (`ss_line` off): all of it, or that curve put
    /// right, spins the Abarth 595s out of slow corners.
    /// The term
    /// (FUN_1424c9e10, added to the target in FUN_1424c6b40): the bicycle
    /// model's steer for the line's curvature (wheelbase x curvature + the
    /// front slip angle - the rear's), less the aim angle a car on the line
    /// would already see, so the aim term only corrects the error
    pub ss_ff: f32,
    /// EVOVIEW_AI_PLAN: it drives the game's race plan (aiplan.rs); =0: the
    /// line, or the line moved over as a whole
    pub plan: bool,
    /// EVOVIEW_AI_LAUNCH: the game's standing start (ailaunch.rs); =0: from
    /// idle, the car's auto-clutch lets the clutch out
    pub launch: bool,
    /// EVOVIEW_AI_SS_LINE: that term's aim curve ends at the line's look-ahead
    /// point, as the aim's own does (=0: at the aim itself, 0.666 of the way
    /// there: an angle too small, so the car turned in early)
    pub ss_line: bool,
    /// EVOVIEW_AI_SLIP_BRAKE: the 20261209 drive's limit on the brake pedal
    /// by how far the tyres slip, see `BrakeLimit`
    pub slip_brake: bool,
    /// EVOVIEW_AI_LIFT: ⚠ OURS: how much of the gas goes for each degree the
    /// steering asks past the front tyres' peak (the game's plan would start
    /// anew from a car that runs wide; there is none here). 0: none
    pub lift: f32,
}

pub fn fixes() -> Fixes {
    static F: std::sync::OnceLock<Fixes> = std::sync::OnceLock::new();
    *F.get_or_init(|| {
        let on = |k: &str, dflt: bool| crate::envc::var(k).map_or(dflt, |v| v != "0");
        Fixes {
            hint_cap: on("EVOVIEW_AI_HINT_CAP", true),
            brake_scale: on("EVOVIEW_AI_BRAKE_SCALE", true),
            decel_cap: on("EVOVIEW_AI_DECEL_CAP", true),
            lock_mu: on("EVOVIEW_AI_LOCK_MU", true),
            hermite: on("EVOVIEW_AI_HERMITE", true),
            aim_edge: on("EVOVIEW_AI_AIM_EDGE", true),
            raw_line: on("EVOVIEW_AI_RAW_LINE", true),
            gas_gain: on("EVOVIEW_AI_GAS_GAIN", true),
            gas_slip: on("EVOVIEW_AI_GAS_SLIP", false),
            gears: on("EVOVIEW_AI_GEARS", true),
            grip: on("EVOVIEW_AI_GRIP", true),
            pay_radius: on("EVOVIEW_AI_PAY_RADIUS", false),
            slip_cap: on("EVOVIEW_AI_SLIP_CAP", true),
            gas_tyres: on("EVOVIEW_AI_GAS_TYRES", true),
            yaw: on("EVOVIEW_AI_YAW", true),
            no_rate: on("EVOVIEW_AI_NO_RATE", true),
            gas_ff: on("EVOVIEW_AI_GAS_FF", true),
            ss_ff: crate::envc::var("EVOVIEW_AI_SS_FF").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0),
            plan: on("EVOVIEW_AI_PLAN", true),
            launch: on("EVOVIEW_AI_LAUNCH", true),
            ss_line: on("EVOVIEW_AI_SS_LINE", true),
            slip_brake: on("EVOVIEW_AI_SLIP_BRAKE", true),
            lift: crate::envc::var("EVOVIEW_AI_LIFT").ok().and_then(|v| v.parse().ok()).unwrap_or(0.15),
        }
    })
}

/// FUN_142b4f260 [FUN_14287d7e0]: the speed on radius `r` with lateral grip
/// `mu` (g) and the road's camber (rad): sqrt(R g (tan camber + mu)), 0 when
/// the sum is not positive.
pub fn corner_speed(r: f32, mu: f32, camber: f32) -> f32 {
    let s = camber.tan() + mu;
    if s <= 0.0 { 0.0 } else { (r * G * s).sqrt() }
}

/// [FUN_14287d770]: the lateral g a speed asks for on radius `r`, less the
/// camber's share.
pub fn lat_used(r: f32, v: f32, camber: f32) -> f32 {
    v * v / r / G - camber.tan()
}

/// FUN_1424b66a0 [FUN_1424771c0]: a speed scaled by the push (0.8..1):
/// v sqrt(push^1.7 x global +0x74).
pub fn push_speed(v: f32, push: f32, k: f32) -> f32 {
    let f = push.powf(PUSH_GAMMA) * k;
    f.max(0.0).sqrt() * v
}

/// [FUN_1424776f0]: 1 / (0.028 W), W the road-wheel lock in degrees.
pub fn steer_k(lock_deg: f32) -> f32 {
    (1.0 / (lock_deg * 0.028)).abs()
}

/// [FUN_14233fa20]'s point spacing: 8..20 m, wider on wider corners
/// (`r_payload` the spline's own radius there, `offset` the car's lateral).
pub fn radius_spacing(r_payload: f32, offset: f32) -> f32 {
    ((r_payload / ((offset * 0.45).abs() + 1.0) - 20.0) / 55.0).clamp(0.0, 1.0) * 12.0 + 8.0
}

/// [FUN_14233fa20]: the circle through three points, in the ground plane;
/// 10000 m when they are in line.
pub fn circum_radius(p1: Vec3, p2: Vec3, p3: Vec3) -> f32 {
    let a = glam::Vec2::new(p1.x - p2.x, p1.z - p2.z);
    let b = glam::Vec2::new(p3.x - p2.x, p3.z - p2.z);
    let (la, lb) = (a.length(), b.length());
    if la < 1e-4 || lb < 1e-4 {
        return 10000.0;
    }
    let c = (a.dot(b) / (la * lb)).clamp(-1.0, 1.0);
    let s = (std::f32::consts::PI - c.acos()).sin();
    let chord = glam::Vec2::new(p3.x - p1.x, p3.z - p1.z).length();
    if s.abs() < 1e-6 { 10000.0 } else { (chord / (2.0 * s)).min(10000.0) }
}

/// [FUN_14226e440]: the steering target for a car at `pos` facing `fwd`
/// (`left` its left) toward line point `at`: asin of the point's sideways
/// share in the car's frame (+ = left), x 7 / (0.028 W).
pub fn steer_target(pos: Vec3, fwd: Vec3, left: Vec3, at: Vec3, lock_deg: f32) -> f32 {
    let p = at - pos;
    let (x, z) = (p.dot(left), p.dot(fwd));
    let bearing = (x / (x * x + z * z).sqrt().max(1e-3)).clamp(-1.0, 1.0).asin();
    bearing * steer_k(lock_deg) * STEER_K
}

/// G+0x94 [G+0x90]: where on the aim curve the steering looks (0.666)
pub const HERMITE_T: f32 = 0.666;
/// G+0x98 [G+0x94]: the car end's tangent scale (0.45; the line end 1 / 0.45)
pub const HERMITE_K: f32 = 0.45;

/// [FUN_1423b26d0] (20261209 FUN_142664cd0): the cubic Hermite point at `t`
/// from `p0` (tangent `t0` x k x `dist`) to `p1` (tangent `t1` / k x `dist`).
pub fn hermite(p0: Vec3, p1: Vec3, t0: Vec3, t1: Vec3, dist: f32, t: f32, k: f32) -> Vec3 {
    let (t2, t3) = (t * t, t * t * t);
    let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let h01 = 3.0 * t2 - 2.0 * t3;
    let h10 = t3 - 2.0 * t2 + t;
    let h11 = t3 - t2;
    p0 * h00 + p1 * h01 + t0.normalize_or_zero() * (k * dist * h10) + t1.normalize_or_zero() * (dist / k * h11)
}

/// The PID [FUN_1427659e0]: err = set - measured; i += err dt; out = kp err
/// + ki i + kd (err - prev) / dt; a NaN resets it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Pid {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub i: f32,
    pub prev: f32,
    /// the rate's time constant (+0x10; 0: as it comes) and the smoothed rate
    pub tau: f32,
    pub rate: f32,
}

impl Pid {
    pub fn step(&mut self, set: f32, meas: f32, dt: f32) -> f32 {
        let err = set - meas;
        self.i += err * dt;
        let mut d = if dt > 0.0 { (err - self.prev) / dt } else { 0.0 };
        if self.tau > 0.0 {
            // FUN_142a2eeb0
            d = (1.0 - (-dt / self.tau).exp()) * (d - self.rate) + self.rate;
            self.rate = d;
        }
        self.prev = err;
        let out = self.kp * err + self.ki * self.i + self.kd * d;
        if out.is_finite() { out } else { self.reset(); 0.0 }
    }
    pub fn reset(&mut self) {
        self.i = 0.0;
        self.prev = 0.0;
        self.rate = 0.0;
    }
}

/// The steering's slip window ([FUN_142278940], above 30
/// km/h): the front tyre's slip `alpha_deg` (+ along the steer) within
/// 1.05 x its peak `peak_deg` either side, k = 1 / (0.028 W^2) per degree,
/// around the last tick's steer. Returns (lo, hi).
pub fn slip_window(prev: f32, alpha_deg: f32, peak_deg: f32, lock_deg: f32) -> (f32, f32) {
    let k = steer_k(lock_deg) / lock_deg.max(1e-3);
    let p = peak_deg * 1.05;
    // the game's slip is signed against the steer: lo = (a - p) k + prev,
    // hi = (a + p) k + prev with a = -alpha
    (prev + (-alpha_deg - p) * k, prev + (-alpha_deg + p) * k)
}

/// The same window as the 20261209 limiter has it (FUN_1424c85d0): round the
/// wheel's own angle `wheel_deg` and by the lock itself, (wheel - alpha +-
/// 1.05 peak) / W. The older one's 1 / (0.028 W^2) corrects by more than the
/// error under 36 degrees of lock and grows each tick under 18: the 296 GT3
/// (16.8), the F2004 (16) and every AC1 car like them went from stop to stop
/// and off at the first corner.
pub fn slip_window_dec(wheel_deg: f32, alpha_deg: f32, peak_deg: f32, lock_deg: f32) -> (f32, f32) {
    let (w, p) = (lock_deg.max(1e-3), peak_deg * 1.05);
    ((wheel_deg - alpha_deg - p) / w, (wheel_deg - alpha_deg + p) / w)
}

/// FUN_1424d06a0 (0x1424d0944..0x1424d0c7c): one axle's wheelspin, the
/// tyres' relaxed slip ratios `sr` (tyre+0x3b0; + = spinning) x v / max(v,
/// 10), each clamped 0..1 (not finite: 0), weighted by the loads `fz`
/// (tyre+0x398) - the larger of the two when the loads sum to 1 N or less.
pub fn axle_slip(fz: [f32; 2], sr: [f32; 2], v: f32) -> f32 {
    let vf = v / v.max(10.0);
    let b = |s: f32| if (s * vf).is_finite() { (s * vf).clamp(0.0, 1.0) } else { 0.0 };
    let (fa, fb) = (fz[0].max(0.0), fz[1].max(0.0));
    if fa + fb <= 1.0 { b(sr[0]).max(b(sr[1])) } else { (fa * b(sr[0]) + fb * b(sr[1])) / (fa + fb) }
}

/// FUN_1424d06a0's smoothing of the AI's wheel quantities (+0xc50..+0xc64):
/// toward a larger value at 1 - exp(-dt / 0.02), a smaller at 1 - exp(-dt /
/// 0.08).
pub fn slip_smooth(old: f32, new: f32, dt: f32) -> f32 {
    let tau = if old < new { 0.02 } else { 0.08 };
    old + (1.0 - (-dt / tau).exp()) * (new - old)
}

/// FUN_1424d06a0 (0x1424d271c..): the gas cap from the driven axle's
/// smoothed wheelspin `s`: clamp01(1 - (s - 0.06) x 30) past 0.06
/// (DAT_14603581c, DAT_143481074).
pub fn slip_gas_cap(s: f32) -> f32 {
    if s - 0.06 > 0.0 { (1.0 - (s - 0.06) * 30.0).clamp(0.0, 1.0) } else { 1.0 }
}

/// FUN_1424d06a0 (0x1424d0cfe.., 0x1424d271c..): one axle's locking, the
/// tyres' relaxed slip ratios `sr` (- = locking) clamped 0..1, the lighter
/// wheel's counting for its share of the axle's mean load, the larger one.
pub fn axle_lock(fz: [f32; 2], sr: [f32; 2]) -> f32 {
    let f = [fz[0].max(0.0), fz[1].max(0.0)];
    let mean = (f[0] + f[1]) * 0.5;
    if mean <= 0.5 {
        return 0.0;
    }
    (0..2).map(|k| (f[k] / mean).min(1.0) * (-sr[k]).max(0.0).min(1.0)).fold(0.0, f32::max)
}

/// FUN_1424d06a0's limit on the brake pedal (AI +0xc70, +0xc74): the AI's own
/// ABS. The slip it brakes to is 0.15 in a car with its ABS on, else 0.09
/// less up to 0.3 of that for the share of the grip the corner takes.
#[derive(Clone, Copy, Debug)]
pub struct BrakeLimit {
    cap: f32,
    p: f32,
}

impl Default for BrakeLimit {
    fn default() -> Self {
        BrakeLimit { cap: 1.0, p: 0.0 }
    }
}

impl BrakeLimit {
    /// `lock` the larger of the axles' `axle_lock`, `corner` the lateral g
    /// over what the car has, `abs` on and working, `pedal` the last tick's.
    pub fn step(&mut self, lock: f32, v: f32, corner: f32, abs: (bool, bool), pedal: f32, dt: f32) -> f32 {
        let to = if abs.0 { 0.15 } else { (1.0 - corner.clamp(0.0, 1.0) * 0.3) * 0.09 };
        let mut e = lock / to.max(0.005) * ((v - 2.0) / 3.0).clamp(0.0, 1.0);
        if abs.1 {
            e = e.min(1.0);
        }
        let e = (e - 1.0).min(1.0);
        self.cap = if e <= 0.0 || pedal <= 0.0 {
            self.cap + (-e).max(0.0) * 15.0 * dt
        } else {
            (pedal + self.p).min(self.cap) - e * 30.0 * dt
        }
        .clamp(0.0, 1.0);
        self.p = e.max(0.0) * 0.3;
        (self.cap - self.p).clamp(0.0, 1.0)
    }
}

/// The most of `ai_grip`: 1 + the settings' 0.2 (G+0x78); the car's own
/// ultra_grip (.aicardata f6) if it is less - none has one, and then it is 1.3.
pub const AI_GRIP: f32 = 1.2;

/// The end of FUN_1424d06a0 (0x1424d2cfe..0x1424d2eb0): what the game's AI has
/// its tyres' sideways force multiplied by. All of it on the brakes and at or
/// over the target speed, half with less than three wheels `on` the ground;
/// 1.001 below the target and in the first 5 s of a race - which still takes the
/// slide's loss of grip away (over 1: SCTM p[11]).
pub fn ai_grip(most: f32, v: f32, target: f32, braking: bool, on: usize, start: bool) -> f32 {
    let most = if most > 0.0 { most.min(AI_GRIP) } else { AI_GRIP };
    if start || v < target && !braking {
        1.001
    } else if on < 3 {
        (most + 1.0) * 0.5
    } else {
        most
    }
}

/// The tyres' help from `was` to `now`: up at once, down over 0.2 s. ⚠ OURS: the
/// game takes it away in one step as the brakes come off in a corner; evoview's
/// cars then step out (Imola's top chicane: Mustang GT3 38 degrees, 17 with this,
/// R8 LMS GT2 25 and 12).
fn fade_grip(was: f32, now: f32, dt: f32) -> f32 {
    if now >= was { now } else { now + (was - now) * (-dt / 0.2).exp() }
}

/// FUN_1424cc2a0: the steering's yaw-rate term, a fraction of the lock (+
/// toward `lat` > 0). `v` the speed (m/s), `lat` / `d2` the look-ahead
/// point's offset across the velocity from the axles' midpoint and its
/// squared distance (ground plane), `r_plan` the yaw rate the line's own
/// curvature asks (v x its heading change over 4 m / 4 m; used when d2 <= 1
/// m^2), `r` the car's yaw rate (same sign as `lat`), `wb` the wheelbase,
/// `fslip` steer.front_slip_deg_per_g, `lf` the smoothed load factor (sum
/// Fz / m g, floored 0.1), `lock_deg` the road-wheel lock (steer lock /
/// ratio).
/// 20261209 FUN_1424c9e10 (the steady-state term, in target units), all
/// angles + = left: `kappa` the line's curvature at the car (1/m; not the
/// one ahead, which only the front's slip angle `af` looks at), `wb` the
/// axles' distance, `df` the car's origin to the front axle, `theta` the
/// aim curve's angle at the line point seen along the line, `ar` the
/// smoothed rear slip angle and `af` the front's (rad), `kp` the steer PID's
/// gain, `kfac` the target's gain on the aim angle. (`kappa`'s and the
/// angles' signs are opposite in the game, whose steer is -PID.)
/// ((wb k + af - ar) x 57.2958 / (kp W) - kfac (theta + (wb - df) k - ar))
/// x clamp01((v - 10) / 10).
#[allow(clippy::too_many_arguments)]
pub fn ss_term(v: f32, kappa: f32, wb: f32, df: f32, theta: f32, ar: f32, af: f32, lock_deg: f32, kp: f32, kfac: f32) -> f32 {
    let blend = ((v - 10.0) / 10.0).clamp(0.0, 1.0);
    let w = kp * lock_deg;
    if !(v > 1.0 && w > 0.0) {
        return 0.0;
    }
    ((wb * kappa + af - ar) * 57.2958 / w - kfac * (theta + (wb - df) * kappa - ar)) * blend
}

/// FUN_1424c9e10's slip angles for curvature `kappa` at `v`: the gradient
/// (deg / g, steer.front_slip_deg_per_g / rear_slip_deg_per_g) x 0.017453 /
/// (max(0.1, load factor) x 9.806) x v^2 k, within +-the tyre's peak.
pub fn ss_slip(grad: f32, lf: f32, v: f32, kappa: f32, peak: f32) -> f32 {
    let g = 0.017453 * grad / (lf.max(0.1) * G);
    (g * v * v * kappa).max(-peak).min(peak)
}

#[allow(clippy::too_many_arguments)]
pub fn yaw_term(v: f32, lat: f32, d2: f32, r_plan: f32, r: f32, wb: f32, fslip: f32, lf: f32, lock_deg: f32) -> f32 {
    let blend = ((v - 10.0) / 10.0).clamp(0.0, 1.0);
    if blend <= 0.0 || lock_deg <= 0.0 {
        return 0.0;
    }
    let r_des = if d2 > 1.0 && v > 1.0 { lat * (v + v) / d2 } else { r_plan };
    let lock = lock_deg * 0.017453;
    let d = ((wb / v + (0.017453 * fslip) / (lf.max(0.1) * G) * v) * (r_des - r)).clamp(-lock, lock);
    d * 57.2958 / lock_deg * blend
}

/// A car's .aicardata (AiCarData) as the AI reads it
/// (AICarDataCapabilities, [the ctor at str__can_t_create_AICarDataCapabilities_impl
/// 0x1423b06e0]).
#[derive(Clone, Debug, Default)]
pub struct CarAi {
    /// physics_hints lateral g at the low / high speed plateau starts
    pub lat_lo: f32,
    pub lat_hi: f32,
    /// acceleration_G_braking (g)
    pub brake_g: f32,
    /// tyres_hint (1 when absent)
    pub tyres_hint: f32,
    /// pedals.brake_hint, else 0.7
    pub brake_mult: f32,
    /// the .aicardata had a brake_hint
    pub hint: bool,
    /// steer.steer_gain, else 1
    pub steer_gain: f32,
    /// steer.front_slip_deg_per_g / rear_slip_deg_per_g when both are
    /// positive, else 3.65 / 2.41 (20261209 loader 0x1424cb88f..0x1424cb904,
    /// AI +0xb58 / +0xb5c)
    pub front_slip: f32,
    pub rear_slip: f32,
    /// those two are a guess
    pub guessed: bool,
    /// acc_lateral_curve / acc_braking_curve (m/s against m/s^2)
    pub lat_curve: Vec<(f32, f32)>,
    pub brake_curve: Vec<(f32, f32)>,
    /// ultra_grip: the most `ai_grip` gives its tyres (0: `AI_GRIP`)
    pub ultra: f32,
    /// a car steered by its script that goes round by itself (aislide.rs)
    pub loose: bool,
    /// a car steered by its script, with the nose into the corner (aislide.rs)
    pub slides: bool,
    /// ⚠ OURS: what the car holds on evoview's pad, where that is less than
    /// its data says (EVOVIEW_AI_MEASURE=0: the data alone, as the game)
    pub held: Option<Box<CarAi>>,
}

impl CarAi {
    /// The game's fallback when a car has no data: GT-ish numbers.
    pub fn fallback() -> CarAi {
        CarAi { lat_lo: 1.2, lat_hi: 1.2, brake_g: 1.2, tyres_hint: 1.0, brake_mult: 0.7, steer_gain: 1.0, front_slip: 3.65, rear_slip: 2.41, ..Default::default() }
    }

    pub fn parse(d: &[u8]) -> Option<CarAi> {
        use crate::proto::fields;
        let mut c = CarAi { tyres_hint: 1.0, brake_mult: 0.7, steer_gain: 1.0, front_slip: 3.65, rear_slip: 2.41, ..Default::default() };
        let (mut fs, mut rs) = (0.0f32, 0.0f32);
        let mut have = false;
        let curve = |a: usize, b: usize| -> Vec<(f32, f32)> {
            let mut out = Vec::new();
            fields(d, a, b, |f, v| {
                let (1, Some((x, y))) = (f, v.range()) else { return };
                let (mut t, mut val) = (0.0, 0.0);
                fields(d, x, y, |f2, v2| match f2 {
                    1 => t = v2.f32(),
                    10 => val = v2.f32(),
                    _ => {}
                });
                out.push((t, val));
            });
            out
        };
        fields(d, 0, d.len(), |f, v| {
            let Some((a, b)) = v.range() else { return };
            match f {
                2 => fields(d, a, b, |f2, v2| if f2 == 2 && v2.f32() > 0.0 {
                    c.brake_mult = v2.f32();
                    c.hint = true;
                }),
                4 => fields(d, a, b, |f2, v2| match f2 {
                    1 if v2.f32() > 0.0 => c.steer_gain = v2.f32(),
                    10 => fs = v2.f32(),
                    11 => rs = v2.f32(),
                    _ => {}
                }),
                5 => fields(d, a, b, |f2, v2| match (f2, v2.range()) {
                    (3, None) if v2.f32() > 0.0 => c.tyres_hint = v2.f32(),
                    (4 | 6, Some((x, y))) => fields(d, x, y, |f3, v3| if f3 == 1 {
                        have = true;
                        if f2 == 4 { c.lat_lo = v3.f32() } else { c.lat_hi = v3.f32() }
                    }),
                    (11, None) => c.brake_g = v2.f32(),
                    _ => {}
                }),
                16 => c.brake_curve = curve(a, b),
                17 => c.lat_curve = curve(a, b),
                _ => {}
            }
        });
        if fs > 0.0 && rs > 0.0 {
            (c.front_slip, c.rear_slip) = (fs, rs);
        }
        // the ctor refuses plateaus outside (0.3, 10] g
        (have && c.lat_lo > 0.3 && c.lat_hi > 0.3 && c.lat_lo <= 10.0 && c.lat_hi <= 10.0).then_some(c)
    }

    pub fn load(pkg: &std::path::Path, car: &str) -> Option<CarAi> {
        // an AC1 car's from its own data (EVOVIEW_AC1_AI=0: the fallback, as before)
        if crate::ac1::is_ac1(car) {
            if crate::envc::var("EVOVIEW_AC1_AI").is_ok_and(|v| v == "0") {
                return None;
            }
            return crate::ac1::ai::load(pkg, car);
        }
        let mut c = CarAi::own(pkg, car)?;
        if !crate::envc::var("EVOVIEW_AI_MEASURE").is_ok_and(|v| v == "0") {
            c.held = crate::ac1::ai::measured(pkg, car, if fixes().grip { AI_GRIP } else { 1.0 }).map(Box::new);
        }
        let plan = |f: &dyn Fn(f32) -> f32| [80.0f32, 140.0, 200.0, 260.0].map(|v| format!("{:.2}", f(v / 3.6))).join(" / ");
        println!("ai: {car}: at 80 / 140 / 200 / 260 km/h it plans to corner at {} g and to brake at {} g", plan(&|v| c.lat_g(v) * c.tyres_hint), plan(&|v| c.plan_decel(v, 1.0, 1.0, f32::INFINITY) / G));
        Some(c)
    }

    /// The car's own .aicardata, as the game reads it.
    pub fn own(pkg: &std::path::Path, car: &str) -> Option<CarAi> {
        let pre = format!("content\\cars\\{}\\data\\", car.to_lowercase());
        let p = crate::pkg::Package::open_filtered(pkg, &[&pre]).ok()?;
        let mut keys: Vec<&String> = p.by_path.keys().filter(|k| k.to_lowercase().starts_with(&pre) && k.ends_with(".aicardata")).collect();
        keys.sort();
        CarAi::parse(&p.read(*p.by_path.get(*keys.first()?)?))
    }

    /// FUN_142664550 [FUN_1423b1f50]: the lateral g at `v` m/s: the
    /// lateral curve x 0.89 (global DAT_145c964ac) when the car has one,
    /// else the low-speed plateau to 80 km/h, then toward the aero share
    /// (high / low) as ((v - 22.2) / 100)^1.5.
    pub fn lat_g(&self, v: f32) -> f32 {
        let own = self.lat_g_data(v);
        self.held.as_ref().map_or(own, |h| own.min(h.lat_g_data(v)))
    }

    fn lat_g_data(&self, v: f32) -> f32 {
        if !self.lat_curve.is_empty() {
            return curve_at(&self.lat_curve, v) / G * 0.89;
        }
        if v <= 22.222223 {
            return self.lat_lo;
        }
        let aero = self.lat_hi / self.lat_lo;
        (((v - 22.222223) / 100.0).powf(1.5) * (aero - 1.0) + 1.0) * self.lat_lo
    }

    /// [FUN_1423b1740]: the braking deceleration at `v`, m/s^2: the braking
    /// curve when there is one, else acceleration_G_braking (before
    /// `brake_k`).
    pub fn brake_decel(&self, v: f32) -> f32 {
        if !self.brake_curve.is_empty() {
            return curve_at(&self.brake_curve, v);
        }
        self.brake_g * G
    }

    /// [FUN_1423b1740]'s multipliers on `brake_decel` at push `push` and
    /// payload grip `grip`: sqrt(push) ([FUN_142475d10]) x caps[7] (push x
    /// 0.9 with a braking curve, push x 1.5 without) x grip. 1 with
    /// EVOVIEW_AI_BRAKE_SCALE=0.
    pub fn brake_k(&self, push: f32, grip: f32) -> f32 {
        if !fixes().brake_scale {
            return 1.0;
        }
        let caps7 = push * if self.brake_curve.is_empty() { 1.5 } else { 0.9 };
        push.max(0.0).sqrt() * caps7 * grip
    }

    /// The deceleration the AI plans on at `v`, m/s^2: `brake_decel` with its
    /// multipliers, on the brakes' `cap` at most.
    pub fn plan_decel(&self, v: f32, push: f32, grip: f32, cap: f32) -> f32 {
        let own = (self.brake_decel(v) * self.brake_k(push, grip)).min(cap) * self.brake_mult_eff();
        self.held.as_ref().map_or(own, |h| own.min(h.plan_decel(v, push, grip, f32::INFINITY)))
    }

    /// The brake multiplier +0x20: brake_hint (capped at 0.93, see
    /// `Fixes::hint_cap`) or 0.7.
    pub fn brake_mult_eff(&self) -> f32 {
        if self.hint && fixes().hint_cap { self.brake_mult.min(0.93) } else { self.brake_mult }
    }
}

/// A CurveDataEx read linearly between points, flat past its ends.
pub fn curve_at(c: &[(f32, f32)], t: f32) -> f32 {
    match c.iter().position(|p| p.0 > t) {
        None => c.last().map_or(0.0, |p| p.1),
        Some(0) => c[0].1,
        Some(i) => {
            let (a, b) = (c[i - 1], c[i]);
            a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0).max(1e-6)
        }
    }
}

/// The ideal line's per-point AISplinePayloadData: radius (f2), camber
/// (f7, rad), grade (f14), grip (f15).
#[derive(Clone, Debug, Default)]
pub struct Payload {
    pub radius: Vec<f32>,
    pub camber: Vec<f32>,
    pub grade: Vec<f32>,
    pub grip: Vec<f32>,
    /// the track's width either side of the line, floored at the recorded
    /// half car width (f24 on the up x tangent side, f25 the other; f3 / f4
    /// are the raw widths - the inside of a corner is the small one, < 0
    /// where the line runs over the kerb - and f27 / f28 repeat them)
    pub side_n: Vec<f32>,
    pub side_m: Vec<f32>,
    /// an AC1 track's: the car follows the line moved off the grass and the
    /// walls (trackdrive.rs `prepare`), not the line as recorded. Laguna
    /// Seca's runs a wheel over the inside of turn 2 every lap, a jolt that
    /// spun the M4 GT3 and the F2004 there
    pub moved: bool,
}

impl Payload {
    pub fn parse(d: &[u8]) -> Payload {
        use crate::proto::fields;
        let mut p = Payload::default();
        fields(d, 0, d.len(), |f, v| {
            let (2, Some((a, b))) = (f, v.range()) else { return };
            let (mut r, mut c, mut g, mut gr) = (0.0f32, 0.0f32, 0.0f32, 1.0f32);
            let (mut sn, mut sm, mut bn, mut bm) = (99.0f32, 99.0f32, f32::NAN, f32::NAN);
            fields(d, a, b, |f2, v2| match f2 {
                2 => r = v2.f32(),
                3 => sn = v2.f32(),
                4 => sm = v2.f32(),
                24 => bn = v2.f32(),
                25 => bm = v2.f32(),
                7 => c = v2.f32(),
                14 => g = v2.f32(),
                15 => gr = v2.f32(),
                _ => {}
            });
            p.radius.push(r.abs());
            p.camber.push(c);
            p.grade.push(g);
            p.grip.push(if gr > 0.0 { gr } else { 1.0 });
            p.side_n.push(if bn.is_nan() { sn } else { bn });
            p.side_m.push(if bm.is_nan() { sm } else { bm });
        });
        p
    }

    /// The road's width, m: the middle one of its points' (99 when the line
    /// does not say).
    pub fn width(&self) -> f32 {
        let mut w: Vec<f32> = self.side_n.iter().zip(&self.side_m).map(|(a, b)| a + b).collect();
        w.sort_by(f32::total_cmp);
        w.get(w.len() / 2).copied().unwrap_or(99.0)
    }

    /// The payloads of the line racing_line reads (same layout choice).
    pub fn load(pkg: &std::path::Path, track: &str) -> Option<Payload> {
        // an AC1 track's from its AI line and its road (EVOVIEW_AC1_LINE_AI=0:
        // none, evoview's line driver drives there, as before)
        if crate::ac1::is_ac1(track) {
            if crate::envc::var("EVOVIEW_AC1_LINE_AI").is_ok_and(|v| v == "0") {
                return None;
            }
            return crate::ac1::trackdata::load(track).ok()?.ai_payload();
        }
        let lay = crate::envc::var("EVOVIEW_LAYOUT").ok().map(|l| l.to_lowercase()).or_else(crate::load::loaded_layout);
        let f = lay.as_deref().and_then(|l| crate::trackdrive::ideal_line_file(pkg, track, Some(l)))
            .or_else(|| crate::trackdrive::ideal_line_file(pkg, track, None))?;
        Some(Payload::parse(&f.1))
    }
}

/// EVOVIEW_AI=game: the game's AI drives (else evoview's line driver).
pub fn game_ai_on() -> bool {
    crate::envc::var("EVOVIEW_AI").is_ok_and(|v| v == "game")
}

/// The race's AI opponents (race.rs) drive on the game's AI unless
/// EVOVIEW_AI=line (evoview's line driver, the old default). The pad / test
/// bots and the drive-test line driver keep `game_ai_on`.
pub fn race_game_ai() -> bool {
    !crate::envc::var("EVOVIEW_AI").is_ok_and(|v| v == "line")
}

/// The game's AI for one car.
pub struct GameAi {
    pub car: CarAi,
    pay: Payload,
    /// distance along the line at each point, and the line's length
    s: Vec<f32>,
    len: f32,
    /// the last point at or before each whole metre (`seg_at`)
    metre: Vec<u32>,
    /// the tyres' help now (`fade_grip`)
    help: f32,
    /// the line's direction at each point (`curve`)
    tan: Vec<Vec3>,
    /// the last nearest point
    i: usize,
    /// push (AIDriverEvo setSkills +0x24, 0.8..1; 1 = full strength)
    pub push: f32,
    pid: Pid,
    /// the last tick's steer (+0xa08 / +0xdf4)
    steer: f32,
    /// diagnostics: target speed, brake target (-1 none), distance to it
    pub dbg: [f32; 3],
    /// the braking run's deceleration cap, m/s^2 (`Fixes::decel_cap`)
    pub decel_cap: f32,
    /// the smoothed angular velocity (+0x288) and the aim's slow lateral
    /// pull (+0xfb0) (`Fixes::hermite`)
    w_s: Vec3,
    pull: f32,
    /// the wheels' smoothed normalised slip (car+0x8e28..) (`Fixes::gas_gain`)
    nd_s: [f32; 4],
    /// the axles' smoothed wheelspin (AI +0xc60 front / +0xc64 rear,
    /// `Fixes::slip_cap`), the load factor (+0xbdc, `Fixes::yaw`) and the
    /// steering clamp and its side (+0xb6c / +0xb70, `Fixes::no_rate`)
    slip_s: [f32; 2],
    lf: f32,
    lim: f32,
    lim_side: f32,
    /// FUN_1424c9e10's smoothed rear slip (+0xbd8) and output (+0xbe0)
    ss_ar: f32,
    ss_out: f32,
    /// diagnostics: the gas cap and the yaw term this tick
    pub dbg2: [f32; 2],
    /// EVOVIEW_GAMEAI_TRACE=<csv>: one row per tick (diagnostic only)
    trace: Option<std::io::BufWriter<std::fs::File>>,
    tick: u32,
    vprev: Vec3,
    /// race.rs: the lateral offset from the line the racecraft wants, m (+
    /// left; the game's corridor plan path, racecraft.rs), a speed cap
    /// (m/s; the rolling start, race.rs's own following) and the car ahead
    /// to slow for (distance to be at its speed by, its speed)
    pub lat: f32,
    pub cap: f32,
    pub ahead: Option<(f32, f32)>,
    /// the stretches the other cars take, the plan and what is left of the
    /// steering target's jump to it (+0xb88, +0xb90) (`Fixes::plan`)
    pub gates: Vec<crate::aiplan::Gate>,
    plan: crate::aiplan::Plan,
    jump: (f32, f32),
    /// a race start under way, and the grid gas' sum (`Fixes::launch`)
    launch: Option<crate::ailaunch::Launch>,
    /// its changes down in the braking under way (`Fixes::gears`)
    down: crate::aigear::Down,
    grid_i: f32,
    /// the driven tyres' smoothed slip, 1 the peak (+0xf50)
    nd_d: [f32; 4],
    /// how far ahead the braking run looks, m
    reach: f32,
    slide: crate::aislide::Slide,
    /// the limit on the brake pedal and the last tick's (`Fixes::slip_brake`)
    brk: BrakeLimit,
    pedal: f32,
}

/// The race opponents' racecraft on the game's AI (2026-12-15, branch
/// parity-aipass); each `=0` restores the earlier behaviour.
#[derive(Clone, Copy, Debug)]
pub struct Race {
    /// EVOVIEW_AI_OFFSET: the game AI steers along the line moved sideways by
    /// race.rs's offset (passing, room for a car alongside; the game drives
    /// its corridor plan's path, FUN_1424d85d0 -> FUN_1424cca80), and its
    /// three-point radius is taken through the moved points ([FUN_14233fa20]
    /// reads the points with the offset). =0: the line itself
    pub offset: bool,
    /// EVOVIEW_AI_FOLLOW: race.rs's speed cap and car ahead go into the game
    /// AI's own target speed and braking (the 20260907 braking run takes a
    /// slower car's speed as a target, +0xabc); =0: the line driver's
    /// pedals mixed in over the cap
    pub follow: bool,
    /// EVOVIEW_AI_RACECRAFT: the game-AI cars class the cars round them
    /// (racecraft.rs, FUN_1427923b0) instead of race.rs's own rules
    pub racecraft: bool,
}

pub fn race_fixes() -> Race {
    static F: std::sync::OnceLock<Race> = std::sync::OnceLock::new();
    *F.get_or_init(|| {
        let on = |k: &str| crate::envc::var(k).map_or(true, |v| v != "0");
        Race { offset: on("EVOVIEW_AI_OFFSET"), follow: on("EVOVIEW_AI_FOLLOW"), racecraft: on("EVOVIEW_AI_RACECRAFT") }
    })
}

impl GameAi {
    pub fn new(car: CarAi, pay: Payload) -> GameAi {
        let push = crate::envc::var("EVOVIEW_AI_PUSH").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1.0).clamp(0.8, 1.0);
        let slide = crate::aislide::Slide::new(car.loose);
        let mut car = car;
        if car.slides {
            // a narrow road leaves no room for a slide that grows
            let k = crate::aislide::for_room(pay.width());
            for p in car.lat_curve.iter_mut().chain(car.brake_curve.iter_mut()) {
                p.1 *= k;
            }
            println!("ai: a road {:.1} m wide: {:.0} % of the pace a slide holds", pay.width(), k * 100.0);
        }
        GameAi { car, pay, s: Vec::new(), len: 0.0, metre: Vec::new(), tan: Vec::new(), help: 0.0, i: 0, push, pid: Pid { kp: STEER_KP, kd: STEER_KD, tau: STEER_TAU, ..Default::default() }, steer: 0.0, dbg: [0.0; 3], decel_cap: f32::INFINITY, w_s: Vec3::ZERO, pull: 0.0, nd_s: [0.0; 4], slip_s: [0.0; 2], lf: 1.0, lim: 0.9, lim_side: 0.0, ss_ar: 0.0, ss_out: 0.0, dbg2: [1.0, 0.0], trace: Self::trace_open(), tick: 0, vprev: Vec3::ZERO, lat: 0.0, cap: f32::INFINITY, ahead: None, gates: Vec::new(), plan: Default::default(), jump: (0.0, 0.0), launch: None, down: crate::aigear::Down::OFF, grid_i: 0.0, nd_d: [0.0; 4], reach: 300.0, slide, brk: BrakeLimit::default(), pedal: 0.0 }
    }

    fn trace_open() -> Option<std::io::BufWriter<std::fs::File>> {
        use std::io::Write;
        let p = crate::envc::var("EVOVIEW_GAMEAI_TRACE").ok().filter(|p| !p.is_empty())?;
        let mut f = std::io::BufWriter::new(std::fs::File::create(p).ok()?);
        let _ = writeln!(f, "tick,d,vkmh,vt_kmh,vb_kmh,db,excess,brake,gas,steer,r3,rpay,rpay_min60,ax_g,ay_g,beta,off,lockp,brk_app,thr_app,cap,yaw,slip_f,slip_r,ss,sr0,sr1,sr2,sr3,gear,rpm,clutch");
        Some(f)
    }

    /// From the package: the car's .aicardata (a GT fallback without one)
    /// and the track's line payloads.
    pub fn load(pkg: &std::path::Path, track: &str, car: &str) -> Option<GameAi> {
        Self::load_all(pkg, track, &[car]).pop()
    }

    /// `load` for a grid: the track's payloads and each model's figures read
    /// (an AC1 car's measured on a pad) once. None of them without payloads.
    pub fn load_all(pkg: &std::path::Path, track: &str, cars: &[&str]) -> Vec<GameAi> {
        let Some(pay) = Payload::load(pkg, track) else { return Vec::new() };
        let mut known: Vec<(&str, CarAi)> = Vec::new();
        cars.iter().map(|&car| {
            let c = match known.iter().find(|k| k.0 == car) {
                Some(k) => k.1.clone(),
                None => {
                    let c = CarAi::load(pkg, car).unwrap_or_else(|| {
                        println!("ai: no usable .aicardata for {car}; fallback hints");
                        CarAi::fallback()
                    });
                    known.push((car, c.clone()));
                    c
                }
            };
            GameAi::new(c, pay.clone())
        }).collect()
    }

    fn index(&mut self, line: &[Vec3]) {
        if self.s.len() == line.len() {
            return;
        }
        self.s.clear();
        let mut d = 0.0;
        for k in 0..line.len() {
            self.s.push(d);
            d += line[k].distance(line[(k + 1) % line.len()]);
        }
        self.len = d;
        // each point's direction: the two pieces beside it, the nearer the more
        let n = line.len();
        self.tan = (0..n).map(|k| {
            let (a, b) = (line[k] - line[(k + n - 1) % n], line[(k + 1) % n] - line[k]);
            let (la, lb) = (a.length(), b.length());
            if la < 1e-3 || lb < 1e-3 { (a + b).normalize_or_zero() } else { (a * (lb / la) + b * (la / lb)).normalize_or_zero() }
        }).collect();
        let mut j = 0;
        self.metre = (0..=d as usize).map(|m| {
            while j + 1 < self.s.len() && self.s[j + 1] <= m as f32 {
                j += 1;
            }
            j as u32
        }).collect();
    }

    /// The point at or before distance `d` (0..len): read off the metre
    /// index, some hundred times a car a step.
    fn seg_at(&self, d: f32) -> usize {
        if let Some(&j) = self.metre.get(d as usize) {
            let mut j = j as usize;
            while self.s.get(j + 1).map_or(false, |&x| x <= d) {
                j += 1;
            }
            // (on a point: as searched for, there may be two in one place)
            if self.s[j] < d {
                return j;
            }
        }
        match self.s.binary_search_by(|x| x.total_cmp(&d)) {
            Ok(j) => j,
            Err(j) => j.saturating_sub(1),
        }
    }

    /// The payload index for line point `j` (a payload list of another
    /// length is read by fraction).
    fn pj(&self, j: usize, n: usize) -> usize {
        let m = self.pay.radius.len();
        if m == n { j } else { (j * m / n.max(1)).min(m.saturating_sub(1)) }
    }

    /// The line at distance `d` (wrapped): point, segment index, fraction.
    fn at(&self, line: &[Vec3], d: f32) -> (Vec3, usize, f32) {
        let d = d.rem_euclid(self.len.max(1e-3));
        let j = self.seg_at(d);
        let n = line.len();
        let seg = self.s.get(j + 1).copied().unwrap_or(self.len) - self.s[j];
        let f = if seg > 1e-6 { (d - self.s[j]) / seg } else { 0.0 };
        (line[j].lerp(line[(j + 1) % n], f), j, f)
    }

    /// The curve through the line's points at `d` and its direction, both
    /// without a step anywhere: the game's plan has its place off a spline and
    /// its direction between the points' own (FUN_1427369b0). Off the straight
    /// pieces the steering's terms jumped at every point, ten times a second.
    fn curve(&self, line: &[Vec3], d: f32) -> (Vec3, Vec3) {
        let (p, j, f) = self.at(line, d);
        let k = (j + 1) % line.len();
        let (Some(&ta), Some(&tb)) = (self.tan.get(j), self.tan.get(k)) else { return (p, Vec3::ZERO) };
        let l = line[j].distance(line[k]);
        let g = 1.0 - f;
        // (the cubic less its chord)
        let off = ta * (l * f * g * g) - tb * (l * f * f * g) + (line[k] - line[j]) * (f * g * (f - g));
        (p + off, ta.lerp(tb, f).normalize_or_zero())
    }

    /// The line's left (horizontal unit) at distance `d`.
    fn left_at(&self, line: &[Vec3], d: f32) -> Vec3 {
        let t = self.curve(line, d).1;
        Vec3::Y.cross(Vec3::new(t.x, 0.0, t.z)).normalize_or_zero()
    }

    /// How far beside the line it means to be at `d`: the plan's offset, or
    /// the racecraft's.
    fn lat_at(&self, d: f32) -> f32 {
        if self.plan.is_empty() { return self.lat }
        let q = self.plan.offset(d);
        if q.abs() < 1e-3 { 0.0 } else { q }
    }

    /// The line at `d` moved sideways by that.
    fn atl(&self, line: &[Vec3], d: f32) -> Vec3 {
        let p = self.curve(line, d).0;
        let q = self.lat_at(d);
        if q == 0.0 { p } else { p + self.left_at(line, d) * q }
    }

    /// The way it goes at `d`: the plan's direction, or the line's (moved as a
    /// whole it has the same).
    fn way(&self, line: &[Vec3], d: f32) -> Vec3 {
        let t = self.curve(line, d).1;
        if self.plan.is_empty() { return t }
        // (over a node's length: its slope without a step)
        let s = crate::aiplan::STEP;
        let slope = (self.plan.offset(d + 0.5 * s) - self.plan.offset(d - 0.5 * s)) / s;
        (t + self.left_at(line, d) * slope).normalize_or_zero()
    }

    /// The plan's offset where the car is, on the road: a plan that starts at a
    /// car beside it does not make that its place.
    pub fn planned(&self, line: &[Vec3]) -> Option<f32> {
        if self.plan.is_empty() { return None }
        let d = self.s.get(self.i).copied().unwrap_or(0.0);
        let (l, r) = self.edges(line, d);
        Some(self.plan.offset(d).clamp(-r.max(0.0), l.max(0.0)))
    }

    /// Someone else drives the car for now: the plan starts at it after.
    pub fn let_go(&mut self) {
        self.plan.clear();
    }

    /// Renews the plan when it is time (`crate::aiplan`).
    fn replan(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], d0: f32, vel: Vec3, v: f32, dt: f32) {
        use crate::aiplan::{Node, HORIZON, STEP};
        let mut plan = std::mem::take(&mut self.plan);
        let left = self.left_at(line, d0);
        let fwd = left.cross(Vec3::Y);
        let y = (td.pos - self.at(line, d0).0).dot(left);
        let dy = if v > 3.0 { vel.dot(left) / vel.dot(fwd).max(1.0) } else { 0.0 };
        let hw = td.footprint().0;
        let due = plan.is_empty() || plan.age() + dt >= crate::aiplan::RENEW - 1e-4;
        // the speeds to come, ⚠ evoview's own pass over the line: no faster
        // than each point's corner allows, nor than it brakes or speeds up to
        let mut vs: Vec<f32> = Vec::new();
        if due {
            let n = (HORIZON * 69.44 / STEP) as usize + 2;
            vs = (0..n).map(|j| self.corner(line, d0 + j as f32 * STEP, self.car.lat_g(v), false).max(5.0)).collect();
            let up = 0.5 * G;
            vs[0] = v.max(5.0);
            for j in 1..n {
                vs[j] = vs[j].min((vs[j - 1] * vs[j - 1] + 2.0 * up * STEP).sqrt());
            }
            for j in (1..n - 1).rev() {
                let dec = self.car.plan_decel(vs[j + 1], self.push, 1.0, self.decel_cap);
                vs[j] = vs[j].min((vs[j + 1] * vs[j + 1] + 2.0 * dec * STEP).sqrt());
            }
        }
        let road = |d: f32| {
            let j = (((d - d0) / STEP).round().max(0.0) as usize).min(vs.len().saturating_sub(1));
            let v = vs.get(j).copied().unwrap_or(5.0);
            let (l, r) = self.edges(line, d);
            let grip = self.payload(line, d).3;
            // (the line itself is always allowed: it runs over kerbs)
            Node { k: 1.0 / self.radius(line, d), lo: (hw - r).min(0.0), hi: (l - hw).max(0.0), v, a: self.car.lat_g(v) * grip * G }
        };
        plan.step(d0, self.len, y, dy, v, hw, &self.gates, dt, road);
        self.plan = plan;
    }

    /// Whether it drives the line as moved off the grass (`Payload::moved`).
    pub fn moved_line(&self) -> bool {
        self.pay.moved
    }

    /// The room from the line to the track edge at `d`, left / right, m (the
    /// payload's side widths floored at half a car, see `aim`); 6 m when the
    /// line has no payloads.
    pub fn edges(&self, line: &[Vec3], d: f32) -> (f32, f32) {
        if self.pay.side_n.is_empty() || line.len() < 2 || self.s.len() != line.len() {
            return (6.0, 6.0);
        }
        let (_, j, f) = self.at(line, d);
        let n = line.len();
        let ix = self.pj(if f < 0.5 { j } else { (j + 1) % n }, n);
        (self.pay.side_n[ix], self.pay.side_m[ix])
    }

    fn payload(&self, line: &[Vec3], d: f32) -> (f32, f32, f32, f32) {
        let (_, j, f) = self.at(line, d);
        let n = line.len();
        let (a, b) = (self.pj(j, n), self.pj((j + 1) % n, n));
        let m = |v: &Vec<f32>, dflt: f32| if v.is_empty() { dflt } else { v[a] + (v[b] - v[a]) * f };
        (m(&self.pay.radius, 10000.0), m(&self.pay.camber, 0.0), m(&self.pay.grade, 0.0), m(&self.pay.grip, 1.0))
    }

    /// [FUN_14233fa20] at distance `d`: the three-point radius (with
    /// EVOVIEW_AI_PAY_RADIUS=1 the line's own radius, see `Fixes`).
    pub fn radius(&self, line: &[Vec3], d: f32) -> f32 {
        if fixes().pay_radius && !self.pay.radius.is_empty() {
            let r = self.payload(line, d).0;
            return if r > 1e-5 { r.min(9999.0) } else { 9999.0 };
        }
        self.radius3(line, d)
    }

    /// [FUN_14233fa20]: the circle through the line 8..20 m either side.
    pub fn radius3(&self, line: &[Vec3], d: f32) -> f32 {
        let lat = self.lat_at(d);
        if lat != 0.0 || !self.plan.is_empty() {
            // the points with the offset (`Race::offset`)
            let sp = radius_spacing(self.payload(line, d).0, lat);
            return circum_radius(self.atl(line, d - sp), self.atl(line, d), self.atl(line, d + sp));
        }
        let sp = radius_spacing(self.payload(line, d).0, 0.0);
        circum_radius(self.at(line, d - sp).0, self.at(line, d).0, self.at(line, d + sp).0)
    }

    /// The corner speed at distance `d` with lateral grip `mu_v` (the
    /// car's lateral g at the speed it is read for): with `brake_sim` the
    /// braking run's ([FUN_14226cc70]: the radius x global +0x74 as well).
    fn corner(&self, line: &[Vec3], d: f32, mu_v: f32, brake_sim: bool) -> f32 {
        let (_, camber, _, grip) = self.payload(line, d);
        let k = speed_k();
        let mut r = self.radius(line, d);
        let mut mu = mu_v * grip;
        if brake_sim {
            r *= k;
            mu *= self.car.tyres_hint;
        }
        push_speed(corner_speed(r, mu, camber).min(999.0), self.push, k)
    }

    /// The braking run [FUN_14226cc70] from the car (`d0` along the line,
    /// `v` m/s): (brake target speed, distance to it, speed excess there),
    /// or None. `vt`/`l_ts`: the target speed and where it is read, which
    /// the run checks too.
    pub fn brake_run(&self, line: &[Vec3], d0: f32, v: f32, vt: f32, l_ts: f32) -> Option<(f32, f32, f32)> {
        let mut best: Option<(f32, f32, f32)> = None;
        let (mut vs, mut d) = (v, 0.0f32);
        while vs > 0.0 && d < self.reach {
            let ds = if d < 10.0 { 1.0 } else if d < 50.0 { 2.0 } else if d < 100.0 { 3.0 } else if d < 150.0 { 4.0 } else { 6.0 };
            let mu = self.car.lat_g(vs);
            let vc = self.corner(line, d0 + d, mu, true);
            if vc < vs && best.map_or(true, |b| vc < b.0) {
                best = Some((vc, d, vs - vc));
            }
            // the deceleration the grip left over from cornering allows
            let (_, camber, grade, grip) = self.payload(line, d0 + d);
            let mu_a = mu * grip * self.car.tyres_hint;
            let r = self.radius(line, d0 + d) * speed_k();
            let lat = lat_used(r, vs, camber);
            let dec = if mu_a <= lat { 0.0 } else {
                let left = (mu_a * mu_a - lat * lat).max(0.0).sqrt() / mu_a;
                left * self.car.plan_decel(vs, self.push, grip, self.decel_cap / left.max(1e-3))
            };
            let next = vs - (grade * G + dec).max(0.0) * (ds / vs);
            d += ds;
            // the target speed's point passed in this step
            if d - ds < l_ts && l_ts < d {
                let vi = vt - ((d - l_ts) / ds) * (vt - next);
                if vi < next {
                    best = Some((vi, d, next - vi));
                }
            }
            vs = next;
        }
        best
    }

    /// Held on the grid: the gas that keeps the revs up for the start.
    pub fn grid(&mut self, td: &crate::trackdrive::TrackDrive, dt: f32) -> f32 {
        let Some((rc, _)) = td.rig.as_ref().filter(|_| fixes().launch) else { return 0.0 };
        if self.launch.is_none() {
            self.launch = Some(crate::ailaunch::Launch::new(rc.ai_launch_rpm()));
        }
        crate::ailaunch::grid_gas(&mut self.grid_i, crate::ailaunch::grid_rpm(rc.limiter_rpm(), self.push), rc.rpm, dt)
    }

    /// The start under way: (the clutch, the most gas), see ailaunch.rs. None
    /// for the gas: over.
    fn start(&mut self, rc: &crate::rigcar::RigCar, dt: f32) -> (Option<f32>, Option<f32>) {
        let Some(l) = self.launch.as_mut() else { return (None, None) };
        let sh = rc.drive_shares();
        let mut slip = 0.0f32;
        for ax in 0..2 {
            let (a, b) = (ax * 2, ax * 2 + 1);
            for w in [a, b] {
                self.nd_d[w] = slip_smooth(self.nd_d[w], rc.c[w].nd.abs(), dt);
            }
            if sh[a] > 0.0 {
                let (fa, fb) = (rc.c[a].fz.max(0.0), rc.c[b].fz.max(0.0));
                let s = if fa + fb > 1.0 { (fa * self.nd_d[a] + fb * self.nd_d[b]) / (fa + fb) } else { self.nd_d[a].max(self.nd_d[b]) };
                slip = slip.max(s);
            }
        }
        let clutch = l.clutch(rc.rpm, rc.ai_road_rpm(), rc.gear == 1, slip, dt);
        let gas = l.gas(rc.rpm, slip, clutch.unwrap_or(rc.clutch_in), rc.speed().abs(), dt);
        if gas.is_none() {
            self.launch = None;
        }
        (clutch, gas)
    }

    /// One tick: the controls for the car in `td` on `line`.
    pub fn controls(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], dt: f32) -> crate::trackdrive::Controls {
        let n = line.len();
        if n < 8 {
            return Default::default();
        }
        self.index(line);
        // the car's place on the line: nearest point near the last one
        let mut best = (f32::MAX, self.i);
        for k in 0..80 {
            let j = (self.i + n - 10 + k) % n;
            let q = line[j].distance_squared(td.pos);
            if q < best.0 {
                best = (q, j);
            }
        }
        if best.0 > 30.0 * 30.0 {
            for (j, p) in line.iter().enumerate() {
                let q = p.distance_squared(td.pos);
                if q < best.0 {
                    best = (q, j);
                }
            }
        }
        self.i = best.1;
        let j = self.i;
        let t = line[(j + 1) % n] - line[j];
        let seg = t.length().max(1e-4);
        let along = ((td.pos - line[j]).dot(t) / seg).clamp(-seg, seg);
        let d0 = self.s[j] + along;
        let (fwd, left) = (td.forward(), td.left());
        let vel = td.rig.as_ref().map_or(fwd * td.vx, |(rc, _)| rc.v);
        // a car its script steers corners 15 to 60 degrees sideways: its speed
        // is the way it goes, not along its nose. And the game looks 300 m
        // ahead for a corner to brake for; at their 400 km/h it takes more
        let slides = td.rig.as_ref().is_some_and(|(rc, _)| rc.script.as_ref().is_some_and(|s| s.steers()));
        let v = if slides { Vec3::new(vel.x, 0.0, vel.z).length() } else { vel.dot(fwd).max(0.0) };
        self.reach = if slides { 900.0 } else { 300.0 };
        let lock = td.max_steer.to_degrees().max(1.0);

        if fixes().plan && !slides {
            self.replan(td, line, d0, vel, v, dt);
        }

        // steering
        if v * 3.6 < 5.0 {
            self.pid.reset();
        }
        let la = (v * LOOKAHEAD_K).max(LOOKAHEAD_MIN);
        let aim = if fixes().hermite { self.aim(td, line, d0, la, vel, fwd, dt) } else { self.atl(line, d0 + la) };
        let mut target = steer_target(td.pos, fwd, left, aim, lock);
        if fixes().ss_ff > 0.0 {
            let share = if self.car.guessed { fixes().ss_ff.min(0.6) * (2.0 - v / 30.0).clamp(0.0, 1.0) } else { fixes().ss_ff };
            target += share * self.ss_ff(td, line, d0, la, aim, v, lock, dt);
        }
        if fixes().plan {
            // FUN_1424d85d0: what the target jumps by with a new plan (0.06 at
            // most) goes in over 0.05 s
            if self.plan.fresh {
                self.jump.0 += (self.jump.1 - target).clamp(-0.06, 0.06);
            }
            self.jump = (self.jump.0 * (-dt / 0.05).exp(), target);
            target += self.jump.0;
        }
        self.pid.kp = STEER_KP * self.car.steer_gain;
        // set 0, measured -target: the output turns toward the point
        let mut st = self.pid.step(0.0, -target, dt);
        // the 20261209 yaw-rate term on top (FUN_1424d85d0 -> FUN_1424cc850)
        let yaw = if fixes().yaw { self.yaw_ff(td, line, d0, la, vel, lock, dt) } else { 0.0 };
        self.dbg2[1] = yaw;
        st += yaw;
        if !fixes().no_rate {
            st = st.clamp(-0.9, 0.9);
        }
        let asked = if st.is_finite() { st } else { 0.0 };
        let (mut lo, mut hi) = (-0.9f32, 0.9f32);
        if v * 3.6 > 30.0 {
            if let Some((rc, _)) = td.rig.as_ref() {
                // the more loaded front tyre's slip, + along the steer
                let k = if rc.c[0].fz >= rc.c[1].fz { 0 } else { 1 };
                let hub = rc.c[k].hub;
                let vh = rc.v + rc.w.cross(hub - rc.cg);
                let (vl, vy) = (vh.dot(fwd), vh.dot(left));
                let alpha = rc.steer - vy.atan2(vl.abs().max(0.5));
                let (a, p) = (alpha.to_degrees(), rc.axle_peak_slip(0).to_degrees());
                (lo, hi) = if fixes().no_rate {
                    slip_window_dec(rc.steer.to_degrees(), a, p, lock)
                } else {
                    slip_window(self.steer, a, p, lock)
                };
            }
        }
        let st = if fixes().no_rate {
            // FUN_1424c85d0: the clamp opens from 0.9 toward 1 at 0.11 / s
            // while the steer keeps its side (DAT_146038ff0), back to 0.9
            // when it changes; the slip window first, then the clamp
            let st = if st.is_finite() { st } else { 0.0 };
            let side = if st > 0.0 { 1.0 } else { -1.0 };
            let cand = st.abs().clamp(0.9, 1.0);
            self.lim = if side == self.lim_side {
                if self.lim < cand { cand.min(self.lim + dt * 0.11) } else { cand }
            } else {
                0.9
            };
            self.lim_side = side;
            st.max(lo).min(hi).clamp(-self.lim, self.lim)
        } else {
            let rate = steer_k(lock) * 0.3;
            if (st - self.steer).abs() > rate {
                st = if st > self.steer { self.steer + rate } else { self.steer - rate };
            }
            st.max(lo).min(hi)
        };
        // (the slip window's share alone: how far past the front's peak the
        // steering asks, degrees at the wheel)
        let past = (asked.clamp(-0.9, 0.9).abs() - st.abs()).max(0.0) * lock;
        let st = if slides { self.slide_steer(td, line, d0, vel, v, dt) } else { st };
        self.steer = st;
        // the controls take clamp(+0xa08, -1, 1)
        let st = st.clamp(-1.0, 1.0);

        // target speed 0.1 v + 2 m on
        let l_ts = 0.1 * v + 2.0;
        let mut vt = self.corner(line, d0 + l_ts, self.car.lat_g(v), false);
        if slides {
            vt = vt.min(crate::aislide::fastest(self.car.loose));
        }
        // the braking point
        self.decel_cap = if fixes().decel_cap { Self::brake_cap(td) } else { f32::INFINITY };
        let mut bt = self.brake_run(line, d0, v, vt, l_ts);
        if self.cap < vt {
            vt = self.cap;
        }
        // the car ahead (race.rs racecraft): a brake target at its speed
        // where the gap is to be kept when a straight-line stop there asks
        // half the braking the run plans with or more; else the speed
        // target closes on it at 0.5 / s (evoview's own)
        if let Some((dist, vb)) = self.ahead {
            if v > vb {
                let avail = self.car.plan_decel(v, self.push, 1.0, self.decel_cap);
                let need = (v * v - vb * vb) / (2.0 * dist.max(0.1));
                if dist <= 0.0 || need >= 0.5 * avail {
                    if bt.map_or(true, |b| vb < b.0) {
                        bt = Some((vb, dist.max(0.0), v - vb));
                    }
                }
            }
            vt = vt.min(vb + dist.max(0.0) * 0.5);
        }
        if self.cap.is_finite() && v > self.cap + 1.0 && bt.map_or(true, |b| self.cap < b.0) {
            bt = Some((self.cap, 0.0, v - self.cap));
        }
        let mut brake = 0.0f32;
        if let Some((vb, db, excess)) = bt {
            brake = ((v - vb) * 0.55).clamp(0.0, 1.0);
            // close to it: a light brake (or none) when the deceleration
            // asked is small
            if brake >= 1.0 && excess < 5.0 {
                let need = (v * v - vb * vb) / (2.0 * db.max(0.1)) / G;
                brake = if need >= 0.2 { (excess / 5.0).clamp(0.0, 1.0) } else { 0.0 };
            }
            vt = vt.min(vb);
        }
        brake *= self.lock_pedal(td) * 0.99;
        // the throttle: 1.5 / the traction ratio x the speed error
        let lerp = ((self.push - 0.8) / 0.2).clamp(0.0, 1.0);
        let mut g15 = 1.5f32;
        if fixes().gas_gain {
            if let Some((rc, _)) = td.rig.as_ref() {
                let k = (dt * 8.0).min(1.0);
                for w in 0..4 {
                    self.nd_s[w] += (rc.c[w].nd.abs() - self.nd_s[w]) * k;
                }
                g15 /= rc.ai_traction_ratio().max(1e-3);
                let worst = self.nd_s.iter().cloned().fold(0.0f32, f32::max);
                if fixes().gas_slip && worst > 1.5 {
                    g15 /= worst;
                }
            }
        }
        let gain = g15 * (0.4 + 0.6 * lerp);
        let ff = if fixes().gas_ff { td.rig.as_ref().map_or(0.0, |(rc, _)| rc.ai_hold_throttle()) } else { 0.0 };
        let mut gas = (gain * (vt - v) * self.push + ff).clamp(0.0, 1.0);
        // The plan speeds up by no more than the tyres have left beside the corner
        // (FUN_142740970), and the gas goes by the plan: the hold throttle for none,
        // all of it for what the car can do (FUN_1424d06a0). ⚠ Not ported: the PID
        // on the acceleration that corrects it (+0xc18), and what the tyres have
        // is evoview's own figure.
        // (a start holds the wheels by itself, ailaunch.rs)
        if fixes().gas_tyres && !slides && self.launch.is_none() {
            if let Some((rc, _)) = td.rig.as_ref() {
                // (the plan corners at 0.89 of what the car has)
                let side = 0.89 * v * v / self.radius(line, d0).max(1.0) / (self.car.lat_g(v) * G).max(1.0);
                gas = gas.min(rc.ai_tyre_gas((1.0 - side * side).max(0.0).sqrt()).max(ff));
            }
        }
        if bt.is_some() {
            gas = 0.0;
        }
        self.dbg2[0] = 1.0;
        // (a start has its own limit on the wheelspin in place of the cap)
        let (clutch, most) = td.rig.as_ref().map_or((None, None), |(rc, _)| self.start(rc, dt));
        if let Some(m) = most {
            gas = gas.min(m);
        } else if fixes().slip_cap {
            if let Some((rc, _)) = td.rig.as_ref() {
                // FUN_1424d06a0: the axles' wheelspin, the driven one's cap
                for ax in 0..2 {
                    let (a, b) = (ax * 2, ax * 2 + 1);
                    let s = axle_slip([rc.c[a].fz, rc.c[b].fz], [rc.c[a].sr, rc.c[b].sr], v);
                    self.slip_s[ax] = slip_smooth(self.slip_s[ax], s, dt);
                }
                let sh = rc.drive_shares();
                let mut s = 0.0f32;
                if sh[0] > 0.0 {
                    s = s.max(self.slip_s[0]);
                }
                if sh[2] > 0.0 {
                    s = s.max(self.slip_s[1]);
                }
                let cap = slip_gas_cap(s);
                self.dbg2[0] = cap;
                gas = gas.min(cap);
            }
        }
        if let Some((rc, _)) = td.rig.as_ref() {
            if rc.rpm >= rc.limiter_rpm() * 0.99 {
                gas *= 0.5;
            }
        }
        if fixes().lift > 0.0 && v * 3.6 > 30.0 && past > 0.0 {
            gas = gas.min((1.0 - past * fixes().lift).max(0.0));
        }
        if slides {
            let (g, b) = self.slide.pedals();
            (gas, brake) = (gas.min(g), brake.min(b));
        }
        if fixes().slip_brake && !slides {
            if let Some((rc, _)) = td.rig.as_ref() {
                let ax = |a: usize, b: usize| axle_lock([rc.c[a].fz, rc.c[b].fz], [rc.c[a].sr, rc.c[b].sr]);
                let corner = (rc.w.y * v).abs() / (self.car.lat_g(v) * G).max(1.0);
                brake = brake.min(self.brk.step(ax(0, 1).max(ax(2, 3)), v, corner, rc.ai_abs(), self.pedal, dt));
            }
        }
        self.pedal = brake;
        self.dbg = [vt, bt.map_or(-1.0, |b| b.0), bt.map_or(-1.0, |b| b.1)];
        if self.trace.is_some() {
            self.trace_row(td, line, d0, v, vt, bt, brake, gas, st, l_ts, dt);
        }
        let on = td.rig.as_ref().map_or(0, |(rc, _)| rc.c.iter().filter(|c| c.fz > 0.0).count());
        let ai_grip = if fixes().grip { ai_grip(self.car.ultra, v, vt, brake > 0.0, on, self.launch.is_some()) } else { 0.0 };
        self.help = fade_grip(self.help, ai_grip, dt);
        let to = bt.map(|b| (b.0, b.1)).or((brake > 0.0).then_some((v, 0.0)));
        let ai_gear = td.rig.as_ref().filter(|_| fixes().gears).and_then(|(rc, _)| rc.ai_gear(to, &mut self.down, dt));
        crate::trackdrive::Controls {
            throttle: gas,
            brake,
            steer: st,
            handbrake: false,
            launch: clutch,
            analog: td.rig.is_some(),
            auto_box: true,
            ai_gear,
            ai_grip: self.help,
            ..Default::default()
        }
    }

    /// The wheel of a car that corners sideways (aislide.rs): what of the line
    /// it will be on by the time the car answers.
    fn slide_steer(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], d0: f32, vel: Vec3, v: f32, dt: f32) -> f32 {
        let w = td.rig.as_ref().map_or(0.0, |(rc, _)| rc.w.y);
        let dir = if v > 3.0 { Vec3::new(vel.x, 0.0, vel.z) / v } else { td.forward() };
        let (at, to) = self.slide.ahead(td.pos, dir, v, dt);
        let d = d0 + v * crate::aislide::LAG;
        let tan = (self.atl(line, d + 2.0) - self.atl(line, d - 2.0)).normalize_or(dir);
        let left = Vec3::Y.cross(tan).normalize_or_zero();
        let sp = 10.0;
        let (a, b, c) = (self.atl(line, d - sp), self.atl(line, d), self.atl(line, d + sp));
        let side = (b - a).cross(c - b).y.signum();
        let bend = side / circum_radius(a, b, c);
        self.slide.wheel(bend, (at - b).dot(left), v * to.dot(left), dir, td.forward(), w, v, dt)
    }

    #[allow(clippy::too_many_arguments)]
    fn trace_row(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], d0: f32, v: f32, vt: f32, bt: Option<(f32, f32, f32)>, brake: f32, gas: f32, st: f32, l_ts: f32, dt: f32) {
        use std::io::Write;
        self.tick += 1;
        let Some((rc, _)) = td.rig.as_ref() else { return };
        let (fw, l) = (rc.forward(), rc.left());
        let acc = if self.tick > 1 { (rc.v - self.vprev) / dt.max(1e-4) } else { Vec3::ZERO };
        self.vprev = rc.v;
        let (vx, vy) = (rc.v.dot(fw), rc.v.dot(l));
        let r3 = self.radius(line, d0 + l_ts);
        let rpay = self.payload(line, d0 + l_ts).0;
        let mut rmin = f32::MAX;
        let mut k = 0.0;
        while k <= 60.0 {
            rmin = rmin.min(self.payload(line, d0 + k).0);
            k += 2.0;
        }
        let (p, _, _) = self.at(line, d0);
        let off = (td.pos - p).dot(l);
        let lp = self.lock_pedal(td);
        let (vb, db, ex) = bt.unwrap_or((-1.0, -1.0, -1.0));
        let d = d0.rem_euclid(self.len.max(1.0));
        let row = format!("{},{:.1},{:.1},{:.1},{:.1},{:.1},{:.2},{:.3},{:.3},{:.3},{:.1},{:.1},{:.1},{:.3},{:.3},{:.2},{:.2},{:.3},{:.3},{:.3}",
            self.tick, d, v * 3.6, vt * 3.6, if vb >= 0.0 { vb * 3.6 } else { -1.0 }, db, ex, brake, gas, st, r3, rpay, rmin,
            acc.dot(fw) / G, acc.dot(l) / G, vy.atan2(vx.abs().max(0.1)).to_degrees(), off, lp, rc.brk, rc.thr);
        let row = format!("{row},{:.3},{:.3},{:.3},{:.3}", self.dbg2[0], self.dbg2[1], self.slip_s[0], self.slip_s[1]);
        let row = format!("{row},{:.3},{:.3},{:.3},{:.3},{:.3},{},{:.0},{:.2}", self.ss_out, rc.c[0].sr, rc.c[1].sr, rc.c[2].sr, rc.c[3].sr, rc.gear, rc.rpm, rc.clutch_e);
        if let Some(f) = self.trace.as_mut() {
            let _ = writeln!(f, "{row}");
        }
    }

    /// [FUN_14226e440]'s aim point (race mode, not the hot lap): P0 the
    /// car, P1 the line `la` on; T0 the velocity's direction (the car's
    /// forward under 1 m/s), turned about the smoothed angular velocity by
    /// |w| x G+0x8c x G+0x90 (0.665 x 0.666 s) ([FUN_1424781e0], the flag
    /// DAT_145c98ac9 set, smoothing dt x 2.0); T1 the line's direction at
    /// P1; the Hermite point ([FUN_1423b26d0]) at t = G+0x90 (0.666) with
    /// the tangents T0 x 0.45 x |P1 - P0| and T1 x (1 / 0.45) x |P1 - P0|
    /// (G+0x94). P1 carries the slow pull toward the line (G+0x98 = 0.2:
    /// f += (clamp(-offset, +-0.5) x 0.5 - f) x 0.2 dt). Not ported: the
    /// clamp of the aim inside the track edges less half the car's width
    /// (DAT_145c94400; the payload's side widths are not read).
    fn aim(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], d0: f32, la: f32, vel: Vec3, fwd: Vec3, dt: f32) -> Vec3 {
        let p0 = td.pos;
        let pl = self.atl(line, d0);
        let tl = self.curve(line, d0).1;
        let lat = Vec3::Y.cross(tl).normalize_or_zero();
        // the car's offset from the line (+0x8620) and the slow pull (from
        // the moved line with the racecraft's offset, `Race::offset`)
        let off = (p0 - pl).dot(lat);
        self.pull += ((-off).clamp(-0.5, 0.5) * 0.5 - self.pull) * 0.2 * dt;
        let p1 = self.atl(line, d0 + la) + lat * self.pull;
        let t1 = self.way(line, d0 + la);
        let w = td.rig.as_ref().map_or(Vec3::ZERO, |(rc, _)| rc.w);
        let k = (dt * 2.0).min(1.0);
        self.w_s = self.w_s * (1.0 - k) + w * k;
        let mut t0 = if vel.length() > 1.0 { vel.normalize() } else { fwd };
        let wl = self.w_s.length();
        if wl > 1e-9 {
            let (axis, ang) = (self.w_s / wl, wl * LOOKAHEAD_K * HERMITE_T);
            t0 = t0 * ang.cos() + axis.cross(t0) * ang.sin() + axis * axis.dot(t0) * (1.0 - ang.cos());
        }
        let mut a = hermite(p0, p1, t0, t1, (p1 - p0).length(), HERMITE_T, HERMITE_K);
        if fixes().aim_edge && !self.pay.side_n.is_empty() {
            // the aim's nearest line point (1 m search from the car on)
            let mut best = (f32::MAX, d0);
            let mut k = -2.0f32;
            while k <= la + 4.0 {
                let q = self.at(line, d0 + k).0.distance_squared(a);
                if q < best.0 {
                    best = (q, d0 + k);
                }
                k += 1.0;
            }
            let (pa, j, f) = self.at(line, best.1);
            let n = line.len();
            let ix = self.pj(if f < 0.5 { j } else { (j + 1) % n }, n);
            let ta = self.curve(line, best.1).1;
            let na = Vec3::Y.cross(ta).normalize_or_zero();
            let lat = (a - pa).dot(na);
            let hw = td.footprint().0;
            if lat > 0.0 {
                let ex = (self.pay.side_n[ix] - hw) - lat;
                if ex < 0.0 {
                    a += na * ex;
                }
            } else {
                let ex = (self.pay.side_m[ix] - hw) + lat;
                if ex < 0.0 {
                    a -= na * ex;
                }
            }
        }
        a
    }

    /// FUN_1424cc2a0 (20261209): the yaw-rate steering term toward the line
    /// point `la` on (FUN_1424cc940: the plan point at the look-ahead, no
    /// Hermite), see `yaw_term`; the load factor (+0xbdc) smoothed at 1 -
    /// exp(-dt / 0.05) as FUN_1424c9e10 does.
    #[allow(clippy::too_many_arguments)]
    /// 20261209 FUN_1424c9e10 for this car: see `ss_term`.
    #[allow(clippy::too_many_arguments)]
    fn ss_ff(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], d0: f32, la: f32, aim: Vec3, v: f32, lock: f32, dt: f32) -> f32 {
        let decay = (-dt / 0.1).exp() * self.ss_out;
        let Some((rc, _)) = td.rig.as_ref() else { self.ss_out = decay; return decay };
        let kp = STEER_KP * self.car.steer_gain;
        if !(v > 1.0 && kp > 0.0) {
            self.ss_out = decay;
            return decay;
        }
        let (fwd, left) = (td.forward(), td.left());
        let up = fwd.cross(left).normalize_or_zero();
        let flat = |p: Vec3| Vec3::new(p.x, 0.0, p.z);
        let tan = |d: f32| flat(self.way(line, d)).normalize_or_zero();
        // the line's curvature over the aim's distance ahead (+0xefc)
        let dz = (aim - td.pos).dot(fwd).max(1.0);
        let (t0, t1) = (tan(d0), tan(d0 + dz));
        let pl = self.atl(line, d0);
        let ts = tan(d0 + HERMITE_T * LOOKAHEAD_K * v);
        let ta = tan(d0 + la);
        // the bend at the car (+0xbd0) for all but the front's slip angle,
        // which looks over the aim's distance
        let here = Self::bend(tan(d0), tan(d0 + 4.0), up);
        let kappa = t0.cross(t1).dot(up).atan2(t0.dot(t1)) / dz;
        let fm = (rc.c[0].hub + rc.c[1].hub) * 0.5;
        let rm = (rc.c[2].hub + rc.c[3].hub) * 0.5;
        let wb = flat(fm - rm).length();
        let df = flat(fm - td.pos).length();
        // the slip angles (the load factor kept by yaw_ff, +0xbdc)
        let m = td.mass_kg();
        if !fixes().yaw && m > 1.0 {
            let fz: f32 = (0..4).map(|k| rc.c[k].fz.max(0.0)).sum();
            self.lf += (1.0 - (-dt / 0.05).exp()) * (fz / (m * G) - self.lf);
        }
        let af = ss_slip(self.car.front_slip, self.lf, v, kappa, rc.axle_peak_slip(0));
        let ar = ss_slip(self.car.rear_slip, self.lf, v, here, rc.axle_peak_slip(1));
        let tau = dt.max(0.017453 * self.car.rear_slip / (self.lf.max(0.1) * G) * v);
        self.ss_ar += (1.0 - (-dt / tau.max(1e-4)).exp()) * (ar - self.ss_ar);
        // the aim curve of a car on the line: from the line's point (tangent
        // the line's 0.666 x 0.665 v on, where the car's velocity turned by
        // its yaw rate points) to the line's point `la` on - FUN_1424c6b40
        // hands the same end point to both - and its angle along the line
        let to = if fixes().ss_line && !self.car.guessed { self.atl(line, d0 + la) } else { aim };
        let h = hermite(pl, to, ts, ta, (to - pl).length(), HERMITE_T, HERMITE_K);
        let lat = up.cross(t0);
        let hd = flat(h - pl);
        let theta = hd.dot(lat).atan2(hd.dot(t0));
        let out = ss_term(v, here, wb, df, theta, self.ss_ar, af, lock, kp, steer_k(lock) * STEER_K);
        self.ss_out = if out.is_finite() { out } else { 0.0 };
        self.ss_out
    }

    /// The bend of the line, 1/m, from its directions 4 m apart.
    fn bend(t0: Vec3, t4: Vec3, up: Vec3) -> f32 {
        t0.cross(t4).dot(up).atan2(t0.dot(t4)) / 4.0
    }

    fn yaw_ff(&mut self, td: &crate::trackdrive::TrackDrive, line: &[Vec3], d0: f32, la: f32, vel: Vec3, lock: f32, dt: f32) -> f32 {
        let Some((rc, _)) = td.rig.as_ref() else { return 0.0 };
        let m = td.mass_kg();
        let fz: f32 = (0..4).map(|k| rc.c[k].fz.max(0.0)).sum();
        if m > 1.0 {
            self.lf += (1.0 - (-dt / 0.05).exp()) * (fz / (m * G) - self.lf);
        }
        let flat = |p: Vec3| Vec3::new(p.x, 0.0, p.z);
        let fm = (rc.c[0].hub + rc.c[1].hub) * 0.5;
        let rm = (rc.c[2].hub + rc.c[3].hub) * 0.5;
        let wb = flat(fm - rm).length();
        let centre = (fm + rm) * 0.5;
        let aim = self.atl(line, d0 + la);
        let d = flat(aim - centre);
        let vh = flat(vel);
        let up = Vec3::Y;
        let vdir = vh.normalize_or_zero();
        let left_v = up.cross(vdir);
        // the left of the velocity in evoview's frame is the side td.left()
        // points to
        let sgn = if left_v.dot(td.left()) >= 0.0 { 1.0 } else { -1.0 };
        let lat = d.dot(left_v) * sgn;
        let (fwd, left) = (td.forward(), td.left());
        let r = rc.w.dot(fwd.cross(left).normalize_or_zero());
        // the line's heading change over 4 m (the plan's +0xbd0)
        let (t0, t4) = (self.way(line, d0), self.way(line, d0 + 4.0));
        let kappa = Self::bend(flat(t0), flat(t4), fwd.cross(left).normalize_or_zero());
        let v = vh.length();
        yaw_term(v, lat, d.length_squared(), v * kappa, r, wb, self.car.front_slip, self.lf, lock)
    }

    /// [FUN_142403680]: the pedal at which an axle's brakes reach its
    /// tyres' grip (mu x load x radius over the wheel's brake torque at
    /// full pedal), the lower of the two; 1 without the rigid-body car.
    fn lock_pedal(&self, td: &crate::trackdrive::TrackDrive) -> f32 {
        let Some((rc, _)) = td.rig.as_ref() else { return 1.0 };
        let tq = rc.brake_torques_full();
        let mu0 = self.car.lat_lo.max(0.5);
        let mu = |k: usize| if fixes().lock_mu { rc.tyre_mu(k).unwrap_or(mu0) } else { mu0 };
        let mut m = 1.0f32;
        for ax in 0..2 {
            let (a, b) = (ax * 2, ax * 2 + 1);
            let grip = (rc.c[a].fz.max(0.0) * rc.radius(a) * mu(a) + rc.c[b].fz.max(0.0) * rc.radius(b) * mu(b)) * 0.5;
            let t = (tq[a] + tq[b]) * 0.5;
            if t > 1.0 {
                m = m.min(grip / t);
            }
        }
        m.clamp(0.05, 1.0)
    }

    /// [FUN_14226cc70] local_14c: [FUN_1424034e0] 2.1 x (a front wheel's
    /// brake force at full pedal + a rear wheel's) over the car's mass
    /// ([FUN_142226990], with fuel), m/s^2 - here 1.05 x the four wheels'.
    fn brake_cap(td: &crate::trackdrive::TrackDrive) -> f32 {
        let Some((rc, _)) = td.rig.as_ref() else { return f32::INFINITY };
        let tq = rc.brake_torques_full();
        let f: f32 = (0..4).map(|k| if rc.radius(k) > 0.05 { tq[k] / rc.radius(k) } else { 0.0 }).sum();
        let m = td.mass_kg();
        if f > 0.0 && m > 1.0 { 1.05 * f / m } else { f32::INFINITY }
    }
}

#[cfg(test)]
mod aidrvxc;

#[cfg(test)]
mod seg_tests {
    use super::*;

    #[test]
    fn the_ais_grip() {
        // speeding up, in a corner, on the brakes, two wheels up, off the grid
        assert_eq!(ai_grip(0.0, 30.0, 40.0, false, 4, false), 1.001);
        assert_eq!(ai_grip(1.09, 40.0, 40.0, false, 4, false), 1.09);
        assert_eq!(ai_grip(1.3, 40.0, 40.0, false, 4, false), 1.2);
        assert_eq!(fade_grip(1.001, 1.2, 0.01), 1.2);
        assert!((1.18..1.2).contains(&fade_grip(1.2, 1.001, 0.01)));
        assert_eq!(ai_grip(0.0, 40.0, 40.0, false, 4, false), 1.2);
        assert_eq!(ai_grip(0.0, 30.0, 40.0, true, 3, false), 1.2);
        assert!((ai_grip(0.0, 40.0, 40.0, false, 2, false) - 1.1).abs() < 1e-6);
        assert_eq!(ai_grip(0.0, 40.0, 30.0, true, 4, true), 1.001);
    }

    /// The metre index finds what the search over the whole line did, on
    /// points, between them, on two points in one place and at the ends.
    /// Held against its slip window a wheel settles at the peak, whatever the
    /// lock: the older gain swung it wider each tick under 18 degrees.
    #[test]
    fn the_slip_window_settles() {
        for lock in [12.0f32, 14.7, 16.0, 36.0] {
            // the car travels 1 degree off the wheel's side, 6 of slip at most
            let mut wheel = 0.9 * lock;
            for _ in 0..3 {
                let (lo, hi) = slip_window_dec(wheel, wheel - 1.0, 6.0, lock);
                wheel = 0.9f32.max(lo).min(hi) * lock;
            }
            assert!((wheel - 1.0 - 6.3).abs() < 1e-3 || wheel >= 0.9 * lock - 1e-3, "{lock}: {wheel}");
        }
    }

    /// The brake limit falls while a tyre locks past its target, harder in
    /// a corner, comes back when it rolls, and leaves a working ABS alone.
    #[test]
    fn the_brake_limit_follows_the_slip() {
        let run = |lock: f32, corner: f32, abs: (bool, bool)| {
            let mut b = BrakeLimit::default();
            let mut pedal = 1.0;
            for _ in 0..5 {
                pedal = b.step(lock, 50.0, corner, abs, pedal, 0.01);
            }
            (b, pedal)
        };
        assert_eq!(run(0.05, 0.0, (false, false)).1, 1.0);
        let straight = run(0.10, 0.0, (false, false)).1;
        assert!(straight < 1.0 && run(0.10, 1.0, (false, false)).1 < straight);
        assert_eq!(run(0.10, 1.0, (true, false)).1, 1.0);
        assert_eq!(run(0.30, 0.0, (true, true)).1, 1.0);
        let (mut b, p) = run(1.0, 0.0, (false, false));
        assert!(p < 0.2);
        let back = (0..20).fold(p, |p, _| b.step(0.0, 50.0, 0.0, (false, false), p, 0.01));
        assert_eq!(back, 1.0);
        // one wheel in the air counts for nothing
        assert_eq!(axle_lock([4000.0, 0.0], [-0.02, -1.0]), 0.02);
    }

    #[test]
    fn the_line_bends_without_a_step() {
        // a circle of 60 m in points 2 to 5 m apart, as the tracks' lines have
        let mut g = GameAi::new(CarAi::fallback(), Payload::default());
        let (mut line, mut a, mut k) = (Vec::new(), 0.0f32, 0);
        while a < std::f32::consts::TAU - 0.04 {
            line.push(Vec3::new(60.0 * a.cos(), 0.0, 60.0 * a.sin()));
            a += [2.0, 5.0, 3.0][k % 3] / 60.0;
            k += 1;
        }
        g.index(&line);
        let up = -Vec3::Y;
        for i in 0..(g.len as usize - 10) * 4 {
            let d = i as f32 * 0.25;
            let (p, t) = g.curve(&line, d);
            assert!((p.length() - 60.0).abs() < 0.01, "{p} at {d}");
            assert!(t.dot(p.normalize()).abs() < 0.01);
            let bend = GameAi::bend(g.way(&line, d), g.way(&line, d + 4.0), up);
            assert!((bend * 60.0 - 1.0).abs() < 0.12, "{bend} at {d}");
        }
    }

    #[test]
    fn the_steering_rate_is_smoothed() {
        let mut p = Pid { kd: 0.03, tau: 0.02, ..Default::default() };
        // a jump of 0.1: not 0.1 / 3 ms at once, and gone in a few hundredths
        let first = p.step(0.1, 0.0, 0.003);
        assert!(first > 0.05 && first < 0.2, "{first}");
        let last = (0..30).fold(0.0, |_, _| p.step(0.1, 0.0, 0.003));
        assert!(last.abs() < 0.01, "{last}");
    }

    #[test]
    fn metre_index_is_the_search() {
        let mut g = GameAi::new(CarAi::fallback(), Payload::default());
        let (mut line, mut x, mut r) = (Vec::new(), 0.0f32, 7u32);
        for k in 0..600 {
            r = r.wrapping_mul(1664525).wrapping_add(1013904223);
            x += if k % 50 == 0 { 0.0 } else { (r >> 16) as f32 / 65536.0 * 4.0 };
            line.push(Vec3::new(x, 0.0, 0.0));
        }
        g.index(&line);
        let old = |d: f32| match g.s.binary_search_by(|x| x.total_cmp(&d)) { Ok(j) => j, Err(j) => j.saturating_sub(1) };
        let on = g.s.iter().copied();
        for d in on.chain((0..20_000).map(|i| i as f32 * g.len / 20_000.0)).chain([g.len - 1e-3]) {
            assert_eq!(g.seg_at(d), old(d), "at {d}");
        }
    }
}
