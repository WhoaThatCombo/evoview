//! AC EVO's tyre model, SCTM, as the game runs it.
//!
//! Ported from the client exe (Ghidra; spec L:/evoview_work/q/SPEC_SCTM.md):
//! `SCTM::solve` 0x142297c60, its brush curve 0x142297780, the slip-speed
//! falloff 0x142297930, the compound set-up in "Using Stereo's combined
//! factor" 0x142180930 and the defaults of the SCTM constructor 0x1422974f0.
//! Field names are TyresData.proto's (TyresModelData f4, TyresCamberData
//! f7, TyresSpeedSensitivityData f8 of TyresCompoundData).
//!
//! What the solver needs from outside (`Input`) is the car's job: load,
//! slip angle / ratio, camber, speed, and the grip multiplier the runtime
//! builds from temperature, pressure and wear (~1 for a fresh tyre at
//! temperature). Inputs whose meaning is not pinned down (the pressure / p[10] terms, the +0x98 speed term) are documented on
//! `Input` and default to neutral.

use crate::proto::fields;

#[derive(Clone, Copy, Debug)]
pub struct Falloff {
    pub mu0t: f32,
    pub sens: f32,
    pub t_sens: f32,
    pub t_ref: f32,
    pub ref_speed: f32,
}

impl Falloff {
    /// AC1's fade, peak / (1 + SPEED_SENSITIVITY x sliding speed), in EVO's
    /// form: the same at 20 m/s of sliding, within 2 % up to 60. The shape is
    /// the stock tyres' (0.25 kept, 5 m/s); their 0.2 is what the AC1 values
    /// of the cars both games have give (0.0026 .. 0.0037 -> 0.19 .. 0.22).
    pub fn of_sensitivity(k: f32, t_ref: f32) -> Falloff {
        let (mu0t, ref_speed, at) = (0.25f32, 5.0f32, 20.0f32);
        let x = at / ref_speed;
        let g = ((-x).exp() + x).ln();
        let kept = ((1.0 / (1.0 + k * at) - mu0t) / (1.0 - mu0t)).clamp(0.01, 1.0);
        Falloff { mu0t, sens: (-kept.ln()).sqrt() / g, t_sens: 0.0, t_ref, ref_speed }
    }

    /// Peak friction `d` with the patch sliding at `v_slip` m/s, tread at
    /// `temp` deg C: mu0T of it is kept, the rest fades with slip speed.
    pub fn apply(&self, v_slip: f32, d: f32, temp: f32) -> f32 {
        if v_slip <= 0.0 {
            return d;
        }
        let x = (v_slip / (((temp - self.t_ref) * self.t_sens + self.ref_speed).max(0.0) + 1e-4)).abs();
        let g = ((-x).exp() + x).ln();
        let keep = self.mu0t * d;
        (-(g * self.sens) * (g * self.sens)).exp() * (d - keep) + keep
    }
}

/// One compound's SCTM parameters (the solver's object).
#[derive(Clone, Copy, Debug)]
pub struct Sctm {
    pub ky: f32,
    pub ls_y: f32,
    pub kx: f32,
    pub ls_x: f32,
    pub fz0: f32,
    /// tan of the peak slip angle at Fz0 and at 2 Fz0
    pub tan_peak: f32,
    pub tan_peak_loaded: f32,
    /// peak slip ratio at Fz0 / 2 Fz0 (0: x stiffness = cf_x_mult x y)
    pub sr_peak: f32,
    pub sr_peak_loaded: f32,
    pub camber_gain: f32,
    pub dcamber0: f32,
    pub dcamber1: f32,
    pub cf_x_mult: f32,
    /// 1 + brakeDXMod
    pub brake_dx: f32,
    /// combinedFactor: p-norm exponent of the combined slip (0 / 2 euclid)
    pub combined_exp: f32,
    pub grip_slip_factor: f32,
    pub falloff_y: Falloff,
    pub falloff_x: Falloff,
    pub mz_trail_remap: f32,
    pub mz_nd_slip_reduction: f32,
    pub mz_scale: f32,
    pub brush_exp: f32,
    pub new_combined: bool,
    pub fx_shift_sa: f32,
    pub fx_scale_sa: f32,
    pub fy_shift_sr: f32,
    pub fy_scale_sr: f32,
    /// past the peak slip the force falls toward `min` of the peak:
    /// D ((1 - min) / (((s - 1/k) rate)^exp + 1) + min) (fn 0x1425081b0;
    /// f80..82 lateral, f83..85 longitudinal - slicks 0.75/5/1.5 and
    /// 0.8/2.5/1.65). [min, rate, exp]; rate or exp 0 = flat.
    pub post_y: [f32; 3],
    pub post_x: [f32; 3],
    /// TyresModelData f18 relaxationLengthY / f19 relaxationLengthX, m
    /// (rigcar: the slip lags the wheel's motion over this rolled length)
    pub relax_y: f32,
    pub relax_x: f32,
    /// TyresModelData f16 grainFactor: cornering stiffness / (1 + f grain%)
    pub grain_factor: f32,
    /// SCTM +0x3c (ctor 0.1): both slip stiffnesses x (1 + it x p[10]),
    /// p[10] = pressure / ideal - 1 (the tyre step's local_208). Read from
    /// TyresPressureData f1 pressure_limit_angle_gain (20261209: the compound
    /// init FUN_14261b140 reads it raw into tyre+0x100, the copy
    /// FUN_142622250 moves it to SCTM+0x44; an absent field is 0 there, 0.1
    /// here - no shipped compound lacks it). Kunos compounds: 0.25.
    pub pressure_gain: f32,
    /// TyresData radius (m) and vertical rate (N/m, + progressive N/m^2),
    /// for the contact patch length
    pub radius: f32,
    pub rate: f32,
    pub rate_prog: f32,
    /// TyresData f7 radiusRaiseK x 0.001 (the compound loader): the
    /// radius grows by it x w^2 / 250 (FUN_142620580, 20261209; the
    /// 20260907 build and AC1's RADIUS_ANGULAR_K: it x |w|)
    pub radius_raise: f32,
    /// TyresData angularInertia (kg m^2), damping (N s/m), mass (kg)
    pub inertia: f32,
    pub damping: f32,
    pub mass: f32,
    /// TyresGrooveData (f10): grooveFactor, how much of the water the tread
    /// clears (0 slick, 0.3 intermediate, ~0.45 road, 0.68 wet), and how
    /// slip angle / slip ratio eat into it (grooveSAFactor / grooveSRFactor)
    pub groove: f32,
    pub groove_sa: f32,
    pub groove_sr: f32,
    /// TyresCamberData f8 dcamber0_x / f9 dcamber1_x: the camber term on the
    /// longitudinal peak, Dx / (1 + d0x g - d1x g^2) (SCTM +0x38 / +0x3c in
    /// the 20260907 build; 0 / 0 = none, there is no default)
    pub dcamber0_x: f32,
    pub dcamber1_x: f32,
    /// TyresThermalPatchData f27 TrefFrictionLimitAngle / f28
    /// frictionLimitAngleTSensitivity (SCTM +0xa0 / +0xa4): the slip
    /// stiffness x exp((1 - core T / tref) x sens). Slicks -50 / -0.1
    /// (x0.80 at 50 C), road tyres 75 / 0.06. 0 tref = off.
    pub fla_t_ref: f32,
    pub fla_t_sens: f32,
    /// the radial spring and carcass terms of the tyre step
    pub carcass: Carcass,
}

/// The radial spring's and the carcass' data (TyresData f3, TyresCamberData
/// f7), as the tyre step uses them. Offsets are the 20261209 build's tyre
/// object (loader FUN_14261b140).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Carcass {
    /// TyresData f33 rate_speed_gain (tyre+0x8c), s per rad: the radial
    /// rate x (1 + gain |w|), w the wheel's spin (the rate fn FUN_14261ffd0;
    /// the field is new since the 20260907 build). 0.0007 on most compounds:
    /// +14 % at 200 rad/s.
    pub rate_speed_gain: f32,
    /// TyresCamberData f2 camberVerticalKRangeDeg (in radians here, as the
    /// loader stores it: x 0.017453, tyre+0x270 / +0x2a0) and f3
    /// camberVerticalKGain (+0x274 / +0x2a4): the radial rate x (1 + gain x
    /// smoothstep(|camber| / range)). Stock: 5-8 deg, -0.1 - a tyre leaned
    /// 3.5 deg of 6 is 6 % softer.
    pub camber_vk_range: f32,
    pub camber_vk_gain: f32,
    /// TyresData f29 dampingMode (tyre+0xa0 / +0xc4): 0 simple, 2
    /// hystereticNando (every stock compound); f30 dampingThresholdSpeedMs,
    /// f31 speedDampingFactor, f32 deflectionDampingFactor (+0xa4.. /
    /// +0xc8..). Stock: 1 m/s, 0.5, 3.
    pub damping_mode: u32,
    pub damp_thr: f32,
    pub damp_speed: f32,
    pub damp_defl: f32,
    /// TyresData f11 lateralFlexK / f13 longitudinalFlexK (N/m, tyre+0x80 /
    /// +0x88; +0xa4 / +0xac in 20261209) and f12 lateralFlexC / f14
    /// longitudinalFlexC (+0x7c / +0x84; multipliers of the tyre's radial
    /// damping): the carcass between the contact patch and the rim. Stock:
    /// K 30-60 kN/m lateral, 6-30 longitudinal; C 2 and 2.5.
    pub lat_flex_k: f32,
    pub lat_flex_c: f32,
    pub lon_flex_k: f32,
    pub lon_flex_c: f32,
    /// TyresData f34 lateralFlexDepthGain (tyre+0xd4; 0.4 when the compound
    /// has none): the carcass's lateral deflection tilts the tread - the
    /// outer contact probes reach deeper / less by gain x deflection x half
    /// the width / the sidewall's height (the vertical force FUN_1426236f0)
    pub flex_depth_gain: f32,
}

impl Carcass {
    fn read(td: &[u8]) -> Carcass {
        let f = |m: u32, f: u32| sub(td, m).and_then(|(c, e)| f32_at(td, c, e, f)).unwrap_or(0.0);
        Carcass { rate_speed_gain: f(3, 33), camber_vk_range: f(7, 2) * 0.017453, camber_vk_gain: f(7, 3),
                  damping_mode: f(3, 29) as u32, damp_thr: f(3, 30), damp_speed: f(3, 31), damp_defl: f(3, 32),
                  lat_flex_k: f(3, 11), lat_flex_c: f(3, 12), lon_flex_k: f(3, 13), lon_flex_c: f(3, 14),
                  flex_depth_gain: sub(td, 3).and_then(|(c, e)| f32_at(td, c, e, 34)).unwrap_or(0.4) }
    }

    /// One step of the carcass flex in one direction (FUN_1423752f0 ->
    /// FUN_14236f600; FUN_142626e50 -> FUN_1426210d0 in 20261209): the patch
    /// force `f` pulls a mass `m` (TyresData mass) on a spring `k` (flexK +
    /// the radial rate) and damper `c` (flexC x the radial damping); what
    /// spring and damper pass on is the force the hub gets. `s` = (deflection
    /// m, its rate m/s), stepped as the game does (two implicit half steps,
    /// the second second-order). Returns the hub's force.
    pub fn flex_step(s: &mut [f32; 2], f: f32, m: f32, c: f32, k: f32, dt: f32) -> f32 {
        let (x0, v0) = (s[0] as f64, s[1] as f64);
        let (f, c, k) = (f as f64, c as f64, k as f64);
        let h = dt as f64 * 0.5;
        let im = 1.0 / m as f64;
        let kk = im * k;
        let d = (im * c + h * kk) * h;
        let v1 = ((im * f - kk * x0) * h + v0) / (d + 1.0);
        let x1 = v1 * h + x0;
        let v2 = ((im * f - x1 * kk) * h * 0.666667 + (v1 * 1.3333 - v0 / 3.0)) / (d * 0.666667 + 1.0);
        let x2 = v2 * h + x1;
        *s = [x2 as f32, v2 as f32];
        (v2 * c + x2 * k) as f32
    }

    /// The radial damper's coefficient, N s/m (FUN_142620400 in the 20261209
    /// build; inline in FUN_142371a00 before). `c0` the tyre's damping
    /// (TyresData damping + verticalDampK x core T), `defl` the deflection
    /// (m), `v` its rate (m/s), `ref_defl` = Fz0 / the radial rate.
    ///   simple:           c0
    ///   hystereticNando:  c0 x (deflectionDampingFactor d^2 + 0.5) x s,
    ///     d = clamp(defl, 0, 5 ref) / ref,
    ///     s = max(1 - clamp((|v| - threshold) speedDampingFactor / threshold, 0, 1), 0.1)
    /// - soft when barely loaded, 3.5 c0 at the reference load, fading with
    /// the speed of the hit above the threshold. Any other mode: none.
    pub fn damp_coef(&self, c0: f32, defl: f32, v: f32, ref_defl: f32) -> f32 {
        match self.damping_mode {
            0 => c0,
            2 => {
                let d = if ref_defl > 0.0 { defl.clamp(0.0, 5.0 * ref_defl) / ref_defl } else { 0.0 };
                let av = v.abs();
                let mut s = 1.0;
                if av > self.damp_thr {
                    let over = if self.damp_thr > 0.0 { (av - self.damp_thr) * self.damp_speed / self.damp_thr } else { 1.0 };
                    s = 1.0 - over.clamp(0.0, 1.0);
                }
                s.max(0.1) * (self.damp_defl * d * d + 0.5) * c0
            }
            _ => 0.0,
        }
    }

    /// The radial damper's force for a step of `dt` on a hub of mass `m`
    /// (FUN_14261eaf0): with a = c dt / m, c v (1 + a) / (1 + a + a^2) - the
    /// force eases off where a step of it would stop the hub. (The game
    /// puts the hysteretic damper on the middle one of its three contact
    /// probes at 3 c - on 3 x the hub's mass, so the same a - and averages
    /// the three: rigcar.rs Probes::load.)
    pub fn damp_force(&self, c0: f32, defl: f32, v: f32, ref_defl: f32, m: f32, dt: f32) -> f32 {
        let c = self.damp_coef(c0, defl, v, ref_defl);
        let a = if m > 0.0 { c * dt / m } else { 0.0 };
        c * v * (1.0 + a) / (a * a + a + 1.0)
    }

    /// The radial rate's camber factor (FUN_14236e6d0 / FUN_14261ffd0), for
    /// the tyre's camber to the ground in radians.
    pub fn camber_rate(&self, camber: f32) -> f32 {
        if self.camber_vk_range <= 0.0 {
            return 1.0;
        }
        let x = (camber.abs() / self.camber_vk_range).clamp(0.0, 1.0);
        1.0 + (3.0 - 2.0 * x) * x * x * self.camber_vk_gain
    }

    /// The radial rate's spin factor (FUN_14261ffd0): 1 + rate_speed_gain |w|.
    pub fn speed_rate(&self, omega: f32) -> f32 {
        1.0 + self.rate_speed_gain * omega.abs()
    }
}

/// The water film's grip loss per (1 - groove) x wetness x m/s of patch
/// speed (the solver's constant DAT_14531f65c / DAT_145c9964c, 0.025)
pub const WET_K: f32 = 0.025;

#[derive(Clone, Copy, Debug)]
pub struct Input {
    /// vertical load, N
    pub fz: f32,
    /// slip angle, rad
    pub alpha: f32,
    /// slip ratio (negative braking)
    pub sr: f32,
    /// camber, rad
    pub camber: f32,
    /// speed over the ground, m/s (slip speed, and the aligning moment
    /// fades in below 1 m/s)
    pub speed: f32,
    /// grip multiplier (the runtime's thermal / pressure / wear chain)
    pub grip: f32,
    /// tread temperature, deg C (p[14], the falloff's: lerp(mean tread
    /// surface, core, practicalTempSource)). NaN = each falloff's own
    /// TrefMuT. ⚠ The game copies TyresSpeedSensitivityData as proto3 reads
    /// it: an absent muTSensitivity is 0, not the SCTM ctor's 0.4 - slicks
    /// have none, so their falloff does not move with temperature at all
    /// (the old "slick collapses to mu0T below ~114 C" came from evoview's
    /// own 0.4 default).
    pub temp: f32,
    /// p[15], the carcass (core) temperature, deg C, for the slip stiffness
    /// term (fla_t_ref / fla_t_sens). NaN = term off.
    pub core_temp: f32,
    /// p[7], the contact patch length in metres: the game passes the chord
    /// 2 sqrt(R^2 - (R - deflection)^2) (fn 0x1425c1960). NaN = from this
    /// tyre's radius and vertical rate at `fz`.
    pub trail_base: f32,
    /// p[9], the tyre's blistering percent 0..100 (tyre+0x4e8): both peaks
    /// / (1 + 0.2 x clamp(it / 100)). (Tread wear is in the grip input.)
    pub wear: f32,
    /// p[8], graining %, which softens the cornering stiffness
    pub grain: f32,
    /// p[10], pressure / ideal - 1 (over-inflated > 0: stiffer, the peak
    /// slip angle comes in)
    pub pressure: f32,
    /// p[12], the water under the patch, 0..1: the dynamic track's wetness
    /// at the contact point (tyre step: the track map lookup's 2nd value)
    pub wet: f32,
    /// p[16], how unevenly the three contact probes carry the load
    /// (tyre+0x540, FUN_142623d90): 1 + 1.5 (sum of the load shares squared
    /// - 1/3), 1 even .. 2 all on one. The peaks and the slip stiffness are
    /// read at fz x this.
    pub conc: f32,
    /// p[11], a car of the game's AI (tyre+0x880 over 1, `RigCar::ai_grip`):
    /// no fall-off with the slip's speed, no carcass term in the stiffness
    pub ai: bool,
}

impl Default for Input {
    fn default() -> Self {
        Input { fz: 0.0, alpha: 0.0, sr: 0.0, camber: 0.0, speed: 0.0, grip: 1.0, temp: f32::NAN, core_temp: f32::NAN, trail_base: f32::NAN, wear: 0.0, wet: 0.0, grain: 0.0, pressure: 0.0, conc: 1.0, ai: false }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Output {
    /// lateral force, N (sign of tan(alpha'), the model's slip convention)
    pub fy: f32,
    /// longitudinal force, N
    pub fx: f32,
    /// aligning moment, N m (= -fy x trail)
    pub mz: f32,
    /// pneumatic trail, m
    pub trail: f32,
    /// normalised combined slip (1 = at the peak)
    pub nd_slip: f32,
    /// SCTM out[8]: tan(|slip angle| + |camberGain x camber|) + |slip
    /// ratio|, the slip the rolling resistance's rr_slip term reads
    pub slip_sum: f32,
    /// peak friction used, lateral / longitudinal
    pub dy: f32,
    pub dx: f32,
    /// the slip stiffnesses the tyre step sizes its relaxation lengths with
    /// (20261209 build: SCTM out[9] / out[10] -> tyre+0x590 / +0x598), N per
    /// tan(slip angle) and N per unit slip ratio: the brush's slope at zero
    /// slip, brushExponent x k x D x Fz, and from there the secant
    /// |F| / |slip| once that is lower (past the peak)
    pub c_y: f32,
    pub c_x: f32,
}

fn f32_at(d: &[u8], a: usize, b: usize, want: u32) -> Option<f32> {
    let mut hit = None;
    fields(d, a, b, |f, v| {
        if f == want {
            hit = Some(v.f32());
        }
    });
    hit
}

fn sub(d: &[u8], want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, 0, d.len(), |f, v| {
        if f == want && hit.is_none() {
            hit = v.range();
        }
    });
    hit
}

impl Sctm {
    /// From a `.tyre` (TyresCompoundData) file, with the game's defaults.
    pub fn from_compound(td: &[u8]) -> Option<Sctm> {
        let (a, b) = sub(td, 4)?;
        let g = |f: u32| f32_at(td, a, b, f).unwrap_or(0.0);
        let (dy0, mut dx0, ls_y, ls_x, fz0) = (g(1), g(2), g(3), g(4), g(5));
        if dy0 <= 0.0 || fz0 <= 0.0 {
            return None;
        }
        if dx0 == 0.0 {
            dx0 = dy0 * 1.2;
        }
        let fla = if g(6) > 0.0 { g(6) } else { 7.5 };
        let fla_gain = g(7);
        let use_sr = g(71) != 0.0;
        let (sr, sr_gain) = (g(60), g(70));
        let (cam, spd) = (sub(td, 7), sub(td, 8));
        let cg = |f: u32| cam.and_then(|(c, e)| f32_at(td, c, e, f)).unwrap_or(0.0);
        let (mut dc0, mut dc1) = (cg(4), cg(5));
        if dc0 == 0.0 || dc1 == 0.0 {
            (dc0, dc1) = (0.1, -0.8);
        }
        // TyresSpeedSensitivityData is copied field by field with no
        // defaults (compound init FUN_142369bd0 -> tyre -> SCTM +0x6c..+0x90
        // in FUN_142370760): an absent field is proto3's 0, and the _x set is
        // always the longitudinal one. (The SCTM ctor's 0.9 / 0.01 / 0.4 /
        // 70 / 2 are overwritten.) EVOVIEW_SCTM_OLDSPEED=1: the old
        // defaults and y fallback.
        let old_speed = crate::envc::var_os("EVOVIEW_SCTM_OLDSPEED").is_some();
        let sg = |f: u32, d: f32| {
            let v = spd.and_then(|(c, e)| f32_at(td, c, e, f));
            if old_speed { v.filter(|v| *v != 0.0).unwrap_or(d) } else { v.unwrap_or(0.0) }
        };
        let fy = Falloff { mu0t: sg(11, 0.9), sens: sg(9, 0.01), t_sens: sg(12, 0.4), t_ref: sg(13, 70.0), ref_speed: sg(8, 2.0) };
        let fx = if !old_speed || sg(112, 0.0) > 0.0 {
            Falloff { mu0t: sg(112, 0.9), sens: sg(114, 0.01), t_sens: sg(115, 0.4), t_ref: sg(116, 70.0), ref_speed: sg(113, 2.0) }
        } else {
            fy
        };
        // the post-peak fall (f80..85) is read only when use_slip_falloff
        // (f79) is set (FUN_142369bd0: model pb byte +0x79 gates them)
        let post = g(79) != 0.0;
        let nz = |v: f32, d: f32| if v != 0.0 { v } else { d };
        let td_f = |m: u32, f: u32| sub(td, m).and_then(|(c, e)| f32_at(td, c, e, f));
        Some(Sctm {
            ky: dy0 * fz0 / fz0.powf(ls_y),
            ls_y,
            kx: dx0 * fz0 / fz0.powf(ls_x),
            ls_x,
            fz0,
            tan_peak: fla.to_radians().tan(),
            tan_peak_loaded: (fla * fla_gain + fla).to_radians().tan(),
            sr_peak: if use_sr { sr } else { 0.0 },
            sr_peak_loaded: if use_sr { sr * sr_gain + sr } else { 0.0 },
            camber_gain: cg(1),
            dcamber0: dc0,
            dcamber1: dc1,
            cf_x_mult: nz(g(8), 1.0),
            brake_dx: if g(9) != 0.0 { g(9) + 1.0 } else { 1.0 },
            combined_exp: g(10),
            // gripSlipFactor: the 20261209 loader (FUN_14261b140) clamps
            // a set value to 0..1 ("gripSlipFactor {} out of range, clamped
            // to {}"), unset 0.75; the 20260907 one (FUN_142369bd0) never
            // read it - 0.75 for every compound (EVOVIEW_GRIPSLIP_SEPT=1).
            // EVOVIEW_GRIPSLIP_RAW=1: the data's value unclamped (evoview's
            // old reading)
            grip_slip_factor: if crate::envc::var_os("EVOVIEW_GRIPSLIP_SEPT").is_some() {
                0.75
            } else if crate::envc::var_os("EVOVIEW_GRIPSLIP_RAW").is_some() {
                nz(g(13), 0.75)
            } else {
                nz(g(13), 0.75).clamp(0.0, 1.0)
            },
            falloff_y: fy,
            falloff_x: fx,
            mz_trail_remap: nz(g(22), 0.1),
            mz_nd_slip_reduction: nz(g(21), 0.8),
            mz_scale: nz(g(20), 0.12),
            brush_exp: if g(23) >= 1.0 { g(23) } else { 3.0 },
            new_combined: g(73) != 0.0,
            // as the game: an absent field is 0 (no effect)
            fx_shift_sa: g(74),
            fx_scale_sa: g(75),
            fy_shift_sr: g(76),
            fy_scale_sr: g(77),
            post_y: if post { [g(80), g(81), g(82)] } else { [0.0; 3] },
            post_x: if post { [g(83), g(84), g(85)] } else { [0.0; 3] },
            relax_y: g(18),
            relax_x: g(19),
            grain_factor: g(16),
            pressure_gain: sub(td, 6).and_then(|(c, e)| f32_at(td, c, e, 1)).unwrap_or(0.1),
            radius: td_f(3, 2).unwrap_or(0.33),
            rate: td_f(3, 3).filter(|v| *v > 0.0).unwrap_or(250_000.0),
            rate_prog: td_f(3, 300).unwrap_or(0.0),
            radius_raise: td_f(3, 7).unwrap_or(0.0) * 0.001,
            inertia: td_f(3, 5).filter(|v| *v > 0.0).unwrap_or(1.5),
            damping: td_f(3, 4).unwrap_or(500.0),
            mass: td_f(3, 10).filter(|v| *v > 0.0).unwrap_or(12.0),
            groove: td_f(10, 1).unwrap_or(0.0),
            groove_sa: td_f(10, 2).unwrap_or(0.0),
            groove_sr: td_f(10, 3).unwrap_or(0.0),
            dcamber0_x: cg(8),
            dcamber1_x: cg(9),
            fla_t_ref: td_f(5, 27).unwrap_or(0.0),
            fla_t_sens: td_f(5, 28).unwrap_or(0.0),
            carcass: Carcass::read(td),
        })
    }

    /// Contact patch length at load `fz`: the chord of the tyre at its
    /// vertical deflection (rate d + prog d^2 = fz).
    pub fn patch_len(&self, fz: f32) -> f32 {
        let fz = fz.max(0.0);
        let d = if self.rate_prog > 0.0 {
            (-self.rate + (self.rate * self.rate + 4.0 * self.rate_prog * fz).sqrt()) / (2.0 * self.rate_prog)
        } else {
            fz / self.rate
        };
        let h = self.radius - d;
        if d <= 0.0 || h <= 0.0 { 0.0 } else { 2.0 * (self.radius * self.radius - h * h).sqrt() }
    }

    /// Peak friction at load (the game's D(Fz) = K Fz^ls / Fz).
    /// tan of the slip angle where the lateral force peaks (nd = 1) at load
    /// `fz` and grip `grip` - 1 / ky as `solve` builds it, without the
    /// pressure, carcass-temperature and graining terms (a few per cent)
    pub fn peak_tan(&self, fz: f32, grip: f32) -> f32 {
        let dl = (fz - self.fz0) / self.fz0;
        let gs = self.grip_slip_factor * (grip - 1.0) + 1.0;
        ((self.tan_peak_loaded - self.tan_peak) * dl + self.tan_peak) * gs
    }

    pub fn d_y(&self, fz: f32) -> f32 {
        if fz > 0.0 { fz.powf(self.ls_y) * self.ky / fz } else { 0.0 }
    }

    pub fn d_x(&self, fz: f32) -> f32 {
        if fz > 0.0 { fz.powf(self.ls_x) * self.kx / fz } else { 0.0 }
    }

    /// The brush curve: force factor at slip `s` for peak `d`, stiffness
    /// `k` (1 / peak slip) - saturates at d past the peak.
    /// The brush curve to its peak at s = 1/k, then the post-peak fall
    /// (fn 0x1425081b0).
    fn brush(&self, d: f32, k: f32, s: f32, post: [f32; 3]) -> f32 {
        if s > 1.0 / k {
            let [min, rate, exp] = post;
            if rate > 0.0 && exp > 0.0 && !sctm_dbg().0 {
                return ((1.0 - min) / (((s - 1.0 / k) * rate).powf(exp) + 1.0) + min) * d;
            }
            return d;
        }
        let x = 1.0 - k * s;
        let sign = if x > 0.0 { 1.0 } else if x < 0.0 { -1.0 } else { 0.0 };
        (1.0 - x.abs().powf(self.brush_exp) * sign) * d
    }

    pub fn solve(&self, i: &Input) -> Output {
        let mut o = Output::default();
        let fz = i.fz;
        if fz <= 0.0 || (i.alpha == 0.0 && i.sr == 0.0 && i.camber == 0.0) {
            return o;
        }
        let alpha = i.alpha + self.camber_gain * i.camber;
        let wear = 1.0 + 0.2 * (i.wear * 0.01).clamp(0.0, 1.0);
        // the load the peaks and the slip stiffness see: x the probes'
        // concentration (FUN_1427c84a0: Fz x p[16] into both D(Fz) and dl)
        let fz_c = fz * i.conc;
        let dy0 = self.d_y(fz_c) / wear;
        let dx0 = self.d_x(fz_c) / wear;
        let mut dx = i.grip * dx0;
        if i.sr < 0.0 {
            dx *= self.brake_dx;
        }
        // camber: the side of the slip decides the sign
        let mut g = i.camber.abs();
        if (i.camber >= 0.0 && alpha >= 0.0) || (i.camber <= 0.0 && alpha <= 0.0) {
            g = -g;
        }
        let mut c = self.dcamber0 * g - g * g * self.dcamber1;
        if c <= -1.0 {
            c = -0.9;
        }
        let mut dy = i.grip * dy0 / (c + 1.0);
        // the longitudinal peak's own camber term (SCTM +0x38 / +0x3c, same
        // g; slicks d1x -5: -1.8 % Dx at 3.5 deg)
        if self.dcamber0_x != 0.0 || self.dcamber1_x != 0.0 {
            let mut cx = self.dcamber0_x * g - g * g * self.dcamber1_x;
            if cx <= -1.0 {
                cx = -0.9;
            }
            dx /= cx + 1.0;
        }
        // slip speed: sin of the cambered angle, cos of the plain one (as
        // the game: sin(p1 + gain p3), cos(p1))
        let v_slip = ((i.speed * alpha.sin()).powi(2) + (i.alpha.cos() * i.speed * i.sr).powi(2)).sqrt();
        let t = |f: &Falloff| if i.temp.is_nan() { f.t_ref } else { i.temp };
        // the peaks the slip stiffness is taken at: before the falloff
        let (mut dy_s, mut dx_s) = (dy, dx);
        if !i.ai {
            dy = self.falloff_y.apply(v_slip, dy, t(&self.falloff_y));
            dx = self.falloff_x.apply(v_slip, dx, t(&self.falloff_x));
        }
        // standing water (fn 0x142297850, when p[12] > 0): the tread clears
        // grooveFactor of it, less with slip; what it leaves costs WET_K per
        // m/s of patch speed - a slick on a fully wet track has nothing left
        // by 40 m/s, a wet tyre keeps ~2/3
        if i.wet > 0.0 {
            let q = (self.groove - i.alpha.abs() * self.groove_sa - i.sr.abs() * self.groove_sr).clamp(0.0, 1.0);
            let f = (1.0 - (1.0 - q) * WET_K * i.wet * i.speed).clamp(0.0, 1.0);
            dy *= f;
            dx *= f;
            dy_s *= f;
            dx_s *= f;
        }
        let dl = (fz_c - self.fz0) / self.fz0;
        let gs = self.grip_slip_factor * (i.grip - 1.0) + 1.0;
        let pk = (1.0 + self.pressure_gain * i.pressure).max(0.1);
        // the carcass temperature's stiffness term (p[15] core T,
        // exp((1 - T / TrefFrictionLimitAngle) x frictionLimitAngleTSensitivity))
        let st = if self.fla_t_ref != 0.0 && !i.ai && !i.core_temp.is_nan() && !sctm_dbg().2 {
            ((1.0 - i.core_temp / self.fla_t_ref) * self.fla_t_sens).exp()
        } else {
            1.0
        };
        let ky = 1.0 / (((self.tan_peak_loaded - self.tan_peak) * dl + self.tan_peak) * gs)
            * pk * st / (self.grain_factor * i.grain + 1.0);
        let kx = if self.sr_peak > 0.0 {
            1.0 / (((self.sr_peak_loaded - self.sr_peak) * dl + self.sr_peak) * gs) * pk
        } else {
            self.cf_x_mult * ky
        };
        // the game's lateral slip: sin / max(|cos|, 0.2), not tan - it stays
        // finite sideways (<= 5 at 90 deg). ⚠ With tan, a slick's
        // fx_scale_SA -0.1 in the old combined formula's 1 / (scale tan^2 + 1)
        // went to zero at 72 deg: a sliding wheel made 4-8x its load in Fx
        // and the car "caught" its slides and launched forward.
        let sy = alpha.sin() / alpha.cos().abs().max(0.2);
        let dbg = sctm_dbg();
        let sx = i.sr;
        let n = self.combined_exp;
        let comb = |a: f32, b: f32| if n <= 0.0 || n == 2.0 {
            (a * a + b * b).sqrt()
        } else {
            (a.abs().powf(n) + b.abs().powf(n)).powf(1.0 / n)
        };
        let s = comb(sx, sy);
        let (fy, fx) = if s <= 0.0 {
            (0.0, 0.0)
        } else if !self.new_combined {
            (self.brush(dy, ky, s, self.post_y) * (sy / s) * fz, self.brush(dx, kx, s, self.post_x) * (sx / s) * fz)
        } else if dbg.1 {
            // EVOVIEW_SCTM_OLDNC=1: the old new-combined reading (scales
            // floored at 0.05 so the sideways singularity cannot fire)
            let fx = self.brush(dx, kx / ((self.fx_shift_sa * sy * sy).max(-0.8) + 1.0), sx.abs(), self.post_x)
                / (self.fx_scale_sa * sy * sy + 1.0).max(0.5) * fz * if sx < 0.0 { -1.0 } else { 1.0 };
            let fy = self.brush(dy, ky / ((self.fy_shift_sr * sx * sx).max(-0.8) + 1.0), sy.abs(), self.post_y)
                / (self.fy_scale_sr * sx * sx + 1.0).max(0.5) * fz * if sy < 0.0 { -1.0 } else { 1.0 };
            (fy, fx)
        } else {
            // the game's new combined (fn 0x1425086e0, flag +0xb8): both
            // forces from the combined slip, each pointed by its own
            // shifted direction and cut by the other slip, at most 99 %
            let ys = comb(self.fy_shift_sr * sx, sy);
            let xs = comb(sx, self.fx_shift_sa * sy);
            let fy = if ys > 0.0 {
                (1.0 - (sx.abs() * self.fy_scale_sr).min(0.99)) * self.brush(dy, ky, s, self.post_y) * (sy / ys) * fz
            } else {
                0.0
            };
            let fx = if xs > 0.0 {
                (1.0 - (sy.abs() * self.fx_scale_sa).min(0.99)) * self.brush(dx, kx, s, self.post_x) * (sx / xs) * fz
            } else {
                0.0
            };
            (fy, fx)
        };
        let nd = s * ky;
        let t = (1.0 - self.mz_nd_slip_reduction * nd).clamp(0.0, 1.0);
        let trail = ((3.0 - (t + t)) * t * t * (self.mz_trail_remap + 1.0) - self.mz_trail_remap)
            * if i.trail_base.is_nan() { self.patch_len(i.fz) } else { i.trail_base }
            * self.mz_scale * i.speed.clamp(0.0, 1.0);
        o.fy = fy;
        o.fx = fx;
        o.trail = trail;
        o.mz = -fy * trail;
        o.nd_slip = nd;
        // out[8] (20260907 FUN_1425086e0: tan(|p1| + |camberGain p3|) + |p2|)
        o.slip_sum = (i.alpha.abs() + (self.camber_gain * i.camber).abs()).tan() + i.sr.abs();
        o.dy = dy;
        o.dx = dx;
        o.c_y = self.brush_exp * ky * dy_s * fz;
        o.c_x = self.brush_exp * kx * dx_s * fz;
        let ta = alpha.tan().abs();
        if ta > 1e-3 {
            o.c_y = o.c_y.min(fy.abs() / ta);
        }
        if sx.abs() > 1e-3 {
            o.c_x = o.c_x.min(fx.abs() / sx.abs());
        }
        o
    }
}

/// Debug switches, read once: EVOVIEW_SCTM_NOPOST=1 (flat past the peak),
/// EVOVIEW_SCTM_OLDNC=1 (the earlier new-combined reading),
/// EVOVIEW_SCTM_NO_TSTIFF=1 (no carcass-temperature stiffness term).
fn sctm_dbg() -> (bool, bool, bool) {
    static D: std::sync::OnceLock<(bool, bool, bool)> = std::sync::OnceLock::new();
    *D.get_or_init(|| (crate::envc::var_os("EVOVIEW_SCTM_NOPOST").is_some(), crate::envc::var_os("EVOVIEW_SCTM_OLDNC").is_some(),
        crate::envc::var_os("EVOVIEW_SCTM_NO_TSTIFF").is_some()))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn tyre() -> Sctm {
        let fy = Falloff { mu0t: 0.9, sens: 0.01, t_sens: 0.4, t_ref: 70.0, ref_speed: 2.0 };
        Sctm {
            ky: 1.5 * 4000f32 / 4000f32.powf(0.85), ls_y: 0.85, kx: 1.6 * 4000f32 / 4000f32.powf(0.85), ls_x: 0.85,
            fz0: 4000.0, tan_peak: 8f32.to_radians().tan(), tan_peak_loaded: 9f32.to_radians().tan(),
            sr_peak: 0.0, sr_peak_loaded: 0.0, camber_gain: 0.0, dcamber0: 0.1, dcamber1: -0.8,
            cf_x_mult: 1.0, brake_dx: 1.0, combined_exp: 0.0, grip_slip_factor: 0.75,
            falloff_y: fy, falloff_x: fy, mz_trail_remap: 0.1, mz_nd_slip_reduction: 0.8, mz_scale: 0.12,
            brush_exp: 3.0, new_combined: false, fx_shift_sa: 1.0, fx_scale_sa: 0.4, fy_shift_sr: 2.0, fy_scale_sr: 1.5,
            post_y: [0.0; 3], post_x: [0.0; 3], relax_y: 0.0, relax_x: 0.0, grain_factor: 0.0, pressure_gain: 0.1,
            radius: 0.33, rate: 250_000.0, rate_prog: 0.0, radius_raise: 0.0, inertia: 1.5, damping: 500.0, mass: 12.0,
            groove: 0.0, groove_sa: 0.45, groove_sr: 0.45,
            dcamber0_x: 0.0, dcamber1_x: 0.0, fla_t_ref: 0.0, fla_t_sens: 0.0, carcass: Carcass::default(),
        }
    }

    #[test]
    fn peaks_at_d_times_fz() {
        let t = tyre();
        let i = Input { fz: 4000.0, alpha: 12f32.to_radians(), speed: 0.0, ..Default::default() };
        let o = t.solve(&i);
        // past the peak slip, at zero slip speed: exactly D(Fz0) Fz0 = Dy0 Fz0
        assert!((o.fy - 1.5 * 4000.0).abs() < 1.0, "{o:?}");
    }

    #[test]
    fn sideways_slick_stays_within_its_grip() {
        // a slick's new-combined data: fx_scale_SA -0.1 made Fx blow up at 72 deg
        let t = Sctm { new_combined: true, combined_exp: 1.705, fx_shift_sa: 0.9, fx_scale_sa: -0.1,
                       fy_shift_sr: 0.85, fy_scale_sr: 0.5, post_y: [0.75, 5.0, 1.5], post_x: [0.8, 2.5, 1.65], ..tyre() };
        for deg in [60.0f32, 70.0, 72.0, 72.4, 75.0, 85.0, 90.0] {
            for sr in [0.0f32, 0.05, 0.5, 3.0] {
                let o = t.solve(&Input { fz: 4000.0, alpha: deg.to_radians(), sr, speed: 10.0, ..Default::default() });
                let f = (o.fx * o.fx + o.fy * o.fy).sqrt();
                assert!(f < 2.0 * 4000.0, "{deg} deg sr {sr}: {o:?}");
            }
        }
        // far past the peak the lateral force has fallen toward 75 %
        let peak = t.solve(&Input { fz: 4000.0, alpha: 10f32.to_radians(), ..Default::default() }).fy;
        let deep = t.solve(&Input { fz: 4000.0, alpha: 60f32.to_radians(), ..Default::default() }).fy;
        assert!(deep < 0.9 * peak && deep > 0.6 * peak, "{peak} {deep}");
    }

    /// A car of the game's AI keeps its grip in a slide.
    #[test]
    fn the_ais_tyre_does_not_fall_off() {
        let f = Falloff { mu0t: 0.6, sens: 0.2, t_sens: 0.4, t_ref: 70.0, ref_speed: 2.0 };
        let t = Sctm { falloff_y: f, falloff_x: f, ..tyre() };
        let i = Input { fz: 4000.0, alpha: 0.6, speed: 40.0, ..Default::default() };
        let (me, ai) = (t.solve(&i).fy.abs(), t.solve(&Input { ai: true, ..i }).fy.abs());
        assert!(ai > 1.05 * me && (ai - t.d_y(4000.0) * 4000.0).abs() < 0.02 * ai, "{me} {ai}");
        // (with little slip there is nothing to lose)
        let i = Input { alpha: 0.02, speed: 5.0, ..i };
        assert!((t.solve(&i).fy / t.solve(&Input { ai: true, ..i }).fy - 1.0).abs() < 0.02);
    }

    #[test]
    fn water_costs_a_slick_more_than_a_wet() {
        let slick = tyre();
        let wet = Sctm { groove: 0.68, ..tyre() };
        let i = |w: f32| Input { fz: 4000.0, alpha: 12f32.to_radians(), speed: 30.0, wet: w, ..Default::default() };
        let (s0, s1) = (slick.solve(&i(0.0)).dy, slick.solve(&i(1.0)).dy);
        let (w0, w1) = (wet.solve(&i(0.0)).dy, wet.solve(&i(1.0)).dy);
        assert!(s1 < 0.35 * s0 && w1 > 0.6 * w0, "{s0} {s1} {w0} {w1}");
    }

    #[test]
    fn linear_then_saturating_and_odd() {
        let t = tyre();
        let f = |a: f32| t.solve(&Input { fz: 4000.0, alpha: a.to_radians(), ..Default::default() }).fy;
        assert!(f(1.0) < f(4.0) && f(4.0) < f(8.0));
        assert!((f(-4.0) + f(4.0)).abs() < 1e-3);
    }

    #[test]
    fn aligning_moment_restoring_and_fading() {
        let t = tyre();
        let o = t.solve(&Input { fz: 4000.0, alpha: 2f32.to_radians(), speed: 20.0, ..Default::default() });
        assert!(o.trail > 0.0 && o.mz * o.fy < 0.0, "{o:?}");
        let deep = t.solve(&Input { fz: 4000.0, alpha: 20f32.to_radians(), speed: 20.0, ..Default::default() });
        assert!(deep.trail < o.trail);
    }
}

/// `--sctm-dump`: the slip-speed falloff and peak of every shipped compound,
/// to sanity-check field units against the whole roster.
pub fn dump(pkg: &std::path::Path) {
    let Ok(p) = crate::pkg::Package::open_filtered(pkg, &[r"content\cars\common_phsx\tyres"]) else { return };
    let mut keys: Vec<_> = p.by_path.keys().filter(|k| k.ends_with(".tyre")).cloned().collect();
    keys.sort();
    for k in keys {
        let td = p.read(p.by_path[&k]);
        let Some(m) = Sctm::from_compound(&td) else { continue };
        if crate::envc::var("EVOVIEW_SCTM_CURVES").is_ok() {
            let txt = String::from_utf8_lossy(&td).to_string();
            for w in txt.split(|c: char| !(c.is_ascii_alphanumeric() || "_./\\".contains(c))).filter(|w| w.ends_with(".curve")) {
                let ck = p.by_path.keys().find(|q| q.ends_with(&w.to_lowercase().replace('/', "\\"))).cloned();
                let pts = ck.map(|c| crate::carphys::read_curve(&p.read(p.by_path[&c]))).unwrap_or_default();
                println!("SCTMCURVE {k} {w} {pts:?}");
            }
        }
        if crate::envc::var("EVOVIEW_SCTM_SUBS").is_ok() {
            for sf in [3u32, 4, 5, 6, 7, 8, 10, 12] {
                let Some((a, b)) = sub(&td, sf) else { continue };
                let mut out = String::new();
                fields(&td, a, b, |f, v| out += &format!(" {f}={}", v.f32()));
                println!("SCTMSUB {k} f{sf}:{out}");
            }
        }
        let f = m.falloff_y;
        println!("SCTMDUMP {k} mu0t {} sens {} tsens {} tref {} vref {} | D(fz0) {:.3} nc {} exp {}",
            f.mu0t, f.sens, f.t_sens, f.t_ref, f.ref_speed, m.d_y(m.fz0), m.new_combined, m.combined_exp);
    }
}

#[cfg(test)]
mod patch_tests {
    #[test]
    fn gt3_patch_is_about_20cm() {
        let mut t = super::tests::tyre();
        t.radius = 0.335;
        t.rate = 300_873.0;
        t.rate_prog = 179_531.0;
        let l = t.patch_len(4170.0);
        assert!((0.17..0.23).contains(&l), "{l}");
    }
}

#[cfg(test)]
mod carcass_tests {
    use super::Carcass;

    fn stock() -> Carcass {
        Carcass { rate_speed_gain: 0.0007, camber_vk_range: 6f32.to_radians(), camber_vk_gain: -0.1,
                  damping_mode: 2, damp_thr: 1.0, damp_speed: 0.5, damp_defl: 3.0, ..Carcass::default() }
    }

    #[test]
    fn rate_follows_spin_and_camber() {
        let c = stock();
        assert!((c.speed_rate(-100.0) - 1.07).abs() < 1e-6);
        assert_eq!(c.camber_rate(0.0), 1.0);
        // smoothstep: half way at half the range, all of the gain from the range on
        assert!((c.camber_rate(3f32.to_radians()) - 0.95).abs() < 1e-5);
        assert!((c.camber_rate(-9f32.to_radians()) - 0.9).abs() < 1e-6);
        assert_eq!(Carcass::default().camber_rate(0.05), 1.0);
    }

    #[test]
    fn hysteretic_damping() {
        let c = stock();
        // at the reference deflection, slow: (3 x 1 + 0.5) c0
        assert!((c.damp_coef(500.0, 0.02, 0.5, 0.02) - 1750.0).abs() < 1e-2);
        // unloaded: half of c0; deflection counted to 5 x the reference
        assert!((c.damp_coef(500.0, 0.0, 0.0, 0.02) - 250.0).abs() < 1e-3);
        assert!((c.damp_coef(500.0, 1.0, 0.0, 0.02) - 500.0 * 75.5).abs() < 1.0);
        // fading over the threshold speed, to a tenth at most
        assert!((c.damp_coef(500.0, 0.02, 2.0, 0.02) - 875.0).abs() < 1e-2);
        assert!((c.damp_coef(500.0, 0.02, -9.0, 0.02) - 175.0).abs() < 1e-2);
        // the simple mode is the plain coefficient; an unknown one has none
        assert_eq!(Carcass { damping_mode: 0, ..c }.damp_coef(500.0, 0.02, 3.0, 0.02), 500.0);
        assert_eq!(Carcass { damping_mode: 1, ..c }.damp_coef(500.0, 0.02, 3.0, 0.02), 0.0);
        // the force: c v, eased where one step of it would stop the hub
        let f = c.damp_force(500.0, 0.02, 0.5, 0.02, 20.0, 1.0 / 400.0);
        let a = 1750.0f32 / 400.0 / 20.0;
        assert!((f - 875.0 * (1.0 + a) / (1.0 + a + a * a)).abs() < 1e-2, "{f}");
    }

    #[test]
    fn flex_settles_on_the_patch_force() {
        // a 5 kg carcass on 350 kN/m and 1.5 kN s/m: a step of 4 kN reaches
        // the hub within a few hundredths, deflected F / K
        let mut s = [0.0f32; 2];
        let mut f = 0.0;
        let mut first = 0.0;
        for i in 0..400 {
            f = Carcass::flex_step(&mut s, 4000.0, 5.0, 1500.0, 350_000.0, 1.0 / 400.0);
            if i == 0 {
                first = f;
            }
        }
        assert!(first > 0.0 && first < 4000.0, "{first}");
        assert!((f - 4000.0).abs() < 1.0, "{f}");
        assert!((s[0] - 4000.0 / 350_000.0).abs() < 1e-5 && s[1].abs() < 1e-3, "{s:?}");
    }
}
