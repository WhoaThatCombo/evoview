//! Force feedback the way AC EVO builds it (20260907 exe: Car::getFFB
//! 0x142225f30, Car::updateFFB 0x14222d070, InputManager::setFF 0x1420f9160,
//! DirectInputDevice::setFF 0x14212f0b0; L:/evoview_work/q/SPEC_FFB.md).
//!
//! Per physics step the game low-passes the steer-axis torque of the two
//! front hubs, adds a steering-rate damping term scaled by front wheel speed
//! (the rate of the wheel over its lock, -1..1 a second; coefficient
//! PhysicsEngine+0x48 = the player's dynamic_damping), flips
//! and scales it by 0.9, then by the car's ffMult x 0.001 (and an optional gamma). updateFFB fades it
//! to 50 % at standstill (PhysicsEngine+0x68 = 3 km/h, +0x6c = 0.5) and adds
//! the rack stop. InputManager::setFF multiplies by the player's ffb_gain and
//! the per-car custom gain (1.0 unless changed with the in-car binding), and
//! the damper by damper_gain; ffb.lut, the tanh soft clip and min force are
//! all off unless a file or flag turns them on (the InputManager ctor sets
//! the soft clip and min force flags to 0 and nothing else writes them).
//! Nothing slews the force (20261209 updateFFB's 25 /s limit is switched
//! off, DAT_14743c0f3 = 0). The device gets
//! clamp(force x 10000, +-10000): no per-wheel N m normalisation - the
//! wheel's own driver maps 10000 to its peak torque.
//!
//! The damper effect: ((min_damper - 0.7) x clamp(km/h / 10) + 0.7) x
//! damper_gain. With min_damper 0 that is 0.7 x damper_gain parked and
//! nothing above 10 km/h.
//!
//! The road effects (the player's ForceFeedbackEnhancements): the car fills
//! five values each physics step (fn 0x14222d4f0 -> car+0x3ec, Effects
//! below) and hands them to its controls provider (vt+0x60 -> InputManager
//! 0x1420f9b00 -> the device's vt+0x30, 0x142128e70, shared by the
//! DirectInput, Fanatec and Logitech devices, so any wheel). The device
//! keeps clamp((kerb curbs + bump gforce + slip slips + abs abs) x ffb_gain,
//! +-1) as an offset that setFF adds to the steering force before the
//! soft clip / min force and the 10000 clamp. The fifth value (rpm, with
//! rumble_gain) only drives a gamepad's motors.

#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// user gain (InputDeviceSettings.ffb_gain), 0..
    pub gain: f32,
    /// rack low-pass: weight of the previous value per step (the controls
    /// provider's +0xc, 0 in the shipped game), 0 = none
    pub smooth: f32,
    /// steering-rate damping coefficient: getFFB reads car+0x3b0 -> +0x48,
    /// the PhysicsEngine's 0.002 from its ctor (0x142294130) until the
    /// player's settings are applied (fn 0x1414d2080 writes
    /// InputDeviceSettings.dynamic_damping there)
    pub rate_damping: f32,
    /// EVOVIEW_FFB_GAMMA: overrides the car's output gamma (car+0x8ca0,
    /// SteerControlsData f5); None = the car's
    pub gamma: Option<f32>,
    /// InputDeviceSettings.min_damper: the damper above 10 km/h, 0..1
    pub min_damper: f32,
    /// InputDeviceSettings.damper_gain: scales the whole damper effect
    pub damper_gain: f32,
    /// the low-speed fade: full force from this speed (km/h) ...
    pub fade_kmh: f32,
    /// ... down to this share at standstill
    pub fade_floor: f32,
    /// flip the force for wheels whose positive direction is the other way
    pub invert: bool,
    /// the wheel's full rotation, degrees (InputDeviceSettings.steer_lock):
    /// the wheel steers 1:1 through the car's ratio, as in the game
    pub wheel_range: f32,
    /// the player's extra strength (Numpad +/-), a trim on top of the game's chain
    pub boost: f32,
    /// where the settings came from ("EVO" = the game's own file)
    pub source: &'static str,
    /// InputManager::setFF's optional soft clip (flag +0x14c8, knee +0x14cc
    /// = 0.75): past the knee the force bends into tanh instead of hitting
    /// the wall, so a slide's build-up still reads near full force
    /// (EVOVIEW_FFB_SOFTCLIP=1; off in the game unless switched on)
    pub soft_clip: bool,
    /// setFF's optional minimum force (+0x14c0, level +0x14c4 = 0.06): any
    /// force at least this, past a wheel's own dead band (EVOVIEW_FFB_MIN_FORCE)
    pub min_force: f32,
    /// the road effects' shares (ForceFeedbackEnhancements)
    pub enh: Enhance,
    /// EVOVIEW_FFB_LEGACY=1: the chain before the 2026-11 audit
    /// (damper_gain as the damper itself, no low-speed fade), for A/B
    pub legacy: bool,
    /// EVOVIEW_FFB_OLD=1: the chain before the 20261209 port (the signed
    /// forward speed in the low-speed fades, no reverse fade)
    pub old: bool,
    /// the fade-in after a reset (Ffb::start_fade_in); EVOVIEW_FFB_FADEIN=0
    /// (or EVOVIEW_FFB_OLD=1): none, as before
    pub fade_in: bool,
    /// EVOVIEW_FFB_DAMP_OLD=1 (or EVOVIEW_FFB_OLD=1): the rate damping on
    /// the road wheel's angle in radians, + left - against the game's sign,
    /// so it pushed the wheel along with its motion
    pub damp_old: bool,
    /// EVOVIEW_FFB_SLEW=1 (or EVOVIEW_FFB_OLD=1): the torque always slewed
    /// at TORQUE_SLEW, as before; otherwise only a blown-up rack is
    pub slew_old: bool,
    /// EVOVIEW_FFB_SPEED_OLD=1 (or EVOVIEW_FFB_OLD=1): the fades on the
    /// forward speed and the damping on 2 v / r, as before
    pub speed_old: bool,
    /// EVOVIEW_FFB_STOP_OLD=1 (or EVOVIEW_FFB_OLD=1): the rack stop added
    /// to the already clamped force (with_stop), as before
    pub stop_old: bool,
}

/// The 20261209 build's reverse fade (updateFFB 0x14246f6f0, switch
/// DAT_14673bcb2 = 1): backing up faster than REV_KMH the force drops to
/// REV_FLOOR (DAT_14673bcc0) of itself, and the damper is held at least
/// REV_DAMPER (DAT_14673bcc4) x the same share.
const REV_KMH: f32 = 5.0;
const REV_FLOOR: f32 = 0.25;
const REV_DAMPER: f32 = 0.7;

impl Default for Settings {
    fn default() -> Self {
        Settings {
            gain: 1.0,
            smooth: 0.0,
            rate_damping: 0.002,
            gamma: None,
            min_damper: 0.0,
            damper_gain: 1.0,
            fade_kmh: 3.0,
            fade_floor: 0.5,
            invert: false,
            wheel_range: 900.0,
            boost: 1.0,
            source: "defaults",
            soft_clip: false,
            min_force: 0.0,
            enh: Enhance::default(),
            legacy: false,
            old: false,
            fade_in: true,
            damp_old: false,
            slew_old: false,
            speed_old: false,
            stop_old: false,
        }
    }
}

impl Settings {
    /// The player's own EVO settings, then EVOVIEW_FFB_GAIN / _SMOOTH /
    /// _DAMP / _GAMMA / _MIN_DAMPER / _DAMPER_GAIN / _INVERT / _LEGACY.
    pub fn from_env() -> Self {
        let mut s = Settings::default();
        let legacy = crate::envc::var("EVOVIEW_FFB_LEGACY").map(|v| v == "1").unwrap_or(false);
        if let Some(e) = evo_device_settings() {
            if e.gain > 0.0 { s.gain = e.gain; }
            if e.steer_lock > 0.0 { s.wheel_range = e.steer_lock; }
            s.min_damper = e.min_damper.clamp(0.0, 1.0);
            s.damper_gain = e.damper_gain.max(0.0);
            s.enh = e.enh;
            s.rate_damping = e.dynamic_damping.max(0.0);
            s.source = "EVO";
        }
        if legacy {
            s.legacy = true;
            s.fade_floor = 1.0;
        }
        if let Some(v) = crate::envc::var("EVOVIEW_WHEEL_RANGE").ok().and_then(|v| v.parse::<f32>().ok()) { s.wheel_range = v; }
        let f = |k: &str| crate::envc::var(k).ok().and_then(|v| v.parse::<f32>().ok());
        if let Some(v) = f("EVOVIEW_FFB_GAIN") { s.gain = v; }
        if let Some(v) = f("EVOVIEW_FFB_SMOOTH") { s.smooth = v.clamp(0.0, 0.99); }
        if let Some(v) = f("EVOVIEW_FFB_DAMP") { s.rate_damping = v; }
        if let Some(v) = f("EVOVIEW_FFB_GAMMA") { s.gamma = Some(v.max(0.1)); }
        if let Some(v) = f("EVOVIEW_FFB_MIN_DAMPER") { s.min_damper = v.clamp(0.0, 1.0); }
        // EVOVIEW_FFB_DAMPER is what the ACECM tab's Damper slider sets
        // (it was never read: the slider did nothing)
        if let Some(v) = f("EVOVIEW_FFB_DAMPER_GAIN").or_else(|| f("EVOVIEW_FFB_DAMPER")) { s.damper_gain = v.max(0.0); }
        // the tab's Steering damping is a share of the player's own
        if let Some(v) = f("EVOVIEW_FFB_DAMP_SCALE") { s.rate_damping *= v.max(0.0); }
        s.soft_clip = crate::envc::var("EVOVIEW_FFB_SOFTCLIP").map_or(false, |v| v == "1");
        if let Some(v) = f("EVOVIEW_FFB_MIN_FORCE") { s.min_force = v.clamp(0.0, 0.5); }
        if let Some(v) = f("EVOVIEW_FFB_CURBS") { s.enh.curbs = v.max(0.0); }
        if let Some(v) = f("EVOVIEW_FFB_GFORCE") { s.enh.gforce = v.max(0.0); }
        if let Some(v) = f("EVOVIEW_FFB_SLIPS") { s.enh.slips = v.max(0.0); }
        if let Some(v) = f("EVOVIEW_FFB_ABS") { s.enh.abs = v.max(0.0); }
        s.boost = load_boost();
        s.invert = crate::envc::var("EVOVIEW_FFB_INVERT").map(|v| v == "1").unwrap_or(false);
        s.old = crate::envc::var("EVOVIEW_FFB_OLD").map_or(false, |v| v == "1");
        s.fade_in = !s.old && crate::envc::var("EVOVIEW_FFB_FADEIN").map_or(true, |v| v != "0");
        let on = |k: &str| crate::envc::var(k).map_or(false, |v| v == "1");
        s.damp_old = s.old || on("EVOVIEW_FFB_DAMP_OLD");
        s.slew_old = s.old || on("EVOVIEW_FFB_SLEW");
        s.speed_old = s.old || on("EVOVIEW_FFB_SPEED_OLD");
        s.stop_old = s.old || on("EVOVIEW_FFB_STOP_OLD");
        s
    }
}

fn boost_path() -> Option<std::path::PathBuf> {
    crate::envc::var_os("APPDATA").map(|a| std::path::Path::new(&a).join("evoview").join("ffb.cfg"))
}

fn load_boost() -> f32 {
    if let Some(v) = crate::envc::var("EVOVIEW_FFB_BOOST").ok().and_then(|v| v.parse::<f32>().ok()) {
        return v;
    }
    boost_path().and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| t.split_whitespace().nth(1).and_then(|v| v.parse::<f32>().ok()))
        .filter(|v| *v > 0.0).unwrap_or(1.0)
}

pub fn save_boost(v: f32) {
    if let Some(p) = boost_path() {
        let _ = p.parent().map(std::fs::create_dir_all);
        let _ = std::fs::write(p, format!("boost {v}\n"));
    }
}

/// The FFB fields of the game's InputDeviceSettings.
#[derive(Clone, Copy, Debug, Default)]
pub struct EvoDevice {
    pub gain: f32,
    pub steer_lock: f32,
    pub dynamic_damping: f32,
    pub min_damper: f32,
    pub damper_gain: f32,
    pub enh: Enhance,
}

/// ForceFeedbackEnhancements (InputSettings f4): {1 curbs_gain,
/// 2 gforce_gain, 3 slips_gain, 4 abs_gain, 5 rumble_gain}, 0..1. The
/// proto default (no file) is all 0: no road effects.
#[derive(Clone, Copy, Debug, Default)]
pub struct Enhance {
    pub curbs: f32,
    pub gforce: f32,
    pub slips: f32,
    pub abs: f32,
}

/// What the car's road effects are made of, each physics step.
#[derive(Clone, Copy, Debug, Default)]
pub struct FxIn {
    /// |velocity|, m/s (car+0x8f2c)
    pub speed: f32,
    /// (vibrationGain, vibrationLength m) of the surface with the largest
    /// gain under a loaded tyre (tyre+0x670 -> +0x34 / +0x38)
    pub kerb: (f32, f32),
    /// the largest normalised slip of a loaded tyre (the SCTM's nd = s ky,
    /// tyre+0x3c0; 1 = the brush curve fully sliding)
    pub nd: f32,
    /// the body's vertical acceleration in its own frame, g (from the
    /// velocity change: gravity is not in it; car+0x4b0)
    pub up_g: f32,
    /// the car has ABS and it is working this step (car+0x1978 && +0x1979)
    pub abs: bool,
}

impl FxIn {
    /// From the four tyres' (load N, the surface's (vibrationGain,
    /// vibrationLength), normalised slip): the largest gain and the most
    /// slip under a loaded tyre (20261209 FUN_14246fd20's tyre loop).
    pub fn from_tyres(speed: f32, up_g: f32, abs: bool, tyres: &[(f32, (f32, f32), f32)]) -> FxIn {
        let mut fi = FxIn { speed, up_g, abs, ..Default::default() };
        for &(fz, (g, l), nd) in tyres {
            if fz > 0.0 {
                if fi.kerb.0 < g {
                    fi.kerb = (g, l);
                }
                fi.nd = fi.nd.max(nd);
            }
        }
        fi
    }
}

/// The five road-effect values (car+0x3ec..0x3fc), from fn 0x14222d4f0.
#[derive(Clone, Copy, Debug, Default)]
pub struct Effects {
    /// distance travelled, m (car+0x9208) and time, s (car+0x9380)
    dist: f32,
    t: f64,
    /// kerb, bump ("gforce"), slip, (rpm,) abs
    pub v: [f32; 5],
}

/// ((x mod p) - p/2) / (p/2): a -1..1 sawtooth of period p (fn 0x14278e8f0)
fn saw(x: f32, p: f32) -> f32 {
    ((x - (x / p).trunc() * p) - p * 0.5) / (p * 0.5)
}

impl Effects {
    pub fn step(&mut self, i: &FxIn, dt: f32) {
        // the kerb and slip buzz fade in from 0.5 to 1.5 m/s
        let fade = (i.speed - 0.5).clamp(0.0, 1.0);
        self.dist += i.speed * dt;
        let (gain, len) = i.kerb;
        let kerb = if gain != 0.0 && len != 0.0 { saw(self.dist, len) * gain } else { 0.0 };
        // a ~5 Hz-per-m/s buzz, as strong as the body's vertical g (to 1 g)
        let bump = i.up_g.abs().min(1.0) * (self.dist * 30.0).sin();
        self.t += dt as f64;
        // past half the peak slip, squared up to 1.5 x peak, 19 Hz
        let mut x = (i.nd - 0.5).max(0.0);
        if x <= 1.0 {
            x *= x;
        }
        let slip = (self.t * 120.0).sin() as f32 * (x * 0.4).clamp(0.0, 1.0);
        // ABS: a +-1 square wave at ~15.5 Hz (sin(t ms / 10.2775))
        let abs = if i.abs {
            let s = ((self.t * 1000.0) as f32 / 10.2775).sin();
            (if 0.0 < s { 1.0 } else { -1.0 }) * i.speed.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.v = [kerb * fade, bump, slip * fade, 0.0, abs];
        // one NaN speed latched `dist` (and so the kerb buzz) for good
        if !(self.dist.is_finite() && self.v.iter().all(|x| x.is_finite())) {
            *self = Effects::default();
        }
    }

    /// The offset the device adds to the force (fn 0x142128e70).
    pub fn offset(&self, s: &Settings) -> f32 {
        let e = &s.enh;
        ((self.v[0] * e.curbs + self.v[1] * e.gforce + self.v[2] * e.slips + self.v[4] * e.abs) * s.gain).clamp(-1.0, 1.0)
    }
}

/// The game's saved input settings (Saved Games/ACE/input_settings
/// .inputsettings: InputSettings f2 InputDeviceSettings {1 ffb_gain,
/// 2 steer_lock, 3 dynamic_damping, 5 min_damper, 6 damper_gain} and
/// f4 ForceFeedbackEnhancements), when the file is there.
pub fn evo_device_settings() -> Option<EvoDevice> {
    let home = crate::envc::var_os("USERPROFILE")?;
    let p = std::path::Path::new(&home).join("Saved Games").join("ACE").join("input_settings.inputsettings");
    let d = std::fs::read(p).ok()?;
    let mut out = None;
    crate::proto::fields(&d, 0, d.len(), |f, v| {
        let (2, Some((a, b))) = (f, v.range()) else { return };
        let mut e = EvoDevice::default();
        crate::proto::fields(&d, a, b, |g, w| match g {
            1 => e.gain = w.f32(),
            2 => e.steer_lock = w.f32(),
            3 => e.dynamic_damping = w.f32(),
            5 => e.min_damper = w.f32(),
            6 => e.damper_gain = w.f32(),
            _ => {}
        });
        out = Some(e);
    });
    let enh = std::cell::Cell::new(Enhance::default());
    crate::proto::fields(&d, 0, d.len(), |f, v| {
        let (4, Some((a, b))) = (f, v.range()) else { return };
        let mut e = Enhance::default();
        crate::proto::fields(&d, a, b, |g, w| match g {
            1 => e.curbs = w.f32(),
            2 => e.gforce = w.f32(),
            3 => e.slips = w.f32(),
            4 => e.abs = w.f32(),
            _ => {}
        });
        enh.set(e);
    });
    out.map(|o| EvoDevice { enh: enh.get(), ..o })
}

/// The rack's stop as the game builds it (fn 0x14204f880, added in
/// updateFFB): x = steer / lock (car+0x3dc, -1..1); past 0.94 a spring
/// s x 40 x (|x| - 0.94), s = min((|x| - 0.94) / 0.06, 1), plus
/// s x 1.8 x |dx/dt| while moving further out. In device units (1 = 10000),
/// so it saturates at ~96.5 % of the lock. The sign matches Ffb::step's
/// output (+ wheel_deg = left, pushed back right).
/// Past `knee` the force bends into tanh toward 1 (slope 1 at the knee):
/// what reaches 1 at about twice the knee's headroom instead of at once.
pub fn soft_clip(f: f32, knee: f32) -> f32 {
    let a = f.abs();
    if a <= knee {
        return f;
    }
    let room = 1.0 - knee;
    f.signum() * (knee + room * ((a - knee) / room).tanh())
}

/// The device force with the rack stop: updateFFB (0x14246f6f0) adds the
/// stop to the car's force before the fade-in and InputManager::setFF's
/// gain and its +-1 clamp, so a stop pushing against a clipped force takes
/// it off the unclipped sum (`o.raw`). `lock` is soft_lock's, `fade_k` the
/// fade-in's share (Ffb::fade_k). EVOVIEW_FFB_STOP_OLD=1: added to the
/// already clamped force, as before.
pub fn with_stop(s: &Settings, o: &Out, lock: f32, fade_k: f32) -> f32 {
    let stop = lock * if s.old { 1.0 } else { s.gain * fade_k } * if s.invert { -1.0 } else { 1.0 };
    let base = if s.stop_old { o.force } else { o.raw };
    (base + stop).clamp(-1.0, 1.0)
}

/// The DirectInput constant force's lMagnitude for a -1..1 force: the
/// game's DirectInputDevice::setFF (0x14236e8f0) truncates force x 10000
/// to an int and clamps it to +-10000.
pub fn di_magnitude(force: f32) -> i32 {
    (force * 10000.0).clamp(-10000.0, 10000.0) as i32
}

pub fn soft_lock(wheel_deg: f32, stop_deg: f32, rate: f32) -> f32 {
    let x = wheel_deg / stop_deg.max(1.0);
    let over = x.abs() - 0.94;
    if over <= 0.0 {
        return 0.0;
    }
    let s = (over / 0.06).min(1.0);
    let outward = x * rate > 0.0;
    -x.signum() * s * (40.0 * over + if outward { 1.8 * rate.abs() } else { 0.0 })
}

#[derive(Clone, Copy, Debug)]
pub struct Ffb {
    rack: f32,
    steer_prev: f32,
    /// the steering rate, low-passed (getFFB with DAT_145c93be1 set)
    rate_f: f32,
    /// the last wheel position over the lock, for the stop's rate term.
    /// NaN until the first frame: from 0, a wheel resting past the stop
    /// read as a ~60 /s swing and slammed it toward centre (a NaN rate
    /// is never `outward` in soft_lock, so the rate term sits out once)
    pub lock_prev: f32,
    /// the road effects' offset (Effects::offset), added to the next step
    pub fx: f32,
    /// the torque part of the last output, for its slew limit
    torque_prev: f32,
    /// time left of the fade-in after a reset, s (car+0x92b8; 20260907
    /// car+0x9438), and the share it let through on the last step - the
    /// rack stop, added outside step(), takes the same share
    fade_t: f32,
    pub fade_k: f32,
}

impl Default for Ffb {
    fn default() -> Self {
        Ffb { rack: 0.0, steer_prev: 0.0, rate_f: 0.0, lock_prev: f32::NAN, fx: 0.0, torque_prev: 0.0, fade_t: 0.0, fade_k: 1.0 }
    }
}

/// The fade-in's length, s: every reset of the car writes 1.0 to
/// car+0x92b8 (20260907 car+0x9438: Car::forcePosition 0x142239590 when
/// its flag +0x9300 is set, the forced flat plane 0x142230060, the setter
/// 0x14222bae0, and the session code at 0x1414d66b0 that puts a car back),
/// and updateFFB (20261209 0x14246f6f0 / 20260907 0x14222d070) takes it
/// down by the physics step (DAT_1435148c0 = 0.003) each step while it is
/// above 0, scaling the force - getFFB's after its fades, plus the rack
/// stop - by clamp(1 - t, 0, 1) before InputManager::setFF. The damper and
/// the device's road effects are not faded.
const FADE_IN_S: f32 = 1.0;

/// How fast the torque part of the force may change, full scale per second,
/// while the rack is blown up (BLOWUP_NM; always with EVOVIEW_FFB_SLEW=1):
/// a physics blow-up's huge-but-finite frames went out as +-100 % at once.
/// The road effects (kerb, ABS square wave) are not limited.
const TORQUE_SLEW: f32 = 25.0;

/// A rack torque past this (N m, both steering axes) is a physics blow-up,
/// not a tyre force (an M4 GT3's worst kerb step, 85 kN on one tyre, is
/// ~10 kN m): only then is the torque slewed at TORQUE_SLEW. The game has
/// no slew at all (updateFFB 0x14246f6f0: its 25 /s limit sits behind
/// DAT_14743c0f3 = 0).
const BLOWUP_NM: f32 = 2.0e4;

/// What the chain reads from the car each step.
#[derive(Clone, Copy, Debug)]
pub struct In {
    /// steer-axis torque of both front hubs, N m, + pushes the wheel left
    pub rack: f32,
    /// road-wheel steer angle, rad, + left
    pub steer: f32,
    /// the road-wheel angle at full lock, rad (steer_lock / steerRatio):
    /// the game's steer (car+0x3c4) is the wheel over its lock, -1..1
    pub lock: f32,
    /// the front wheels' spin, summed, rad/s (getFFB |wFL + wFR|)
    pub omega_front: f32,
    /// forward speed, km/h, - backing up (the reverse fade)
    pub v_fwd_kmh: f32,
    /// |velocity|, km/h (car+0x8d94: the low-speed fade and the damper)
    pub v_kmh: f32,
    /// CarData SteerControlsData f1 ffMult and f5 (the output gamma, 1 linear)
    pub ff_mult: f32,
    pub gamma: f32,
    /// the force a car's own physics script asks for, -1..1, + pushes the
    /// wheel left (CSP's ac.setSteeringFFB, carscript.rs): it stands in for
    /// the car's whole own force; the player's gain is still theirs
    pub over: Option<f32>,
}

impl Default for In {
    fn default() -> Self {
        In { rack: 0.0, steer: 0.0, lock: 0.35, omega_front: 0.0, v_fwd_kmh: 0.0, v_kmh: 0.0, ff_mult: 1.0, gamma: 1.0, over: None }
    }
}

/// What one step sends to the wheel.
#[derive(Clone, Copy, Debug, Default)]
pub struct Out {
    /// constant force, -1..1 (x 10000 = DirectInput magnitude)
    pub force: f32,
    /// damper effect coefficient, 0..1
    pub damper: f32,
    /// the force before the +-1 clamp (how far past the wheel's peak)
    pub raw: f32,
}

impl Ffb {
    /// One step of getFFB / updateFFB / InputManager::setFF (see In).
    pub fn step(&mut self, s: &Settings, i: &In, dt: f32) -> Out {
        let In { rack: hub_torque, steer, omega_front, ff_mult, gamma: car_gamma, .. } = *i;
        let speed_kmh = i.v_fwd_kmh;
        let dt = dt.max(1e-4);
        // a NaN once latched `rack` (NaN x 0 = NaN) and the wheel went limp
        // for the session: no force this step, and start over
        if !(hub_torque.is_finite() && steer.is_finite() && omega_front.is_finite() && speed_kmh.is_finite() && i.v_kmh.is_finite() && dt.is_finite()) {
            self.reset();
            return Out::default();
        }
        let fx = if self.fx.is_finite() { self.fx } else { 0.0 };
        self.rack = (self.rack - hub_torque) * s.smooth + hub_torque;
        // The game's damping term with its smoothing switch (20261209
        // getFFB 0x142467ef0, DAT_14673bcb1 = 1; 20260907 DAT_145c93be1):
        // the rate of the game's steer, car+0x3c4 (20260907 car+0x3dc) - the
        // wheel over the car's steer_lock, -1..1, + right (the rack stop
        // 0x142478920 reads the same value against 0.94) - low-passed by
        // 0.2 a 3 ms step (here scaled to this call's dt), times the
        // wheel-speed factor 1.08 x 0.5 x |wFL + wFR| capped at 60 (~70 km/h)
        // and PhysicsEngine+0x48 = the player's dynamic_damping. With the
        // rack's sign (+ pushes the wheel left) it resists the motion.
        let rate = if s.damp_old || s.old {
            (steer - self.steer_prev) / dt
        } else {
            -(steer - self.steer_prev) / dt / i.lock.max(1e-3)
        };
        let a = 1.0 - 0.8f32.powf(dt / 0.003);
        self.rate_f += (rate - self.rate_f) * a;
        let damp = (omega_front.abs() * 1.08 * 0.5).min(60.0) * self.rate_f * s.rate_damping;
        self.steer_prev = steer;
        let f = -(damp + self.rack) * 0.9;
        let m = ff_mult * 0.001;
        let gamma = if s.legacy { s.gamma.unwrap_or(1.0) } else { s.gamma.unwrap_or(car_gamma) };
        let out = if gamma == 1.0 { -f * m } else { -f.signum() * (m * f).abs().powf(gamma) };
        // the fades take |velocity| (car+0x8d94); the old chain fed the
        // signed forward speed, so backing up read as parked, and then its
        // size, so a car sliding sideways read as slow
        let spd = if s.old { speed_kmh } else if s.speed_old { speed_kmh.abs() } else { i.v_kmh };
        // updateFFB's low-speed fade (PhysicsEngine+0x68 / +0x6c)
        let low = if s.fade_kmh > 0.0 {
            s.fade_floor + (1.0 - s.fade_floor) * (spd / s.fade_kmh).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let fade = (spd / 10.0).clamp(0.0, 1.0);
        // the reverse fade (20261209 updateFFB, after the low-speed one)
        let rev = if s.old || s.legacy { 0.0 } else { (-speed_kmh / REV_KMH).clamp(0.0, 1.0) };
        // InputManager::setFF: the force x gain plus the device's road
        // effects, then the optional stages on the sum
        let mut torque = match i.over.filter(|v| v.is_finite()) {
            Some(v) => v.clamp(-1.0, 1.0) * s.gain * s.boost,
            None => out * low * (1.0 + (REV_FLOOR - 1.0) * rev) * s.gain * s.boost,
        };
        // the fade-in after a reset: the share before this step's decrement
        self.fade_k = 1.0;
        if self.fade_t > 0.0 {
            self.fade_k = (1.0 - self.fade_t).clamp(0.0, 1.0);
            torque *= self.fade_k;
            self.fade_t -= dt;
        }
        // no slew in the game; evoview keeps one for a blown-up rack only
        // (EVOVIEW_FFB_SLEW=1: always, as before)
        let torque = if !torque.is_finite() {
            0.0
        } else if s.slew_old || s.old || hub_torque.abs() > BLOWUP_NM {
            let k = TORQUE_SLEW * dt;
            self.torque_prev + (torque - self.torque_prev).clamp(-k, k)
        } else {
            torque
        };
        if !(torque.is_finite() && self.rack.is_finite() && self.rate_f.is_finite()) {
            self.reset();
            return Out::default();
        }
        self.torque_prev = torque;
        let mut raw = (torque + fx) * if s.invert { -1.0 } else { 1.0 };
        if s.soft_clip {
            raw = soft_clip(raw, 0.75);
        }
        if s.min_force > 0.0 && raw.abs() > 1e-3 {
            raw = raw.signum() * (s.min_force + (1.0 - s.min_force) * raw.abs());
        }
        let damper = if s.legacy {
            (s.damper_gain.min(1.0) - 0.7) * fade + 0.7
        } else {
            ((s.min_damper - 0.7) * fade + 0.7).max(rev * REV_DAMPER) * s.damper_gain
        };
        Out { force: raw.clamp(-1.0, 1.0), damper: damper.clamp(0.0, 1.0), raw }
    }

    pub fn reset(&mut self) {
        *self = Ffb { lock_prev: self.lock_prev, fade_t: self.fade_t, fade_k: self.fade_k, ..Ffb::default() };
    }

    /// The car was reset (placed, teleported, back to the pits): the force
    /// fades back in over FADE_IN_S (Settings::fade_in).
    pub fn start_fade_in(&mut self, s: &Settings) {
        if s.fade_in {
            self.fade_t = FADE_IN_S;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// a car at `kmh` (forward, so |v| the same) with `rack` N m and ffMult 2
    fn inp(rack: f32, kmh: f32) -> In {
        In { rack, v_fwd_kmh: kmh, v_kmh: kmh.abs(), ff_mult: 2.0, ..Default::default() }
    }

    #[test]
    fn soft_clip_bends_past_the_knee() {
        assert_eq!(soft_clip(0.5, 0.75), 0.5);
        assert!((soft_clip(0.76, 0.75) - 0.76).abs() < 1e-3);
        let hi = soft_clip(1.5, 0.75);
        assert!(hi > 0.95 && hi < 1.0, "{hi}");
        assert!((soft_clip(-1.5, 0.75) + hi).abs() < 1e-6);
    }

    #[test]
    fn road_effects() {
        assert!((saw(0.0, 2.0) + 1.0).abs() < 1e-6);
        assert!(saw(1.0, 2.0).abs() < 1e-6);
        assert!((saw(3.5, 2.0) - 0.5).abs() < 1e-6);
        let set = Settings { gain: 1.0, enh: Enhance { curbs: 0.5, gforce: 0.5, slips: 0.5, abs: 0.5 }, ..Default::default() };
        // nothing on smooth road under the peak slip
        let mut e = Effects::default();
        let i = FxIn { speed: 20.0, nd: 0.5, ..Default::default() };
        for _ in 0..100 { e.step(&i, 0.003); }
        assert_eq!(e.offset(&set), 0.0);
        // a kerb's sawtooth: vibrationGain x 0.5 at most
        let i = FxIn { speed: 20.0, kerb: (0.3, 0.5), ..Default::default() };
        let mut hi = 0.0f32;
        for _ in 0..300 { e.step(&i, 0.003); hi = hi.max(e.offset(&set).abs()); }
        assert!(hi > 0.14 && hi <= 0.15 + 1e-4, "{hi}");
        // ABS: +-0.5 square wave, ~15.5 Hz -> ~31 sign changes a second
        let mut e = Effects::default();
        let i = FxIn { speed: 20.0, abs: true, ..Default::default() };
        let (mut flips, mut last) = (0, 0.0f32);
        for _ in 0..333 {
            e.step(&i, 0.003);
            let o = e.offset(&set);
            assert!((o.abs() - 0.5).abs() < 1e-6);
            if o * last < 0.0 { flips += 1; }
            last = o;
        }
        assert!((29..=33).contains(&flips), "{flips}");
        // slip: 0.4 x (nd - 0.5)^2 at 19 Hz; nd 1.5 -> +-0.4 x 0.5
        let mut e = Effects::default();
        let i = FxIn { speed: 20.0, nd: 1.5, ..Default::default() };
        let mut hi = 0.0f32;
        for _ in 0..333 { e.step(&i, 0.003); hi = hi.max(e.offset(&set).abs()); }
        assert!((hi - 0.2).abs() < 0.01, "{hi}");
    }

    #[test]
    fn linear_in_torque_and_ffmult() {
        let s = Settings { min_damper: 0.0, damper_gain: 0.1, ..Default::default() };
        // settled past the torque slew limit
        let settle = |f: &mut Ffb, kmh: f32| (0..100).map(|_| f.step(&s, &inp(500.0, kmh), 0.003)).last().unwrap();
        let mut a = Ffb::default();
        let o = settle(&mut a, 100.0);
        // -( -(500) x 0.9 ) ... out = 0.9 x 500 x 0.002
        assert!((o.force - 0.9).abs() < 1e-4, "{o:?}");
        // min_damper 0: no damper above 10 km/h, 0.7 x damper_gain parked
        assert!(o.damper.abs() < 1e-6);
        let mut b = Ffb::default();
        let p = settle(&mut b, 0.0);
        assert!((p.damper - 0.07).abs() < 1e-6);
        // half the force at standstill (the low-speed fade)
        assert!((p.force - 0.45).abs() < 1e-4, "{p:?}");
    }

    /// Backing up: the fades take |speed|, and past 5 km/h the force drops
    /// to a quarter with the damper held at 0.7 (20261209 updateFFB).
    #[test]
    fn reverse_fade() {
        let s = Settings { min_damper: 0.0, damper_gain: 1.0, ..Default::default() };
        let settle = |f: &mut Ffb, s: &Settings, kmh: f32| (0..100).map(|_| f.step(s, &inp(500.0, kmh), 0.003)).last().unwrap();
        let o = settle(&mut Ffb::default(), &s, -20.0);
        assert!((o.force - 0.9 * 0.25).abs() < 1e-4, "{o:?}");
        assert!((o.damper - 0.7).abs() < 1e-6, "{o:?}");
        let o = settle(&mut Ffb::default(), &s, -2.5);
        assert!((o.force - 0.9 * (0.5 + 0.5 * 2.5 / 3.0) * 0.625).abs() < 1e-4, "{o:?}");
        let old = Settings { old: true, ..s };
        let o = settle(&mut Ffb::default(), &old, -20.0);
        assert!((o.force - 0.45).abs() < 1e-4, "{o:?}");
    }

    /// The rate damping resists the wheel's motion: turning the wheel left
    /// (the road wheel's angle growing, + left) at speed pushes it right
    /// (-), by the game's coefficient on the wheel over its lock; the old
    /// term pushed along, smaller by the lock in radians.
    #[test]
    fn rate_damping_resists() {
        let s = Settings { rate_damping: 0.2, ..Default::default() };
        let run = |s: &Settings| {
            let mut f = Ffb::default();
            let mut o = Out::default();
            for k in 0..200 {
                // 0.5 rad/s of road wheel, lock 0.35 rad, wheels at 120 rad/s
                let i = In { steer: 0.5 * 0.003 * k as f32, lock: 0.35, omega_front: 120.0, ..inp(0.0, 100.0) };
                o = f.step(s, &i, 0.003);
            }
            o.raw
        };
        // 60 (capped) x 0.5 / 0.35 x 0.2 N m x 0.9 x 0.002
        let new = run(&s);
        assert!((new + 60.0 * 0.5 / 0.35 * 0.2 * 0.9 * 0.002).abs() < 1e-4, "{new}");
        let old = run(&Settings { damp_old: true, ..s });
        assert!((old - 60.0 * 0.5 * 0.2 * 0.9 * 0.002).abs() < 1e-4, "{old}");
    }

    /// After a reset the force ramps from 0 to full over 1 s (333 steps of
    /// 3 ms), the damper untouched; EVOVIEW_FFB_FADEIN=0 skips it.
    #[test]
    fn fade_in_after_reset() {
        let s = Settings { min_damper: 0.0, damper_gain: 1.0, ..Default::default() };
        let mut f = Ffb::default();
        for _ in 0..100 { f.step(&s, &inp(500.0, 100.0), 0.003); }
        f.start_fade_in(&s);
        let o = f.step(&s, &inp(500.0, 0.0), 0.003);
        assert_eq!(f.fade_k, 0.0);
        assert!((o.damper - 0.7).abs() < 1e-6, "{o:?}");
        // halfway: half of the parked 0.45
        for _ in 0..166 { f.step(&s, &inp(500.0, 0.0), 0.003); }
        assert!((f.fade_k - 0.498).abs() < 0.004, "{}", f.fade_k);
        let o = (0..300).map(|_| f.step(&s, &inp(500.0, 0.0), 0.003)).last().unwrap();
        assert_eq!(f.fade_k, 1.0);
        assert!((o.force - 0.45).abs() < 1e-4, "{o:?}");
        let off = Settings { fade_in: false, ..s };
        let mut g = Ffb::default();
        for _ in 0..100 { g.step(&off, &inp(500.0, 0.0), 0.003); }
        g.start_fade_in(&off);
        let o = g.step(&off, &inp(500.0, 0.0), 0.003);
        assert!((o.force - 0.45).abs() < 1e-4, "{o:?}");
    }

    /// A NaN torque gives no force and does not latch; a spike is slewed.
    #[test]
    fn a_scripts_force_goes_to_the_wheel_as_it_is() {
        let s = Settings { gain: 0.5, boost: 1.0, invert: false, soft_clip: false, min_force: 0.0, ..Settings::from_env() };
        let i = In { rack: 900.0, v_kmh: 80.0, v_fwd_kmh: 80.0, ..Default::default() };
        // the car's own: + rack pushes left, and so does the script's +
        let own = Ffb::default().step(&s, &i, 0.003).force;
        let over = |v| Ffb::default().step(&s, &In { over: Some(v), ..i }, 0.003).force;
        assert!(own > 0.0, "{own}");
        assert_eq!((over(0.4), over(-3.0)), (0.2, -0.5));
        assert_eq!(over(f32::NAN), own);
    }

    #[test]
    fn nan_does_not_latch_and_spikes_are_slewed() {
        let s = Settings { gain: 1.0, ..Default::default() };
        let mut f = Ffb::default();
        let o = f.step(&s, &inp(f32::NAN, 100.0), 0.016);
        assert_eq!(o.force, 0.0);
        let o = f.step(&s, &inp(100.0, 100.0), 0.016);
        assert!(o.force.is_finite() && o.force != 0.0, "{o:?}");
        let mut g = Ffb::default();
        let o = g.step(&s, &inp(1e9, 100.0), 0.016);
        assert!(o.force.abs() <= TORQUE_SLEW * 0.016 + 1e-6, "{o:?}");
        // a big but finite step (a kerb) goes through at once, as in the
        // game; EVOVIEW_FFB_SLEW=1 slews it
        let mut h = Ffb::default();
        let o = h.step(&s, &inp(400.0, 100.0), 0.003);
        assert!((o.force - 0.72).abs() < 1e-4, "{o:?}");
        let mut h = Ffb::default();
        let o = h.step(&Settings { slew_old: true, ..s }, &inp(400.0, 100.0), 0.003);
        assert!((o.force - TORQUE_SLEW * 0.003).abs() < 1e-4, "{o:?}");
        let mut e = Effects::default();
        e.step(&FxIn { speed: f32::NAN, ..Default::default() }, 0.003);
        e.step(&FxIn { speed: 20.0, kerb: (0.3, 0.5), ..Default::default() }, 0.003);
        assert!(e.dist.is_finite() && e.v.iter().all(|x| x.is_finite()));
    }
}
