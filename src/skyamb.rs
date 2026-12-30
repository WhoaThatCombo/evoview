//! The game's ambient light on a track (its iv_sh_atlas compute pass, shader
//! 05153870 of the 20261211 exe), rebuilt every time the sun moves.
//!
//! The baked irradiance volume (IrradianceVolumeActorData f1,
//! bounced_sky_visibility) is NOT the ambient light: it says how much sky
//! and bounce reach a point. For each L1 coefficient k of a volume texel B:
//!
//!   occ = max(saturate(lum(B0) / 0.175) ^ 2.75, 0.1)
//!   g   = 0.66 x sky L0
//!   E_k = 1.75 x occ x sky_k + 0.5 x g x B_k x (1 + l x y_k x g)
//!       + clamp((night_k x mult) ^ gamma, 0, clamp)
//!
//! with sky_k the sky's own harmonics (the coefficient signs are the
//! volume's: 0 constant, 1 -y, 2 +z, 3 -x), y_k the harmonics of the sun
//! mirrored in the ground and l = 4 x zenith / 90 deg. The constants are the
//! pass's cbuffer in two frame captures; with the captured sky the atlas
//! comes out within 0.001 of the game's.
//!
//! The sky's harmonics come from the same atmosphere the sky pass draws
//! (track.wgsl `atmosphere`), scaled and sharpened toward the sun to the two
//! captured sets (`sky_sh`).

use glam::Vec3;

const R0: f32 = 6371.0;
const OZONE: Vec3 = Vec3::new(0.0004550002, 0.0013167, 0.00005950036);
const MIE_S: f32 = 0.003996;
const MIE_E: f32 = 0.0037;
const SUN: Vec3 = Vec3::new(5.65, 6.05, 6.0);
const REFRACTION: Vec3 = Vec3::new(0.022, 0.027, 0.03);

/// How high the eye is over the world's height 0, km: the game's sky goes by
/// the camera's own height (05199eb0: eyePosition.y), and the haze is a third
/// thinner at the Red Bull Ring's 667 m. In steps of 10 m, a step kept until
/// the eye is 8 m off it, so that the sky is not drawn again every frame.
static EYE: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

pub fn set_eye(y: f32) {
    EYE.store(eye_step(y, eye()).to_bits(), std::sync::atomic::Ordering::Relaxed);
}

/// ⚠ Nothing under height 0, where the game's sky is black, nor over 4 km.
fn eye_step(y: f32, was: f32) -> f32 {
    if !y.is_finite() || (y - was * 1000.0).abs() < 8.0 {
        return was;
    }
    (y * 0.1).round().clamp(0.0, 400.0) / 100.0
}

pub fn eye() -> f32 {
    f32::from_bits(EYE.load(std::sync::atomic::Ordering::Relaxed))
}

pub const SKY_INTENSITY: f32 = 1.75;

/// What the weather makes of the air, and which light is in it. The game
/// blends its atmosphere by how dull the weather is (weather::Preset::dull;
/// exe 20261209 0x1421f56a0): the haze's turbidity from 3 to 15, the blue air
/// to a grey one, and that much less light scattered from the sun. At night
/// the moon takes the sun's place (0x1421f4a90): from 92 to 96 degrees off
/// the zenith the light sinks from 120 klx to 80 lx, then it is the moon's.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Air {
    /// scattering by the air itself, per km at the ground
    pub ray: Vec3,
    /// haze at the ground, in units of the clearest (turbidity squared)
    pub haze: f32,
    /// the share of the sun's light the air scatters
    pub sun_share: f32,
    /// light above the air (game units)
    pub sun: Vec3,
}

impl Air {
    /// The game's clear day (two frame captures' atmosphericSettings).
    pub const CLEAR: Air = Air { ray: Vec3::new(0.003801866, 0.01355799, 0.0331), haze: 9.0, sun_share: 1.0, sun: SUN };

    pub fn of(dull: f32, sun: Vec3) -> Air {
        // (the old sky's rain is a deck under a clear day's air)
        let dull = if crate::clouds::old_sky() { 0.0 } else { dull };
        let turbidity = 3.0 + 12.0 * dull;
        Air {
            ray: Air::CLEAR.ray.lerp(Vec3::new(0.158, 0.196, 0.27) * 0.0331, dull),
            haze: turbidity * turbidity,
            sun_share: (1.0 - dull).max(0.05),
            sun,
        }
    }
}

/// Air and haze at `h` km, relative to the clearest at the ground.
fn dens(h: f32, air: &Air) -> (f32, f32) {
    let h = h.max(0.0);
    ((-h / 8.4).exp(), air.haze * (-h / 1.5).exp())
}

fn exp3(v: Vec3) -> Vec3 {
    Vec3::new(v.x.exp(), v.y.exp(), v.z.exp())
}

/// Sunlight at radius `r` for a sun at cosine-zenith `mus`: the game's march
/// (051982e0), 0.5 km and growing by 1.3 until it leaves the air; black
/// behind the earth.
fn sun_at(r: f32, mus: f32, a: &Air) -> Vec3 {
    if mus < 0.0 && r * r * (1.0 - mus * mus) < R0 * R0 {
        return Vec3::ZERO;
    }
    let (mut od, mut t, mut ds) = (Vec3::ZERO, 0.0f32, 0.5f32);
    for _ in 0..24 {
        let h = ((r * r + t * t + 2.0 * r * t * mus).max(0.0).sqrt() - R0).max(0.0);
        let (air, haze) = dens(h, a);
        let q = ((h - 24.0).abs() * 0.04).min(1.0);
        od += (a.ray * air + Vec3::splat(MIE_E * haze) + OZONE * (1.0 - q * q * (3.0 - 2.0 * q))) * ds;
        t += ds;
        ds *= 1.3;
    }
    a.sun * exp3(-od)
}

/// The light `alt_m` up (game units, 1 = 20000 lux) from the sun toward
/// `sun`: the game's sunlight table (sunInAtmosphereLux at 1 - y / 100 km).
/// The air lifts each colour's sun by its own refraction.
pub fn light_at(sun: Vec3, alt_m: f32, air: &Air) -> Vec3 {
    let one = |c: usize| sun_at(R0 + alt_m * 0.001, (sun + Vec3::Y * REFRACTION[c]).normalize().y, air)[c];
    Vec3::new(one(0), one(1), one(2))
}

/// The light where the eye is; the table's lowest row is 0.29 km up.
pub fn light_here(sun: Vec3, air: &Air) -> Vec3 {
    light_at(sun, (eye() * 1000.0).max(290.0), air)
}

/// The sun's light near the sea on a clear day.
pub fn sun_lux(sun: Vec3) -> Vec3 {
    light_at(sun, 290.0, &Air::CLEAR)
}

/// ... and how much more of it there is where the eye is.
pub fn sun_lift(sun: Vec3) -> Vec3 {
    if eye() <= 0.29 {
        return Vec3::ONE;
    }
    light_here(sun, &Air::CLEAR) / sun_lux(sun).max(Vec3::splat(1e-6))
}

/// What the air and the haze scatter where the eye is, over the sea's.
pub fn thin() -> (f32, f32) {
    dens(eye(), &Air { haze: 1.0, ..Air::CLEAR })
}

/// The sun as a cloud `alt_m` up sees it. Up there it sets later, and red
/// clouds outlast the sun on the ground. rgb light; w 0 once it is gone there
/// too, the moon's turn.
pub fn high_sun(sun: Vec3, alt_m: f32) -> [f32; 4] {
    let l = light_at(sun, alt_m, &Air::CLEAR);
    [l.x, l.y, l.z, if l.x > 0.002 { 1.0 } else { 0.0 }]
}

/// The light from above the game's clouds get besides the sun: the first
/// column of its sunlight table (047378c0), the air's blue straight up.
/// Kept until the sun has moved a hundredth of a degree: 0.45 ms a frame else.
/// ⚠ The last two of them: by night one asks for the moon's and one for the
/// sun's, and with one place each put the other's out, 1 ms every frame.
pub fn deck_ambient(sun: Vec3, air: &Air) -> Vec3 {
    static LAST: std::sync::Mutex<[Option<(Vec3, Air, Vec3)>; 2]> = std::sync::Mutex::new([None; 2]);
    let mut last = LAST.lock().unwrap();
    if let Some((_, _, l)) = last.iter().flatten().find(|(s, a, _)| s.distance_squared(sun) < 3e-8 && a == air) {
        return *l;
    }
    last.swap(0, 1);
    last[0].insert((sun, *air, deck_ambient_at(sun, air))).2
}

fn deck_ambient_at(sun: Vec3, a: &Air) -> Vec3 {
    let (y, dh) = (sun.y, 0.390625f32);
    let phase = (1.2 + 0.5 * y + 0.8 * y * y) * std::f32::consts::FRAC_PI_4;
    let up: [f32; 3] = std::array::from_fn(|c| (sun + Vec3::Y * REFRACTION[c]).normalize().y);
    let (mut tau, mut l) = (Vec3::ZERO, Vec3::ZERO);
    for k in 0..255 {
        let h = dh * k as f32 + 0.68;
        let (air, haze) = dens(h, a);
        tau += (a.ray * air + Vec3::splat(MIE_S * haze)) * dh;
        let s = Vec3::from_array(std::array::from_fn(|c| sun_at(R0 + h, up[c], a)[c]));
        l += s * a.ray * (air * dh / 12.0 * phase) * exp3(-tau);
    }
    l
}

/// The underside of the old sky's closed deck along `d`: the game's cloud pass (04749190)
/// with the constants of a captured frame: a shell 12500..19500 in its units
/// over an earth of 637100 in 64 steps, density 0.002; toward the sun six
/// steps of 1.2 of those, absorption 0.006, powder 0.35, eccentricity 0.085,
/// silver 0.15 at 0.99 - 0.1, bottom colour 0.018, both scattering
/// intensities 1, haze 3e-5. (radiance, how much of it the haze leaves).
/// ⚠ The cloud solid between a twentieth and a quarter of the shell, where
/// the game's stratus and stratocumulus are at its rain's coverage of 0.9 (1.1
/// x the weather map's mean); `den` its thickness. ⚠ And without its colour:
/// the capture is of a clear day, by which the deck comes out as blue as the
/// sky below 30 degrees; what turns a rainy day blue is the grade's white
/// balance. track.wgsl closed_deck is the same.
fn deck(d: Vec3, sun: Vec3, light: Vec3, amb: Vec3, den: f32) -> (Vec3, f32) {
    const R: f32 = 637_100.0;
    let y = d.y.max(0.02);
    let out = |h: f32| ((R * y).powi(2) + 2.0 * R * h).sqrt() - R * y;
    let (t0, t1) = (out(12500.0), out(19500.0));
    let ds = (t1 - t0) / 64.0;
    let through = |x: f32| (-x).exp().max(0.7 * (-0.25 * x).exp());
    let (m, tv) = (through(0.006 * 1.2 * ds * den), through(0.002 * ds * den));
    let (mut tr, mut lit) = (1.0f32, 0.0f32);
    for i in 0..64 {
        let t = t0 + (i as f32 + 0.5) * ds;
        let h = t * y + t * t / (2.0 * R) - 12500.0;
        if (350.0..1750.0).contains(&h) {
            lit += tr * (1.0 - tv) * m.powf((((1750.0 - h) / (1.2 * ds * sun.y).max(1.0)).floor() + 1.0).min(6.0));
            tr *= tv;
        }
    }
    lit *= (1.0 - 0.35 * (-2.0 * den).exp()) / (1.0 - tr).max(0.01);
    let hg = |g: f32, m: f32| (1.0 - g * g) / (1.0 + g * g - 2.0 * g * m).powf(1.5);
    let mu = d.dot(sun).max(0.0);
    let ph = hg(0.085, mu).max(0.15 * hg(0.89, mu));
    let c = (amb * 0.018).lerp(light * ph, lit) + amb;
    (Vec3::splat(c.dot(Vec3::new(0.2126, 0.7152, 0.0722))), (-3e-5 * t1 * t1 / (0.3 * R)).exp())
}

/// A closed deck's harmonics, as `sky_sh`'s (EVOVIEW_SKY_MODEL=old, whose
/// clouds nothing measures): the deck, and in the haze under
/// it the air's own light with the weather's gloominess (0.7) taken off the
/// sun's part of it.
fn deck_sh(sun: Vec3) -> [Vec3; 4] {
    use std::f32::consts::PI;
    let s = high_sun(sun, 1600.0);
    let (light, amb) = (Vec3::new(s[0], s[1], s[2]), deck_ambient(sun, &Air::CLEAR));
    let (ne, na) = (12, 24);
    let w = 2.0 * PI / (ne * na) as f32;
    let mut c = [Vec3::ZERO; 4];
    let mut mean = amb;
    // (twice: the haze is lit by the deck)
    for _ in 0..2 {
        c = [Vec3::ZERO; 4];
        for i in 0..ne {
            let y = (i as f32 + 0.5) / ne as f32;
            let r = (1.0 - y * y).sqrt();
            for j in 0..na {
                let a = (j as f32 + 0.5) / na as f32 * 2.0 * PI;
                let d = Vec3::new(r * a.cos(), y, r * a.sin());
                let (l, k) = atmosphere(d, sun, &Air::CLEAR, 0.0);
                let (v, seen) = deck(d, sun, light, amb, 0.8);
                let haze = l * 0.3 + k * mean * 0.85;
                let v = v * seen + Vec3::splat(haze.dot(Vec3::new(0.2126, 0.7152, 0.0722))) * (1.0 - seen);
                for (q, b) in [0.282095, 0.488603 * d.y, 0.488603 * d.z, 0.488603 * d.x].into_iter().enumerate() {
                    c[q] += v * (b * w);
                }
            }
        }
        mean = c[0] * 0.282095 * 2.0;
    }
    [c[0], -c[1], c[2], -c[3]]
}

/// The haze's phase x 4 pi (track.wgsl atm_phase_mie).
fn phase_mie(nu: f32) -> f32 {
    let x = (nu.acos() / std::f32::consts::PI).sqrt();
    [448.735f32, -1857.414, 2968.6325, -2274.1432, 843.8686, -133.9555, -1.8837, 4.4072]
        .iter().fold(0.0, |a, c| a * x + c).exp()
}

/// Clear-sky radiance along `d` (above the horizon): track.wgsl `atmosphere`,
/// as (the sun's part, the part per unit of ambient light).
fn atmosphere(d: Vec3, sun: Vec3, am: &Air, eye: f32) -> (Vec3, Vec3) {
    use std::f32::consts::PI;
    let r0 = R0 + eye;
    let b = r0 * d.y;
    let tmax = -b + (b * b - (r0 - R0 - 100.0) * (r0 + R0 + 100.0)).max(0.0).sqrt();
    let nu = d.dot(sun).clamp(-1.0, 1.0);
    let ph_r = ((nu * 0.8 + 0.5) * nu + 1.2) * PI / 4.0;
    let ph_m = phase_mie(nu);
    let up: [Vec3; 3] = std::array::from_fn(|c| (sun + Vec3::Y * REFRACTION[c]).normalize());
    let (mut l, mut k, mut tr) = (Vec3::ZERO, Vec3::ZERO, Vec3::ONE);
    let n = 24;
    for i in 0..n {
        let (f0, f1) = (i as f32 / n as f32, (i + 1) as f32 / n as f32);
        let t = tmax * (f0 * f0 + f1 * f1) * 0.5;
        let p = Vec3::new(0.0, r0, 0.0) + d * t;
        let rr = p.length();
        // the game's density goes by the height over a flat earth
        let (air, haze) = dens(eye + d.y * t, am);
        let su = Vec3::from_array(std::array::from_fn(|c| sun_at(rr, p.dot(up[c]) / rr, am)[c])) * (am.sun_share / (4.0 * PI));
        let (a, m) = (am.ray * (air * ph_r), MIE_S * haze);
        let e = am.ray * air + Vec3::splat(MIE_E * haze);
        let st = exp3(-e * (tmax * (f1 * f1 - f0 * f0)));
        let w = tr * (Vec3::ONE - st) / e.max(Vec3::splat(1e-9));
        l += w * (a + Vec3::splat(m * ph_m)) * su;
        k += w * (a + Vec3::splat(m));
        tr *= st;
    }
    (l, k)
}

/// The sky's L1 harmonics for the sun toward `sun`, in the game's units
/// (sun 6 = 120 klx) and the irradiance volumes' signs.
///
/// The sky lights itself (the game samples last frame's sky cube for it), so
/// it is solved here: five rounds settle it.
pub fn sky_sh(sun: Vec3, air: &Air) -> [Vec3; 4] {
    first(sky_sh9(sun, air, 0.0))
}

fn first(c: [Vec3; 9]) -> [Vec3; 4] {
    [c[0], c[1], c[2], c[3]]
}

/// `sky_sh` and the second order after it: xy, yz, 3z2-1, zx, x2-y2, in
/// their own signs. Only the haze is lit by those (skyfog.rs).
fn sky_sh9(sun: Vec3, air: &Air, eye: f32) -> [Vec3; 9] {
    use std::f32::consts::PI;
    let (ne, na) = (16, 32);
    let mut dirs = Vec::with_capacity(ne * na);
    for i in 0..ne {
        let y = (i as f32 + 0.5) / ne as f32;
        let s = (1.0 - y * y).sqrt();
        for j in 0..na {
            let a = (j as f32 + 0.5) / na as f32 * 2.0 * PI;
            let d = Vec3::new(s * a.cos(), y, s * a.sin());
            dirs.push((d, atmosphere(d, sun, air, eye)));
        }
    }
    let basis = |d: Vec3| [0.282095, 0.488603 * d.y, 0.488603 * d.z, 0.488603 * d.x];
    let at = |c: &[Vec3; 9], d: Vec3| {
        let b = basis(d);
        (0..4).map(|k| c[k] * b[k]).sum::<Vec3>().max(Vec3::ZERO)
    };
    let w = 2.0 * PI / (ne * na) as f32;
    let mut c = [Vec3::ZERO; 9];
    for round in 0..5 {
        let mut n = [Vec3::ZERO; 9];
        for &(d, (l, k)) in &dirs {
            let v = l + k * (at(&c, d) * 0.7 + at(&c, -d) * 0.3);
            for (q, b) in basis(d).into_iter().enumerate() {
                n[q] += v * (b * w);
            }
            if round == 4 {
                let q = [1.092548 * d.x * d.y, 1.092548 * d.y * d.z, 0.315392 * (3.0 * d.z * d.z - 1.0), 1.092548 * d.z * d.x, 0.546274 * (d.x * d.x - d.y * d.y)];
                for k in 0..5 {
                    n[4 + k] += v * (q[k] * w);
                }
            }
        }
        c = n;
    }
    c[1] = -c[1];
    c[3] = -c[3];
    c
}

/// What the clouds of this moment do to the sky's harmonics (skyclouds.rs
/// measures the sky on the graphics card), in `sky_sh`'s signs. None until then.
static CLOUDS: std::sync::Mutex<Option<[Vec3; 9]>> = std::sync::Mutex::new(None);

pub fn set_clouds(c: Option<[Vec3; 9]>) {
    *CLOUDS.lock().unwrap() = c;
}

/// The bare air's harmonics as `now` last had them.
static CLEAR: std::sync::Mutex<[Vec3; 9]> = std::sync::Mutex::new([Vec3::ZERO; 9]);

/// What a sky of those harmonics has over the bare air's.
pub fn over_clear(sky: [Vec3; 9]) -> [Vec3; 9] {
    let clear = *CLEAR.lock().unwrap();
    std::array::from_fn(|k| sky[k] - clear[k])
}

/// Until the clouds are measured, the thin cirrus of the game's clear sky:
/// two captured skies are a little warmer than the bare air by the same
/// factors.
const CIRRUS: [Vec3; 3] = [Vec3::new(1.087, 1.049, 1.002), Vec3::new(1.052, 1.003, 0.949), Vec3::new(0.965, 1.01, 1.055)];

fn with_clouds(c: [Vec3; 9]) -> [Vec3; 9] {
    *CLEAR.lock().unwrap() = c;
    match *CLOUDS.lock().unwrap() {
        Some(d) => std::array::from_fn(|k| c[k] + d[k]),
        None => {
            let mut out = c;
            out[..4].copy_from_slice(&with_cirrus(first(c)));
            out
        }
    }
}

fn with_cirrus(c: [Vec3; 4]) -> [Vec3; 4] {
    [c[0] * CIRRUS[0], (c[1] * CIRRUS[1]).min(Vec3::ZERO), c[2] * CIRRUS[2], c[3] * CIRRUS[2]]
}

/// Sun-bounce weight per coefficient: l x y_k (see the module header).
pub fn bounce_sun(sun: Vec3) -> [f32; 4] {
    let zen = sun.y.clamp(-1.0, 1.0).acos().to_degrees();
    let l = 4.0 * (zen / 90.0).min(1.0);
    [l * 0.8340966, l * 1.4446981 * sun.y.max(0.0), l * 1.4446981 * sun.z, -l * 1.4446981 * sun.x]
}

/// Night volume constants of one track: multiplier curve x (gamma, clamp).
/// SceneGraphicsSettings f50 / f51; a track without them gets 1 and no limit.
pub fn night_params(gamma: Option<f32>, clamp: Option<f32>) -> [f32; 2] {
    [gamma.filter(|g| *g > 0.0).unwrap_or(1.0), clamp.filter(|c| *c > 0.0).unwrap_or(1.0e6)]
}

/// The night volumes' multiplier (curve sky::curves::NIGHT_IRRADIANCE, the
/// same value all night).
pub const NIGHT_MULT: f32 = 10.0;

/// One night texel as the game's atlas pass stores it.
pub fn night_texel(c: [f32; 3], [gamma, clamp]: [f32; 2]) -> [f32; 3] {
    c.map(|v| (v * NIGHT_MULT).max(0.0).powf(gamma).min(clamp))
}

/// The uniform's rows: rgb 1.75 x sky_k, w the sun-bounce weight. The clear
/// air's part is kept until the light has moved a quarter degree.
pub fn rows(sun: Vec3, air: &Air) -> [[f32; 4]; 4] {
    if crate::clouds::old_sky() {
        return old_rows(sun, crate::rain::cover());
    }
    let (sh, w) = (now(sun, air), bounce_sun(sun));
    std::array::from_fn(|k| {
        let c = sh[k] * SKY_INTENSITY;
        [c.x, c.y, c.z, w[k]]
    })
}

/// The sky's harmonics of this moment, `sky_sh9`'s, clouds and all.
fn now(sun: Vec3, air: &Air) -> [Vec3; 9] {
    static LAST: std::sync::Mutex<[Option<(Vec3, Air, u32, [Vec3; 9])>; 2]> = std::sync::Mutex::new([None; 2]);
    let mut last = LAST.lock().unwrap();
    // by the eye's height: mixed from the whole kilometres it lies between, by
    // the haze (each costs 30 ms: no more of them than that)
    let n = eye() as u32;
    let t = (1.0 - (-eye().fract() / 1.5).exp()) / (1.0 - (-1.0f32 / 1.5).exp());
    let at = |n: u32| last[n as usize % 2].filter(|(s, a, m, _)| s.dot(sun) > 0.99999 && a == air && *m == n).map(|l| l.3);
    let (low, high) = (at(n), if t < 0.03 { Some([Vec3::ZERO; 9]) } else { at(n + 1) });
    let (low, high) = std::thread::scope(|s| {
        let h = high.is_none().then(|| s.spawn(|| sky_sh9(sun, air, (n + 1) as f32)));
        let low = low.unwrap_or_else(|| sky_sh9(sun, air, n as f32));
        (low, high.or_else(|| h.and_then(|h| h.join().ok())).unwrap_or(low))
    });
    last[n as usize % 2] = Some((sun, *air, n, low));
    if t < 0.03 {
        return with_clouds(low);
    }
    last[(n as usize + 1) % 2] = Some((sun, *air, n + 1, high));
    with_clouds(std::array::from_fn(|k| low[k].lerp(high[k], t)))
}

/// Their second order alone. The old sky has none.
pub fn quad(sun: Vec3, air: &Air) -> [Vec3; 5] {
    if crate::clouds::old_sky() {
        return [Vec3::ZERO; 5];
    }
    let c = now(sun, air);
    std::array::from_fn(|k| c[4 + k])
}

/// `rows` under the old sky: the clear air's harmonics, and as far as the rain
/// closes its deck (`cover`, rain::cover) the deck's.
fn old_rows(sun: Vec3, cover: f32) -> [[f32; 4]; 4] {
    static LAST: std::sync::Mutex<Option<(Vec3, [Vec3; 4], [Vec3; 4])>> = std::sync::Mutex::new(None);
    let mut last = LAST.lock().unwrap();
    let (sh, shut) = match *last {
        Some((s, sh, shut)) if s.dot(sun) > 0.99999 => (sh, shut),
        _ => {
            let (_, sh, shut) = *last.insert((sun, with_cirrus(sky_sh(sun, &Air::CLEAR)), deck_sh(sun)));
            (sh, shut)
        }
    };
    let w = bounce_sun(sun);
    std::array::from_fn(|k| {
        let c = sh[k].lerp(shut[k], cover) * SKY_INTENSITY;
        [c.x, c.y, c.z, w[k] * (1.0 - cover)]
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The old sky's closed deck: brighter toward the sun, darker toward the
    /// horizon, and about as much light under it as under its clear sky.
    #[test]
    fn the_old_closed_deck_lights_the_ground() {
        let sun = Vec3::new(-0.3204539, 0.8138532, 0.4847188);
        let lum = |v: Vec3| v.dot(Vec3::new(0.2126, 0.7152, 0.0722));
        let (l, a) = (Vec3::new(5.5, 5.6, 5.5), deck_ambient(sun, &Air::CLEAR));
        let up = lum(deck(Vec3::Y, sun, l, a, 0.75).0);
        let low = deck(Vec3::new(0.98, 0.2, 0.0), sun, l, a, 0.75);
        assert!((0.25..0.6).contains(&up) && lum(low.0) < 0.5 * up && low.1 < 0.45, "{up} {low:?}");
        let e = |r: [[f32; 4]; 4]| 0.886_227 * r[0][1] - 1.0233 * r[1][1];
        let (clear, shut) = (e(old_rows(sun, 0.0)), e(old_rows(sun, 1.0)));
        assert!((0.8..2.2).contains(&(shut / clear)), "{shut} for {clear}");
    }

    #[test]
    fn night_texels_are_limited_before_they_are_mixed() {
        // beside a warm lamp at the Red Bull Ring (limit 0.03)
        let p = night_params(Some(1.0), Some(0.03));
        let (hot, dim) = (night_texel([0.9, 0.5, 0.2], p), night_texel([0.0; 3], p));
        assert_eq!(hot, [0.03; 3]);
        // half way between them: grey, not the lamp's colour cut unevenly
        let mid: Vec<f32> = (0..3).map(|k| 0.5 * (hot[k] + dim[k])).collect();
        assert!(mid.iter().all(|v| *v == mid[0]));
        for z in [90.0, 180.0, 269.0] {
            assert_eq!(crate::sky::curves::NIGHT_IRRADIANCE.at(z), NIGHT_MULT);
        }
        // no limit, no gamma: the baked light
        assert_eq!(night_texel([0.5; 3], night_params(None, None)), [5.0; 3]);
    }

    /// The sky near a low sun, against the game's own march over its own
    /// sunlight table (a numpy port that repeats the dumped table to three
    /// digits): sun at 5, 2 and 0 deg, looking 3 and 8 deg up toward it and
    /// 60 deg beside it, the sky's own light left out.
    #[test]
    fn the_low_sun_is_the_games() {
        // sun altitude, view elevation, azimuth from the sun, radiance
        const LOW_SUN: [(f32, f32, f32, [f32; 3]); 17] = [
        (10.0, 3.0, 0.0, [2.86007, 1.71271, 0.73932]),
        (10.0, 8.0, 60.0, [0.14487, 0.19714, 0.18000]),
        (5.0, 3.0, 0.0, [4.51042, 1.92662, 0.52920]),
        (5.0, 8.0, 0.0, [1.78644, 0.93279, 0.39402]),
        (5.0, 3.0, 60.0, [0.19295, 0.14507, 0.05665]),
        (5.0, 8.0, 60.0, [0.11920, 0.13667, 0.10399]),
        (2.0, 3.0, 0.0, [5.17513, 1.45831, 0.22109]),
        (2.0, 8.0, 0.0, [0.87433, 0.35812, 0.13336]),
        (2.0, 3.0, 60.0, [0.14131, 0.08057, 0.01925]),
        (2.0, 8.0, 60.0, [0.09012, 0.08563, 0.05601]),
        (0.0, 3.0, 0.0, [1.22235, 0.25284, 0.02568]),
        (0.0, 8.0, 0.0, [0.42122, 0.14421, 0.05950]),
        (0.0, 3.0, 60.0, [0.08890, 0.04041, 0.00632]),
        (0.0, 8.0, 60.0, [0.06032, 0.04981, 0.03084]),
        (-4.0, 3.0, 0.0, [0.05100, 0.02159, 0.00324]),
        (-4.0, 8.0, 0.0, [0.02160, 0.01794, 0.01385]),
        (-4.0, 8.0, 60.0, [0.01056, 0.00781, 0.00595]),
        ];
        let dir = |el: f32, az: f32| {
            let (e, a) = (el.to_radians(), az.to_radians());
            Vec3::new(e.cos() * a.cos(), e.sin(), e.cos() * a.sin())
        };
        for (sun, el, az, want) in LOW_SUN {
            let (l, _) = atmosphere(dir(el, az), dir(sun, 0.0), &Air::CLEAR, 0.002);
            for c in 0..3 {
                let r = l[c] / want[c];
                assert!((0.84..1.16).contains(&r), "sun {sun} el {el} az {az} ch {c}: {} for {}", l[c], want[c]);
            }
        }
    }

    /// Higher up there is less haze: a bluer sky, and more of a low sun (the Red
    /// Bull Ring at seven, 667 m, its sun 19.5 degrees up: the sky's red over
    /// green 0.9 times what it is at the sea, as in the game's picture).
    #[test]
    fn the_air_thins_with_height() {
        assert_eq!([-300.0, 0.0, 14.0, 667.2, 1.0e6, f32::NAN].map(|y| eye_step(y, 0.0)), [0.0, 0.0, 0.01, 0.67, 4.0, 0.0]);
        // (a step is kept until the eye is well past the middle to the next)
        assert_eq!([(16.0, 0.01), (14.0, 0.02), (19.0, 0.01)].map(|(y, was)| eye_step(y, was)), [0.01, 0.02, 0.02]);
        let sun = Vec3::new(0.9426, 0.3339, 0.0034);
        let look = Vec3::new(-0.9, 0.3, 0.3).normalize();
        let [low, high] = [0.0, 0.667].map(|e| atmosphere(look, sun, &Air::CLEAR, e).0);
        let r = (high.x / high.y) / (low.x / low.y);
        assert!((0.86..0.97).contains(&r), "{r}: {high} for {low}");
        let l = light_at(sun, 667.0, &Air::CLEAR) / sun_lux(sun);
        assert!(l.min_element() > 1.02 && l.z > l.x, "{l}");
        let [a, m, b] = [0.0, 0.5, 1.0].map(|e| sky_sh9(sun, &Air::CLEAR, e)[0]);
        assert!(b.x < a.x && b.z / b.x > a.z / a.x, "{a} {b}");
        // (what `now` mixes half way up, against the sky there)
        let mix = a.lerp(b, (1.0 - (-0.5f32 / 1.5).exp()) / (1.0 - (-1.0f32 / 1.5).exp()));
        assert!((mix / m - 1.0).abs().max_element() < 0.02, "{mix} for {m}");
    }

    /// The captured table's first texel; and a dull day's air is greyer,
    /// hazier and sends less of the sun on.
    #[test]
    fn the_light_on_the_clouds() {
        let sun = Vec3::new(-0.3204539, 0.8138532, 0.4847188);
        let a = deck_ambient(Vec3::new(0.6566, 0.7542201, 0.0), &Air::CLEAR);
        for (got, want) in a.to_array().into_iter().zip([0.0217f32, 0.0734, 0.1531]) {
            assert!((got / want - 1.0).abs() < 0.12, "{got} for {want}");
        }
        let (fair, dull) = (Air::of(0.0, SUN), Air::of(1.0, SUN));
        assert_eq!((fair, dull.haze, dull.sun_share), (Air::CLEAR, 225.0, 0.05));
        let (a, b) = (sky_sh(sun, &fair)[0], sky_sh(sun, &dull)[0]);
        assert!(b.z / b.x < 0.6 * a.z / a.x && b.y < 0.6 * a.y, "{a} {b}");
    }

    /// A cloud at 1.5 km keeps a red sun the ground has lost, and by day sees
    /// what the ground sees.
    #[test]
    fn clouds_outlast_the_sunset() {
        let at = |alt: f32| Vec3::new(alt.to_radians().cos(), alt.to_radians().sin(), 0.0);
        let c = high_sun(at(-1.0), 1500.0);
        assert!(c[3] > 0.5 && c[0] > 4.0 * sun_lux(at(-1.0)).x && c[0] > 2.0 * c[2], "{c:?}");
        assert_eq!(high_sun(at(-8.0), 1500.0)[3], 0.0);
        let (c, g) = (high_sun(at(50.0), 1500.0), sun_lux(at(50.0)));
        assert!((0..3).all(|i| (1.0..1.15).contains(&(c[i] / g[i]))), "{c:?} {g}");
    }

    /// The two captured frames' sky coefficients (skysky_shCoefficentTex).
    #[test]
    fn sky_harmonics_match_the_captures() {
        let cases = [
            (Vec3::new(-0.3204539, 0.8138532, 0.4847188),
             [[0.2612, 0.4641, 0.7637], [-0.1945, -0.3361, -0.5847], [0.1181, 0.1602, 0.2311], [0.0748, 0.1003, 0.1379]]),
            (Vec3::new(-0.2172083, 0.7542201, 0.6196553),
             [[0.2756, 0.4776, 0.7681], [-0.1954, -0.3333, -0.5710], [0.1583, 0.2081, 0.2874], [0.0536, 0.0690, 0.0891]]),
        ];
        for (sun, want) in cases {
            let c = sky_sh(sun, &Air::CLEAR);
            let got = [c[0] * CIRRUS[0], c[1] * CIRRUS[1], c[2] * CIRRUS[2], c[3] * CIRRUS[2]];
            for k in 0..4 {
                for ch in 0..3 {
                    let d = got[k][ch] - want[k][ch];
                    assert!(d.abs() < 0.03, "sun {sun} k {k} ch {ch}: {} for {}", got[k][ch], want[k][ch]);
                }
            }
        }
    }

    /// The light in the captured frame's fog (Imola, its cells 7.5 km off,
    /// voxelGridHistory): what a pixel is given, against the cells.
    #[test]
    fn the_haze_is_lit_as_the_captured_one() {
        let sun = Vec3::new(-0.3204539, 0.8138532, 0.4847188);
        let c = with_clouds(sky_sh9(sun, &Air::CLEAR, 0.0));
        for (d, want) in [([0.12f32, -0.19, -0.97], [0.134f32, 0.262, 0.436]), ([0.75, -0.28, -0.61], [0.143, 0.278, 0.466]), ([0.97, -0.22, 0.07], [0.157, 0.289, 0.479]), ([1.0, 0.04, 0.03], [0.121, 0.228, 0.372])] {
            let [x, y, z] = d;
            let s = (c[0] * 0.886227 + (c[1] * y + c[2] * z - c[3] * x) * 1.0233 - c[4] * (1.092548 * x * y) - c[5] * (1.092548 * y * z)
                + c[6] * (0.315392 * (3.0 * z * z - 1.0)) + c[7] * (1.092548 * z * x) + c[8] * (0.546274 * (x * x - y * y))) / std::f32::consts::PI;
            let nu = Vec3::from_array(d).dot(sun);
            let ph = 0.99 * 0.0795775 * (0.48 * (1.01 + 0.13333 * nu).powf(-1.5) + 0.2 * (1.01 + 0.2 * nu).powf(-1.5));
            let l = Vec3::splat(s.dot(Vec3::new(0.2126, 0.7152, 0.0722))).lerp(s, 0.9) * (ph * 40.0);
            for k in 0..3 {
                assert!((l[k] / want[k] - 1.0).abs() < 0.12, "{d:?} {k}: {} for {}", l[k], want[k]);
            }
        }
    }

    /// sunInAtmosphereLux on the ground, Imola's frame (traced in its shaders).
    #[test]
    fn sun_matches_the_capture() {
        let l = sun_lux(Vec3::new(-0.2172083, 0.7542201, 0.6196553));
        assert!((l - Vec3::new(4.949, 4.551, 3.719)).abs().max_element() < 0.01, "{l}");
        assert!(sun_lux(Vec3::new(1.0, -0.05, 0.0).normalize()).max_element() < 0.2);
    }

    /// lightIntensity of the same two frames: 1.57895 and 1.8242.
    #[test]
    fn sun_bounce_matches_the_captures() {
        for (y, want) in [(0.8138532f32, 1.5789542f32), (0.7542201, 1.8242)] {
            let sun = Vec3::new((1.0 - y * y).sqrt(), y, 0.0);
            assert!((bounce_sun(sun)[0] / 0.8340966 - want).abs() < 1e-3);
        }
    }

    /// No sunlight through the ground: a 16-step march stopped short of it
    /// and midnight was as bright as noon.
    #[test]
    fn the_night_is_dark() {
        let noon = sky_sh(Vec3::Y, &Air::CLEAR)[0].y;
        for alt in [-20.0f32, -45.0, -80.0] {
            let a = alt.to_radians();
            let c = sky_sh(Vec3::new(a.cos(), a.sin(), 0.0), &Air::CLEAR)[0];
            assert!(c.max_element() < noon * 1e-3, "alt {alt}: {c} of {noon}");
        }
        // and the sun reddens as it goes down
        let l = sun_lux(Vec3::new(1.0, 0.05, 0.0).normalize());
        assert!(l.x > 3.0 * l.z, "{l}");
    }

    /// The sky dims as the sun sets, and never goes negative. (Not from
    /// noon: the captured sky is a little brighter at 49 deg than at 54.)
    #[test]
    fn sky_dims_into_the_night() {
        let mut last = f32::MAX;
        for alt in [30.0f32, 10.0, 3.0, 0.0, -4.0, -12.0] {
            let a = alt.to_radians();
            let c = sky_sh(Vec3::new(a.cos(), a.sin(), 0.0), &Air::CLEAR);
            assert!(c[0].min_element() >= 0.0 && c[0].y < last, "alt {alt}: {:?}", c[0]);
            last = c[0].y;
        }
    }
}
