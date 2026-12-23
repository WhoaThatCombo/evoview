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
const RAY: Vec3 = Vec3::new(0.003801866, 0.01355799, 0.0331);
const OZONE: Vec3 = Vec3::new(0.0004550002, 0.0013167, 0.00005950036);
const MIE_S: f32 = 0.003996;
const MIE_E: f32 = 0.0037;
const SUN: Vec3 = Vec3::new(5.65, 6.05, 6.0);
const REFRACTION: Vec3 = Vec3::new(0.022, 0.027, 0.03);
const EYE: f32 = 0.2;

pub const SKY_INTENSITY: f32 = 1.75;
pub const BOUNCE: f32 = 0.5;

/// Air and haze at `h` km, relative to the ground's.
fn dens(h: f32) -> (f32, f32) {
    let h = h.max(0.0);
    ((-h / 8.4).exp(), 9.0 * (-h / 1.5).exp())
}

fn exp3(v: Vec3) -> Vec3 {
    Vec3::new(v.x.exp(), v.y.exp(), v.z.exp())
}

/// Sunlight at radius `r` for a sun at cosine-zenith `mus`: the game's march
/// (051982e0), 0.5 km and growing by 1.3 until it leaves the air; black
/// behind the earth.
fn sun_at(r: f32, mus: f32) -> Vec3 {
    if mus < 0.0 && r * r * (1.0 - mus * mus) < R0 * R0 {
        return Vec3::ZERO;
    }
    let (mut od, mut t, mut ds) = (Vec3::ZERO, 0.0f32, 0.5f32);
    for _ in 0..24 {
        let h = ((r * r + t * t + 2.0 * r * t * mus).max(0.0).sqrt() - R0).max(0.0);
        let (air, haze) = dens(h);
        let q = ((h - 24.0).abs() * 0.04).min(1.0);
        od += (RAY * air + Vec3::splat(MIE_E * haze) + OZONE * (1.0 - q * q * (3.0 - 2.0 * q))) * ds;
        t += ds;
        ds *= 1.3;
    }
    SUN * exp3(-od)
}

/// The sun's light on the ground (game units, 1 = 20000 lux) for the sun
/// toward `sun`: sunInAtmosphereLux's lowest row, 0.29 km up. The air lifts
/// each colour's sun by its own refraction.
pub fn sun_lux(sun: Vec3) -> Vec3 {
    let one = |c: usize| sun_at(R0 + 0.29, (sun + Vec3::Y * REFRACTION[c]).normalize().y)[c];
    Vec3::new(one(0), one(1), one(2))
}

/// The haze's phase x 4 pi (track.wgsl atm_phase_mie).
fn phase_mie(nu: f32) -> f32 {
    let x = (nu.acos() / std::f32::consts::PI).sqrt();
    [448.735f32, -1857.414, 2968.6325, -2274.1432, 843.8686, -133.9555, -1.8837, 4.4072]
        .iter().fold(0.0, |a, c| a * x + c).exp()
}

/// Clear-sky radiance along `d` (above the horizon): track.wgsl `atmosphere`,
/// as (the sun's part, the part per unit of ambient light).
fn atmosphere(d: Vec3, sun: Vec3) -> (Vec3, Vec3) {
    use std::f32::consts::PI;
    let r0 = R0 + EYE;
    let b = r0 * d.y;
    let tmax = -b + (b * b - (r0 - R0 - 100.0) * (r0 + R0 + 100.0)).max(0.0).sqrt();
    let nu = d.dot(sun).clamp(-1.0, 1.0);
    let ph_r = ((nu * 0.8 + 0.5) * nu + 1.2) * PI / 4.0;
    let ph_m = phase_mie(nu);
    let up = (sun + Vec3::Y * 0.0265).normalize();
    let (mut l, mut k, mut tr) = (Vec3::ZERO, Vec3::ZERO, Vec3::ONE);
    let n = 24;
    for i in 0..n {
        let (f0, f1) = (i as f32 / n as f32, (i + 1) as f32 / n as f32);
        let p = Vec3::new(0.0, r0, 0.0) + d * (tmax * (f0 * f0 + f1 * f1) * 0.5);
        let rr = p.length();
        let (air, haze) = dens(rr - R0);
        let su = sun_at(rr, p.dot(up) / rr) / (4.0 * PI);
        let (a, m) = (RAY * (air * ph_r), MIE_S * haze);
        let e = RAY * air + Vec3::splat(MIE_E * haze);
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
pub fn sky_sh(sun: Vec3) -> [Vec3; 4] {
    use std::f32::consts::PI;
    let (ne, na) = (16, 32);
    let mut dirs = Vec::with_capacity(ne * na);
    for i in 0..ne {
        let y = (i as f32 + 0.5) / ne as f32;
        let s = (1.0 - y * y).sqrt();
        for j in 0..na {
            let a = (j as f32 + 0.5) / na as f32 * 2.0 * PI;
            let d = Vec3::new(s * a.cos(), y, s * a.sin());
            dirs.push((d, atmosphere(d, sun)));
        }
    }
    let basis = |d: Vec3| [0.282095, 0.488603 * d.y, 0.488603 * d.z, 0.488603 * d.x];
    let at = |c: &[Vec3; 4], d: Vec3| {
        let b = basis(d);
        (0..4).map(|k| c[k] * b[k]).sum::<Vec3>().max(Vec3::ZERO)
    };
    let w = 2.0 * PI / (ne * na) as f32;
    let mut c = [Vec3::ZERO; 4];
    for _ in 0..5 {
        let mut n = [Vec3::ZERO; 4];
        for &(d, (l, k)) in &dirs {
            let v = l + k * (at(&c, d) * 0.7 + at(&c, -d) * 0.3);
            for (q, b) in basis(d).into_iter().enumerate() {
                n[q] += v * (b * w);
            }
        }
        c = n;
    }
    // The captured skies have thin cirrus in them (weather CLEAR): warmer and
    // brighter than the bare air by the same factors in both frames.
    const CIRRUS: [Vec3; 3] = [Vec3::new(1.208, 1.121, 1.046), Vec3::new(1.174, 1.08, 0.996), Vec3::new(1.09, 1.11, 1.11)];
    [c[0] * CIRRUS[0], -(c[1] * CIRRUS[1]).max(Vec3::ZERO), c[2] * CIRRUS[2], -c[3] * CIRRUS[2]]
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

/// The uniform's rows: rgb 1.75 x sky_k, w the sun-bounce weight. Cached
/// until the sun has moved a quarter degree. `cover` (rain::cover) 0..1 greys and evens the
/// sky out, as the drawn sky (track.wgsl sky_physical).
pub fn rows(sun: Vec3, cover: f32) -> [[f32; 4]; 4] {
    static LAST: std::sync::Mutex<Option<(Vec3, [Vec3; 4])>> = std::sync::Mutex::new(None);
    let mut last = LAST.lock().unwrap();
    let sh = match *last {
        Some((s, sh)) if s.dot(sun) > 0.99999 => sh,
        _ => {
            let sh = sky_sh(sun);
            *last = Some((sun, sh));
            sh
        }
    };
    let w = bounce_sun(sun);
    std::array::from_fn(|k| {
        let mut c = sh[k];
        if cover > 0.0 {
            let l = c.dot(Vec3::new(0.3, 0.59, 0.11));
            c = c.lerp(Vec3::splat(l * 0.85), cover) * (1.0 - 0.25 * cover);
            if k >= 2 {
                c *= 1.0 - 0.75 * cover;
            }
        }
        c *= SKY_INTENSITY;
        [c.x, c.y, c.z, w[k] * (1.0 - cover)]
    })
}

#[cfg(test)]
mod tests {
    use super::*;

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
            let got = sky_sh(sun);
            for k in 0..4 {
                for ch in 0..3 {
                    let d = got[k][ch] - want[k][ch];
                    assert!(d.abs() < 0.03, "sun {sun} k {k} ch {ch}: {} for {}", got[k][ch], want[k][ch]);
                }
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
        let noon = sky_sh(Vec3::Y)[0].y;
        for alt in [-20.0f32, -45.0, -80.0] {
            let a = alt.to_radians();
            let c = sky_sh(Vec3::new(a.cos(), a.sin(), 0.0))[0];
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
            let c = sky_sh(Vec3::new(a.cos(), a.sin(), 0.0));
            assert!(c[0].min_element() >= 0.0 && c[0].y < last, "alt {alt}: {:?}", c[0]);
            last = c[0].y;
        }
    }
}
