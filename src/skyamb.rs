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

const R0: f32 = 6_360_000.0;
const R1: f32 = 6_460_000.0;
const RAY: Vec3 = Vec3::new(5.802e-6, 13.558e-6, 33.1e-6);
const OZONE: Vec3 = Vec3::new(0.650e-6, 1.881e-6, 0.085e-6);
const MIE_S: f32 = 3.996e-6;
const MIE_E: f32 = 4.40e-6;
const EYE: f32 = 200.0;

pub const SKY_INTENSITY: f32 = 1.75;
pub const BOUNCE: f32 = 0.5;

fn ext(h: f32) -> Vec3 {
    RAY * (-h / 8000.0).exp()
        + Vec3::splat(MIE_E * (-h / 1200.0).exp())
        + OZONE * (1.0 - (h - 25_000.0).abs() / 15_000.0).max(0.0)
}

fn hit(r: f32, mu: f32, rad: f32) -> (f32, f32) {
    let b = r * mu;
    let d = b * b - (r - rad) * (r + rad);
    if d < 0.0 {
        return (-1.0, -1.0);
    }
    (-b - d.sqrt(), -b + d.sqrt())
}

fn exp3(v: Vec3) -> Vec3 {
    Vec3::new(v.x.exp(), v.y.exp(), v.z.exp())
}

/// Sunlight left at radius `r` for a sun at cosine-zenith `mus`.
fn sun_tr(r: f32, mus: f32) -> Vec3 {
    if hit(r, mus, R0).0 > 0.0 {
        return Vec3::ZERO;
    }
    let far = hit(r, mus, R1).1;
    let mut od = Vec3::ZERO;
    for i in 0..8 {
        let (f0, f1) = (i as f32 / 8.0, (i + 1) as f32 / 8.0);
        let t = far * (f0 * f0 + f1 * f1) * 0.5;
        let rr = (r * r + t * t + 2.0 * r * t * mus).sqrt();
        od += ext(rr - R0) * (far * (f1 * f1 - f0 * f0));
    }
    exp3(-od)
}

/// Clear-sky radiance along `d` (above the horizon) for a sun of
/// illuminance 1: track.wgsl `atmosphere`.
fn atmosphere(d: Vec3, sun: Vec3) -> Vec3 {
    use std::f32::consts::PI;
    let r0 = R0 + EYE;
    let tmax = hit(r0, d.y, R1).1;
    let nu = d.dot(sun);
    let ph_r = 3.0 / (16.0 * PI) * (1.0 + nu * nu);
    let g = 0.8f32;
    let ph_m = (1.0 - g * g) / (4.0 * PI * (1.0 + g * g - 2.0 * g * nu).max(1e-4).powf(1.5));
    let (mut l, mut tr) = (Vec3::ZERO, Vec3::ONE);
    let n = 24;
    for i in 0..n {
        let (f0, f1) = (i as f32 / n as f32, (i + 1) as f32 / n as f32);
        let p = Vec3::new(0.0, r0, 0.0) + d * (tmax * (f0 * f0 + f1 * f1) * 0.5);
        let dt = tmax * (f1 * f1 - f0 * f0);
        let rr = p.length();
        let h = rr - R0;
        let sr = RAY * (-h / 8000.0).exp();
        let sm = Vec3::splat(MIE_S * (-h / 1200.0).exp());
        let e = ext(h);
        let src = sun_tr(rr, p.dot(sun) / rr) * (sr * ph_r + sm * ph_m + 0.5 * (sr + sm) / (4.0 * PI));
        let st = exp3(-e * dt);
        l += tr * src * (Vec3::ONE - st) / e.max(Vec3::splat(1e-12));
        tr *= st;
    }
    l
}

/// The sky's L1 harmonics for the sun toward `sun`, in the game's units
/// (sun 6 = 120 klx) and the irradiance volumes' signs.
pub fn sky_sh(sun: Vec3) -> [Vec3; 4] {
    use std::f32::consts::PI;
    let (ne, na) = (16, 32);
    let mut c = [Vec3::ZERO; 4];
    for i in 0..ne {
        let y = (i as f32 + 0.5) / ne as f32;
        let s = (1.0 - y * y).sqrt();
        for j in 0..na {
            let a = (j as f32 + 0.5) / na as f32 * 2.0 * PI;
            let d = Vec3::new(s * a.cos(), y, s * a.sin());
            let l = atmosphere(d, sun);
            c[0] += l * 0.282095;
            c[1] += l * (0.488603 * d.y);
            c[2] += l * (0.488603 * d.z);
            c[3] += l * (0.488603 * d.x);
        }
    }
    // the game's sky is 9.1x this atmosphere's in every channel (within 3 %)
    let k = 9.1 * 2.0 * PI / (ne * na) as f32;
    let c = c.map(|v| v * k);
    // Its first band leans further toward the sun (its aureole and the lit
    // clouds) and less toward the zenith; fitted to the two captured sets
    // (sun 54.5 and 49.0 deg up), within 0.02 on every channel.
    let t = sun_tr(R0 + EYE, sun.y);
    let lean = c[0] * 0.342 + t * 0.1048;
    let up = c[1] + lean * sun.y.max(0.0) - (c[0] * 0.232 + t * 0.0477);
    let z = c[2] + lean * sun.z;
    let x = c[3] + lean * sun.x;
    [c[0], -up.max(Vec3::ZERO), z, -x]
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

    /// lightIntensity of the same two frames: 1.57895 and 1.8242.
    #[test]
    fn sun_bounce_matches_the_captures() {
        for (y, want) in [(0.8138532f32, 1.5789542f32), (0.7542201, 1.8242)] {
            let sun = Vec3::new((1.0 - y * y).sqrt(), y, 0.0);
            assert!((bounce_sun(sun)[0] / 0.8340966 - want).abs() < 1e-3);
        }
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
