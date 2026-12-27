//! The air near the ground as the game has it (its volumetric fog, compute
//! 0519ed00 and 0519db00 of the client exe of 20261211, godrays and the fog
//! volumes aside): a haze that begins a few hundred metres off and thins out
//! with height, a fog on the ground that comes with the weather, and a trace
//! of air in between. All of it is lit by the open sky alone.
//!
//! The game marches it through a box of 128 x 72 x 96 cells; what it has here
//! (no volumes, no lamps) has a closed form, skyfog.wgsl.
//!
//! One hundredth of a density is what a metre of it takes. The haze's 0.1,
//! 400 m and 300 m are the game's own where a track says nothing (a frame
//! capture's cbuffer); SceneGraphicsSettings says what a track has instead.

use glam::Vec3;

/// A track's own air (SceneGraphicsSettings).
#[derive(Clone, Copy, Debug)]
pub struct Place {
    /// haze: density, where it begins, its height above which it thins
    /// (or above the camera, offset by it)
    pub haze: f32,
    pub start: f32,
    pub haze_y: f32,
    pub haze_follows: bool,
    /// the ground fog's height, likewise
    pub fog_y: f32,
    pub fog_follows: bool,
    /// how far the track is drawn: the open air between begins at 1/86 of it
    /// (its first of 32 slices, each 1.149 times as far as the last)
    pub far: f32,
    /// how much of it stands before the open sky, in metres
    pub sky: f32,
    /// the trace near the camera, by the sun's angle; None = the game's 0.005
    pub near: Option<Near>,
}

impl Default for Place {
    fn default() -> Self {
        Place { haze: 0.1, start: 400.0, haze_y: 0.0, haze_follows: false, fog_y: 0.0, fog_follows: false, far: 15000.0, sky: 15000.0, near: None }
    }
}

/// common_assets/curves/omni_haze_density_by_sun_elevation, _1 and _eifel.
const NEAR: [crate::sky::Curve; 3] = [
    crate::sky::Curve(&[(0.0, 0.002), (85.0, 0.002), (95.0, 0.01), (180.0, 0.01)]),
    crate::sky::Curve(&[(0.0, 0.002), (85.0, 0.002), (95.0, 0.025), (180.0, 0.025)]),
    crate::sky::Curve(&[(0.0, 0.002), (85.0, 0.002), (90.0, 0.1), (100.0, 0.1), (180.0, 0.005)]),
];

/// The trace of air near the camera: a number, or one of the game's curves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Near {
    Fixed(f32),
    Curve(usize),
}

impl Near {
    fn at(self, zenith: f32) -> f32 {
        match self {
            Near::Fixed(v) => v,
            Near::Curve(i) => NEAR[i].at(zenith),
        }
    }
}

/// The curve a scene names.
pub fn near_curve(path: &str) -> Near {
    let p = path.to_lowercase();
    Near::Curve(if p.contains("eifel") { 2 } else if p.contains("elevation_1.") { 1 } else { 0 })
}

pub const ROWS: usize = 8;

/// How deep the two layers are, in metres.
const HAZE_DEEP: f32 = 300.0;
const FOG_DEEP: f32 = 50.0; // (skyfog.wgsl has it too)

/// common_assets/curves/volumetrics/ambient_scale_by_sun_angle, which the
/// game cuts off at 40: how strongly the sky lights the fog.
fn sky_scale(zenith: f32) -> f32 {
    crate::sky::Curve(&[(0.0, 100.0), (50.0, 35.0), (97.0, 10.0), (160.0, 10.0)]).at(zenith).min(40.0)
}

static LAST: std::sync::Mutex<Option<([[f32; 4]; ROWS], f32)>> = std::sync::Mutex::new(None);

/// The resolve pass (taa.rs) lays this frame's air over the picture, cars
/// and all: its rows and `Place::sky`, None when each shader has to see to it itself.
pub fn resolve() -> Option<([[f32; 4]; ROWS], f32)> {
    *LAST.lock().unwrap()
}

pub fn set_resolve(r: Option<([[f32; 4]; ROWS], f32)>) {
    *LAST.lock().unwrap() = r;
}

static IN_RESOLVE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Whether this frame has a resolve pass to do it (render.rs says).
pub fn in_resolve() -> bool {
    IN_RESOLVE.load(std::sync::atomic::Ordering::Relaxed)
}

pub fn set_in_resolve(on: bool) {
    IN_RESOLVE.store(on, std::sync::atomic::Ordering::Relaxed);
}

/// The shader's rows: haze (per metre, start, top, depth), fog (per metre,
/// top, where the open air begins, the trace per metre), then the sky's harmonics as they light
/// it, the sun's light the open air scatters + its haze, that air's own
/// scattering + `gain`: what the picture is exposed by, in all light here.
/// `sh` as skyamb::rows has them, `sun` toward the light, `shade` 0..1 how
/// much of the sun the clouds let through here, `fog` the weather's.
pub fn rows(place: &Place, eye: Vec3, sh: &[[f32; 4]; 4], sun: Vec3, air: &crate::skyamb::Air, shade: f32, fog: f32, gain: f32) -> [[f32; 4]; ROWS] {
    let k = crate::envc::f32_or("EVOVIEW_FOG_K", 1.0) * 0.01;
    let zenith = sun.y.clamp(-1.0, 1.0).acos().to_degrees();
    let y = |h: f32, follows: bool| if follows { eye.y + h } else { h };
    let l = gain / crate::skyamb::SKY_INTENSITY;
    let c = |i: usize, w: f32| [sh[i][0] * l, sh[i][1] * l, sh[i][2] * l, w];
    let near = place.near.map_or(0.005, |c| c.at(zenith));
    let s = crate::skyamb::light_at(sun, 290.0, air) * (air.sun_share * gain / (4.0 * std::f32::consts::PI));
    [
        [place.haze * k, place.start, y(place.haze_y, place.haze_follows) + HAZE_DEEP, HAZE_DEEP],
        [fog * k, y(place.fog_y, place.fog_follows) + FOG_DEEP, place.far / 86.2, near * k],
        c(0, sky_scale(zenith) * (shade + 0.5).min(1.0)),
        c(1, sun.x),
        c(2, sun.y),
        c(3, sun.z),
        [s.x, s.y, s.z, air.haze],
        [air.ray.x, air.ray.y, air.ray.z, gain],
    ]
}

/// skyfog.wgsl with a shader's array for the rows, which begin at `first`.
pub fn wgsl(rows: &str, first: usize) -> String {
    let mut s = include_str!("skyfog.wgsl").to_string();
    for i in 0..ROWS {
        s = s.replace(&format!("SKF{i}"), &format!("{rows}[{}]", first + i));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    /// skyfog.wgsl's closed form against the game's own way: the density at
    /// each point, summed along the ray.
    #[test]
    fn the_closed_form_is_the_march() {
        let under = |y: f32, top: f32, deep: f32| {
            let t = (top - y).clamp(0.0, deep);
            (y - (top - deep)).min(0.0) + 0.5 * deep - 0.5 * t * t / deep
        };
        for (a, b) in [(20.0f32, 900.0f32), (150.0, 260.0), (400.0, 10.0), (320.0, 700.0), (-50.0, 30.0)] {
            let (top, deep) = (300.0, 200.0);
            let n = 20000;
            let sum: f32 = (0..n).map(|i| ((top - (a + (b - a) * (i as f32 + 0.5) / n as f32)) / deep).clamp(0.0, 1.0)).sum::<f32>() / n as f32;
            let got = (under(b, top, deep) - under(a, top, deep)) / (b - a);
            assert!((got - sum).abs() < 2e-3, "{a} {b}: {got} for {sum}");
        }
    }

    #[test]
    fn rows_follow_the_place() {
        let sh = [[1.75, 1.75, 1.75, 0.0]; 4];
        let place = Place { fog_follows: true, haze_y: -100.0, ..Default::default() };
        let r = rows(&place, Vec3::new(0.0, 120.0, 0.0), &sh, Vec3::Y, &crate::skyamb::Air::CLEAR, 1.0, 0.1, 1.0);
        assert!((r[0][0] - 0.001).abs() < 1e-7 && r[0][2] == 200.0 && r[1][1] == 170.0 && r[2][3] == 40.0);
        assert!((r[1][0] - 0.001).abs() < 1e-7 && (r[1][3] - 0.00005).abs() < 1e-8);
        assert_eq!(near_curve("x\\omni_haze_density_by_sun_elevation_1.curve").at(120.0), 0.025);
    }
}
