//! Time of day, done the game's way: where the sun is, and what every
//! sun-angle-driven setting reads at that moment.
//!
//! **The sun** (exe 0x142786ce0, read from the shipped binary 2026-10-27) is
//! Paul Schlyter's "How to compute planetary positions": a day number from
//! 2000 Jan 0 (`367y - 7(y + (m+9)/12)/4 + 275m/9 + D - 730530`), his rates
//! for w / e / M / obliquity, one Kepler step for the eccentric anomaly, RA
//! and declination, then local sidereal time `L/15 + 12 + UT + lon/15` and
//! the horizon frame. The engine keeps `(az', zenith)` with
//! `az' = 180 - azimuth` (azimuth from north, clockwise) and builds the light
//! vector (exe 0x142864330) as
//!
//! ```text
//! p = (az' - 90) deg
//! light = (-sin z cos p, -cos z, sin z sin p)       (pointing away from it)
//! ```
//!
//! which is +X east, -Z north - the world evoview draws in, unmirrored.
//! The moon slot (exe 0x142786a20) is the same computation 12 h later and
//! 25 deg lower: there is no lunar orbit.
//!
//! **Sun angle.** Every `*_by_sun_elevation` curve in the game is keyed by
//! the zenith angle, 0 overhead, 90 on the horizon, 180 straight down. The
//! curves that cover 0..360 tell evening from morning: 0..180 is the sun
//! going down, 180..360 coming back up (`angle()`).
//!
//! **Time zones** are the game's own table (content/data/timezones) as it
//! works out: a UTC offset per region, and never daylight saving (its
//! transitions are written 215 years late). Belgium is not in the table and
//! so on UTC. Its frames show both: 13:00 at Imola in August is 12:00 UTC,
//! 10:00 at Spa is 10:00 UTC.
//!
//! What is NOT the game's: the sun and sky colour and brightness. The game's
//! sky is a precomputed atmosphere that has not been decoded, so those come
//! from a small transmittance model (`light()`), normalised so that a high
//! sun reproduces the constants evoview was calibrated with. Every such
//! point is recorded as a strict-mode guess.

use glam::Vec3;
use std::sync::RwLock;

// ------------------------------------------------------------------ clock --

/// The game's TimeZone enum (DateTime.proto).
pub const TZ_NAMES: [&str; 18] = [
    "UTC", "local", "Italy", "Germany", "Belgium", "Spain (Madrid)", "Spain (Barcelona)", "France",
    "Netherlands", "United Kingdom", "Hungary", "Austria", "Australia (Bathurst)", "US (Texas)",
    "South Africa", "US (Pacific)", "Japan", "US (Eastern)",
];

/// UTC offset (hours) of a TimeZone value.
pub fn utc_offset(tz: u32) -> f64 {
    match tz {
        2 | 3 | 5..=8 | 10 | 11 => 1.0,
        12 => 10.0,
        13 => -6.0,
        14 => 2.0,
        15 => -8.0,
        16 => 9.0,
        17 => -5.0,
        _ => 0.0,
    }
}

/// 0 = Sunday.
fn weekday(y: i32, m: u32, d: u32) -> u32 {
    let t = [0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4];
    let y = if m < 3 { y - 1 } else { y };
    ((y + y / 4 - y / 100 + y / 400 + t[(m - 1) as usize] + d as i32) % 7) as u32
}

fn days_in(y: i32, m: u32) -> u32 {
    match m {
        2 if (y % 4 == 0 && y % 100 != 0) || y % 400 == 0 => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

/// Where and when: what the game's DateTimeLocation holds.
#[derive(Clone, Copy, Debug)]
pub struct Clock {
    pub year: i32,
    pub month: u32,
    pub day: u32,
    /// local time of day, minutes
    pub minutes: f64,
    pub lat: f64,
    pub lon: f64,
    pub tz: u32,
}

impl Default for Clock {
    /// The game's default session: 2014-08-15 (the thumbnail rig's date) at
    /// 14:00, at 0 N 0 E until a track says where it is.
    fn default() -> Self {
        Clock { year: 2014, month: 8, day: 15, minutes: 14.0 * 60.0, lat: 0.0, lon: 0.0, tz: 0 }
    }
}

impl Clock {
    /// 0 = Monday .. 6 = Sunday (the traffic curves' week).
    pub fn weekday_mon0(&self) -> u32 {
        (weekday(self.year, self.month, self.day) + 6) % 7
    }

    pub fn hhmm(&self) -> String {
        let m = self.minutes.rem_euclid(1440.0) as u32;
        format!("{:02}:{:02}", m / 60, m % 60)
    }

    /// Move by `mins`, rolling the date over.
    pub fn step(&mut self, mins: f64) {
        self.minutes += mins;
        while self.minutes >= 1440.0 {
            self.minutes -= 1440.0;
            self.day += 1;
            if self.day > days_in(self.year, self.month) {
                self.day = 1;
                self.month += 1;
                if self.month > 12 {
                    self.month = 1;
                    self.year += 1;
                }
            }
        }
        while self.minutes < 0.0 {
            self.minutes += 1440.0;
            if self.day > 1 {
                self.day -= 1;
            } else {
                if self.month > 1 {
                    self.month -= 1;
                } else {
                    self.month = 12;
                    self.year -= 1;
                }
                self.day = days_in(self.year, self.month);
            }
        }
    }
}

// ------------------------------------------------------------------- sun --

/// The sun's (az', zenith) in degrees, exactly as the engine computes them.
pub fn sun_angles(c: &Clock) -> (f64, f64) {
    let ut = c.minutes / 60.0 - utc_offset(c.tz);
    schlyter(c.year, c.month, c.day, ut, c.lat, c.lon, 0.0)
}

/// The moon slot: the sun at UT + 12 h, 25 degrees lower.
pub fn moon_angles(c: &Clock) -> (f64, f64) {
    let ut = c.minutes / 60.0 - utc_offset(c.tz);
    let (az, zen) = schlyter(c.year, c.month, c.day, ut, c.lat, c.lon, 12.0);
    (az, zen + 25.0)
}

fn rev(x: f64) -> f64 {
    x.rem_euclid(std::f64::consts::TAU)
}

fn schlyter(y: i32, m: u32, dd: u32, ut: f64, lat: f64, lon: f64, extra_h: f64) -> (f64, f64) {
    let (yi, mi, di) = (y as i64, m as i64, dd as i64);
    let d = (367 * yi - (7 * (yi + (mi + 9) / 12)) / 4 + (275 * mi) / 9 + di - 730530) as f64 + ut / 24.0;
    let rad = std::f64::consts::PI / 180.0;
    let w = 282.9404 + 4.70935e-5 * d;
    let e = 0.016709 - 1.151e-9 * d;
    let m_deg = 356.047 + 0.9856002585 * d;
    let oblecl = 23.4393 * rad - 3.563e-7 * rad * d;
    let l = rev(w * rad + m_deg * rad);
    let mr = rev(m_deg * rad);
    let ea = rev((m_deg + e / rad * mr.sin() * (1.0 + e * mr.cos())) * rad);
    let x = ea.cos() - e;
    let yv = (1.0 - e * e).max(0.0).sqrt() * ea.sin();
    let r = (x * x + yv * yv).sqrt();
    let mut lon_s = yv.atan2(x) / rad + w;
    if lon_s > 360.0 {
        lon_s -= 360.0;
    }
    let ls = lon_s * rad;
    let (xs, ys) = (r * ls.cos(), r * ls.sin());
    let (xe, ye, ze) = (xs, ys * oblecl.cos(), ys * oblecl.sin());
    let dec = ze.atan2((xe * xe + ye * ye).sqrt());
    let ra = ye.atan2(xe) / rad;
    let mut lst = l / rad / 15.0 + 12.0 + ut + extra_h + lon / 15.0;
    if lst > 24.0 {
        lst -= 24.0;
    }
    let ha = rev((lst * 15.0 - ra) * rad);
    let (x1, y1, z1) = (ha.cos() * dec.cos(), ha.sin() * dec.cos(), dec.sin());
    let la = lat * rad;
    let xh = x1 * la.sin() - z1 * la.cos();
    let zh = x1 * la.cos() + z1 * la.sin();
    let az = rev(y1.atan2(xh) + std::f64::consts::PI);
    let alt = zh.clamp(-1.0, 1.0).asin() / rad;
    let az_out = rev(std::f64::consts::PI - az) / rad;
    (az_out, 90.0 - alt)
}

/// Unit vector TOWARD the body (the negated engine light vector).
pub fn direction(az_out: f64, zenith: f64) -> Vec3 {
    let p = ((az_out - 90.0) as f32).to_radians();
    let z = (zenith as f32).to_radians();
    Vec3::new(z.sin() * p.cos(), z.cos(), -z.sin() * p.sin()).normalize()
}

// ---------------------------------------------------------------- curves --

/// Piecewise-linear curve, points (t, value), clamped at the ends.
#[derive(Clone, Copy)]
pub struct Curve(pub &'static [(f32, f32)]);

impl Curve {
    pub fn at(&self, t: f32) -> f32 {
        let p = self.0;
        if p.is_empty() {
            return 0.0;
        }
        if t <= p[0].0 {
            return p[0].1;
        }
        for w in p.windows(2) {
            let ((t0, v0), (t1, v1)) = (w[0], w[1]);
            if t <= t1 {
                let k = if t1 > t0 { (t - t0) / (t1 - t0) } else { 1.0 };
                return v0 + (v1 - v0) * k;
            }
        }
        p[p.len() - 1].1
    }
}

/// The game's own curves (content/tracks/common_assets), as decoded with the
/// game's protobuf schema. Ship-safe: a handful of numbers, not game files.
pub mod curves {
    use super::Curve;
    /// post_process/natural6/exposure_compensation_1 (EV), the default
    /// (editor/default) and natural7 preset's
    pub const EXPOSURE_COMP: Curve = Curve(&[
        (0.0, -1.2), (40.0, -1.2), (78.0, -0.8), (88.0, 0.5), (90.0, 0.7), (94.0, 4.0), (99.0, 4.5),
        (180.0, 4.5), (261.0, 4.5), (266.0, 4.0), (270.0, 0.7), (272.0, 0.5), (277.0, -0.8),
        (320.0, -1.2), (360.0, -1.2),
    ]);
    /// natural6/min_brightness, max_brightness: the auto-exposure clamp
    pub const MIN_BRIGHTNESS: Curve = Curve(&[
        (0.0, 0.05), (80.0, 0.05), (90.0, 0.45), (96.0, 0.45), (99.0, 1.0), (260.0, 1.0),
        (264.0, 0.45), (270.0, 0.45), (280.0, 0.05), (360.0, 0.05),
    ]);
    pub const MAX_BRIGHTNESS: Curve = Curve(&[
        (0.0, 10.0), (85.0, 10.0), (95.0, 1.0), (100.0, 0.5), (270.0, 0.5), (275.0, 1.0),
        (285.0, 10.0), (360.0, 10.0),
    ]);
    /// natural1/exposure_compensation, min_brightness: the preset the game
    /// drives with (its cbuffer in two captures, sun 49.0 and 54.5 deg up:
    /// key 0.3275 / 0.320 = 2^compensation / 1.2, 0.036 = 0.18 x 0.2)
    pub const N1_COMP: Curve = Curve(&[
        (0.0, -1.6), (65.0, -1.2), (80.0, 0.0), (90.0, 0.8), (96.0, 5.0), (99.0, 6.0), (261.0, 6.0),
        (264.0, 5.0), (270.0, 0.8), (280.0, 0.0), (295.0, -1.2), (360.0, -1.6),
    ]);
    /// natural1/exposure_compensation_by_gloominess (EV over the weather's
    /// 0..1). The field is called multiplicative, but what the game does with
    /// it is take the larger of the two (client exe 20260907 141cb9f20)
    pub const N1_COMP_GLOOM: Curve = Curve(&[(0.0, -2.0), (0.2, -1.5), (0.3, -1.0), (0.9, -0.35), (1.0, -0.35)]);
    pub const N1_MIN: Curve = Curve(&[
        (0.0, 0.2), (65.0, 0.2), (75.0, 1.2), (100.0, 1.6), (264.0, 1.6), (279.0, 1.2), (294.0, 0.2), (360.0, 0.2),
    ]);
    /// natural1/white_balance, tint, master_gamma_4 and master_gain_4 (their
    /// w; x, y and z are 1 throughout) over the sun angle
    pub const N1_WB: Curve = Curve(&[
        (0.0, 0.0), (86.5, 0.0), (90.0, -40.0), (100.0, -50.0), (110.0, -50.0), (260.0, -50.0),
        (263.0, -15.0), (265.0, -5.0), (270.0, 0.0), (360.0, 0.0),
    ]);
    pub const N1_TINT: Curve = Curve(&[
        (0.0, 0.0), (74.2449, -0.2029), (84.7462, -9.5507), (93.1956, -8.1425), (98.0, -4.4768),
        (104.806, 0.0), (262.0, 0.0), (266.0, 60.0), (269.0, 0.0), (360.0, 0.0),
    ]);
    pub const N1_GAMMA: Curve = Curve(&[
        (0.0, 0.85), (80.0, 1.0), (90.0, 1.3), (115.0, 1.2), (245.0, 1.2), (270.0, 1.3), (280.0, 1.0),
        (358.558, 0.85),
    ]);
    pub const N1_GAIN: Curve = Curve(&[
        (0.0, 1.0), (90.0, 1.0), (115.0, 1.3), (245.0, 1.3), (270.0, 1.0), (360.0, 1.0),
    ]);
    /// common_assets/curves/grass_ and surface_material_sun_elevation, w:
    /// how much of a material's LightWrap applies (SunElevationParams_*).
    /// Over the zenith angle, 0..180
    pub const GRASS_WRAP: Curve = Curve(&[(0.0, 0.1), (80.0, 0.1), (90.0, 0.3), (180.0, 0.3)]);
    pub const SURFACE_WRAP: Curve = Curve(&[(0.0, 0.0), (40.0, 0.0), (70.0, 0.5), (90.0, 0.6), (180.0, 0.6)]);
    /// natural1/add_white_balance_by_gloominess (the weather's 0..1). ⚠ Its
    /// neighbours add_master_contrast_, add_master_gamma_ and
    /// add_shadow_gain_by_gloominess are in the package but natural1 names
    /// none of them (nor does any other preset): they darkened the rain
    pub const N1_WB_GLOOM: Curve = Curve(&[(0.0, 0.0), (0.5, 0.0), (0.7, -35.0), (1.0, -25.0)]);
    /// environment: sky_inscatter_offset_skybox (a faint blue that stays in the
    /// sky while the last light goes; its colour 0.3, 0.65, 1), stars_intensity,
    /// sky_inscatter_scale_main_pass: over the sun's zenith angle
    pub const SKY_GLOW: Curve = Curve(&[
        (0.0, 0.0), (85.0, 0.0), (94.0, 0.003), (95.0, 0.003), (96.0, 0.001), (97.0, 0.0005), (98.0, 0.00025), (105.0, 0.0),
    ]);
    pub const STARS: Curve = Curve(&[(84.0, 0.0), (88.0, 0.005), (95.0, 0.015), (180.0, 0.015)]);
    pub const SKY_SCALE: Curve = Curve(&[(96.0, 1.0), (98.0, 0.1), (105.0, 0.25), (120.0, 0.4), (180.0, 0.5)]);
    /// environment: track_roughness_multiplier_global_wetness, over how wet the
    /// track is
    pub const ROAD_BLUR: Curve = Curve(&[(0.0, 0.55), (0.05, 0.6), (0.2, 0.9), (0.4, 1.5), (0.8, 2.0), (1.0, 2.0)]);
    /// environment: night_irradiance (the night IV multiplier)
    pub const NIGHT_IRRADIANCE: Curve = Curve(&[(90.0, 10.0), (270.0, 10.0)]);
    /// environment: box_reflection_probe_intensity (channel x): never below 0.15
    /// (all four channels: r, g, b and their strength)
    pub const BOX_REFLECTION: [Curve; 4] = [
        Curve(&[(0.0, 1.0), (80.0, 1.0), (85.0, 0.37), (90.0, 0.23), (98.0, 0.15), (180.0, 0.15)]),
        Curve(&[(0.0, 1.0), (80.0, 1.0), (85.0, 0.33), (90.0, 0.19), (98.0, 0.1), (180.0, 0.1)]),
        Curve(&[(0.0, 1.0), (80.0, 1.0), (85.0, 0.3), (90.0, 0.15), (98.0, 0.055), (180.0, 0.05)]),
        Curve(&[(0.0, 1.0), (80.0, 1.0), (85.0, 0.3), (90.0, 0.15), (98.0, 0.075), (180.0, 0.07)]),
    ];
    /// night_gsaa_vehicle_itensity_sun_elevation: how far "night" the car
    /// shading is (0 day, 1 night)
    pub const NIGHT: Curve = Curve(&[(0.0, 0.0), (85.0, 0.0), (100.0, 1.0), (250.0, 1.0), (275.0, 0.0), (360.0, 0.0)]);
}

// ----------------------------------------------------------------- state --

/// Everything the renderer reads for one moment of the day.
#[derive(Clone, Copy, Debug)]
pub struct Sky {
    pub clock: Clock,
    /// toward the sun / moon
    pub sun: Vec3,
    pub moon: Vec3,
    /// zenith angle of the sun, degrees
    pub zenith: f32,
    /// the 0..360 curve key
    pub angle: f32,
    /// direct sun radiance multiplier per channel, 1 = evoview's calibrated
    /// noon sun
    pub sun_rgb: [f32; 3],
    /// sky (ambient) multiplier, and its colour at zenith / horizon
    pub sky_k: f32,
    pub zenith_rgb: [f32; 3],
    pub horizon_rgb: [f32; 3],
    /// moonlight, multiplier on the sun's calibrated colour
    pub moon_k: f32,
    /// 0 day .. 1 night
    pub night: f32,
    /// exposure multiplier relative to the calibrated daylight exposure
    pub exposure: f32,
    pub night_iv: f32,
    /// the auto exposure's modelled scene average (game units, DAY_LUM
    /// scale) and the preset's clamp on it at this sun angle
    pub ae_lum: f32,
    pub ae_min: f32,
    pub ae_max: f32,
}

/// Curve key: zenith on the way down (afternoon), 360 - zenith on the way
/// up (morning).
pub fn angle(c: &Clock, zenith: f64) -> f32 {
    let (y, m, d) = (c.year, c.month, c.day);
    let off = utc_offset(c.tz);
    // solar noon: where the zenith angle is smallest; a few minutes either
    // side of the clock's position say which way it is moving
    let probe = |mins: f64| {
        let mut k = *c;
        k.minutes = mins;
        let ut = k.minutes / 60.0 - off;
        schlyter(y, m, d, ut, c.lat, c.lon, 0.0).1
    };
    let later = probe(c.minutes + 2.0);
    let earlier = probe(c.minutes - 2.0);
    if later >= earlier {
        zenith as f32
    } else {
        (360.0 - zenith) as f32
    }
}

/// Sun colour and strength on the ground at altitude `alt_deg`: the game's
/// (skyamb::sun_lux), over the fixed sun's 6 x (1, 0.94, 0.84) that the
/// tracks multiply it by.
fn transmittance(alt_deg: f32) -> [f32; 3] {
    let (s, c) = alt_deg.to_radians().sin_cos();
    let l = crate::skyamb::sun_lux(Vec3::new(c, s, 0.0));
    [l.x / 6.0, l.y / (6.0 * 0.94), l.z / (6.0 * 0.84)]
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn mix3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
}

impl Sky {
    pub fn at(clock: Clock) -> Sky {
        let (az, zen) = sun_angles(&clock);
        Sky::with_sun(clock, direction(az, zen))
    }

    /// The sky of `clock` with the sun toward `sun`.
    fn with_sun(clock: Clock, sun: Vec3) -> Sky {
        let (_, clock_zen) = sun_angles(&clock);
        let zen = sun.y.clamp(-1.0, 1.0).acos().to_degrees() as f64;
        let (maz, mzen) = moon_angles(&clock);
        // (coming up or going down as the clock's sun is)
        let ang = if angle(&clock, clock_zen) > 180.0 { 360.0 - zen as f32 } else { zen as f32 };
        let alt = 90.0 - zen as f32;
        let malt = 90.0 - mzen as f32;
        let c = curves::EXPOSURE_COMP;

        // direct sun: the game's table (the air reddens and dims it), while
        // its half-degree disc is over the horizon. ⚠ The game's table goes
        // on to -1.5 deg (refraction), but the light would then come from
        // under the ground: banked roads turned red. ⚠ It was a fade by eye
        // from +2 to -1 deg on top of the table: half the light at +0.5.
        let t = transmittance(alt);
        let up = smoothstep(-0.27, 0.27, alt);
        let sun_rgb = [t[0] * up, t[1] * up, t[2] * up];

        // sky light: full by day, ~10x down per 3 degrees of twilight,
        // starlight + glow floor at night
        let day_sky = 0.35 + 0.65 * smoothstep(0.0, 35.0, alt);
        let sky_k = if alt >= 0.0 { day_sky } else { (0.35 * 10f32.powf(alt / 3.0)).max(crate::envc::f32_or("EVOVIEW_NIGHT_SKY", 4.0e-5)) };
        let golden = 1.0 - smoothstep(0.0, 12.0, alt);
        let dusk = 1.0 - smoothstep(-8.0, 0.0, alt);
        let zenith_rgb = mix3(mix3([0.38, 0.56, 0.92], [0.30, 0.42, 0.78], golden), [0.10, 0.16, 0.42], dusk);
        let horizon_rgb = mix3(mix3([0.78, 0.82, 0.88], [1.0, 0.62, 0.36], golden), [0.45, 0.32, 0.36], dusk);

        // moonlight: ~1/400000 of the sun is real; the game boosts nights
        // with exposure, so this is about what stays visible after it
        let moon_k = crate::envc::f32_or("EVOVIEW_MOON", 3.0e-5) * smoothstep(-1.0, 5.0, malt);

        // auto exposure, the game's way with a modelled average: adapt to
        // the scene, clamped by the preset's min / max brightness, then
        // 2^compensation. 10 = the daytime ceiling every preset sits on.
        // ⚠ The game's scene average is in its own units, where a clear day
        // sits far above the max-brightness clamp of 10 (exposure is pinned
        // there all day). DAY_LUM is how far above: it decides how late in
        // the dusk the exposure starts to open up. 300 = from about the horizon
        // the horizon, fitted by eye (strict SKY2).
        let lum = crate::envc::f32_or("EVOVIEW_DAY_LUM", 300.0) * (0.6 * sun_rgb[1] + 0.4 * sky_k + 0.6 * moon_k);
        let adapted = lum.clamp(curves::MIN_BRIGHTNESS.at(ang).min(curves::MAX_BRIGHTNESS.at(ang)),
                                curves::MAX_BRIGHTNESS.at(ang).max(0.05));
        let day_adapted = 10.0f32;
        let game = (day_adapted / adapted) * (c.at(ang) - c.at(45.0)).exp2();
        // ⚠ Cap (strict SKY2): never brighter on screen than noon while the
        // scene itself is darker. Without the game's real scene average
        // the compensation curve alone overexposes the dusk ~3x.
        let scene = (0.6 * sun_rgb[1] + 0.4 * sky_k + 0.6 * moon_k).max(1e-6);
        let exposure = game.min(crate::envc::f32_or("EVOVIEW_DUSK_CAP", 0.7) / scene).max(1.0f32.min(game));

        Sky {
            clock,
            sun,
            moon: direction(maz, mzen),
            zenith: zen as f32,
            angle: ang,
            sun_rgb,
            sky_k,
            zenith_rgb,
            horizon_rgb,
            moon_k,
            night: curves::NIGHT.at(ang),
            exposure,
            night_iv: curves::NIGHT_IRRADIANCE.at(zen as f32),
            ae_lum: lum,
            ae_min: curves::MIN_BRIGHTNESS.at(ang).min(curves::MAX_BRIGHTNESS.at(ang)),
            ae_max: curves::MAX_BRIGHTNESS.at(ang).max(0.05),
        }
    }

    /// The direction shadows are cast from: the sun, or the moon at night.
    pub fn key(&self) -> Vec3 {
        if self.sun.y > -0.02 { self.sun } else { self.moon }
    }

    /// Four vec4s for the shaders (render::Uniforms.sky, track frame):
    /// 0 xyz key light dir, w key strength (sun or moon, 1 = calibrated sun)
    /// 1 rgb key colour multiplier, w sky multiplier
    /// 2 rgb sky zenith colour, w night 0..1
    /// 3 rgb sky horizon colour, w night irradiance multiplier
    pub fn pack(&self) -> [[f32; 4]; 4] {
        let k = self.key();
        let (rgb, s) = if self.sun.y > -0.02 {
            (self.sun_rgb, low_sun_at(self.sun.y))
        } else {
            ([0.55, 0.68, 1.0], self.moon_k)
        };
        [
            [k.x, k.y, k.z, s],
            [rgb[0], rgb[1], rgb[2], self.sky_k],
            [self.zenith_rgb[0], self.zenith_rgb[1], self.zenith_rgb[2], self.night],
            [self.horizon_rgb[0], self.horizon_rgb[1], self.horizon_rgb[2], self.night_iv],
        ]
    }

    pub fn describe(&self) -> String {
        format!(
            "{} {:04}-{:02}-{:02} ({}) sun alt {:.1} deg, curve angle {:.0}, exposure x{:.1}",
            self.clock.hhmm(), self.clock.year, self.clock.month, self.clock.day,
            TZ_NAMES.get(self.clock.tz as usize).unwrap_or(&"?"), 90.0 - self.zenith, self.angle,
            self.exposure)
    }
}

static CLOCK: RwLock<Option<Clock>> = RwLock::new(None);
/// Bumped on every change, so per-frame users can tell when to re-bake.
static GEN: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// The clock in use. Starts from the default, the track's location (`place`)
/// and the --date / --tod flags.
pub fn clock() -> Clock {
    if let Some(c) = *CLOCK.read().unwrap() {
        return c;
    }
    let mut c = Clock::default();
    apply_flags(&mut c);
    *CLOCK.write().unwrap() = Some(c);
    c
}

pub fn set(c: Clock) {
    *CLOCK.write().unwrap() = Some(c);
    GEN.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
}

pub fn generation() -> u32 {
    GEN.load(std::sync::atomic::Ordering::Relaxed)
}

/// Put the clock where the track is (Track Info coordinates and time zone).
pub fn place(lat: f64, lon: f64, tz: u32) {
    let mut c = clock();
    c.lat = lat;
    c.lon = lon;
    c.tz = tz;
    set(c);
}

pub fn step(mins: f64) {
    let mut c = clock();
    c.step(mins);
    set(c);
}

pub fn now() -> Sky {
    static CACHE: RwLock<Option<(u32, Sky)>> = RwLock::new(None);
    let g = generation();
    if let Some((cg, s)) = *CACHE.read().unwrap() {
        if cg == g {
            return s;
        }
    }
    let mut s = Sky::at(clock());
    // EVOVIEW_SUN_DIR="x,y,z": toward the sun, world space (a game frame
    // capture's lightDirection, for matched comparisons)
    if let Ok(v) = crate::envc::var("EVOVIEW_SUN_DIR") {
        let p: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        if p.len() == 3 {
            s = Sky::with_sun(clock(), Vec3::new(p[0], p[1], p[2]).normalize());
        }
    }
    *CACHE.write().unwrap() = Some((g, s));
    s
}

/// The light in the sky above the weather: toward it, and how strong it is
/// before the air (game units). The sun's until it is 96 degrees off the
/// zenith, on its last four sinking to the moon's 80 lux; then the moon
/// (exe 20261209 0x1421f4a90).
pub fn light_above() -> (Vec3, Vec3) {
    const SUN: Vec3 = Vec3::new(5.65, 6.05, 6.0);
    const MOON: Vec3 = Vec3::splat(80.0 * 5e-5);
    if !active() {
        return (crate::render::SUN.normalize(), SUN);
    }
    let s = now();
    let zenith = s.sun.y.clamp(-1.0, 1.0).acos().to_degrees();
    // (the old sky's night is a gradient of its own)
    if crate::clouds::old_sky() {
        return (s.sun, SUN);
    }
    if zenith > 96.0 {
        return (s.moon, MOON);
    }
    (s.sun, SUN.lerp(MOON, ((zenith - 92.0) / 4.0).clamp(0.0, 1.0)))
}

/// How much of the direct sun the game leaves at this height of it
/// (sunShadowingFactor in its frames: 0.945 at 80.55 degrees off the zenith,
/// 0.223 at 87.77): a straight line from 80 to 90.
pub fn low_sun_at(y: f32) -> f32 {
    (9.0 - 0.1 * y.clamp(-1.0, 1.0).acos().to_degrees()).clamp(0.0, 1.0)
}

/// The shader block (`Sky::pack`) in use: the time of day once one is
/// chosen, else the calibrated fixed sun the viewer always had.
pub fn block() -> [[f32; 4]; 4] {
    let mut b = fair_block();
    // a dull day: no sun, and (the old gradient sky) a flat grey
    let (r, sun) = if crate::clouds::old_sky() {
        (crate::rain::cover(), 1.0 - 0.92 * crate::rain::cover())
    } else {
        let w = crate::weather::now();
        (w.dull(), w.sun())
    };
    if r > 0.0 {
        b[0][3] *= sun;
        for row in [2usize, 3] {
            let l = b[row][0] * 0.3 + b[row][1] * 0.59 + b[row][2] * 0.11;
            for c in 0..3 {
                b[row][c] += (l * 0.85 - b[row][c]) * r;
            }
        }
        b[1][3] *= 1.0 - 0.25 * r;
    }
    b
}

/// `block` under a clear sky.
pub fn fair_block() -> [[f32; 4]; 4] {
    if active() {
        let mut b = now().pack();
        if now().sun.y > -0.02 {
            let l = crate::skyamb::sun_lift(now().sun);
            (0..3).for_each(|c| b[1][c] *= l[c]);
        }
        b
    } else {
        let d = crate::render::SUN.normalize();
        [
            [d.x, d.y, d.z, 1.0],
            [1.0, 1.0, 1.0, 1.0],
            [0.38, 0.56, 0.92, 0.0],
            [0.78, 0.82, 0.88, 0.0],
        ]
    }
}

/// How bright the grey floor is that stands in the game's reflections below
/// the horizon, in the sun's units: its light over 4 pi times 0.2353 (frameData
/// skyFloorDiffuseReflectance), under a clear sky's air (track.rs has the
/// weather's). Clouds and a sun half gone do not shade it: they are in the
/// game's shadow term, sunShadowingFactor, not in its light.
pub fn floor() -> f32 {
    let b = fair_block();
    let day = !active() || now().sun.y > -0.02;
    let l = 0.2126 * b[1][0] + 0.7152 * 0.94 * b[1][1] + 0.0722 * 0.84 * b[1][2];
    0.2353 / (4.0 * std::f32::consts::PI) * l * if day { 1.0 } else { b[0][3] }
}

/// How much of `floor` the track's reflections take (EVOVIEW_SKY_FLOOR sets
/// it): all of it in the dry, none on a wet track, where metal mirrors a grey
/// ground as it did before. ⚠ The game's shaders have no such rule. But with
/// their floor its pictures in the wet are not met: half too dark in the
/// grooves of Spa's pit wall in the rain, half too bright under the roof of Red
/// Bull Ring's stand; in the dry it is right under the stands of Imola. What is
/// missing in the wet is not known.
pub fn floor_share(wetness: f32) -> f32 {
    crate::envc::f32_or("EVOVIEW_SKY_FLOOR", 1.0 - (wetness * 5.0).clamp(0.0, 1.0))
}

/// Exposure multiplier on top of the calibrated outdoor exposure.
pub fn exposure() -> f32 {
    if active() { now().exposure } else { 1.0 }
}

/// (modelled scene average, min, max brightness) for the auto exposure's
/// clamp. Without a time of day: the calibrated noon (natural6 noon clamp).
pub fn ae_clamp() -> (f32, f32, f32) {
    if active() {
        let s = now();
        (s.ae_lum, s.ae_min, s.ae_max)
    } else {
        (crate::envc::f32_or("EVOVIEW_DAY_LUM", 300.0), 0.05, 10.0)
    }
}

/// Direction shadows are cast from.
pub fn key_dir() -> Vec3 {
    let b = block()[0];
    Vec3::new(b[0], b[1], b[2]).normalize()
}

/// Whether a time of day has been chosen (by flag or key): until then the
/// viewer keeps its calibrated fixed sun, so old shots do not change.
pub fn active() -> bool {
    ACTIVE.load(std::sync::atomic::Ordering::Relaxed)
}

static ACTIVE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub fn activate() {
    ACTIVE.store(true, std::sync::atomic::Ordering::Relaxed);
    GEN.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
}

/// --tod HH:MM and --date YYYY-MM-DD (also EVOVIEW_TOD / EVOVIEW_DATE).
fn apply_flags(c: &mut Clock) {
    let args: Vec<String> = std::env::args().collect();
    let flag = |name: &str, env: &str| {
        args.iter().position(|a| a == name).and_then(|i| args.get(i + 1).cloned())
            .or_else(|| crate::envc::var(env).ok())
    };
    if let Some(t) = flag("--tod", "EVOVIEW_TOD") {
        let p: Vec<f64> = t.split(':').filter_map(|x| x.trim().parse().ok()).collect();
        if let Some(h) = p.first() {
            c.minutes = h * 60.0 + p.get(1).copied().unwrap_or(0.0);
            ACTIVE.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }
    if let Some(d) = flag("--date", "EVOVIEW_DATE") {
        let p: Vec<i64> = d.split('-').filter_map(|x| x.trim().parse().ok()).collect();
        if p.len() == 3 {
            c.year = p[0] as i32;
            c.month = (p[1] as u32).clamp(1, 12);
            c.day = (p[2] as u32).clamp(1, 31);
            ACTIVE.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noon_is_high_and_midnight_is_low() {
        // Monza, 21 June, local noon-ish vs midnight
        let mut c = Clock { year: 2025, month: 6, day: 21, minutes: 12.0 * 60.0 + 30.0,
                            lat: 45.62, lon: 9.28, tz: 2 };
        let (_, z) = sun_angles(&c);
        assert!((90.0 - z - 67.0).abs() < 1.5, "noon altitude {}", 90.0 - z);
        c.minutes = 60.0;
        assert!(sun_angles(&c).1 > 100.0);
    }

    #[test]
    fn morning_sun_is_in_the_east() {
        // equator, equinox, 07:00 UTC at 0 E: sun low in the east (+X)
        let c = Clock { year: 2025, month: 3, day: 20, minutes: 7.0 * 60.0, lat: 0.0, lon: 0.0, tz: 0 };
        let (az, zen) = sun_angles(&c);
        let d = direction(az, zen);
        assert!(d.x > 0.9 && d.y > 0.1, "{d:?}");
    }

    #[test]
    fn thumbnail_rig_sun() {
        // the game's thumbnail date at 0/0: ~57 deg up
        let c = Clock::default();
        let c = Clock { minutes: 600.0, ..c };
        let (_, z) = sun_angles(&c);
        assert!((90.0 - z - 57.0).abs() < 1.5, "{}", 90.0 - z);
    }

    #[test]
    fn material_wrap_curves() {
        // two Imola frame captures: the sun 41.04 deg off the zenith,
        // surfaceMaterialsParams.w 0.01739, grassMaterialsParams.w 0.1
        assert!((curves::SURFACE_WRAP.at(41.0436) - 0.01739).abs() < 1e-4);
        assert_eq!(curves::GRASS_WRAP.at(41.04), 0.1);
        assert_eq!(curves::GRASS_WRAP.at(120.0), 0.3);
    }

    /// sunShadowingFactor in the game's own frames (Bathurst 17:00, Imola
    /// 19:00, a clear noon)
    #[test]
    fn the_low_sun_fades() {
        for (y, want) in [(0.16421f32, 0.944997f32), (0.038933, 0.222978), (0.85, 1.0), (-0.05, 0.0)] {
            assert!((low_sun_at(y) - want).abs() < 2e-3, "{y}: {} for {want}", low_sun_at(y));
        }
    }

    /// Where the sun stands in the game's own frames, 15 August 2014 (its
    /// frame cbuffers' sunDirection, turned round).
    #[test]
    fn the_sun_is_where_the_game_has_it() {
        for (h, lat, lon, tz, want) in [
            (13.0, 44.34, 11.71, 2, [-0.185668, 0.850027, 0.492931]),
            (19.0, 44.34, 11.71, 2, [-0.953773, 0.038933, -0.297995]),
            (10.0, 50.437, 5.971, 4, [0.404777, 0.749087, 0.524427]),
            (15.0, 34.843, 136.54, 16, [-0.691969, 0.69676, 0.188955]),
            (13.0, 36.584, -121.753, 15, [-0.206033, 0.904677, 0.372975]),
            (9.0, 51.357, 0.263, 9, [0.690773, 0.614642, 0.380851]),
        ] {
            let c = Clock { year: 2014, month: 8, day: 15, minutes: h * 60.0, lat, lon, tz };
            let (az, zen) = sun_angles(&c);
            let d = direction(az, zen);
            assert!((d - Vec3::from_array(want)).length() < 0.01, "{h} {tz}: {d} for {want:?}");
        }
    }

    #[test]
    fn the_floor_is_the_drys() {
        // clear and overcast; the game's drizzle, rain and damp track
        assert_eq!([0.0, 0.3, 0.7].map(floor_share), [1.0, 0.0, 0.0]);
        assert!((floor_share(0.1) - 0.5).abs() < 1e-6);
    }

    #[test]
    fn evening_and_morning_keys() {
        let mut c = Clock { year: 2025, month: 6, day: 21, minutes: 18.0 * 60.0, lat: 45.6, lon: 9.3, tz: 2 };
        let (_, z) = sun_angles(&c);
        assert!(angle(&c, z) < 180.0);
        c.minutes = 8.0 * 60.0;
        let (_, z) = sun_angles(&c);
        assert!(angle(&c, z) > 180.0);
    }
}

