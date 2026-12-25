// SPDX-License-Identifier: GPL-3.0-or-later

//! An AC1 car's dash as AC1 draws it, so an AC1 car read natively is a true
//! reference for its conversion: needles, digital readouts, LEDs.
//!
//! - `analog_instruments.ini`: per gauge OBJECT_NAME, ZERO, STEP, MIN_VALUE
//!   and an optional inline LUT (degrees by value); `analog_speed_curve.lut`
//!   / `analog_rpm_curve.lut` / `analog_turbo_curve.lut` replace the speed /
//!   rpm / boost mapping. The needle turns about its node's own Z by
//!   ZERO + (value - MIN_VALUE) x STEP, held at ZERO below MIN_VALUE (the
//!   alfa_romeo_giulietta_qv water gauge: ZERO 0, STEP 2.2375, MIN_VALUE 50
//!   and LUT 50=3 | 90=91 | 130=179 agree). PLACE_HOLDER needles sit at ZERO.
//! - `digital_instruments.ini` `[ITEM_n]`: text in the XY plane of the
//!   PARENT null (the car pipeline's DISPLAY_DATA: X to the driver's left, Y
//!   up, Z out of the screen), in AC1's bitmap fonts (`content\fonts\<FONT>.png`:
//!   a 4096 x 64 strip, `.txt` the u where each of ASCII 32..126 starts),
//!   SIZE metres per cell height, COLOR / 255 x INTENSITY as its emission.
//!   RPM_GRAPH: TEXTURE_TOP over TEXTURE_BASE up to the rpm fraction.
//! - LEDs: `[LED_n]` meshes take EMISSIVE above RPM_SWITCH and blink at
//!   BLINK_HZ above BLINK_SWITCH (the pipeline's "first method": the mesh is
//!   always there); `[RPM_SERIE_n]`, `[TURBO_BOOST_SERIE_n]`,
//!   `[SPEED_SERIE_n]`, `[WATER_TEMP_n]`, `[FUEL_n]` meshes are hidden until
//!   their value passes their step (the "second method").

use crate::carrig::Gauge;
use std::path::Path;
use std::sync::Arc;

use super::car::data_file;
use super::ini::{parse_inline_lut, parse_lut, Ini};

// ------------------------------------------------------------------ needles --

#[derive(Clone, Debug)]
pub struct NeedleDef {
    pub node: String,
    pub gauge: Gauge,
    /// (value, degrees), sorted
    pub lut: Vec<(f32, f32)>,
}

fn gauge_of(sec: &str) -> Option<(Gauge, f32)> {
    let s = sec.to_ascii_uppercase();
    // (gauge, the top of the value range a ZERO / STEP line is drawn to)
    Some(if s.starts_with("RPM_INDICATOR") {
        (Gauge::Rpm, 25000.0)
    } else if s.starts_with("SPEED_INDICATOR") {
        (Gauge::Speed, 600.0)
    } else if s.starts_with("TURBO_INDICATOR") {
        (Gauge::Turbo, 6.0)
    } else if s.starts_with("FUEL_INDICATOR") {
        (Gauge::Fuel, 300.0)
    } else if s.starts_with("WATER_TEMP") || s == "TEMP_INDICATOR" {
        (Gauge::WaterTemp, 250.0)
    } else if s.starts_with("OIL_TEMP") {
        (Gauge::OilTemp, 250.0)
    } else if s.starts_with("FUEL_PRESSURE") {
        (Gauge::FuelPressure, 20.0)
    } else if s.starts_with("OIL_PRESS") {
        (Gauge::OilPressure, 20.0)
    } else if s.starts_with("PLACE_HOLDER") {
        (Gauge::Placeholder, 1.0)
    } else {
        return None;
    })
}

pub fn needles(dir: &Path) -> Vec<NeedleDef> {
    let Some(t) = data_file(dir, "analog_instruments.ini") else { return Vec::new() };
    needles_of(&t, |name| data_file(dir, name).map(|t| parse_lut(t.as_bytes())).filter(|l| l.len() >= 2))
}

fn needles_of(text: &str, curve: impl Fn(&str) -> Option<Vec<(f32, f32)>>) -> Vec<NeedleDef> {
    let ini = Ini::parse(text.as_bytes());
    let mut out = Vec::new();
    for sec in ini.sections() {
        let Some((gauge, top)) = gauge_of(sec) else { continue };
        // AC1 falls back to ARROW_RPM / ARROW_SPEED when none is named
        let default = match sec.to_ascii_uppercase().as_str() {
            "RPM_INDICATOR" => Some("ARROW_RPM"),
            "SPEED_INDICATOR" => Some("ARROW_SPEED"),
            _ => None,
        };
        let Some(node) = ini.get(sec, "OBJECT_NAME").map(str::trim).filter(|n| !n.is_empty()).or(default) else { continue };
        let zero = ini.f32_or(sec, "ZERO", 0.0);
        let step = ini.f32_or(sec, "STEP", 0.0);
        let min = ini.f32_or(sec, "MIN_VALUE", 0.0);
        let inline = ini.get(sec, "LUT").map(parse_inline_lut).filter(|l| l.len() >= 2);
        let file = match gauge {
            Gauge::Speed => curve("analog_speed_curve.lut"),
            Gauge::Rpm => curve("analog_rpm_curve.lut"),
            Gauge::Turbo => curve("analog_turbo_curve.lut"),
            _ => None,
        };
        let lut = if gauge == Gauge::Placeholder {
            vec![(0.0, zero), (1.0, zero)]
        } else if let Some(l) = inline.or(file) {
            l
        } else {
            let lo = min.min(top - 1.0);
            vec![(lo, zero), (top, zero + (top - lo) * step)]
        };
        out.push(NeedleDef { node: node.to_string(), gauge, lut });
    }
    out
}

// --------------------------------------------------------------------- LEDs --

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cond {
    /// on from rpm; blinking (rpm, hz) above
    Rpm(f32, Option<(f32, f32)>),
    Speed(f32),
    Boost(f32),
    /// on while the fuel is at or above (litres)
    Fuel(f32),
    Water(f32),
}

#[derive(Clone, Debug)]
pub struct LedDef {
    pub node: String,
    pub cond: Cond,
    /// the first method: this emission while on (AC1 units)
    pub emissive: Option<[f32; 3]>,
}

impl LedDef {
    /// The second method (no EMISSIVE): the mesh shows only while on.
    pub fn hides(&self) -> bool {
        self.emissive.is_none()
    }
}

/// What the LEDs read.
#[derive(Clone, Copy, Debug, Default)]
pub struct Values {
    pub rpm: f32,
    pub kmh: f32,
    pub boost: f32,
    pub fuel: f32,
    pub water: f32,
    pub time: f32,
}

impl Cond {
    pub fn on(&self, v: &Values) -> bool {
        match *self {
            Cond::Rpm(r, blink) => {
                if v.rpm < r || r <= 0.0 && v.rpm <= 0.0 {
                    return false;
                }
                match blink {
                    Some((b, hz)) if v.rpm >= b && hz > 0.0 => (v.time * hz).fract() < 0.5,
                    _ => true,
                }
            }
            Cond::Speed(s) => v.kmh >= s,
            Cond::Boost(b) => v.boost >= b && v.rpm > 0.0,
            Cond::Fuel(l) => v.fuel >= l && v.rpm > 0.0,
            Cond::Water(t) => v.water >= t && v.rpm > 0.0,
        }
    }
}

fn ints(ini: &Ini, sec: &str, a: &str, b: &str) -> (i64, i64) {
    let g = |k: &str| ini.get(sec, k).and_then(|v| v.trim().parse::<f32>().ok()).map(|v| v as i64);
    (g(a).unwrap_or(0), g(b).unwrap_or(-1))
}

pub fn leds(dir: &Path) -> Vec<LedDef> {
    let Some(t) = data_file(dir, "digital_instruments.ini") else { return Vec::new() };
    let ini = Ini::parse(t.as_bytes());
    let mut out: Vec<LedDef> = Vec::new();
    let mut push = |node: String, cond: Cond, emissive: Option<[f32; 3]>| {
        if !node.is_empty() && !out.iter().any(|l| l.node.eq_ignore_ascii_case(&node)) {
            out.push(LedDef { node, cond, emissive });
        }
    };
    let ramp = |a: f32, b: f32, k: usize, n: usize| if n > 1 { a + (b - a) * k as f32 / (n - 1) as f32 } else { a };
    for sec in ini.sections() {
        let u = sec.to_ascii_uppercase();
        let obj = ini.get(sec, "OBJECT_NAME").map(|s| s.trim().to_string()).unwrap_or_default();
        if u.starts_with("LED_") {
            let rpm = ini.f32_or(sec, "RPM_SWITCH", 0.0);
            if rpm <= 0.0 {
                continue;
            }
            let blink = ini.f32(sec, "BLINK_SWITCH").filter(|b| *b > 0.0).map(|b| (b, ini.f32_or(sec, "BLINK_HZ", 8.0)));
            let e = ini.vec3(sec, "EMISSIVE").unwrap_or([0.0; 3]);
            push(obj, Cond::Rpm(rpm, blink), Some(e));
        } else if u.starts_with("RPM_SERIE") || u.starts_with("TURBO_BOOST_SERIE") || u.starts_with("SPEED_SERIE") || u.starts_with("WATER_TEMP_") {
            let prefix = ini.get(sec, "PREFIX").map(str::trim).unwrap_or("").to_string();
            if prefix.is_empty() {
                continue;
            }
            let (a, b, n) = if ini.get(sec, "LED_COUNT").is_some() {
                let n = ini.f32_or(sec, "LED_COUNT", 0.0).max(0.0) as i64;
                (0, n - 1, n)
            } else {
                let (a, b) = ints(&ini, sec, "START_INDEX", "END_INDEX");
                (a, b, (b - a + 1).max(0))
            };
            let n = n.clamp(0, 200) as usize;
            for k in 0..n {
                let node = format!("{prefix}{}", a + k as i64);
                let cond = if u.starts_with("RPM_SERIE") {
                    Cond::Rpm(ramp(ini.f32_or(sec, "RPM_START", 0.0), ini.f32_or(sec, "RPM_END", 0.0), k, n), None)
                } else if u.starts_with("TURBO") {
                    Cond::Boost(ramp(ini.f32_or(sec, "BOOST_START", 0.0), ini.f32_or(sec, "BOOST_END", 1.0), k, n))
                } else if u.starts_with("SPEED") {
                    Cond::Speed(ramp(ini.f32_or(sec, "START_SPEED", 0.0), ini.f32_or(sec, "END_SPEED", 0.0), k, n))
                } else {
                    Cond::Water(ramp(ini.f32_or(sec, "START_TEMP", 0.0), ini.f32_or(sec, "END_TEMP", 0.0), k, n))
                };
                push(node, cond, None);
            }
            let _ = b;
        } else if u.starts_with("FUEL_") && !u.starts_with("FUEL_WARNING") {
            push(obj, Cond::Fuel(ini.f32_or(sec, "FUEL_SWITCH", 0.0)), None);
        }
    }
    out
}

// ------------------------------------------------------------------- fonts --

#[derive(Clone, Debug)]
pub struct Font {
    pub w: u32,
    pub h: u32,
    pub rgba: Arc<Vec<u8>>,
    /// u range per ASCII 32..126
    pub u: Vec<(f32, f32)>,
}

impl Font {
    pub fn glyph(&self, c: char) -> Option<(f32, f32)> {
        let i = (c as u32).checked_sub(32)? as usize;
        self.u.get(i).copied()
    }
    /// Cell width / cell height of a glyph.
    pub fn aspect(&self, c: char) -> f32 {
        self.glyph(c).map_or(0.5, |(a, b)| (b - a) * self.w as f32 / self.h as f32)
    }
    pub fn width(&self, s: &str) -> f32 {
        s.chars().map(|c| self.aspect(c)).sum()
    }
}

/// `content\fonts\<name>` of the install the car is in.
pub fn load_font(car_dir: &Path, name: &str) -> Option<Font> {
    let fonts = car_dir.parent()?.parent()?.join("fonts");
    let find = |ext: &str| -> Option<std::path::PathBuf> {
        let want = format!("{name}.{ext}").to_lowercase();
        std::fs::read_dir(&fonts).ok()?.flatten().map(|e| e.path())
            .find(|p| p.file_name().map_or(false, |f| f.to_string_lossy().to_lowercase() == want))
    };
    let txt = std::fs::read_to_string(find("txt")?).ok()?;
    let (w, h, mut img) = crate::dash::decode_png(&std::fs::read(find("png")?).ok()?)?;
    // AC1 font strips are white glyphs on opaque black: the coverage is the
    // brightness (x the alpha, which a few fonts lower everywhere)
    for p in img.chunks_exact_mut(4) {
        let c = p[0].max(p[1]).max(p[2]) as u32 * p[3] as u32 / 255;
        p.copy_from_slice(&[255, 255, 255, c as u8]);
    }
    let starts: Vec<f32> = txt.lines().filter_map(|l| l.trim().parse::<f32>().ok()).collect();
    if starts.len() < 2 {
        return None;
    }
    // the last glyph ends where its alpha does
    let last = {
        let x0 = (starts[starts.len() - 1] * w as f32) as u32;
        let mut x1 = x0;
        for x in x0..w {
            if (0..h).any(|y| img[((y * w + x) * 4 + 3) as usize] > 8) {
                x1 = x + 1;
            }
        }
        x1.max(x0 + 1) as f32 / w as f32
    };
    let mut u = Vec::with_capacity(starts.len());
    for i in 0..starts.len() {
        let b = starts.get(i + 1).copied().unwrap_or(last);
        u.push((starts[i], b.max(starts[i])));
    }
    Some(Font { w, h, rgba: Arc::new(img), u })
}

// ------------------------------------------------------------ digital items --

#[derive(Clone, Debug)]
pub struct Item {
    pub kind: String,
    pub pos: [f32; 3],
    pub size: f32,
    /// COLOR / 255 x INTENSITY (AC1 emissive units), alpha COLOR's 4th / 255
    pub color: [f32; 4],
    pub font: String,
    pub align: u8,
    pub text: String,
    pub prefix: String,
    pub postfix: String,
    pub decimals: Option<usize>,
    pub units: String,
    /// RPM_GRAPH
    pub wh: [f32; 2],
    pub rpm: [f32; 2],
    pub tex: [Option<String>; 2],
}

#[derive(Clone, Debug)]
pub struct Screen {
    pub parent: String,
    pub items: Vec<Item>,
}

/// Item kinds drawn; the rest (GEAR_TX, DELTA_GRAPH, PERF ...) are left out.
pub const KINDS: &[&str] = &["GEAR", "GEAR_COLOR", "SPEED", "RPM", "RPM_GRAPH", "CLOCK", "WATER_TEMP", "OIL_TEMP", "FUEL", "TURBO_BOOST",
    "TURBO", "PLACE_HOLDER", "AMBIENT_TEMP", "LAPTIME", "LAST_LAP", "BEST_LAP", "CURRENT_LAP", "TOTAL_LAPS", "POSITION",
    "TC_LEVEL", "ABS_LEVEL", "PRESSURE", "GFORCES", "FUEL_CONS", "EST_LAPS", "MAX_SPEED", "MAX_RPM", "PERF", "KERS_CHARGE", "TURBO_LEVEL"];

pub fn screens(dir: &Path) -> Vec<Screen> {
    let Some(t) = data_file(dir, "digital_instruments.ini") else { return Vec::new() };
    let ini = Ini::parse(t.as_bytes());
    let mut out: Vec<Screen> = Vec::new();
    for sec in ini.sections() {
        if !sec.to_ascii_uppercase().starts_with("ITEM_") {
            continue;
        }
        let kind = ini.get(sec, "TYPE").map(|s| s.trim().to_ascii_uppercase()).unwrap_or_default();
        if !KINDS.contains(&kind.as_str()) {
            continue;
        }
        let Some(parent) = ini.get(sec, "PARENT").map(|s| s.trim().to_string()).filter(|s| !s.is_empty()) else { continue };
        let num4 = |k: &str| -> Vec<f32> {
            ini.get(sec, k).map(|v| v.split(',').filter_map(super::ini::leading_f32).collect()).unwrap_or_default()
        };
        let c = num4("COLOR");
        let i = ini.f32_or(sec, "INTENSITY", 1.0);
        let g = |k: usize, d: f32| c.get(k).copied().unwrap_or(d);
        let color = [g(0, 255.0) / 255.0 * i, g(1, 255.0) / 255.0 * i, g(2, 255.0) / 255.0 * i, (g(3, 255.0) / 255.0).clamp(0.0, 1.0)];
        let p = ini.vec3(sec, "POSITION").unwrap_or([0.0; 3]);
        let s = |k: &str| ini.get(sec, k).map(|v| v.trim().to_string()).unwrap_or_default();
        let item = Item {
            kind: kind.clone(),
            pos: p,
            size: ini.f32_or(sec, "SIZE", 0.01).abs().max(0.0005),
            color,
            font: s("FONT").to_lowercase(),
            align: match s("ALIGN").to_ascii_uppercase().as_str() { "CENTER" => 1, "RIGHT" => 2, _ => 0 },
            text: ini.get(sec, "TEXT").unwrap_or("").to_string(),
            prefix: ini.get(sec, "PREFIX").unwrap_or("").to_string(),
            postfix: ini.get(sec, "POSTFIX").unwrap_or("").to_string(),
            decimals: ini.f32(sec, "DECIMALS").map(|d| d.max(0.0) as usize),
            units: s("UNITS").to_ascii_uppercase(),
            wh: [ini.f32_or(sec, "WIDTH", 0.05).abs(), ini.f32_or(sec, "HEIGHT", 0.01).abs()],
            rpm: [ini.f32_or(sec, "RPM_MIN", 0.0), ini.f32_or(sec, "RPM_MAX", 8000.0)],
            tex: [ini.get(sec, "TEXTURE_BASE").map(|v| v.trim().to_string()), ini.get(sec, "TEXTURE_TOP").map(|v| v.trim().to_string())],
        };
        match out.iter_mut().find(|s| s.parent.eq_ignore_ascii_case(&parent)) {
            Some(s) => s.items.push(item),
            None => out.push(Screen { parent, items: vec![item] }),
        }
    }
    out
}

/// The readouts' state.
#[derive(Clone, Copy, Debug, Default)]
pub struct Readout {
    pub rpm: f32,
    pub kmh: f32,
    pub gear: i32,
    pub boost: f32,
    pub fuel: f32,
    pub water: f32,
}

fn fixed(v: f32, d: Option<usize>, dflt: usize) -> String {
    format!("{:.*}", d.unwrap_or(dflt), v)
}

/// What an item shows (AC1's formats; session values a still has no source
/// for are AC1's own blanks).
pub fn text_of(it: &Item, r: &Readout) -> String {
    let on = r.rpm > 0.0;
    let mph = it.units == "MPH" || it.units == "IMPERIAL";
    let body = match it.kind.as_str() {
        "GEAR" | "GEAR_COLOR" => match r.gear { g if g < 0 => "R".into(), 0 => "N".into(), g => g.to_string() },
        "SPEED" => fixed(if mph { r.kmh / 1.609344 } else { r.kmh }, it.decimals, 0),
        "MAX_SPEED" => fixed(if mph { r.kmh / 1.609344 } else { r.kmh }, it.decimals, 0),
        "RPM" | "MAX_RPM" => fixed(r.rpm, it.decimals, 0),
        "CLOCK" => "12:00".into(),
        "WATER_TEMP" => fixed(if on { r.water } else { 20.0 }, it.decimals, 0),
        "OIL_TEMP" => fixed(if on { r.water + 14.0 } else { 20.0 }, it.decimals, 0),
        "AMBIENT_TEMP" => fixed(21.0, it.decimals, 0),
        "FUEL" => fixed(r.fuel, it.decimals, 0),
        "TURBO_BOOST" | "TURBO" => fixed(r.boost.max(0.0), it.decimals, 1),
        "TURBO_LEVEL" | "TC_LEVEL" | "ABS_LEVEL" => "3".into(),
        "LAPTIME" | "LAST_LAP" | "BEST_LAP" => "-:--.---".into(),
        "CURRENT_LAP" | "TOTAL_LAPS" | "POSITION" => "1".into(),
        "PRESSURE" => fixed(26.0, it.decimals, 1),
        "GFORCES" => fixed(0.0, it.decimals, 1),
        // the EVO page's stand-ins (dash.rs): 42 l at 3.1 l a lap
        "EST_LAPS" => fixed(42.0 / 3.1, it.decimals, 1),
        "FUEL_CONS" | "KERS_CHARGE" => fixed(0.0, it.decimals, 1),
        "PERF" => "+0.00".into(),
        "PLACE_HOLDER" => return it.text.clone(),
        _ => String::new(),
    };
    format!("{}{}{}", it.prefix, body, it.postfix)
}

// -------------------------------------------------------------------- page --

/// One screen laid out as a page: AC1 draws each item as glyph quads in the
/// parent's XY plane; here they go into a page texture shown on one quad
/// over the items (dash.rs draws it, the material blends it over the
/// screen: shader.wgsl's AC1 overlay).
#[derive(Clone, Debug)]
pub struct Ac1Page {
    pub items: Vec<Item>,
    /// per item: its font (index into `fonts`), None = no font
    pub item_font: Vec<Option<usize>>,
    pub fonts: Vec<Font>,
    /// per font: its image index in the dash::Page (set by the caller)
    pub font_img: Vec<usize>,
    /// RPM_GRAPH textures per item: image index (base, top)
    pub tex_of: Vec<[Option<usize>; 2]>,
    /// page px per metre, and the page's top-left in (u = -x, v = -y)
    pub ppm: f32,
    pub origin: [f32; 2],
    /// colour scale: page colour = item colour / this (<= 1 on the page)
    pub norm: f32,
}

/// An item's box in page axes (u = -x, v = -y, metres): (u0, v0, u1, v1).
/// The cell sits on POSITION's y (its bottom edge), runs from x by ALIGN.
pub fn item_box(it: &Item, width: f32) -> [f32; 4] {
    let (u, v) = (-it.pos[0], -it.pos[1]);
    if it.kind == "RPM_GRAPH" {
        return [u, v - it.wh[1], u + it.wh[0], v];
    }
    let (a, b) = match it.align {
        1 => (u - width / 2.0, u + width / 2.0),
        2 => (u - width, u),
        _ => (u, u + width),
    };
    [a, v - it.size, b, v]
}

impl Ac1Page {
    /// Text width (m) of an item showing `s`.
    pub fn width(&self, k: usize, s: &str) -> f32 {
        let it = &self.items[k];
        match self.item_font[k] {
            Some(f) => self.fonts[f].width(s) * it.size,
            None => s.chars().count() as f32 * 0.6 * it.size,
        }
    }

    pub fn draws(&self, r: &Readout) -> Vec<crate::dash::Draw> {
        use crate::dash::Draw;
        let mut out = Vec::new();
        let px = |u: f32, v: f32| ((u - self.origin[0]) * self.ppm, (v - self.origin[1]) * self.ppm);
        for (k, it) in self.items.iter().enumerate() {
            let c = [
                (it.color[0] / self.norm).clamp(0.0, 1.0),
                (it.color[1] / self.norm).clamp(0.0, 1.0),
                (it.color[2] / self.norm).clamp(0.0, 1.0),
                it.color[3].max(0.05),
            ];
            if it.kind == "RPM_GRAPH" {
                let b = item_box(it, 0.0);
                let (x, y) = px(b[0], b[1]);
                let (w, h) = ((b[2] - b[0]) * self.ppm, (b[3] - b[1]) * self.ppm);
                let f = ((r.rpm - it.rpm[0]) / (it.rpm[1] - it.rpm[0]).max(1.0)).clamp(0.0, 1.0);
                if let Some(i) = self.tex_of[k][0] {
                    out.push(Draw::Tinted { x, y, w, h, img: i, uv: [0.0, 0.0, 1.0, 1.0], color: [1.0, 1.0, 1.0, 1.0] });
                }
                if f > 0.0 {
                    match self.tex_of[k][1] {
                        Some(i) => out.push(Draw::Tinted { x, y, w: w * f, h, img: i, uv: [0.0, 0.0, f, 1.0], color: [c[0], c[1], c[2], 1.0] }),
                        None => out.push(Draw::Rect { x, y, w: w * f, h, color: c }),
                    }
                }
                continue;
            }
            let s = text_of(it, r);
            if s.is_empty() {
                continue;
            }
            let Some(fk) = self.item_font[k] else { continue };
            let font = &self.fonts[fk];
            let Some(&fi) = self.font_img.get(fk) else { continue };
            let b = item_box(it, font.width(&s) * it.size);
            let (mut x, y) = px(b[0], b[1]);
            let h = it.size * self.ppm;
            for ch in s.chars() {
                let Some((u0, u1)) = font.glyph(ch) else { continue };
                let w = font.aspect(ch) * h;
                out.push(Draw::Tinted { x, y, w, h, img: fi, uv: [u0, 0.0, u1, 1.0], color: c });
                x += w;
            }
        }
        out
    }
}

/// Lay a screen out: the page's size, its quad (corners in the parent's
/// frame: top-left, top-right, bottom-right, bottom-left) and the page.
/// The page of a screen and its quads: one per item, at the item's own
/// depth (AC1 draws every item at its POSITION, z included; +z points
/// away from the driver), each showing its part of the page:
/// (corners in the parent frame TL, TR, BR, BL; page rect u0, v0, u1, v1 in 0..1).
pub type Quad = ([[f32; 3]; 4], [f32; 4]);

pub fn layout(dir: &Path, s: &Screen, fonts_cache: &mut Vec<(String, Option<Font>)>) -> Option<(u32, u32, Vec<Quad>, Ac1Page)> {
    let mut fonts: Vec<Font> = Vec::new();
    let mut names: Vec<String> = Vec::new();
    let mut item_font = Vec::new();
    for it in &s.items {
        if it.kind == "RPM_GRAPH" {
            item_font.push(None);
            continue;
        }
        let f = match fonts_cache.iter().find(|(n, _)| *n == it.font) {
            Some((_, f)) => f.clone(),
            None => {
                let f = load_font(dir, &it.font);
                fonts_cache.push((it.font.clone(), f.clone()));
                f
            }
        };
        match f {
            Some(f) => {
                let i = match names.iter().position(|n| *n == it.font) {
                    Some(i) => i,
                    None => {
                        names.push(it.font.clone());
                        fonts.push(f);
                        fonts.len() - 1
                    }
                };
                item_font.push(Some(i));
            }
            None => item_font.push(None),
        }
    }
    let mut page = Ac1Page { items: s.items.clone(), item_font, fonts, font_img: Vec::new(), tex_of: vec![[None, None]; s.items.len()], ppm: 1.0, origin: [0.0; 2], norm: 1.0 };
    // the extent over every item at its widest plausible text
    let wide = Readout { rpm: 18888.0, kmh: 288.0, gear: 8, boost: 1.88, fuel: 88.0, water: 188.0 };
    let (mut u0, mut v0, mut u1, mut v1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    let mut boxes = Vec::new();
    for (k, it) in s.items.iter().enumerate() {
        let w = if it.kind == "RPM_GRAPH" { 0.0 } else { page.width(k, &text_of(it, &wide)).max(page.width(k, &text_of(it, &Readout::default()))) };
        let b = item_box(it, w);
        boxes.push(b);
        u0 = u0.min(b[0]);
        v0 = v0.min(b[1]);
        u1 = u1.max(b[2]);
        v1 = v1.max(b[3]);
    }
    if u0 > u1 {
        return None;
    }
    let pad = 0.002;
    let (u0, v0, u1, v1) = (u0 - pad, v0 - pad, u1 + pad, v1 + pad);
    let ppm = (2048.0 / (u1 - u0).max(v1 - v0)).min(6000.0);
    let (w, h) = (((u1 - u0) * ppm).ceil().max(16.0) as u32, ((v1 - v0) * ppm).ceil().max(16.0) as u32);
    page.ppm = ppm;
    page.origin = [u0, v0];
    page.norm = s.items.iter().map(|i| i.color[0].max(i.color[1]).max(i.color[2])).fold(1.0f32, f32::max);
    let (pw, ph) = (w as f32 / ppm, h as f32 / ppm);
    let quads = s.items.iter().zip(&boxes).map(|(it, b)| {
        let m = it.size.max(it.wh[1]) * 0.25;
        let (a0, b0, a1, b1) = ((b[0] - m).max(u0), (b[1] - m).max(v0), (b[2] + m).min(u0 + pw), (b[3] + m).min(v0 + ph));
        // 0.5 mm towards the driver, over the screen it is printed on
        let z = it.pos[2] - 0.0005;
        let c = |u: f32, v: f32| [-u, -v, z];
        ([c(a0, b0), c(a1, b0), c(a1, b1), c(a0, b1)], [(a0 - u0) / pw, (b0 - v0) / ph, (a1 - u0) / pw, (b1 - v0) / ph])
    }).collect();
    Some((w, h, quads, page))
}

#[cfg(test)]
mod tests {
    use super::super::ini::lut_at;
    use super::*;

    #[test]
    fn needle_min_value() {
        // giulietta's water gauge: ZERO / STEP from MIN_VALUE
        let n = needles_of("[WATER_TEMP]\nOBJECT_NAME=A\nZERO=0\nSTEP=2.2375\nMIN_VALUE=50\n", |_| None);
        assert_eq!((n.len(), n[0].gauge), (1, Gauge::WaterTemp));
        assert!((lut_at(&n[0].lut, 90.0) - 89.5).abs() < 0.01);
        assert!((lut_at(&n[0].lut, 30.0) - 0.0).abs() < 0.01);
    }

    #[test]
    fn needles_by_name_and_curve() {
        let t = "[RPM_INDICATOR]\nZERO=4.9\nSTEP=-0.0273\nOBJECT_NAME=ARROW_RPM\nMIN_VALUE=0\n[SPEED_INDICATOR]\nZERO=0\nSTEP=-1.2\n[TURBO_INDICATOR]\nOBJECT_NAME=\n";
        let n = needles_of(t, |_| None);
        assert_eq!(n.iter().map(|n| n.node.as_str()).collect::<Vec<_>>(), ["ARROW_RPM", "ARROW_SPEED"]);
        assert_eq!(n[0].lut[0], (0.0, 4.9));
        assert!((lut_at(&n[1].lut, 100.0) - -120.0).abs() < 1e-3);
        // the car's own curve file goes before ZERO / STEP
        let n = needles_of(t, |f| (f == "analog_speed_curve.lut").then(|| vec![(0.0, 1.0), (100.0, 2.0)]));
        assert_eq!(n[1].lut, [(0.0, 1.0), (100.0, 2.0)]);
    }

    #[test]
    fn cond_blinks() {
        let c = Cond::Rpm(6000.0, Some((7000.0, 2.0)));
        let v = |rpm: f32, t: f32| Values { rpm, time: t, ..Default::default() };
        assert!(!c.on(&v(5000.0, 0.0)));
        assert!(c.on(&v(6500.0, 0.3)));
        assert!(c.on(&v(7200.0, 0.1)) && !c.on(&v(7200.0, 0.3)));
    }

    #[test]
    fn texts() {
        let mut it = Item { kind: "SPEED".into(), pos: [0.0; 3], size: 0.01, color: [1.0; 4], font: String::new(), align: 0, text: String::new(),
            prefix: String::new(), postfix: " km/h".into(), decimals: None, units: String::new(), wh: [0.0; 2], rpm: [0.0; 2], tex: [None, None] };
        let r = Readout { kmh: 123.4, gear: -1, rpm: 3000.0, ..Default::default() };
        assert_eq!(text_of(&it, &r), "123 km/h");
        it.kind = "GEAR".into();
        it.postfix.clear();
        assert_eq!(text_of(&it, &r), "R");
    }
}
