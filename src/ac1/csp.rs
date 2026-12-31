// SPDX-License-Identifier: GPL-3.0-or-later

//! The lights of an AC1 track. The game itself has none: they are in the
//! track's Custom Shaders Patch config, `<track>/extension/ext_config.ini`
//! (a layout may have its own), else the patch's own for that track
//! (`extension/config/tracks/<track>.ini`, `.../loaded/<track>.ini`). Read:
//!
//! - `[LIGHT_...]`: a lamp at POSITION; `[LIGHT_SERIES_...]`: one lamp per
//!   lamp head of the meshes / materials it names;
//! - `[MATERIAL_ADJUSTMENT_...]` with the key ksEmissive: what glows;
//! - `[MATERIAL_ADJUSTMENT_...]` and `[SHADER_REPLACEMENT_...]`: ksAmbient,
//!   ksDiffuse and the like, set anew for whole materials;
//! - `[MODEL_REPLACEMENT_...]` INSERT / HIDE: extra models (the lamp posts of
//!   Spa, the Nordschleife ...) and the objects they stand in for;
//! - `[CONDITION_...]`: on at night, always, or by season (left out);
//! - INCLUDE. No templates, scripts or expressions.
//!
//! ⚠ The patch's source is closed: the falloff (`track::lamp_falloff`), the
//! cone and the units below are read from the option names, the comments in
//! its configs and comparison with the game's own track lamps, not measured.

use super::ini::{leading_f32, lut_at, parse_inline_lut};
use crate::track::TrackLight;
use glam::Vec3;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

/// The game's lamp intensity one unit of a CSP lamp colour comes out as.
/// ⚠ By eye against the game's own nights: Sebring's lamps put about 0.05 on
/// the road below them, Monza's between posts 0.01. With this Shutoko's
/// expressway gets about 0.012 a lamp, its parking area 0.05 a mast.
const LAMP_UNIT: f32 = 0.1;

/// More lamps than this are not a track's street lighting.
const MAX_LAMPS: usize = 30_000;

#[derive(Clone, Debug, Default)]
pub struct Section {
    pub name: String,
    keys: Vec<(String, String)>,
}

impl Section {
    /// The key's last value (a later include or line overrides).
    pub fn get(&self, key: &str) -> Option<&str> {
        self.keys.iter().rev().find(|k| k.0.eq_ignore_ascii_case(key)).map(|k| k.1.as_str()).filter(|v| !v.is_empty())
    }

    fn f32(&self, key: &str) -> Option<f32> {
        self.get(key).and_then(leading_f32)
    }

    fn vec3(&self, key: &str) -> Option<Vec3> {
        let v: Vec<f32> = self.get(key)?.split(',').filter_map(leading_f32).collect();
        (v.len() >= 3).then(|| Vec3::new(v[0], v[1], v[2]))
    }

    /// ACTIVE is missing, not 0 (an expression counts as on).
    pub(super) fn active(&self) -> bool {
        self.f32("ACTIVE").map_or(true, |v| v != 0.0)
    }

    fn is(&self, prefix: &str) -> bool {
        self.name.len() >= prefix.len() && self.name.as_bytes()[..prefix.len()].eq_ignore_ascii_case(prefix.as_bytes())
    }
}

/// `r, g, b[, multiplier]`, `'#rrggbb'[, multiplier]` or one grey number.
pub fn color(v: &str) -> Option<[f32; 3]> {
    let p: Vec<&str> = v.split(',').map(|s| s.trim().trim_matches(|c| c == '\'' || c == '"')).filter(|s| !s.is_empty()).collect();
    let first = *p.first()?;
    if let Some(h) = first.strip_prefix('#') {
        let n = u32::from_str_radix(h.get(..6)?, 16).ok()?;
        let k = p.get(1).and_then(|s| leading_f32(s)).unwrap_or(1.0) / 255.0;
        return Some([(n >> 16 & 255) as f32 * k, (n >> 8 & 255) as f32 * k, (n & 255) as f32 * k]);
    }
    let f: Vec<f32> = p.iter().map_while(|s| leading_f32(s)).collect();
    match f.len() {
        0 => None,
        1 | 2 => Some([f[0]; 3]),
        3 => Some([f[0], f[1], f[2]]),
        // (a few give a multiplier of 0 and mean none)
        _ => Some([f[0] * f[3], f[1] * f[3], f[2] * f[3]]),
    }
}

/// `?` stands for any run of characters; the case does not matter.
pub fn wild(pattern: &str, name: &str) -> bool {
    let (p, n) = (pattern.as_bytes(), name.as_bytes());
    let (mut i, mut j) = (0, 0);
    let mut back: Option<(usize, usize)> = None;
    while j < n.len() {
        if i < p.len() && p[i] == b'?' {
            back = Some((i, j));
            i += 1;
        } else if i < p.len() && p[i].eq_ignore_ascii_case(&n[j]) {
            i += 1;
            j += 1;
        } else if let Some((bi, bj)) = back {
            back = Some((bi, bj + 1));
            i = bi + 1;
            j = bj + 1;
        } else {
            return false;
        }
    }
    p[i..].iter().all(|c| *c == b'?')
}

/// What a section's MESHES / MATERIALS lists name. Filter expressions
/// (`{ ... & ... }`) are not read: they match nothing.
#[derive(Clone, Debug, Default)]
pub struct Filter {
    meshes: Vec<String>,
    materials: Vec<String>,
    shaders: Vec<String>,
}

impl Filter {
    fn of(s: &Section) -> Filter {
        let mut f = Filter::default();
        for (key, mesh) in [("MESHES", true), ("MESH", true), ("MATERIALS", false), ("MATERIAL", false)] {
            let Some(v) = s.get(key).filter(|v| !v.contains('{')) else { continue };
            for w in v.split(',').map(|w| w.trim().trim_matches(|c| c == '\'' || c == '"')).filter(|w| !w.is_empty()) {
                match w.split_once(':') {
                    Some((k, r)) if k.eq_ignore_ascii_case("material") => f.materials.push(r.trim().into()),
                    Some((k, r)) if k.eq_ignore_ascii_case("shader") => f.shaders.push(r.trim().into()),
                    Some((k, r)) if k.eq_ignore_ascii_case("mesh") => f.meshes.push(r.trim().into()),
                    Some(_) => {}
                    None if mesh => f.meshes.push(w.into()),
                    None => f.materials.push(w.into()),
                }
            }
        }
        f
    }

    fn empty(&self) -> bool {
        self.meshes.is_empty() && self.materials.is_empty() && self.shaders.is_empty()
    }

    fn material(&self, material: &str, shader: &str) -> bool {
        self.materials.iter().any(|p| wild(p, material)) || self.shaders.iter().any(|p| wild(p, shader))
    }

    fn mesh(&self, mesh: &str) -> bool {
        self.meshes.iter().any(|p| wild(p, mesh))
    }
}

/// A material's own light: txDiffuse x `rgb` (AC1's units: 1 is about what
/// the sun makes of the same texel); `day`: by day as well.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Glow {
    pub rgb: [f32; 3],
    pub day: bool,
}

struct GlowRule {
    who: Filter,
    glow: Glow,
}

struct Series {
    who: Filter,
    /// the lamp each head gets, `pos` its offset
    lamp: TrackLight,
    /// the way it shines is the head's own normal
    normal: bool,
    merge: f32,
    /// where the matched triangles are: centre, area-weighted normal,
    /// connected piece
    tris: Vec<(Vec3, Vec3, u32)>,
    pieces: u32,
}

/// Shader properties set anew, by day.
struct PropRule {
    who: Filter,
    /// the shader they are for, where the section names one
    shader: Option<String>,
    set: Vec<(String, f32)>,
}

/// Extra models and hidden objects of one of the track's own models.
struct Replace {
    file: String,
    insert: Option<PathBuf>,
    hide: Vec<String>,
}

#[derive(Default)]
pub struct Config {
    lamps: Vec<TrackLight>,
    series: Vec<Series>,
    glows: Vec<GlowRule>,
    props: Vec<PropRule>,
    replace: Vec<Replace>,
}

/// When a thing is on: (by day, at night); None: a condition that has nothing
/// to do with the light (a season, rain).
type Gate = Option<(f32, f32)>;

fn gate(cond: Option<&str>, sections: &[Section]) -> Gate {
    let Some(name) = cond else { return Some((1.0, 1.0)) };
    let Some(c) = sections.iter().rev().find(|s| s.is("CONDITION_") && s.get("NAME").is_some_and(|n| n.eq_ignore_ascii_case(name))) else {
        // the patch's own names, for a config that does not include them
        let u = name.to_ascii_uppercase();
        return if u == "ALWAYS_ON" { Some((1.0, 1.0)) } else if u.contains("SEASON") { None } else { Some((0.0, 1.0)) };
    };
    let lut = c.get("LUT").filter(|l| l.contains('=')).map(parse_inline_lut).unwrap_or_default();
    match c.get("INPUT").unwrap_or("ONE").to_ascii_uppercase().as_str() {
        // (flashing ones are left on)
        "ONE" => Some((1.0, 1.0)),
        "NONE" => Some((0.0, 0.0)),
        // the sun's angle from straight up, degrees
        "SUN" if lut.len() > 1 => Some((lut_at(&lut, 40.0), lut_at(&lut, 104.0))),
        // seconds of the day; a short table is a cycle of its own
        "TIME" if lut.last().is_some_and(|l| l.0 > 20_000.0) => Some((lut_at(&lut, 43_200.0), lut_at(&lut, 79_200.0))),
        "TIME" => Some((1.0, 1.0)),
        "SUN" | "AMBIENT" => Some((0.0, 1.0)),
        _ => None,
    }
}

/// The sections of `path` and what it includes, in order. A repeated name
/// adds to the first one, `[X_...]` is a new one each time.
pub(super) fn read(path: &Path, bases: &[PathBuf], depth: u32, out: &mut Vec<Section>) {
    let Ok(bytes) = std::fs::read(path) else { return };
    let text = String::from_utf8_lossy(bytes.strip_prefix(&[0xef, 0xbb, 0xbf]).unwrap_or(&bytes)).into_owned();
    let here = path.parent().map(Path::to_path_buf).unwrap_or_default();
    let include = |name: &str, out: &mut Vec<Section>| {
        let name = name.trim().replace('\\', "/");
        if name.is_empty() || depth >= 4 {
            return;
        }
        let hit = std::iter::once(&here).chain(bases).map(|b| b.join(&name)).find(|p| p.is_file());
        if let Some(p) = hit {
            read(&p, bases, depth + 1, out);
        }
    };
    let mut cur: Option<usize> = None;
    let mut in_include = false;
    let mut carry = String::new();
    for raw in text.lines() {
        // (`;` inside quotes is not worth a tokeniser here)
        let line = raw.split(';').next().unwrap_or("").trim();
        if let Some(l) = line.strip_suffix('\\') {
            carry.push_str(l);
            continue;
        }
        let joined;
        let line = if carry.is_empty() { line } else {
            joined = std::mem::take(&mut carry) + line;
            joined.as_str()
        };
        if let Some(h) = line.strip_prefix('[') {
            let Some((name, _)) = h.split_once(']') else { continue };
            let name = name.trim();
            in_include = name.eq_ignore_ascii_case("INCLUDE");
            cur = None;
            if let Some((k, p)) = name.split_once(':') {
                if k.trim().eq_ignore_ascii_case("INCLUDE") {
                    include(p, out);
                }
                // templates, mixins, functions: not read
                continue;
            }
            if in_include {
                continue;
            }
            let i = if name.contains("...") || !name.contains('_') { None } else { out.iter().position(|s| s.name.eq_ignore_ascii_case(name)) };
            cur = Some(i.unwrap_or_else(|| {
                out.push(Section { name: name.into(), keys: Vec::new() });
                out.len() - 1
            }));
            continue;
        }
        let Some((k, v)) = line.split_once('=') else { continue };
        let (k, v) = (k.trim(), v.trim());
        if in_include {
            for p in v.split(',') {
                include(p, out);
            }
        } else if let Some(i) = cur {
            out[i].keys.push((k.into(), v.into()));
        }
    }
}

/// The config file of a track (its folder) and layout, and where its
/// includes are looked for.
fn find(dir: &Path, layout: &str) -> Option<(PathBuf, Vec<PathBuf>)> {
    let id = dir.file_name()?.to_string_lossy().into_owned();
    let patch = dir.ancestors().nth(3)?.join("extension/config/tracks");
    let mut c = Vec::new();
    if !layout.is_empty() {
        c.push(dir.join(layout).join("extension/ext_config.ini"));
    }
    c.push(dir.join("extension/ext_config.ini"));
    c.push(patch.join(format!("{id}.ini")));
    c.push(patch.join(format!("loaded/{id}.ini")));
    c.into_iter().find(|p| p.is_file()).map(|p| (p, vec![patch]))
}

/// A lamp of `[LIGHT_...]` / `[LIGHT_SERIES_...]`; None: off, or no light of ours.
fn lamp(s: &Section, gain: f32, all: &[Section]) -> Option<TrackLight> {
    let (day, night) = gate(s.get("CONDITION"), all)?;
    let on = day.max(night).min(1.0);
    let c = color(s.get("COLOR")?)?;
    let top = c.iter().fold(0.0f32, |a, b| a.max(*b)) * gain * on;
    let radius = s.f32("RANGE").unwrap_or(20.0).clamp(0.5, 400.0);
    if !(top > 0.0) || !top.is_finite() {
        return None;
    }
    // ⚠ Colours go from 1.5 (Shutoko) to 16 (Akina, No Hesi) for the same
    // street lamp: pulled together, or the bright ones burn the road white
    let soft = if top > 1.5 { (1.5 * top).sqrt() } else { top };
    let full = s.f32("SPOT").unwrap_or(0.0);
    let outer = (full * 0.5).clamp(1.0, 89.0);
    // the light starts to fade RANGE_GRADIENT_OFFSET of the way out
    let start = s.f32("RANGE_GRADIENT_OFFSET").unwrap_or(0.0).clamp(0.0, 0.95);
    Some(TrackLight {
        pos: s.vec3("OFFSET").unwrap_or(Vec3::ZERO).to_array(),
        dir: s.vec3("DIRECTION").and_then(Vec3::try_normalize).unwrap_or(Vec3::NEG_Y).to_array(),
        color: c.map(|v| v.max(0.0) * gain * on / top),
        intensity: soft * LAMP_UNIT,
        radius,
        inner: outer * s.f32("SPOT_SHARPNESS").unwrap_or(0.0).clamp(0.0, 0.95),
        outer,
        falloff: -(start + 1.0),
        // (0 or a full turn: a bare bulb)
        spot: full > 0.0 && full < 300.0,
        always_on: day >= 0.5 * night, gloss: 1.0, casts: crate::lampshadow::Casts::No,
    })
}

/// The properties material.rs reads, spelled its way; the patch's own tokens
/// (ksAlphaRef -193 and the like) are none.
fn surface_prop(name: &str, v: f32) -> Option<(String, f32)> {
    const KNOWN: [&str; 12] = ["ksDiffuse", "ksAmbient", "ksSpecular", "ksSpecularEXP", "ksAlphaRef", "fresnelC",
        "fresnelEXP", "fresnelMaxLevel", "magicMult", "multR", "multG", "multB"];
    let k = KNOWN.iter().find(|k| k.eq_ignore_ascii_case(name.trim()))?;
    (v.is_finite() && v >= 0.0).then(|| (k.to_string(), v))
}

impl Config {
    pub fn load(dir: &Path, layout: &str) -> Config {
        if crate::envc::var("EVOVIEW_AC1_CSP").is_ok_and(|v| v == "0") {
            return Config::default();
        }
        let Some((path, bases)) = find(dir, layout) else { return Config::default() };
        let mut s = Vec::new();
        read(&path, &bases, 0, &mut s);
        let mut c = Config::from_sections(&s);
        // extra models lie beside the config
        let here = path.parent().map(Path::to_path_buf).unwrap_or_default();
        for r in &mut c.replace {
            r.insert = r.insert.take().map(|p| here.join(p)).filter(|p| p.is_file());
        }
        println!("ac1 track: {}: {} lamp(s), {} series, {} glow rule(s), {} material rule(s), {} model change(s)",
            path.display(), c.lamps.len(), c.series.len(), c.glows.len(), c.props.len(), c.replace.len());
        c
    }

    fn from_sections(all: &[Section]) -> Config {
        let mut c = Config::default();
        let gain = all.iter().filter(|s| s.name.eq_ignore_ascii_case("LIGHTING")).filter_map(|s| s.f32("LIT_MULT")).last().unwrap_or(1.0).clamp(0.0, 10.0);
        for s in all.iter().filter(|s| s.active()) {
            if s.is("LIGHT_SERIES_") {
                let who = Filter::of(s);
                let Some(lamp) = lamp(s, gain, all).filter(|_| !who.empty()) else { continue };
                c.series.push(Series {
                    who,
                    lamp,
                    normal: s.get("DIRECTION").is_some_and(|d| d.eq_ignore_ascii_case("NORMAL")),
                    merge: s.f32("CLUSTER_THRESHOLD").unwrap_or(1.0).clamp(0.0, 100.0),
                    tris: Vec::new(),
                    pieces: 0,
                });
            } else if s.is("LIGHT_") {
                let Some(mut l) = lamp(s, gain, all) else { continue };
                match (s.vec3("POSITION"), s.vec3("LINE_FROM"), s.vec3("LINE_TO")) {
                    (Some(p), ..) => {
                        l.pos = p.to_array();
                        c.lamps.push(l);
                    }
                    // a tube: a few lamps along it that add up to one
                    (None, Some(a), Some(b)) => {
                        let n = ((b - a).length() / (l.radius * 0.5)).ceil().clamp(1.0, 8.0);
                        l.intensity /= n;
                        for i in 0..n as u32 {
                            l.pos = a.lerp(b, (i as f32 + 0.5) / n).to_array();
                            c.lamps.push(l);
                        }
                    }
                    _ => {}
                }
            } else if s.is("SHADER_REPLACEMENT_") {
                // PROP_n = name, value
                let set: Vec<(String, f32)> = s.keys.iter().filter(|k| k.0.to_ascii_uppercase().starts_with("PROP_"))
                    .filter_map(|k| k.1.split_once(',')).filter_map(|(n, v)| surface_prop(n, leading_f32(v)?)).collect();
                if !set.is_empty() {
                    c.props.push(PropRule { who: Filter::of(s), shader: s.get("SHADER").map(|v| v.trim().into()), set });
                }
            } else if s.is("MATERIAL_ADJUSTMENT_") {
                let who = Filter::of(s);
                // (a season's are left out: whether summer is on or off
                // sets the drift track's grass and walls apart by half)
                let on = gate(s.get("CONDITION"), all).map(|g| g.0);
                let set: Vec<(String, f32)> = s.keys.iter().filter(|k| k.0.to_ascii_uppercase().starts_with("KEY_")).filter_map(|(k, name)| {
                    let (n, on) = (&k[4..], on?);
                    // (off: a number, or ORIGINAL = as the model has it)
                    let off = s.get(&format!("VALUE_{n}_OFF")).or_else(|| s.get(&format!("OFF_VALUE_{n}")));
                    if on < 0.5 {
                        return surface_prop(name, leading_f32(off?)?);
                    }
                    // ⚠ a condition past 1 with no value for "off" is read as a
                    // factor (Irohazaka's TREE_FIX, 1.5 with the sun up)
                    let light = ["ksDiffuse", "ksAmbient"].iter().any(|l| l.eq_ignore_ascii_case(name));
                    let k = if light && off.is_none() { on.clamp(1.0, 2.0) } else { 1.0 };
                    surface_prop(name, s.f32(&format!("VALUE_{n}"))? * k)
                }).collect();
                if !set.is_empty() {
                    c.props.push(PropRule { who: who.clone(), shader: None, set });
                }
                for (k, _) in s.keys.iter().filter(|k| k.0.to_ascii_uppercase().starts_with("KEY_") && k.1.eq_ignore_ascii_case("ksEmissive")) {
                    let n = &k[4..];
                    let Some((mut day, night)) = gate(s.get("CONDITION"), all) else { continue };
                    // a blinker may give its value for "off" alone
                    let on = s.get(&format!("VALUE_{n}")).and_then(color);
                    let off = s.get(&format!("VALUE_{n}_OFF")).and_then(color);
                    let on = on.or_else(|| {
                        day = 1.0;
                        off
                    });
                    let Some(rgb) = on.filter(|c| c.iter().all(|v| v.is_finite()) && !who.empty()) else { continue };
                    let g = night.max(day).min(1.0);
                    c.glows.push(GlowRule { who: who.clone(), glow: Glow { rgb: rgb.map(|v| v.max(0.0) * g), day: day >= 0.5 * night } });
                }
            } else if s.is("MODEL_REPLACEMENT_") {
                c.replace.push(Replace {
                    file: s.get("FILE").unwrap_or("?").into(),
                    insert: s.get("INSERT").map(PathBuf::from),
                    hide: s.get("HIDE").unwrap_or("").split(',').map(|w| w.trim().to_string()).filter(|w| !w.is_empty() && !w.contains([':', '{'])).collect(),
                });
            }
        }
        c
    }

    /// The models to add to a track made of the model files `have`.
    pub fn inserts(&self, have: &[String]) -> Vec<PathBuf> {
        let mut v: Vec<PathBuf> = Vec::new();
        for r in &self.replace {
            if let Some(p) = r.insert.as_ref().filter(|p| have.iter().any(|h| wild(&r.file, h)) && !v.contains(p)) {
                v.push(p.clone());
            }
        }
        v
    }

    /// Is object `node` of model `file` taken away?
    pub fn hidden(&self, file: &str, node: &str) -> bool {
        self.replace.iter().any(|r| r.hide.iter().any(|h| wild(h, node)) && wild(&r.file, file))
    }

    /// A material as the config sets it by day. ⚠ Rules that name meshes
    /// alone are left out (a material is drawn one way here), and those that
    /// come with another shader and its textures (Miami's asphalt).
    pub fn adjust(&self, m: &mut rustyac_content::kn5::Material) {
        let (name, shader) = (m.name.display().into_owned(), m.shader.display().into_owned());
        let hit = |p: &&PropRule| p.who.material(&name, &shader) && p.shader.as_ref().map_or(true, |s| s.eq_ignore_ascii_case(&shader));
        for (key, value) in self.props.iter().filter(hit).flat_map(|p| &p.set) {
            match m.properties.iter_mut().find(|p| p.name.display().eq_ignore_ascii_case(key)) {
                Some(p) => p.value = *value,
                None => m.properties.push(rustyac_content::kn5::ShaderProperty {
                    name: key.as_str().into(), value: *value, value2: [0.0; 2], value3: [0.0; 3], value4: [0.0; 4],
                }),
            }
        }
    }

    /// What a mesh glows with, and whether that is by its own name (its
    /// material's other meshes do not).
    pub fn glow(&self, mesh: &str, material: &str, shader: &str) -> Option<(Glow, bool)> {
        self.glows.iter().rev().find_map(|r| {
            if r.who.material(material, shader) {
                Some((r.glow, false))
            } else {
                r.who.mesh(mesh).then_some((r.glow, true))
            }
        })
    }

    /// Note where the lamp heads in a mesh are (world space).
    pub fn mesh(&mut self, mesh: &str, material: &str, shader: &str, pos: &[f32], idx: &[u32]) {
        let hits: Vec<usize> = (0..self.series.len()).filter(|&i| {
            let w = &self.series[i].who;
            w.material(material, shader) || w.mesh(mesh)
        }).collect();
        if hits.is_empty() || idx.len() < 3 {
            return;
        }
        let p = |i: u32| Vec3::from_slice(&pos[i as usize * 3..]);
        // connected pieces, by place: the file splits vertices at every edge
        let mut ids: HashMap<[i32; 3], u32> = HashMap::new();
        let vert: Vec<u32> = (0..pos.len() as u32 / 3).map(|i| {
            let n = ids.len() as u32;
            *ids.entry((p(i) * 100.0).round().as_ivec3().to_array()).or_insert(n)
        }).collect();
        let mut root: Vec<u32> = (0..ids.len() as u32).collect();
        fn top(root: &mut [u32], mut i: u32) -> u32 {
            while root[i as usize] != i {
                root[i as usize] = root[root[i as usize] as usize];
                i = root[i as usize];
            }
            i
        }
        for t in idx.chunks_exact(3) {
            let a = top(&mut root, vert[t[0] as usize]);
            for &o in &t[1..] {
                let b = top(&mut root, vert[o as usize]);
                root[b as usize] = a;
            }
        }
        for i in hits {
            let s = &mut self.series[i];
            for t in idx.chunks_exact(3) {
                let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
                let n = (b - a).cross(c - a) * 0.5;
                s.tris.push(((a + b + c) / 3.0, n, s.pieces + top(&mut root, vert[t[0] as usize])));
            }
            s.pieces += root.len() as u32;
        }
    }

    /// All lamps, once every mesh was shown.
    pub fn finish(self) -> Vec<TrackLight> {
        let mut out = self.lamps;
        for (i, s) in self.series.into_iter().enumerate() {
            let heads = heads(&s.tris, s.merge);
            if crate::envc::var_os("EVOVIEW_LIGHT_LOG").is_some() {
                println!("LIGHTSERIES {i}: {} lamp(s) from {} triangle(s), {:?}", heads.len(), s.tris.len(), s.who);
            }
            let off = Vec3::from(s.lamp.pos);
            let share = share(&heads.iter().map(|h| h.0).collect::<Vec<_>>());
            for ((p, n), k) in heads.into_iter().zip(share) {
                let mut l = s.lamp;
                l.intensity *= k;
                l.pos = (p + off).to_array();
                if s.normal {
                    l.dir = n.try_normalize().unwrap_or(Vec3::NEG_Y).to_array();
                }
                out.push(l);
            }
        }
        if crate::envc::var_os("EVOVIEW_LIGHT_LOG").is_some() {
            for l in &out {
                println!("LIGHT {:.1?} dir {:.2?} rgb {:.2?} I {:.2} r {} out {} fall {:.2} on {}", l.pos, l.dir, l.color, l.intensity, l.radius, l.outer, l.falloff, l.always_on);
            }
        }
        if out.len() > MAX_LAMPS {
            println!("ac1 track: {} lamps, the first {MAX_LAMPS} kept", out.len());
            out.truncate(MAX_LAMPS);
        }
        out
    }
}

/// ⚠ Several heads on one mast (within 4 m): together they give one, by eye.
/// Shutoko's parking areas have four a mast and came out white.
fn share(p: &[Vec3]) -> Vec<f32> {
    const NEAR: f32 = 4.0;
    let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    let cell = |v: Vec3| (v / NEAR).floor().as_ivec3();
    for (i, v) in p.iter().enumerate() {
        grid.entry(cell(*v).to_array()).or_default().push(i);
    }
    p.iter().map(|v| {
        let g = cell(*v);
        let n = (0..27).filter_map(|i| grid.get(&[g.x + i % 3 - 1, g.y + i / 3 % 3 - 1, g.z + i / 9 - 1])).flatten()
            .filter(|&&j| p[j].distance(*v) < NEAR).count();
        1.0 / n.max(1) as f32
    }).collect()
}

/// The lamp heads among triangles: one per connected piece, pieces closer
/// than `merge` as one; a piece much longer than that (a tunnel's strip of
/// lights) is cut into lengths. Centre and normal of each.
fn heads(tris: &[(Vec3, Vec3, u32)], merge: f32) -> Vec<(Vec3, Vec3)> {
    // piece -> weight, centre sum, normal sum, box
    let mut pieces: HashMap<(u32, [i32; 3]), (f32, Vec3, Vec3, Vec3, Vec3)> = HashMap::new();
    let mut size: HashMap<u32, (Vec3, Vec3)> = HashMap::new();
    for (c, _, k) in tris {
        let e = size.entry(*k).or_insert((*c, *c));
        *e = (e.0.min(*c), e.1.max(*c));
    }
    let cut = (merge * 2.0).max(6.0);
    for (c, n, k) in tris {
        let (lo, hi) = size[k];
        let part = if (hi - lo).max_element() > cut { ((*c - lo) / merge.max(5.0)).floor().as_ivec3().to_array() } else { [0; 3] };
        let w = n.length() + 1e-6;
        let e = pieces.entry((*k, part)).or_insert((0.0, Vec3::ZERO, Vec3::ZERO, *c, *c));
        *e = (e.0 + w, e.1 + *c * w, e.2 + *n, e.3.min(*c), e.4.max(*c));
    }
    let mut list: Vec<((u32, [i32; 3]), Vec3, Vec3)> = pieces.into_iter().map(|(k, p)| (k, p.1 / p.0, p.2)).collect();
    list.sort_by(|a, b| a.0.cmp(&b.0));
    // near ones join the first that took their place (a head's far and near
    // models, its several parts); not two lengths of one strip
    let r = merge.max(0.3);
    let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    let mut out: Vec<(Vec3, Vec3, f32, u32)> = Vec::new();
    for ((k, _), c, n) in list {
        let g = (c / r).floor().as_ivec3();
        let near = (0..27).filter_map(|i| grid.get(&[g.x + i % 3 - 1, g.y + i / 3 % 3 - 1, g.z + i / 9 - 1])).flatten()
            .copied().find(|&j| out[j].3 != k && (out[j].0 / out[j].2).distance(c) < r);
        match near {
            Some(j) => {
                out[j].0 += c;
                out[j].1 += n;
                out[j].2 += 1.0;
            }
            None => {
                grid.entry(g.to_array()).or_default().push(out.len());
                out.push((c, n, 1.0, k));
            }
        }
    }
    out.into_iter().map(|(c, n, k, _)| (c / k, n)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sections(text: &str) -> Vec<Section> {
        let p = std::env::temp_dir().join(format!("evoview_csp_{}_{:?}.ini", std::process::id(), std::thread::current().id()));
        std::fs::write(&p, text).unwrap();
        let mut s = Vec::new();
        read(&p, &[], 0, &mut s);
        let _ = std::fs::remove_file(&p);
        s
    }

    #[test]
    fn wildcards() {
        assert!(wild("mat_lamp???_head", "MAT_lamp201_head") && wild("?.kn5", "ks_x.kn5") && wild("tree", "Tree"));
        assert!(!wild("lamp2", "lamp22") && !wild("a?b", "ac"));
    }

    #[test]
    fn colours() {
        let near = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-3);
        assert!(near(color("255, 173, 65, 0.006").unwrap(), [1.53, 1.038, 0.39]));
        assert!(near(color("'#ff8000', 2").unwrap(), [2.0, 1.0039, 0.0]));
        assert!(near(color("100").unwrap(), [100.0; 3]));
        assert_eq!(color("ORIGINAL"), None);
    }

    /// Two lamp heads 30 m apart, each a box of two loose quads.
    fn posts() -> (Vec<f32>, Vec<u32>) {
        let (mut p, mut i) = (Vec::new(), Vec::new());
        for x in [0.0f32, 30.0] {
            for y in [8.0f32, 8.2] {
                let b = p.len() as u32 / 3;
                for (dx, dz) in [(0.0, 0.0), (1.0, 0.0), (1.0, 0.5), (0.0, 0.5)] {
                    p.extend_from_slice(&[x + dx, y, dz]);
                }
                i.extend_from_slice(&[b, b + 1, b + 2, b, b + 2, b + 3]);
            }
        }
        (p, i)
    }

    #[test]
    fn a_series_is_one_lamp_per_head() {
        let s = sections("[CONDITION_...] ; c\nNAME=SUN_SMOOTH\nINPUT=SUN\nLUT=(|0=0|88=0|88=1|180=1)\n\
            [LIGHT_SERIES_0]\nMATERIALS=lamp?_head, \\\n  other\nCOLOR=255,173,65,0.006\nRANGE=35\nSPOT=140\nRANGE_GRADIENT_OFFSET=0.65\n\
            CLUSTER_THRESHOLD=4\nOFFSET=0,-1,0\nCONDITION=SUN_SMOOTH\n[LIGHT_SERIES_1]\nACTIVE=0\nMATERIALS=lamp?\nCOLOR=1,1,1\n\
            [LIGHT_...]\nPOSITION=1,2,3\nCOLOR=1,1,1,1\n[LIGHT_...]\nPOSITION=4,2,3\nCOLOR=1,1,1,1\n[LIGHT_POLLUTION]\nCOLOR=1,1,1\n");
        let mut c = Config::from_sections(&s);
        let (p, i) = posts();
        c.mesh("m", "lamp101_head", "ksPerPixel", &p, &i);
        c.mesh("m", "road", "ksPerPixel", &p, &i);
        let l = c.finish();
        assert_eq!(l.len(), 4);
        assert!(l[0].always_on && !l[0].spot && l[1].pos == [4.0, 2.0, 3.0]);
        let h = &l[2];
        assert!(!h.always_on && h.spot && h.outer == 70.0 && h.radius == 35.0 && (h.falloff + 1.65).abs() < 1e-5);
        assert!((Vec3::from(h.pos) - Vec3::new(0.5, 7.1, 0.25)).length() < 1e-3, "{h:?}");
        assert!((l[3].pos[0] - 30.5).abs() < 1e-3);
    }

    #[test]
    fn a_strip_of_lights_is_cut_up() {
        // one quad strip 100 m long
        let (mut p, mut i) = (Vec::new(), Vec::new());
        for k in 0..=100u32 {
            p.extend_from_slice(&[k as f32, 5.0, 0.0, k as f32, 5.0, 0.3]);
            if k > 0 {
                let b = k * 2;
                i.extend_from_slice(&[b - 2, b - 1, b, b, b - 1, b + 1]);
            }
        }
        let mut c = Config::from_sections(&sections("[LIGHT_SERIES_0]\nMESHES=strip\nCOLOR=1,1,1\nCLUSTER_THRESHOLD=10\nDIRECTION=NORMAL\n"));
        c.mesh("strip", "x", "y", &p, &i);
        let l = c.finish();
        assert!((8..=11).contains(&l.len()), "{}", l.len());
        assert!(l[0].dir[1].abs() > 0.99);
    }

    #[test]
    fn heads_of_one_mast_share() {
        let s = share(&[Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::X * 30.0]);
        assert!((s[0] - 0.25).abs() < 1e-3 && s[4] == 1.0, "{s:?}");
    }

    #[test]
    fn what_glows_and_when() {
        let s = sections("[CONDITION_1]\nNAME=WINTER\nINPUT=YEAR_PROGRESS\n[MATERIAL_ADJUSTMENT_0]\nMATERIALS=window?\nKEY_0=ksDiffuse\nVALUE_0=1\nKEY_1=ksEmissive\n\
            VALUE_1=1,1,1,3\nCONDITION=NIGHT_SMOOTH\n[MATERIAL_ADJUSTMENT_1]\nMESHES=sign\nKEY_0=ksEmissive\nVALUE_0=2,2,2\nCONDITION=ALWAYS_ON\n\
            [MATERIAL_ADJUSTMENT_2]\nMATERIALS=window?\nKEY_0=ksEmissive\nVALUE_0=9,9,9\nCONDITION=WINTER\n\
            [MODEL_REPLACEMENT_0]\nFILE=?.kn5\nHIDE=Box1, House_?\n");
        let c = Config::from_sections(&s);
        assert_eq!(c.glow("m", "window3", "s"), Some((Glow { rgb: [3.0; 3], day: false }, false)));
        assert_eq!(c.glow("sign", "x", "s"), Some((Glow { rgb: [2.0; 3], day: true }, true)));
        assert_eq!(c.glow("m", "x", "s"), None);
        assert!(c.hidden("a.kn5", "house_12") && !c.hidden("a.kn5", "box12"));
    }

    #[test]
    fn materials_as_the_config_sets_them() {
        let s = sections("[SHADER_REPLACEMENT_...]\nMATERIALS=tree_ash\nPROP_...=ksAmbient, 0.25\nPROP_...=ksDiffuse, 0.20\nPROP_0=offsetDSpeed, 1, 0\n\
            [SHADER_REPLACEMENT_...]\nMATERIALS=tree_ash\nSHADER=ksMultilayer\nPROP_...=ksAmbient, 0.9\n\
            [MATERIAL_ADJUSTMENT_0]\nMATERIALS=tree?\nKEY_0=ksDiffuse\nVALUE_0=0.04\nVALUE_0_OFF=0.11\nKEY_1=ksSpecular\nVALUE_1=1\nVALUE_1_OFF=ORIGINAL\n\
            KEY_2=ksAlphaRef\nVALUE_2=0\nVALUE_2_OFF=-193\nCONDITION=NIGHT_SMOOTH\n\
            [MATERIAL_ADJUSTMENT_1]\nMATERIALS=grass\nKEY_0=ksDiffuse\nVALUE_0=0.1\nOFF_VALUE_0=0.25\nCONDITION=WET\n\
            [MATERIAL_ADJUSTMENT_3]\nMATERIALS=grass\nKEY_0=ksDiffuse\nVALUE_0=0.1\nOFF_VALUE_0=0.7\nCONDITION=SEASON_SUMMER\n\
            [CONDITION_1]\nNAME=TREE_FIX\nINPUT=SUN\nLUT=(|0=1.5|70=1.5|70=1.1|180=1.1)\n\
            [MATERIAL_ADJUSTMENT_2]\nMATERIALS=wood\nKEY_0=ksAmbient\nVALUE_0=0.2\nKEY_1=ksSpecular\nVALUE_1=0.1\nCONDITION=TREE_FIX\n");
        let c = Config::from_sections(&s);
        let mut m = rustyac_content::kn5::Material { name: "Tree_Ash".into(), shader: "ksTree".into(), alpha_blend_mode: 0, alpha_tested: true,
            depth_mode: 0, properties: Vec::new(), textures: Vec::new() };
        c.adjust(&mut m);
        let got: Vec<(String, f32)> = m.properties.iter().map(|p| (p.name.display().into_owned(), p.value)).collect();
        assert_eq!(got, [("ksAmbient".to_string(), 0.25), ("ksDiffuse".to_string(), 0.11)]);
        let set = |n: &str| {
            let mut m = rustyac_content::kn5::Material { name: n.into(), properties: Vec::new(), ..m.clone() };
            c.adjust(&mut m);
            m.properties.iter().map(|p| p.value).collect::<Vec<f32>>()
        };
        assert_eq!(set("grass"), [0.25]);
        assert!((set("wood")[0] - 0.3).abs() < 1e-6 && set("wood")[1] == 0.1);
    }
}
