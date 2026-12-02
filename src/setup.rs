//! The car setup screen, the way the game builds its own.
//!
//! The game's setup page (uiresources\js\components.js, VehicleSetupPage)
//! gets a list of sliders from the exe (CarSetupCommands.proto:
//! CarSetupUISlider {1 name, 2 value, 3 step, 4 min, 5 max, 6 precision,
//! 7 is_active, 8 hide_value, 9 treat_as_boolean, 10 unit}). Each slider is
//! one CarSetupData field (the .carsetup) with the car's limits for it from
//! the .carsetuplimits (CarSetupLimits.proto, the same tree with a
//! SetupSettingLimits at every leaf: 1 step, 2 min, 3 max, 4 is_modifiable,
//! 5 hide_value, 6 lut, 7 unit, 8 fractional_digits, 9 curve, 10
//! treat_as_boolean, 11 is_negative). Both schemas are embedded in the exe.
//!
//! The page shows a slider when it is active and min != max. The values are
//! the raw setup values (N/m, m, psi, deg, clicks), with the precision of the
//! step's first non-zero decimal (ksUI.getNonZeroDecimalPosition). Its
//! sections and their order are the page's own (Tyres, Electronics, Fuel
//! strategy, Mechanical, Dampers, Aero). engine_map and ers_deployment_map
//! show one more than they store (offset_ = 1).
//!
//! An edited setup is written as a CarSetupData protobuf, the format the
//! game saves, under %APPDATA%\evoview\setups\<car>\<track>\<name>.carsetup
//! - never into the game's own Saved Games folder.

use std::path::PathBuf;

// ------------------------------------------------------------ protobuf --

/// One field of a parsed message.
#[derive(Clone, Debug)]
enum V {
    Var(u64),
    F32(f32),
    F64(u64),
    /// a sub-message (or a packed / string / bytes run, kept as bytes too)
    Msg(Node, Vec<u8>),
}

#[derive(Clone, Debug, Default)]
struct Node {
    f: Vec<(u32, V)>,
}

fn varint(d: &[u8], i: &mut usize) -> Option<u64> {
    let (mut r, mut s) = (0u64, 0u32);
    loop {
        let b = *d.get(*i)?;
        *i += 1;
        r |= ((b & 0x7f) as u64) << s;
        if b < 0x80 {
            return Some(r);
        }
        s += 7;
        if s > 63 {
            return None;
        }
    }
}

impl Node {
    /// None when `d` is not one message end to end.
    fn parse(d: &[u8]) -> Option<Node> {
        let (mut n, mut i) = (Node::default(), 0usize);
        while i < d.len() {
            let k = varint(d, &mut i)?;
            let (f, t) = ((k >> 3) as u32, k & 7);
            if f == 0 {
                return None;
            }
            let v = match t {
                0 => V::Var(varint(d, &mut i)?),
                1 => {
                    let b = d.get(i..i + 8)?;
                    i += 8;
                    V::F64(u64::from_le_bytes(b.try_into().ok()?))
                }
                5 => {
                    let b = d.get(i..i + 4)?;
                    i += 4;
                    V::F32(f32::from_le_bytes(b.try_into().ok()?))
                }
                2 => {
                    let l = varint(d, &mut i)? as usize;
                    let b = d.get(i..i + l)?.to_vec();
                    i += l;
                    V::Msg(Node::parse(&b).unwrap_or_default(), b)
                }
                _ => return None,
            };
            n.f.push((f, v));
        }
        Some(n)
    }

    fn put_varint(o: &mut Vec<u8>, mut v: u64) {
        while v >= 0x80 {
            o.push((v as u8) | 0x80);
            v >>= 7;
        }
        o.push(v as u8);
    }

    fn encode(&self) -> Vec<u8> {
        let mut o = Vec::new();
        for (f, v) in &self.f {
            match v {
                V::Var(x) => {
                    Self::put_varint(&mut o, (*f as u64) << 3);
                    Self::put_varint(&mut o, *x);
                }
                V::F64(x) => {
                    Self::put_varint(&mut o, (*f as u64) << 3 | 1);
                    o.extend_from_slice(&x.to_le_bytes());
                }
                V::F32(x) => {
                    Self::put_varint(&mut o, (*f as u64) << 3 | 5);
                    o.extend_from_slice(&x.to_le_bytes());
                }
                V::Msg(n, raw) => {
                    // a node edited here re-encodes; one never touched keeps
                    // its bytes (strings, packed runs)
                    let b = if n.f.is_empty() { raw.clone() } else { n.encode() };
                    Self::put_varint(&mut o, (*f as u64) << 3 | 2);
                    Self::put_varint(&mut o, b.len() as u64);
                    o.extend_from_slice(&b);
                }
            }
        }
        o
    }

    /// The `nth` sub-message `f` (repeated fields count from 0).
    fn msg(&self, f: u32, nth: usize) -> Option<&Node> {
        self.f.iter().filter(|e| e.0 == f).filter_map(|e| match &e.1 { V::Msg(n, _) => Some(n), _ => None }).nth(nth)
    }

    /// The `nth` sub-message `f`, made (empty) with any before it when
    /// missing.
    fn msg_mut(&mut self, f: u32, nth: usize) -> &mut Node {
        while self.f.iter().filter(|e| e.0 == f).count() <= nth {
            self.f.push((f, V::Msg(Node::default(), Vec::new())));
        }
        let i = self.f.iter().enumerate().filter(|e| e.1 .0 == f).nth(nth).map(|e| e.0).unwrap();
        match &mut self.f[i].1 {
            V::Msg(n, raw) => {
                raw.clear();
                n
            }
            _ => unreachable!(),
        }
    }

    /// Repeated float `f`: packed runs and single fields, in order.
    fn floats(&self, f: u32) -> Vec<f32> {
        let mut o = Vec::new();
        for (g, v) in &self.f {
            if *g != f {
                continue;
            }
            match v {
                V::F32(x) => o.push(*x),
                V::Msg(_, raw) if raw.len() % 4 == 0 => o.extend(raw.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))),
                _ => {}
            }
        }
        o
    }

    fn float(&self, f: u32) -> Option<f32> {
        self.f.iter().rev().find_map(|(g, v)| match (g == &f, v) {
            (true, V::F32(x)) => Some(*x),
            _ => None,
        })
    }

    fn var(&self, f: u32) -> Option<u64> {
        self.f.iter().rev().find_map(|(g, v)| match (g == &f, v) {
            (true, V::Var(x)) => Some(*x),
            _ => None,
        })
    }

    fn text(&self, f: u32) -> Option<String> {
        self.f.iter().rev().find_map(|(g, v)| match (g == &f, v) {
            (true, V::Msg(_, raw)) => std::str::from_utf8(raw).ok().map(str::to_string),
            _ => None,
        })
    }

    fn set_float(&mut self, f: u32, x: f32) {
        self.f.retain(|e| e.0 != f);
        self.f.push((f, V::F32(x)));
    }

    /// Repeated float `f`, written as single (unpacked) fields - proto3
    /// readers take either.
    fn set_floats(&mut self, f: u32, xs: &[f32]) {
        let at = self.f.iter().position(|e| e.0 == f).unwrap_or(self.f.len());
        self.f.retain(|e| e.0 != f);
        let at = at.min(self.f.len());
        for (k, x) in xs.iter().enumerate() {
            self.f.insert(at + k, (f, V::F32(*x)));
        }
    }
}

// ------------------------------------------------------------- sliders --

/// Where a slider's value lives: the path of (field, repeat index) to a
/// message, then the float field in it; `list` = a repeated float and the
/// index in it (arbs, brake_ducts).
#[derive(Clone, Copy, Debug)]
struct Path {
    msgs: &'static [(u32, usize)],
    leaf: u32,
    list: Option<usize>,
}

/// SetupSettingLimits.
#[derive(Clone, Debug, Default)]
pub struct Limit {
    pub step: f32,
    pub min: f32,
    pub max: f32,
    pub modifiable: bool,
    pub hide_value: bool,
    pub boolean: bool,
    pub unit: String,
}

impl Limit {
    fn read(n: &Node) -> Limit {
        Limit {
            step: n.float(1).unwrap_or(0.0),
            min: n.float(2).unwrap_or(0.0),
            max: n.float(3).unwrap_or(0.0),
            modifiable: n.var(4).unwrap_or(0) != 0,
            hide_value: n.var(5).unwrap_or(0) != 0,
            boolean: n.var(10).unwrap_or(0) != 0,
            unit: n.text(7).unwrap_or_default(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Section {
    Tyres,
    Electronics,
    Fuel,
    Mechanical,
    Dampers,
    Aero,
}

impl Section {
    pub const ALL: [Section; 6] = [Section::Tyres, Section::Electronics, Section::Fuel, Section::Mechanical, Section::Dampers, Section::Aero];
    pub fn name(self) -> &'static str {
        match self {
            Section::Tyres => "Tyres",
            Section::Electronics => "Electronics",
            Section::Fuel => "Fuel strategy",
            Section::Mechanical => "Mechanical",
            Section::Dampers => "Dampers",
            Section::Aero => "Aero",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Slider {
    /// the game's slider name (pressure_FL, arbs0, differentialpreload...)
    pub name: String,
    /// what the row says, and the group it sits under on the page
    pub label: String,
    pub group: &'static str,
    pub section: Section,
    pub lim: Limit,
    pub value: f32,
    /// the value it opened with
    pub start: f32,
    /// shown as value + offset (engine_map, ers_deployment_map: 1)
    pub offset: f32,
    /// shown as these names instead of the number (compounds, MGU-H)
    pub names: Vec<String>,
    path: Path,
}

impl Slider {
    /// The digits the game shows (ksUI.getNonZeroDecimalPosition on the
    /// step): none for a whole step, else one plus the zeros right after
    /// the point (0.25 -> 1, 0.005 -> 3).
    pub fn precision(&self) -> usize {
        let f = (self.lim.step.abs() as f64).fract();
        if f == 0.0 {
            return 0;
        }
        let mut p = 1;
        while f * 10f64.powi(p) < 1.0 && p < 8 {
            p += 1;
        }
        p as usize
    }

    pub fn shown(&self) -> String {
        if self.lim.boolean {
            return if self.value != 0.0 { "On".into() } else { "Off".into() };
        }
        let i = self.value.round() as i64;
        if let Some(n) = (i >= 0).then(|| self.names.get(i as usize)).flatten() {
            return n.clone();
        }
        let v = format!("{:.*}", self.precision(), self.value + self.offset);
        if self.lim.hide_value || self.lim.unit.is_empty() {
            v
        } else {
            format!("{v} {}", unit_name(&self.lim.unit))
        }
    }

    /// One step (`n` steps) up or down, snapped to min + k step.
    pub fn nudge(&mut self, n: f32) {
        let (lo, hi) = (self.lim.min.min(self.lim.max), self.lim.max.max(self.lim.min));
        let step = if self.lim.step > 0.0 { self.lim.step } else { (hi - lo) / 100.0 };
        if step <= 0.0 {
            return;
        }
        let k = ((self.value - lo) / step).round() + n;
        self.value = (lo + k * step).clamp(lo, hi);
        // float noise off (0.1 + 0.2)
        let p = 10f32.powi(self.precision() as i32 + 2);
        self.value = (self.value * p).round() / p;
    }

    /// Where on its track the value sits, 0..1.
    pub fn frac(&self) -> f32 {
        let (lo, hi) = (self.lim.min.min(self.lim.max), self.lim.max.max(self.lim.min));
        if hi > lo { ((self.value - lo) / (hi - lo)).clamp(0.0, 1.0) } else { 0.5 }
    }

    /// The game's "fromcenter" slider: |min| == |max|.
    pub fn centred(&self) -> bool {
        (self.lim.min.abs() - self.lim.max.abs()).abs() < 1e-6 && self.lim.min != 0.0
    }

    pub fn changed(&self) -> bool {
        (self.value - self.start).abs() > 1e-6
    }
}

fn unit_name(u: &str) -> &str {
    match u {
        "DEG" | "deg" => "°",
        "PSI" => "psi",
        _ => u,
    }
}

const WHEELS: [&str; 4] = ["FL", "FR", "RL", "RR"];
const WHEEL_NAMES: [&str; 4] = ["Front left", "Front right", "Rear left", "Rear right"];

/// The page's rows, in its order: (section, group, slider name, label,
/// path in the setup).
fn layout() -> Vec<(Section, String, String, String, Path)> {
    use Section::*;
    let mut v: Vec<(Section, String, String, String, Path)> = Vec::new();
    let p = |msgs: &'static [(u32, usize)], leaf: u32| Path { msgs, leaf, list: None };
    let pl = |msgs: &'static [(u32, usize)], leaf: u32, i: usize| Path { msgs, leaf, list: Some(i) };
    // per-wheel paths need a 'static slice per wheel
    const AL: [&[(u32, usize)]; 4] = [&[(4, 0)], &[(4, 1)], &[(4, 2)], &[(4, 3)]];
    const SU: [&[(u32, usize)]; 4] = [&[(2, 0)], &[(2, 1)], &[(2, 2)], &[(2, 3)]];
    const BS: [&[(u32, usize)]; 4] = [&[(2, 0), (2, 0)], &[(2, 1), (2, 0)], &[(2, 2), (2, 0)], &[(2, 3), (2, 0)]];
    const DA: [&[(u32, usize)]; 4] = [&[(3, 0)], &[(3, 1)], &[(3, 2)], &[(3, 3)]];
    // tyres: FL, RL, FR, RR groups (caster on the fronts only, as the page)
    for w in [0, 2, 1, 3] {
        let g = WHEEL_NAMES[w].to_string();
        let mut rows = vec![("pressure", "Pressure", 1), ("toe", "Toe", 3), ("camber", "Camber", 2)];
        if w < 2 {
            rows.push(("caster", "Caster", 4));
        }
        for (n, l, f) in rows {
            v.push((Tyres, g.clone(), format!("{n}_{}", WHEELS[w]), l.into(), p(AL[w], f)));
        }
    }
    let el: &'static [(u32, usize)] = &[(5, 0)];
    for (n, l, f) in [("tc1", "Traction control", 1), ("tc2", "TC cut", 2), ("abs", "ABS", 3), ("esc", "ESC", 6),
                      ("engine_map", "Engine map", 4), ("turbo_boost_lv", "Turbo boost", 7),
                      ("ers_deployment_map", "ERS deployment", 8), ("ers_recharge_lv", "ERS recharge", 9),
                      ("ers_heat_charging", "MGU-H", 10), ("ebb", "Engine braking", 11)] {
        v.push((Electronics, "Electronics".into(), n.into(), l.into(), p(el, f)));
    }
    v.push((Fuel, "Fuel strategy".into(), "fuel".into(), "Fuel".into(), p(&[(7, 0)], 1)));
    v.push((Fuel, "Fuel strategy".into(), "compound_FL".into(), "Front compound".into(), p(AL[0], 7)));
    v.push((Fuel, "Fuel strategy".into(), "compound_RL".into(), "Rear compound".into(), p(AL[2], 7)));
    let mb: &'static [(u32, usize)] = &[(1, 0)];
    let br: &'static [(u32, usize)] = &[(1, 0), (3, 0)];
    let df: &'static [(u32, usize)] = &[(1, 0), (4, 0)];
    v.push((Mechanical, "Front".into(), "arbs0".into(), "Anti-roll bar".into(), pl(mb, 1, 0)));
    v.push((Mechanical, "Front".into(), "brakestorque_multiplier".into(), "Brake power".into(), p(br, 2)));
    v.push((Mechanical, "Front".into(), "brakesfront_bias".into(), "Brake bias".into(), p(br, 1)));
    v.push((Mechanical, "Front".into(), "steer_ratio".into(), "Steering ratio".into(), p(mb, 2)));
    for w in [0, 1, 2, 3] {
        let g = WHEEL_NAMES[w].to_string();
        v.push((Mechanical, g.clone(), format!("wheel_rate_{}", WHEELS[w]), "Spring rate".into(), p(SU[w], 1)));
        v.push((Mechanical, g.clone(), format!("bump_stop_uprate_{}", WHEELS[w]), "Bump stop rate".into(), p(BS[w], 2)));
        v.push((Mechanical, g, format!("bump_stop_uprange_{}", WHEELS[w]), "Bump stop range".into(), p(BS[w], 1)));
    }
    v.push((Mechanical, "Rear".into(), "arbs1".into(), "Anti-roll bar".into(), pl(mb, 1, 1)));
    v.push((Mechanical, "Rear".into(), "differentialpreload".into(), "Diff preload".into(), p(df, 3)));
    v.push((Mechanical, "Rear".into(), "differentialcoast".into(), "Diff coast".into(), p(df, 2)));
    v.push((Mechanical, "Rear".into(), "differentialpower".into(), "Diff power".into(), p(df, 1)));
    for w in [0, 2, 1, 3] {
        let g = WHEEL_NAMES[w].to_string();
        for (n, l, f) in [("slow_bump", "Bump", 1), ("slow_rebound", "Rebound", 3), ("fast_bump", "Fast bump", 2), ("fast_rebound", "Fast rebound", 4)] {
            v.push((Dampers, g.clone(), format!("{n}_{}", WHEELS[w]), l.into(), p(DA[w], f)));
        }
    }
    let ae: &'static [(u32, usize)] = &[(6, 0)];
    v.push((Aero, "Front".into(), "front_target_height".into(), "Ride height".into(), p(ae, 2)));
    v.push((Aero, "Front".into(), "front_wing_angle".into(), "Wing".into(), p(ae, 4)));
    v.push((Aero, "Front".into(), "brake_duct0".into(), "Brake duct".into(), pl(br, 3, 0)));
    v.push((Aero, "Rear".into(), "rear_target_height".into(), "Ride height".into(), p(ae, 3)));
    v.push((Aero, "Rear".into(), "rear_wing_angle".into(), "Wing".into(), p(ae, 5)));
    v.push((Aero, "Rear".into(), "brake_duct1".into(), "Brake duct".into(), pl(br, 3, 1)));
    v
}

/// The limits node for a setup path: the same tree, but repeated floats
/// in the setup (arbs, ducts) are repeated limits messages there.
fn limit_at(lim: &Node, p: &Path) -> Option<Limit> {
    let mut n = lim;
    for &(f, i) in p.msgs {
        n = n.msg(f, i)?;
    }
    let leaf = n.msg(p.leaf, p.list.unwrap_or(0))?;
    Some(Limit::read(leaf))
}

fn value_at(s: &Node, p: &Path) -> Option<f32> {
    let mut n = s;
    for &(f, i) in p.msgs {
        n = n.msg(f, i)?;
    }
    match p.list {
        Some(i) => n.floats(p.leaf).get(i).copied(),
        None => n.float(p.leaf),
    }
}

fn set_at(s: &mut Node, p: &Path, x: f32) {
    let mut n = s;
    for &(f, i) in p.msgs {
        n = n.msg_mut(f, i);
    }
    match p.list {
        Some(i) => {
            let mut v = n.floats(p.leaf);
            if v.len() <= i {
                v.resize(i + 1, 0.0);
            }
            v[i] = x;
            n.set_floats(p.leaf, &v);
        }
        None => n.set_float(p.leaf, x),
    }
}

/// The car's setup as the page shows it.
#[derive(Clone, Debug)]
pub struct Sheet {
    pub sliders: Vec<Slider>,
    base: Node,
    /// where the values came from ("stock: <file>", or the player's file)
    pub source: String,
    pub car_screen: String,
    pub single_compound: bool,
}

impl Sheet {
    /// `limits` = the .carsetuplimits bytes; `setup` = the setup the car
    /// runs (its stock one, or the player's); `compounds` = the names for
    /// the compatible tyres, in their index order.
    pub fn build(limits: &[u8], setup: &[u8], source: String, car_screen: String, compounds: &[String]) -> Option<Sheet> {
        let lim = Node::parse(limits)?;
        let base = Node::parse(setup).unwrap_or_default();
        let single = lim.var(100).unwrap_or(0) != 0;
        let mut sliders = Vec::new();
        for (section, group, name, label, path) in layout() {
            let Some(l) = limit_at(&lim, &path) else { continue };
            // the page: only active sliders whose range is not a point
            if !l.modifiable || l.min == l.max {
                continue;
            }
            if single && name == "compound_RL" {
                continue;
            }
            let raw = value_at(&base, &path).unwrap_or(0.0);
            let (lo, hi) = (l.min.min(l.max), l.max.max(l.min));
            let mut s = Slider {
                label: if single && name == "compound_FL" { "Compound".into() } else { label },
                group: Box::leak(group.into_boxed_str()),
                section,
                value: raw.clamp(lo, hi),
                start: 0.0,
                offset: if name == "engine_map" || name == "ers_deployment_map" { 1.0 } else { 0.0 },
                names: if name.starts_with("compound_") { compounds.to_vec() } else if name == "ers_heat_charging" { vec!["Deploy".into(), "Charge".into()] } else { Vec::new() },
                name,
                lim: l,
                path,
            };
            s.start = s.value;
            sliders.push(s);
        }
        Some(Sheet { sliders, base, source, car_screen, single_compound: single })
    }

    pub fn sections(&self) -> Vec<Section> {
        Section::ALL.into_iter().filter(|s| self.sliders.iter().any(|r| r.section == *s)).collect()
    }

    pub fn dirty(&self) -> bool {
        self.sliders.iter().any(Slider::changed)
    }

    /// Back to what it opened with.
    pub fn reset(&mut self) {
        for s in &mut self.sliders {
            s.value = s.start;
        }
    }

    /// The setup with the sliders' values in, as CarSetupData bytes. A
    /// single compound goes on all four wheels; a compound on both wheels
    /// of its axle.
    pub fn encode(&self) -> Vec<u8> {
        let mut n = self.base.clone();
        for s in &self.sliders {
            set_at(&mut n, &s.path, s.value);
            if s.name.starts_with("compound_") {
                let wheels: &[usize] = if self.single_compound { &[0, 1, 2, 3] } else if s.name == "compound_FL" { &[0, 1] } else { &[2, 3] };
                for &w in wheels {
                    n.msg_mut(4, w).set_float(7, s.value);
                }
            }
        }
        // a setup this build wrote: version 1, as the game's own
        if n.var(10).is_none() {
            n.f.push((10, V::Var(1)));
        }
        n.encode()
    }

    /// Mark the current values as the ones it opened with (after applying).
    pub fn commit(&mut self) {
        for s in &mut self.sliders {
            s.start = s.value;
        }
    }
}

/// The sheet for the car as it runs now: its limits (CarData f16), and the
/// player's setup file when one is on, else the car's stock setup.
/// `override_setup`: other setup bytes to show instead (Load).
pub fn sheet_for(vfs: &mut crate::load::Vfs, p: &crate::carphys::Physics, compounds: &[String], override_setup: Option<(&[u8], String)>) -> Result<Sheet, String> {
    let cd = vfs.read(&p.source);
    let mut lim_path = None;
    crate::proto::fields(&cd, 0, cd.len(), |f, v| {
        if let (16, Some(r)) = (f, v.range()) {
            lim_path = Some(crate::proto::text(&cd, r));
        }
    });
    let lim_path = lim_path.ok_or("this car has no setup limits (.carsetuplimits)")?;
    let k = vfs.find(&lim_path, None).ok_or_else(|| format!("{lim_path} is not in the car's files"))?;
    let limits = vfs.read(&k);
    let (setup, source) = match override_setup {
        Some((d, name)) => (d.to_vec(), name),
        None if !p.user_setup.is_empty() => (
            std::fs::read(&p.user_setup).map_err(|e| format!("{}: {e}", p.user_setup))?,
            std::path::Path::new(&p.user_setup).file_stem().map_or("your setup".into(), |s| s.to_string_lossy().to_string()),
        ),
        None if !p.setup_source.is_empty() => (
            vfs.read(&p.setup_source),
            format!("stock: {}", p.setup_source.rsplit(['\\', '/']).next().unwrap_or("").trim_end_matches(".carsetup")),
        ),
        None => (Vec::new(), "stock".into()),
    };
    let screen = if p.screen_name.is_empty() { "car".to_string() } else { p.screen_name.clone() };
    let s = Sheet::build(&limits, &setup, source, screen, compounds).ok_or("the setup limits do not read")?;
    if s.sliders.is_empty() {
        return Err("this car has nothing to adjust".into());
    }
    Ok(s)
}

/// Put a setup on the driven car the way the game does it: in the pits.
/// The setup is saved under evoview's folder, the car's physics are read
/// again with it on (EVOVIEW_SETUP), and the car is rebuilt and put in its
/// garage (or where it stands when the track has none).
pub fn apply_live(td: &mut crate::trackdrive::TrackDrive, pits: &mut crate::pits::Pits, bytes: &[u8], track: &str) -> Result<String, String> {
    let (mut vfs, old) = pits.car.aero_src.take().ok_or("the car's data is not open")?;
    let restore = |pits: &mut crate::pits::Pits, vfs, old| pits.car.aero_src = Some((vfs, old));
    let screen = if old.screen_name.is_empty() { "car".to_string() } else { old.screen_name.clone() };
    let path = match save(bytes, &screen, track, "evoview") {
        Ok(p) => p,
        Err(e) => {
            restore(pits, vfs, old);
            return Err(format!("could not save the setup: {e}"));
        }
    };
    crate::envc::set_var("EVOVIEW_SETUP", &path);
    let Some(p) = crate::carphys::Physics::read(&mut vfs) else {
        restore(pits, vfs, old);
        return Err("the car's physics did not read with the new setup".into());
    };
    if p.user_setup.is_empty() {
        let why = p.notes.iter().find(|n| n.contains("EVOVIEW_SETUP not used")).cloned().unwrap_or_default();
        restore(pits, vfs, old);
        return Err(format!("the setup was not taken: {why}"));
    }
    let rig = td.rig.is_some();
    let (pos, yaw) = (td.pos, td.yaw);
    let mut nt = crate::trackdrive::TrackDrive::with_model(td.ground.clone(), td.slot.clone(), Some(p.clone()), rig, true);
    nt.set_aero(crate::lapsim::aero(&mut vfs, &p));
    nt.set_aero_maps(crate::lapsim::aero_maps(&mut vfs, &p).map(std::sync::Arc::new));
    nt.place(pos, yaw);
    *td = nt;
    let mut car = crate::pits::PitCar::load(&mut vfs, &p);
    car.aero_src = Some((vfs, p));
    // the garage menu's tyre rows start from the new setup, or its Go
    // would put the old pressures back on
    for k in 0..4 {
        if car.setup_psi[k] > 0.0 {
            pits.plan.psi[k] = car.setup_psi[k];
        }
    }
    pits.plan.compound = car.fitted;
    pits.car = car;
    pits.key(crate::pits::Key::Garage, td);
    Ok(format!("setup on the car (saved as {})", path.display()))
}

/// "evoview 2026-12-01 1432" (UTC) for a saved copy.
pub fn copy_name() -> String {
    let s = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs()) as i64;
    let (days, rem) = (s.div_euclid(86400), s.rem_euclid(86400));
    // civil from days (Howard Hinnant)
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + (m <= 2) as i64;
    format!("evoview {y:04}-{m:02}-{d:02} {:02}{:02}", rem / 3600, rem % 3600 / 60)
}

/// evoview's own setups folder: %APPDATA%\evoview\setups.
pub fn own_dir() -> Option<PathBuf> {
    crate::envc::var_os("APPDATA").map(|a| PathBuf::from(a).join("evoview").join("setups"))
}

fn clean(s: &str) -> String {
    let s: String = s.chars().map(|c| if c.is_alphanumeric() || " -_.".contains(c) { c } else { '_' }).collect();
    let s = s.trim().trim_matches('.').to_string();
    if s.is_empty() { "car".into() } else { s }
}

/// Write the setup under evoview's folder; returns its path.
pub fn save(bytes: &[u8], car_screen: &str, track: &str, name: &str) -> std::io::Result<PathBuf> {
    let dir = own_dir().ok_or_else(|| std::io::Error::other("no APPDATA"))?.join(clean(car_screen)).join(clean(track));
    std::fs::create_dir_all(&dir)?;
    let p = dir.join(format!("{}.carsetup", clean(name)));
    std::fs::write(&p, bytes)?;
    Ok(p)
}

/// The setups this car can load: the game's saved ones (read only) and
/// evoview's, newest first. (path, shown name)
pub fn list(car_screen: &str) -> Vec<(PathBuf, String)> {
    let mut out: Vec<(PathBuf, String, std::time::SystemTime)> = Vec::new();
    let car = car_screen.to_lowercase();
    let mut walk = |root: PathBuf, tag: &str| {
        let Ok(cars) = std::fs::read_dir(&root) else { return };
        for c in cars.flatten() {
            if c.file_name().to_string_lossy().to_lowercase() != car {
                continue;
            }
            let mut stack = vec![c.path()];
            while let Some(d) = stack.pop() {
                let Ok(rd) = std::fs::read_dir(&d) else { continue };
                for e in rd.flatten() {
                    let p = e.path();
                    if p.is_dir() {
                        stack.push(p);
                    } else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("carsetup")) {
                        let track = p.parent().and_then(|t| t.file_name()).map(|t| t.to_string_lossy().to_string()).unwrap_or_default();
                        let stem = p.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
                        let t = e.metadata().and_then(|m| m.modified()).unwrap_or(std::time::UNIX_EPOCH);
                        out.push((p.clone(), format!("{stem}  ({track}, {tag})"), t));
                    }
                }
            }
        }
    };
    if let Some(d) = own_dir() {
        walk(d, "evoview");
    }
    if let Some(d) = crate::carphys::setups_dir() {
        walk(d, "game");
    }
    out.sort_by(|a, b| b.2.cmp(&a.2));
    out.into_iter().map(|(p, n, _)| (p, n)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lim(step: f32, min: f32, max: f32) -> Vec<u8> {
        let mut n = Node::default();
        n.set_float(1, step);
        n.set_float(2, min);
        n.set_float(3, max);
        n.f.push((4, V::Var(1)));
        n.encode()
    }

    #[test]
    fn round_trip_and_edit() {
        // limits: mechanical_balance { arbs [l, l], brakes { front_bias l } }
        let mut l = Node::default();
        {
            let mb = l.msg_mut(1, 0);
            for i in 0..2 {
                *mb.msg_mut(1, i) = Node::parse(&lim(100.0, 1000.0, 5000.0)).unwrap();
            }
            *mb.msg_mut(3, 0).msg_mut(1, 0) = Node::parse(&lim(0.2, 50.0, 80.0)).unwrap();
        }
        // setup: arbs packed [2000, 3000], bias 60.4, a name kept as is
        let mut s = Node::default();
        {
            let mb = s.msg_mut(1, 0);
            let packed: Vec<u8> = [2000f32, 3000f32].iter().flat_map(|x| x.to_le_bytes()).collect();
            mb.f.push((1, V::Msg(Node::default(), packed)));
            mb.msg_mut(3, 0).set_float(1, 60.4);
        }
        s.f.push((9, V::Msg(Node::default(), b"ks_test_preset_a_preset_b".to_vec())));
        let sheet = Sheet::build(&l.encode(), &s.encode(), "t".into(), "Car".into(), &[]).unwrap();
        let names: Vec<_> = sheet.sliders.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["arbs0", "brakesfront_bias", "arbs1"]);
        let mut sheet = sheet;
        sheet.sliders[0].nudge(3.0);
        assert_eq!(sheet.sliders[0].value, 2300.0);
        sheet.sliders[1].nudge(1.0);
        assert!((sheet.sliders[1].value - 60.6).abs() < 1e-4, "{}", sheet.sliders[1].value);
        assert_eq!(sheet.sliders[1].precision(), 1);
        let out = sheet.encode();
        let back = crate::carphys::Setup::parse(&out);
        assert_eq!(back.arbs, vec![2300.0, 3000.0]);
        assert!((back.brakes[1].unwrap() - 60.6).abs() < 1e-4);
        assert_eq!(back.final_state, "ks_test_preset_a_preset_b");
        assert_eq!(back.version, Some(1));
    }

    #[test]
    fn precision_like_the_game() {
        let mk = |step| Slider { name: String::new(), label: String::new(), group: "", section: Section::Tyres,
            lim: Limit { step, ..Default::default() }, value: 0.0, start: 0.0, offset: 0.0, names: Vec::new(),
            path: Path { msgs: &[], leaf: 1, list: None } };
        assert_eq!(mk(1.0).precision(), 0);
        assert_eq!(mk(0.1).precision(), 1);
        assert_eq!(mk(0.005).precision(), 3);
        assert_eq!(mk(500.0).precision(), 0);
        assert_eq!(mk(0.25).precision(), 1);
        assert_eq!(mk(0.0119).precision(), 2);
    }
}
