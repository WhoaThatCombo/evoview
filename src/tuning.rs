//! The car the game assembles from its final state's parts (TuningParts).
//!
//! What the game does (20261209; the 20260907 build is the same apart from
//! the empty-path checks noted below):
//!
//! 1. The CarData builder (20261209 FUN_1418bfe60 and its twin
//!    FUN_1418c04a0; 20260907 0x141770b40, "CarData not found {}") loads the
//!    `.car` the final state names (CarFinalStateData f1) and copies it.
//! 2. It collects the TuningParts (20261209 FUN_1418c33f0 / FUN_1418c39f0;
//!    20260907 FUN_1417740c0): for every part the final state fits
//!    (CarFinalStateData f30, in file order) it loads the `.compatiblepart`
//!    (CarFinalStates f1), its `.carpart` (CompatiblePartData f1), and each
//!    of that CarPartData's logic parts (f102, in order) whose f1
//!    tuning_part_path is set gives one `.tuningpart`. Only the final state's
//!    parts count: the mech preset's compatible / forced lists are what the
//!    customisation screen offers, the final state is what is fitted.
//! 3. Each TuningPart is applied in that order (20261209 FUN_1418db780,
//!    20260907 FUN_14178bfb0). A TuningPart is a protobuf oneof (its copy
//!    constructor 20260907 FUN_14227f240 switches on the case at +0x24), so
//!    it carries exactly one kind, and every kind but two only REPLACES A
//!    PATH in the CarData:
//!      2 engine        -> CarData f20 engine_path
//!      3 gearbox       -> f24 gearbox_path
//!      4 drivetrain    -> f22 drivetrain_path
//!      5 clutch        -> f26 clutch_path
//!      36 brake_system -> f27 brakes_path
//!      35 electronics  -> f77 electronics_path
//!      30 setup        -> f19 stock_setup
//!      31 setup_limits -> f16 setupLimits
//!      7 suspensions   -> SuspensionsData (f2) f20 / f21 coilover front /
//!                         rear path (front f1, rear f4 of the part)
//!      34 geometry     -> f2 f22 / f23 front / rear suspension path
//!      6 brakes        -> BrakesData (f5) f12 / f13 compound paths: ADDS one
//!      8 wing          -> AeroData (f12) f10 wings_path: replaces entry
//!                         wing_index_override (f2, default 0) when the list
//!                         is longer than that, else APPENDS the path
//!      9 aero_package  -> the whole AeroData: CopyFrom (20261209
//!                         FUN_1423c5f20 / 20260907 FUN_1421855e0 = Clear +
//!                         MergeFrom), so it also replaces wings_path and
//!                         wipes an earlier wing part's change
//!    engine_tune (1) and performance_modes_tuning (32) are not applied. A
//!    field the build does not know (the 992 GT3 Cup's electronics parts
//!    carry field 33, the build's electronics is 35) is an unknown field:
//!    the part does nothing. The 20261209 build skips an EMPTY path (each
//!    case tests the string's length first; the 20260907 build wrote it).
//! 4. The car assembler (20261209 FUN_1418cd280 / twin FUN_1418ce630;
//!    20260907 FUN_14177daa0 / FUN_14177ee50, "loadMessage in car
//!    assembler") then loads every non-empty path's file over the inline
//!    sub-message with CopyFrom (a whole replacement): general, engine
//!    (then its turbos from turbos_to_load), drivetrain, gearbox, clutch,
//!    electronics, brakes (then the disc compounds from the compound
//!    paths), the two coilovers, the two geometries (20260907 FUN_141767e80
//!    clears every oneof arm and sets the loaded one), and it CLEARS
//!    AeroData's wings (f3) and fins (f4) and refills them from wings_path,
//!    a WingData with vertical (f1) set going to the fins. The turbo, disc
//!    compound and wing lists are cleared whatever the paths say (see
//!    `game_load`).
//!
//! evoview: `assembled` does steps 2-4 on the CarData bytes as they are
//! read (Vfs::read hands every reader the assembled `.car`), for the
//! final state of the active mech + visual pair (load::final_state_bytes).
//! Step 4 is the game's whole assembler: on 71 of 77 stock cars some
//! inline copy in the shipped `.car` differs from its file (drivetrain,
//! brakes, coilovers, clutch, gearbox, geometry, two cars' wings), and the
//! game drives the files. EVOVIEW_TUNING_ASSEMBLE_ALL=0: step 4 only for
//! the sub-messages a part touched, the inline copies of the rest as
//! before. EVOVIEW_TUNING_PARTS=0: the base data alone (no assembly).

use crate::load::Vfs;
use crate::proto::{fields, text, Val};
use std::cell::Cell;

/// EVOVIEW_TUNING_PARTS=0: no tuning part, the car's base data only.
pub fn enabled() -> bool {
    crate::envc::var("EVOVIEW_TUNING_PARTS").map_or(true, |v| v.trim() != "0")
}

/// Load every path's file over its inline copy, as the game's assembler
/// does, not only those a part set (the default).
/// EVOVIEW_TUNING_ASSEMBLE_ALL=0: only the sub-messages a part touched, as
/// before (the inline copies of the rest stay, and the brake disc
/// compounds, engine turbos and wings are not rebuilt).
pub fn assemble_all() -> bool {
    crate::envc::var("EVOVIEW_TUNING_ASSEMBLE_ALL").map_or(true, |v| v.trim() != "0")
}

// ---------------------------------------------------------------- raw protobuf

#[derive(Clone, Debug, PartialEq)]
struct Field {
    num: u32,
    wt: u8,
    /// the payload: a varint's bytes, the fixed bytes, or the
    /// length-delimited content
    body: Vec<u8>,
}

/// A message as its fields in wire order, re-encodable byte for byte.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Msg(Vec<Field>);

fn read_varint(d: &[u8], i: &mut usize) -> Option<u64> {
    let mut r = 0u64;
    let mut s = 0;
    loop {
        let b = *d.get(*i)?;
        *i += 1;
        r |= ((b & 0x7f) as u64) << s;
        if b & 0x80 == 0 {
            return Some(r);
        }
        s += 7;
        if s > 63 {
            return None;
        }
    }
}

fn put_varint(out: &mut Vec<u8>, mut v: u64) {
    while v >= 0x80 {
        out.push((v as u8) | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

impl Msg {
    pub(crate) fn parse(d: &[u8]) -> Msg {
        let mut out = Vec::new();
        let mut i = 0;
        while i < d.len() {
            let Some(tag) = read_varint(d, &mut i) else { break };
            let (num, wt) = ((tag >> 3) as u32, (tag & 7) as u8);
            let start = i;
            let (a, b) = match wt {
                0 => {
                    if read_varint(d, &mut i).is_none() {
                        break;
                    }
                    (start, i)
                }
                1 => (i, i + 8),
                5 => (i, i + 4),
                2 => {
                    let Some(n) = read_varint(d, &mut i) else { break };
                    let Some(e) = i.checked_add(n as usize) else { break };
                    (i, e)
                }
                _ => break,
            };
            if b > d.len() {
                break;
            }
            out.push(Field { num, wt, body: d[a..b].to_vec() });
            i = b;
        }
        Msg(out)
    }

    pub(crate) fn encode(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for f in &self.0 {
            put_varint(&mut out, ((f.num as u64) << 3) | f.wt as u64);
            if f.wt == 2 {
                put_varint(&mut out, f.body.len() as u64);
            }
            out.extend_from_slice(&f.body);
        }
        out
    }

    /// A singular sub-message: every occurrence merged (protobuf merges a
    /// repeated occurrence, which is the concatenation of the payloads).
    fn sub(&self, num: u32) -> Option<Vec<u8>> {
        let mut hit = false;
        let mut out = Vec::new();
        for f in self.0.iter().filter(|f| f.num == num && f.wt == 2) {
            hit = true;
            out.extend_from_slice(&f.body);
        }
        hit.then_some(out)
    }

    /// A singular string: the last occurrence wins.
    fn string(&self, num: u32) -> Option<String> {
        self.0.iter().rev().find(|f| f.num == num && f.wt == 2).map(|f| String::from_utf8_lossy(&f.body).into_owned())
    }

    fn strings(&self, num: u32) -> Vec<String> {
        self.0.iter().filter(|f| f.num == num && f.wt == 2).map(|f| String::from_utf8_lossy(&f.body).into_owned()).collect()
    }

    fn subs(&self, num: u32) -> Vec<Vec<u8>> {
        self.0.iter().filter(|f| f.num == num && f.wt == 2).map(|f| f.body.clone()).collect()
    }

    fn varint(&self, num: u32) -> Option<u64> {
        self.0.iter().rev().find(|f| f.num == num && f.wt == 0).and_then(|f| read_varint(&f.body, &mut 0))
    }

    /// Set a length-delimited field (a string or a whole sub-message): the
    /// first occurrence takes the new payload, any others go.
    fn set(&mut self, num: u32, body: Vec<u8>) {
        self.set_repeated(num, vec![body]);
    }

    /// Replace every occurrence of a repeated length-delimited field by
    /// `items`, at the first one's place (at the end when there was none).
    fn set_repeated(&mut self, num: u32, items: Vec<Vec<u8>>) {
        let at = self.0.iter().position(|f| f.num == num);
        self.0.retain(|f| f.num != num);
        let at = at.unwrap_or(self.0.len());
        for (k, body) in items.into_iter().enumerate() {
            self.0.insert(at + k, Field { num, wt: 2, body });
        }
    }

    fn has(&self, num: u32) -> bool {
        self.0.iter().any(|f| f.num == num)
    }
}

fn base_name(p: &str) -> String {
    crate::load::base_name_lower(p)
}

// ------------------------------------------------------------------ the parts

/// One TuningPart as the game applies it: its kind (the oneof case) and
/// that kind's payload.
#[derive(Clone, Debug)]
pub(crate) struct Part {
    /// the `.compatiblepart` that fits it, the `.tuningpart` (base names)
    pub part: String,
    pub file: String,
    pub kind: u32,
    pub body: Vec<u8>,
}

/// TuningPart fields the build knows (CarTuning.proto, 20261209), by
/// number; the oneof keeps the last one parsed.
const KINDS: [(u32, &str); 15] = [
    (1, "engine_tune"), (2, "engine"), (3, "gearbox"), (4, "drivetrain"), (5, "clutch"), (6, "brakes"),
    (36, "brake_system"), (35, "electronics"), (7, "suspensions"), (34, "geometry"), (8, "wing"),
    (9, "aero_package"), (30, "setup"), (31, "setup_limits"), (32, "performance_modes_tuning"),
];

pub(crate) fn kind_name(k: u32) -> &'static str {
    KINDS.iter().find(|(n, _)| *n == k).map_or("?", |(_, s)| s)
}

/// Step 2: the TuningParts a final state fits, in the order the game
/// applies them. `skipped` collects what could not be resolved.
pub(crate) fn parts_of(vfs: &mut Vfs, fs: &[u8], skipped: &mut Vec<String>) -> Vec<Part> {
    let mut out = Vec::new();
    for entry in Msg::parse(fs).subs(30) {
        let Some(cp) = Msg::parse(&entry).string(1).filter(|s| !s.is_empty()) else { continue };
        let Some(ck) = vfs.find(&cp, None) else {
            skipped.push(format!("{}: no such compatible part", base_name(&cp)));
            continue;
        };
        let cd = vfs.read(&ck);
        let Some(pp) = Msg::parse(&cd).string(1).filter(|s| !s.is_empty()) else { continue };
        let Some(pk) = vfs.find(&pp, None) else {
            skipped.push(format!("{}: no such car part {}", base_name(&cp), base_name(&pp)));
            continue;
        };
        let pd = vfs.read(&pk);
        for lp in Msg::parse(&pd).subs(102) {
            let Some(tp) = Msg::parse(&lp).string(1).filter(|s| !s.is_empty()) else { continue };
            let Some(tk) = vfs.find(&tp, None) else {
                skipped.push(format!("{}: no such tuning part {}", base_name(&cp), base_name(&tp)));
                continue;
            };
            let td = Msg::parse(&vfs.read(&tk));
            let known = td.0.iter().rev().find(|f| f.wt == 2 && KINDS.iter().any(|(n, _)| *n == f.num));
            match known {
                Some(f) => out.push(Part { part: base_name(&cp), file: base_name(&tp), kind: f.num, body: f.body.clone() }),
                None => {
                    let unknown: Vec<u32> = td.0.iter().filter(|f| f.num != 201).map(|f| f.num).collect();
                    skipped.push(format!("{}: {} carries no field the game knows ({unknown:?}): no effect", base_name(&cp), base_name(&tp)));
                }
            }
        }
    }
    out
}

// --------------------------------------------------------------- the assembly

/// What the assembler loads over its inline copy (step 4).
#[derive(Default, Clone, Copy)]
struct Touched {
    engine: bool,
    gearbox: bool,
    drivetrain: bool,
    clutch: bool,
    brakes: bool,
    electronics: bool,
    coil: [bool; 2],
    geo: [bool; 2],
    wings: bool,
}

/// Steps 3 + 4 on a CarData: the assembled bytes and one line per change.
pub(crate) fn apply(vfs: &mut Vfs, cardata: &[u8], parts: &[Part], all: bool) -> (Vec<u8>, Vec<String>) {
    let (mut cd, t, mut log) = edit_paths(cardata, parts);
    load_files(vfs, &mut cd, t, all, &mut log);
    (cd.encode(), log)
}

/// Step 3 alone: the CarData with the parts' path edits, nothing loaded.
#[cfg(test)]
pub(crate) fn path_edits(_vfs: &mut Vfs, cardata: &[u8], parts: &[Part]) -> Vec<u8> {
    edit_paths(cardata, parts).0.encode()
}

/// Step 3: the parts applied in order (paths replaced, the brake compound
/// paths added, the wing list edited, an aero package copied in), and what
/// they touched.
fn edit_paths(cardata: &[u8], parts: &[Part]) -> (Msg, Touched, Vec<String>) {
    let mut cd = Msg::parse(cardata);
    let mut log = Vec::new();
    let mut t = Touched::default();
    for p in parts {
        let pm = Msg::parse(&p.body);
        let path = |m: &Msg, n: u32| m.string(n).filter(|s| !s.is_empty());
        let mut did = String::new();
        match p.kind {
            2 | 3 | 4 | 5 | 36 | 35 | 30 | 31 => {
                let Some(s) = path(&pm, 1) else { continue };
                let mut path_only = false;
                let (field, what) = match p.kind {
                    2 => (20, &mut t.engine),
                    3 => (24, &mut t.gearbox),
                    4 => (22, &mut t.drivetrain),
                    5 => (26, &mut t.clutch),
                    36 => (27, &mut t.brakes),
                    35 => (77, &mut t.electronics),
                    30 => (19, &mut path_only),
                    _ => (16, &mut path_only),
                };
                *what = true;
                did = format!("{} -> {}", base_name(&cd.string(field).unwrap_or_default()), base_name(&s));
                cd.set(field, s.into_bytes());
            }
            7 | 34 => {
                let mut sus = Msg::parse(&cd.sub(2).unwrap_or_default());
                let (src, dst, flags) = if p.kind == 7 { ([1, 4], [20, 21], &mut t.coil) } else { ([1, 2], [22, 23], &mut t.geo) };
                for ax in 0..2 {
                    if let Some(s) = path(&pm, src[ax]) {
                        did += &format!("{}{} -> {}", if ax == 0 { "front " } else { " rear " }, base_name(&sus.string(dst[ax]).unwrap_or_default()), base_name(&s));
                        sus.set(dst[ax], s.into_bytes());
                        flags[ax] = true;
                    }
                }
                cd.set(2, sus.encode());
            }
            6 => {
                let mut br = Msg::parse(&cd.sub(5).unwrap_or_default());
                for (src, dst) in [(1, 12), (2, 13)] {
                    if let Some(s) = path(&pm, src) {
                        let mut list = br.subs(dst);
                        did += &format!("+{} ", base_name(&s));
                        list.push(s.into_bytes());
                        br.set_repeated(dst, list);
                    }
                }
                cd.set(5, br.encode());
            }
            8 => {
                let Some(s) = path(&pm, 1) else { continue };
                let ix = pm.varint(2).unwrap_or(0) as i32 as i64;
                let mut aero = Msg::parse(&cd.sub(12).unwrap_or_default());
                let mut list = aero.subs(10);
                if ix >= 0 && (ix as usize) < list.len() {
                    did = format!("wings_path[{ix}] {} -> {}", base_name(&String::from_utf8_lossy(&list[ix as usize])), base_name(&s));
                    list[ix as usize] = s.into_bytes();
                } else {
                    did = format!("wings_path[{ix}] past the end ({}): appended {}", list.len(), base_name(&s));
                    list.push(s.into_bytes());
                }
                aero.set_repeated(10, list);
                cd.set(12, aero.encode());
                t.wings = true;
            }
            9 => {
                let data = pm.sub(1).unwrap_or_default();
                let wp: Vec<String> = Msg::parse(&data).strings(10).iter().map(|s| base_name(s)).collect();
                did = format!("AeroData replaced ({} B, wings_path {wp:?})", data.len());
                cd.set(12, data);
                t.wings = true;
            }
            _ => {
                log.push(format!("{} {}: {} not applied by the game", p.part, p.file, kind_name(p.kind)));
                continue;
            }
        }
        log.push(format!("{} {}: {} {did}", p.part, p.file, kind_name(p.kind)));
    }
    (cd, t, log)
}

/// Step 4 for the touched sub-messages: the path's file over the inline
/// copy (CopyFrom), the wings and fins rebuilt from wings_path. `all`: the
/// game's whole assembler (every path, see `game_load`).
fn load_files(vfs: &mut Vfs, cd: &mut Msg, t: Touched, all: bool, log: &mut Vec<String>) {
    if all {
        return game_load(vfs, cd, log);
    }
    for (on, path_field, inline) in [
        (t.engine, 20, 4), (t.drivetrain, 22, 3), (t.gearbox, 24, 23), (t.clutch, 26, 25),
        (t.electronics, 77, 7), (t.brakes, 27, 5),
    ] {
        if on {
            if let Some(b) = load_path(vfs, cd, path_field, log) {
                cd.set(inline, b);
            }
        }
    }
    if t.coil.iter().chain(t.geo.iter()).any(|x| *x) {
        let mut sus = Msg::parse(&cd.sub(2).unwrap_or_default());
        for ax in 0..2 {
            if t.coil[ax] {
                if let Some(b) = load_path(vfs, &sus, 20 + ax as u32, log) {
                    sus.set(8 + ax as u32, b);
                }
            }
            if t.geo[ax] {
                if let Some(b) = load_path(vfs, &sus, 22 + ax as u32, log) {
                    sus.set(40 + ax as u32, b);
                }
            }
        }
        cd.set(2, sus.encode());
    }
    if t.wings && cd.has(12) {
        rebuild_wings(vfs, cd, log);
    }
}

/// The file a path field names (None: the path is empty, or no such file -
/// the game's loader would retry forever, evoview keeps the inline copy).
fn load_path(vfs: &mut Vfs, m: &Msg, path_field: u32, log: &mut Vec<String>) -> Option<Vec<u8>> {
    let p = m.string(path_field).filter(|s| !s.is_empty())?;
    match vfs.find(&p, None) {
        Some(k) => Some(vfs.read(&k)),
        None => {
            log.push(format!("{}: file missing, the inline copy stays", base_name(&p)));
            None
        }
    }
}

/// Every file a repeated path field lists, in order (a missing one is
/// skipped and logged).
fn load_list(vfs: &mut Vfs, m: &Msg, path_field: u32, what: &str, log: &mut Vec<String>) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    for p in m.strings(path_field) {
        match vfs.find(&p, None) {
            Some(k) => out.push(vfs.read(&k)),
            None => log.push(format!("{}: {what} file missing, skipped", base_name(&p))),
        }
    }
    out
}

/// AeroData's wings (f3) and fins (f4) cleared and refilled from wings_path
/// (f10): a WingData with vertical (f1) set is a fin.
fn rebuild_wings(vfs: &mut Vfs, cd: &mut Msg, log: &mut Vec<String>) {
    let mut aero = Msg::parse(&cd.sub(12).unwrap_or_default());
    let (mut wings, mut fins) = (Vec::new(), Vec::new());
    for w in load_list(vfs, &aero, 10, "wing", log) {
        if Msg::parse(&w).varint(1).unwrap_or(0) != 0 {
            fins.push(w);
        } else {
            wings.push(w);
        }
    }
    log.push(format!("aero: {} wings + {} fins from wings_path", wings.len(), fins.len()));
    aero.set_repeated(3, wings);
    aero.set_repeated(4, fins);
    cd.set(12, aero.encode());
}

/// The game's car assembler in full (20261209 FUN_1418cd280 and its twin
/// FUN_1418ce630, which only differs in the loader it calls; 20260907
/// FUN_14177daa0 / FUN_14177ee50), in its order. Each step whose path
/// string is non-empty loads that file (FUN_1418527e0 and siblings: they
/// retry until the file loads, "Warning loadMessage in car assembler had
/// to loop", so an empty path is the only way to keep the inline copy) and
/// CopyFrom's it over the inline sub-message:
///   general_path f201 -> general f1 (no stock car sets it)
///   engine_path f20 -> engine f4; then EngineData.turbos (f24) is CLEARED
///     whatever the path said (RepeatedPtrField clear FUN_14182f920 /
///     20260907 FUN_1416e0380) and refilled from turbos_to_load (f29)
///   drivetrain_path f22 -> f3, gearbox_path f24 -> f23, clutch_path f26 ->
///     f25
///   AeroData (f12): wings (f3) and fins (f4) CLEARED and rebuilt from
///     wings_path (f10) - also unconditional
///   electronics_path f77 -> f7
///   brakes_path f27 -> f5; then the disc compounds front (f6) / rear (f7)
///     are CLEARED (FUN_14182f8a0 / 20260907 FUN_1416e0300) and refilled
///     only from the compound paths (f12 / f13): a car whose brake system
///     file carries disc records but no compound path ends with none, and
///     the brake system keeps its constructor's default record (the setter
///     20260907 FUN_1422d3150 / FUN_1422d32c0 ignores an index past the
///     list)
///   SuspensionsData (f2): coilover_front_path f20 -> f8, rear f21 -> f9
///     (CopyFrom FUN_1423c65a0), front_suspension_path f22 -> f40, rear f23
///     -> f41 (FUN_1418b7870 clears every geometry arm, then MergeFrom).
/// The CarData field <-> member map: the C++ layout puts the string and
/// message members in field-number order (CarData+0x80 engine_path ..
/// +0xa8 brakes_path, +0xd0 general_path; +0xe0 general .. +0x148 clutch),
/// and each target's clears match its message's repeated fields (EngineData
/// +0x28 turbos / +0x70 turbos_to_load, BrakesData +0x10 / +0x28 compounds
/// / +0x40 / +0x58 compound paths, AeroData +0x10 wings / +0x28 fins /
/// +0x58 wings_path).
fn game_load(vfs: &mut Vfs, cd: &mut Msg, log: &mut Vec<String>) {
    let mut n = 0;
    for (path_field, inline) in [(201, 1), (20, 4), (22, 3), (24, 23), (26, 25)] {
        if let Some(b) = load_path(vfs, cd, path_field, log) {
            cd.set(inline, b);
            n += 1;
        }
    }
    if cd.has(4) {
        let mut eng = Msg::parse(&cd.sub(4).unwrap_or_default());
        let turbos = load_list(vfs, &eng, 29, "turbo", log);
        if !turbos.is_empty() || eng.has(24) {
            log.push(format!("engine: {} turbos from turbos_to_load (inline {} dropped)", turbos.len(), eng.subs(24).len()));
        }
        eng.set_repeated(24, turbos);
        cd.set(4, eng.encode());
    }
    if cd.has(12) {
        rebuild_wings(vfs, cd, log);
    }
    if let Some(b) = load_path(vfs, cd, 77, log) {
        cd.set(7, b);
        n += 1;
    }
    if let Some(b) = load_path(vfs, cd, 27, log) {
        cd.set(5, b);
        n += 1;
    }
    if cd.has(5) {
        let mut br = Msg::parse(&cd.sub(5).unwrap_or_default());
        let had = (br.subs(6).len(), br.subs(7).len());
        let front = load_list(vfs, &br, 12, "brake compound", log);
        let rear = load_list(vfs, &br, 13, "brake compound", log);
        if had != (0, 0) || !front.is_empty() || !rear.is_empty() {
            log.push(format!("brakes: disc compounds {}/{} from the compound paths (the brake data's own {}/{} dropped)", front.len(), rear.len(), had.0, had.1));
        }
        br.set_repeated(6, front);
        br.set_repeated(7, rear);
        cd.set(5, br.encode());
    }
    if cd.has(2) {
        let mut sus = Msg::parse(&cd.sub(2).unwrap_or_default());
        for (path_field, inline) in [(20, 8), (21, 9), (22, 40), (23, 41)] {
            if let Some(b) = load_path(vfs, &sus, path_field, log) {
                sus.set(inline, b);
                n += 1;
            }
        }
        cd.set(2, sus.encode());
    }
    log.push(format!("assembler: {n} sub-messages loaded from their files"));
}

thread_local! {
    static BUSY: Cell<bool> = const { Cell::new(false) };
}

/// The `.car` at `key` as the game assembles it for the active final state
/// (or `raw` itself: switched off, no final state, the final state names
/// another `.car`, or no part with EVOVIEW_TUNING_ASSEMBLE_ALL=0).
pub(crate) fn assembled(vfs: &mut Vfs, key: &str, raw: Vec<u8>) -> Vec<u8> {
    if raw.is_empty() || !enabled() || BUSY.with(|b| b.get()) {
        return raw;
    }
    BUSY.with(|b| b.set(true));
    let out = assemble_key(vfs, key, &raw).map(|(b, _)| b);
    BUSY.with(|b| b.set(false));
    out.unwrap_or(raw)
}

fn assemble_key(vfs: &mut Vfs, key: &str, raw: &[u8]) -> Option<(Vec<u8>, Vec<String>)> {
    let fs = crate::load::final_state_bytes(vfs)?;
    let named = Msg::parse(&fs).string(1).filter(|s| !s.is_empty())?;
    if vfs.find(&named, None).as_deref() != Some(key) {
        return None;
    }
    Some(assemble_with(vfs, &fs, raw))
}

/// Steps 2-4 for one final state over a CarData.
pub(crate) fn assemble_with(vfs: &mut Vfs, fs: &[u8], cardata: &[u8]) -> (Vec<u8>, Vec<String>) {
    let mut log = Vec::new();
    let parts = parts_of(vfs, fs, &mut log);
    let all = assemble_all();
    if parts.is_empty() && !all {
        return (cardata.to_vec(), log);
    }
    let (out, more) = apply(vfs, cardata, &parts, all);
    log.extend(more);
    (out, log)
}

/// What the active final state's parts do to the car (for Physics notes).
pub(crate) fn summary(vfs: &mut Vfs, key: &str) -> Vec<String> {
    if !enabled() {
        return vec!["tuning parts off (EVOVIEW_TUNING_PARTS=0): base data".into()];
    }
    let raw = vfs.read_raw(key);
    BUSY.with(|b| b.set(true));
    let out = assemble_key(vfs, key, &raw).map(|(_, log)| log).unwrap_or_default();
    BUSY.with(|b| b.set(false));
    out.into_iter().map(|l| format!("tuning: {l}")).collect()
}

/// For readers outside this module: a field walk over the assembled bytes.
#[allow(dead_code)]
pub(crate) fn walk(d: &[u8], path: &[u32]) -> Vec<(usize, usize)> {
    let mut ranges = vec![(0usize, d.len())];
    for &want in path {
        let mut next = Vec::new();
        for (a, b) in ranges {
            fields(d, a, b, |f, v| {
                if let (true, Val::Bytes(x, y)) = (f == want, v) {
                    next.push((x, y));
                }
            });
        }
        ranges = next;
    }
    ranges
}

#[allow(dead_code)]
pub(crate) fn walk_text(d: &[u8], path: &[u32]) -> Vec<String> {
    walk(d, path).into_iter().map(|r| text(d, r)).collect()
}

#[cfg(test)]
#[path = "tuningxc.rs"]
mod tuningxc;
