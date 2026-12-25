//! Numeric cross-check of the tuning-part assembly (tuning.rs) against a
//! transcription of the game's (20261209 FUN_1418db780 apply, FUN_1418cd280
//! load) done separately in Python over content.kspkg
//! (L:/evoview_work/q/agents/tuning/expect.py -> tuningxc_expect.rs): for
//! every stock car and every one of its `.carfinalstate`s, the assembled
//! CarData's changed fields (paths, the loaded gearbox / drivetrain / diff /
//! clutch / coilover / geometry / brake values, the aero's wings_path,
//! wings, fins and downforce gains) against the expected values, and every
//! final state without parts must leave the CarData byte-identical.
//!
//! Then the three cars whose DEFAULT final state fits parts (MX-5 NA,
//! Dallara Stradale, AE86) are read through Physics::read as a driven car
//! is, to check the physics take the parts in.
//!
//! `cargo test --release tuningxc -- --ignored --nocapture` (EVOVIEW_PKG
//! overrides the package path, EVOVIEW_XCHECK_CARS=a,b limits the cars;
//! EVOVIEW_MECH / EVOVIEW_VISUAL / EVOVIEW_TUNING_* must be unset).

use super::*;
use crate::proto::{fields, text, Val};

#[path = "tuningxc_expect.rs"]
mod expect;

/// A field walk over the assembled bytes.
fn walk(d: &[u8], path: &[u32]) -> Vec<(usize, usize)> {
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

fn leaf_vals(d: &[u8], path: &[u32]) -> Vec<Val> {
    let (pre, last) = path.split_at(path.len() - 1);
    let mut out = Vec::new();
    for (a, b) in walk(d, pre) {
        fields(d, a, b, |f, v| {
            if f == last[0] {
                out.push(v);
            }
        });
    }
    out
}

fn f32s(d: &[u8], path: &[u32]) -> Vec<f32> {
    leaf_vals(d, path).into_iter().filter_map(|v| match v { Val::F32(x) => Some(x), _ => None }).collect()
}

fn strs(d: &[u8], path: &[u32]) -> Vec<String> {
    leaf_vals(d, path).into_iter().filter_map(|v| v.range().map(|r| base_name(&text(d, r)))).collect()
}

fn close(a: f32, b: f32) -> bool {
    (a - b).abs() <= 1e-5 * a.abs().max(b.abs()).max(1.0)
}

/// One expected value against the assembled bytes; Err(description).
fn check(d: &[u8], kind: char, path: &[u32], want: &str) -> Result<(), String> {
    let got = match kind {
        's' => strs(d, path).last().cloned().unwrap_or_default(),
        'l' => strs(d, path).join(","),
        'n' => leaf_vals(d, path).len().to_string(),
        'v' => leaf_vals(d, path).into_iter().filter_map(|v| match v { Val::Varint(x) => Some(x), _ => None }).last().map(|x| x.to_string()).unwrap_or_default(),
        'k' => {
            let mut ks: Vec<u32> = Vec::new();
            for (a, b) in walk(d, path) {
                fields(d, a, b, |f, _| if !ks.contains(&f) { ks.push(f) });
            }
            ks.sort();
            ks.iter().map(|k| k.to_string()).collect::<Vec<_>>().join(",")
        }
        'f' => {
            let g = f32s(d, path).last().copied();
            let w: f32 = want.parse().map_err(|_| format!("bad expected {want}"))?;
            return match g {
                Some(g) if close(g, w) => Ok(()),
                _ => Err(format!("{path:?} f32 {g:?} want {w}")),
            };
        }
        'F' => {
            let g = f32s(d, path);
            let w: Vec<f32> = want.split(',').filter(|s| !s.is_empty()).filter_map(|s| s.parse().ok()).collect();
            return if g.len() == w.len() && g.iter().zip(&w).all(|(a, b)| close(*a, *b)) { Ok(()) } else { Err(format!("{path:?} f32 list {g:?} want {w:?}")) };
        }
        _ => return Err(format!("unknown check kind {kind}")),
    };
    if got == want { Ok(()) } else { Err(format!("{path:?} {kind} {got:?} want {want:?}")) }
}

#[test]
#[ignore]
fn tuningxc_fleet() {
    for v in ["EVOVIEW_MECH", "EVOVIEW_VISUAL", "EVOVIEW_TUNING_PARTS", "EVOVIEW_TUNING_ASSEMBLE_ALL"] {
        assert!(crate::envc::var(v).map_or(true, |s| s.trim().is_empty()), "unset {v} for this test");
    }
    let pkg = crate::envc::var("EVOVIEW_PKG").map(std::path::PathBuf::from)
        .unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into());
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars: Vec<&str> = expect::EXPECT.iter().map(|e| e.0).collect();
    cars.dedup();
    cars.retain(|c| only.is_empty() || only.iter().any(|o| o == c));
    let (mut states, mut with_parts, mut checks, mut bad) = (0, 0, 0, Vec::new());
    for car in &cars {
        let mut vfs = crate::load::package_vfs(&pkg, car, None).expect("content.kspkg (set EVOVIEW_PKG)");
        let key = crate::carphys::Physics::car_data_key(&mut vfs).expect("CarData");
        let raw = vfs.read_raw(&key);
        let mut fs_keys = vfs.list("presets", "carfinalstate");
        fs_keys.sort_by_key(|k| base_name(k));
        let rows: Vec<_> = expect::EXPECT.iter().filter(|e| e.0 == *car).collect();
        for fk in fs_keys {
            let stem = base_name(&fk).trim_end_matches(".carfinalstate").to_string();
            let want: Vec<_> = rows.iter().filter(|e| e.1 == stem).collect();
            if want.is_empty() {
                bad.push(format!("{car} {stem}: not in the transcription"));
                continue;
            }
            states += 1;
            let fs = vfs.read(&fk);
            let (out, log) = assemble_with(&mut vfs, &fs, &raw);
            if want.len() == 1 && want[0].2 == '=' {
                // no part (or the final state names another .car): with the
                // parts-only assembly (EVOVIEW_TUNING_ASSEMBLE_ALL=0) the
                // CarData is untouched; the game's whole assembler (the
                // default) loads every path's file, checked by assemblexc
                let named = Msg::parse(&fs).string(1).and_then(|s| vfs.find(&s, None));
                let mut skipped = Vec::new();
                let parts = parts_of(&mut vfs, &fs, &mut skipped);
                let (old, _) = apply(&mut vfs, &raw, &parts, false);
                if named.as_deref() == Some(key.as_str()) && old != raw {
                    bad.push(format!("{car} {stem}: no part, yet the CarData changed ({log:?})"));
                }
                continue;
            }
            with_parts += 1;
            println!("TUNINGXC {car} {stem}:");
            for l in &log {
                println!("TUNINGXC     {l}");
            }
            for (_, _, kind, path, val) in want.iter().map(|e| **e) {
                checks += 1;
                if let Err(e) = check(&out, *kind, path, val) {
                    bad.push(format!("{car} {stem}: {e}"));
                }
            }
        }
    }
    // the driven car: Physics::read takes the default final state's parts
    let mut phys_checks = 0;
    for (car, what) in [
        ("ks_mazda_mx5_na", "engine ks_mazda_mx5_na16.carengine, LSD 0.30 / 0.10"),
        ("ks_toyota_ae86_sprinter_trueno", "clutch 180 Nm from its own .clutch file"),
        ("ks_dallara_stradale_coupe", "aero package: 2 wings (diffuser, louvre)"),
    ] {
        if !(only.is_empty() || only.iter().any(|o| o == car)) {
            continue;
        }
        let mut vfs = crate::load::package_vfs(&pkg, car, None).expect("package");
        let p = crate::carphys::Physics::read(&mut vfs).expect("physics");
        let notes: Vec<&String> = p.notes.iter().filter(|n| n.starts_with("tuning")).collect();
        println!("TUNINGXC physics {car} ({what}): {notes:?}");
        let ok = match car {
            "ks_mazda_mx5_na" => p.engine_source.ends_with("ks_mazda_mx5_na16.carengine")
                && notes.iter().any(|n| n.contains("ks_mazda_mx5_na_lsd.drivetrain")),
            "ks_toyota_ae86_sprinter_trueno" => close(p.clutch.max_torque, 180.0),
            _ => {
                let cd = vfs.read(&p.source);
                strs(&cd, &[12, 3, 2]).join(",") == "diffuser,front louvre"
            }
        };
        phys_checks += 1;
        if !ok {
            bad.push(format!("physics {car}: expected {what}; engine {} clutch {} Nm", p.engine_source, p.clutch.max_torque));
        }
    }
    println!("TUNINGXC {} cars, {states} final states, {with_parts} with parts, {checks} field checks, {phys_checks} physics checks, {} differ", cars.len(), bad.len());
    for b in &bad {
        println!("TUNINGXC DIFF {b}");
    }
    assert!(states > 0 && bad.is_empty(), "{} differ", bad.len());
}

/// The raw protobuf editor round-trips a message byte for byte.
#[test]
fn tuning_msg_roundtrip() {
    let mut d = Vec::new();
    // f1 varint 150, f2 "ab", f3 fixed32, f2 "cd", f4 fixed64
    d.extend_from_slice(&[0x08, 0x96, 0x01, 0x12, 2, b'a', b'b', 0x1d, 1, 2, 3, 4, 0x12, 2, b'c', b'd', 0x21, 1, 2, 3, 4, 5, 6, 7, 8]);
    let m = Msg::parse(&d);
    assert_eq!(m.encode(), d);
    assert_eq!(m.string(2).as_deref(), Some("cd"));
    assert_eq!(m.sub(2).as_deref(), Some(&b"abcd"[..]));
    let mut m2 = m.clone();
    m2.set(2, b"x".to_vec());
    assert_eq!(m2.strings(2), vec!["x".to_string()]);
    // the replacement sits where the first occurrence was
    assert_eq!(m2.0[1].num, 2);
    m2.set_repeated(9, vec![b"p".to_vec(), b"q".to_vec()]);
    assert_eq!(m2.strings(9), vec!["p".to_string(), "q".to_string()]);
}

// ------------------------------------------------- the game's whole assembler

/// One field as (number, payload) with a bit-exact payload, read by the
/// proto.rs walker (not the Msg editor the assembly uses).
fn items(d: &[u8]) -> Vec<(u32, Vec<u8>)> {
    let mut out = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        let p = match v {
            Val::Varint(x) => x.to_le_bytes().to_vec(),
            Val::F32(x) => x.to_bits().to_le_bytes().to_vec(),
            Val::F64(x) => x.to_bits().to_le_bytes().to_vec(),
            Val::Bytes(a, b) => d[a..b].to_vec(),
        };
        out.push((f, p));
    });
    out
}

fn without(d: &[u8], drop: &[u32]) -> Vec<(u32, Vec<u8>)> {
    items(d).into_iter().filter(|(f, _)| !drop.contains(f)).collect()
}

fn list(d: &[u8], f: u32) -> Vec<Vec<u8>> {
    items(d).into_iter().filter(|(g, _)| *g == f).map(|(_, p)| p).collect()
}

fn one(d: &[u8], f: u32) -> Option<Vec<u8>> {
    let l = list(d, f);
    (!l.is_empty()).then(|| l.concat())
}

fn path_of(d: &[u8], f: u32) -> Option<String> {
    list(d, f).last().map(|p| String::from_utf8_lossy(p).into_owned()).filter(|s| !s.is_empty())
}

fn file(vfs: &mut Vfs, p: &str) -> Vec<u8> {
    let k = vfs.find(p, None).unwrap_or_else(|| panic!("{p}: no such file"));
    vfs.read(&k)
}

/// The assembled CarData `out` (from `pre`, the CarData after the parts'
/// path edits) against what the game's assembler (20261209 FUN_1418cd280)
/// makes of it, checked field by field: every non-empty path's sub-message
/// is its file (the engine's turbos the turbos_to_load files, the brakes'
/// disc compounds the compound files, the wings / fins the wings_path files,
/// split by WingData f1 vertical), and everything else is `pre` unchanged.
fn assemble_check(vfs: &mut Vfs, pre: &[u8], out: &[u8], loaded: &mut usize) -> Vec<String> {
    let mut bad = Vec::new();
    let eq = |what: &str, got: Vec<(u32, Vec<u8>)>, want: Vec<(u32, Vec<u8>)>, bad: &mut Vec<String>| {
        if got != want {
            bad.push(format!("{what}: {} fields, want {}", got.len(), want.len()));
        }
    };
    // top level: (path, inline, the inline's fields rebuilt from lists)
    for (pf, inl, rebuilt) in [(201u32, 1u32, &[][..]), (20, 4, &[24][..]), (22, 3, &[]), (24, 23, &[]), (26, 25, &[]), (77, 7, &[]), (27, 5, &[6, 7])] {
        let want = match path_of(pre, pf) {
            Some(p) => {
                *loaded += 1;
                file(vfs, &p)
            }
            None => one(pre, inl).unwrap_or_default(),
        };
        let got = one(out, inl).unwrap_or_default();
        eq(&format!("CarData f{inl} (path f{pf})"), without(&got, rebuilt), without(&want, rebuilt), &mut bad);
    }
    if let Some(eng) = one(out, 4) {
        let want: Vec<Vec<u8>> = list(&eng, 29).iter().map(|p| file(vfs, &String::from_utf8_lossy(p))).collect();
        if list(&eng, 24) != want {
            bad.push(format!("engine turbos: {} records, want the {} turbos_to_load files", list(&eng, 24).len(), want.len()));
        }
    }
    if let Some(br) = one(out, 5) {
        for (c, pth) in [(6, 12), (7, 13)] {
            let want: Vec<Vec<u8>> = list(&br, pth).iter().map(|p| file(vfs, &String::from_utf8_lossy(p))).collect();
            if list(&br, c) != want {
                bad.push(format!("brakes f{c}: {} disc compounds, want the {} compound files", list(&br, c).len(), want.len()));
            }
        }
    }
    // suspensions: coilovers and geometries
    let (sp, so) = (one(pre, 2).unwrap_or_default(), one(out, 2).unwrap_or_default());
    for (pf, inl) in [(20u32, 8u32), (21, 9), (22, 40), (23, 41)] {
        let want = match path_of(&sp, pf) {
            Some(p) => {
                *loaded += 1;
                file(vfs, &p)
            }
            None => one(&sp, inl).unwrap_or_default(),
        };
        eq(&format!("SuspensionsData f{inl} (path f{pf})"), items(&one(&so, inl).unwrap_or_default()), items(&want), &mut bad);
    }
    eq("SuspensionsData (the rest)", without(&so, &[8, 9, 40, 41]), without(&sp, &[8, 9, 40, 41]), &mut bad);
    // aero: wings / fins from wings_path
    if let (Some(ap), Some(ao)) = (one(pre, 12), one(out, 12)) {
        let (mut w, mut f) = (Vec::new(), Vec::new());
        for p in list(&ap, 10) {
            let d = file(vfs, &String::from_utf8_lossy(&p));
            let vertical = items(&d).iter().any(|(n, v)| *n == 1 && v.iter().any(|b| *b != 0));
            if vertical { f.push(d) } else { w.push(d) }
        }
        if list(&ao, 3) != w || list(&ao, 4) != f {
            bad.push(format!("aero: {} wings + {} fins, want {} + {} from wings_path", list(&ao, 3).len(), list(&ao, 4).len(), w.len(), f.len()));
        }
        eq("AeroData (the rest)", without(&ao, &[3, 4]), without(&ap, &[3, 4]), &mut bad);
    }
    // nothing else moves
    eq("CarData (the rest)", without(out, &[1, 2, 3, 4, 5, 7, 12, 23, 25]), without(pre, &[1, 2, 3, 4, 5, 7, 12, 23, 25]), &mut bad);
    bad
}

/// `cargo test --release assemblexc -- --ignored --nocapture`: every car,
/// every final state, the assembled CarData equals the game's assembler
/// output (assemble_check); the default final state's driven Physics takes
/// the files (clutch torque, gearbox ratios, brake system torque / bias,
/// disc compounds only from compound paths, coilover springs).
#[test]
#[ignore]
fn assemblexc_fleet() {
    for v in ["EVOVIEW_MECH", "EVOVIEW_VISUAL", "EVOVIEW_TUNING_PARTS", "EVOVIEW_TUNING_ASSEMBLE_ALL"] {
        assert!(crate::envc::var(v).map_or(true, |s| s.trim().is_empty()), "unset {v} for this test");
    }
    let pkg = crate::envc::var("EVOVIEW_PKG").map(std::path::PathBuf::from)
        .unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into());
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars: Vec<&str> = expect::EXPECT.iter().map(|e| e.0).collect();
    cars.dedup();
    cars.retain(|c| only.is_empty() || only.iter().any(|o| o == c));
    let (mut states, mut loaded, mut changed, mut phys, mut control, mut bad) = (0, 0, 0, 0, 0, Vec::new());
    for car in &cars {
        let mut vfs = crate::load::package_vfs(&pkg, car, None).expect("content.kspkg (set EVOVIEW_PKG)");
        let key = crate::carphys::Physics::car_data_key(&mut vfs).expect("CarData");
        let raw = vfs.read_raw(&key);
        let mut fs_keys = vfs.list("presets", "carfinalstate");
        fs_keys.sort_by_key(|k| base_name(k));
        for fk in fs_keys {
            let stem = base_name(&fk).trim_end_matches(".carfinalstate").to_string();
            let fs = vfs.read(&fk);
            let named = Msg::parse(&fs).string(1).and_then(|s| vfs.find(&s, None));
            if named.as_deref() != Some(key.as_str()) {
                continue;
            }
            states += 1;
            let mut skipped = Vec::new();
            let parts = parts_of(&mut vfs, &fs, &mut skipped);
            // the parts' path edits alone (an empty file list loads nothing:
            // apply with no files to load is the edit step)
            let (out, _) = assemble_with(&mut vfs, &fs, &raw);
            let (old, _) = apply(&mut vfs, &raw, &parts, false);
            let pre = path_edits(&mut vfs, &raw, &parts);
            if out != old {
                changed += 1;
            }
            for b in assemble_check(&mut vfs, &pre, &out, &mut loaded) {
                bad.push(format!("{car} {stem}: {b}"));
            }
            // negative control: the parts-only assembly must fail the check
            // wherever an inline copy differs from its file
            let mut n = 0;
            if !assemble_check(&mut vfs, &pre, &old, &mut n).is_empty() {
                control += 1;
            }
        }
        // the driven car (default final state) reads the files
        let p = crate::carphys::Physics::read(&mut vfs).expect("physics");
        let cd = vfs.read(&key);
        let mut why = Vec::new();
        if let Some(c) = one(&cd, 25) {
            let want = f32s(&c, &[2]).first().copied().unwrap_or(0.0);
            if want > 0.0 && !close(p.clutch.max_torque, want) {
                why.push(format!("clutch {} Nm, file {want}", p.clutch.max_torque));
            }
        }
        if let Some(b) = one(&cd, 5) {
            if let Some(t) = f32s(&b, &[1]).first().copied() {
                if !close(p.brakes.data_total, t) {
                    why.push(format!("brake torque {} N m, file {t}", p.brakes.data_total));
                }
            }
            for ax in 0..2 {
                let n = list(&b, 6 + ax as u32).len();
                if p.brakes.discs[ax].is_some() != (n > 0) {
                    why.push(format!("axle {ax} disc compound {} but {n} after assembly", p.brakes.discs[ax].is_some()));
                }
            }
        }
        phys += 1;
        if !why.is_empty() {
            bad.push(format!("physics {car}: {}", why.join("; ")));
        }
    }
    println!("ASSEMBLEXC {} cars, {states} final states, {loaded} path loads, {changed} differ from the parts-only assembly ({control} of them caught by the check: the negative control), {phys} physics checks, {} differ", cars.len(), bad.len());
    for b in &bad {
        println!("ASSEMBLEXC DIFF {b}");
    }
    assert!(states > 0 && bad.is_empty(), "{} differ", bad.len());
    assert!(changed == 0 || control == changed, "the check missed {} parts-only assemblies", changed - control);
}
