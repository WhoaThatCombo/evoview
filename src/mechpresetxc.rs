//! Numeric cross-check of the mechanical / visual preset evoview loads a car
//! with when nothing is chosen (load::pick_mech_preset / pick_visual_preset)
//! against the game's default car, transcribed here (test only), for every
//! car in content.kspkg.
//!
//! The game side (see load::default_final_pair for the evidence):
//!   - the default car is the car's first `.carfinalstate` by file name
//!     (the `dummycar_` copy skipped), its body CarFinalStateData f10 =
//!     CarFinalStates {1 .mechanicalcarpreset, 2 .visualcarpreset};
//!   - a second reading, the actor's own order: CarActorData (the .actor,
//!     wrapped in f103) f13 Customization f10 mechanical_car_presets[0] and
//!     that preset's MechanicalCarPresetData f8 visual_preset_paths[0] - it
//!     must name the same pair on every stock car, or the rule is ambiguous;
//!   - what the pair fits for the physics: the final state's wheel set
//!     (f20 f1) else the mech preset's f5 compatible_rim, and the mech
//!     preset's f7 tyre compound.
//!
//! Printed for every car with more than one mech preset: what each preset
//! changes - its rim, compound, the parts it fits (f9 compatible minus f11,
//! f10 forced) and the TuningParts those parts carry (.compatiblepart f1 ->
//! .carpart f102 CarLogicPartData f1 -> .tuningpart: engine f2, gearbox f3,
//! drivetrain f4, clutch f5, brakes f6, suspensions f7, wing f8,
//! aero_package f9, setup f30, setup_limits f31, geometry f34, brake_system
//! f36, electronics f33).
//!
//! `cargo test --release mechpresetxc -- --ignored --nocapture` (EVOVIEW_PKG
//! overrides the package path, EVOVIEW_XCHECK_CARS=a,b limits the cars;
//! EVOVIEW_MECH / EVOVIEW_VISUAL must be unset).

use super::*;

fn strings(d: &[u8], a: usize, b: usize, want: u32) -> Vec<String> {
    let mut out = Vec::new();
    fields(d, a, b, |f, v| {
        if let (true, Some(r)) = (f == want, v.range()) {
            out.push(text(d, r));
        }
    });
    out
}

fn sub(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut out = None;
    fields(d, a, b, |f, v| {
        if f == want && out.is_none() {
            out = v.range();
        }
    });
    out
}

fn stem(k: &str) -> String {
    let b = base_name_lower(k);
    match b.rfind('.') {
        Some(i) => b[..i].to_string(),
        None => b,
    }
}

/// The game's default (mech, visual) stems: the first final state by name.
fn game_pair(vfs: &mut Vfs) -> Option<(String, String)> {
    // the car's own presets folder (the vfs also holds the shared donor
    // car's files)
    let mut states = vfs.list("presets", "carfinalstate");
    states.sort_by_key(|k| base_name_lower(k));
    for k in states {
        if base_name_lower(&k).starts_with("dummycar") {
            continue;
        }
        let d = vfs.read(&k);
        let (a, b) = sub(&d, 0, d.len(), 10)?;
        let m = strings(&d, a, b, 1).first().map(|s| stem(s))?;
        let v = strings(&d, a, b, 2).first().map(|s| stem(s))?;
        return Some((m, v));
    }
    None
}

/// The actor's order: Customization f10[0] and its first f8 visual.
fn actor_pair(vfs: &mut Vfs) -> Option<(String, String)> {
    let ak = vfs.list("", "actor").into_iter().next()?;
    let d = vfs.read(&ak);
    let (a, b) = sub(&d, 0, d.len(), 103).unwrap_or((0, d.len()));
    let (ca, cb) = sub(&d, a, b, 13)?;
    let mech = strings(&d, ca, cb, 10).first().cloned()?;
    let mk = vfs.find(&mech, None)?;
    let md = vfs.read(&mk);
    let vis = strings(&md, 0, md.len(), 8).first().cloned()?;
    Some((stem(&mech), stem(&vis)))
}

/// The wheel set and compound a (mech, visual) pair fits.
fn fitted(vfs: &mut Vfs, mech: &str, vis: &str) -> (String, u64) {
    let mut rim = None;
    for k in vfs.list("presets", "carfinalstate") {
        let d = vfs.read(&k);
        let Some((a, b)) = sub(&d, 0, d.len(), 10) else { continue };
        let m = strings(&d, a, b, 1).first().map(|s| stem(s)).unwrap_or_default();
        let v = strings(&d, a, b, 2).first().map(|s| stem(s)).unwrap_or_default();
        if m == mech && v == vis {
            rim = sub(&d, 0, d.len(), 20).and_then(|(a, b)| strings(&d, a, b, 1).first().cloned());
            break;
        }
    }
    let mk = vfs.list("presets", "mechanicalcarpreset").into_iter().find(|k| stem(k) == mech);
    let mut compound = 0;
    if let Some(mk) = mk {
        let md = vfs.read(&mk);
        if rim.is_none() {
            rim = strings(&md, 0, md.len(), 5).first().cloned();
        }
        fields(&md, 0, md.len(), |f, v| {
            if let (7, Val::Varint(x)) = (f, v) {
                compound = x;
            }
        });
    }
    (rim.map(|r| stem(&r)).unwrap_or_else(|| "-".into()), compound)
}

const TUNING: [(u32, &str); 14] = [
    (2, "engine"), (3, "gearbox"), (4, "drivetrain"), (5, "clutch"), (6, "brakes"),
    (7, "suspensions"), (8, "wing"), (9, "aero_package"), (30, "setup"), (31, "setup_limits"),
    (33, "electronics"), (34, "geometry"), (35, "electronics35"), (36, "brake_system"),
];

/// What one mech preset changes, as one line per physics part.
fn preset_parts(vfs: &mut Vfs, mk: &str) -> Vec<String> {
    let md = vfs.read(mk);
    let banned: Vec<String> = strings(&md, 0, md.len(), 11).iter().map(|s| base_name_lower(s)).collect();
    let mut parts: Vec<(String, bool)> = strings(&md, 0, md.len(), 9).into_iter()
        .filter(|p| !banned.contains(&base_name_lower(p))).map(|p| (p, false)).collect();
    parts.extend(strings(&md, 0, md.len(), 10).into_iter().map(|p| (p, true)));
    let mut out = Vec::new();
    for (p, forced) in parts {
        let Some(ck) = vfs.find(&p, None) else { continue };
        let cd = vfs.read(&ck);
        let Some(pk) = strings(&cd, 0, cd.len(), 1).first().and_then(|s| vfs.find(s, None)) else { continue };
        let pd = vfs.read(&pk);
        let mut tuning = Vec::new();
        fields(&pd, 0, pd.len(), |f, v| {
            if let (102, Some((a, b))) = (f, v.range()) {
                tuning.extend(strings(&pd, a, b, 1));
            }
        });
        for t in tuning {
            let Some(tk) = vfs.find(&t, None) else { continue };
            let td = vfs.read(&tk);
            let mut what = Vec::new();
            for (f, name) in TUNING {
                if let Some((a, b)) = sub(&td, 0, td.len(), f) {
                    let paths: Vec<String> = [1u32, 2, 4].iter()
                        .flat_map(|&g| strings(&td, a, b, g))
                        .filter(|s| s.contains('.'))
                        .map(|s| base_name_lower(&s)).collect();
                    what.push(if paths.is_empty() { format!("{name} (inline)") } else { format!("{name} {}", paths.join(" + ")) });
                }
            }
            if !what.is_empty() {
                out.push(format!("{}{}: {}", base_name_lower(&p), if forced { " (forced)" } else { "" }, what.join(", ")));
            }
        }
    }
    out
}

#[test]
#[ignore]
fn mechpresetxc_fleet() {
    for v in ["EVOVIEW_MECH", "EVOVIEW_VISUAL"] {
        assert!(crate::envc::var(v).map_or(true, |s| s.trim().is_empty()), "unset {v} for this test");
    }
    let pkg = crate::envc::var("EVOVIEW_PKG").map(std::path::PathBuf::from)
        .unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into());
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let (mut n, mut bad, mut changed) = (0, Vec::new(), Vec::new());
    println!("MECHPRESETXC car | presets | game mech + visual | actor order | evoview | old pick | rim + compound game / old");
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let mechs = vfs.list("presets", "mechanicalcarpreset");
        let Some(g) = game_pair(&mut vfs) else {
            println!("MECHPRESETXC {car}: no final state");
            continue;
        };
        let a = actor_pair(&mut vfs);
        let ev = (pick_mech_preset_with(&mut vfs, false).map(|k| stem(&k)).unwrap_or_default(),
                  pick_visual_preset_with(&mut vfs, false).map(|k| stem(&k)).unwrap_or_default());
        let old = (pick_mech_preset_with(&mut vfs, true).map(|k| stem(&k)).unwrap_or_default(),
                   pick_visual_preset_with(&mut vfs, true).map(|k| stem(&k)).unwrap_or_default());
        let (grim, gc) = fitted(&mut vfs, &g.0, &g.1);
        let (orim, oc) = fitted(&mut vfs, &old.0, &old.1);
        let show = |p: &(String, String)| format!("{} + {}", p.0, p.1);
        println!("MECHPRESETXC {car} | {} | {} | {} | {} | {} | {grim} {gc} / {orim} {oc}",
                 mechs.len(), show(&g), a.as_ref().map_or("-".into(), show), show(&ev), show(&old));
        n += 1;
        if ev != g {
            bad.push(format!("{car}: evoview {} game {}", show(&ev), show(&g)));
        }
        if a.as_ref().is_some_and(|a| *a != g) {
            bad.push(format!("{car}: the actor's order {} != the first final state {}", show(a.as_ref().unwrap()), show(&g)));
        }
        if old != g {
            changed.push(format!("{car}: {} -> {} (rim + compound {orim} {oc} -> {grim} {gc}{})", show(&old), show(&g),
                                 if old.0 != g.0 { "; MECH PRESET CHANGES" } else { "" }));
        }
        if mechs.len() > 1 {
            for mk in &mechs {
                let m = stem(mk);
                let md = vfs.read(mk);
                let note = strings(&md, 0, md.len(), 3).first().cloned().unwrap_or_default();
                let vis = strings(&md, 0, md.len(), 8).first().map(|s| stem(s)).unwrap_or_default();
                let (rim, c) = fitted(&mut vfs, &m, &vis);
                println!("MECHPRESETXC   {m} \"{note}\"{} | rim {rim} | compound {c}", if m == g.0 { " (default)" } else { "" });
                for p in preset_parts(&mut vfs, mk) {
                    println!("MECHPRESETXC       {p}");
                }
            }
        }
    }
    println!("MECHPRESETXC {n} cars; the old pick (EVOVIEW_MECH_PICK_OLD=1) differs on {}:", changed.len());
    for c in &changed {
        println!("  {c}");
    }
    for b in &bad {
        println!("MECHPRESETXC DIFF {b}");
    }
    assert!(n > 0 && bad.is_empty(), "{} differ", bad.len());
}
