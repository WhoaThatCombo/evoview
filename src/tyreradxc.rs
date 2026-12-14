//! Numeric cross-check of the tyre radius evoview's physics picks
//! (Physics::read -> setup_tyres -> sctm::Sctm::radius) against the game's
//! pick, transcribed here (test only), for every car in content.kspkg.
//!
//! The game side:
//!   - the fitted rim: the final state's wheel set, else the mech preset's
//!     f5 MechanicalCarPresetData.compatible_rim (the mech preset itself is
//!     load::pick_mech_preset's, shared with the renderer - the game's
//!     default customisation pick is not decoded);
//!   - the compound list: the rim's f7 CompatibleRimData
//!     .compatible_tyre_compounds, a package path (it may name another
//!     car's file), f2 physic_compounds {2 front, 3 rear .tyre} in order
//!     (CarData frontTyreCompounds / rearTyreCompounds, +0x38 / +0x50, which
//!     the tyre's compound loader FUN_14261b140 reads one record each);
//!   - the setup's compound: the largest alignment f7 (proto3: absent = 0);
//!     setCompound FUN_142622250 indexes the list, refuses an index past its
//!     end ("warning tyre compound requested") and the tyre keeps entry 0;
//!   - the radius: setCompound copies the compound record's TyresData
//!     block to tyre+0x38.. (width +0x38, radius +0x3c, rimRadius +0x74),
//!     the loader having copied TyresData f2 as it is; the loaded radius
//!     FUN_142620580 = +0x3c + radiusRaiseK x w^2 / 250, lerped to the rim
//!     when blown (+0x4a0 < 1) - nothing from the rim, the tyre mesh or the
//!     pressure.
//!
//! Printed per car and axle as well (data for the drawn wheel's lift,
//! wheeldraw.rs): the tyre mesh's radius (the fitted rim's f3 / f6
//! .tyremesh -> f7 .mesh, half its largest extent across the axle).
//!
//! `cargo test --release tyreradxc -- --ignored --nocapture` (EVOVIEW_PKG
//! overrides the package path, EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::*;

/// TyresCompoundData f3 TyresData f2 radius of a .tyre.
fn tyre_radius(vfs: &mut Vfs, path: &str) -> Option<f32> {
    let k = vfs.find(path, None)?;
    let d = vfs.read(&k);
    let (a, b) = sub(&d, 0, d.len(), 3)?;
    f32_of(&d, a, b, 2)
}

fn string_fields(d: &[u8], want: u32) -> Vec<String> {
    let mut out = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        if let (true, Some(r)) = (f == want, v.range()) {
            out.push(text(d, r));
        }
    });
    out
}

struct Game {
    rim: String,
    list: String,
    idx: usize,
    tyres: [String; 2],
    radius: [f32; 2],
    /// the tyre .mesh radius per axle
    mesh: [Option<f32>; 2],
}

/// The game's pick for the car in `vfs` (see the module doc).
fn game_pick(vfs: &mut Vfs) -> Option<Game> {
    let mech = crate::load::pick_mech_preset(vfs)?;
    let md = vfs.read(&mech);
    let fs = crate::load::final_state(vfs).and_then(|f| f.rims);
    let rim_ref = fs.or_else(|| string_fields(&md, 5).into_iter().next())?;
    let rim = vfs.find(&rim_ref, None)?;
    let rd = vfs.read(&rim);
    let list = vfs.find(string_fields(&rd, 7).first()?, None)?;
    let ld = vfs.read(&list);
    let mut entries: Vec<[String; 2]> = Vec::new();
    fields(&ld, 0, ld.len(), |f, v| {
        let (2, Some((a, b))) = (f, v.range()) else { return };
        let mut t = [String::new(), String::new()];
        fields(&ld, a, b, |g, w| match (g, w.range()) {
            (2, Some(r)) => t[0] = text(&ld, r),
            (3, Some(r)) => t[1] = text(&ld, r),
            _ => {}
        });
        entries.push(t);
    });
    let key = Physics::car_data_key(vfs)?;
    let cd = vfs.read(&key);
    let setup = chosen_setup(vfs, &cd)?;
    let sd = vfs.read(&setup);
    let mut idx = 0usize;
    fields(&sd, 0, sd.len(), |f, v| {
        if let (4, Some((a, b))) = (f, v.range()) {
            if let Some(c) = f32_of(&sd, a, b, 7) {
                idx = idx.max(c.max(0.0) as usize);
            }
        }
    });
    let tyres = entries.get(idx).or(entries.first())?.clone();
    let radius = [tyre_radius(vfs, &tyres[0])?, tyre_radius(vfs, &tyres[1])?];
    // the tyre meshes the rim fits
    let mut mesh = [None; 2];
    for (ax, f) in [3u32, 6].into_iter().enumerate() {
        let Some(tm) = string_fields(&rd, f).first().and_then(|p| vfs.find(p, None)) else { continue };
        let td = vfs.read(&tm);
        let Some(mk) = string_fields(&td, 7).first().and_then(|p| vfs.find(p, None)) else { continue };
        let Some(lod) = crate::load::read_mesh(&vfs.read(&mk)) else { continue };
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for c in lod.positions.chunks_exact(12) {
            let p = Vec3::new(f32::from_le_bytes(c[0..4].try_into().unwrap()), f32::from_le_bytes(c[4..8].try_into().unwrap()), f32::from_le_bytes(c[8..12].try_into().unwrap()));
            lo = lo.min(p);
            hi = hi.max(p);
        }
        // the axle is the thinnest extent; the radius half the larger of
        // the other two
        let e = hi - lo;
        let mut s = [e.x, e.y, e.z];
        s.sort_by(f32::total_cmp);
        mesh[ax] = (lo.x <= hi.x).then_some(s[2] * 0.5);
    }
    Some(Game { rim: base_of(&rim), list: base_of(&list), idx, tyres, radius, mesh })
}

fn base_of(k: &str) -> String {
    k.rsplit(['/', '\\']).next().unwrap_or(k).to_string()
}

/// evoview's old pick (EVOVIEW_TYRE_LIST_OWN=1), for the record: the first
/// list in the car's own presets folder with an entry at the index, else
/// the .car's own f10 / f11.
fn old_pick(vfs: &mut Vfs, idx: usize) -> Option<[f32; 2]> {
    let mut t = None;
    for k in vfs.list("presets", "compatibletyres") {
        let d = vfs.read(&k);
        let list: Vec<[String; 2]> = compound_list(&d).into_iter().map(|(_, t)| t).collect();
        if let Some(e) = list.get(idx).filter(|t| !t[0].is_empty() && !t[1].is_empty()) {
            t = Some(e.clone());
            break;
        }
    }
    let t = match t {
        Some(t) => t,
        None => {
            let key = Physics::car_data_key(vfs)?;
            let cd = vfs.read(&key);
            [string_fields(&cd, 10).first()?.clone(), string_fields(&cd, 11).first()?.clone()]
        }
    };
    Some([tyre_radius(vfs, &t[0])?, tyre_radius(vfs, &t[1])?])
}

#[test]
#[ignore]
fn tyreradxc_fleet() {
    let pkg = crate::envc::var("EVOVIEW_PKG").map(std::path::PathBuf::from)
        .unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into());
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let (mut n, mut bad, mut changed) = (0, Vec::new(), Vec::new());
    println!("TYRERADXC car | rim -> list [setup compound] | game R F/R | evoview R F/R | old pick F/R | tyre mesh R F/R (m)");
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(g) = game_pick(&mut vfs) else {
            println!("TYRERADXC {car}: no rim chain");
            continue;
        };
        let Some(p) = Physics::read(&mut vfs) else { continue };
        let ev = [0, 1].map(|ax| p.tyres[ax].and_then(|t| t.sctm).map_or(f32::NAN, |s| s.radius));
        let old = old_pick(&mut vfs, g.idx).unwrap_or([f32::NAN; 2]);
        let f = |x: Option<f32>| x.map_or("-".to_string(), |v| format!("{v:.4}"));
        println!("TYRERADXC {car} | {} -> {} [{}] {} / {} | {:.4} / {:.4} | {:.4} / {:.4} | {:.4} / {:.4} | {} / {}",
                 g.rim, g.list, g.idx, base_of(&g.tyres[0]), base_of(&g.tyres[1]), g.radius[0], g.radius[1], ev[0], ev[1], old[0], old[1],
                 f(g.mesh[0]), f(g.mesh[1]));
        n += 1;
        for ax in 0..2 {
            if (ev[ax] - g.radius[ax]).abs() > 1e-6 {
                bad.push(format!("{car} {}: evoview {:.4} game {:.4}", ["front", "rear"][ax], ev[ax], g.radius[ax]));
            }
            if (old[ax] - g.radius[ax]).abs() > 1e-6 {
                changed.push(format!("{car} {}: {:.4} -> {:.4} ({:+.1} mm)", ["front", "rear"][ax], old[ax], g.radius[ax], (g.radius[ax] - old[ax]) * 1000.0));
            }
        }
        // the gearing / shift-point radius (Physics::tyre_radius) is the rear's
        if let Some(r) = p.tyre_radius {
            if (r - g.radius[1]).abs() > 1e-6 {
                bad.push(format!("{car} driven radius {r:.4} vs rear {:.4}", g.radius[1]));
            }
        }
    }
    println!("TYRERADXC {n} cars; the old pick (EVOVIEW_TYRE_LIST_OWN=1) differs on {}:", changed.len());
    for c in &changed {
        println!("  {c}");
    }
    for b in &bad {
        println!("TYRERADXC DIFF {b}");
    }
    assert!(n > 0 && bad.is_empty(), "{} differ", bad.len());
}
