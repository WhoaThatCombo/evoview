// SPDX-License-Identifier: GPL-3.0-or-later

//! An AC1 car's look, from its folder as it is: the kn5 the game draws up
//! close (`lods.ini` LOD_0, else `<folder>.kn5`), a skin's textures over the
//! kn5's own, and a skeleton the rig (carrig.rs) drives by AC1's node names.
//!
//! The skeleton keeps only the nodes something moves - the rest are baked
//! into their meshes, so even a 1000-node model fits evoview's 256 bones:
//!
//! | AC1 node   | bone        | what moves it                                  |
//! |------------|-------------|------------------------------------------------|
//! | (root)     | CAR_BODY    | body roll / pitch / heave                      |
//! | -          | HUB_xx      | made at the wheel centre: suspension + steer   |
//! | WHEEL_xx   | WHEEL_xx    | under the hub: spins (rim, tyre)               |
//! | DISC_xx    | DISC_xx     | under the hub: spins                           |
//! | SUSP_xx    | SUSP_xx     | under the hub: steers, does not spin (calipers)|
//! | STEER_HR   | STEER_BASE  | the steering wheel                             |
//!
//! Hidden as the game hides them outside the cockpit-LOD switch: inactive
//! nodes (blurred rims, damage glass), COCKPIT_LR / STEER_LR when the HR
//! versions exist, CINTURE_ON (the belt worn by a driver who is not there),
//! meshes marked invisible or not renderable.
//!
//! Wheel meshes are named `tyre_<node>_<corner>` (ksTyres) and
//! `rim_<node>_<corner>` (everything else under WHEEL_xx), the names
//! replayscene.rs / carrig.rs find wheels by.

use super::kn5scene::{self, Textures, M16};
use crate::asset::{Batch, Car, MeshEntry};
use crate::load::{Bone, Loaded, Skeleton, Vfs};
use rustyac_content::kn5::Kn5;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

const CORNERS: [&str; 4] = ["LF", "RF", "LR", "RR"];

/// A value from an ini's `[section]` (AC1's own files: `;` comments).
pub fn ini_get(text: &str, section: &str, key: &str) -> Option<String> {
    let mut cur = String::new();
    for line in text.lines() {
        let l = line.split(';').next().unwrap_or("").trim();
        if let Some(s) = l.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
            cur = s.trim().to_string();
        } else if cur.eq_ignore_ascii_case(section) {
            if let Some((k, v)) = l.split_once('=') {
                if k.trim().eq_ignore_ascii_case(key) {
                    return Some(v.trim().to_string());
                }
            }
        }
    }
    None
}

/// A data file of the car (`data/<name>`): from data.acd when the car has
/// one, else the loose file.
pub fn data_file(dir: &Path, name: &str) -> Option<String> {
    let p = dir.join("data").join(name);
    let b = rustyac_content::acd::read(&p).ok().flatten().or_else(|| std::fs::read(&p).ok())?;
    Some(String::from_utf8_lossy(&b).into_owned())
}

/// The angle (deg, about x, + nose down as glam turns it) that lays the
/// model's wheel centres (WHEEL_xx nodes, front and rear pairs) on the line
/// the physics' wheels rest on.
fn model_pitch(k: &Kn5, world: &[M16], dir: &Path) -> f32 {
    if crate::envc::var("EVOVIEW_AC1_PITCH").is_ok_and(|v| v == "data") {
        return graphics_pitch(dir);
    }
    let at = |c: &str| k.nodes.iter().position(|n| n.name.display().eq_ignore_ascii_case(&format!("WHEEL_{c}"))).map(|i| (world[i][14], world[i][13]));
    let pair = |a: &str, b: &str| Some({
        let (p, q) = (at(a)?, at(b)?);
        ((p.0 + q.0) * 0.5, (p.1 + q.1) * 0.5)
    });
    let (Some(f), Some(r), Some(h)) = (pair("LF", "RF"), pair("LR", "RR"), super::cardata::rest_hubs(dir)) else { return graphics_pitch(dir) };
    // nose-up angles of the rear -> front lines
    let model = (f.1 - r.1).atan2(f.0 - r.0);
    let phys = (h[0].1 - h[1].1).atan2(h[0].0 - h[1].0);
    let deg = (model - phys).to_degrees();
    if deg.abs() > 8.0 { 0.0 } else { deg }
}

/// car.ini [BASIC] GRAPHICS_PITCH_ROTATION, degrees (0 without it).
pub fn graphics_pitch(dir: &Path) -> f32 {
    data_file(dir, "car.ini").and_then(|t| ini_get(&t, "BASIC", "GRAPHICS_PITCH_ROTATION"))
        .and_then(|v| v.parse::<f32>().ok()).filter(|v| v.is_finite() && v.abs() < 30.0).unwrap_or(0.0)
}

/// The kn5 the game draws close up.
pub fn main_kn5(dir: &Path) -> Option<PathBuf> {
    if let Some(f) = data_file(dir, "lods.ini").and_then(|t| ini_get(&t, "LOD_0", "FILE")) {
        let p = dir.join(&f);
        if p.is_file() {
            return Some(p);
        }
    }
    let name = dir.file_name()?.to_string_lossy().into_owned();
    let p = dir.join(format!("{name}.kn5"));
    if p.is_file() {
        return Some(p);
    }
    // the biggest kn5 that is not the collider or a lower LOD
    let mut best: Option<(u64, PathBuf)> = None;
    for e in std::fs::read_dir(dir).ok()?.flatten() {
        let p = e.path();
        let n = p.file_name().map(|n| n.to_string_lossy().to_lowercase()).unwrap_or_default();
        if !n.ends_with(".kn5") || n == "collider.kn5" {
            continue;
        }
        let len = e.metadata().map(|m| m.len()).unwrap_or(0);
        if best.as_ref().map_or(true, |b| len > b.0) {
            best = Some((len, p));
        }
    }
    best.map(|b| b.1)
}

/// The skin folder to wear: EVOVIEW_AC1_SKIN (a folder name under skins/,
/// or its index), else the first in name order (the game's default).
pub fn pick_skin(dir: &Path) -> Option<PathBuf> {
    let mut skins: Vec<PathBuf> = std::fs::read_dir(dir.join("skins")).ok()?
        .flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect();
    skins.sort_by_key(|p| p.file_name().map(|n| n.to_string_lossy().to_lowercase()));
    if let Ok(want) = crate::envc::var("EVOVIEW_AC1_SKIN") {
        if let Some(s) = skins.iter().find(|p| p.file_name().map_or(false, |n| n.to_string_lossy().eq_ignore_ascii_case(&want))) {
            return Some(s.clone());
        }
        if let Some(s) = want.parse::<usize>().ok().and_then(|i| skins.get(i)) {
            return Some(s.clone());
        }
        eprintln!("ac1: no skin {want:?} in {}; the first one instead", dir.join("skins").display());
    }
    skins.into_iter().next()
}

/// The bone a kept node becomes (None: baked into its meshes).
pub fn bone_name(node: &str, has_steer_hr: bool) -> Option<String> {
    let u = node.to_ascii_uppercase();
    for pre in ["WHEEL_", "SUSP_", "DISC_", "HUB_"] {
        if let Some(c) = u.strip_prefix(pre) {
            if CORNERS.contains(&c) {
                return Some(format!("{pre}{c}"));
            }
        }
    }
    if u == "STEER_HR" || (u == "STEER_LR" && !has_steer_hr) {
        return Some("STEER_BASE".into());
    }
    None
}

const WING_BONE: &str = "AC1WING_";

/// An [ANIMATION_n] of wing_animations.ini: a clip of the car's animations
/// folder (node, its place under its parent per frame) and the wing it plays by.
struct WingClip {
    file: String,
    drive: crate::carrig::WingDrive,
    tracks: Vec<(String, Vec<M16>)>,
}

/// The clips AC1 plays by its wings (acs.exe CarAnimations): in the file's
/// order up to the first missing number; SPEED from VERSION 2 on. CSP's
/// THROTTLES clips have no wing.
fn wing_clips(dir: &Path) -> Vec<WingClip> {
    let Some(t) = data_file(dir, "wing_animations.ini") else { return Vec::new() };
    let ini = super::ini::Ini::parse(t.as_bytes());
    let version = ini.f32_or("HEADER", "VERSION", 0.0);
    (0..).map(|n| format!("ANIMATION_{n}")).take_while(|s| ini.has(s)).filter_map(|s| {
        let file = ini.str_or(&s, "FILE", "");
        let b = std::fs::read(dir.join("animations").join(&file)).ok()?;
        let tracks: Vec<_> = super::driver::parse_ksanim(&b).into_iter().filter(|t| !t.1.is_empty()).collect();
        let g = |k: &str| ini.f32_or(&s, k, 0.0);
        let drive = crate::carrig::WingDrive { wing: ini.f32(&s, "WING")? as usize, min: g("MIN"), max: g("MAX"), inverted: g("INVERTED") != 0.0, speed: if version >= 2.0 { g("SPEED") } else { 0.0 } };
        (!tracks.is_empty() && drive.max != 0.0).then_some(WingClip { file, drive, tracks })
    }).collect()
}

/// The corner of a node under WHEEL_xx, if any.
fn wheel_corner(k: &Kn5, i: usize) -> Option<&'static str> {
    let w = kn5scene::ancestor(k, i, &|n| n.to_ascii_uppercase().starts_with("WHEEL_"))?;
    let n = k.nodes[w].name.display().to_ascii_uppercase();
    CORNERS.iter().copied().find(|c| n.ends_with(c))
}

/// The driver's eyes (car.ini DRIVEREYES) if they are where a driver's are,
/// else behind and above the steering wheel. AC1's own cars and most mods sit
/// 0.23-0.30 m above its hub and 0.33-0.54 m behind it; some drift mods copy
/// another car's numbers (an E36 looked over its own roof, a right-hand-drive
/// GR86 out of the passenger's side).
fn eyes_at_wheel(eyes: glam::Vec3, wheel: glam::Vec3) -> glam::Vec3 {
    let d = eyes - wheel;
    if d.x.abs() < 0.2 && (0.08..0.42).contains(&d.y) && (-0.95..-0.15).contains(&d.z) {
        eyes
    } else {
        wheel + glam::Vec3::new(0.0, 0.26, -0.48)
    }
}

/// Load the car whose folder `vfs` was opened on (load.rs routes here).
/// `vfs` also carries the EVO install's shared assets (studio cubemap, BRDF).
pub fn load(vfs: &mut Vfs, dir: &Path) -> Result<Loaded, String> {
    let t0 = std::time::Instant::now();
    let folder = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let kpath = main_kn5(dir).ok_or_else(|| format!("{}: no kn5 model", dir.display()))?;
    let k = super::kn5dec::open(&kpath, true)?;
    let skin = pick_skin(dir);
    println!("ac1 car {folder}: {} ({} nodes, {} materials, {} textures), skin {}",
        kpath.file_name().unwrap_or_default().to_string_lossy(), k.nodes.len(), k.materials.len(), k.textures.len(),
        skin.as_ref().and_then(|s| s.file_name()).map_or("(none)".into(), |n| n.to_string_lossy().into_owned()));

    let upper: Vec<String> = k.nodes.iter().map(|n| n.name.display().to_ascii_uppercase()).collect();
    let has = |n: &str| upper.iter().any(|u| u == n);
    let (has_cockpit_hr, has_steer_hr) = (has("COCKPIT_HR"), has("STEER_HR"));
    let hide = |i: usize| {
        let u = &upper[i];
        (u == "COCKPIT_LR" && has_cockpit_hr) || (u == "STEER_LR" && has_steer_hr) || u == "CINTURE_ON"
    };
    // the blurred rims (RIM_BLUR_xx, inactive in the file): drawn, faded in
    // with the wheel speed while the plain rim (RIM_xx) fades out
    // (shader.wgsl rim_visible, fx_m.z 1 / 2)
    let blur_corners: Vec<&str> = CORNERS.iter().copied().filter(|c| has(&format!("RIM_BLUR_{c}"))).collect();
    let mut shown: Vec<bool> = Vec::with_capacity(k.nodes.len());
    for (i, n) in k.nodes.iter().enumerate() {
        let parent_ok = n.parent.map_or(true, |p| shown.get(p).copied().unwrap_or(true));
        let mesh_ok = n.mesh.as_ref().map_or(true, |m| m.is_visible && m.is_renderable);
        let active = n.active || upper[i].starts_with("RIM_BLUR_");
        shown.push(parent_ok && active && mesh_ok && !hide(i));
    }
    let rim_of = |i: usize| -> Option<usize> {
        let a = kn5scene::ancestor(&k, i, &|nm| {
            let u = nm.to_ascii_uppercase();
            blur_corners.iter().any(|c| u == format!("RIM_BLUR_{c}") || u == format!("RIM_{c}"))
        })?;
        Some(if upper[a].starts_with("RIM_BLUR_") { RIM_BLUR } else { RIM_STATIC })
    };
    // the model turned about x so its wheels lie on the line the physics'
    // wheels rest on (cardata::rest_hubs; replayscene puts it on that line).
    // AC1's own GRAPHICS_PITCH_ROTATION does this job in the game, but the
    // model then sat up to 8 cm off its wheels in evoview (the 312T: nose on
    // the road, rear wheels hanging; -2.8 deg there, the fit -1.4).
    // EVOVIEW_AC1_PITCH=data: AC1's angle instead.
    let raw = kn5scene::worlds(&k);
    let pitch = model_pitch(&k, &raw, dir);
    let g: M16 = glam::Mat4::from_rotation_x(pitch.to_radians()).to_cols_array();
    let world: Vec<M16> = raw.iter().map(|w| kn5scene::mul(w, &g)).collect();
    if pitch.abs() > 0.01 {
        println!("ac1 car {folder}: model turned {pitch:+.2} deg about x (GRAPHICS_PITCH_ROTATION {:+.2})", graphics_pitch(dir));
    }
    // analog_instruments.ini: the needle nodes become bones the rig turns
    let needles = super::instruments::needles(dir);
    // digital_instruments.ini: the screens' parent nulls become bones too
    // when they sit on a moving part (a steering-wheel display)
    let screens = super::instruments::screens(dir);
    let leds = super::instruments::leds(dir);
    // wing_animations.ini: the nodes its clips move become bones too
    let wing_clips = wing_clips(dir);
    // a scripted car's graphics script (carfx.rs), asked once which meshes it
    // lights and what smoke it makes
    let script = crate::carfx::Source::read(dir, &folder, pitch.to_radians()).and_then(|s| match crate::carfx::CarFx::new(&s) {
        Ok(c) => Some((s, c)),
        Err(e) => {
            println!("ac1 car {folder}: its graphics script could not start: {e}");
            None
        }
    });
    // per node: the script's findMeshes that has it (a mesh with a material
    // of its own first; else every mesh of a found one's material)
    let script_ref = |i: usize| -> Option<usize> {
        let refs = &script.as_ref()?.1.meshes;
        let has = |r: &crate::carfx::MeshRef, i: usize| crate::carfx::matches(&r.filter, &k.nodes[i].name.display());
        let mat = |i: usize| k.nodes[i].mesh.as_ref().map(|m| m.material_id);
        refs.iter().position(|r| r.unique && has(r, i))
            .or_else(|| refs.iter().position(|r| !r.unique && (0..k.nodes.len()).any(|o| mat(o).is_some() && mat(o) == mat(i) && has(r, o))))
    };

    // ---- the skeleton ----
    let mut bones: Vec<Bone> = vec![Bone { name: "CAR_BODY".into(), parent: None, local: kn5scene::ID }];
    let mut bone_world: Vec<M16> = vec![kn5scene::ID];
    // node -> its bone (kept nodes only)
    let mut node_bone: HashMap<usize, usize> = HashMap::new();
    let mut wing_under: HashMap<String, M16> = HashMap::new();
    for (i, n) in k.nodes.iter().enumerate() {
        if !shown[i] || kn5scene::is_mesh(n.class) {
            continue;
        }
        let nm = n.name.display();
        let needle = needles.iter().any(|x| x.node.eq_ignore_ascii_case(&nm));
        let moved = wing_clips.iter().any(|c| c.tracks.iter().any(|t| t.0 == upper[i]));
        let Some(name) = bone_name(&nm, has_steer_hr).or_else(|| needle.then(|| format!("NEEDLE_{}", nm.to_ascii_uppercase())))
            .or_else(|| moved.then(|| format!("{WING_BONE}{}", upper[i]))) else { continue };
        if bones.iter().any(|b| b.name == name) {
            continue;
        }
        // its kept ancestor (the body if none)
        let mut p = n.parent;
        let mut pb = 0usize;
        while let Some(pi) = p {
            if let Some(&b) = node_bone.get(&pi) {
                pb = b;
                break;
            }
            p = k.nodes[pi].parent;
        }
        let local = kn5scene::mul(&world[i], &kn5scene::inverse(&bone_world[pb]));
        if moved {
            // the clip has the node's place under its own parent; the bone's is
            // under the nearest bone, the nodes between standing still
            let under = kn5scene::mul(&n.parent.map_or(g, |p| world[p]), &kn5scene::inverse(&bone_world[pb]));
            wing_under.insert(name.clone(), under);
        }
        bones.push(Bone { name, parent: Some(pb), local });
        bone_world.push(world[i]);
        node_bone.insert(i, bones.len() - 1);
    }
    // a hub per corner at the wheel centre: WHEEL / SUSP / DISC hang from it,
    // so the suspension and the steering move all three and only the wheel
    // and the disc spin
    for c in CORNERS {
        // the model's own HUB_xx carries the wheel only when WHEEL_xx hangs
        // under it; the 312T's rear has HUB_xx, WHEEL_xx and DISC_xx side by
        // side under SUSP_xx, so the rig moved a hub with nothing on it and
        // the rear wheels rode on the body (9 mm into the road at rest,
        // lifted with it). Such a hub stays a plain node bone (AC1HUB_xx)
        // and one is made at the wheel centre as for a model without one.
        if let Some(h) = bones.iter().position(|b| b.name == format!("HUB_{c}")) {
            let carries = bones.iter().position(|b| b.name == format!("WHEEL_{c}")).map_or(true, |mut i| loop {
                match bones[i].parent {
                    Some(p) if p == h => break true,
                    Some(p) => i = p,
                    None => break false,
                }
            });
            if carries {
                continue;
            }
            bones[h].name = format!("AC1HUB_{c}");
        }
        let Some(wi) = bones.iter().position(|b| b.name == format!("WHEEL_{c}")) else { continue };
        let t = bone_world[wi];
        let mut hw = kn5scene::ID;
        hw[12] = t[12];
        hw[13] = t[13];
        hw[14] = t[14];
        if crate::envc::var_os("EVOVIEW_AC1_WHEEL_LOG").is_some() {
            println!("  ac1 wheel node WHEEL_{c} at ({:.3}, {:.3}, {:.3})", t[12], t[13], t[14]);
        }
        bones.push(Bone { name: format!("HUB_{c}"), parent: Some(0), local: hw });
        bone_world.push(hw);
        let hub = bones.len() - 1;
        for pre in ["WHEEL_", "SUSP_", "DISC_"] {
            if let Some(b) = bones.iter().position(|b| b.name == format!("{pre}{c}")) {
                if bones[b].parent == Some(0) {
                    bones[b].parent = Some(hub);
                    bones[b].local = kn5scene::mul(&bone_world[b], &kn5scene::inverse(&hw));
                }
            }
        }
    }
    if crate::envc::var_os("EVOVIEW_AC1_WHEEL_LOG").is_some() {
        for (i, b) in bones.iter().enumerate() {
            println!("  ac1 bone {i} {} parent {:?}", b.name, b.parent.map(|p| bones[p].name.clone()));
        }
        for (i, n) in k.nodes.iter().enumerate() {
            let u = &upper[i];
            if u.contains("_LR") || u.contains("_RR") || u.contains("_LF") {
                println!("  ac1 node {} parent {:?} shown {} mesh {}", n.name.display(), n.parent.map(|p| k.nodes[p].name.display().into_owned()), shown[i], kn5scene::is_mesh(n.class));
            }
        }
    }
    // ---- the driver (driver.rs): his nodes as bones, when they fit ----
    let mut driver = super::driver::load(dir);
    // the driver sits in the model's frame: turned with it
    if let Some(d) = driver.as_mut().filter(|_| pitch != 0.0) {
        for w in d.world.iter_mut() {
            *w = kn5scene::mul(w, &g);
        }
        for (i, nd) in d.kn5.nodes.iter().enumerate() {
            if nd.parent.filter(|p| *p < i).is_none() {
                d.local[i] = kn5scene::mul(&d.local[i], &g);
            }
        }
    }
    let drv_bone: Option<Vec<usize>> = driver.as_ref().and_then(|d| {
        let n = d.kn5.nodes.len();
        if bones.len() + n > crate::render::MAX_BONES {
            println!("ac1 car {folder}: the driver's {n} bones do not fit beside {}; he sits still", bones.len());
            return None;
        }
        let names = d.bone_names();
        let base = bones.len();
        for (i, nd) in d.kn5.nodes.iter().enumerate() {
            let parent = nd.parent.filter(|p| *p < i).map_or(0, |p| base + p);
            bones.push(Bone { name: names[i].clone(), parent: Some(parent), local: d.local[i] });
        }
        Some((0..n).map(|i| base + i).collect())
    });
    if bones.len() > crate::render::MAX_BONES {
        return Err(format!("{folder}: {} bones (the renderer takes {})", bones.len(), crate::render::MAX_BONES));
    }

    // ---- meshes ----
    let mut blob: Vec<u8> = Vec::new();
    let push = |blob: &mut Vec<u8>, data: &[u8]| -> [u64; 2] {
        let off = blob.len() as u64;
        blob.extend_from_slice(data);
        while blob.len() % 4 != 0 {
            blob.push(0);
        }
        [off, data.len() as u64]
    };
    let mut reader = k.reader().map_err(|e| format!("{}: {e}", kpath.display()))?;
    let mut meshes: Vec<MeshEntry> = Vec::new();
    let mut used_mats: Vec<u32> = Vec::new();
    let (mut cockpit_uses, mut outside_uses) = (std::collections::HashSet::<u32>::new(), std::collections::HashSet::<u32>::new());
    // lights.ini: lamp nodes (and the meshes under them) get their own copy
    // of their material, carrying the LIGHT / BRAKE colours (lights.rs
    // Class::Ac1Lamp)
    let mut lamps = data_file(dir, "lights.ini").map(|t| lamp_list(&t)).unwrap_or_default();
    // and the car's CSP config: most modded cars' lamps, all indicators. A
    // mesh both light takes CSP's colours over lights.ini's
    let csp_lamps = super::csplamps::lamps(dir);
    let ini_lamps = lamps.len();
    // mirrors.ini: the mirror glass, by mesh (or group) name; its batches are
    // named AC1_MIRROR_n_<side> for mirrors.rs
    let mirror_names: Vec<String> = data_file(dir, "mirrors.ini").map(|t| (0..16).filter_map(|i| ini_get(&t, &format!("MIRROR_{i}"), "NAME")).filter(|n| !n.is_empty()).collect()).unwrap_or_default();
    let mut mirrors: Vec<crate::fxdata::MirrorDef> = Vec::new();
    // (material id, lamp index) per lamp variant
    let mut lamp_mats: Vec<(u32, usize)> = Vec::new();
    for (i, n) in k.nodes.iter().enumerate() {
        let Some(mi) = n.mesh.as_ref() else { continue };
        if !shown[i] || mi.index_count == 0 || mi.vertex_count == 0 {
            continue;
        }
        let Some(mat) = k.materials.get(mi.material_id as usize) else { continue };
        let mut md = match kn5scene::mesh_data(&mut reader, mi, &world[i]) {
            Ok(m) => m,
            Err(e) => {
                eprintln!("ac1: mesh {}: {e}", n.name);
                continue;
            }
        };
        if md.indices.is_empty() {
            continue;
        }
        // its bone: the nearest kept ancestor
        let mut bone = 0usize;
        let mut p = Some(i);
        while let Some(pi) = p {
            if let Some(&b) = node_bone.get(&pi) {
                bone = b;
                break;
            }
            p = k.nodes[pi].parent;
        }
        let nv = md.verts();
        let name = match wheel_corner(&k, i) {
            Some(c) if mat.shader.display().to_lowercase().starts_with("kstyres") => format!("tyre_{}_{c}", n.name),
            Some(c) => format!("rim_{}_{c}", n.name),
            None => n.name.display().into_owned(),
        };
        let bidx: Vec<f32> = (0..nv).flat_map(|_| [bone as f32, 0.0, 0.0, 0.0]).collect();
        let bwgt: Vec<f32> = (0..nv).flat_map(|_| [1.0f32, 0.0, 0.0, 0.0]).collect();
        if !used_mats.contains(&mi.material_id) {
            used_mats.push(mi.material_id);
        }
        // in the cockpit or not (cabin_mats below)
        let in_cockpit = kn5scene::ancestor(&k, i, &|nm| {
            let u = nm.to_ascii_uppercase();
            u == "COCKPIT_HR" || u == "COCKPIT_LR" || u == "STEER_HR" || u == "STEER_LR"
        }).is_some();
        if in_cockpit { cockpit_uses.insert(mi.material_id); } else { outside_uses.insert(mi.material_id); }
        let led = kn5scene::ancestor(&k, i, &|nm| leds.iter().any(|l| l.node.eq_ignore_ascii_case(nm)))
            .and_then(|a| leds.iter().position(|l| l.node.eq_ignore_ascii_case(&k.nodes[a].name.display())));
        let mut lamp = led.map(|x| LED_BASE - x).or_else(|| kn5scene::ancestor(&k, i, &|nm| lamps[..ini_lamps].iter().any(|l| l.name.eq_ignore_ascii_case(nm)))
            .and_then(|a| lamps.iter().position(|l| l.name.eq_ignore_ascii_case(&k.nodes[a].name.display()))));
        if led.is_none() && !csp_lamps.is_empty() {
            let mut nodes = Vec::new();
            let mut p = Some(i);
            while let Some(pi) = p {
                nodes.push(k.nodes[pi].name.display().into_owned());
                p = k.nodes[pi].parent;
            }
            let mut l = lamp.map_or(Lamp { name: "csp".into(), glow: Default::default() }, |li| lamps[li].clone());
            for c in csp_lamps.iter().filter(|c| c.takes(&nodes, &mat.name.display())) {
                l.glow.over(&c.glow);
            }
            if !l.glow.dark() {
                lamp = Some(lamps.iter().position(|o| *o == l).unwrap_or_else(|| {
                    lamps.push(l);
                    lamps.len() - 1
                }));
            }
        }
        let lamp = lamp
            .or_else(|| rim_of(i))
            .or_else(|| script_ref(i).map(|r| SCRIPT_BASE - r));
        let mref = match lamp {
            Some(li) => {
                if !lamp_mats.contains(&(mi.material_id, li)) {
                    lamp_mats.push((mi.material_id, li));
                }
                format!("{}{}", mat_path(&folder, &mat.name.display()), variant_suffix(li))
            }
            None => mat_path(&folder, &mat.name.display()),
        };
        let mirror = kn5scene::ancestor(&k, i, &|nm| mirror_names.iter().any(|m| m.eq_ignore_ascii_case(nm)))
            .and_then(|a| mirror_names.iter().position(|m| m.eq_ignore_ascii_case(&k.nodes[a].name.display())));
        let batches = match mirror {
            Some(mi) => mirror_sides(&mut md.indices, &md.positions).into_iter().map(|(kind, start, count)| {
                let batch = format!("AC1_MIRROR_{mi}_{kind}");
                if !mirrors.iter().any(|d| d.batch == batch) {
                    // aimed and as wide as EVO's (its MX-5: 12 / 20 / 20 deg)
                    let (fov, pitch) = if kind == 0 { (12.0, -1.0) } else { (20.0, 0.0) };
                    mirrors.push(crate::fxdata::MirrorDef { kind, batch: batch.clone(), fov, pitch, ..Default::default() });
                }
                Batch { name: batch, material: mref.clone(), start, count }
            }).collect(),
            None => vec![Batch { name: name.clone(), material: mref, start: 0, count: md.indices.len() as u32 }],
        };
        meshes.push(MeshEntry {
            name,
            vertices: nv as u32,
            batches,
            positions: Some(push(&mut blob, kn5scene::bytes_f32(&md.positions))),
            normals: Some(push(&mut blob, kn5scene::bytes_f32(&md.normals))),
            uvs: Some(push(&mut blob, kn5scene::bytes_f32(&md.uvs))),
            tangents: Some(push(&mut blob, kn5scene::bytes_f32(&md.tangents))),
            bone_idx: Some(push(&mut blob, kn5scene::bytes_f32(&bidx))),
            bone_wgt: Some(push(&mut blob, kn5scene::bytes_f32(&bwgt))),
            indices: Some(push(&mut blob, kn5scene::bytes_u32(&md.indices))),
            xforms: Vec::new(),
            facing: 0,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: None,
            uv1: None,
        });
    }

    // ---- digital instruments (instruments.rs): one quad per screen, its
    // page blended over the screen beneath ----
    let mut dash_pages: Vec<crate::dash::Page> = Vec::new();
    let mut dash_mats: Vec<crate::asset::MaterialEntry> = Vec::new();
    {
        let mut font_cache = Vec::new();
        for s in &screens {
            let Some(pi) = k.nodes.iter().position(|n| n.name.display().eq_ignore_ascii_case(&s.parent)) else {
                println!("ac1 car {folder}: display parent {} not in the kn5", s.parent);
                continue;
            };
            let Some((w, h, quads, mut page)) = super::instruments::layout(dir, s, &mut font_cache) else { continue };
            let pw = glam::Mat4::from_cols_array(&world[pi]);
            let mut bone = 0usize;
            let mut p = Some(pi);
            while let Some(x) = p {
                if let Some(&b) = node_bone.get(&x) {
                    bone = b;
                    break;
                }
                p = k.nodes[x].parent;
            }
            let (mut positions, mut normals, mut uvs, mut tangents, mut indices) = (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
            for (q, r) in &quads {
                let corners: Vec<glam::Vec3> = q.iter().map(|c| pw.transform_point3(glam::Vec3::from(*c))).collect();
                let n = (corners[1] - corners[0]).cross(corners[3] - corners[0]).normalize_or_zero();
                let t = (corners[1] - corners[0]).normalize_or_zero();
                let b = (positions.len() / 3) as u32;
                positions.extend(corners.iter().flat_map(|c| c.to_array()));
                normals.extend((0..4).flat_map(|_| n.to_array()));
                uvs.extend([r[0], r[1], r[2], r[1], r[2], r[3], r[0], r[3]]);
                tangents.extend((0..4).flat_map(|_| [t.x, t.y, t.z, 1.0]));
                // both faces
                indices.extend([0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2].map(|i| b + i));
            }
            let nv = positions.len() / 3;
            let bidx: Vec<f32> = (0..nv).flat_map(|_| [bone as f32, 0.0, 0.0, 0.0]).collect();
            let bwgt: Vec<f32> = (0..nv).flat_map(|_| [1.0f32, 0.0, 0.0, 0.0]).collect();
            let di = dash_pages.len();
            let name = format!("ac1_display_{di}");
            let mpath = mat_path(&folder, &format!("__ac1_display_{di}"));
            // the page's images: the fonts, then the RPM_GRAPH textures
            let mut images = Vec::new();
            for f in &page.fonts {
                page.font_img.push(images.len());
                images.push(crate::dash::Image::Rgba(f.w, f.h, f.rgba.clone()));
            }
            for (ii, it) in page.items.iter().enumerate() {
                for (j, t) in it.tex.iter().enumerate() {
                    let Some(t) = t else { continue };
                    let cands = [dir.join("texture").join(t), dir.join(t)];
                    if let Some((iw, ih, px)) = cands.iter().find_map(|p| std::fs::read(p).ok()).and_then(|b| crate::dash::decode_png(&b)) {
                        page.tex_of[ii][j] = Some(images.len());
                        images.push(crate::dash::Image::Rgba(iw, ih, std::sync::Arc::new(px)));
                    }
                }
            }
            println!("ac1 car {folder}: display {} - {} item(s), {w}x{h} page, {:.0} x {:.0} mm", s.parent, s.items.len(),
                w as f32 / page.ppm * 1000.0, h as f32 / page.ppm * 1000.0);
            let norm = page.norm;
            meshes.push(MeshEntry {
                name: name.clone(),
                vertices: nv as u32,
                batches: vec![Batch { name, material: mpath.clone(), start: 0, count: indices.len() as u32 }],
                positions: Some(push(&mut blob, kn5scene::bytes_f32(&positions))),
                normals: Some(push(&mut blob, kn5scene::bytes_f32(&normals))),
                uvs: Some(push(&mut blob, kn5scene::bytes_f32(&uvs))),
                tangents: Some(push(&mut blob, kn5scene::bytes_f32(&tangents))),
                bone_idx: Some(push(&mut blob, kn5scene::bytes_f32(&bidx))),
                bone_wgt: Some(push(&mut blob, kn5scene::bytes_f32(&bwgt))),
                indices: Some(push(&mut blob, kn5scene::bytes_u32(&indices))),
                xforms: Vec::new(),
                facing: 0,
                lod: None,
                lod_fade: [0.0; 4],
                shadow_mesh: None,
                colors: None,
                uv1: None,
            });
            let mut params = HashMap::new();
            params.insert("blendMode".to_string(), 1.0);
            params.insert("ac1F0".to_string(), 1.0);
            params.insert("Reflectance".to_string(), 0.0);
            let mut colors = HashMap::new();
            colors.insert("Basecolor".to_string(), vec![0.0, 0.0, 0.0, 1.0]);
            colors.insert("ac1Overlay".to_string(), vec![norm, 1.0, 0.0, 1.0]);
            dash_mats.push(crate::asset::MaterialEntry {
                file: format!("__ac1_display_{di}.material"),
                path: mpath.clone(),
                shader: Some("ac1_overlay".into()),
                slots: HashMap::new(),
                params,
                colors,
            });
            dash_pages.push(crate::dash::Page::ac1(mpath, w, h, images, page));
        }
    }

    // ---- the driver's meshes: posed in his seat, skinned to his bones ----
    if crate::envc::var_os("EVOVIEW_AC1_DRIVER_LOG").is_some() {
        let ci = data_file(dir, "car.ini").unwrap_or_default();
        let st = k.nodes.iter().position(|n| n.name.display().eq_ignore_ascii_case("STEER_HR")).map(|i| [world[i][12], world[i][13], world[i][14]]);
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for (i, n) in k.nodes.iter().enumerate() {
            if n.mesh.is_some() && shown[i] {
                for a in 0..3 {
                    lo[a] = lo[a].min(world[i][12 + a]);
                    hi[a] = hi[a].max(world[i][12 + a]);
                }
            }
        }
        println!("  car: DRIVEREYES {:?} GRAPHICS_OFFSET {:?} STEER_HR {st:?} mesh origins {lo:.2?} .. {hi:.2?}",
            ini_get(&ci, "GRAPHICS", "DRIVEREYES"), ini_get(&ci, "BASIC", "GRAPHICS_OFFSET"));
    }
    let mut drv_mats: Vec<u32> = Vec::new();
    if let Some(d) = driver.as_ref() {
        let dfolder = format!("{folder}/driver");
        match d.kn5.reader() {
            Ok(mut dr) => {
                let shown_d: Vec<bool> = {
                    let mut s: Vec<bool> = Vec::with_capacity(d.kn5.nodes.len());
                    for n in &d.kn5.nodes {
                        let parent_ok = n.parent.map_or(true, |p| s.get(p).copied().unwrap_or(true));
                        let mesh_ok = n.mesh.as_ref().map_or(true, |m| m.is_visible && m.is_renderable);
                        s.push(parent_ok && n.active && mesh_ok && !d.hidden[s.len()]);
                    }
                    s
                };
                let mut tris = 0usize;
                for (i, n) in d.kn5.nodes.iter().enumerate() {
                    let Some(mi) = n.mesh.as_ref() else { continue };
                    if !shown_d[i] || mi.index_count == 0 || mi.vertex_count == 0 {
                        continue;
                    }
                    let Some(mat) = d.kn5.materials.get(mi.material_id as usize) else { continue };
                    let (md, wts) = match super::driver::mesh_data(d, &mut dr, i, mi) {
                        Ok(m) if !m.0.indices.is_empty() => m,
                        Ok(_) => continue,
                        Err(e) => {
                            eprintln!("ac1 driver: mesh {}: {e}", n.name);
                            continue;
                        }
                    };
                    let nv = md.verts();
                    tris += md.indices.len() / 3;
                    if crate::envc::var_os("EVOVIEW_AC1_DRIVER_LOG").is_some() {
                        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
                        for p in md.positions.chunks_exact(3) {
                            for a in 0..3 {
                                lo[a] = lo[a].min(p[a]);
                                hi[a] = hi[a].max(p[a]);
                            }
                        }
                        println!("  driver mesh {} {:?} {} verts, {} bones: {lo:.2?} .. {hi:.2?}", n.name, n.class, nv, mi.bones.len());
                    }
                    if !drv_mats.contains(&mi.material_id) {
                        drv_mats.push(mi.material_id);
                    }
                    let name = format!("{}{}", if d.head[i] { crate::driver::HEAD_PREFIX } else { crate::driver::PREFIX }, n.name);
                    let (bidx, bwgt): (Vec<f32>, Vec<f32>) = match drv_bone.as_ref() {
                        Some(db) => (
                            wts.iter().flat_map(|w| w.map(|(nd, _)| db[nd] as f32)).collect(),
                            wts.iter().flat_map(|w| w.map(|(_, x)| x)).collect(),
                        ),
                        None => ((0..nv).flat_map(|_| [0.0f32; 4]).collect(), (0..nv).flat_map(|_| [1.0f32, 0.0, 0.0, 0.0]).collect()),
                    };
                    meshes.push(MeshEntry {
                        name: name.clone(),
                        vertices: nv as u32,
                        batches: vec![Batch { name, material: mat_path(&dfolder, &format!("driver_{}", mat.name.display())), start: 0, count: md.indices.len() as u32 }],
                        positions: Some(push(&mut blob, kn5scene::bytes_f32(&md.positions))),
                        normals: Some(push(&mut blob, kn5scene::bytes_f32(&md.normals))),
                        uvs: Some(push(&mut blob, kn5scene::bytes_f32(&md.uvs))),
                        tangents: Some(push(&mut blob, kn5scene::bytes_f32(&md.tangents))),
                        bone_idx: Some(push(&mut blob, kn5scene::bytes_f32(&bidx))),
                        bone_wgt: Some(push(&mut blob, kn5scene::bytes_f32(&bwgt))),
                        indices: Some(push(&mut blob, kn5scene::bytes_u32(&md.indices))),
                        xforms: Vec::new(),
                        facing: 0,
                        lod: None,
                        lod_fade: [0.0; 4],
                        shadow_mesh: None,
                        colors: None,
                        uv1: None,
                    });
                }
                println!("ac1 car {folder}: driver {} ({tris} triangles)", d.path.file_name().unwrap_or_default().to_string_lossy());
            }
            Err(e) => eprintln!("ac1 driver: {}: {e}", d.path.display()),
        }
    }

    // ---- materials and their textures ----
    let mut texs = Textures::new();
    texs.add_kn5(0, &k);
    if let Some(d) = driver.as_ref() {
        texs.add_kn5(1, &d.kn5);
    }
    if let Some(s) = skin.as_ref() {
        texs.add_folder(s);
    }
    // the exhaust flames' sprites (flames.rs), after the car's own files
    let mut flames = super::flames::Flames::read(dir);
    if let Some(f) = flames.as_mut() {
        f.pitch = pitch.to_radians();
        texs.add_folder(&dir.join("texture/flames"));
    }
    let wanted: Vec<String> = {
        let mut w: Vec<String> = used_mats.iter()
            .filter_map(|&m| k.materials.get(m as usize))
            .flat_map(|m| m.textures.iter().map(|t| t.texture.display().to_lowercase()))
            .collect();
        if let Some(d) = driver.as_ref() {
            w.extend(drv_mats.iter().filter_map(|&m| d.kn5.materials.get(m as usize))
                .flat_map(|m| m.textures.iter().map(|t| t.texture.display().to_lowercase())));
        }
        w.extend(flames.iter().flat_map(|f| f.textures.iter().flatten().cloned()));
        w.sort();
        w.dedup();
        w
    };
    let mut textures = Vec::new();
    let mut tex_src = Vec::new();
    let tag = format!("ac1:{folder}/{}", skin.as_ref().and_then(|s| s.file_name()).map_or(String::new(), |n| n.to_string_lossy().into_owned()));
    let max_dim = crate::envc::var("EVOVIEW_AC1_TEX_MAX").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(0);
    let kn5_paths: Vec<PathBuf> = std::iter::once(kpath.clone()).chain(driver.as_ref().map(|d| d.path.clone())).collect();
    kn5scene::load_textures(&mut texs, &wanted, &kn5_paths, max_dim, &tag,
        &mut |d: Vec<u8>| push(&mut blob, &d), &mut textures, &mut tex_src);
    if !texs.missing.is_empty() {
        println!("ac1: {} texture(s) not found: {}", texs.missing.len(), texs.missing.join(", "));
    }
    let mut materials = Vec::new();
    for &mi in &used_mats {
        let m = &k.materials[mi as usize];
        let mut lookup = |n: &str| texs.by_name.get(&n.to_lowercase()).copied();
        let mut e = super::material::map(m, &mat_path(&folder, &m.name.display()), &mut lookup, super::material::For::Car);
        // a material only the cockpit uses is a cabin surface whatever its
        // name (aw_nissan_silvia_specr_sp_alt's gauge faces, "Material #146",
        // drew without the cabin fill: dark blue where AC1 is light grey)
        if cockpit_uses.contains(&mi) && !outside_uses.contains(&mi) {
            e.params.insert("ac1Cabin".into(), 1.0);
        }
        materials.push(e);
    }
    if let Some(d) = driver.as_ref() {
        let dfolder = format!("{folder}/driver");
        for &mi in &drv_mats {
            let m = &d.kn5.materials[mi as usize];
            let mut lookup = |n: &str| texs.by_name.get(&n.to_lowercase()).copied();
            // (a merged car binds by the file's base name: driver_ keeps
            // it apart from the car's own materials of the same name)
            let mut e = super::material::map(m, &mat_path(&dfolder, &format!("driver_{}", m.name.display())), &mut lookup, super::material::For::Car);
            e.file = format!("driver_{}.material", m.name.display());
            if crate::envc::var_os("EVOVIEW_AC1_DRIVER_LOG").is_some() {
                println!("  driver material {} shader {} blend {} alpha_tested {} -> {:?} slots {:?} params {:?}", m.name, m.shader, m.alpha_blend_mode, m.alpha_tested, e.shader, e.slots, e.params);
            }
            materials.push(e);
        }
    }
    materials.extend(dash_mats);
    for &(mi, li) in &lamp_mats {
        let m = &k.materials[mi as usize];
        let mut lookup = |n: &str| texs.by_name.get(&n.to_lowercase()).copied();
        let sfx = variant_suffix(li);
        let mut e = super::material::map(m, &format!("{}{sfx}", mat_path(&folder, &m.name.display())), &mut lookup, super::material::For::Car);
        // its own file name too: a merged car (replayscene.rs) binds by it
        e.file = format!("{}{sfx}.material", m.name.display());
        if li == RIM_BLUR || li == RIM_STATIC {
            e.params.insert("ac1RimBlur".into(), if li == RIM_BLUR { 1.0 } else { 2.0 });
            materials.push(e);
            continue;
        }
        if li <= SCRIPT_BASE && li > SCRIPT_BASE - crate::carfx::GLOWS {
            e.colors.remove("ac1Emissive");
            e.params.insert("ac1Script".into(), (SCRIPT_BASE - li) as f32);
            println!("ac1 car {folder}: the graphics script lights material {}", m.name.display());
            materials.push(e);
            continue;
        }
        if li > LED_BASE - 4096 {
            // an AC1 LED (instruments.rs): its EMISSIVE while on, or shown
            // only while on (lights.rs Class::Ac1Led)
            let d = &leds[LED_BASE - li];
            let x = (LED_BASE - li).min(crate::lights::AC1_LEDS - 1) as f32;
            let em = d.emissive.unwrap_or([0.0; 3]);
            e.colors.insert("ac1Led".into(), vec![em[0], em[1], em[2], x]);
            e.params.insert("ac1LedHide".into(), if d.hides() { 1.0 } else { 0.0 });
            // a hidden-when-off mesh glows with its own ksEmissive
            e.colors.remove("ac1Emissive");
            if d.hides() {
                if let Some(v) = m.property("ksEmissive").map(|p| p.value3).filter(|v| v.iter().any(|x| *x > 0.0)) {
                    e.colors.insert("ac1Led".into(), vec![v[0], v[1], v[2], x]);
                }
            }
            materials.push(e);
            continue;
        }
        let l = &lamps[li];
        for (key, c) in ["ac1LightColor", "ac1BrakeColor", "ac1HighColor", "ac1LeftColor", "ac1RightColor", "ac1ReverseColor"].into_iter()
            .zip([l.glow.light, l.glow.brake, l.glow.high, l.glow.left, l.glow.right, l.glow.reverse]) {
            if let Some(c) = c {
                e.colors.insert(key.into(), vec![c[0], c[1], c[2], 1.0]);
            }
        }
        materials.push(e);
    }
    if !lamps.is_empty() {
        let unmatched: Vec<&str> = lamps[..ini_lamps].iter()
            .filter(|l| !lamp_mats.iter().any(|m| lamps.get(m.1).is_some_and(|o| o.name == l.name))).map(|l| l.name.as_str()).collect();
        println!("ac1 car {folder}: {ini_lamps} lamp(s) from lights.ini, {} from CSP's config, on {} material(s){}", csp_lamps.len(),
            lamp_mats.iter().filter(|m| m.1 < lamps.len()).count(),
            if unmatched.is_empty() { String::new() } else { format!("; no drawn mesh: {}", unmatched.join(", ")) });
    }

    let mut skeleton = Skeleton::build(bones);
    let mut rig = crate::carrig::Rig::build(vfs, &skeleton, &meshes, &blob);
    for nd in &needles {
        let bone_name = format!("NEEDLE_{}", nd.node.to_ascii_uppercase());
        if let Some(&b) = skeleton.index.get(&bone_name) {
            rig.needles.push(crate::carrig::Needle { gauge: nd.gauge, bone_name, bone: Some(b), axis: 2, lut: nd.lut.clone() });
            println!("ac1 car {folder}: needle {} ({:?}) {:?}", nd.node, nd.gauge, nd.lut.iter().map(|(v, d)| format!("{v}={d:.0}")).collect::<Vec<_>>());
        }
    }
    for c in &wing_clips {
        let tracks: Vec<crate::load::Track> = c.tracks.iter().filter_map(|(node, frames)| {
            let bone = [format!("{WING_BONE}{node}"), format!("NEEDLE_{node}"), node.clone()].into_iter().find(|b| wing_under.contains_key(b))?;
            let under = &wing_under[&bone];
            Some(crate::load::Track { frames: frames.iter().map(|f| kn5scene::mul(f, under)).collect(), bone })
        }).collect();
        println!("ac1 car {folder}: {} moves {} part(s) by wing {} at {} .. {} deg", c.file, tracks.len(), c.drive.wing, c.drive.min, c.drive.max);
        if let Some(frames) = tracks.iter().map(|t| t.frames.len()).max() {
            rig.push_wing_slot(c.drive, crate::load::Animation { name: c.file.clone(), fps: 30.0, tracks, frames }, &skeleton);
        }
    }
    // the driver's hands on the wheel: steer.ksanim as the DrvSteer slot
    if let (Some(d), Some(_)) = (driver.as_ref(), drv_bone.as_ref()) {
        if let Some(a) = d.steer_anim() {
            rig.push_driver_slot(crate::carrig::Kind::DrvSteer, a, &skeleton, d.steer_lock);
        }
        // EVOVIEW_AC1_DRIVER_LOG: does the left hand go round with the rim?
        let hand = skeleton.index.iter().find(|(k, _)| k.to_ascii_uppercase().ends_with("RIG_HAND_L")).map(|(_, v)| *v);
        if let (true, Some(h), Some(sb)) = (crate::envc::var_os("EVOVIEW_AC1_DRIVER_LOG").is_some(), hand, rig.steer_bone) {
            let rest_h = {
                let mut m = kn5scene::ID;
                let mut b = Some(h);
                while let Some(bi) = b {
                    m = kn5scene::mul(&m, &skeleton.bones[bi].local);
                    b = skeleton.bones[bi].parent;
                }
                glam::Vec3::new(m[12], m[13], m[14])
            };
            for deg in [-90.0f32, -30.0, 0.0, 30.0, 90.0] {
                let mut inp = crate::carrig::Inputs::rest(rig.slots.len());
                inp.wheel_deg = deg;
                let sk = rig.pose(&inp);
                let hp = glam::Mat4::from_cols_array(&sk[h]).transform_point3(rest_h);
                let rp = glam::Mat4::from_cols_array(&sk[sb]).transform_point3(rest_h);
                println!("  steer {deg:+.0} deg: hand {:.3?} rim point {:.3?} gap {:.3} m", hp.to_array(), rp.to_array(), (hp - rp).length());
            }
        }
    }
    skeleton.rig = Some(Box::new(rig));
    let mut car = Car::from_parts(meshes, textures, materials, blob);
    car.tex_src = tex_src;
    car.env = crate::load::studio_env(vfs);
    car.brdf = crate::load::brdf_lut(vfs);
    // the cockpit camera at the driver's eyes (car.ini [GRAPHICS] DRIVEREYES)
    let mut fx = crate::fxdata::CarFx::default();
    if let Some(e) = data_file(dir, "car.ini").and_then(|t| ini_get(&t, "GRAPHICS", "DRIVEREYES")) {
        let mut v: Vec<f32> = e.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        if v.len() == 3 {
            // the wheel as the model has it, before the pitch
            let wheel = ["STEER_HR", "STEER_LR"].iter().find_map(|w| k.nodes.iter().position(|n| n.name.display().eq_ignore_ascii_case(w)))
                .map(|i| glam::Vec3::new(world[i][12], world[i][13], world[i][14]));
            let unpitched = glam::Mat4::from_rotation_x(-pitch.to_radians());
            let e = wheel.map(|w| eyes_at_wheel(glam::Vec3::new(v[0], v[1], v[2]), unpitched.transform_point3(w)));
            if let Some(e) = e.filter(|e| (e.x - v[0]).abs() + (e.y - v[1]).abs() + (e.z - v[2]).abs() > 1e-3) {
                println!("ac1 car {folder}: the driver's eyes at {v:?} are not behind the steering wheel - moved to {e:.2}");
                v = e.to_array().to_vec();
            }
            let p = glam::Mat4::from_rotation_x(pitch.to_radians()).transform_point3(glam::Vec3::new(v[0], v[1], v[2]));
            v = vec![p.x, p.y, p.z];
            fx.actor.cockpit_cam = Some(([v[0], v[1], v[2]], [0.0, 180.0, 0.0]));
            fx.actor.cameras.push(crate::fxdata::CarCam { name: "cockpit".into(), pos: [v[0], v[1], v[2]], rot: [0.0, 180.0, 0.0], fov: 56.0, mode: 1, drivable: true });
        }
    }
    // the brake discs' glow by temperature (lights.rs disc_glow): a steel
    // glow ramp - none below ~450 C, dull red, orange, yellow by 1100 C
    let ramp = |pts: &[(f32, f32)]| crate::fxdata::Curve(pts.to_vec());
    fx.shading.disc_curve = vec![
        ramp(&[(450.0, 0.5), (700.0, 1.0), (1100.0, 1.0)]),
        ramp(&[(450.0, 0.03), (700.0, 0.16), (900.0, 0.32), (1100.0, 0.55)]),
        ramp(&[(450.0, 0.0), (800.0, 0.02), (1100.0, 0.18)]),
        ramp(&[(420.0, 0.0), (550.0, 0.4), (700.0, 1.6), (900.0, 4.0), (1100.0, 6.0)]),
    ];
    fx.shading.disc_emissive_mult = 100.0;
    // the tyres' blurred tread from 15 km/h, all of it by 60 (fx_block)
    fx.shading.tyre_min_blur_speed = 15.0;
    fx.shading.tyre_max_blur_speed = 60.0;
    fx.dash = dash_pages;
    if !mirrors.is_empty() {
        println!("ac1 car {folder}: {} mirror(s)", mirrors.len());
    }
    fx.actor.mirrors = mirrors;
    if !leds.is_empty() {
        println!("ac1 car {folder}: {} LED(s) / bar step(s) ({} shown only while on)", leds.len(), leds.iter().filter(|l| l.hides()).count());
    }
    fx.ac1_leds = leds;
    if let Some(mut f) = flames {
        f.defs(&mut fx.emitter_defs, &|n| texs.by_name.get(n).copied());
        println!("ac1 car {folder}: {} exhaust flame(s)", f.pipes());
        fx.flames = Some(f);
    }
    if let Some((s, c)) = script {
        crate::particles::script_emitters(&mut fx, &c.smokes);
        fx.script = Some(s);
    }
    car.fx = Some(Box::new(fx));
    println!("ac1 car {folder}: {} mesh(es), {} bone(s), {} material(s), {} texture(s) in {:.2}s",
        car.meshes.len(), skeleton.bones.len(), car.materials.len(), car.textures.len(), t0.elapsed().as_secs_f32());
    Ok(Loaded { car, skeleton, animations: Vec::new() })
}

/// Material variants past the lamps: the blurred rim / the plain rim.
const RIM_BLUR: usize = usize::MAX;
const RIM_STATIC: usize = usize::MAX - 1;
/// LED variants count down from here (`LED_BASE - led index`)
const LED_BASE: usize = usize::MAX - 2;
/// Variants the graphics script lights count down from here
const SCRIPT_BASE: usize = LED_BASE - 8192;

/// The sides a mirror mesh is on (0 centre, 1 left, 2 right; +x is the car's
/// left), as (side, first index, count). A mesh across the car (a mod's three
/// mirrors in one) has its triangles sorted by side.
fn mirror_sides(idx: &mut Vec<u32>, pos: &[f32]) -> Vec<(u32, u32, u32)> {
    let x = |i: u32| pos.get(i as usize * 3).copied().unwrap_or(0.0);
    let (lo, hi) = idx.iter().fold((f32::MAX, f32::MIN), |(a, b), &i| (a.min(x(i)), b.max(x(i))));
    let side = |x: f32| if x > 0.45 { 1 } else if x < -0.45 { 2 } else { 0 };
    if hi - lo < 0.9 {
        return vec![(side((lo + hi) * 0.5), 0, idx.len() as u32)];
    }
    let mut parts: [Vec<u32>; 3] = Default::default();
    for t in idx.chunks_exact(3) {
        parts[side((x(t[0]) + x(t[1]) + x(t[2])) / 3.0) as usize].extend_from_slice(t);
    }
    *idx = parts.concat();
    let mut at = 0;
    let mut out = Vec::new();
    for (k, p) in parts.iter().enumerate().filter(|(_, p)| !p.is_empty()) {
        out.push((k as u32, at, p.len() as u32));
        at += p.len() as u32;
    }
    out
}

fn variant_suffix(v: usize) -> String {
    match v {
        RIM_BLUR => "#rimblur".into(),
        RIM_STATIC => "#rimstatic".into(),
        li if li > LED_BASE - 4096 => format!("#led{}", LED_BASE - li),
        li if li > SCRIPT_BASE - 64 => format!("#script{}", SCRIPT_BASE - li),
        li => format!("#lamp{li}"),
    }
}

/// One lamp of lights.ini: the node it lights, its colour with the lamps
/// on ([LIGHT_n]'s COLOR, or [BRAKE_n]'s OFF_COLOR: the tail lamp) and when
/// braking ([BRAKE_n]'s COLOR). A node in both keeps both.
#[derive(Clone, Debug, PartialEq)]
pub struct Lamp {
    pub name: String,
    pub glow: super::csplamps::Glow,
}

pub fn lamp_list(text: &str) -> Vec<Lamp> {
    let ini = super::ini::Ini::parse(text.as_bytes());
    let mut out: Vec<Lamp> = Vec::new();
    for sec in ini.sections() {
        let brake = sec.to_ascii_uppercase().starts_with("BRAKE_");
        if !brake && !sec.to_ascii_uppercase().starts_with("LIGHT_") {
            continue;
        }
        let Some(name) = ini.get(sec, "NAME").map(str::trim).filter(|n| !n.is_empty()) else { continue };
        let Some(c) = ini.vec3(sec, "COLOR").filter(|c| c.iter().any(|v| *v > 0.0)) else { continue };
        let i = match out.iter().position(|l| l.name.eq_ignore_ascii_case(name)) {
            Some(i) => i,
            None => {
                out.push(Lamp { name: name.to_string(), glow: Default::default() });
                out.len() - 1
            }
        };
        if brake {
            out[i].glow.brake = Some(c);
            // the pedal up, the lamps on. ⚠ It was not read: the tail lamps
            // of most cars never lit
            if out[i].glow.light.is_none() {
                out[i].glow.light = ini.vec3(sec, "OFF_COLOR").filter(|c| c.iter().any(|v| *v > 0.0));
            }
        } else {
            out[i].glow.light = Some(c);
        }
    }
    out
}

/// `--ac1-lamps [part of a name...]`: per car, how many of its lights.ini
/// lamps have a mesh that is drawn, which have none, and the drawn meshes
/// each switch lights with CSP's config added.
pub fn lamp_check(names: &[String]) {
    let Some(cars) = super::install().map(|d| d.join("content").join("cars")) else { return };
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(cars).into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect();
    dirs.sort();
    for d in dirs {
        let folder = d.file_name().unwrap_or_default().to_string_lossy().to_lowercase();
        if !names.is_empty() && !names.iter().any(|n| folder.contains(&n.to_lowercase())) {
            continue;
        }
        let Some(text) = data_file(&d, "lights.ini") else {
            println!("LAMPS {folder} no lights.ini");
            continue;
        };
        let lamps = lamp_list(&text);
        let k = match main_kn5(&d).ok_or_else(|| "no kn5".to_string()).and_then(|p| super::kn5dec::open(&p, false)) {
            Ok(k) => k,
            Err(e) => {
                println!("LAMPS {folder} {e}");
                continue;
            }
        };
        let lit: Vec<bool> = lamps.iter().map(|l| k.nodes.iter().enumerate().any(|(i, n)| n.mesh.as_ref().is_some_and(|m| m.is_visible && m.is_renderable && m.index_count > 0)
            && kn5scene::ancestor(&k, i, &|nm| nm.eq_ignore_ascii_case(&l.name)).is_some())).collect();
        let count = |f: &dyn Fn(&Lamp) -> bool| (lamps.iter().filter(|l| f(l)).count(), lamps.iter().zip(&lit).filter(|(l, y)| f(l) && **y).count());
        let (b, bm) = count(&|l| l.glow.brake.is_some());
        let (t, tm) = count(&|l| l.glow.brake.is_some() && l.glow.light.is_some());
        let (h, hm) = count(&|l| l.glow.brake.is_none());
        let csp = super::csplamps::lamps(&d);
        let mut n = [0usize; 6];
        for (i, nd) in k.nodes.iter().enumerate() {
            let Some(m) = nd.mesh.as_ref().filter(|m| m.is_visible && m.is_renderable && m.index_count > 0) else { continue };
            let mut nodes = Vec::new();
            let mut p = Some(i);
            while let Some(pi) = p {
                nodes.push(k.nodes[pi].name.display().into_owned());
                p = k.nodes[pi].parent;
            }
            let mut g = nodes.iter().find_map(|n| lamps.iter().find(|l| l.name.eq_ignore_ascii_case(n))).map(|l| l.glow.clone()).unwrap_or_default();
            let mat = k.materials.get(m.material_id as usize).map(|m| m.name.display().into_owned()).unwrap_or_default();
            csp.iter().filter(|c| c.takes(&nodes, &mat)).for_each(|c| g.over(&c.glow));
            for (n, c) in n.iter_mut().zip([g.light, g.brake, g.high, g.left, g.right, g.reverse]) {
                *n += c.is_some() as usize;
            }
        }
        let miss: Vec<&str> = lamps.iter().zip(&lit).filter(|(_, y)| !**y).map(|(l, _)| l.name.as_str()).collect();
        println!("LAMPS {folder} brake {bm}/{b} tail {tm}/{t} light {hm}/{h} missing {miss:?} meshes light {} brake {} high {} left {} right {} reverse {}", n[0], n[1], n[2], n[3], n[4], n[5]);
    }
}

/// One needle of analog_instruments.ini: the node it turns about its own
/// Z, by ZERO + STEP x value degrees (rpm, km/h, bar ...).
#[derive(Clone, Debug)]
pub struct Ac1Needle {
    pub node: String,
    pub gauge: crate::carrig::Gauge,
    pub lut: Vec<(f32, f32)>,
}

pub fn needle_list(text: &str) -> Vec<Ac1Needle> {
    use crate::carrig::Gauge;
    let ini = super::ini::Ini::parse(text.as_bytes());
    let mut out = Vec::new();
    for sec in ini.sections() {
        // (gauge, the value range the line spans)
        let (gauge, top) = match sec.to_ascii_uppercase().as_str() {
            "RPM_INDICATOR" => (Gauge::Rpm, 20000.0),
            "SPEED_INDICATOR" => (Gauge::Speed, 500.0),
            "TURBO_INDICATOR" => (Gauge::Turbo, 5.0),
            "FUEL_INDICATOR" => (Gauge::Fuel, 200.0),
            "WATER_TEMP_INDICATOR" | "TEMP_INDICATOR" => (Gauge::WaterTemp, 200.0),
            "OIL_TEMP_INDICATOR" => (Gauge::OilTemp, 200.0),
            _ => continue,
        };
        let Some(node) = ini.get(sec, "OBJECT_NAME").map(str::trim).filter(|n| !n.is_empty()) else { continue };
        let zero = ini.f32_or(sec, "ZERO", 0.0);
        let step = ini.f32_or(sec, "STEP", 0.0);
        let lo = ini.f32_or(sec, "MIN_VALUE", 0.0).max(0.0);
        out.push(Ac1Needle { node: node.to_string(), gauge, lut: vec![(lo, zero + step * lo), (top, zero + step * top)] });
    }
    out
}

/// The reference a car's batches use for one of its materials.
fn mat_path(folder: &str, mat: &str) -> String {
    format!("ac1/{folder}/{mat}").to_lowercase()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eyes_sit_behind_the_wheel() {
        let v = glam::Vec3::new;
        // ks_mazda_mx5_nd, abarth500: as the car has them
        for (e, w) in [(v(0.341, 1.019, -0.434), v(0.343, 0.76, 0.022)), (v(0.331, 1.191, -0.49), v(0.331, 0.948, -0.024))] {
            assert_eq!(eyes_at_wheel(e, w), e);
        }
        // the E36's are on the roof, the GR86's over the passenger seat
        for (e, w) in [(v(0.405, 1.153, -0.237), v(0.35, 0.661, 0.221)), (v(0.371, 0.986, -0.33), v(-0.4, 0.863, 0.044))] {
            assert_eq!(eyes_at_wheel(e, w), w + v(0.0, 0.26, -0.48));
        }
    }

    #[test]
    fn bone_names() {
        assert_eq!(bone_name("WHEEL_LF", true).as_deref(), Some("WHEEL_LF"));
        assert_eq!(bone_name("Susp_rr", true).as_deref(), Some("SUSP_RR"));
        assert_eq!(bone_name("DISC_RF", true).as_deref(), Some("DISC_RF"));
        assert_eq!(bone_name("WHEEL_XX", true), None);
        assert_eq!(bone_name("STEER_HR", true).as_deref(), Some("STEER_BASE"));
        assert_eq!(bone_name("STEER_LR", true), None);
        assert_eq!(bone_name("STEER_LR", false).as_deref(), Some("STEER_BASE"));
        assert_eq!(bone_name("GEO_Chassis", true), None);
    }

    #[test]
    fn mirrors_by_side() {
        // one glass on the left door; then three glasses in one mesh
        let pos: Vec<f32> = [0.8f32, 0.9, 0.85, -0.1, 0.1, 0.0, -0.8, -0.9, -0.85].iter().flat_map(|x| [*x, 1.0, 0.0]).collect();
        let mut one = vec![0, 1, 2];
        assert_eq!(mirror_sides(&mut one, &pos), [(1, 0, 3)]);
        let mut all = vec![6, 7, 8, 0, 1, 2, 3, 4, 5];
        assert_eq!(mirror_sides(&mut all, &pos), [(0, 0, 3), (1, 3, 3), (2, 6, 3)]);
        assert_eq!(all, [3, 4, 5, 0, 1, 2, 6, 7, 8]);
    }

    #[test]
    fn needles() {
        let t = "[RPM_INDICATOR]\nZERO=4.9\nSTEP=-0.0273\nOBJECT_NAME=ARROW_RPM\nMIN_VALUE=0\n[SPEED_INDICATOR]\nZERO=0\nSTEP=-1.2\nOBJECT_NAME=ARROW_SPEED\n[TURBO_INDICATOR]\nOBJECT_NAME=\n";
        let n = needle_list(t);
        assert_eq!(n.len(), 2);
        assert_eq!(n[0].node, "ARROW_RPM");
        assert_eq!(n[0].lut[0], (0.0, 4.9));
        assert!((n[1].lut[1].1 - -600.0).abs() < 1e-3);
    }

    #[test]
    fn lamps() {
        let t = "[BRAKE_0]\nNAME=Rear\nCOLOR=150,5,0\n[LIGHT_0]\nNAME=rear\nCOLOR=20,1,1\n[LIGHT_1]\nNAME=Head\nCOLOR=80, 80, 80\n[LIGHT_2]\nNAME=Off\nCOLOR=0,0,0\n";
        let l = lamp_list(t);
        assert_eq!(l.len(), 2);
        assert_eq!((l[0].name.as_str(), l[0].glow.light, l[0].glow.brake), ("Rear", Some([20.0, 1.0, 1.0]), Some([150.0, 5.0, 0.0])));
        assert_eq!((l[1].glow.light, l[1].glow.brake), (Some([80.0, 80.0, 80.0]), None));
        // the MX-5's tail lamp: the brake lamp with the pedal up
        let l = lamp_list("[BRAKE_1]\nNAME=REARLIGHT_1\nCOLOR=150,0,0\nOFF_COLOR=10,0,0\n");
        assert_eq!((l[0].glow.light, l[0].glow.brake), (Some([10.0, 0.0, 0.0]), Some([150.0, 0.0, 0.0])));
    }

    #[test]
    fn ini_values() {
        let t = "[HEADER]\nVERSION=2\n[GRAPHICS] ; eyes\nDRIVEREYES=0.33, 0.97 ,-0.30 ; m\n[LOD_0]\nFILE=a.kn5\n";
        assert_eq!(ini_get(t, "graphics", "DRIVEREYES").as_deref(), Some("0.33, 0.97 ,-0.30"));
        assert_eq!(ini_get(t, "LOD_0", "file").as_deref(), Some("a.kn5"));
        assert_eq!(ini_get(t, "LOD_1", "FILE"), None);
    }
}
