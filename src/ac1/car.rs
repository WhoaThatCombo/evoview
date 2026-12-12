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

/// The corner of a node under WHEEL_xx, if any.
fn wheel_corner(k: &Kn5, i: usize) -> Option<&'static str> {
    let w = kn5scene::ancestor(k, i, &|n| n.to_ascii_uppercase().starts_with("WHEEL_"))?;
    let n = k.nodes[w].name.display().to_ascii_uppercase();
    CORNERS.iter().copied().find(|c| n.ends_with(c))
}

/// Load the car whose folder `vfs` was opened on (load.rs routes here).
/// `vfs` also carries the EVO install's shared assets (studio cubemap, BRDF).
pub fn load(vfs: &mut Vfs, dir: &Path) -> Result<Loaded, String> {
    let t0 = std::time::Instant::now();
    let folder = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let kpath = main_kn5(dir).ok_or_else(|| format!("{}: no kn5 model", dir.display()))?;
    let k = Kn5::open(&kpath).map_err(|e| format!("{}: {e}", kpath.display()))?;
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
    let shown = kn5scene::shown(&k, &hide);
    let world = kn5scene::worlds(&k);

    // ---- the skeleton ----
    let mut bones: Vec<Bone> = vec![Bone { name: "CAR_BODY".into(), parent: None, local: kn5scene::ID }];
    let mut bone_world: Vec<M16> = vec![kn5scene::ID];
    // node -> its bone (kept nodes only)
    let mut node_bone: HashMap<usize, usize> = HashMap::new();
    for (i, n) in k.nodes.iter().enumerate() {
        if !shown[i] || kn5scene::is_mesh(n.class) {
            continue;
        }
        let Some(name) = bone_name(&n.name.display(), has_steer_hr) else { continue };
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
        bones.push(Bone { name, parent: Some(pb), local });
        bone_world.push(world[i]);
        node_bone.insert(i, bones.len() - 1);
    }
    // a hub per corner at the wheel centre: WHEEL / SUSP / DISC hang from it,
    // so the suspension and the steering move all three and only the wheel
    // and the disc spin
    for c in CORNERS {
        if bones.iter().any(|b| b.name == format!("HUB_{c}")) {
            continue;
        }
        let Some(wi) = bones.iter().position(|b| b.name == format!("WHEEL_{c}")) else { continue };
        let t = bone_world[wi];
        let mut hw = kn5scene::ID;
        hw[12] = t[12];
        hw[13] = t[13];
        hw[14] = t[14];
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
    for (i, n) in k.nodes.iter().enumerate() {
        let Some(mi) = n.mesh.as_ref() else { continue };
        if !shown[i] || mi.index_count == 0 || mi.vertex_count == 0 {
            continue;
        }
        let Some(mat) = k.materials.get(mi.material_id as usize) else { continue };
        let md = match kn5scene::mesh_data(&mut reader, mi, &world[i]) {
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
        meshes.push(MeshEntry {
            name: name.clone(),
            vertices: nv as u32,
            batches: vec![Batch { name, material: mat_path(&folder, &mat.name.display()), start: 0, count: md.indices.len() as u32 }],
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

    // ---- materials and their textures ----
    let mut texs = Textures::new();
    texs.add_kn5(0, &k);
    if let Some(s) = skin.as_ref() {
        texs.add_folder(s);
    }
    let wanted: Vec<String> = {
        let mut w: Vec<String> = used_mats.iter()
            .filter_map(|&m| k.materials.get(m as usize))
            .flat_map(|m| m.textures.iter().map(|t| t.texture.display().to_lowercase()))
            .collect();
        w.sort();
        w.dedup();
        w
    };
    let mut textures = Vec::new();
    let mut tex_src = Vec::new();
    let tag = format!("ac1:{folder}/{}", skin.as_ref().and_then(|s| s.file_name()).map_or(String::new(), |n| n.to_string_lossy().into_owned()));
    let max_dim = crate::envc::var("EVOVIEW_AC1_TEX_MAX").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(0);
    kn5scene::load_textures(&mut texs, &wanted, &[kpath.clone()], max_dim, &tag,
        &mut |d: Vec<u8>| push(&mut blob, &d), &mut textures, &mut tex_src);
    if !texs.missing.is_empty() {
        println!("ac1: {} texture(s) not found: {}", texs.missing.len(), texs.missing.join(", "));
    }
    let mut materials = Vec::new();
    for &mi in &used_mats {
        let m = &k.materials[mi as usize];
        let mut lookup = |n: &str| texs.by_name.get(&n.to_lowercase()).copied();
        materials.push(super::material::map(m, &mat_path(&folder, &m.name.display()), &mut lookup, super::material::For::Car));
    }

    let mut skeleton = Skeleton::build(bones);
    let rig = crate::carrig::Rig::build(vfs, &skeleton, &meshes, &blob);
    skeleton.rig = Some(Box::new(rig));
    let mut car = Car::from_parts(meshes, textures, materials, blob);
    car.tex_src = tex_src;
    car.env = crate::load::studio_env(vfs);
    car.brdf = crate::load::brdf_lut(vfs);
    // the cockpit camera at the driver's eyes (car.ini [GRAPHICS] DRIVEREYES)
    let mut fx = crate::fxdata::CarFx::default();
    if let Some(e) = data_file(dir, "car.ini").and_then(|t| ini_get(&t, "GRAPHICS", "DRIVEREYES")) {
        let v: Vec<f32> = e.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        if v.len() == 3 {
            fx.actor.cockpit_cam = Some(([v[0], v[1], v[2]], [0.0, 180.0, 0.0]));
            fx.actor.cameras.push(crate::fxdata::CarCam { name: "cockpit".into(), pos: [v[0], v[1], v[2]], rot: [0.0, 180.0, 0.0], fov: 56.0, mode: 1, drivable: true });
        }
    }
    car.fx = Some(Box::new(fx));
    println!("ac1 car {folder}: {} mesh(es), {} bone(s), {} material(s), {} texture(s) in {:.2}s",
        car.meshes.len(), skeleton.bones.len(), car.materials.len(), car.textures.len(), t0.elapsed().as_secs_f32());
    Ok(Loaded { car, skeleton, animations: Vec::new() })
}

/// The reference a car's batches use for one of its materials.
fn mat_path(folder: &str, mat: &str) -> String {
    format!("ac1/{folder}/{mat}").to_lowercase()
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn ini_values() {
        let t = "[HEADER]\nVERSION=2\n[GRAPHICS] ; eyes\nDRIVEREYES=0.33, 0.97 ,-0.30 ; m\n[LOD_0]\nFILE=a.kn5\n";
        assert_eq!(ini_get(t, "graphics", "DRIVEREYES").as_deref(), Some("0.33, 0.97 ,-0.30"));
        assert_eq!(ini_get(t, "LOD_0", "file").as_deref(), Some("a.kn5"));
        assert_eq!(ini_get(t, "LOD_1", "FILE"), None);
    }
}
