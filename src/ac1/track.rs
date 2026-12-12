// SPDX-License-Identifier: GPL-3.0-or-later

//! An AC1 track's look, from its folder as it is: every kn5 the layout's
//! models file lists (`models_<layout>.ini`, `models.ini`, or the lone
//! `<folder>.kn5`), at its position, through evoview's track pipeline.
//!
//! Hidden as the game hides them: inactive nodes (and all under them),
//! meshes marked invisible or not renderable (the physics surfaces
//! `1ROAD`, `1KERB` ..., AC_POBJECTs, camera-facing helpers), and the
//! marker boxes (AC_START_n, AC_PIT_n, AC_TIME_n ...). A mesh's LOD
//! range (lod in / lod out) goes to evoview's per-mesh LOD as it is.
//!
//! No sky, weather or lighting data is read: evoview's own track defaults
//! (sun, sky, haze) light it. The physics (collision, surfaces, pits, the
//! racing line) is not here either.

use super::kn5scene::{self, Textures, M16};
use crate::asset::{Batch, Car, MeshEntry};
use crate::load::{Loaded, Skeleton};
use rustyac_content::kn5::Kn5;
use rustyac_content::track_files::TrackFiles;
use std::path::{Path, PathBuf};

/// The game's marker objects (AC_START_n, AC_PIT_n, AC_TIME_n,
/// AC_HOTLAP_START_n, AC_AUDIO_*: boxes that only mark a place): never drawn.
/// The pit crew (AC_CREW_*) is real scenery.
pub fn is_marker(name: &str) -> bool {
    let u = name.to_ascii_uppercase();
    u.starts_with("AC_") && !u.starts_with("AC_CREW")
}

/// The layouts a track folder has (`models_<layout>.ini`), in name order.
pub fn layouts(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .map(|rd| {
            rd.flatten()
                .filter_map(|e| {
                    let n = e.file_name().to_string_lossy().to_lowercase();
                    n.strip_prefix("models_").and_then(|r| r.strip_suffix(".ini")).map(str::to_string)
                })
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}

/// The models of `folder[/layout]`. No layout given on a track that has only
/// layouts: the first of them (by name).
pub fn files(dir: &Path, layout: Option<&str>) -> Result<TrackFiles, String> {
    match layout {
        Some(l) => TrackFiles::find_lenient(dir, l),
        None => {
            let name = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            if dir.join("models.ini").is_file() || dir.join(format!("{name}.kn5")).is_file() {
                TrackFiles::find_lenient(dir, "")
            } else {
                let ls = layouts(dir);
                let first = ls.first().ok_or_else(|| format!("{}: no models.ini, no {name}.kn5, no layouts", dir.display()))?;
                println!("ac1 track {name}: no layout given; {first} (of {})", ls.join(", "));
                TrackFiles::find_lenient(dir, first)
            }
        }
    }
}

/// A models-file placement as a row-vector matrix: rotate (degrees, about X
/// then Y then Z, the file's order), then move.
pub fn placement(pos: [f32; 3], rot_deg: [f32; 3]) -> M16 {
    let r = glam::Mat4::from_euler(glam::EulerRot::ZYX, rot_deg[2].to_radians(), rot_deg[1].to_radians(), rot_deg[0].to_radians());
    let m = glam::Mat4::from_translation(glam::Vec3::from(pos)) * r;
    // glam's column-major array is the row-vector matrix row-major
    m.to_cols_array()
}

/// Load `ac1:<folder>[/<layout>]`'s scenery.
pub fn load(folder: &str, layout: Option<&str>) -> Result<Loaded, String> {
    let t0 = std::time::Instant::now();
    let dir = super::track_dir(folder).ok_or_else(|| format!("ac1 track {folder}: not in the AC1 install"))?;
    let tf = files(&dir, layout)?;
    let tag = if tf.layout.is_empty() { folder.to_string() } else { format!("{folder}/{}", tf.layout) };
    let max_dim = crate::envc::var("EVOVIEW_AC1_TEX_MAX").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(0);

    let mut blob: Vec<u8> = Vec::new();
    let push = |blob: &mut Vec<u8>, data: &[u8]| -> [u64; 2] {
        let off = blob.len() as u64;
        blob.extend_from_slice(data);
        while blob.len() % 4 != 0 {
            blob.push(0);
        }
        [off, data.len() as u64]
    };
    let mut meshes: Vec<MeshEntry> = Vec::new();
    let mut kn5s: Vec<(PathBuf, Kn5)> = Vec::new();
    // (kn5 index, material index, its reference)
    let mut used: Vec<(usize, usize, String)> = Vec::new();
    let mut hidden = 0usize;
    let mut phys = PhysMesh::default();
    for model in &tf.models {
        if !model.file.is_file() {
            println!("ac1 track {tag}: {} is missing", model.file.display());
            continue;
        }
        let k = match Kn5::open(&model.file) {
            Ok(k) => k,
            Err(e) => {
                println!("ac1 track {tag}: {}: {e}", model.file.display());
                continue;
            }
        };
        let ki = kn5s.len();
        let stem = model.file.file_stem().map(|s| s.to_string_lossy().to_lowercase()).unwrap_or_default();
        let place = placement(model.position, model.rotation);
        let shown = kn5scene::shown(&k, &|i| is_marker(&k.nodes[i].name.display()));
        let world = kn5scene::worlds(&k);
        let mut reader = k.reader().map_err(|e| format!("{}: {e}", model.file.display()))?;
        let mut n_here = 0usize;
        for (i, n) in k.nodes.iter().enumerate() {
            let Some(mi) = n.mesh.as_ref() else { continue };
            // the physics surfaces (1ROAD, 2GRASS ...): the stand-in ground
            if let Some(key) = surface_key(&n.name.display()) {
                if active_chain(&k, i) {
                    if let Ok(d) = kn5scene::mesh_data(&mut reader, mi, &kn5scene::mul(&world[i], &place)) {
                        phys.add(&key, &d);
                    }
                }
            }
            if !shown[i] {
                hidden += 1;
                continue;
            }
            if mi.index_count == 0 || mi.vertex_count == 0 {
                continue;
            }
            let Some(mat) = k.materials.get(mi.material_id as usize) else { continue };
            let m = kn5scene::mul(&world[i], &place);
            let md = match kn5scene::mesh_data(&mut reader, mi, &m) {
                // ksTree: crossed cards lit as a crown (AC1 lights them
                // from above, whichever way a card faces) - the cards' own
                // normals lit the cards edge-on to the sun dark
                Ok(mut d) if mat.shader.display().to_lowercase().starts_with("kstree") => {
                    for n in d.normals.chunks_exact_mut(3) {
                        n.copy_from_slice(&[0.0, 1.0, 0.0]);
                    }
                    d
                }
                Ok(d) => d,
                Err(e) => {
                    eprintln!("ac1: mesh {}: {e}", n.name);
                    continue;
                }
            };
            if md.indices.is_empty() {
                continue;
            }
            let reference = format!("ac1/{folder}/{stem}/{}", mat.name.display()).to_lowercase();
            if !used.iter().any(|u| u.0 == ki && u.1 == mi.material_id as usize) {
                used.push((ki, mi.material_id as usize, reference.clone()));
            }
            let nv = md.verts();
            let lod = (mi.lod_in > 0.0 || (mi.lod_out > 0.0 && mi.lod_out < 1e6)).then(|| [mi.lod_in.max(0.0), if mi.lod_out > 0.0 { mi.lod_out } else { f32::MAX }]);
            let name = n.name.display().into_owned();
            meshes.push(MeshEntry {
                name: name.clone(),
                vertices: nv as u32,
                batches: vec![Batch { name, material: reference, start: 0, count: md.indices.len() as u32 }],
                positions: Some(push(&mut blob, kn5scene::bytes_f32(&md.positions))),
                normals: Some(push(&mut blob, kn5scene::bytes_f32(&md.normals))),
                uvs: Some(push(&mut blob, kn5scene::bytes_f32(&md.uvs))),
                tangents: Some(push(&mut blob, kn5scene::bytes_f32(&md.tangents))),
                bone_idx: None,
                bone_wgt: None,
                indices: Some(push(&mut blob, kn5scene::bytes_u32(&md.indices))),
                xforms: Vec::new(),
                facing: 0,
                lod,
                lod_fade: [0.0; 4],
                shadow_mesh: None,
                // the track pipeline binds both on every mesh: white (in the
                // engine's colour / 255 units), uv1 0
                colors: Some(push(&mut blob, kn5scene::bytes_f32(&vec![1.0f32 / 255.0; nv * 4]))),
                uv1: Some(push(&mut blob, kn5scene::bytes_f32(&vec![0.0f32; nv * 2]))),
            });
            n_here += 1;
        }
        println!("ac1 track {tag}: {} {n_here} mesh(es)", model.file.file_name().unwrap_or_default().to_string_lossy());
        kn5s.push((model.file.clone(), k));
    }
    if meshes.is_empty() {
        return Err(format!("ac1 track {tag}: nothing to draw"));
    }

    // textures: each material's from its own kn5 first (two kn5s may embed
    // different images under one name), else any
    let mut textures = Vec::new();
    let mut tex_src = Vec::new();
    let paths: Vec<PathBuf> = kn5s.iter().map(|k| k.0.clone()).collect();
    let mut per_kn5: Vec<Textures> = Vec::new();
    let mut shared = Textures::new();
    for (ki, (_, k)) in kn5s.iter().enumerate() {
        let mut t = Textures::new();
        t.add_kn5(ki, k);
        shared.add_kn5(ki, k);
        per_kn5.push(t);
    }
    let mut missing: Vec<String> = Vec::new();
    for (ki, t) in per_kn5.iter_mut().enumerate() {
        let k = &kn5s[ki].1;
        let mut wanted: Vec<String> = used.iter().filter(|u| u.0 == ki)
            .flat_map(|u| k.materials[u.1].textures.iter().map(|x| x.texture.display().to_lowercase()))
            .filter(|n| t.sources.contains_key(n))
            .collect();
        wanted.sort();
        wanted.dedup();
        kn5scene::load_textures(t, &wanted, &paths, max_dim, &format!("ac1:{tag}"), &mut |d: Vec<u8>| push(&mut blob, &d), &mut textures, &mut tex_src);
        missing.append(&mut t.missing);
    }
    let mut materials = Vec::new();
    let mut not_found: Vec<String> = Vec::new();
    for (ki, mi, reference) in &used {
        let m = &kn5s[*ki].1.materials[*mi];
        // a texture another kn5 embeds (a shared name): decoded on demand
        let mut lookup = |n: &str| {
            let l = n.to_lowercase();
            if let Some(&i) = per_kn5[*ki].by_name.get(&l) {
                return Some(i);
            }
            if !shared.by_name.contains_key(&l) {
                if !shared.sources.contains_key(&l) {
                    not_found.push(l.clone());
                    return None;
                }
                kn5scene::load_textures(&mut shared, std::slice::from_ref(&l), &paths, max_dim, &format!("ac1:{tag}"),
                    &mut |d: Vec<u8>| push(&mut blob, &d), &mut textures, &mut tex_src);
            }
            shared.by_name.get(&l).copied()
        };
        materials.push(super::material::map(m, reference, &mut lookup, super::material::For::Track));
    }
    not_found.sort();
    not_found.dedup();
    missing.extend(shared.missing.drain(..));
    if !missing.is_empty() || !not_found.is_empty() {
        println!("ac1 track {tag}: {} texture(s) unreadable, {} not in any kn5", missing.len(), not_found.len());
    }
    // ksMultilayer: AC1 SUMS the layers by the mask (r + g + b can be ~2 on
    // a road), track.wgsl averages them: the mask's mean sum scales the
    // re-tint back up
    for m in materials.iter_mut() {
        if m.params.get("ac1MaskSum").copied().unwrap_or(0.0) > 0.5 {
            if let Some(sum) = m.slots.get("SplatMap").and_then(|&i| textures.get(i)).and_then(|t| mean_rgb(t, &blob)) {
                let k = (sum[0] + sum[1] + sum[2]).clamp(1.0, 3.0);
                if let Some(v) = m.params.get_mut("Detail_BaseColorMultiplier") {
                    *v = (*v * k).min(6.0);
                }
            }
        }
    }
    // a detail AC1 masks by the base map's alpha: none where that map has
    // no alpha (BC1)
    for m in materials.iter_mut() {
        if m.params.get("ac1DetailMasked").copied().unwrap_or(0.0) > 0.5 {
            let opaque = m.slots.get("Base_BaseColorMap").and_then(|&i| textures.get(i)).map_or(true, |t| t.format == "bc1");
            if opaque {
                for k in ["Red_Enable", "Detail_Enable", "Splatmap_UseConstant"] {
                    m.params.remove(k);
                }
                m.slots.remove("Red_BaseColorMap");
            }
        }
    }
    let n_meshes = meshes.len();
    let mut car = Car::from_parts(meshes, textures, materials, blob);
    car.tex_src = tex_src;
    let mut env = crate::track::TrackEnv::default();
    env.n_materials = car.materials.len();
    // ⚠ STAND-IN physics, so --drive-car runs on an AC1 track before its
    // real collision / surfaces exist (the physics side owns those)
    if !phys.tris.is_empty() {
        env.surface_defs = surface_defs(&tf.data.join("surfaces.ini"), &phys.surfaces);
        env.collision = Some(phys.into_collision());
    }
    car.track_env = Some(Box::new(env));
    println!("ac1 track {tag}: {n_meshes} mesh(es) ({hidden} hidden), {} material(s), {} texture(s) in {:.1}s",
        car.materials.len(), car.textures.len(), t0.elapsed().as_secs_f32());
    Ok(Loaded { car, skeleton: Skeleton::build(Vec::new()), animations: Vec::new() })
}

/// A texture's mean colour (0..1 per channel, as stored) from its smallest
/// level of at least 4x4.
fn mean_rgb(t: &crate::asset::TextureEntry, blob: &[u8]) -> Option<[f32; 3]> {
    let mut off = t.data[0] as usize;
    let mut pick = None;
    for l in &t.levels {
        if l.width >= 4 && l.height >= 4 {
            pick = Some((off, l));
        }
        off += l.bytes as usize;
    }
    let (at, l) = pick?;
    let bytes = blob.get(at..at + l.bytes as usize)?;
    let (w, h) = (l.width as usize, l.height as usize);
    let mut px = vec![0u32; w * h];
    match t.format.as_str() {
        "bc1" => texture2ddecoder::decode_bc1(bytes, w, h, &mut px).ok()?,
        "bc3" => texture2ddecoder::decode_bc3(bytes, w, h, &mut px).ok()?,
        "bc7" => texture2ddecoder::decode_bc7(bytes, w, h, &mut px).ok()?,
        "rgba8" => {
            for (p, c) in px.iter_mut().zip(bytes.chunks_exact(4)) {
                *p = u32::from_le_bytes([c[2], c[1], c[0], c[3]]);
            }
        }
        _ => return None,
    }
    let mut s = [0.0f32; 3];
    for p in &px {
        // B G R A
        let [b, g, r, _] = p.to_le_bytes();
        s[0] += r as f32;
        s[1] += g as f32;
        s[2] += b as f32;
    }
    let n = (px.len() as f32 * 255.0).max(1.0);
    Some([s[0] / n, s[1] / n, s[2] / n])
}

// ---- stand-in physics ------------------------------------------------------
// ⚠ Not the AC1 physics: just enough for --drive-car to run on an AC1 track
// until the physics side's collision, surfaces and spawn points land. The
// physics meshes become ground (AC1's surfaces.ini KEY and FRICTION per
// surface), WALL surfaces become walls; the start is AC_START_0.

/// The surfaces.ini KEY a physics mesh's name starts with after its digits
/// (`1ROAD`, `01ASPH_BRANDS` -> ASPH, `04TURF`), None for any other mesh.
pub fn surface_key(name: &str) -> Option<String> {
    let rest = name.trim_start_matches(|c: char| c.is_ascii_digit());
    if rest.len() == name.len() {
        return None;
    }
    let key: String = rest.chars().take_while(|c| c.is_ascii_alphabetic()).collect();
    (key.len() >= 3).then(|| key.to_ascii_uppercase())
}

fn active_chain(k: &Kn5, mut i: usize) -> bool {
    loop {
        if !k.nodes[i].active {
            return false;
        }
        match k.nodes[i].parent {
            Some(p) => i = p,
            None => return true,
        }
    }
}

#[derive(Default)]
struct PhysMesh {
    verts: Vec<[f32; 3]>,
    tris: Vec<[u32; 3]>,
    tri_surf: Vec<u16>,
    surfaces: Vec<String>,
    walls: Vec<[f32; 6]>,
    wall_surf: Vec<u16>,
}

impl PhysMesh {
    fn add(&mut self, key: &str, d: &kn5scene::MeshData) {
        let s = match self.surfaces.iter().position(|x| x == key) {
            Some(s) => s,
            None => {
                self.surfaces.push(key.to_string());
                self.surfaces.len() - 1
            }
        } as u16;
        let base = self.verts.len() as u32;
        self.verts.extend(d.positions.chunks_exact(3).map(|p| [p[0], p[1], p[2]]));
        let wall = key.contains("WALL");
        for t in d.indices.chunks_exact(3) {
            self.tris.push([base + t[0], base + t[1], base + t[2]]);
            self.tri_surf.push(s);
            if wall {
                let p: Vec<glam::Vec3> = t.iter().map(|&i| glam::Vec3::from(self.verts[(base + i) as usize])).collect();
                let n = (p[1] - p[0]).cross(p[2] - p[0]);
                if n.length_squared() > 1e-10 && n.y.abs() / n.length() < 0.5 {
                    // the triangle's widest pair in XZ, its height span
                    let (mut a, mut b, mut best) = (0, 1, -1.0f32);
                    for (i, j) in [(0, 1), (1, 2), (0, 2)] {
                        let dd = (p[i].x - p[j].x).hypot(p[i].z - p[j].z);
                        if dd > best {
                            (a, b, best) = (i, j, dd);
                        }
                    }
                    let lo = p.iter().map(|v| v.y).fold(f32::MAX, f32::min);
                    let hi = p.iter().map(|v| v.y).fold(f32::MIN, f32::max);
                    if best > 0.01 {
                        self.walls.push([p[a].x, p[a].z, p[b].x, p[b].z, lo, hi]);
                        self.wall_surf.push(s);
                    }
                }
            }
        }
    }

    fn into_collision(self) -> crate::track::Collision {
        let src: std::sync::Arc<str> = std::sync::Arc::from("ac1 physics mesh");
        let n = self.walls.len();
        fn sv<T: Clone>(v: Vec<T>) -> crate::track::SharedVec<T> {
            let mut s = crate::track::SharedVec::default();
            *s = v;
            s
        }
        crate::track::Collision {
            verts: sv(self.verts),
            tris: sv(self.tris),
            tri_surf: sv(self.tri_surf),
            surfaces: self.surfaces,
            walls: sv(self.walls),
            wall_src: sv(vec![src; n]),
            wall_surf: self.wall_surf,
        }
    }
}

/// surfaces.ini's [SURFACE_n] sections for the keys in use: FRICTION as the
/// grip (relative to the road's), WALL keys as walls.
fn surface_defs(ini: &Path, keys: &[String]) -> Vec<crate::track::SurfaceDef> {
    let text = std::fs::read(ini).map(|b| String::from_utf8_lossy(&b).into_owned()).unwrap_or_default();
    let mut out = Vec::new();
    let mut road = 0.0f32;
    let mut found: Vec<(String, f32, bool)> = Vec::new();
    for n in 0..64 {
        let sec = format!("SURFACE_{n}");
        let Some(key) = super::car::ini_get(&text, &sec, "KEY") else { continue };
        let f = super::car::ini_get(&text, &sec, "FRICTION").and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.97);
        let valid = super::car::ini_get(&text, &sec, "IS_VALID_TRACK").map_or(true, |v| v.trim() == "1");
        if valid {
            road = road.max(f);
        }
        found.push((key.to_ascii_uppercase(), f, valid));
    }
    let road = if road > 0.0 { road } else { 0.97 };
    for k in keys {
        let mut d = crate::track::SurfaceDef { id: k.clone(), ..Default::default() };
        if k.contains("WALL") {
            d.category = 2;
            d.grip = 1.0;
        } else if let Some((_, f, valid)) = found.iter().find(|(key, _, _)| k.starts_with(key.as_str()) || key.starts_with(k.as_str())) {
            d.grip = (f / road).clamp(0.2, 1.0);
            d.valid = *valid;
            d.kind = if *valid { 0 } else { 3 };
        } else {
            d.grip = 1.0;
            d.valid = true;
        }
        out.push(d);
    }
    out
}

/// AC_START_0 of `ac1:<folder>[/<layout>]` (else AC_PIT_0, AC_HOTLAP_START_0):
/// where a car starts and its heading (radians, atan2(x, z) of forward).
pub fn start(track: &str) -> Option<(glam::Vec3, f32)> {
    let (folder, layout) = super::parse(track)?;
    let dir = super::track_dir(&folder)?;
    let tf = files(&dir, layout.as_deref()).ok()?;
    for want in ["AC_START_0", "AC_PIT_0", "AC_HOTLAP_START_0"] {
        for model in &tf.models {
            let Ok(k) = Kn5::open(&model.file) else { continue };
            let Some(i) = k.nodes.iter().position(|n| n.name.display().eq_ignore_ascii_case(want)) else { continue };
            let w = kn5scene::mul(&kn5scene::worlds(&k)[i], &placement(model.position, model.rotation));
            // row-vector: the third row is the node's Z axis, AC1's forward
            let f = glam::Vec3::new(w[8], w[9], w[10]);
            let at = glam::Vec3::new(w[12], w[13], w[14]);
            println!("ac1 track {folder}: start at {want} ({:.1}, {:.1}, {:.1})", at.x, at.y, at.z);
            return Some((at, f.x.atan2(f.z)));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn placement_moves_and_turns() {
        let m = placement([10.0, 2.0, -3.0], [0.0, 90.0, 0.0]);
        // row-vector: p' = p x M; (1,0,0) turned 90 about Y goes to (0,0,-1)
        let p = [1.0f32, 0.0, 0.0, 1.0];
        let out: Vec<f32> = (0..4).map(|c| (0..4).map(|r| p[r] * m[r * 4 + c]).sum()).collect();
        assert!((out[0] - 10.0).abs() < 1e-5 && (out[1] - 2.0).abs() < 1e-5 && (out[2] + 4.0).abs() < 1e-5, "{out:?}");
        assert_eq!(placement([0.0; 3], [0.0; 3]), kn5scene::ID);
    }

    #[test]
    fn markers() {
        assert!(is_marker("AC_START_0") && is_marker("AC_PIT_12") && is_marker("ac_time_1_L") && is_marker("AC_AUDIO_BRIDGE_1"));
        assert!(!is_marker("AC_CREW_3_LOD-FULL") && !is_marker("PIT_wall") && !is_marker("GRASS_AC_1"));
    }

    #[test]
    fn surface_keys() {
        assert_eq!(surface_key("1ROAD").as_deref(), Some("ROAD"));
        assert_eq!(surface_key("01ASPH_BRANDS").as_deref(), Some("ASPH"));
        assert_eq!(surface_key("03KERB007").as_deref(), Some("KERB"));
        assert_eq!(surface_key("ROAD"), None);
        assert_eq!(surface_key("100"), None);
        assert_eq!(surface_key("2b"), None);
    }
}
