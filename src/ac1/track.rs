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
//! The lamps, and what glows at night, come from the track's CSP config
//! (csp.rs); evoview's own track defaults (sun, sky, haze) light the rest. The
//! physics (collision, surfaces, pits, the racing line) is not here.

use super::csp::{self, Glow};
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

/// The models of `folder[/layout]`; no layout given: trackdata's pick, so
/// that what is drawn and what is driven on are the same.
pub fn files(dir: &Path, layout: Option<&str>) -> Result<TrackFiles, String> {
    let pick = super::trackdata::pick_layout(dir, layout);
    if layout.is_none() && !pick.is_empty() {
        println!("ac1 track: no layout given; {pick} (of {})", layouts(dir).join(", "));
    }
    TrackFiles::find_lenient(dir, &pick)
}

/// A models-file placement as a row-vector matrix: rotate (degrees, about X
/// then Y then Z, the file's order), then move.
pub fn placement(pos: [f32; 3], rot_deg: [f32; 3]) -> M16 {
    let r = glam::Mat4::from_euler(glam::EulerRot::ZYX, rot_deg[2].to_radians(), rot_deg[1].to_radians(), rot_deg[0].to_radians());
    let m = glam::Mat4::from_translation(glam::Vec3::from(pos)) * r;
    // glam's column-major array is the row-vector matrix row-major
    m.to_cols_array()
}

/// Half the diagonal of the positions' box (the culling's sphere).
fn radius(p: &[f32]) -> f32 {
    let (mut lo, mut hi) = (glam::Vec3::MAX, glam::Vec3::MIN);
    for v in p.chunks_exact(3) {
        lo = lo.min(glam::Vec3::from_slice(v));
        hi = hi.max(glam::Vec3::from_slice(v));
    }
    if hi.x >= lo.x { (hi - lo).length() * 0.5 } else { 0.0 }
}

/// A mesh's LOD IN / OUT as distances to its centre, which cull.rs measures;
/// None: always drawn.
/// ⚠ AC1's are taken as distances to the bounding sphere's edge: Shutoko's
/// road is one mesh of 3.4 km radius with LOD OUT 1000, and its middle is
/// 1.6 km from the pits - the road was missing under the car.
fn lod_range(lod_in: f32, lod_out: f32, r: f32) -> Option<[f32; 2]> {
    let (a, b) = (lod_in > 0.0, lod_out > 0.0 && lod_out < 1e6);
    (a || b).then(|| [if a { lod_in + r } else { 0.0 }, if b { lod_out + r } else { f32::MAX }])
}

/// --ac1-probe <track> <x> <z> (diagnostic): every mesh of the track
/// (drawn or not: the physics surfaces too) under (x, z), with its height
/// there.
pub fn probe(folder: &str, x: f32, z: f32) {
    let Some(dir) = super::track_dir(folder) else { return println!("{folder}: not in the AC1 install") };
    let tf = match files(&dir, None) { Ok(t) => t, Err(e) => return println!("{e}") };
    for model in &tf.models {
        let Ok(k) = super::kn5dec::open(&model.file, false) else { continue };
        let place = placement(model.position, model.rotation);
        let shown = kn5scene::shown(&k, &|i| is_marker(&k.nodes[i].name.display()));
        let world = kn5scene::worlds(&k);
        let Ok(mut reader) = k.reader() else { continue };
        for (i, n) in k.nodes.iter().enumerate() {
            let Some(mi) = n.mesh.as_ref() else { continue };
            let m = kn5scene::mul(&world[i], &place);
            let Ok(md) = kn5scene::mesh_data(&mut reader, mi, &m) else { continue };
            let p = |j: u32| glam::Vec3::new(md.positions[j as usize * 3], md.positions[j as usize * 3 + 1], md.positions[j as usize * 3 + 2]);
            for t in md.indices.chunks_exact(3) {
                let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
                let d = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
                if d.abs() < 1e-9 { continue; }
                let l1 = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / d;
                let l2 = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / d;
                let l3 = 1.0 - l1 - l2;
                if l1 >= 0.0 && l2 >= 0.0 && l3 >= 0.0 {
                    println!("  {:<40} shown {:<5} y {:.4}", n.name.display(), shown[i], l1 * a.y + l2 * b.y + l3 * c.y);
                    if let Some(m) = k.materials.get(mi.material_id as usize).filter(|_| shown[i]) {
                        println!("      lod {} .. {} m, file {}, {} triangles", mi.lod_in, mi.lod_out, k.path.file_name().unwrap_or_default().to_string_lossy(), md.indices.len() / 3);
                        println!("      {} [{}] {}  {}", m.name.display(), m.shader.display(),
                                 m.properties.iter().map(|p| format!("{} {}", p.name.display(), p.value)).collect::<Vec<_>>().join(", "),
                                 m.textures.iter().map(|t| format!("{}={}", t.name.display(), t.texture.display())).collect::<Vec<_>>().join(" "));
                    }
                }
            }
        }
    }
}

/// file -> the textures (lower case) other models name and do not embed
/// themselves; the first file that has one lends it. Names are readable in a
/// protected kn5 as it is.
fn lent(files: &[&Path]) -> std::collections::HashMap<PathBuf, Vec<String>> {
    let k: Vec<(&Path, Kn5)> = files.iter().filter_map(|p| Some((*p, Kn5::open(p).ok()?))).collect();
    let has: Vec<std::collections::HashSet<String>> = k.iter().map(|k| k.1.textures.iter().map(|t| t.name.display().to_lowercase()).collect()).collect();
    let mut out: std::collections::HashMap<PathBuf, Vec<String>> = Default::default();
    for (i, (_, m)) in k.iter().enumerate() {
        for n in m.materials.iter().flat_map(|m| &m.textures).map(|t| t.texture.display().to_lowercase()).filter(|n| !has[i].contains(n)) {
            if let Some(j) = has.iter().position(|h| h.contains(&n)) {
                let v = out.entry(k[j].0.to_path_buf()).or_default();
                if !v.contains(&n) {
                    v.push(n);
                }
            }
        }
    }
    out
}

/// Load `ac1:<folder>[/<layout>]`'s scenery.
/// `evo`: the game's content.kspkg, for its clouds.
pub fn load(folder: &str, layout: Option<&str>, evo: Option<&Path>) -> Result<Loaded, String> {
    let t0 = std::time::Instant::now();
    let dir = super::track_dir(folder).ok_or_else(|| format!("ac1 track {folder}: not in the AC1 install"))?;
    let tf = files(&dir, layout)?;
    let tag = if tf.layout.is_empty() { folder.to_string() } else { format!("{folder}/{}", tf.layout) };
    let max_dim = crate::envc::var("EVOVIEW_AC1_TEX_MAX").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(0);

    // about the size of the files; doubling as it grew, Shutoko's 3 GB held 6
    let on_disk: u64 = tf.models.iter().filter_map(|m| std::fs::metadata(&m.file).ok()).map(|m| m.len()).sum();
    let mut blob: Vec<u8> = Vec::with_capacity(on_disk as usize);
    let push = |blob: &mut Vec<u8>, data: &[u8]| -> [u64; 2] {
        let off = blob.len() as u64;
        if blob.capacity() - blob.len() < data.len() + 4 {
            blob.reserve_exact((data.len() + 4).max(blob.capacity() / 4));
        }
        blob.extend_from_slice(data);
        while blob.len() % 4 != 0 {
            blob.push(0);
        }
        [off, data.len() as u64]
    };
    // textures: each material's from its own kn5 first (two kn5s may embed
    // different images under one name), else any
    let mut textures = Vec::new();
    let mut tex_src = Vec::new();
    let mut paths: Vec<PathBuf> = Vec::new();
    let mut per_kn5: Vec<Textures> = Vec::new();
    let mut shared = Textures::new();
    let mut missing: Vec<String> = Vec::new();
    let mut meshes: Vec<MeshEntry> = Vec::new();
    let mut kn5s: Vec<(PathBuf, Kn5)> = Vec::new();
    // (kn5 index, material index, its reference, what it glows with)
    let mut used: Vec<(usize, usize, String, Option<Glow>)> = Vec::new();
    let mut hidden = 0usize;
    // seconds: opening, opening + meshes, textures
    let mut spent = [0.0f32; 3];
    let mut csp = csp::Config::load(&dir, &tf.layout);
    let file_name = |p: &Path| p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    // the config's own models (lamp posts) last
    let mut models: Vec<(PathBuf, [f32; 3], [f32; 3])> = tf.models.iter().map(|m| (m.file.clone(), m.position, m.rotation)).collect();
    let have: Vec<String> = models.iter().map(|m| file_name(&m.0)).collect();
    models.extend(csp.inserts(&have).into_iter().map(|p| (p, [0.0; 3], [0.0; 3])));
    let lent = lent(&models.iter().map(|m| m.0.as_path()).collect::<Vec<_>>());
    struct Model { file: PathBuf, position: [f32; 3], rotation: [f32; 3] }
    for model in &models.into_iter().map(|(file, position, rotation)| Model { file, position, rotation }).collect::<Vec<_>>() {
        if !model.file.is_file() {
            println!("ac1 track {tag}: {} is missing", model.file.display());
            continue;
        }
        let t = std::time::Instant::now();
        let mut k = match super::kn5dec::open(&model.file, true) {
            Ok(k) => {
                spent[0] += t.elapsed().as_secs_f32();
                k
            }
            // a piece of the track that stays locked: say so, not a track with holes
            Err(e) if super::kn5dec::marked(&model.file) => return Err(e),
            Err(e) => {
                println!("ac1 track {tag}: {}: {e}", model.file.display());
                continue;
            }
        };
        let ki = kn5s.len();
        let stem = model.file.file_stem().map(|s| s.to_string_lossy().to_lowercase()).unwrap_or_default();
        let place = placement(model.position, model.rotation);
        let file = file_name(&model.file);
        let shown = kn5scene::shown(&k, &|i| { let n = k.nodes[i].name.display(); is_marker(&n) || csp.hidden(&file, &n) });
        let world = kn5scene::worlds(&k);
        let mut reader = k.reader().map_err(|e| format!("{}: {e}", model.file.display()))?;
        let mut n_here = 0usize;
        for (i, n) in k.nodes.iter().enumerate() {
            let Some(mi) = n.mesh.as_ref() else { continue };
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
                // (ksGrass the same: bushes and the distant tree-line cards,
                // whose own normals turned whole hillsides of trees black)
                Ok(mut d) if { let sh = mat.shader.display().to_lowercase(); sh.starts_with("kstree") || sh.starts_with("ksgrass") } => {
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
            let name = n.name.display().into_owned();
            let (mat_name, shader) = (mat.name.display(), mat.shader.display());
            let mut reference = format!("ac1/{folder}/{stem}/{mat_name}").to_lowercase();
            let glow = csp.glow(&name, &mat_name, &shader);
            if let Some((g, true)) = glow {
                // one mesh of the material alone: a material of its own
                reference = format!("{reference}#{:?}", g.rgb);
            }
            if !used.iter().any(|u| u.0 == ki && u.1 == mi.material_id as usize && u.2 == reference) {
                used.push((ki, mi.material_id as usize, reference.clone(), glow.map(|g| g.0)));
            }
            csp.mesh(&name, &mat_name, &shader, &md.positions, &md.indices);
            let nv = md.verts();
            let lod = lod_range(mi.lod_in, mi.lod_out, radius(&md.positions));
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
        drop(reader);
        spent[1] += t.elapsed().as_secs_f32();
        let t_tex = std::time::Instant::now();
        // its textures now, then its bytes go: a protected track's kn5s are
        // decrypted in memory, 4 GB of them if all are kept to the end
        paths.push(model.file.clone());
        let mut t = Textures::new();
        t.add_kn5(ki, &k);
        shared.add_kn5(ki, &k);
        let mut wanted: Vec<String> = used.iter().filter(|u| u.0 == ki)
            .flat_map(|u| k.materials[u.1].textures.iter().map(|x| x.texture.display().to_lowercase()))
            .filter(|n| t.sources.contains_key(n))
            .collect();
        wanted.sort();
        wanted.dedup();
        kn5scene::load_textures(&mut t, &wanted, &paths, max_dim, &format!("ac1:{tag}"), &mut |d: Vec<u8>| push(&mut blob, &d), &mut textures, &mut tex_src);
        missing.append(&mut t.missing);
        per_kn5.push(t);
        // and what the others take from this one, while it is open
        if let Some(names) = lent.get(&model.file) {
            kn5scene::load_textures(&mut shared, names, &paths, max_dim, &format!("ac1:{tag}"), &mut |d: Vec<u8>| push(&mut blob, &d), &mut textures, &mut tex_src);
        }
        k.mem = None;
        spent[2] += t_tex.elapsed().as_secs_f32();
        kn5s.push((model.file.clone(), k));
    }
    if meshes.is_empty() {
        return Err(format!("ac1 track {tag}: nothing to draw"));
    }

    let usual = super::material::usual_level(used.iter().map(|u| super::material::level(&kn5s[u.0].1.materials[u.1])));
    let mut materials = Vec::new();
    let mut not_found: Vec<String> = Vec::new();
    for (ki, mi, reference, glow) in &used {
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
        let mut e = super::material::map(m, reference, &mut lookup, super::material::For::Track { level: usual });
        match glow.or_else(|| super::material::own_glow(m)) {
            Some(g) => super::material::glow(&mut e, &g),
            None => _ = e.slots.remove("ac1GlowMask"),
        }
        materials.push(e);
    }
    not_found.sort();
    not_found.dedup();
    missing.extend(shared.missing.drain(..));
    if !missing.is_empty() || !not_found.is_empty() {
        println!("ac1 track {tag}: {} texture(s) unreadable, {} not in any kn5: {}", missing.len(), not_found.len(),
            missing.iter().chain(&not_found).take(60).cloned().collect::<Vec<_>>().join(", "));
    }
    let t_masks = std::time::Instant::now();
    // ksMultilayer: AC1 SUMS the layers by the mask (r + g + b can be ~2 on
    // a road) in gamma space, track.wgsl averages them: the mask's mean sum
    // to the power 2.2 scales the re-tint back up. The fourth layer goes by
    // the mask's alpha, which is 1 all over in a mask saved without one: the
    // roads of Montreal, Monaco and Ebisu were black without it. ⚠ An alpha
    // painted in patches is left out (its mean over Monza's grass, for the
    // asphalt in it, made all of it glare)
    for m in materials.iter_mut() {
        let fourth = m.slots.remove("ac1DetailA");
        if m.params.get("ac1MaskSum").copied().unwrap_or(0.0) > 0.5 {
            let mean = |i: Option<usize>| i.and_then(|i| textures.get(i)).and_then(|t| mean_rgba(t, &blob));
            if let Some(sum) = mean(m.slots.get("SplatMap").copied()) {
                let k = (sum[0] + sum[1] + sum[2]).clamp(1.0, 3.0);
                // (its light beside the others', both in gamma space)
                let light = |c: [f32; 4]| (c[0] + c[1] + c[2]) / 3.0;
                let mut others = (0.0f32, 0.0f32);
                for (l, w) in ["Red", "Green", "Blue"].iter().zip(sum) {
                    if let Some(c) = mean(m.slots.get(&format!("{l}_BaseColorMap")).copied()) {
                        others = (others.0 + w * light(c), others.1 + w);
                    }
                }
                let k = match mean(fourth) {
                    Some(c) if others.0 > 1e-3 && sum[3] > 0.9 => (k + sum[3] * light(c) * others.1 / others.0).min(4.0),
                    _ => k,
                };
                if let Some(v) = m.params.get_mut("Detail_BaseColorMultiplier") {
                    *v = (*v * k.powf(2.2)).min(8.0);
                }
            }
        }
    }
    // ksGrass (its pixel shader): colour x (1 + gain (variation - 0.5)), the
    // variation map spread over the ground. ⚠ Its mean, not its patches
    for m in materials.iter_mut() {
        let Some(i) = m.slots.remove("ac1Variation") else { continue };
        let gain = m.params.remove("ac1VariationGain").unwrap_or(0.0);
        if let (Some(v), Some(c)) = (textures.get(i).and_then(|t| mean_rgba(t, &blob)), m.colors.get_mut("Base_Basecolor")) {
            for (c, v) in c.iter_mut().zip(&v[..3]) {
                *c *= (1.0 + gain * (v - 0.5)).clamp(0.2, 2.0).powf(2.2);
            }
        }
    }
    // ksTree: its light by the texture it multiplies (material.rs)
    for m in materials.iter_mut() {
        let Some(level) = m.params.remove("ac1TreeLevel") else { continue };
        let mean = m.slots.get("Base_BaseColorMap").and_then(|&i| textures.get(i)).and_then(|t| mean_opaque(t, &blob)).unwrap_or(0.25);
        let k = super::material::tree_strength(level, mean);
        if let Some(c) = m.colors.get_mut("Base_Basecolor") {
            c[..3].fill(2.5 * usual * k);
        }
    }
    // ⚠ the other opaque shaders: the diffuse map's alpha masks the specular
    // (its mean here). The Nordschleife's verge has ksSpecular 1 and an alpha
    // of 0.18: without it the grass shone like wet paint, sky blue
    for m in materials.iter_mut() {
        let Some(s) = m.colors.remove("ac1Gloss") else { continue };
        let alpha = m.slots.get("Base_BaseColorMap").and_then(|&i| textures.get(i))
            .filter(|t| t.format != "bc1").and_then(|t| mean_rgba(t, &blob)).map_or(1.0, |c| c[3]);
        let rough = super::material::roughness(s[0] * alpha, s[1], s[2]);
        for (k, v) in m.params.iter_mut() {
            match k.as_str() {
                "Base_Roughness" | "Red_Roughness" | "Green_Roughness" | "Blue_Roughness" => *v = rough,
                // F0 0.04 x the specular's share (material.rs pbr)
                "Base_Reflectance" if s[2] <= 0.0 => *v = (0.25 * (s[0] * alpha * 2.0).clamp(0.1, 1.0)).sqrt(),
                _ => {}
            }
        }
    }
    // the multimap shaders' masks as a roughness map; alpha: the glow's
    type Key = (usize, Option<usize>, [u32; 4]);
    let mut todo: Vec<(usize, Key)> = Vec::new();
    for (i, m) in materials.iter_mut().enumerate() {
        let (Some(at), Some(s)) = (m.slots.remove("ac1Maps"), m.colors.remove("ac1Spec")) else { continue };
        todo.push((i, (at, m.slots.remove("ac1GlowMask"), std::array::from_fn(|i| s[i].to_bits()))));
    }
    let mut keys: Vec<Key> = todo.iter().map(|t| t.1).collect();
    keys.sort();
    keys.dedup();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut made: Vec<(usize, crate::load::Tex, f32)> = std::thread::scope(|sc| {
        let work: Vec<_> = (0..4).map(|_| sc.spawn(|| {
            let mut out = Vec::new();
            loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some((at, glow, s)) = keys.get(i) else { return out };
                let glow = glow.and_then(|g| textures.get(g));
                if let Some((t, b)) = textures.get(*at).and_then(|t| maps_roughness(t, glow, &blob, s.map(f32::from_bits))) {
                    out.push((i, t, b));
                }
            }
        })).collect();
        work.into_iter().flat_map(|w| w.join().unwrap_or_default()).collect()
    });
    made.sort_by_key(|m| m.0);
    let mut done: std::collections::HashMap<Key, (usize, f32)> = Default::default();
    for (i, t, mean_b) in made {
        done.insert(keys[i], (textures.len(), mean_b));
        tex_src.push(format!("ac1:{tag}/maps{}", textures.len()));
        textures.push(crate::asset::TextureEntry {
            name: format!("ac1_maps_{}", textures.len()),
            data: push(&mut blob, &t.data),
            format: t.format,
            width: t.width,
            height: t.height,
            srgb: None,
            levels: t.levels,
        });
    }
    for (i, key) in todo {
        let m = &mut materials[i];
        let Some(&(tex, mean_b)) = done.get(&key) else { continue };
        let (glow, s) = (key.1, key.2.map(f32::from_bits));
        if let (Some(g), Some(_)) = (m.colors.get_mut("ac1Glow"), glow) {
            // track.wgsl: + 2 = masked by the roughness map's alpha
            g[3] += 2.0;
        }
        m.slots.insert("Base_RoughnessMap".into(), tex);
        // track.wgsl: map.r x Base_Roughness x 1.25
        m.params.insert("Base_Roughness".into(), 0.8);
        if s[2] > 0.0 {
            // the reflection's mask on F0
            m.params.insert("Base_Reflectance".into(), ((s[3] * mean_b).max(0.02) / 0.16).sqrt().min(1.0));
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
    let masks = t_masks.elapsed().as_secs_f32();
    let n_meshes = meshes.len();
    let mut env = crate::track::TrackEnv::default();
    if let Some(pkg) = evo {
        crate::load::borrow_sky(pkg, &mut env, &mut textures, &mut |d| push(&mut blob, &d));
    }
    let size = blob.len();
    let mut car = Car::from_parts(meshes, textures, materials, blob);
    car.tex_src = tex_src;
    env.n_materials = car.materials.len();
    env.lights = csp.finish();
    // collision and surfaces: ac1::drive::ensure_track_env (trackdata.rs)
    car.track_env = Some(Box::new(env));
    println!("ac1 track {tag}: {n_meshes} mesh(es) ({hidden} hidden), {} material(s), {} texture(s), {} MB in {:.1}s (opening {:.1}, meshes {:.1}, textures {:.1}, masks {:.1})",
        car.materials.len(), car.textures.len(), size >> 20, t0.elapsed().as_secs_f32(), spent[0], spent[1] - spent[0], spent[2], masks);
    Ok(Loaded { car, skeleton: Skeleton::build(Vec::new()), animations: Vec::new() })
}

/// txMaps (r x ksSpecular, g x ksSpecularEXP, b x fresnelMaxLevel) as a
/// roughness map, and b's mean. `s`: ksSpecular, ksSpecularEXP,
/// fresnelMaxLevel, fresnelC. With `glow` (txEmissive) its red is the map's
/// alpha. At most 256 across (512 with a glow: signs).
fn maps_roughness(t: &crate::asset::TextureEntry, glow: Option<&crate::asset::TextureEntry>, blob: &[u8], s: [f32; 4]) -> Option<(crate::load::Tex, f32)> {
    let (w, h, px) = level_pixels(t, blob, &|l| l.width.max(l.height) <= 256)?;
    let mut b_sum = 0u64;
    // (txMaps are mostly flat: the last texel's answer often holds)
    let mut last = (0u32, 0u8);
    let rough: Vec<u8> = px.iter().enumerate().map(|(i, p)| {
        let c = p & 0xff_ffff;
        let [b, g, r, _] = p.to_le_bytes();
        b_sum += b as u64;
        if i == 0 || c != last.0 {
            let [b, g, r] = [b, g, r].map(|v| v as f32 / 255.0);
            last = (c, (super::material::roughness(s[0] * r, s[1] * g, s[2] * b) * 255.0 + 0.5) as u8);
        }
        last.1
    }).collect();
    let mean_b = b_sum as f32 / (px.len().max(1) as f32 * 255.0);
    // (many are one flat colour: a stand-in for "no map")
    let flat = |v: &[u8]| v.iter().all(|x| *x == v[0]);
    let (w, h, rough) = if flat(&rough) { (4, 4, vec![rough[0]; 16]) } else { (w, h, rough) };
    let tex = match glow.and_then(|g| level_pixels(g, blob, &|l| l.width.max(l.height) <= 512)) {
        Some((gw, gh, gpx)) => {
            let r = (0..gw * gh).map(|i| rough[(i / gw * h / gh * w + i % gw * w / gw) as usize]).collect();
            let mask: Vec<u8> = gpx.iter().map(|p| p.to_le_bytes()[2]).collect();
            if flat(&mask) {
                let mask = vec![mask[0]; rough.len()];
                super::texture::packed(w, h, rough, Some(mask))
            } else {
                super::texture::packed(gw, gh, r, Some(mask))
            }
        }
        None => super::texture::packed(w, h, rough, None),
    };
    Some((tex, mean_b))
}

/// A texture's mean colour (0..1 per channel, as stored) from its smallest
/// level of at least 4x4.
fn mean_rgba(t: &crate::asset::TextureEntry, blob: &[u8]) -> Option<[f32; 4]> {
    let n = t.levels.iter().filter(|l| l.width >= 4 && l.height >= 4).last()?.width;
    let (_, _, px) = level_pixels(t, blob, &|l| l.width <= n)?;
    let mut s = [0.0f32; 4];
    for p in &px {
        let [b, g, r, a] = p.to_le_bytes();
        for (s, v) in s.iter_mut().zip([r, g, b, a]) {
            *s += v as f32;
        }
    }
    let n = (px.len() as f32 * 255.0).max(1.0);
    Some(s.map(|v| v / n))
}

/// The mean brightness (0..1, as stored) of a cutout's texels that are drawn.
fn mean_opaque(t: &crate::asset::TextureEntry, blob: &[u8]) -> Option<f32> {
    let (_, _, px) = level_pixels(t, blob, &|l| l.width <= 256)?;
    let (mut s, mut n) = (0.0f32, 0.0f32);
    for p in &px {
        let [b, g, r, a] = p.to_le_bytes();
        if a > 127 {
            s += (r as f32 + g as f32 + b as f32) / 765.0;
            n += 1.0;
        }
    }
    (n > 16.0).then(|| s / n)
}

/// The first (largest) level that passes `want`, else the smallest, decoded
/// (B G R A a texel).
fn level_pixels(t: &crate::asset::TextureEntry, blob: &[u8], want: &dyn Fn(&crate::asset::Level) -> bool) -> Option<(u32, u32, Vec<u32>)> {
    let mut off = t.data[0] as usize;
    let mut pick = None;
    for l in &t.levels {
        pick = Some((off, l));
        if want(l) {
            break;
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
    Some((l.width, l.height, px))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mesh_is_in_range_from_its_edge() {
        assert_eq!(lod_range(0.0, 0.0, 50.0), None);
        // standing on a 3.4 km mesh, 1.6 km from its middle
        let r = lod_range(0.0, 1000.0, 3400.0).unwrap();
        assert!(r[0] == 0.0 && r[1] > 1600.0);
        // a near and a far version still hand over at one distance
        assert_eq!(lod_range(0.0, 200.0, 5.0).unwrap()[1], lod_range(200.0, 0.0, 5.0).unwrap()[0]);
        assert!((radius(&[0.0, 0.0, 0.0, 6.0, 0.0, 8.0]) - 5.0).abs() < 1e-5);
    }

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

}
