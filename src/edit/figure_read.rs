//! One of the game's figures or parked cars as plain triangles, standing as
//! its own movement has it at one moment, with a colour at every corner - for
//! the track editor, which draws thousands of small shapes without pictures.
//! (A part of load.rs: it reads meshes, clips and materials with its means.)

use super::*;
use glam::Vec3;

pub struct Model {
    /// place, normal, colour in linear light
    pub v: Vec<(Vec3, Vec3, [f32; 3])>,
    pub i: Vec<u32>,
    /// how far it moves about while its clip runs: from its middle at the
    /// start to where it is farthest
    pub roams: Vec3,
}

pub fn open(pkg: &Path) -> Option<Vfs> {
    Some(Vfs::package_track(crate::pkg::Package::open_whole(pkg).ok()?, "none"))
}

/// How the game's own scenes place the meshes `want` picks: scene, mesh,
/// place, turn, size.
#[cfg(test)]
pub fn placed(vfs: &mut Vfs, want: &dyn Fn(&str) -> bool) -> Vec<(String, String, [f32; 3], [f32; 3], [f32; 3])> {
    let mut out = Vec::new();
    let keys: Vec<String> = vfs.table.entries.keys().filter(|k| k.ends_with(".scene") && k.starts_with("content/tracks/")).cloned().collect();
    for k in keys {
        let d = vfs.read(&k);
        let g = parse_scene_graph(&d, glam::Mat4::IDENTITY);
        for i in g.statics.iter().chain(&g.instances).filter(|i| want(&i.path.to_lowercase())) {
            out.push((k.clone(), i.path.to_string(), i.pos, i.euler, i.scale));
        }
    }
    out
}

/// The colours of a picture, small: (width, height, pixels in linear light).
fn small(t: &Tex) -> Option<(usize, usize, Vec<[f32; 3]>)> {
    let mut at = 0usize;
    let (mut w, mut h) = (t.width as usize, t.height as usize);
    for l in &t.levels {
        let n = l.bytes as usize;
        if w.max(h) <= 256 || at + n >= t.data.len() {
            let d = t.data.get(at..at + n)?;
            // (whole blocks)
            let (bw, bh) = (w.div_ceil(4) * 4, h.div_ceil(4) * 4);
            let mut px = vec![0u32; bw * bh];
            match t.format.as_str() {
                "bc7" => texture2ddecoder::decode_bc7(d, bw, bh, &mut px).ok()?,
                "bc1" => texture2ddecoder::decode_bc1(d, bw, bh, &mut px).ok()?,
                "bc3" => texture2ddecoder::decode_bc3(d, bw, bh, &mut px).ok()?,
                _ => return None,
            }
            let lin = |v: u32| ((v & 255) as f32 / 255.0).powf(2.2);
            return Some((bw, bh, px.iter().map(|p| [lin(p >> 16), lin(p >> 8), lin(*p)]).collect()));
        }
        at += n;
        (w, h) = ((w / 2).max(1), (h / 2).max(1));
    }
    None
}

/// `part`: how far into its movement, 0..1. The finest level with at most
/// `most` triangles.
pub fn read(vfs: &mut Vfs, path: &str, part: f32, most: usize) -> Option<Model> {
    let key = vfs.find(path, None)?;
    let d = vfs.read(&key);
    let mut lods: Vec<Lod> = read_mesh_lods(&d).into_iter().map(|l| l.1).filter(|l| !l.shadow_proxy && !l.indices.is_empty() && !l.positions.is_empty()).collect();
    // (the last ones of some have no bones: they stand stiff, another way round)
    if lods.iter().any(|l| !l.bones.is_empty()) {
        lods.retain(|l| !l.bones.is_empty());
    }
    let k = lods.iter().position(|l| l.indices.len() / 3 <= most).unwrap_or(lods.len().checked_sub(1)?);
    let l = lods.swap_remove(k);
    let n = l.positions.len() / 12;
    let f3 = |b: &[u8], i: usize| -> Vec3 {
        let f = |k: usize| b.get(i * 12 + k * 4..i * 12 + k * 4 + 4).map_or(0.0, |b| f32::from_le_bytes(b.try_into().unwrap()));
        Vec3::new(f(0), f(1), f(2))
    };
    let f1 = |b: &[u8], i: usize| b.get(i * 4..i * 4 + 4).map_or(0.0, |b| f32::from_le_bytes(b.try_into().unwrap()));
    // ---- where its clip has it
    let anim = (!l.anim.is_empty()).then(|| vfs.find(&l.anim, None)).flatten().and_then(|k| { let b = vfs.read(&k); read_animation(&b, &base_of(&k)) });
    let skel = (!l.bones.is_empty() && l.bone_idx.len() >= n * 16 && l.bone_wgt.len() >= n * 16).then(|| Skeleton::build(l.bones.clone()));
    let bent = |pose: &[[f32; 16]], i: usize| -> (Vec3, Vec3) {
        let (p, q) = (f3(&l.positions, i), f3(&l.normals, i));
        let (mut a, mut b, mut sum) = (Vec3::ZERO, Vec3::ZERO, 0.0f32);
        for k in 0..4 {
            let w = f1(&l.bone_wgt, i * 4 + k);
            let Some(m) = pose.get(f1(&l.bone_idx, i * 4 + k) as usize).filter(|_| w > 0.0) else { continue };
            let row = |r: usize| Vec3::new(m[r * 4], m[r * 4 + 1], m[r * 4 + 2]);
            let turn = |v: Vec3| row(0) * v.x + row(1) * v.y + row(2) * v.z;
            a += (turn(p) + row(3)) * w;
            b += turn(q) * w;
            sum += w;
        }
        if sum > 0.01 { (a / sum, b.normalize_or(Vec3::Y)) } else { (p, q) }
    };
    let long = anim.as_ref().map_or(0.0, |a| a.frames as f32 / a.fps.max(1.0));
    let pose = skel.as_ref().map(|s| s.pose(anim.as_ref(), long * part.clamp(0.0, 0.999)));
    let mut roams = Vec3::ZERO;
    if let (Some(s), Some(a)) = (&skel, &anim) {
        let mid = |t: f32| { let p = s.pose(Some(a), t); let step = (n / 60).max(1); (0..n).step_by(step).map(|i| bent(&p, i).0).sum::<Vec3>() / n.div_ceil(step) as f32 };
        let m0 = mid(0.0);
        for k in 1..12 {
            let d = mid(long * k as f32 / 12.0) - m0;
            if d.length() > roams.length() {
                roams = d;
            }
        }
    }
    // ---- its colours
    let mut v: Vec<(Vec3, Vec3, [f32; 3])> = (0..n).map(|i| {
        let (p, q) = match &pose { Some(m) => bent(m, i), None => (f3(&l.positions, i), f3(&l.normals, i)) };
        (p, q, [0.35; 3])
    }).collect();
    let mut idx = Vec::new();
    for b in &l.batches {
        let tri = l.indices.get(b.start as usize..(b.start + b.count) as usize).unwrap_or(&[]);
        if material_is_helper(&b.material) {
            continue;
        }
        idx.extend(tri.iter().filter(|i| (**i as usize) < n));
        let m = vfs.find(&b.material, None).and_then(|k| { let d = vfs.read(&k); read_material_vfs(vfs, &d, &base_of(&k)) });
        let Some(m) = m else { continue };
        let slot = |want: &[&str]| slots_in_order(&m.slots).into_iter().find(|s| { let k = s.0.to_lowercase(); want.iter().any(|w| k.contains(w)) }).map(|s| s.1);
        let tex = slot(&["albedo", "diffuse", "basecolor"]).and_then(|t| vfs.find(&t, None)).and_then(|k| vfs.texture(&k, 0)).and_then(|t| small(&t));
        // (a colour of its own: a car's paint; the first by name, or a map's
        // cars changed colour from one start to the next)
        let own = m.colors.iter().filter(|c| { let k = c.0.to_lowercase(); k.contains("albedo") || k.contains("basecolor") || k.contains("diffuse") }).filter(|c| c.1.len() >= 3).min_by_key(|c| c.0).map(|c| c.1).map_or([1.0f32; 3], |c| [c[0], c[1], c[2]].map(|x| x.clamp(0.0, 1.0)));
        for &i in tri.iter().filter(|i| (**i as usize) < n) {
            let i = i as usize;
            let c = match &tex {
                Some((w, h, px)) => {
                    let at = |k: usize, n: usize| { let x = f1(&l.uvs, i * 2 + k); ((x - x.floor()) * n as f32) as usize % n };
                    px[at(1, *h) * w + at(0, *w)]
                }
                None => [0.35; 3],
            };
            v[i].2 = [0, 1, 2].map(|k| c[k] * own[k]);
        }
    }
    idx.truncate(idx.len() / 3 * 3);
    (!idx.is_empty()).then_some(Model { v, i: idx, roams })
}
