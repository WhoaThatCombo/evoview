// SPDX-License-Identifier: GPL-3.0-or-later

//! The driver in an AC1 car, as AC1 seats him:
//!
//! * `data/driver3d.ini` [MODEL] NAME: the driver model,
//!   `content/driver/<NAME>.kn5` - skinned meshes (suit, gloves, shoes,
//!   helmet, head) over one node skeleton.
//! * `driver_base_pos.knh` in the car folder: the seated pose - the
//!   driver kn5's node tree again with each node's LOCAL matrix, already
//!   placing him in the car's kn5 space.
//! * `animations/steer.ksanim`: the arms (and head) from full left to full
//!   right lock; its middle frame is the wheel straight ahead.
//!
//! The pose (knh, then steer's middle frame over it) is baked into car-space
//! meshes. Every driver node becomes a bone of the car (`drv:<node>`, bind =
//! that seated pose) and the skinned meshes keep their weights on them, so
//! steer.ksanim plays as the rig's DrvSteer slot (carrig.rs) and the hands
//! follow the wheel. A car with too many bones of its own for the driver's
//! gets him baked still, on CAR_BODY. Textures come from the driver kn5, and a
//! car skin's files (suit / helmet / gloves textures of the same names)
//! override them, as AC1 does.
//!
//! Formats (little-endian; a string is a u32 length then bytes):
//!   knh     node: name, 16 f32 local matrix, u32 children, children...
//!   ksanim  i32 version, i32 tracks; a track: name, i32 frames, frames:
//!           v1 16 f32 matrix, v2 rotation quaternion (x y z w),
//!           translation 3 f32, scale 3 f32

use super::kn5scene::{self, M16};
use glam::{Mat3, Mat4, Quat, Vec2, Vec3};
use rustyac_content::kn5::{Kn5, Kn5Reader, MeshInfo, NodeClass};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

struct Rd<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Rd<'a> {
    fn u32(&mut self) -> Option<u32> {
        let v = self.b.get(self.at..self.at + 4)?;
        self.at += 4;
        Some(u32::from_le_bytes([v[0], v[1], v[2], v[3]]))
    }
    fn f32(&mut self) -> Option<f32> {
        self.u32().map(f32::from_bits)
    }
    fn string(&mut self) -> Option<String> {
        let n = self.u32()? as usize;
        if n > 4096 {
            return None;
        }
        let v = self.b.get(self.at..self.at + n)?;
        self.at += n;
        Some(String::from_utf8_lossy(v).into_owned())
    }
    fn m16(&mut self) -> Option<M16> {
        let mut m = [0.0f32; 16];
        for x in m.iter_mut() {
            *x = self.f32()?;
        }
        Some(m)
    }
}

/// A knh: every node's (local, world) matrix by name (upper case).
pub fn parse_knh(b: &[u8]) -> HashMap<String, (M16, M16)> {
    fn node(r: &mut Rd, out: &mut HashMap<String, (M16, M16)>, parent: &M16, depth: usize) -> Option<()> {
        let name = r.string()?;
        let m = r.m16()?;
        let n = r.u32()?;
        let w = kn5scene::mul(&m, parent);
        out.insert(name.to_ascii_uppercase(), (m, w));
        if depth > 64 || n > 4096 {
            return None;
        }
        for _ in 0..n {
            node(r, out, &w, depth + 1)?;
        }
        Some(())
    }
    let mut out = HashMap::new();
    let mut r = Rd { b, at: 0 };
    let _ = node(&mut r, &mut out, &kn5scene::ID, 0);
    out
}

/// A ksanim: (node name upper case, its local matrix per frame).
pub fn parse_ksanim(b: &[u8]) -> Vec<(String, Vec<M16>)> {
    let mut r = Rd { b, at: 0 };
    let mut out = Vec::new();
    let Some(ver) = r.u32() else { return out };
    let Some(n) = r.u32() else { return out };
    if n > 4096 {
        return out;
    }
    for _ in 0..n {
        let Some(name) = r.string() else { break };
        let Some(nf) = r.u32().filter(|n| *n < 100_000) else { break };
        let mut frames = Vec::with_capacity(nf as usize);
        for _ in 0..nf {
            let m = if ver == 1 {
                r.m16()
            } else {
                (|| {
                    let q = Quat::from_xyzw(r.f32()?, r.f32()?, r.f32()?, r.f32()?);
                    let t = Vec3::new(r.f32()?, r.f32()?, r.f32()?);
                    let s = Vec3::new(r.f32()?, r.f32()?, r.f32()?);
                    // row-vector, as the kn5 stores it: glam's column-vector
                    // matrix read out column by column
                    Some(Mat4::from_scale_rotation_translation(s, q.normalize(), t).to_cols_array())
                })()
            };
            let Some(m) = m else { return out };
            frames.push(m);
        }
        out.push((name.to_ascii_uppercase(), frames));
    }
    out
}

/// The driver, posed: his kn5 and every node's world matrix in the car's
/// kn5 space.
pub struct Driver {
    pub kn5: Kn5,
    pub path: PathBuf,
    pub world: Vec<M16>,
    /// each node's local matrix in that pose (a top node's: its world)
    pub local: Vec<M16>,
    /// left out everywhere (EVOVIEW_AC1_DRIVER_HIDE)
    pub hidden: Vec<bool>,
    /// what the in-car cameras hide: helmet, face (`head_nodes`)
    pub head: Vec<bool>,
    /// steer.ksanim: (node name upper case, local per frame)
    pub steer: Vec<(String, Vec<M16>)>,
    /// [STEER_ANIMATION] LOCK: wheel degrees from the clip's middle to its end
    pub steer_lock: f32,
}

impl Driver {
    /// The bone name of each node in the car's skeleton (unique: a few
    /// mesh nodes share a name).
    pub fn bone_names(&self) -> Vec<String> {
        let mut seen: HashMap<String, usize> = HashMap::new();
        self.kn5.nodes.iter().map(|n| {
            let base = format!("{}{}", crate::driver::BONE_PREFIX, n.name);
            let c = seen.entry(base.to_ascii_uppercase()).or_insert(0);
            *c += 1;
            if *c == 1 { base } else { format!("{base}#{c}") }
        }).collect()
    }

    /// The steer clip as an animation of the car skeleton's driver bones.
    pub fn steer_anim(&self) -> Option<crate::load::Animation> {
        let names = self.bone_names();
        let mut by_up: HashMap<String, usize> = HashMap::new();
        for (i, n) in self.kn5.nodes.iter().enumerate() {
            by_up.entry(n.name.display().to_ascii_uppercase()).or_insert(i);
        }
        let tracks: Vec<crate::load::Track> = self.steer.iter()
            // ⚠ AC1's clip runs from full RIGHT to full left; evoview's wheel
            // angle is + = right (carrig: frame = mid + mid x angle / range):
            // as it came, the hands turned against the rim (measured with
            // EVOVIEW_AC1_DRIVER_LOG: 30 deg put the left hand 18 cm off it)
            .filter_map(|(n, f)| by_up.get(n).map(|&i| crate::load::Track { bone: names[i].clone(), frames: f.iter().rev().copied().collect() }))
            .collect();
        let frames = tracks.iter().map(|t| t.frames.len()).max().unwrap_or(0);
        (frames >= 3).then(|| crate::load::Animation { name: "ac1_steer".into(), fps: 30.0, tracks, frames })
    }
}

/// EVOVIEW_DRIVER=0 turns the driver off (as for EVO cars).
pub fn load(car_dir: &Path) -> Option<Driver> {
    if crate::driver::setting().is_none() {
        return None;
    }
    let log = crate::envc::var_os("EVOVIEW_AC1_DRIVER_LOG").is_some();
    let ini = super::car::data_file(car_dir, "driver3d.ini");
    if log {
        println!("ac1 driver: driver3d.ini = {:?}", ini);
    }
    let name = ini.as_deref().and_then(|t| super::car::ini_get(t, "MODEL", "NAME")).unwrap_or_else(|| "driver".into());
    let root = super::install()?;
    let path = root.join("content").join("driver").join(format!("{name}.kn5"));
    let path = if path.is_file() { path } else { root.join("content").join("driver").join("driver.kn5") };
    let knh = std::fs::read(car_dir.join("driver_base_pos.knh")).ok().map(|b| parse_knh(&b));
    let Some(knh) = knh.filter(|k| !k.is_empty()) else {
        println!("ac1 driver: no driver_base_pos.knh - no driver");
        return None;
    };
    let kn5 = match super::kn5dec::open(&path, true) {
        Ok(k) => k,
        Err(e) => {
            println!("ac1 driver: {}: {e}", path.display());
            return None;
        }
    };
    // the steer animation's middle frame: hands on the wheel, straight ahead
    let steer_name = ini.as_deref().and_then(|t| super::car::ini_get(t, "STEER_ANIMATION", "NAME")).unwrap_or_else(|| "steer.ksanim".into());
    let steer = std::fs::read(car_dir.join("animations").join(&steer_name)).ok().map(|b| parse_ksanim(&b)).unwrap_or_default();
    let steer_mid: HashMap<String, M16> = steer.iter()
        .filter_map(|(n, f)| f.get(f.len() / 2).map(|m| (n.clone(), *m)))
        .collect();
    let mut world: Vec<M16> = Vec::with_capacity(kn5.nodes.len());
    let mut local: Vec<M16> = Vec::with_capacity(kn5.nodes.len());
    let (mut from_knh, mut from_steer) = (0, 0);
    for n in &kn5.nodes {
        let up = n.name.display().to_ascii_uppercase();
        let parent = n.parent.filter(|p| *p < world.len());
        // a node the knh has whose kn5 parent it does not (the FBX root:
        // the knh hangs DRIVER:DRIVER under its own SCENE_ROOT chain) takes
        // its whole world from the knh
        let parent_in_knh = parent.map_or(false, |p| knh.contains_key(&kn5.nodes[p].name.display().to_ascii_uppercase()));
        if let (Some((_, w)), false) = (knh.get(&up), parent_in_knh) {
            from_knh += 1;
            world.push(*w);
            local.push(match parent {
                Some(p) => kn5scene::mul(w, &kn5scene::inverse(&world[p])),
                None => *w,
            });
            continue;
        }
        let own = if let Some(m) = steer_mid.get(&up) {
            from_steer += 1;
            *m
        } else if let Some((m, _)) = knh.get(&up) {
            from_knh += 1;
            *m
        } else {
            kn5scene::flat(&n.matrix)
        };
        let m = match parent {
            Some(p) => kn5scene::mul(&own, &world[p]),
            None => own,
        };
        world.push(m);
        local.push(own);
    }
    if log {
        let mut names: Vec<&String> = knh.keys().collect();
        names.sort();
        println!("ac1 driver: {} ({} nodes): {} posed by the knh ({} entries), {} by {steer_name} ({} tracks, {} frames)",
            path.display(), kn5.nodes.len(), from_knh, knh.len(), from_steer, steer.len(), steer.first().map_or(0, |s| s.1.len()));
        println!("  knh: {:?}", names);
        for k in ["SCENE_ROOT", "MODEL: STEER.FBX", "FBX: STEER.FBX", "DRIVER:DRIVER"] {
            if let Some((l, w)) = knh.get(k) {
                println!("  knh {k}: local {l:?}\n      world {w:?}");
            }
        }
        for (i, n) in kn5.nodes.iter().enumerate() {
            let w = &world[i];
            println!("  node {i} {} {:?} parent {:?} at ({:.3} {:.3} {:.3})", n.name, n.class, n.parent, w[12], w[13], w[14]);
        }
    }
    // [HIDE_OBJECT_n] are what AC1 hides in the cockpit camera (helmet,
    // face: the head would fill the view): `head`, which evoview hides there
    // too. EVOVIEW_AC1_DRIVER_HIDE=1 leaves them out everywhere.
    let hide: Vec<String> = ini.as_deref().map(|t| {
        (0..32).filter_map(|i| super::car::ini_get(t, &format!("HIDE_OBJECT_{i}"), "NAME"))
            .map(|n| n.to_ascii_uppercase()).collect()
    }).unwrap_or_default();
    let head = head_nodes(&kn5.nodes.iter().map(|n| (n.name.display().to_ascii_uppercase(), n.parent)).collect::<Vec<_>>(), &hide);
    let hidden = if crate::envc::var_os("EVOVIEW_AC1_DRIVER_HIDE").is_some() { head.clone() } else { vec![false; kn5.nodes.len()] };
    let steer_lock = ini.as_deref().and_then(|t| super::car::ini_get(t, "STEER_ANIMATION", "LOCK"))
        .and_then(|v| v.parse::<f32>().ok()).filter(|v| *v > 10.0).unwrap_or(360.0);
    Some(Driver { kn5, path, world, local, hidden, head, steer, steer_lock })
}

/// Which nodes (name in capitals, parent) are the driver's head: the car's
/// HIDE_OBJECT names, and whatever is called a helmet, face, visor or head
/// (cars list them unevenly), with all below them.
fn head_nodes(nodes: &[(String, Option<usize>)], hide: &[String]) -> Vec<bool> {
    let mut out: Vec<bool> = Vec::with_capacity(nodes.len());
    for (name, parent) in nodes {
        let own = hide.contains(name)
            || (!name.contains("SURFACE") && ["HELMET", "FACE", "VISOR", "GOGGLES", "HEAD"].iter().any(|k| name.contains(k)));
        out.push(own || parent.is_some_and(|p| out.get(p).copied().unwrap_or(false)));
    }
    out
}

fn f32_at(b: &[u8], at: usize) -> f32 {
    f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// One of the driver's meshes posed: a skinned mesh blends its bones'
/// (inverse bind x posed world), a plain one takes its node's world. With
/// each vertex's four (driver node, weight) pairs: a plain mesh hangs
/// whole on its own node.
pub fn mesh_data(d: &Driver, r: &mut Kn5Reader, node: usize, mesh: &MeshInfo) -> std::io::Result<(kn5scene::MeshData, Vec<[(usize, f32); 4]>)> {
    if d.kn5.nodes[node].class != NodeClass::SkinnedMesh || mesh.bones.is_empty() {
        let md = kn5scene::mesh_data(r, mesh, &d.world[node])?;
        let w = vec![[(node, 1.0), (node, 0.0), (node, 0.0), (node, 0.0)]; md.verts()];
        return Ok((md, w));
    }
    let mut by_name: HashMap<String, usize> = HashMap::new();
    for (i, n) in d.kn5.nodes.iter().enumerate() {
        by_name.entry(n.name.display().to_ascii_uppercase()).or_insert(i);
    }
    let bone_node: Vec<usize> = mesh.bones.iter()
        .map(|(name, _)| by_name.get(&name.display().to_ascii_uppercase()).copied().unwrap_or(node)).collect();
    // each bone: its inverse bind times its posed world (row-vector)
    let skin: Vec<Mat4> = mesh.bones.iter().map(|(name, bind)| {
        let w = by_name.get(&name.display().to_ascii_uppercase()).map_or(d.world[node], |&i| d.world[i]);
        Mat4::from_cols_array(&kn5scene::mul(&kn5scene::flat(bind), &w))
    }).collect();
    let raw = r.vertex_bytes(mesh)?;
    let idx16 = r.indices(mesh)?;
    let stride = mesh.vertex_stride as usize;
    let n = mesh.vertex_count as usize;
    let mut pos = Vec::with_capacity(n);
    let mut nrm = Vec::with_capacity(n);
    let mut uv = Vec::with_capacity(n);
    let mut tan = Vec::with_capacity(n);
    let mut wts: Vec<[(usize, f32); 4]> = Vec::with_capacity(n);
    for v in raw.chunks_exact(stride) {
        let p = Vec3::new(f32_at(v, 0), f32_at(v, 4), f32_at(v, 8));
        let nn = Vec3::new(f32_at(v, 12), f32_at(v, 16), f32_at(v, 20));
        let t = Vec3::new(f32_at(v, 32), f32_at(v, 36), f32_at(v, 40));
        let mut m = Mat4::ZERO;
        let mut wsum = 0.0;
        let mut vw = [(node, 0.0f32); 4];
        for k in 0..4 {
            let w = f32_at(v, 44 + 4 * k);
            let bi = f32_at(v, 60 + 4 * k);
            if w > 0.0 && bi >= 0.0 {
                if let Some(s) = skin.get(bi as usize) {
                    m += *s * w;
                    wsum += w;
                    vw[k] = (bone_node[bi as usize], w);
                }
            }
        }
        if wsum > 1e-4 {
            for x in vw.iter_mut() {
                x.1 /= wsum;
            }
        } else {
            vw = [(node, 1.0), (node, 0.0), (node, 0.0), (node, 0.0)];
        }
        wts.push(vw);
        let m = if wsum > 1e-4 { m * (1.0 / wsum) } else { Mat4::from_cols_array(&d.world[node]) };
        let m3 = Mat3::from_mat4(m);
        pos.push(m.transform_point3(p));
        let nw = (m3 * nn).normalize_or_zero();
        nrm.push(if nw == Vec3::ZERO { Vec3::Y } else { nw });
        uv.push(Vec2::new(f32_at(v, 24), f32_at(v, 28)));
        tan.push((m3 * t).normalize_or_zero());
    }
    // a mirroring skin (an FBX rig turned into AC1's handedness) turns the
    // triangles round, as a mirroring node matrix does for a plain mesh
    let mirrored = skin.iter().filter(|m| Mat3::from_mat4(**m).determinant() < 0.0).count() * 2 > skin.len();
    if crate::envc::var_os("EVOVIEW_AC1_DRIVER_LOG").is_some() {
        println!("  skin {}: {} of {} bone matrices mirror", d.kn5.nodes[node].name, skin.iter().filter(|m| Mat3::from_mat4(**m).determinant() < 0.0).count(), skin.len());
    }
    Ok((kn5scene::finish(pos, nrm, uv, tan, idx16, mirrored), wts))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_head_goes_and_the_hands_stay() {
        let n = |s: &str, p: Option<usize>| (s.to_string(), p);
        let nodes = [n("DRIVER", None), n("DRIVER:GEO_DRIVER_BODY", Some(0)), n("DRIVER:HANDS", Some(0)), n("DRIVER:HELMET", Some(0)), n("GLASS_1", Some(3)), n("ODD", Some(0))];
        assert_eq!(head_nodes(&nodes, &["ODD".to_string()]), [false, false, false, true, true, true]);
    }

    fn s(b: &mut Vec<u8>, t: &str) {
        b.extend_from_slice(&(t.len() as u32).to_le_bytes());
        b.extend_from_slice(t.as_bytes());
    }
    fn m(b: &mut Vec<u8>, x: &M16) {
        for v in x {
            b.extend_from_slice(&v.to_le_bytes());
        }
    }

    #[test]
    fn knh_nests_worlds() {
        let mut t = kn5scene::ID;
        t[12] = 1.0;
        let mut b = Vec::new();
        s(&mut b, "Root");
        m(&mut b, &t);
        b.extend_from_slice(&1u32.to_le_bytes());
        s(&mut b, "Child");
        m(&mut b, &t);
        b.extend_from_slice(&0u32.to_le_bytes());
        let k = parse_knh(&b);
        assert_eq!(k.len(), 2);
        assert_eq!(k["CHILD"].0[12], 1.0);
        assert_eq!(k["CHILD"].1[12], 2.0);
    }

    #[test]
    fn ksanim_v1_and_v2() {
        let mut b = Vec::new();
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        s(&mut b, "Arm");
        b.extend_from_slice(&2u32.to_le_bytes());
        m(&mut b, &kn5scene::ID);
        m(&mut b, &kn5scene::ID);
        let a = parse_ksanim(&b);
        assert_eq!(a[0].0, "ARM");
        assert_eq!(a[0].1.len(), 2);
        // v2: a quarter turn about y, moved 1 m in x
        let mut b = Vec::new();
        b.extend_from_slice(&2u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        s(&mut b, "Arm");
        b.extend_from_slice(&1u32.to_le_bytes());
        let q = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
        for v in [q.x, q.y, q.z, q.w, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        let a = parse_ksanim(&b);
        let f = a[0].1[0];
        // row-vector: translation in the last row; +x turns to -z
        assert!((f[12] - 1.0).abs() < 1e-6);
        let p = Mat4::from_cols_array(&f).transform_point3(Vec3::X);
        assert!((p - Vec3::new(1.0, 0.0, -1.0)).length() < 1e-5, "{p}");
    }
}
