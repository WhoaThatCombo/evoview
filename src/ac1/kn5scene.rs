// SPDX-License-Identifier: GPL-3.0-or-later

//! What the AC1 car and track loaders share: a kn5's node transforms and
//! visibility, its meshes as evoview's vertex streams, and its textures.
//!
//! Matrices: the kn5 stores row-vector matrices (a point is `p x M`, the
//! translation in the fourth row), the same convention evoview's Skeleton and
//! scene code use, so a node's 16 floats are taken as they are.

use crate::asset::{Level, TextureEntry};
use crate::load::{affine_inverse, mat_mul, IDENTITY};
use glam::{Mat3, Mat4, Vec2, Vec3};
use rustyac_content::kn5::{Kn5, Kn5Reader, MeshInfo, NodeClass};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

pub type M16 = [f32; 16];

pub fn flat(m: &rustyac_content::kn5::Matrix) -> M16 {
    let mut o = [0.0f32; 16];
    for r in 0..4 {
        for c in 0..4 {
            o[r * 4 + c] = m[r][c];
        }
    }
    o
}

/// Every node's matrix in the model (its own times its parents'). Parents
/// come before children in the list.
pub fn worlds(k: &Kn5) -> Vec<M16> {
    let mut w: Vec<M16> = Vec::with_capacity(k.nodes.len());
    for n in &k.nodes {
        let own = flat(&n.matrix);
        let m = match n.parent {
            Some(p) if p < w.len() => mat_mul(&own, &w[p]),
            _ => own,
        };
        w.push(m);
    }
    w
}

/// Which nodes are drawn: a node is out when it or any parent is inactive or
/// `hide` says so; a mesh also when the file marks it invisible or not
/// renderable (collision-only meshes, AC_POBJECTs, camera helpers).
pub fn shown(k: &Kn5, hide: &dyn Fn(usize) -> bool) -> Vec<bool> {
    let mut s: Vec<bool> = Vec::with_capacity(k.nodes.len());
    for (i, n) in k.nodes.iter().enumerate() {
        let parent_ok = n.parent.map_or(true, |p| s.get(p).copied().unwrap_or(true));
        let mesh_ok = n.mesh.as_ref().map_or(true, |m| m.is_visible && m.is_renderable);
        s.push(parent_ok && n.active && mesh_ok && !hide(i));
    }
    s
}

/// The nearest ancestor (or the node itself) whose name passes `pred`.
pub fn ancestor(k: &Kn5, mut i: usize, pred: &dyn Fn(&str) -> bool) -> Option<usize> {
    loop {
        if pred(&k.nodes[i].name.display()) {
            return Some(i);
        }
        i = k.nodes[i].parent?;
    }
}

/// One mesh's streams, transformed by `m` (row-vector), as evoview stores
/// them: positions 3, normals 3, uvs 2, tangents 4 (xyz + handedness) floats
/// a vertex, u32 indices. A mirroring matrix has its triangles turned round
/// so they still face out.
pub struct MeshData {
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub uvs: Vec<f32>,
    pub tangents: Vec<f32>,
    pub indices: Vec<u32>,
}

impl MeshData {
    pub fn verts(&self) -> usize {
        self.positions.len() / 3
    }
}

fn f32_at(b: &[u8], at: usize) -> f32 {
    f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

pub fn mesh_data(r: &mut Kn5Reader, mesh: &MeshInfo, m: &M16) -> std::io::Result<MeshData> {
    let raw = r.vertex_bytes(mesh)?;
    let idx16 = r.indices(mesh)?;
    let stride = mesh.vertex_stride as usize;
    let n = mesh.vertex_count as usize;
    // glam is column-vector: the row-major row-vector matrix, read column-major
    let g = Mat4::from_cols_array(m);
    let g3 = Mat3::from_mat4(g);
    let det = g3.determinant();
    let nm = if det.abs() > 1e-12 { g3.inverse().transpose() } else { g3 };
    let mut pos = Vec::with_capacity(n);
    let mut nrm = Vec::with_capacity(n);
    let mut uv = Vec::with_capacity(n);
    let mut tan = Vec::with_capacity(n);
    for v in raw.chunks_exact(stride) {
        let p = Vec3::new(f32_at(v, 0), f32_at(v, 4), f32_at(v, 8));
        let nn = Vec3::new(f32_at(v, 12), f32_at(v, 16), f32_at(v, 20));
        let t = Vec3::new(f32_at(v, 32), f32_at(v, 36), f32_at(v, 40));
        pos.push(g.transform_point3(p));
        let nw = (nm * nn).normalize_or_zero();
        nrm.push(if nw == Vec3::ZERO { Vec3::Y } else { nw });
        uv.push(Vec2::new(f32_at(v, 24), f32_at(v, 28)));
        tan.push((g3 * t).normalize_or_zero());
    }
    Ok(finish(pos, nrm, uv, tan, idx16, det < 0.0))
}

/// Posed vertices to evoview's streams: indices checked (and turned round
/// when `flip`, a mirroring matrix), the tangents' handedness from the
/// triangles.
pub fn finish(pos: Vec<Vec3>, nrm: Vec<Vec3>, uv: Vec<Vec2>, tan: Vec<Vec3>, idx16: Vec<u16>, flip: bool) -> MeshData {
    let n = pos.len();
    let mut indices: Vec<u32> = idx16.iter().map(|&i| i as u32).collect();
    // drop triangles that index past the vertices (a broken file must not
    // reach the GPU)
    let ok = |t: &[u32]| t.iter().all(|&i| (i as usize) < n);
    if !indices.chunks_exact(3).all(ok) {
        indices = indices.chunks_exact(3).filter(|t| ok(t)).flatten().copied().collect();
    }
    indices.truncate(indices.len() / 3 * 3);
    if flip {
        for t in indices.chunks_exact_mut(3) {
            t.swap(1, 2);
        }
    }
    // the tangent's handedness from the triangles' dP/dv
    let mut bit = vec![Vec3::ZERO; n];
    for t in indices.chunks_exact(3) {
        let (a, b, c) = (t[0] as usize, t[1] as usize, t[2] as usize);
        let (dp1, dp2) = (pos[b] - pos[a], pos[c] - pos[a]);
        let (du1, du2) = (uv[b] - uv[a], uv[c] - uv[a]);
        let d = du1.x * du2.y - du2.x * du1.y;
        if d.abs() < 1e-12 {
            continue;
        }
        let bv = (dp2 * du1.x - dp1 * du2.x) / d;
        for k in [a, b, c] {
            bit[k] += bv;
        }
    }
    let mut out = MeshData {
        positions: Vec::with_capacity(n * 3),
        normals: Vec::with_capacity(n * 3),
        uvs: Vec::with_capacity(n * 2),
        tangents: Vec::with_capacity(n * 4),
        indices,
    };
    for i in 0..n {
        out.positions.extend_from_slice(&pos[i].to_array());
        out.normals.extend_from_slice(&nrm[i].to_array());
        out.uvs.extend_from_slice(&uv[i].to_array());
        let t = tan[i];
        let w = if nrm[i].cross(t).dot(bit[i]) < 0.0 { -1.0 } else { 1.0 };
        out.tangents.extend_from_slice(&[t.x, t.y, t.z, w]);
    }
    out
}

/// `a * b`, row-vector (first a, then b).
pub fn mul(a: &M16, b: &M16) -> M16 {
    mat_mul(a, b)
}

/// `inverse(m)` for an affine matrix.
pub fn inverse(m: &M16) -> M16 {
    affine_inverse(m)
}

pub const ID: M16 = IDENTITY;

/// Where a texture's bytes are.
#[derive(Clone)]
pub enum TexSrc {
    /// a file of its own (a skin's)
    File(PathBuf),
    /// embedded in a kn5: (index into the loader's kn5 list, its entry)
    Kn5(usize, rustyac_content::kn5::TextureEntry),
}

/// The textures a scene's materials name, decoded once each, by lower-case
/// name: their index into the scene's textures.
pub struct Textures {
    pub by_name: HashMap<String, usize>,
    pub missing: Vec<String>,
    /// (lower-case name -> where it is): skin files first, then the kn5s
    pub sources: HashMap<String, TexSrc>,
}

impl Textures {
    pub fn new() -> Self {
        Textures { by_name: HashMap::new(), missing: Vec::new(), sources: HashMap::new() }
    }

    /// Register a kn5's embedded textures (first one of a name wins).
    pub fn add_kn5(&mut self, ki: usize, k: &Kn5) {
        for t in &k.textures {
            self.sources.entry(t.name.display().to_lowercase()).or_insert_with(|| TexSrc::Kn5(ki, t.clone()));
        }
    }

    /// Files in `dir` (a skin folder) override textures of the same name.
    pub fn add_folder(&mut self, dir: &Path) {
        let Ok(rd) = std::fs::read_dir(dir) else { return };
        for e in rd.flatten() {
            let p = e.path();
            if !p.is_file() {
                continue;
            }
            let ext = p.extension().map(|x| x.to_string_lossy().to_lowercase()).unwrap_or_default();
            if !matches!(ext.as_str(), "dds" | "png" | "jpg" | "jpeg") {
                continue;
            }
            if let Some(n) = p.file_name() {
                self.sources.insert(n.to_string_lossy().to_lowercase(), TexSrc::File(p.clone()));
            }
        }
    }
}

/// Decode the textures `wanted` names (lower case) and append them; fills
/// `t.by_name`. `max_dim` caps the size (0 = none). Up to two threads.
pub fn load_textures(
    t: &mut Textures,
    wanted: &[String],
    kn5_paths: &[PathBuf],
    max_dim: u32,
    tag: &str,
    push: &mut dyn FnMut(Vec<u8>) -> [u64; 2],
    textures: &mut Vec<TextureEntry>,
    tex_src: &mut Vec<String>,
) {
    let jobs: Vec<(String, TexSrc)> = wanted
        .iter()
        .filter(|n| !t.by_name.contains_key(*n))
        .filter_map(|n| match t.sources.get(n) {
            Some(s) => Some((n.clone(), s.clone())),
            None => {
                t.missing.push(n.clone());
                None
            }
        })
        .collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let threads = crate::envc::var("EVOVIEW_AC1_TEX_THREADS").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(2).clamp(1, 4);
    let results: std::sync::Mutex<Vec<Option<crate::load::Tex>>> = std::sync::Mutex::new(vec![None; jobs.len()]);
    std::thread::scope(|sc| {
        for _ in 0..threads {
            sc.spawn(|| {
                let mut readers: HashMap<usize, Kn5Reader> = HashMap::new();
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some((_, src)) = jobs.get(i) else { break };
                    let bytes = match src {
                        TexSrc::File(p) => std::fs::read(p).ok(),
                        TexSrc::Kn5(ki, e) => {
                            if !readers.contains_key(ki) {
                                if let Some(r) = kn5_paths.get(*ki).and_then(|p| super::kn5dec::open(p, true).ok()).and_then(|k| k.reader().ok()) {
                                    readers.insert(*ki, r);
                                }
                            }
                            readers.get_mut(ki).and_then(|r| r.texture(e).ok())
                        }
                    };
                    let tex = bytes.and_then(|b| {
                        let t = crate::ac1::texture::decode(&b, max_dim);
                        if t.is_none() {
                            println!("ac1: texture {}: {} bytes, {:02x?}: not read", jobs[i].0, b.len(), &b[..b.len().min(8)]);
                        }
                        t
                    });
                    results.lock().unwrap_or_else(|e| e.into_inner())[i] = tex;
                }
            });
        }
    });
    let results = results.into_inner().unwrap_or_else(|e| e.into_inner());
    for ((name, _), tex) in jobs.into_iter().zip(results) {
        match tex {
            Some(x) => {
                let levels: Vec<Level> = x.levels;
                let data = push(x.data);
                textures.push(TextureEntry {
                    name: name.trim_end_matches(".dds").trim_end_matches(".png").to_string(),
                    format: x.format,
                    width: x.width,
                    height: x.height,
                    srgb: None,
                    levels,
                    data,
                });
                tex_src.push(format!("{tag}/{name}"));
                t.by_name.insert(name, textures.len() - 1);
            }
            None => t.missing.push(format!("{name} (unreadable)")),
        }
    }
}

/// Node class helper: is it a mesh (plain or skinned)?
pub fn is_mesh(c: NodeClass) -> bool {
    matches!(c, NodeClass::Mesh | NodeClass::SkinnedMesh)
}

/// Bytes of a float slice, little-endian.
pub fn bytes_f32(v: &[f32]) -> &[u8] {
    bytemuck::cast_slice(v)
}

pub fn bytes_u32(v: &[u32]) -> &[u8] {
    bytemuck::cast_slice(v)
}
