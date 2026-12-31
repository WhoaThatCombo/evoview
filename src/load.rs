//! Load a car straight out of its game folder.
//!
//! Point it at `content/cars/<car_id>/`, or at the car in a package, and it
//! reads meshes, textures, materials, skins and animations directly.
//!
//! FORMAT NOTES that cost real time to find, kept next to the code that relies
//! on them:
//!
//!  * A `.texturemips` is 64 KB pages. ONE TILE IS ONE FULL PAGE, padded in
//!    width AND height, so a mip's page count comes from the tile grid and
//!    never from its byte size. Getting that wrong corrupts only the small
//!    mips, which looks like "artefacts at certain view distances".
//!  * Format enum 26 is BC6H, not BC7. Both are 16 bytes per block so every
//!    size calculation agrees either way; it shows up only as shading noise.
//!  * Wheels are authored at the ORIGIN and placed by bone WHEEL_xx.
//!  * Body colour is a splat map with Red/Green/Blue layers, not a base colour.

use crate::asset::{Batch, Car, Level, MaterialEntry, MeshEntry, TextureEntry};
use crate::proto::{fields, matrix, text, varints, Val};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

const PAGE: usize = 65536;

/// format enum -> (gpu format, bits per pixel, tile w, tile h)
fn format_of(e: u64) -> Option<(&'static str, u32, u32, u32)> {
    Some(match e {
        2 | 3 | 5 | 6 | 10 => ("rgba8", 32, 128, 128),
        9 => ("rgba16f", 64, 128, 64),
        // R11G11B10F: the tracks' reflection captures (boxprobe.rs), cubes only
        30 => ("rg11b10f", 32, 128, 128),
        12 | 13 => ("bc1", 4, 512, 256),
        // ⚠ 27 is BC4 (one channel), not BC1: the same 8 bytes per block, so
        // it decoded "fine" as BC1 into purple noise. 493 textures across the
        // cars' shared parts alone - every _m/_r/_s/_at/_cc data map of the
        // brake discs, calipers, logos and stitching - all single-channel.
        27 => ("bc4", 4, 512, 256),
        26 => ("bc6h", 8, 256, 256),
        33 | 34 => ("bc7", 8, 256, 256),
        // ⚠ 35 is BC5, x and y of a normal (86 maps): the same 16 bytes a
        // block as BC7, and read as that every normal was random. Monza's
        // pit wall banners looked at the ground: black by day.
        35 => ("bc5", 8, 256, 256),
        // BC3 (DXT5): the packed particle flipbooks (smoke_3_10x9_packed:
        // RGB shading, A density). Same 16-byte blocks / tiles as BC7.
        17 => ("bc3", 8, 256, 256),
        // BC3 too (DXT5: BC4-style alpha + BC1 colour) - the packed tarmac
        // variation maps "_ar_packed" (rgb a light variation, a a streak
        // map) and the dirt maps. Found by --tex-audit: unknown before, so
        // those roads lost their variation. ⚠ Not BC5: read as BC5 the
        // second half (the BC1 colour block) was white noise even at mip 3,
        // and the first (the alpha streaks, mean 0.24) blackened the road.
        16 => ("bc3", 8, 256, 256),
        // RGBA16 UNORM (the cars' display images, a carbon-fibre normal, the
        // showroom gradients): RGBA16F's 8 bytes and 128x64 tiles. Kept as
        // u16 here; material.rs turns it into half floats at upload,
        // sRGB-decoded when the slot is colour (no sRGB 16-bit format)
        25 => ("rgba16u", 64, 128, 64),
        _ => return None,
    })
}

/// Whether a format enum is an sRGB format, which the hardware decodes as it
/// samples: the game's shaders never convert, so this decides, not what the
/// slot is for. Read off a frame capture: no exception in the 2432 textures
/// of Imola's frame. None: not seen there (or a float format).
fn srgb_of(e: u64) -> Option<bool> {
    match e {
        3 | 6 | 13 | 17 | 34 => Some(true),
        2 | 5 | 12 | 16 | 27 | 33 => Some(false),
        _ => None,
    }
}

fn row_bytes(kind: &str, width: u32, bpp: u32) -> usize {
    match kind {
        "bc1" | "bc4" => (((width + 3) / 4).max(1) * 8) as usize,
        "bc7" | "bc6h" | "bc3" | "bc5" => (((width + 3) / 4).max(1) * 16) as usize,
        _ => (width * bpp / 8) as usize,
    }
}

/// The track editor's reader of figures and parked cars.
#[path = "edit/figure_read.rs"]
pub mod figure;

// ------------------------------------------------------------------ skeleton --

#[derive(Clone)]
pub struct Bone {
    pub name: String,
    pub parent: Option<usize>,
    /// rest pose, parent-relative, row-major
    pub local: [f32; 16],
}

/// One animated bone: a full transform per frame at the take's frame rate.
#[derive(Clone)]
pub struct Track {
    pub bone: String,
    pub frames: Vec<[f32; 16]>,
}

#[derive(Clone)]
pub struct Animation {
    pub name: String,
    pub fps: f32,
    pub tracks: Vec<Track>,
    pub frames: usize,
}

pub(crate) fn mat_mul(a: &[f32; 16], b: &[f32; 16]) -> [f32; 16] {
    // Row-major, row-vector convention: v * A * B, matching how the engine
    // writes translation into elements 13/14/15 (the last ROW).
    let mut m = [0.0f32; 16];
    for r in 0..4 {
        for c in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += a[r * 4 + k] * b[k * 4 + c];
            }
            m[r * 4 + c] = s;
        }
    }
    m
}

pub(crate) const IDENTITY: [f32; 16] = [
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

/// Invert an affine row-major matrix (rotation/scale + translation only).
pub(crate) fn affine_inverse(m: &[f32; 16]) -> [f32; 16] {
    let a = [
        [m[0], m[1], m[2]],
        [m[4], m[5], m[6]],
        [m[8], m[9], m[10]],
    ];
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det.abs() < 1e-12 {
        return IDENTITY;
    }
    let id = 1.0 / det;
    let inv = [
        [
            (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * id,
            (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * id,
            (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * id,
        ],
        [
            (a[1][2] * a[2][0] - a[1][0] * a[2][2]) * id,
            (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * id,
            (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * id,
        ],
        [
            (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * id,
            (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * id,
            (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * id,
        ],
    ];
    let t = [m[12], m[13], m[14]];
    let mut out = IDENTITY;
    for r in 0..3 {
        for c in 0..3 {
            out[r * 4 + c] = inv[r][c];
        }
    }
    for c in 0..3 {
        out[12 + c] = -(t[0] * inv[0][c] + t[1] * inv[1][c] + t[2] * inv[2][c]);
    }
    out
}

pub struct Skeleton {
    pub bones: Vec<Bone>,
    pub index: HashMap<String, usize>,
    /// world-space rest pose per bone
    pub bind: Vec<[f32; 16]>,
    pub inv_bind: Vec<[f32; 16]>,
    /// What drives the bones at runtime (carrig.rs): animation bindings from
    /// the actor, suspension, steering, needles. None for tracks.
    pub rig: Option<Box<crate::carrig::Rig>>,
}

impl Skeleton {
    pub(crate) fn build(bones: Vec<Bone>) -> Self {
        let index: HashMap<String, usize> =
            bones.iter().enumerate().map(|(i, b)| (b.name.clone(), i)).collect();
        let mut bind = vec![IDENTITY; bones.len()];
        for i in 0..bones.len() {
            // parents always precede children in the table; walk up anyway so
            // an out-of-order table cannot silently produce a wrong pose
            let mut m = bones[i].local;
            let mut p = bones[i].parent;
            let mut guard = 0;
            while let Some(pi) = p {
                m = mat_mul(&m, &bones[pi].local);
                p = bones[pi].parent;
                guard += 1;
                if guard > 256 {
                    break;
                }
            }
            bind[i] = m;
        }
        let inv_bind = bind.iter().map(affine_inverse).collect();
        Skeleton { bones, index, bind, inv_bind, rig: None }
    }

    /// Skinning matrices for one animation at one time.
    pub fn pose(&self, anim: Option<&Animation>, time: f32) -> Vec<[f32; 16]> {
        match anim {
            Some(a) => self.pose_many(&[(a, time)]),
            None => self.pose_many(&[]),
        }
    }

    /// Skinning matrices for SEVERAL animations at once, as
    /// `anim_world * inverse(bind_world)`.
    ///
    /// Each take drives its own bones - a door, the hood, one wiper - so they
    /// compose simply by applying each in turn. That is what lets both doors
    /// and the hood be open at the same time instead of one animation at a
    /// time. Bones nothing touches keep their rest transform, which is what
    /// leaves the rest of the car still.
    pub fn pose_many(&self, playing: &[(&Animation, f32)]) -> Vec<[f32; 16]> {
        let mut local: Vec<[f32; 16]> = self.bones.iter().map(|b| b.local).collect();
        for (a, time) in playing {
            if a.frames == 0 {
                continue;
            }
            let f = ((time * a.fps).round().max(0.0) as usize).min(a.frames - 1);
            for t in &a.tracks {
                if t.frames.is_empty() {
                    continue;
                }
                if let Some(&bi) = self.index.get(&t.bone) {
                    // ⚠ Clamp per TRACK, not per animation: a merged ext/int
                    // pair can hold takes of different lengths, and running off
                    // the end of the shorter one would freeze that half of the
                    // door part-way instead of holding it open.
                    local[bi] = t.frames[f.min(t.frames.len() - 1)];
                }
            }
        }
        let mut world = vec![IDENTITY; self.bones.len()];
        for i in 0..self.bones.len() {
            // parents come first in the table: one multiply on the parent's
            // world (walking the whole chain per bone was ~1.5 ms a frame
            // with the trackside people)
            if let Some(pi) = self.bones[i].parent.filter(|&pi| pi < i) {
                world[i] = mat_mul(&local[i], &world[pi]);
                continue;
            }
            let mut m = local[i];
            let mut p = self.bones[i].parent;
            let mut guard = 0;
            while let Some(pi) = p {
                m = mat_mul(&m, &local[pi]);
                p = self.bones[pi].parent;
                guard += 1;
                if guard > 256 {
                    break;
                }
            }
            world[i] = m;
        }
        world
            .iter()
            .zip(&self.inv_bind)
            .map(|(w, ib)| mat_mul(ib, w))
            .collect()
    }
}

// ---------------------------------------------------------------------- mesh --

pub struct Lod {
    pub positions: Vec<u8>,
    pub normals: Vec<u8>,
    pub uvs: Vec<u8>,
    pub tangents: Vec<u8>,
    /// 4 bone indices per vertex, stored by the engine as f32
    pub bone_idx: Vec<u8>,
    /// 4 bone weights per vertex
    pub bone_wgt: Vec<u8>,
    pub indices: Vec<u32>,
    pub batches: Vec<Batch>,
    pub bones: Vec<Bone>,
    /// MeshLodData.cameraFacingMode
    pub facing: u32,
    /// f13: raw vertex colour, 4 f32 per vertex (colour / 255). Tracks use it
    /// for splat weights and AO.
    pub colors: Vec<u8>,
    /// f14: second UV set, 2 f32 per vertex
    pub uv1: Vec<u8>,
    /// f15 and f16: the third and fourth UV set, 4 f32 per vertex, on a track's
    /// static mesh whose material reads them (keep_far_uvs)
    pub far_uvs: Vec<u8>,
    /// f25: fraction of instances this LOD keeps (grass thins with distance)
    pub density: f32,
    /// f23: ditheredLodTransition, metres either side of this LOD's switch-in
    /// distance over which it crossfades with the previous one (unscaled)
    pub dlt: f32,
    /// f24: the clip a skinned prop plays in a loop (spectators, flag
    /// marshals, the sky dancer) - an .animation over this LOD's own bones
    pub anim: String,
    /// f1 castShadows (absent = false) and f22 shadowLod
    pub cast_shadows: bool,
    pub shadow_lod: i32,
    /// f10022 isShadowProxy: a level drawn only into shadow maps
    pub shadow_proxy: bool,
}

/// One instanced track prop (or one LOD level of it) as a MeshEntry.
///
/// ⚠ LOD0 and every coarser level go through here, so any per-vertex stream
/// added to track meshes (vertex colour, a second UV set) must be added HERE
/// once, from `l` - each level has its own vertex count.
/// Append `data` to the (track's) blob, 4-byte aligned; returns its
/// [offset, length].
fn blob_add(blob: &mut crate::asset::Blob, data: &[u8]) -> [u64; 2] {
    blob.add(data)
}

/// An instanced track LOD the viewer animates: bones, a full skin and a clip.
fn skinned(l: &Lod) -> bool {
    let n = l.positions.len() / 12;
    !l.anim.is_empty() && !l.bones.is_empty() && l.bone_idx.len() == n * 16 && l.bone_wgt.len() == n * 16
        && crate::envc::var_os("EVOVIEW_NO_TRACK_ANIM").is_none()
}

/// EVOVIEW_PLACE_DUMP=<file>: one line per placed track mesh copy - its
/// name, the world bounding box (min x y z, max x y z) and the copy's
/// position - for the offline placement audit (tools/place_audit.py checks
/// each against the collision ground from EVOVIEW_GROUND_DUMP).
fn place_dump(name: &str, positions: &[u8], xforms: &[[f32; 16]]) {
    use std::io::Write;
    static OUT: std::sync::Mutex<Option<std::fs::File>> = std::sync::Mutex::new(None);
    let Ok(path) = crate::envc::var("EVOVIEW_PLACE_DUMP") else { return };
    let mut g = OUT.lock().unwrap();
    if g.is_none() {
        *g = std::fs::File::create(&path).ok();
    }
    let Some(f) = g.as_mut() else { return };
    let ps: &[f32] = bytemuck::cast_slice(positions);
    let (mut lo, mut hi) = (glam::Vec3::splat(f32::MAX), glam::Vec3::splat(f32::MIN));
    for v in ps.chunks_exact(3) {
        let v = glam::Vec3::new(v[0], v[1], v[2]);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    if lo.x > hi.x {
        return;
    }
    let id = [glam::Mat4::IDENTITY.to_cols_array()];
    for m in if xforms.is_empty() { &id[..] } else { xforms } {
        let m = glam::Mat4::from_cols_array(m);
        let (mut a, mut b) = (glam::Vec3::splat(f32::MAX), glam::Vec3::splat(f32::MIN));
        for k in 0..8 {
            let c = glam::Vec3::new(if k & 1 == 0 { lo.x } else { hi.x }, if k & 2 == 0 { lo.y } else { hi.y }, if k & 4 == 0 { lo.z } else { hi.z });
            let w = m.transform_point3(c);
            a = a.min(w);
            b = b.max(w);
        }
        let t = m.w_axis;
        let _ = writeln!(f, "{name}	{:.2}	{:.2}	{:.2}	{:.2}	{:.2}	{:.2}	{:.2}	{:.2}	{:.2}	{}", a.x, a.y, a.z, b.x, b.y, b.z, t.x, t.y, t.z, xforms.len());
    }
}

/// What only the graphics card wants of a mesh (all but its positions and
/// indices) in one loose piece, freed once it is uploaded: normals, uvs,
/// tangents, colours, the second UV set.
fn vertex_piece(blob: &mut crate::asset::Blob, l: &Lod) -> [[u64; 2]; 5] {
    let n = l.positions.len() / 12;
    // every track mesh gets both, so the track pipeline can always bind them
    // (white in the engine's colour / 255 units, uv1 = 0)
    let (col, uv1) = (track_vertex_stream(&l.colors, n, 4, 1.0 / 255.0), track_vertex_stream(&l.uv1, n, 2, 0.0));
    let parts: [&[u8]; 5] = [&l.normals, &l.uvs, &l.tangents, &col, &uv1];
    let mut data = Vec::with_capacity(parts.iter().map(|p| p.len().next_multiple_of(4)).sum());
    let mut at = [[0u64; 2]; 5];
    for (p, a) in parts.iter().zip(at.iter_mut()) {
        *a = [data.len() as u64, p.len() as u64];
        data.extend_from_slice(p);
        data.resize(data.len().next_multiple_of(4), 0);
    }
    let [off, _] = blob.add_loose(data);
    at.map(|[a, n]| [off + a, n])
}

fn instanced_entry(
    blob: &mut crate::asset::Blob,
    name: String,
    l: &Lod,
    xforms: Vec<[f32; 16]>,
    lod: Option<[f32; 2]>,
) -> MeshEntry {
    let [normals, uvs, tangents, colors, uv1] = vertex_piece(blob, l);
    MeshEntry {
        name,
        vertices: (l.positions.len() / 12) as u32,
        batches: l.batches.clone(),
        positions: Some(blob_add(blob, &l.positions)),
        normals: Some(normals),
        uvs: Some(uvs),
        tangents: Some(tangents),
        // only an animated prop keeps its skin (track_anim_skin); the rest
        // draw rigid as before
        // (a rigid one: its far UV sets in their place, track.wgsl far_uvs)
        bone_idx: if skinned(l) { Some(blob_add(blob, &l.bone_idx)) } else { (!l.far_uvs.is_empty()).then(|| blob_add(blob, &l.far_uvs)) },
        bone_wgt: skinned(l).then(|| blob_add(blob, &l.bone_wgt)),
        indices: Some(blob_add(blob, bytemuck::cast_slice(&l.indices))),
        xforms,
        facing: l.facing,
        lod,
        lod_fade: [0.0; 4],
        shadow_mesh: None,
        // the track pipeline's second vertex stream, for every LOD level
        colors: Some(colors),
        uv1: Some(uv1),
        others: None,
    }
}

/// Metres per unit of a MeshLodData switch distance, baked at load: 1.
///
/// Field 3 is plain metres: grass tufts switch at 5 / 20 / 40 and the beech_7
/// tree at 35 / 75 / 350, where 350 is its 36-vertex billboard. The game's
/// lodDistanceScale (preset x field of view) is applied per frame by the
/// culler (cull.rs lod_scale), so bands and lodOut are stored raw here.
pub fn lod_dist_scale() -> f32 {
    1.0
}

/// EVOVIEW_NO_LOD=1 keeps only LOD0 for instanced props.
pub fn lod_enabled() -> bool {
    crate::envc::var_os("EVOVIEW_NO_LOD").is_none()
}

pub fn read_mesh(d: &[u8]) -> Option<Lod> {
    crate::perf::time("mesh decode", || read_mesh_lods_inner(d, 1).pop().map(|l| l.1))
}

/// Free-roam traffic (traffic.rs): each vehicle prop of the traffic
/// settings as five meshes, `traffic:<vehicle>:<part>` - the body and the
/// wheels LF, RF, LR, RR, split by each triangle's dominant bone - with a
/// spare instance row per car of its type (the renderer fills them and sets
/// the counts each frame). Their hubs, rolling radius and axes go back to
/// traffic.rs. LOD0 only.
fn traffic_meshes(vfs: &mut Vfs, blob: &mut crate::asset::Blob, meshes: &mut Vec<MeshEntry>) {
    use glam::{Mat4, Vec3};
    let Some((paths, slots)) = crate::traffic::wanted_meshes() else { return };
    const WHEELS: [&str; 4] = ["lf", "rf", "lr", "rr"];
    let mut done = 0;
    for (vt, path) in paths.iter().enumerate() {
        let Some(key) = vfs.find(path, None) else {
            eprintln!("traffic: {path} not found");
            continue;
        };
        let d = vfs.read(&key);
        let Some(mut l) = read_mesh(&d) else {
            eprintln!("traffic: {path} did not decode");
            continue;
        };
        l.batches.retain(|b| !material_is_helper(&b.material));
        let n = l.positions.len() / 12;
        if n == 0 || l.bone_idx.len() < n * 16 || l.bone_wgt.len() < n * 16 {
            eprintln!("traffic: {path} has no skin to find its wheels by");
            continue;
        }
        let pos: &[f32] = bytemuck::cast_slice(&l.positions);
        let bi: &[f32] = bytemuck::cast_slice(&l.bone_idx);
        let bw: &[f32] = bytemuck::cast_slice(&l.bone_wgt);
        // bone -> part (0 body, 1..4 the wheels)
        let part_of_bone: Vec<usize> = l.bones.iter().map(|b| {
            let nm = b.name.to_lowercase();
            WHEELS.iter().position(|w| nm == *w || nm.ends_with(&format!("_{w}")) || nm.starts_with(&format!("{w}_"))).map_or(0, |k| k + 1)
        }).collect();
        let vpart: Vec<usize> = (0..n).map(|v| {
            let k = (0..4).max_by(|&a, &b| bw[v * 4 + a].total_cmp(&bw[v * 4 + b])).unwrap_or(0);
            part_of_bone.get(bi[v * 4 + k] as usize).copied().unwrap_or(0)
        }).collect();
        let mut lo = [Vec3::splat(f32::MAX); 5];
        let mut hi = [Vec3::splat(f32::MIN); 5];
        for v in 0..n {
            let p = Vec3::new(pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]);
            lo[vpart[v]] = lo[vpart[v]].min(p);
            hi[vpart[v]] = hi[vpart[v]].max(p);
        }
        let hub: [Option<Vec3>; 4] = std::array::from_fn(|k| (lo[k + 1].x <= hi[k + 1].x).then(|| (lo[k + 1] + hi[k + 1]) * 0.5));
        let low: [f32; 4] = std::array::from_fn(|k| lo[k + 1].y);
        let bb = (lo.iter().fold(Vec3::splat(f32::MAX), |a, v| a.min(*v)), hi.iter().fold(Vec3::splat(f32::MIN), |a, v| a.max(*v)));
        let Some(mut g) = crate::traffic::VehGeom::from_bones(hub, low, bb) else {
            eprintln!("traffic: {path}: wheel bones not found ({:?})", l.bones.iter().map(|b| &b.name).collect::<Vec<_>>());
            continue;
        };
        // the indicators: vertex colour B x 255 over 0.5 marks one side's
        // (track.wgsl traffic_lamp) - which side, from where they are
        let col: &[f32] = bytemuck::cast_slice(&l.colors);
        g.lamps = col.len() >= n * 4 && (0..n).any(|v| col[v * 4] * 255.0 > 0.95 || col[v * 4 + 1] * 255.0 > 0.95);
        if !g.lamps {
            println!("traffic: {path}: no lamps in its vertex colour - drawn unlit");
        }
        if col.len() >= n * 4 {
            let (mut hi_side, mut cnt) = (0.0f32, 0);
            for v in 0..n {
                if col[v * 4 + 2] * 255.0 > 0.5 {
                    let p = Vec3::new(pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]);
                    hi_side += (p - g.box_c).dot(g.left);
                    cnt += 1;
                }
            }
            if cnt > 0 {
                g.ind_hi_left = hi_side > 0.0;
            }
        }
        crate::traffic::set_geom(vt, g);
        let parts = split_lod(&l, &vpart, 5);
        for (k, pl) in parts.iter().enumerate() {
            let Some(pl) = pl else { continue };
            let mut e = instanced_entry(blob, format!("traffic:{vt}:{k}"), pl, vec![Mat4::IDENTITY.to_cols_array(); slots], None);
            e.lod = None;
            meshes.push(e);
        }
        done += 1;
    }
    println!("traffic: {done} of {} vehicle mesh(es) loaded, {slots} instance row(s) each", paths.len());
}

/// `l` cut into `parts` meshes by each triangle's first vertex's part,
/// vertices compacted, batches kept per part (no skin). None = empty part.
fn split_lod(l: &Lod, vpart: &[usize], parts: usize) -> Vec<Option<Lod>> {
    let n = vpart.len();
    let stream = |v: &Vec<u8>, map: &[u32], cnt: usize| -> Vec<u8> {
        if v.is_empty() || v.len() % n != 0 {
            return Vec::new();
        }
        let st = v.len() / n;
        let mut out = vec![0u8; cnt * st];
        for (old, &new) in map.iter().enumerate() {
            if new != u32::MAX {
                out[new as usize * st..(new as usize + 1) * st].copy_from_slice(&v[old * st..(old + 1) * st]);
            }
        }
        out
    };
    (0..parts).map(|p| {
        let mut map = vec![u32::MAX; n];
        let mut cnt = 0usize;
        let mut indices = Vec::new();
        let mut batches = Vec::new();
        for b in &l.batches {
            let start = indices.len() as u32;
            for t in l.indices[b.start as usize..(b.start + b.count) as usize].chunks_exact(3) {
                if vpart.get(t[0] as usize) != Some(&p) {
                    continue;
                }
                for &i in t {
                    if map[i as usize] == u32::MAX {
                        map[i as usize] = cnt as u32;
                        cnt += 1;
                    }
                    indices.push(map[i as usize]);
                }
            }
            let count = indices.len() as u32 - start;
            if count > 0 {
                batches.push(Batch { name: b.name.clone(), material: b.material.clone(), start, count });
            }
        }
        (cnt > 0).then(|| Lod {
            positions: stream(&l.positions, &map, cnt),
            normals: stream(&l.normals, &map, cnt),
            uvs: stream(&l.uvs, &map, cnt),
            tangents: stream(&l.tangents, &map, cnt),
            bone_idx: Vec::new(),
            bone_wgt: Vec::new(),
            indices,
            batches,
            bones: Vec::new(),
            facing: l.facing,
            colors: stream(&l.colors, &map, cnt),
            uv1: stream(&l.uv1, &map, cnt),
            far_uvs: stream(&l.far_uvs, &map, cnt),
            density: l.density,
            dlt: l.dlt,
            anim: String::new(),
            cast_shadows: l.cast_shadows,
            shadow_lod: l.shadow_lod,
            shadow_proxy: l.shadow_proxy,
        })
    }).collect()
}

/// MeshData f4 lodOut and f11 ditheredLodOut: past lodDistanceScale x
/// lodOut the whole mesh fades out over ditheredLodOut metres (033aa890).
/// 0 = never.
pub fn read_mesh_out(d: &[u8]) -> (f32, f32) {
    let (mut out, mut dlo) = (0.0f32, 0.0f32);
    fields(d, 0, d.len(), |fnum, v| match (fnum, v) {
        (4, Val::F32(x)) => out = x.max(0.0),
        (11, Val::F32(x)) => dlo = x.max(0.0),
        _ => {}
    });
    (out, dlo)
}

/// The box a mesh file states (MeshData f6, f7), its upper corner times
/// boundsMaxMultiplier (f18) as the game takes it; None: it states none.
fn read_box(d: &[u8]) -> Option<[[f32; 3]; 2]> {
    let (mut b, mut times) = ([[0.0f32; 3]; 2], 1.0);
    fields(d, 0, d.len(), |f, v| match (f, v) {
        (6 | 7, Val::Bytes(s, e)) => fields(d, s, e, |k, w| if let (1..=3, Val::F32(x)) = (k, w) { b[f as usize - 6][k as usize - 1] = x }),
        (18, Val::F32(x)) if x > 0.0 => times = x,
        _ => {}
    });
    b[1] = b[1].map(|x| x * times);
    (b != [[0.0; 3]; 2]).then_some(b)
}

/// What the mesh says of the views beside the main one (cull.rs `Others`).
fn read_others(d: &[u8]) -> crate::cull::Others {
    let mut o = crate::cull::Others::default();
    fields(d, 0, d.len(), |fnum, v| match (fnum, v) {
        (4, Val::F32(x)) => o.out = x.max(0.0),
        (14, Val::Varint(n)) => o.kind = n as u8,
        (15, Val::Varint(n)) => o.ground = n != 0,
        (22, Val::Varint(n)) => o.always = n != 0,
        (134, Val::Varint(n)) => o.far = n as u8 & 3,
        (135, Val::Varint(n)) => o.hide = n as u8 & 3,
        _ => {}
    });
    o
}

/// Where the first LOD (MeshData f5) ends in a mesh file that begins with
/// `d`; None when that cannot be told from these bytes.
fn first_lod_end(d: &[u8]) -> Option<usize> {
    let mut i = 0usize;
    loop {
        let key = crate::proto::varint(d, &mut i)?;
        match key & 7 {
            0 => { crate::proto::varint(d, &mut i)?; }
            1 => i += 8,
            5 => i += 4,
            2 => {
                let n = crate::proto::varint(d, &mut i)? as usize;
                i = i.checked_add(n)?;
                if key >> 3 == 5 {
                    return Some(i);
                }
            }
            _ => return None,
        }
        if i >= d.len() {
            return None;
        }
    }
}

/// MeshData f10 forceShadowLod
pub fn read_force_shadow_lod(d: &[u8]) -> bool {
    let mut f = false;
    fields(d, 0, d.len(), |fnum, v| if let (10, Val::Varint(n)) = (fnum, v) { f = n != 0 });
    f
}

/// EVOVIEW_LOD_FADE=0 switches LODs with a hard pop (no crossfade, no lodOut).
pub fn lod_fade_enabled() -> bool {
    crate::envc::var("EVOVIEW_LOD_FADE").map_or(true, |v| v != "0")
}

/// Smallest crossfade, as a fraction of the switch distance. Only the
/// vegetation sets ditheredLodTransition (Imola: 26 of 300 switches, the
/// trees and bushes); every other prop - marshals, crowds, tents, fences -
/// and every lodOut but the trees' has 0 and pops in the game too.
/// 0 (the default) is the game's behaviour. 0.1 crossfades those too but
/// costs 0.55 ms GPU at 3440x1440 on Imola (12k-vertex trees drawn twice
/// through a band at 105 m), against 0.1 ms for the game's own widths.
pub fn lod_dither_min() -> f32 {
    crate::envc::var("EVOVIEW_LOD_DITHER_MIN").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0)
}

/// Every LOD in the file, finest first, each with its switch distance
/// (MeshLodData field 3; absent = 0 for LOD0). Units are not confirmed:
/// values run 0.7..30 against a top-level draw distance of 100..750, so the
/// caller scales them (see lod_dist_scale).
pub fn read_mesh_lods(d: &[u8]) -> Vec<(f32, Lod)> {
    crate::perf::time("mesh decode", || read_mesh_lods_inner(d, usize::MAX))
}

/// The third and fourth UV set side by side; one that is missing reads as the
/// second (or the first).
fn far_uvs(uv2: &[u8], uv3: &[u8], l: &Lod) -> Vec<u8> {
    let n = l.positions.len() / 12;
    if n == 0 || (uv2.len() != n * 8 && uv3.len() != n * 8) {
        return Vec::new();
    }
    let near = if l.uv1.len() == n * 8 { &l.uv1[..] } else { &l.uvs[..] };
    let of = |s: &[u8], i: usize| -> [u8; 8] {
        let s = if s.len() == n * 8 { s } else { near };
        s.get(i * 8..i * 8 + 8).map_or([0; 8], |v| v.try_into().unwrap())
    };
    (0..n).flat_map(|i| of(uv2, i).into_iter().chain(of(uv3, i))).collect()
}

/// Does one of a track mesh's materials read its third or fourth UV set?
/// (They are 32 bytes a vertex in video memory.) `known`: by material.
fn wants_far_uvs(vfs: &mut Vfs, known: &mut HashMap<String, bool>, batches: &[Batch]) -> bool {
    batches.iter().any(|b| {
        if let Some(k) = known.get(&b.material) {
            return *k;
        }
        let bytes = vfs.find(&b.material, None).map(|k| vfs.read(&k)).unwrap_or_default();
        let k = read_material_vfs(vfs, &bytes, &base_of(&b.material)).is_some_and(|m| reads_far_uvs(&m));
        known.insert(b.material.clone(), k);
        k
    })
}

fn reads_far_uvs(m: &Mat) -> bool {
    ["Base", "Red", "Green", "Blue", "Splatmap"].iter().any(|l| {
        ["UVchannel", "UVchannelNormal"].iter().any(|k| m.params.get(&format!("{l}_{k}")).is_some_and(|v| *v > 1.5))
    })
}

/// A mesh LOD made safe to use once, here, rather than at every consumer
/// (numbers.rs, mirrors.rs, rain.rs, the uploads): vertex streams cut to
/// whole 4-byte elements (bytemuck casts them), batches past the index
/// buffer dropped, and triangles with an index past the vertices made
/// degenerate (0, 0, 0) - invisible, and the batch ranges stay valid. Only
/// malformed (mod) meshes change.
fn sanitise_lod(lod: &mut Lod) {
    for v in [&mut lod.positions, &mut lod.normals, &mut lod.uvs, &mut lod.tangents,
              &mut lod.bone_wgt, &mut lod.bone_idx, &mut lod.colors, &mut lod.uv1] {
        let n = v.len() / 4 * 4;
        v.truncate(n);
    }
    let len = lod.indices.len() as u64;
    lod.batches.retain(|b| b.start as u64 + b.count as u64 <= len);
    let verts = lod.positions.len() / 12;
    if verts > 0 {
        for t in lod.indices.chunks_mut(3) {
            if t.iter().any(|&i| i as usize >= verts) {
                t.fill(0);
            }
        }
    }
}

fn empty_lod() -> Lod {
    Lod {
        positions: Vec::new(),
        normals: Vec::new(),
        uvs: Vec::new(),
        tangents: Vec::new(),
        bone_idx: Vec::new(),
        bone_wgt: Vec::new(),
        indices: Vec::new(),
        batches: Vec::new(),
        bones: Vec::new(),
        facing: 0,
        colors: Vec::new(),
        uv1: Vec::new(),
        far_uvs: Vec::new(),
        density: 1.0,
        dlt: 0.0,
        anim: String::new(),
        cast_shadows: false,
        shadow_lod: 0,
        shadow_proxy: false,
    }
}

fn read_mesh_lods_inner(d: &[u8], max: usize) -> Vec<(f32, Lod)> {
    let mut out: Vec<(f32, Lod)> = Vec::new();
    fields(d, 0, d.len(), |fnum, v| {
        if fnum != 5 || out.len() >= max {
            return;
        }
        let (s, e) = match v.range() {
            Some(r) => r,
            None => return,
        };
        let mut lod = empty_lod();
        let mut parents: Vec<(usize, String)> = Vec::new();
        let mut dist = 0.0f32;
        let mut far = [(0usize, 0usize); 2];
        fields(d, s, e, |lf, lv| {
            if lf == 3 {
                if let Val::F32(x) = lv {
                    dist = x;
                }
                return;
            }
            if lf == 23 {
                if let Val::F32(x) = lv {
                    lod.dlt = x.max(0.0);
                }
                return;
            }
            if lf == 1 || lf == 22 || lf == 10022 {
                if let Val::Varint(n) = lv {
                    match lf { 1 => lod.cast_shadows = n != 0, 22 => lod.shadow_lod = n as i32, _ => lod.shadow_proxy = n != 0 }
                }
                return;
            }
            if lf == 25 {
                if let Val::F32(x) = lv {
                    lod.density = x.clamp(0.0, 1.0);
                }
                return;
            }
            if lf == 20 {
                if let Val::Varint(n) = lv {
                    lod.facing = n as u32;
                }
                return;
            }
            let (a, b) = match lv.range() {
                Some(r) => r,
                None => return,
            };
            match lf {
                5 => lod.positions = d[a..b].to_vec(),
                6 => lod.normals = d[a..b].to_vec(),
                7 => lod.uvs = d[a..b].to_vec(),
                8 => lod.tangents = d[a..b].to_vec(),
                9 => lod.bone_wgt = d[a..b].to_vec(),
                10 => lod.bone_idx = d[a..b].to_vec(),
                11 => lod.indices = varints(&d, a, b),
                13 => lod.colors = d[a..b].to_vec(),
                14 => lod.uv1 = d[a..b].to_vec(),
                15 => far[0] = (a, b),
                16 => far[1] = (a, b),
                24 => lod.anim = text(&d, (a, b)),
                4 => {
                    let mut bt = Batch {
                        name: String::new(),
                        material: String::new(),
                        start: 0,
                        count: 0,
                    };
                    fields(&d, a, b, |bf, bv| match (bf, bv) {
                        (1, Val::Bytes(x, y)) => bt.name = text(&d, (x, y)),
                        (4, Val::Bytes(x, y)) => bt.material = text(&d, (x, y)),
                        (2, Val::Varint(n)) => bt.start = n as u32,
                        (3, Val::Varint(n)) => bt.count = n as u32,
                        _ => {}
                    });
                    if bt.count > 0 {
                        lod.batches.push(bt);
                    }
                }
                12 => {
                    let mut name = String::new();
                    let mut parent = String::new();
                    let mut local = IDENTITY;
                    fields(&d, a, b, |bf, bv| {
                        if let Some((x, y)) = bv.range() {
                            match bf {
                                1 => name = text(&d, (x, y)),
                                2 => parent = text(&d, (x, y)),
                                3 => local = matrix(&d, x, y),
                                _ => {}
                            }
                        }
                    });
                    if !name.is_empty() {
                        parents.push((lod.bones.len(), parent));
                        lod.bones.push(Bone { name, parent: None, local });
                    }
                }
                _ => {}
            }
        });
        lod.far_uvs = far_uvs(&d[far[0].0..far[0].1], &d[far[1].0..far[1].1], &lod);
        sanitise_lod(&mut lod);
        // resolve parents by name once every bone is known
        let by_name: HashMap<&str, usize> = lod
            .bones
            .iter()
            .enumerate()
            .map(|(i, b)| (b.name.as_str(), i))
            .collect();
        let resolved: Vec<Option<usize>> = parents
            .iter()
            .map(|(_, p)| by_name.get(p.as_str()).copied())
            .collect();
        for (i, p) in resolved.into_iter().enumerate() {
            lod.bones[i].parent = p;
        }
        out.push((dist, lod));
    });
    out
}

// ------------------------------------------------------------------- texture --

#[derive(Clone)]
pub(crate) struct Tex {
    pub(crate) format: String,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) levels: Vec<Level>,
    /// whether its format is an sRGB one (srgb_of)
    pub(crate) srgb: Option<bool>,
    pub(crate) data: Vec<u8>,
}

fn read_texture(hdr: &[u8], raw: &[u8]) -> Option<Tex> {
    read_texture_lod(hdr, raw, 0)
}

pub(crate) fn read_texture_pub(hdr: &[u8], raw: &[u8]) -> Option<Tex> {
    read_texture(hdr, raw)
}

/// Build the driving ground with the collision (build_race sets it: a replay
/// needs none).
pub static WANT_GROUND: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Extra top mips dropped from a CAR's textures while it loads (replayscene
/// sets it for the opponents: dozens of liveries at full size filled a 12 GB
/// card, and every pass slowed ~10x once it paged).
pub static CAR_TEX_SKIP: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// While set, `load` also reads each stock mesh's coarser LODs, as extra
/// meshes named `<mesh>@lod<k>@<switch distance>` (replayscene.rs collects
/// them into `Slot::lods`; carcull.rs picks one per car by distance). Set
/// while the scene loads the AI / replay / online cars, never the car being
/// driven or shown. EVOVIEW_CAR_LOD=0: never. Per thread: an online car
/// loading on a worker must not hand LODs to a livery reload on the render
/// thread.
pub fn set_car_lods(on: bool) {
    CAR_LODS.with(|c| c.set(on));
}

thread_local! {
    static CAR_LODS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The `@lod` name suffix: (LOD0's name, switch distance) for a coarse LOD.
pub fn car_lod_of(name: &str) -> Option<(&str, f32)> {
    let (base, rest) = name.split_once("@lod")?;
    let (_, d) = rest.split_once('@')?;
    Some((base, d.parse().ok()?))
}

/// Sentinel for `read_texture_lod`: pick the mip skip from the texture's size.
pub const AUTO_MIP: u32 = u32::MAX;

/// How many top mips to drop from a TRACK texture.
///
/// ⚠ This was a flat 1 for every track texture, which is why track renders
/// looked soft next to car renders: every map, from a 256px sign to a 4K
/// asphalt sheet, was thrown away at mip 0 and rendered at half resolution.
/// The reason was real - the Ring ships hundreds of 4K maps and keeping every
/// texel OOMs it - but the cost was being paid by every texture on every
/// track, including the ones that were never the problem.
pub fn track_mip_skip(w: u32, h: u32) -> u32 {
    if let Ok(v) = crate::envc::var("EVOVIEW_TEX_LOD") {
        if let Ok(n) = v.parse() {
            return n;
        }
    }
    // Only the genuinely huge maps can give up their top level, and only
    // past a budget: the first EVOVIEW_TEX_4K_BUDGET (64, ~1 GB) keep it.
    // ⚠ Every 4K map used to drop it, on every track, to keep the Ring
    // (hundreds of them) in memory - so Monza's asphalt and grass sheets,
    // ~a dozen maps and ~190 MB, rendered at half resolution for nothing.
    let big = w.max(h);
    if big >= 4096 {
        let budget = crate::envc::var("EVOVIEW_TEX_4K_BUDGET").ok().and_then(|v| v.parse().ok()).unwrap_or(64u32);
        let n = TRACK_4K_SEEN.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if n < budget { 0 } else { 1 }
    } else {
        0
    }
}

/// GPU bytes of each level of a texture from its header (top first) and how
/// many top levels may be dropped (block-compressed, 8 px or more, one level
/// kept - the loader's own rule), or None for a header it cannot read.
fn level_bytes(hdr: &[u8]) -> Option<(Vec<u64>, u32, u32)> {
    let (mut w, mut h, mut mips, mut fmt) = (0u64, 0u64, 1u64, 0u64);
    fields(hdr, 0, hdr.len(), |f, v| {
        if let Val::Varint(n) = v {
            match f {
                1 => w = n,
                2 => h = n,
                3 => mips = n,
                4 => fmt = n,
                _ => {}
            }
        }
    });
    let (kind, bpp, _, _) = format_of(fmt)?;
    if !sane_dims(w, h, mips) {
        return None;
    }
    let bc = matches!(kind, "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5");
    let levels: Vec<u64> = (0..mips as u32).map(|m| {
        let (lw, lh) = ((w >> m).max(1), (h >> m).max(1));
        if bc { lw.div_ceil(4) * lh.div_ceil(4) * bpp as u64 * 2 } else { lw * lh * bpp as u64 / 8 }
    }).collect();
    let droppable = if bc && w >= 8 && h >= 8 { mips.saturating_sub(1) as u32 } else { 0 };
    Some((levels, droppable, w.max(h) as u32))
}

/// Per texture, the top mip levels to drop so the set fits `budget` bytes:
/// nothing while it fits; else the texture whose top level is biggest gives
/// it up, again and again (a 4K asphalt sheet goes to 2K before any 1K sign
/// is touched), never below EVOVIEW_TEX_MIN px (512).
///
/// Why: a big map's textures can outgrow the card on their own. Eifel's are
/// ~4.4 GB at full size; with a desktop holding 2.6 GB of a 12 GB card the
/// session went over and Windows paged every pass (DLSS 166 ms, a 221 ms
/// frame against 26 ms one level down). The old rule (half the 4K maps past
/// the 64th) did not look at the card at all.
pub fn plan_track_mips(hdrs: &[Vec<u8>], budget: u64) -> Vec<u32> {
    let min_px = crate::envc::var("EVOVIEW_TEX_MIN").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(512);
    let info: Vec<Option<(Vec<u64>, u32, u32)>> = hdrs.iter().map(|h| level_bytes(h)).collect();
    let full: u64 = info.iter().flatten().map(|(l, _, _)| l.iter().sum::<u64>()).sum();
    let mut skip = vec![0u32; hdrs.len()];
    let mut total = full;
    let mut heap: std::collections::BinaryHeap<(u64, usize)> = info.iter().enumerate()
        .filter_map(|(i, x)| x.as_ref().map(|(l, _, _)| (l[0], i)))
        .collect();
    while total > budget {
        let Some((top, i)) = heap.pop() else { break };
        let (levels, drop, dim) = info[i].as_ref().unwrap();
        let s = skip[i];
        if s >= *drop || (dim >> (s + 1)) < min_px {
            continue; // this one is done; the next biggest goes
        }
        skip[i] = s + 1;
        total -= top;
        if let Some(&next) = levels.get(s as usize + 1) {
            heap.push((next, i));
        }
    }
    let n = skip.iter().filter(|&&s| s > 0).count();
    println!("vram: track textures {:.0} MB at full size, budget {:.0} MB{}",
             full as f64 / 1048576.0, budget as f64 / 1048576.0,
             if n > 0 { format!(": {n} of {} shrunk, now {:.0} MB{}", hdrs.len(), total as f64 / 1048576.0,
                                if total > budget { " (as far as they go)" } else { "" }) } else { String::new() });
    skip
}

/// 4K track maps decided so far for the track being loaded (track_mip_skip).
pub static TRACK_4K_SEEN: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

/// A texture header's dimensions are sane: a hostile or corrupt one (w = h =
/// 2^32-1, 2^32 mips) looped for billions of iterations, wrapped the page
/// maths to 0 so the size guard passed, and then asked for ~10^18 bytes.
/// 16384 is the largest texture a GPU takes; 15 levels is its full chain.
fn sane_dims(w: u64, h: u64, mips: u64) -> bool {
    (1..=16384).contains(&w) && (1..=16384).contains(&h) && mips <= 15
}

/// `skip_mips` made concrete for this texture: AUTO_MIP decided once from
/// its header. ⚠ Once: track_mip_skip spends the 4K budget as it decides,
/// and read_mips + read_texture_lod each deciding spent two units a map
/// (EVOVIEW_TEX_4K_BUDGET 64 was effectively 32).
fn concrete_skip(hdr: &[u8], skip_mips: u32) -> u32 {
    if skip_mips != AUTO_MIP {
        return skip_mips;
    }
    let (mut w, mut h) = (0u64, 0u64);
    fields(hdr, 0, hdr.len(), |f, v| {
        if let Val::Varint(n) = v {
            match f {
                1 => w = n,
                2 => h = n,
                _ => {}
            }
        }
    });
    track_mip_skip(w.min(u32::MAX as u64) as u32, h.min(u32::MAX as u64) as u32)
}

/// The `.texturemips` beside a `.texture` key. ⚠ The extension only:
/// `replace` rewrote every ".texture" in the path.
pub(crate) fn mips_key(key: &str) -> String {
    match key.strip_suffix(".texture") {
        Some(stem) => format!("{stem}.texturemips"),
        None => key.replace(".texture", ".texturemips"),
    }
}

/// `skip_mips` drops the largest levels (1 = start at half-res).
fn read_texture_lod(hdr: &[u8], raw: &[u8], skip_mips: u32) -> Option<Tex> {
    read_texture_tail(hdr, raw, 0, skip_mips)
}

fn read_texture_tail(hdr: &[u8], raw: &[u8], base: usize, skip_mips: u32) -> Option<Tex> {
    crate::perf::time("texture decode", || read_texture_lod_inner(hdr, raw, base, skip_mips))
}

/// How many leading bytes of a `.texturemips` of `len` bytes
/// `read_texture_lod` skips unread at `skip_mips`: the skipped top levels'
/// pages, when the file holds the whole chain (else 0: read it all). Must
/// follow read_texture_lod_inner's own choice of levels.
fn mips_skip_bytes(hdr: &[u8], len: usize, skip_mips: u32) -> usize {
    let (mut w, mut h, mut mips, mut fmt) = (0u64, 0u64, 1u64, 0u64);
    fields(hdr, 0, hdr.len(), |f, v| {
        if let Val::Varint(n) = v {
            match f {
                1 => w = n,
                2 => h = n,
                3 => mips = n,
                4 => fmt = n,
                _ => {}
            }
        }
    });
    let Some((kind, _, tw, th)) = format_of(fmt) else { return 0 };
    if !sane_dims(w, h, mips) {
        return 0;
    }
    let want = if skip_mips == AUTO_MIP { track_mip_skip(w as u32, h as u32) } else { skip_mips };
    let skip = if w >= 8 && h >= 8 && matches!(kind, "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5") {
        want.min(mips.saturating_sub(1) as u32)
    } else {
        0
    };
    let pages_of = |m: u32| -> usize {
        let mw = ((w as u32) >> m).max(1);
        let mh = ((h as u32) >> m).max(1);
        mw.div_ceil(tw).max(1) as usize * mh.div_ceil(th).max(1) as usize
    };
    if (0..mips as u32).map(pages_of).sum::<usize>() * PAGE != len {
        return 0;
    }
    (0..skip).map(pages_of).sum::<usize>() * PAGE
}

/// What `read_texture_tail` reads of a `.texturemips` of `len` bytes from byte
/// `base` on: ranges counted from there, those nearer than RUN_GAP joined.
/// Empty: all of it (or no telling).
fn mips_parts(hdr: &[u8], len: usize, skip_mips: u32, base: usize) -> Vec<(usize, usize)> {
    let (mut w, mut h, mut mips, mut fmt) = (0u64, 0u64, 1u64, 0u64);
    fields(hdr, 0, hdr.len(), |f, v| if let Val::Varint(n) = v {
        match f { 1 => w = n, 2 => h = n, 3 => mips = n, 4 => fmt = n, _ => {} }
    });
    let Some((kind, bpp, tw, th)) = format_of(fmt) else { return Vec::new() };
    if !sane_dims(w, h, mips) || (skip_mips == AUTO_MIP) {
        return Vec::new();
    }
    let block: u32 = if matches!(kind, "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5") { 4 } else { 1 };
    let trb = row_bytes(kind, tw, bpp);
    let (mut out, mut off): (Vec<(usize, usize)>, usize) = (Vec::new(), 0);
    for m in 0..mips as u32 {
        let (mw, mh) = (((w as u32) >> m).max(1), ((h as u32) >> m).max(1));
        for r in 0..mh.div_ceil(th).max(1) {
            for c in 0..mw.div_ceil(tw).max(1) {
                if off >= base {
                    let rows = th.min(mh - r * th).div_ceil(block).max(1) as usize;
                    let end = off + ((rows - 1) * trb + row_bytes(kind, tw.min(mw - c * tw), bpp)).min(PAGE);
                    match out.last_mut() {
                        Some(l) if off - base <= l.1 + RUN_GAP as usize => l.1 = end - base,
                        _ => out.push((off - base, end - base)),
                    }
                }
                off += PAGE;
            }
        }
    }
    // (a file that does not hold the whole chain: read_texture_tail finds out
    // what it holds)
    if off != len { Vec::new() } else { out }
}

/// `raw`: the `.texturemips` without its first `base` bytes, which lie in
/// levels that are skipped (mips_skip_bytes).
fn read_texture_lod_inner(hdr: &[u8], raw: &[u8], base: usize, skip_mips: u32) -> Option<Tex> {
    read_texture_of(hdr, Some(raw), raw.len() + base, base, skip_mips)
}

/// A texture without its pixels, from its header and how many bytes its
/// `.texturemips` has.
fn read_texture_head(hdr: &[u8], stored: usize, skip_mips: u32) -> Option<Tex> {
    read_texture_of(hdr, None, stored, 0, skip_mips)
}

fn read_texture_of(hdr: &[u8], raw: Option<&[u8]>, stored: usize, base: usize, skip_mips: u32) -> Option<Tex> {
    let (mut w, mut h, mut mips, mut fmt) = (0u64, 0u64, 1u64, 0u64);
    fields(hdr, 0, hdr.len(), |f, v| {
        if let Val::Varint(n) = v {
            match f {
                1 => w = n,
                2 => h = n,
                3 => mips = n,
                4 => fmt = n,
                _ => {}
            }
        }
    });
    let (kind, bpp, tw, th) = format_of(fmt)?;
    if !sane_dims(w, h, mips) {
        return None;
    }
    let block: u32 = if matches!(kind, "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5") { 4 } else { 1 };

    // `AUTO_MIP` means "decide from this texture's own size" - the caller does
    // not know it yet, because the size lives in the header parsed just above.
    let want = if skip_mips == AUTO_MIP {
        track_mip_skip(w as u32, h as u32)
    } else {
        skip_mips
    };
    let skip = if w >= 8 && h >= 8 && matches!(kind, "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5") {
        want.min(mips.saturating_sub(1) as u32)
    } else {
        0
    };
    // ⚠ A payload holding only the tail of the chain (Sebring's
    // tower_roughness: 2048^2 declared, 11 pages stored - the levels from
    // 1024 down): read from the start, the top level never fit and the
    // texture came out empty. Where the stored pages are exactly the chain
    // from some level down, start there.
    let pages_of = |m: u32| -> usize {
        let mw = ((w as u32) >> m).max(1);
        let mh = ((h as u32) >> m).max(1);
        mw.div_ceil(tw).max(1) as usize * mh.div_ceil(th).max(1) as usize
    };
    let mut first = 0u32;
    {
        let mut tail: usize = (0..mips as u32).map(pages_of).sum::<usize>() * PAGE;
        if stored < tail {
            let mut m = 0u32;
            while m + 1 < mips as u32 && tail > stored {
                tail -= pages_of(m) * PAGE;
                m += 1;
            }
            if tail == stored {
                first = m;
            }
        }
    }
    let skip = skip.max(first);
    // the bytes the loop below writes, so `out` is allocated once at its
    // final size: grown level by level it ended at twice its top level
    // (half as much again as the texture, in every decoded texture held)
    let total: usize = {
        let (mut off, mut n) = (0usize, 0usize);
        for m in first..mips as u32 {
            let pages = pages_of(m);
            if off + pages * PAGE > stored {
                break;
            }
            if m >= skip {
                let (mw, mh) = (((w as u32) >> m).max(1), ((h as u32) >> m).max(1));
                n += row_bytes(kind, mw, bpp) * (mh.div_ceil(block).max(1)) as usize;
            }
            off += pages * PAGE;
        }
        n
    };
    let mut out: Vec<u8> = if raw.is_some() { vec![0u8; total] } else { Vec::new() };
    let mut filled = 0usize;
    let mut levels = Vec::new();
    let mut off = 0usize;
    for m in first..mips as u32 {
        let mw = ((w as u32) >> m).max(1);
        let mh = ((h as u32) >> m).max(1);
        // ONE TILE IS ONE FULL PAGE, padded both ways: page count comes from
        // the tile grid, never from the mip's byte size.
        let cols = mw.div_ceil(tw).max(1) as usize;
        let rows = mh.div_ceil(th).max(1) as usize;
        let pages = cols * rows;
        if off + pages * PAGE > stored {
            break;
        }
        if m < skip {
            off += pages * PAGE;
            continue;
        }
        let rb = row_bytes(kind, mw, bpp);
        let need = rb * (mh.div_ceil(block).max(1)) as usize;
        let trb = row_bytes(kind, tw, bpp);
        levels.push(Level { width: mw, height: mh, bytes: need as u64 });
        let Some(raw) = raw else {
            off += pages * PAGE;
            continue;
        };
        let level = &mut out[filled..filled + need];
        filled += need;
        for r in 0..rows {
            for c in 0..cols {
                let page = off + (r * cols + c) * PAGE;
                let keep_w = row_bytes(kind, tw.min(mw - c as u32 * tw), bpp);
                let keep_h =
                    (th.min(mh - r as u32 * th)).div_ceil(block).max(1) as usize;
                for y in 0..keep_h {
                    let src = page + y * trb;
                    let dst = (r * (th / block) as usize + y) * rb + c * trb;
                    if dst + keep_w > need || src + keep_w > stored {
                        break;
                    }
                    level[dst..dst + keep_w].copy_from_slice(&raw[src - base..src - base + keep_w]);
                }
            }
        }
        off += pages * PAGE;
    }
    // ⚠ Formats 5 and 6 are B8G8R8A8 (2 / 3 are R8G8B8A8): read as RGBA the
    // Lamborghini badge is blue, Imola's "EVO" banners blue and the
    // building / garage splat masks swap their red and blue layers.
    // EVOVIEW_BGRA=0: as RGBA, as before.
    if matches!(fmt, 5 | 6) && crate::envc::var("EVOVIEW_BGRA").map_or(true, |v| v != "0") {
        for p in out.chunks_exact_mut(4) {
            p.swap(0, 2);
        }
    }

    Some(Tex {
        format: kind.to_string(),
        srgb: srgb_of(fmt),
        width: ((w as u32) >> skip).max(1),
        height: ((h as u32) >> skip).max(1),
        levels,
        data: out,
    })
}

/// A value in 0..1 as IEEE half-float bits (rounded to nearest).
pub(crate) fn unorm_to_half(v: f32) -> u16 {
    let v = v.clamp(0.0, 1.0);
    if v < 6.103_515_6e-5 {
        // subnormal: v / 2^-24
        return (v * 16_777_216.0).round() as u16;
    }
    let b = v.to_bits();
    let e = ((b >> 23) & 0xff) as i32 - 127 + 15;
    let m = b & 0x7f_ffff;
    let h = ((e as u32) << 10) | (m >> 13);
    // round to nearest on the dropped bits (a carry into the exponent is right)
    (h + ((m >> 12) & 1)) as u16
}

// ------------------------------------------------------------------ cubemap --

/// A decoded cubemap: six faces, each with the same mip chain.
pub struct Cube {
    pub format: String,
    pub size: u32,
    /// per-mip (edge length, bytes per face)
    pub levels: Vec<(u32, usize)>,
    /// face-major: all mips of face 0, then face 1, ...
    pub data: Vec<u8>,
}

/// The game's own environment cubemaps.
///
/// ⚠ Two things about these are NOT what the rest of this file assumes.
///
/// First, the face count lives in header field 6 (6 for a cube); everything
/// else here reads 2D textures and ignores it.
///
/// Second - and this is the one that produced garbage for a while - a cube
/// face's payload is PLAIN LINEAR row-major blocks, paged at 64 KB. It is not
/// tiled. `read_texture_lod` reassembles 256x256 tiles, and doing that to a
/// 1024-wide face interleaves the rows: the image comes out in horizontal
/// stripes with the content still faintly visible through it. Read straight
/// through instead and mip 0 is exactly 16 pages (1048576 B) of a 1024^2 BC7
/// image, which decodes to what it should be - a black room with two angled
/// softbox strips.
///
/// ⚠ Do NOT generalise that to ordinary textures. A 2048^2 car AO map decoded
/// linearly scrambles into a visible tile grid, so 2D textures really are
/// tiled. Both layouts exist; this function is only for the cube path.
///
/// Header field 12 carries the page table - sub4 per-level page offsets, sub5
/// per-level page counts (16,4,1,1,... for 11 mips, repeated per face) - so
/// levels are indexed rather than computed. Small mips share a page.
pub fn read_cubemap(hdr: &[u8], raw: &[u8]) -> Option<Cube> {
    let (mut w, mut h, mut mips, mut fmt, mut faces) = (0u64, 0u64, 1u64, 0u64, 1u64);
    fields(hdr, 0, hdr.len(), |f, v| match (f, v) {
        (1, Val::Varint(n)) => w = n,
        (2, Val::Varint(n)) => h = n,
        (3, Val::Varint(n)) => mips = n,
        (4, Val::Varint(n)) => fmt = n,
        (6, Val::Varint(n)) => faces = n,
        _ => {}
    });
    if faces != 6 || w != h || !sane_dims(w, h, mips) {
        return None;
    }
    let (kind, bpp, _tw, _th) = format_of(fmt)?;
    let block: u32 = if matches!(kind, "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5") { 4 } else { 1 };

    // Level sizes, packed with no alignment between them.
    //
    // ⚠ Header field 12 lists a page offset and page COUNT per level, and
    // taking those literally does not work: it claims 29 pages a face (174 in
    // total, 11.4 MB) for a file that is 8.39 MB. The counts are an
    // allocation hint - every mip below 256 px claims a whole 64 KB page and
    // does not fill it. What is actually stored is each face's chain packed
    // end to end. For 1024^2 BC7 that is
    //   1048576 + 262144 + 65536 + 16384 + 4096 + 1024 + 256 + 64 + 16+16+16
    //   = 1398128 bytes, and 8388768 / 6 = 1398128 exactly.
    let mut levels = Vec::new();
    for m in 0..mips as u32 {
        let mw = ((w as u32) >> m).max(1);
        let rb = row_bytes(kind, mw, bpp);
        let rows = mw.div_ceil(block).max(1) as usize;
        levels.push((mw, rb * rows));
    }
    let face_stride: usize = levels.iter().map(|(_, n)| *n).sum();
    if face_stride == 0 || raw.len() < face_stride * 6 {
        return None;
    }

    let mut out: Vec<u8> = Vec::with_capacity(face_stride * 6);
    for face in 0..6usize {
        let base = face * face_stride;
        out.extend_from_slice(&raw[base..base + face_stride]);
    }
    Some(Cube {
        format: kind.to_string(),
        size: w as u32,
        levels,
        data: out,
    })
}

/// The game's own split-sum BRDF lookup table.
///
/// `content\ibl\specularbrdf` - 256x256, one mip, format 8, RG16F: across N.V,
/// here down the roughness from 0 (`brdf_rows`). It is the split sum of GGX
/// with the height-correlated Smith term, to 0.03 everywhere. The usual
/// polynomial for it gives a rough surface seen at a low angle half of that or
/// less: the far road under a sunset.
pub fn brdf_lut(vfs: &mut Vfs) -> Option<(u32, Vec<u8>)> {
    let hdr = vfs.read("content/ibl/specularbrdf.texture");
    if hdr.is_empty() {
        return None;
    }
    let (mut w, mut h) = (0u64, 0u64);
    fields(&hdr, 0, hdr.len(), |f, v| {
        if let Val::Varint(n) = v {
            match f {
                1 => w = n,
                2 => h = n,
                _ => {}
            }
        }
    });
    if w != h || !sane_dims(w, h, 1) {
        return None;
    }
    let raw = vfs.read("content/ibl/specularbrdf.texturemips");
    let need = (w * h * 4) as usize;
    if raw.len() < need {
        return None;
    }
    Some((w as u32, brdf_rows(&raw[..need], w as usize)?))
}

/// The table's texels in rows: they lie in pages of 128 x 128, and the last row
/// is the smoothest surface. ⚠ They were taken as rows as they lie, and cars had
/// four strips of the table side by side and mirrored too much or too little by
/// up to half of the light.
fn brdf_rows(raw: &[u8], edge: usize) -> Option<Vec<u8>> {
    const TILE: usize = 128;
    if edge % TILE != 0 || raw.len() != edge * edge * 4 {
        return None;
    }
    let mut out = Vec::with_capacity(raw.len());
    for y in (0..edge).rev() {
        for page in (0..edge / TILE).map(|x| (y / TILE * (edge / TILE) + x) * TILE * TILE * 4) {
            let at = page + y % TILE * TILE * 4;
            out.extend_from_slice(&raw[at..at + TILE * 4]);
        }
    }
    Some(out)
}

/// Load a cubemap by virtual path stem (no extension).
pub fn load_cubemap(vfs: &mut Vfs, stem: &str) -> Option<Cube> {
    let hdr = vfs.read(&format!("{stem}.texture"));
    if hdr.is_empty() {
        return None;
    }
    let raw = vfs.read(&format!("{stem}.texturemips"));
    if raw.is_empty() {
        return None;
    }
    read_cubemap(&hdr, &raw)
}

/// The studio the game lights showroom cars in.
///
/// Tried in the order the game ships them: the full-resolution scene first,
/// then the low one. Absent (a car folder with no package underneath) is a
/// normal state, not an error - the shader has an analytic studio for it.
pub fn studio_env(vfs: &mut Vfs) -> Option<Cube> {
    // `--noenv` falls back to the analytic studio, which is what makes the
    // two comparable in a screenshot without rebuilding.
    if std::env::args().any(|a| a == "--noenv") {
        return None;
    }
    const STEMS: [&str; 3] = [
        "content/tracks/common_assets/textures/cubemaps/studio/studio_1_sdr",
        "content/tracks/common_assets/textures/cubemaps/studio/studio_2_sdr",
        "content/tracks/common_assets/textures/cubemaps/studio/studio_1_low_sdr",
    ];
    for stem in STEMS {
        if let Some(c) = load_cubemap(vfs, stem) {
            println!("env: {} ({} px, {} mips)", stem, c.size, c.levels.len());
            return Some(c);
        }
    }
    None
}

// ------------------------------------------------------------------ material --

fn strings_under(d: &[u8], s: usize, e: usize, depth: u32, out: &mut Vec<String>) {
    fields(d, s, e, |_f, v| {
        if let Some((a, b)) = v.range() {
            let t = &d[a..b];
            if !t.is_empty() && t.iter().all(|c| (0x20..0x7f).contains(c)) {
                out.push(String::from_utf8_lossy(t).into_owned());
            } else if depth < 4 {
                strings_under(d, a, b, depth + 1, out);
            }
        }
    });
}

/// A material parameter value: `{ f1 = scalar | f2/f3/f4 = vec2/3/4 }`, each
/// vector a message with its components in fields 1..N.
///
/// ⚠ proto3 OMITS zero fields. Collecting "every float" turned (0, .169, .456)
/// into the vec2 [.169, .456] (which then fell back to grey) and a (1, 0, 0)
/// light colour into the scalar 1. Decode by field number, missing = 0.
fn param_value(d: &[u8], s: usize, e: usize) -> Option<Vec<f32>> {
    let mut out: Option<Vec<f32>> = None;
    fields(d, s, e, |f, v| {
        match (f, v) {
            (1, Val::F32(x)) => out = Some(vec![x]),
            (2..=4, Val::Bytes(a, b)) => {
                let mut c = vec![0.0f32; f as usize];
                let mut got = false;
                fields(d, a, b, |cf, cv| {
                    if let Val::F32(x) = cv {
                        if (1..=c.len() as u32).contains(&cf) {
                            c[cf as usize - 1] = x;
                            got = true;
                        }
                    }
                });
                // An EMPTY vector is every unset param of the shader (the
                // material lists them all); treating it as a real (0,0,0,0)
                // made ext_decals' unused `Basecolor` black out the decals.
                if got {
                    // A vec4 whose w was omitted keeps 3 components, so
                    // `Mat::color` still defaults alpha to 1 as it always did
                    // (w = 0 on a Basecolor is "unset", not transparent).
                    let w_set = c.len() == 4 && c[3] != 0.0;
                    if c.len() == 4 && !w_set {
                        c.truncate(3);
                    }
                    out = Some(c);
                }
            }
            _ => {}
        }
    });
    // ⚠ An EMPTY value is NOT taken as scalar 0: texture, bool and enum
    // params all arrive empty, and inventing 0 for them hid the F2004 decals.
    out
}

#[derive(Clone)]
struct Mat {
    file: String,
    shader: Option<String>,
    slots: HashMap<String, String>,
    params: HashMap<String, f32>,
    colors: HashMap<String, Vec<f32>>,
    /// MaterialData f20 baseMaterialPath: the parent this one inherits from
    base: Option<String>,
    /// f21 / f22 overrideVariables / overrideResources: the variables and
    /// the textures that are its own, not the parent's (value true)
    own_vars: Vec<String>,
    own_res: Vec<String>,
    /// the variables it lists without a value (nought in the game)
    unset: Vec<String>,
}

/// Normalise a material reference or archive path to one comparable key:
/// lowercase, forward slashes, no leading separator.
const SEP: char = '\\';

/// Is a material of this name the car's glazing? (lamp glass is not)
fn names_glazing(file: &str) -> bool {
    let n = file.to_lowercase();
    ["windshield", "windscreen", "window"].iter().any(|w| n.contains(w)) && !n.contains("frame") && !n.contains("seal")
}

/// Windows whose material is not there (a mod that left the file out) get
/// one: as every other missing material they were solid grey, and there was no
/// seeing out of the car.
fn missing_glass(meshes: &[MeshEntry], materials: &mut Vec<MaterialEntry>) {
    let key = |p: &str| norm_mat_path(p).rsplit('/').next().unwrap_or("").to_string();
    let have: std::collections::HashSet<String> = materials.iter().map(|m| key(&m.file)).collect();
    let mut want: Vec<&String> = meshes.iter().flat_map(|m| &m.batches).map(|b| &b.material)
        .filter(|r| names_glazing(&key(r)) && !have.contains(&key(r))).collect();
    want.sort();
    want.dedup();
    // (a windscreen as a windscreen only: the side windows may be tinted)
    let front = |f: &str| { let f = f.to_lowercase(); f.contains("windshield") || f.contains("windscreen") };
    for r in want {
        let like = materials.iter().find(|m| names_glazing(&m.file) && front(&m.file) == front(&key(r)) && m.shader.as_deref().is_some_and(|s| s.eq_ignore_ascii_case("VehicleGlass")));
        let mut m = like.cloned().unwrap_or_else(|| MaterialEntry {
            shader: Some("VehicleGlass".into()),
            params: [("blendMode", 1.0), ("Roughness", 0.05), ("Reflectance", 0.5)].map(|(k, v)| (k.to_string(), v)).into(),
            colors: [("Basecolor".to_string(), vec![0.3, 0.32, 0.33, 0.12])].into(),
            ..Default::default()
        });
        println!("glass {r}: its material is missing, drawn {}", if m.file.is_empty() { "as plain glass".to_string() } else { format!("as {}", m.file) });
        m.file = key(r);
        m.path = norm_mat_path(r);
        materials.push(m);
    }
}

pub fn norm_mat_path(p: &str) -> String {
    p.to_lowercase().replace(SEP, "/").trim_start_matches('/').to_string()
}

fn read_material(d: &[u8], file: &str) -> Option<Mat> {
    let d = d.to_vec();
    let mut m = Mat {
        file: file.to_string(),
        shader: None,
        slots: HashMap::new(),
        params: [("__blend".to_string(), 0.0)].into(),
        colors: HashMap::new(),
        base: None,
        own_vars: Vec::new(),
        own_res: Vec::new(),
        unset: Vec::new(),
    };
    fields(&d, 0, d.len(), |f, v| {
        // f2 MaterialBlendMode, how the engine draws it: 0 opaque, 1 alpha to
        // coverage, 2 alpha blend, 3 rgb blend, 4 alpha test, 5 OIT (1 and 4
        // are two prepasses, one dithers the cutout's edge, the other cuts
        // it: track.rs). (The
        // variable `blendMode` is the shader's: 1 blended, 2 cut out, ..)
        if let (2, crate::proto::Val::Varint(n)) = (f, &v) {
            m.params.insert("__blend".into(), *n as f32);
            return;
        }
        // f30 disableIrradianceVolumes: under the open sky wherever it stands
        if let (30, crate::proto::Val::Varint(n)) = (f, &v) {
            m.params.insert("__open_sky".into(), (*n != 0) as u8 as f32);
            return;
        }
        // top-level f9 / f10: alphaToCoverageOpacityScale / Cutoff - the
        // engine's cutout, copied into Code_opacityScale / Code_cutoff
        // (SPEC_small §1). No car material has an `a2cCutoff` variable.
        if let (9 | 10, crate::proto::Val::F32(x)) = (f, &v) {
            m.params.insert(if f == 9 { "__a2c_scale" } else { "__a2c_cutoff" }.into(), *x);
            return;
        }
        // f110 / f111 / f112: alphaTestOpacityScale / Cutoff / MipClamp, its
        // plain alpha test (track.rs)
        if let (110..=112, crate::proto::Val::F32(x)) = (f, &v) {
            m.params.insert(["__at_scale", "__at_cutoff", "__at_mip"][f as usize - 110].into(), *x);
            return;
        }
        // f11: the cutout prepass's mip bias on the alpha read (Code_mipClamp;
        // the a2c prepass 0x03350b70 passes it as SampleBias's bias)
        if let (11, crate::proto::Val::F32(x)) = (f, &v) {
            m.params.insert("__a2c_mip".into(), *x);
            return;
        }
        // f6 cullMode: 0 Front (the default: back faces culled), 1 Back,
        // 2 None (two-sided), 3 Wireframe
        if let (6, crate::proto::Val::Varint(n)) = (f, &v) {
            m.params.insert("__cull".into(), *n as f32);
            return;
        }
        // f29 windable: the vegetation the engine sways in the wind
        if let (29, crate::proto::Val::Varint(n)) = (f, &v) {
            m.params.insert("__windable".into(), if *n != 0 { 1.0 } else { 0.0 });
            return;
        }
        let (s, e) = match v.range() {
            Some(r) => r,
            None => return,
        };
        match f {
            1 => m.shader = Some(text(&d, (s, e))),
            20 => {
                let b = text(&d, (s, e));
                if !b.is_empty() {
                    m.base = Some(b);
                }
            }
            // { f1 key, f2 bool }: which variables / resources override the parent
            21 | 22 => {
                let (mut key, mut on) = (String::new(), false);
                fields(&d, s, e, |of, ov| match (of, ov) {
                    (1, crate::proto::Val::Bytes(a, b)) => key = text(&d, (a, b)),
                    (2, crate::proto::Val::Varint(n)) => on = n != 0,
                    _ => {}
                });
                if on && !key.is_empty() {
                    if f == 21 { &mut m.own_vars } else { &mut m.own_res }.push(key);
                }
            }
            // ⚠ A parameter is { f1 = name, f2 = <message holding the value> }.
            // The value is NOT a scalar on the parameter itself - reading it
            // that way finds nothing at all, and every material silently comes
            // out with no params and no colours.
            4 => {
                let mut name = String::new();
                let mut floats: Vec<f32> = Vec::new();
                fields(&d, s, e, |pf, pv| {
                    if let Some((a, b)) = pv.range() {
                        if pf == 1 {
                            name = text(&d, (a, b));
                        } else if pf == 2 {
                            floats = param_value(&d, a, b).unwrap_or_default();
                        }
                    }
                });
                if name.is_empty() {
                    return;
                }
                if floats.is_empty() {
                    m.unset.push(name);
                    return;
                }
                // Keep VECTORS as well as scalars: car paint carries its colour
                // in Base_Basecolor / Red_Basecolor, not in a texture.
                if floats.len() == 1 {
                    m.params.insert(name, floats[0]);
                } else {
                    floats.truncate(4);
                    m.colors.insert(name, floats);
                }
            }
            // texture slot: { f1 = slot name, f2 = <message holding the path> }
            5 => {
                let mut name = String::new();
                let mut refs: Vec<String> = Vec::new();
                fields(&d, s, e, |sf, sv| {
                    if let Some((a, b)) = sv.range() {
                        if sf == 1 {
                            name = text(&d, (a, b));
                        } else if sf == 2 {
                            strings_under(&d, a, b, 0, &mut refs);
                        }
                    }
                });
                if !name.is_empty() {
                    let n = refs.len();
                    if let Some(r) = refs.into_iter().next() {
                        m.slots.insert(name, r);
                    } else if crate::envc::var("EVOVIEW_SLOT_LOG").is_ok()
                        && name.contains("BaseColorMap")
                    {
                        // ⚠ Only colour slots. A material declares the FULL slot
                        // list for its shader and leaves most of them empty -
                        // logging every one gives 7000+ lines per track and
                        // reads like a parser bug when nothing is wrong.
                        eprintln!("SLOTDROP	{}	{}	refs={}", m.file, name, n);
                    }
                }
            }
            _ => {}
        }
    });
    Some(m)
}

/// `read_material` as the game makes it: a material that names a parent
/// (f20) is that parent, but for what it flags as its own (`inherit`).
///
/// Monza's road `apshalt_normal` sets only its colour and a few scales; the
/// maps of the road come from common_assets/materials/asphalt_new, and what
/// the file itself says of them is a stale copy of the editor's.
fn read_material_vfs(vfs: &mut Vfs, d: &[u8], file: &str) -> Option<Mat> {
    let m = read_material(d, file)?;
    // (its very file: `find` would take any of that name. No parent of the
    // game's is missing; a mod's that is leaves what its child says)
    let Some(key) = m.base.as_ref().and_then(|b| {
        let (k, b) = (vfs.find(b, None)?, norm_mat_path(b));
        let n = norm_mat_path(&k);
        (n.ends_with(&b) || b.ends_with(&n)).then_some(k)
    }) else { return Some(m) };
    if let Some(p) = vfs.parents.get(&key) {
        return Some(inherit(p, m));
    }
    let pd = vfs.read(&key);
    let Some(p) = read_material(&pd, &base_of(&key)) else { return Some(m) };
    let p = Mat { base: None, own_vars: Vec::new(), own_res: Vec::new(), unset: Vec::new(), ..p };
    let out = inherit(&p, m);
    vfs.parents.insert(key, p);
    Some(out)
}

/// The material the game makes of `m` and the file of its parent `p`
/// (Material's constructor, client exe 20261209 FUN_1420662c0, the same in
/// 20260907 FUN_141e61b10):
/// - the shader and every field of the engine's own (blend, depth and cull
///   mode, cutout, wind, probes, ..) are the parent's. The child's are not
///   looked at, but for f18 renderOrder, which evoview does not use;
/// - a variable is the child's if f21 has it with true and f4 lists it - with
///   no value it is nought - and the parent's otherwise. What the parent does
///   not list either stays at the shader's own default;
/// - a texture is the child's if f22 has it with true and f5 names a file,
///   the parent's otherwise: an empty slot takes nothing away.
/// - The parent is its file as it is: one with a parent of its own gives its
///   own copies, its parent is not asked.
/// Without a list nothing is the child's. The child's other values are what
/// the parent had when the editor last wrote the file. The game's own
/// pictures of its cars show it: the three files of the M2's third rim hold
/// each other's copies (the rim itself was see-through), the Morgan's
/// `special` ones another livery's number and green mudguards.
fn inherit(p: &Mat, m: Mat) -> Mat {
    let mut out = Mat { file: m.file, ..p.clone() };
    let (mut params, mut colors, mut slots) = (m.params, m.colors, m.slots);
    for k in m.own_vars {
        if let Some(v) = params.remove(&k) {
            out.colors.remove(&k);
            out.params.insert(k, v);
        } else if let Some(v) = colors.remove(&k) {
            out.params.remove(&k);
            out.colors.insert(k, v);
        } else if m.unset.contains(&k) {
            if let Some(v) = out.params.get_mut(&k) {
                *v = 0.0;
            } else if let Some(v) = out.colors.get_mut(&k) {
                v.fill(0.0);
            }
        }
    }
    for k in m.own_res {
        if let Some(t) = slots.remove(&k) {
            out.slots.insert(k, t);
        }
    }
    out
}

/// The materials the meshes name that are not among `have` (norm_mat_path):
/// the props' and the shared sets'. ⚠ By the whole path: Brands Hatch has a
/// `box-fence` of its own, and the cages of the stone walls were its chain
/// link. A name alone, or a path that is not there, is the track's own.
fn foreign_materials<'a>(vfs: &Vfs, meshes: impl Iterator<Item = &'a MeshEntry>, have: &[String]) -> Vec<String> {
    let paths: std::collections::HashSet<&str> = have.iter().map(|h| h.as_str()).collect();
    let names: std::collections::HashSet<String> = have.iter().map(|h| base_of(h)).collect();
    let refs: std::collections::BTreeSet<String> = meshes.flat_map(|m| m.batches.iter())
        .map(|b| norm_mat_path(&b.material)).filter(|r| !r.is_empty() && !paths.contains(r.as_str())).collect();
    let mut out: Vec<String> = Vec::new();
    for r in refs {
        let Some(key) = vfs.find(&r, None) else { continue };
        let full = norm_mat_path(&key);
        if (full == r || !names.contains(&base_of(&r))) && !paths.contains(full.as_str()) && !out.contains(&key) {
            out.push(key);
        }
    }
    out
}

/// Fence cards keep coverage in a sibling `foo_alpha.texture` the material
/// never names. Without it every grass card is an opaque black quad.
fn companion_alpha_ref(m: &Mat) -> Option<String> {
    let fence = m
        .shader
        .as_deref()
        .map(|s| s.eq_ignore_ascii_case("Fence"))
        .unwrap_or(false)
        || m.params.get("blendMode").copied().unwrap_or(0.0) >= 1.0;
    if !fence {
        return None;
    }
    if m.slots.keys().any(|k| k.to_lowercase().contains("opacity")) {
        return None;
    }
    let alb = m
        .slots
        .get("txDiffuse")
        .or_else(|| m.slots.get("Base_BaseColorMap"))?;
    let low = alb.replace('\\', "/").to_lowercase();
    if let Some(stem) = low.strip_suffix(".texture") {
        Some(format!("{stem}_alpha.texture"))
    } else {
        Some(format!("{low}_alpha.texture"))
    }
}

// -------------------------------------------------------------------- design --

/// A design slot: which material it drives, and any paint options.
struct Slot {
    id: String,
    material: String,
    paints: Vec<String>,
    /// CustomizableMaterial.is_optional (field 9): an option the visual
    /// preset has to switch on (e.g. the AE86's red interior).
    optional: bool,
    /// The option it belongs to (field 13, 0 = none), and whether it only
    /// follows that one's lead (field 201): the preset names the lead alone.
    group: u64,
    follows: bool,
    /// Channels that copy another material's channel instead of taking a
    /// paint of their own: (this channel, source material, source channel).
    /// CustomizableChannel mode 3 with f20 = material, f21 = channel.
    links: Vec<(usize, String, usize)>,
    /// The channel the slot's paint options (f6.4) dress: the first channel
    /// marked customizable (mode 1 or 2). None = not stated (primary).
    paint_channel: Option<usize>,
}

fn read_design(d: &[u8]) -> Vec<Slot> {
    let d = d.to_vec();
    let mut out = Vec::new();
    fields(&d, 0, d.len(), |f, v| {
        if f != 3 {
            return;
        }
        let (s, e) = match v.range() {
            Some(r) => r,
            None => return,
        };
        let mut slot = Slot { id: String::new(), material: String::new(), paints: Vec::new(),
                              optional: false, group: 0, follows: false, links: Vec::new(), paint_channel: None };
        fields(&d, s, e, |sf, sv| {
            match (sf, &sv) {
                (9, Val::Varint(x)) => slot.optional = *x != 0,
                (13, Val::Varint(x)) => slot.group = *x,
                (201, Val::Varint(x)) => slot.follows = *x != 0,
                _ => {}
            }
            if let Some((a, b)) = sv.range() {
                match sf {
                    1 => slot.id = text(&d, (a, b)),
                    3 => slot.material = text(&d, (a, b)),
                    6 => {
                        let mut refs = Vec::new();
                        strings_under(&d, a, b, 0, &mut refs);
                        for r in refs {
                            if r.ends_with(".oemmultilayercolor") {
                                slot.paints.push(r);
                            }
                        }
                        fields(&d, a, b, |cf, cv| {
                            let (1..=3, Some((ca, cb))) = (cf, cv.range()) else { return };
                            let (mut mode, mut src, mut ch) = (0u64, String::new(), 0u64);
                            fields(&d, ca, cb, |lf, lv| match (lf, lv) {
                                (1, Val::Varint(x)) => mode = x,
                                (21, Val::Varint(x)) => ch = x,
                                (20, Val::Bytes(x, y)) => src = text(&d, (x, y)),
                                _ => {}
                            });
                            if mode == 3 && !src.is_empty() && ch < 3 {
                                slot.links.push((cf as usize - 1, src, ch as usize));
                            }
                            if (mode == 1 || mode == 2) && slot.paint_channel.is_none() {
                                slot.paint_channel = Some(cf as usize - 1);
                            }
                        });
                    }
                    _ => {}
                }
            }
        });
        if !slot.id.is_empty() {
            out.push(slot);
        }
    });
    out
}

struct Paint {
    name: String,
    rgb: [f32; 3],
    metallic: f32,
    roughness: f32,
    clearcoat: f32,
    /// OemMultilayerColorData (Customization.proto in the exe):
    /// 7 clear_coat_roughness, 8 normal_intensity, 9 ignore_material.
    /// normal_intensity is the strength of the layer's detail normal - on body
    /// paint that is flakes_NM, which is all EVO's "metallic flake" is. The
    /// body materials ship Red_NormalScale 0 and rely on the paint for it.
    clearcoat_rough: f32,
    normal_intensity: f32,
    /// Colour only: decals, stitching and leather keep their material's own
    /// roughness/metalness/clear coat.
    ignore_material: bool,
}

fn read_paint(d: &[u8]) -> Option<Paint> {
    let d = d.to_vec();
    let mut p = Paint {
        name: String::new(),
        rgb: [0.0; 3],
        metallic: 0.0,
        roughness: 0.45,
        clearcoat: 0.0,
        clearcoat_rough: 0.0,
        normal_intensity: 0.0,
        ignore_material: false,
    };
    let mut got = false;
    fields(&d, 0, d.len(), |f, v| match (f, v) {
        (2, Val::Bytes(a, b)) => p.name = text(&d, (a, b)),
        (3, Val::Bytes(a, b)) => {
            // ⚠ proto3: a zero channel is omitted (audi_paint_blue_ascari_met
            // has no f1), so index by field number, missing = 0.
            let mut c = [0.0f32; 3];
            fields(&d, a, b, |cf, cv| {
                if let (1..=3, Val::F32(x)) = (cf, cv) {
                    c[cf as usize - 1] = x;
                }
            });
            p.rgb = c;
            got = true;
        }
        (4, Val::F32(x)) => p.metallic = x,
        (5, Val::F32(x)) => p.roughness = x,
        (6, Val::F32(x)) => p.clearcoat = x,
        (7, Val::F32(x)) => p.clearcoat_rough = x,
        (8, Val::F32(x)) => p.normal_intensity = x,
        (9, Val::Varint(x)) => p.ignore_material = x != 0,
        _ => {}
    });
    if got {
        Some(p)
    } else {
        None
    }
}

// ----------------------------------------------------------------- animation --

pub fn read_animation(d: &[u8], name: &str) -> Option<Animation> {
    let d = d.to_vec();
    let mut anim = Animation {
        name: name.to_string(),
        fps: 30.0,
        tracks: Vec::new(),
        frames: 0,
    };
    fields(&d, 0, d.len(), |f, v| {
        if f != 2 {
            return;
        }
        let (s, e) = match v.range() {
            Some(r) => r,
            None => return,
        };
        fields(&d, s, e, |tf, tv| match (tf, tv) {
            (2, Val::F32(x)) if x > 0.0 => anim.fps = x,
            // one repeated field 3 per animated bone
            (3, Val::Bytes(a, b)) => {
                let mut track = Track { bone: String::new(), frames: Vec::new() };
                fields(&d, a, b, |bf, bv| {
                    if let Some((x, y)) = bv.range() {
                        match bf {
                            1 => track.bone = text(&d, (x, y)),
                            // repeated field 2: one 4x4 per frame
                            2 => track.frames.push(matrix(&d, x, y)),
                            _ => {}
                        }
                    }
                });
                if !track.bone.is_empty() && !track.frames.is_empty() {
                    anim.frames = anim.frames.max(track.frames.len());
                    anim.tracks.push(track);
                }
            }
            _ => {}
        });
    });
    if anim.tracks.is_empty() {
        None
    } else {
        Some(anim)
    }
}

// ------------------------------------------------------------------ assembly --

/// Where a file lives: on disk, or inside a .kspkg.
#[derive(Clone)]
enum Src {
    File(PathBuf),
    /// An archive entry and which archive holds it: 0 = the car's own
    /// package, k = `extra[k - 1]` (a base layered underneath).
    /// ⚠ Entry offsets only mean something in their own archive. Reading a
    /// base entry from the mod package returned the mod's bytes at that
    /// offset whenever it lay inside the (smaller) mod file - garbage of the
    /// right length, so the "wrong size, try the next" fallback never fired
    /// (a mod car's shared particle textures decoded as nothing).
    Pkg(crate::pkg::Entry, usize),
    /// Made in memory (online: a player's own look, mp.rs)
    Bytes(std::sync::Arc<Vec<u8>>),
}

/// One lookup surface over a car, whether it is an extracted FOLDER or a car
/// inside a `.kspkg`.
///
/// ⚠ Extracting a car folder just to view it costs 200-800 MB per car. Reading
/// the archive in place means nothing is written to disk at all - so this
/// exists to keep both paths identical to everything above it.
/// Neighbours in an archive are read in one piece over a gap this small, up
/// to a piece this long.
const RUN_GAP: u64 = 32 << 10;
const RUN_MAX: u64 = 8 << 20;

#[derive(Clone, Default)]
struct Table {
    /// virtual path (lowercase, '/' separators) -> where to get the bytes
    entries: HashMap<String, Src>,
    by_base: HashMap<String, Vec<String>>,
}

impl Table {
    /// Of a whole archive: a drive opens the game's twice, for its car and
    /// its track, side by side, and both use the one made first.
    fn of(index: &crate::pkg::Index) -> std::sync::Arc<Table> {
        type Made = (std::sync::Weak<Vec<(String, crate::pkg::Entry)>>, std::sync::Weak<Table>);
        static MADE: std::sync::Mutex<Option<Made>> = std::sync::Mutex::new(None);
        let mut made = MADE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((i, t)) = made.as_ref().and_then(|(i, t)| Some((i.upgrade()?, t.upgrade()?))) {
            if std::sync::Arc::ptr_eq(&i, index) {
                return t;
            }
        }
        let keys: Vec<String> = index.iter().map(|e| e.0.replace('\\', "/")).collect();
        let (entries, by_base) = std::thread::scope(|s| {
            let e = s.spawn(|| keys.iter().zip(index.iter()).map(|(k, e)| (k.clone(), Src::Pkg(e.1, 0))).collect());
            // ⚠ in key order: which of the files of one name `find` picks
            // is by their order here
            let mut order: Vec<&String> = keys.iter().collect();
            order.sort();
            let mut by_base: HashMap<String, Vec<String>> = HashMap::new();
            for k in order {
                by_base.entry(base_of(k)).or_default().push(k.clone());
            }
            (e.join().unwrap_or_else(|e| std::panic::resume_unwind(e)), by_base)
        });
        let t = std::sync::Arc::new(Table { entries, by_base });
        *made = Some((std::sync::Arc::downgrade(index), std::sync::Arc::downgrade(&t)));
        t
    }
}

pub struct Vfs {
    pkg: Option<crate::pkg::Package>,
    /// packages layered underneath (the base game, for a mod car)
    extra: Vec<crate::pkg::Package>,
    /// where every file is (shared by the Vfs of one archive)
    table: std::sync::Arc<Table>,
    /// prefix every car-relative lookup sits under ("" for a folder)
    root: String,
    /// Textures decoded ahead of use by `prefetch_textures`, keyed by
    /// (vfs key, skip_mips). `texture` takes from here first.
    decoded: HashMap<(String, u32), Tex>,
    /// Decoded textures kept for the life of the Vfs (livery switching
    /// reloads the same car many times; see livery.rs). None = off.
    keep: Option<HashMap<(String, u32), Tex>>,
    /// With `keep`: raw bytes of every non-texture file read so far.
    kept_files: HashMap<String, Vec<u8>>,
    /// Textures the viewer already has on the GPU (`mark_resident`): their
    /// pixels are not needed again, so `texture` hands back the header only.
    resident: std::collections::HashSet<String>,
    /// With `keep`: memoised `list` / `list_rec` results (each one scans
    /// every entry - ~80k for a car read out of content.kspkg - and a load
    /// asks for the presets folder dozens of times).
    listed: std::sync::Mutex<HashMap<(bool, String, String), Vec<String>>>,
    /// every key read so far (EVOVIEW_RENDER_AUDIT: what the car ships that
    /// nothing opened)
    reads: std::sync::Mutex<std::collections::HashSet<String>>,
    /// Bytes of VRAM the track's textures may take (vram::track_tex_budget),
    /// set by the track loader before its prefetch; None: the old rule
    /// (track_mip_skip's 4K budget).
    pub tex_budget: Option<u64>,
    /// AUTO_MIP textures' skips as planned to that budget (vfs key -> skip)
    planned: HashMap<String, u32>,
    /// the keys under `root`, sorted, made when first asked for: a car's
    /// load lists its folders some hundred times, and each time went over
    /// all 100k names of the archive
    under_root: std::sync::OnceLock<Vec<String>>,
    /// This Vfs's textures go to the graphics card as they are read (early.rs
    /// uploader): `prefetch_textures`. Set for a session's first load.
    pub early: bool,
    /// ... and those nothing draws are not read
    pub lazy: bool,
    /// what the textures' `Car::tex_src` starts with ("track:"): a track's
    /// are not taken for an opponent's of the same file, two mips down
    pub src_prefix: &'static str,
    /// with `lazy`: the textures some material draws (`drawn_slot`) ...
    drawn: std::collections::HashSet<String>,
    /// ... those only the mean of is wanted (material::mean_r) ...
    meant: std::collections::HashSet<String>,
    /// ... the levels left out of each one that is not held here ...
    skips: HashMap<(String, u32), u32>,
    /// ... with `keep`, the headers of those ...
    heads: HashMap<(String, u32), Tex>,
    /// ... and who reads one again (asset::later)
    second: Option<std::sync::Arc<Vfs>>,
    /// the parents of the materials read so far (`read_material_vfs`): a car's
    /// windows and displays, a town's shop fronts share a few
    parents: HashMap<String, Mat>,
}

/// ⚠ Never bind the EDITOR's placeholder textures. Materials whose real map
/// is supplied at runtime - mirrors, instrument clusters, displays - and most
/// car materials still list an `editor/textures/default_material/...`
/// reference in a legacy slot like txDiffuse. Binding it paints a grey
/// CHECKERBOARD onto every one of those surfaces. With no texture bound they
/// fall back to their base colour, which is what the material intends.
/// ⚠ Except an unauthored car part on a generic Uber/UberBiplanar shader whose
/// only colour map IS the editor's albedo2. The game samples it, so the part
/// is mid grey; skipping it left base colour 1.0 and the Dallara EXP's front
/// grille (ext_grid) rendered as a glowing white rectangle.
fn editor_placeholder(slot: &str, reference: &str, shader: Option<&str>) -> bool {
    let low = reference.replace('\\', "/").to_lowercase();
    let shader_l = shader.unwrap_or("").to_lowercase();
    let flat_grey = slot == "Base_BaseColorMap"
        && low.ends_with("default_material/albedo2.texture")
        && (shader_l == "uberbiplanarmaterial" || shader_l == "ubermaterial");
    !flat_grey && (low.contains("default_material") || low.starts_with("editor/") || low.ends_with("null.texture"))
}

/// A material's texture slots by slot name. ⚠ The map's own order differs
/// on every launch, and the loaders hand out texture indices as they walk
/// it: the scene's texture list (and so the upload order) was never the
/// same twice.
fn slots_in_order(slots: &HashMap<String, String>) -> Vec<(String, String)> {
    let mut v: Vec<(String, String)> = slots.iter().map(|(k, r)| (k.clone(), r.clone())).collect();
    v.sort();
    v
}

/// An archive's entries in key order. ⚠ `Package::by_path` is a HashMap:
/// walked as it comes, the order the keys reached `Vfs::by_base` changed
/// from run to run, and with it which file `find` picked for a name that
/// several folders hold (its last resort is the first hit) - a track or a
/// car bound a different texture on different launches.
fn sorted_by_key(mut v: Vec<(String, crate::pkg::Entry)>) -> Vec<(String, crate::pkg::Entry)> {
    v.sort_by(|a, b| a.0.cmp(&b.0));
    v
}

impl Vfs {
    fn insert(&mut self, key: String, src: Src) {
        // (an override of a key already present keeps its one index entry)
        let t = std::sync::Arc::make_mut(&mut self.table);
        if !t.entries.contains_key(&key) {
            let base = key.rsplit('/').next().unwrap_or("").to_string();
            t.by_base.entry(base).or_default().push(key.clone());
            self.under_root.take();
        }
        t.entries.insert(key, src);
    }

    /// The same files read by another thread: nothing read or decoded here
    /// comes along.
    pub fn again(&self) -> Self {
        Vfs {
            pkg: self.pkg.clone(),
            extra: self.extra.clone(),
            table: self.table.clone(),
            root: self.root.clone(),
            decoded: HashMap::new(),
            keep: None,
            kept_files: HashMap::new(),
            resident: std::collections::HashSet::new(),
            listed: Default::default(),
            reads: Default::default(),
            tex_budget: None,
            planned: HashMap::new(),
            under_root: Default::default(),
            early: false,
            lazy: false,
            src_prefix: self.src_prefix,
            drawn: Default::default(),
            meant: Default::default(),
            skips: HashMap::new(),
            heads: HashMap::new(),
            second: None,
            parents: HashMap::new(),
        }
    }

    /// A session's first load, which the renderer is waiting for: see `early`
    /// and `lazy`. EVOVIEW_TEX_EARLY=0: every texture read, and uploaded from
    /// memory by the renderer.
    pub fn first_load(&mut self) {
        let on = crate::early::on() && crate::envc::var("EVOVIEW_TEX_EARLY").map_or(true, |v| v != "0");
        (self.early, self.lazy) = (on, on);
    }

    /// ac1: the AC1 car folder this Vfs was opened on (a kn5 at its top),
    /// None for every EVO car.
    pub fn ac1_car_dir(&self) -> Option<PathBuf> {
        self.table.entries.iter().find_map(|(k, src)| match src {
            Src::File(p) if !k.contains('/') && k.ends_with(".kn5") => p.parent().map(Path::to_path_buf),
            _ => None,
        })
    }

    /// A car folder on disk, plus any shared asset roots.
    pub fn folder(dir: &Path, asset_roots: &[PathBuf]) -> Self {
        let mut v = Vfs {
            pkg: None,
            extra: Vec::new(),
            table: Default::default(),
            root: String::new(),
            decoded: HashMap::new(),
            keep: None,
            kept_files: HashMap::new(),
            resident: std::collections::HashSet::new(),
            listed: Default::default(),
            reads: Default::default(),
            tex_budget: None,
            planned: HashMap::new(),
            under_root: Default::default(),
            early: false,
            lazy: false,
            src_prefix: "",
            drawn: Default::default(),
            meant: Default::default(),
            skips: HashMap::new(),
            heads: HashMap::new(),
            second: None,
            parents: HashMap::new(),
        };
        let mut files = Vec::new();
        collect_all(dir, &mut files);
        for f in files {
            if let Ok(rel) = f.strip_prefix(dir) {
                let key = rel.to_string_lossy().replace('\\', "/").to_lowercase();
                v.insert(key, Src::File(f.clone()));
            }
        }
        for r in asset_roots {
            let mut extra = Vec::new();
            collect_all(r, &mut extra);
            for f in extra {
                if let Ok(rel) = f.strip_prefix(r) {
                    let key = format!("::shared/{}",
                        rel.to_string_lossy().replace('\\', "/").to_lowercase());
                    v.insert(key, Src::File(f.clone()));
                }
            }
        }
        v
    }

    /// Layer a second archive UNDER this one: entries already present win.
    ///
    /// ⚠ A mod .kspkg contains only its own car. Shared assets - the tyre
    /// material above all - live in the base game package, so without this a
    /// modded car renders its tyres on the fallback material.
    /// Layer only the parts of a base archive we can actually need.
    ///
    /// `content.kspkg` holds ~80k entries; inserting all of them to reach a few
    /// hundred shared files cost ~600 ms of load time. Shared assets all live
    /// under `common_assets`, and `find()` resolves by basename, so restricting
    /// the layer to those prefixes changes nothing that resolves - it just
    /// stops building an index of every track in the game to look up a tyre.
    pub fn under_prefixes(&mut self, base: crate::pkg::Package, prefixes: &[&str]) {
        let add: Vec<(String, crate::pkg::Entry)> = base
            .by_path
            .iter()
            .map(|(k, e)| (k.replace('\\', "/").to_lowercase(), *e))
            .filter(|(k, _)| prefixes.iter().any(|p| k.starts_with(p)))
            .filter(|(k, _)| !self.table.entries.contains_key(k))
            .collect();
        let add = sorted_by_key(add);
        let owner = self.extra.len() + 1;
        for (k, e) in add {
            self.insert(k, Src::Pkg(e, owner));
        }
        self.extra.push(base);
    }

    /// Mount the game's loose override root for `prefix` (e.g.
    /// "content/cars/<id>/") OVER this archive: files there win, as they do
    /// in the game (`[fastStorage] Opening non-packed file`).
    ///
    /// ⚠ Mods that carry their own textures ship the `.texturemips` LOOSE
    /// under Saved Games/ACE/mods/content/ (DirectStorage cannot read the
    /// encrypted ones in a package) - read from the package alone, every
    /// texture of such a mod came out empty (ks_bmw_m8_comp_mod_v1: 98 of 98).
    pub fn over_loose(&mut self, prefix: &str) {
        let root = match crate::envc::var_os("EVOVIEW_MODS_DIR") {
            Some(d) => PathBuf::from(d),
            None => {
                let Some(home) = crate::envc::var_os("USERPROFILE") else { return };
                Path::new(&home).join("Saved Games").join("ACE").join("mods")
            }
        };
        let dir = root.join(prefix.trim_end_matches('/').replace('/', std::path::MAIN_SEPARATOR_STR));
        if !dir.is_dir() {
            return;
        }
        let mut files = Vec::new();
        collect_all(&dir, &mut files);
        let n = files.len();
        for f in files {
            if let Ok(rel) = f.strip_prefix(&root) {
                let key = rel.to_string_lossy().replace('\\', "/").to_lowercase();
                self.insert(key, Src::File(f.clone()));
            }
        }
        if n > 0 {
            println!("loose overrides: {n} file(s) from {}", dir.display());
        }
    }

    pub fn under(&mut self, base: crate::pkg::Package) {
        let add: Vec<(String, crate::pkg::Entry)> = base
            .by_path
            .iter()
            .map(|(k, e)| (k.replace('\\', "/").to_lowercase(), *e))
            .filter(|(k, _)| !self.table.entries.contains_key(k))
            .collect();
        let add = sorted_by_key(add);
        let owner = self.extra.len() + 1;
        for (k, e) in add {
            self.insert(k, Src::Pkg(e, owner));
        }
        self.extra.push(base);
    }

    /// One car inside an archive. Nothing is written to disk.
    pub fn package(pkg: crate::pkg::Package, car_id: &str) -> Self {
        Self::package_prefix(pkg, format!("content/cars/{}/", car_id.to_lowercase()))
    }

    /// One track folder inside an archive (`content/tracks/<id>/`).
    pub fn package_track(pkg: crate::pkg::Package, folder: &str) -> Self {
        Self::package_prefix(pkg, format!("content/tracks/{}/", folder.to_lowercase()))
    }

    fn package_prefix(pkg: crate::pkg::Package, root: String) -> Self {
        let t = std::time::Instant::now();
        let v = Self::package_prefix_inner(pkg, root);
        crate::perf::add("vfs index", t.elapsed().as_secs_f64());
        v
    }

    fn package_prefix_inner(pkg: crate::pkg::Package, root: String) -> Self {
        let mut v = Vfs {
            table: Default::default(),
            root,
            pkg: None,
            extra: Vec::new(),
            decoded: HashMap::new(),
            keep: None,
            kept_files: HashMap::new(),
            resident: std::collections::HashSet::new(),
            listed: Default::default(),
            reads: Default::default(),
            tex_budget: None,
            planned: HashMap::new(),
            under_root: Default::default(),
            early: false,
            lazy: false,
            src_prefix: "",
            drawn: Default::default(),
            meant: Default::default(),
            skips: HashMap::new(),
            heads: HashMap::new(),
            second: None,
            parents: HashMap::new(),
        };
        if let Some(ix) = &pkg.whole {
            v.table = Table::of(ix);
            v.pkg = Some(pkg);
            return v;
        }
        let own: Vec<(String, crate::pkg::Entry)> = pkg.by_path.iter().map(|(path, e)| (path.replace('\\', "/"), *e)).collect();
        for (path, e) in sorted_by_key(own) {
            v.insert(path, Src::Pkg(e, 0));
        }
        v.pkg = Some(pkg);
        v
    }

    pub fn read(&mut self, key: &str) -> Vec<u8> {
        let r = self.read_raw(key);
        // a `.car` is handed out as the game assembles it: the active final
        // state's tuning parts applied (tuning.rs; EVOVIEW_TUNING_PARTS=0:
        // the file as shipped)
        if key.ends_with(".car") {
            return crate::tuning::assembled(self, key, r);
        }
        r
    }

    /// The file's bytes as shipped (no tuning-part assembly).
    pub(crate) fn read_raw(&mut self, key: &str) -> Vec<u8> {
        if let Some(b) = self.kept_files.get(key) {
            return b.clone();
        }
        let t = std::time::Instant::now();
        let mut r = self.read_inner(key);
        perturb_hooks(key, &mut r);
        // (a track's scene files are read once a pass, the Eifel's 49 MB ten
        // times: kept until `drop_prefetched`)
        if self.keep.is_some() && !key.ends_with(".texture") && !key.ends_with(".texturemips") || key.ends_with(".scene") {
            self.kept_files.insert(key.to_string(), r.clone());
        }
        crate::perf::add("file read", t.elapsed().as_secs_f64());
        r
    }

    /// `f` of each file's bytes, in order, read and worked by several
    /// threads. For files read once: what is `keep`-kept is not added to.
    fn read_par<T: Send>(&self, keys: &[String], f: impl Fn(&[u8]) -> T + Sync) -> Vec<T> {
        let from: Vec<(&str, usize, usize)> = keys.iter().map(|k| (k.as_str(), 0, usize::MAX)).collect();
        let mut got: Vec<Option<T>> = keys.iter().map(|_| None).collect();
        self.read_batch(&from, |i, b| (i, f(b)), |(i, t)| got[i] = Some(t));
        // (a failed read is an empty file, as `read_inner` has it)
        got.into_iter().map(|t| t.unwrap_or_else(|| f(&[]))).collect()
    }

    /// The first `n` bytes of each file, or all of a shorter one.
    pub fn read_starts(&self, keys: &[String], n: usize) -> Vec<Vec<u8>> {
        let files: Vec<(&str, usize, usize)> = keys.iter().map(|k| (k.as_str(), 0, n)).collect();
        let mut got = vec![Vec::new(); keys.len()];
        self.read_batch(&files, |i, b| (i, b.to_vec()), |(i, b)| got[i] = b);
        got
    }

    /// Read files, each from one byte of it to another (or its end), and give the bytes of each to
    /// `work` (on the threads that read) and its result to `done` (here, as
    /// they come). In the order they lie on the disk, neighbours in one
    /// read: that is what a SATA disk is fast at.
    fn read_batch<T: Send>(&self, files: &[(&str, usize, usize)], work: impl Fn(usize, &[u8]) -> T + Sync, done: impl FnMut(T)) {
        self.read_batch_parts(files, &[], work, done)
    }

    /// `read_batch`, but of a file with `parts` (counted from its first byte
    /// asked for) only those are read, the rest is zero.
    fn read_batch_parts<T: Send>(&self, files: &[(&str, usize, usize)], parts: &[Vec<(usize, usize)>], work: impl Fn(usize, &[u8]) -> T + Sync, mut done: impl FnMut(T)) {
        let in_parts = |i: usize| parts.get(i).is_some_and(|p| !p.is_empty());
        // (archive, offset, end, file); a file that is not in an archive: a
        // run of its own
        let mut at: Vec<(usize, u64, u64, usize)> = Vec::with_capacity(files.len());
        let hooked = ["EVOVIEW_PERTURB", "EVOVIEW_READ_DUMP"].iter().any(|v| crate::envc::var_os(v).is_some());
        for (i, (key, start, end)) in files.iter().enumerate() {
            at.push(match self.table.entries.get(*key) {
                Some(Src::Pkg(e, owner)) if !hooked && !self.kept_files.contains_key(*key) => {
                    let end = (*end).min(e.size as usize);
                    let start = (*start).min(end);
                    (*owner, e.offset + start as u64, e.offset + end as u64, i)
                }
                _ => (usize::MAX, i as u64 * RUN_MAX, i as u64 * RUN_MAX, i),
            });
        }
        at.sort_unstable();
        let mut runs: Vec<std::ops::Range<usize>> = Vec::new();
        for (k, f) in at.iter().enumerate() {
            match runs.last_mut() {
                Some(r) if f.0 != usize::MAX && !in_parts(f.3) && !in_parts(at[r.start].3) && at[r.start].0 == f.0 && f.1 <= at[k - 1].2 + RUN_GAP && f.2 - at[r.start].1 <= RUN_MAX => r.end = k + 1,
                _ => runs.push(k..k + 1),
            }
        }
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get() / 2).clamp(1, if parts.is_empty() { 8 } else { 12 }).min(runs.len());
        let next = std::sync::atomic::AtomicUsize::new(0);
        let (at, runs, next, work) = (&at, &runs, &next, &work);
        std::thread::scope(|sc| {
            // (a short queue: finished work waits for `done`, not in memory)
            let (tell, got) = std::sync::mpsc::sync_channel::<T>(16);
            for _ in 0..threads {
                let tell = tell.clone();
                sc.spawn(move || {
                    while let Some(r) = runs.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                        let fs = &at[r.clone()];
                        let t = std::time::Instant::now();
                        let (key, start, end) = files[fs[0].3];
                        if fs[0].0 == usize::MAX {
                            let b = self.whole(key);
                            crate::perf::add("file read", t.elapsed().as_secs_f64());
                            let _ = tell.send(work(fs[0].3, b.get(start..end.min(b.len())).unwrap_or(&[])));
                            continue;
                        }
                        let (from, to) = (fs[0].1, fs.iter().map(|f| f.2).max().unwrap_or(0));
                        let pkg = if fs[0].0 == 0 { self.pkg.as_ref() } else { self.extra.get(fs[0].0 - 1) };
                        let mut run = pkg.and_then(|p| match parts.get(fs[0].3).filter(|p| !p.is_empty()) {
                            Some(q) => p.read_parts(from, (to - from) as usize, q),
                            None => p.read_run(from, (to - from) as usize),
                        }).unwrap_or_default();
                        crate::perf::add("file read", t.elapsed().as_secs_f64());
                        for f in fs {
                            let (key, start, _) = files[f.3];
                            if files[f.3].2 > 4096 {
                                self.note_read(key, f.2 - f.1);
                            }
                            let b = run.get_mut((f.1 - from) as usize..(f.2 - from) as usize).unwrap_or(&mut []);
                            if let Some(Src::Pkg(e, _)) = self.table.entries.get(key) {
                                crate::pkg::Package::unpack(*e, start, b);
                            }
                            let _ = tell.send(work(f.3, b));
                        }
                    }
                });
            }
            drop(tell);
            for t in got {
                done(t);
            }
        });
    }

    /// Where the first LOD of each mesh file ends: a mesh drawn once is drawn
    /// by that one, and the coarser ones after it are a third of its file.
    fn first_lods<'a>(&self, keys: &'a [String]) -> Vec<(&'a str, usize, usize)> {
        let mut out: Vec<(&str, usize, usize)> = keys.iter().map(|k| (k.as_str(), 0, usize::MAX)).collect();
        // (a small file is read sooner than looked into)
        let big: Vec<usize> = (0..keys.len()).filter(|&i| matches!(self.table.entries.get(&keys[i]), Some(Src::Pkg(e, _)) if e.size > 256 << 10)).collect();
        let heads: Vec<(&str, usize, usize)> = big.iter().map(|&i| (keys[i].as_str(), 0, 4096)).collect();
        self.read_batch(&heads, |i, b| (i, first_lod_end(b)), |(i, end)| if let Some(end) = end { out[big[i]].2 = end });
        // (what comes after the LODs is a few bytes, `read_others`: read too
        // where there is but one LOD)
        for (f, &i) in out.iter_mut().zip(&(0..keys.len()).collect::<Vec<_>>()) {
            if f.2 != usize::MAX && self.size_of(&keys[i]) as usize <= f.2 + (64 << 10) {
                f.2 = usize::MAX;
            }
        }
        out
    }

    /// `read_others` of the files `first_lods` reads in part only: what
    /// comes after their last LOD, found by going from one to the next.
    fn after_lods(&self, files: &[(&str, usize, usize)]) -> HashMap<usize, crate::cull::Others> {
        let mut at: Vec<(usize, usize)> = files.iter().enumerate().filter(|(_, f)| f.2 != usize::MAX).map(|(i, f)| (i, f.2)).collect();
        let mut found = HashMap::new();
        // (no mesh has more than eight)
        for _ in 0..16 {
            if at.is_empty() {
                break;
            }
            let ask: Vec<(&str, usize, usize)> = at.iter().map(|&(i, p)| (files[i].0, p, p + 4096)).collect();
            let mut next = Vec::new();
            self.read_batch(&ask, |k, b| (k, first_lod_end(b).filter(|_| b.first() == Some(&0x2a)), read_others(b)), |(k, end, o)| match end {
                Some(e) => next.push((at[k].0, at[k].1 + e)),
                None => { found.insert(at[k].0, o); }
            });
            at = next;
        }
        found
    }

    /// A file's bytes: the copy kept, or read (`read_raw` that keeps nothing).
    fn whole(&self, key: &str) -> Vec<u8> {
        if let Some(b) = self.kept_files.get(key) {
            return b.clone();
        }
        let mut r = self.read_inner(key);
        perturb_hooks(key, &mut r);
        r
    }

    /// The file's size as stored (0: none).
    fn size_of(&self, key: &str) -> u64 {
        match self.table.entries.get(key) {
            Some(Src::Pkg(e, _)) => e.size as u64,
            Some(Src::File(p)) => std::fs::metadata(p).map_or(0, |m| m.len()),
            Some(Src::Bytes(b)) => b.len() as u64,
            None => 0,
        }
    }

    /// Remember that a file was read, and count its bytes by kind
    /// (EVOVIEW_IO_BY_EXT).
    fn note_read(&self, key: &str, bytes: u64) {
        if let Ok(mut r) = self.reads.lock() {
            r.insert(key.to_string());
        }
        if crate::envc::var_os("EVOVIEW_IO_BY_EXT").is_some() {
            if let Some(Src::Pkg(..)) = self.table.entries.get(key) {
                let ext = key.rsplit('.').next().unwrap_or("");
                let name: &'static str = match ext {
                    "texturemips" => "io: texturemips", "texture" => "io: texture", "mesh" => "io: mesh",
                    "scene" => "io: scene", "material" => "io: material", "bank" => "io: bank",
                    "animation" | "anim" => "io: animation", _ => "io: other",
                };
                crate::perf::add_bytes(name, bytes);
                static SEEN: std::sync::Mutex<Option<HashMap<String, (u32, u64)>>> = std::sync::Mutex::new(None);
                if let Ok(mut g) = SEEN.lock() {
                    let m = g.get_or_insert_with(HashMap::new);
                    let x = m.entry(key.to_string()).or_insert((0, bytes));
                    x.0 += 1;
                    if x.0 >= 2 {
                        crate::perf::add_bytes("io: re-read", bytes);
                        if x.0 == 2 && bytes > 8 << 20 {
                            eprintln!("IOREREAD {key} {:.1} MB", bytes as f64 / 1048576.0);
                        }
                    }
                }
            }
        }
    }

    fn read_inner(&self, key: &str) -> Vec<u8> {
        self.note_read(key, match self.table.entries.get(key) { Some(Src::Pkg(e, _)) => e.size as u64, _ => 0 });
        match self.table.entries.get(key) {
            Some(Src::File(p)) => std::fs::read(p).unwrap_or_default(),
            Some(Src::Bytes(b)) => b.to_vec(),
            Some(Src::Pkg(e, owner)) => {
                // the owner archive only: ⚠ retrying the same offset/size in
                // every OTHER archive (a failed read) returned unrelated bytes
                // of the right length - offsets only mean something in their
                // own archive (see Src::Pkg)
                let e = *e;
                match owner {
                    0 => self.pkg.as_ref().map(|p| p.read(e)).unwrap_or_default(),
                    k => self.extra.get(k - 1).map(|p| p.read(e)).unwrap_or_default(),
                }
            }
            None => Vec::new(),
        }
    }

    /// A plain entry (a `.texturemips`, a loose file) readable in parts
    /// later without the Vfs (the terrain's splat quadrants).
    pub fn plain_slice(&self, key: &str) -> Option<crate::pkg::PlainSlice> {
        match self.table.entries.get(key)? {
            Src::File(p) => crate::pkg::PlainSlice::open_file(p),
            Src::Pkg(e, 0) => self.pkg.as_ref()?.plain_slice(*e),
            Src::Pkg(e, k) => self.extra.get(k - 1)?.plain_slice(*e),
            _ => None,
        }
    }

    /// A texture's `.texturemips` for header `hdr` at `skip_mips`: only from
    /// the first level kept (the top ones are the front of the file and are
    /// skipped unread - most of the bytes of a car on the grid), the rest
    /// zero. Anything but a plain package entry holding the whole chain is
    /// read whole, as before.
    fn read_mips(&self, hdr: &[u8], key: &str, skip_mips: u32) -> Vec<u8> {
        let Some(Src::Pkg(e, owner)) = self.table.entries.get(key) else { return self.read_inner(key) };
        let e = *e;
        let start = mips_skip_bytes(hdr, e.size as usize, skip_mips);
        if start == 0 || !e.plain {
            return self.read_inner(key);
        }
        if let Ok(mut r) = self.reads.lock() {
            r.insert(key.to_string());
        }
        let got = match owner {
            0 => self.pkg.as_ref().map(|p| p.read_from(e, start)).unwrap_or_default(),
            k => self.extra.get(k - 1).map(|p| p.read_from(e, start)).unwrap_or_default(),
        };
        if got.len() == e.size as usize {
            return got;
        }
        self.read_inner(key)
    }

    /// Every file under the car's root (lowercase keys), and whether it
    /// has been read.
    pub fn audit_files(&self) -> Vec<(String, bool)> {
        let r = self.reads.lock().map(|r| r.clone()).unwrap_or_default();
        let mut out: Vec<(String, bool)> = self.table.entries.keys()
            .filter(|k| k.starts_with(&self.root))
            .map(|k| (k.clone(), r.contains(k)))
            .collect();
        out.sort();
        out
    }

    /// Whether `key` has been read.
    pub fn was_read(&self, key: &str) -> bool {
        self.reads.lock().map_or(false, |r| r.contains(key))
    }

    pub fn root(&self) -> &str {
        &self.root
    }

    /// Replace one file's bytes by its full key ("content/cars/...", any
    /// case or separator); the schema-coverage harness (carphys tests)
    /// swaps edited copies of the car's data in and out with it.
    #[cfg(test)]
    pub fn put_key(&mut self, key: &str, bytes: Vec<u8>) {
        let key = key.replace('\\', "/").to_lowercase();
        self.kept_files.remove(&key);
        self.parents.remove(&key);
        if !self.table.entries.contains_key(&key) {
            self.insert(key, Src::Bytes(std::sync::Arc::new(bytes)));
        } else {
            std::sync::Arc::make_mut(&mut self.table).entries.insert(key, Src::Bytes(std::sync::Arc::new(bytes)));
        }
        self.forget_lists();
    }

    /// Add a file made in memory at `rel` (car-relative, e.g.
    /// "presets/x.visualcarpreset"), replacing any of that name.
    pub fn add_file(&mut self, rel: &str, bytes: Vec<u8>) {
        let key = format!("{}{}", self.root, rel.replace('\\', "/").to_lowercase());
        self.kept_files.remove(&key);
        self.parents.remove(&key);
        if !self.table.entries.contains_key(&key) {
            self.insert(key, Src::Bytes(std::sync::Arc::new(bytes)));
        } else {
            std::sync::Arc::make_mut(&mut self.table).entries.insert(key, Src::Bytes(std::sync::Arc::new(bytes)));
        }
        self.forget_lists();
    }

    pub fn exists(&self, key: &str) -> bool {
        self.table.entries.contains_key(key)
    }

    /// Read and decode one `.texture` (+ its `.texturemips`), using a
    /// prefetched result when there is one.
    fn texture(&mut self, key: &str, skip_mips: u32) -> Option<Tex> {
        let id = (key.to_string(), skip_mips);
        if let Some(t) = self.keep.as_ref().and_then(|k| k.get(&id)) {
            return Some(t.clone()); // a header only once it is resident
        }
        let t = match self.decoded.remove(&id) {
            Some(t) => Some(t),
            None => {
                let hdr = self.read(key);
                let s = match (skip_mips, self.planned.get(key)) {
                    (AUTO_MIP, Some(&p)) => p,
                    _ => concrete_skip(&hdr, skip_mips),
                };
                let mips = self.read_mips(&hdr, &mips_key(key), s);
                read_texture_lod(&hdr, &mips, s)
            }
        };
        if let (Some(k), Some(t)) = (self.keep.as_mut(), t.as_ref()) {
            if t.data.is_empty() && !t.levels.is_empty() {
                self.heads.insert(id, t.clone());
            } else {
                k.insert(id, t.clone());
            }
        }
        t
    }

    /// A texture at full size, by a reference to it, and its key.
    fn full_texture(&self, reference: &str) -> Option<(String, Tex)> {
        let k = self.find(reference, None)?;
        let t = read_texture_lod(&self.whole(&k), &self.whole(&mips_key(&k)), 0)?;
        Some((k, t))
    }

    /// Where the bytes of a texture that `texture` gave as a header only are
    /// said to be; None: it has them.
    fn elsewhere(&mut self, key: &str, skip_mips: u32, t: &Tex) -> Option<[u64; 2]> {
        let &skip = self.skips.get(&(key.to_string(), skip_mips)).filter(|_| t.data.is_empty() && !t.levels.is_empty())?;
        if self.second.is_none() {
            self.second = Some(std::sync::Arc::new(self.again()));
        }
        let (v, key) = (self.second.clone()?, key.to_string());
        Some(crate::asset::later(t.levels.iter().map(|l| l.bytes).sum(), std::sync::Arc::new(move || {
            crate::perf::stamp(&format!("read again: {key}"));
            let hdr = v.whole(&key);
            read_texture_lod(&hdr, &v.read_mips(&hdr, &mips_key(&key), skip), skip).map_or(Vec::new(), |t| t.data)
        })))
    }

    /// Read files that are wanted one by one soon, side by side; they are
    /// kept until `drop_prefetched`.
    fn read_ahead(&mut self, keys: &[String]) {
        let mut keys: Vec<String> = keys.iter().filter(|k| !self.kept_files.contains_key(*k)).cloned().collect();
        keys.sort_unstable();
        keys.dedup();
        let got = self.read_par(&keys, |b| b.to_vec());
        self.kept_files.extend(keys.into_iter().zip(got));
    }

    /// Keep every decoded texture (and every other file read) for later
    /// loads of the same car.
    pub fn keep_textures(&mut self) {
        self.keep.get_or_insert_with(HashMap::new);
    }

    /// The viewer holds these textures (vfs keys) on the GPU, keyed the same
    /// way: drop their pixels here and serve headers from now on.
    pub fn mark_resident(&mut self, keys: &[String]) {
        let Some(keep) = self.keep.as_mut() else { return };
        for k in keys {
            let heads: Vec<(String, u32)> = self.heads.keys().filter(|h| h.0 == *k).cloned().collect();
            for h in heads {
                if let Some(t) = self.heads.remove(&h) {
                    keep.insert(h, t);
                }
            }
            if self.resident.insert(k.clone()) {
                for ((kk, _), t) in keep.iter_mut() {
                    if kk == k {
                        t.data = Vec::new();
                    }
                }
            }
        }
    }

    /// Undo `keep_textures`: free every kept texture, file and listing
    /// (build_race, once an opponent model's looks are all loaded).
    pub fn drop_kept(&mut self) {
        self.keep = None;
        self.kept_files = HashMap::new();
        self.parents = HashMap::new();
        self.decoded = HashMap::new();
        self.resident.clear();
        if let Ok(mut l) = self.listed.lock() {
            *l = HashMap::new();
        }
    }

    /// Forget prefetched textures nobody took (after the material pass), and
    /// the scene files.
    pub fn drop_prefetched(&mut self) {
        self.decoded = HashMap::new();
        self.parents = HashMap::new();
        if self.keep.is_none() {
            self.kept_files = HashMap::new();
        }
    }

    /// Read and decode `keys` on a few worker threads, ahead of the
    /// (sequential) material pass that consumes them through `texture`.
    ///
    /// Reading is positional and decoding is pure, so the order cannot change
    /// the result - only how long the load takes. Kept to a handful of
    /// threads: the load should not take the whole machine. Returns the bytes
    /// decoded, so the caller can size its blob once.
    pub fn prefetch_textures(&mut self, keys: &[String], skip_mips: u32) -> usize {
        let mut keys: Vec<&String> = keys
            .iter()
            .filter(|k| self.table.entries.contains_key(k.as_str()))
            .filter(|k| !self.decoded.contains_key(&((*k).clone(), skip_mips)))
            .filter(|k| !self.keep.as_ref().map_or(false, |m| m.contains_key(&((*k).clone(), skip_mips))))
            .collect();
        keys.sort();
        keys.dedup();
        if keys.is_empty() {
            return 0;
        }
        let t0 = std::time::Instant::now();
        let up = if self.early { crate::early::uploader() } else { None };
        // AUTO_MIP: every map's skip decided here, in sorted-key order, from
        // its header - in the workers the 4K budget went to whichever
        // textures were scheduled first, different every run
        let whole: Vec<(&str, usize, usize)> = keys.iter().map(|k| (k.as_str(), 0, usize::MAX)).collect();
        let mut hdrs: Vec<Vec<u8>> = vec![Vec::new(); keys.len()];
        self.read_batch(&whole, |i, b| (i, b.to_vec()), |(i, b)| hdrs[i] = b);
        let skips: Vec<u32> = if skip_mips == AUTO_MIP {
            // with a VRAM budget (and no EVOVIEW_TEX_LOD): every map at full
            // size, the biggest giving up top levels until they all fit
            match self.tex_budget {
                Some(b) if crate::envc::var_os("EVOVIEW_TEX_LOD").is_none() => {
                    let p = plan_track_mips(&hdrs, b);
                    self.planned.extend(keys.iter().map(|k| k.to_string()).zip(p.iter().copied()));
                    p
                }
                _ => hdrs.iter().map(|h| concrete_skip(h, AUTO_MIP)).collect(),
            }
        } else {
            vec![skip_mips; keys.len()]
        };
        // the levels kept only: the skipped ones are the front of the file,
        // and most of its bytes
        let (mut total, mut got) = (0usize, Vec::with_capacity(keys.len()));
        // what nothing draws: its header, and no more
        let mut skips = skips;
        if self.lazy {
            let mut at = 0;
            let mut kept = Vec::new();
            // (their small levels are enough for the mean)
            let small: Vec<(usize, String, u32)> = keys.iter().enumerate().filter(|(_, k)| self.meant.contains(**k) && !self.drawn.contains(**k)).filter_map(|(i, k)| {
                let t = read_texture_head(&hdrs[i], self.size_of(&mips_key(k)) as usize, skips[i])?;
                let far = t.levels.iter().position(|l| l.width.max(l.height) <= 32).unwrap_or(t.levels.len().saturating_sub(1));
                Some((i, mips_key(k), skips[i] + far as u32))
            }).collect();
            let from: Vec<usize> = small.iter().map(|(i, k, s)| match self.table.entries.get(k) {
                Some(Src::Pkg(e, _)) if e.plain => mips_skip_bytes(&hdrs[*i], e.size as usize, *s),
                _ => 0,
            }).collect();
            let files: Vec<(&str, usize, usize)> = small.iter().zip(&from).map(|(s, &f)| (s.1.as_str(), f, usize::MAX)).collect();
            // (a level that small is a page, and no other is looked at)
            let page: Vec<Vec<(usize, usize)>> = from.iter().map(|&f| if f > 0 { vec![(0, PAGE)] } else { Vec::new() }).collect();
            self.read_batch_parts(&files, &page, |j, b| (j, read_texture_tail(&hdrs[small[j].0], b, from[j], small[j].2)), |(j, t)| {
                if let Some(t) = t {
                    let e = TextureEntry { name: String::new(), format: t.format, width: t.width, height: t.height, levels: t.levels, srgb: t.srgb, data: [0; 2] };
                    crate::material::know_mean(format!("{}{}", self.src_prefix, keys[small[j].0]), &e, &t.data);
                }
            });
            for (i, k) in keys.iter().enumerate() {
                self.skips.insert(((*k).clone(), skip_mips), skips[i]);
                if !self.drawn.contains(*k) {
                    if let Some(t) = read_texture_head(&hdrs[i], self.size_of(&mips_key(k)) as usize, skips[i]) {
                        got.push((((*k).clone(), skip_mips), t));
                        continue;
                    }
                }
                kept.push(i);
            }
            for &i in &kept {
                (keys[at], skips[at]) = (keys[i], skips[i]);
                hdrs.swap(at, i);
                at += 1;
            }
            keys.truncate(at);
            hdrs.truncate(at);
            skips.truncate(at);
        }
        let names: Vec<String> = keys.iter().map(|k| mips_key(k)).collect();
        let files: Vec<(&str, usize, usize)> = names.iter().enumerate().map(|(i, k)| {
            let from = match self.table.entries.get(k) {
                Some(Src::Pkg(e, _)) if e.plain => mips_skip_bytes(&hdrs[i], e.size as usize, skips[i]),
                _ => 0,
            };
            (k.as_str(), from, usize::MAX)
        }).collect();
        // and of those only what is used: a level smaller than a page still
        // fills one, so most of a small texture's file is padding
        let parts: Vec<Vec<(usize, usize)>> = names.iter().enumerate().map(|(i, k)| match self.table.entries.get(k) {
            Some(Src::Pkg(e, _)) if e.plain => mips_parts(&hdrs[i], e.size as usize, skips[i], files[i].1),
            _ => Vec::new(),
        }).collect();
        self.read_batch_parts(&files, &parts, |i, b| (i, read_texture_tail(&hdrs[i], b, files[i].1, skips[i])), |(i, t)| {
            if let Some(mut t) = t {
                if let Some(u) = up.as_ref().filter(|_| !t.levels.is_empty()) {
                    let e = TextureEntry { name: base_of(keys[i]).replace(".texture", ""), format: t.format.clone(), width: t.width, height: t.height,
                                           levels: t.levels.clone(), srgb: t.srgb, data: [0; 2] };
                    if u.cache.put(&u.device, &u.queue, &format!("{}{}", self.src_prefix, keys[i]), &e, &t.data) {
                        t.data = Vec::new();
                    }
                }
                total += t.data.len();
                got.push(((keys[i].clone(), skip_mips), t));
            }
        });
        self.decoded.extend(got);
        crate::perf::add("texture prefetch (wall)", t0.elapsed().as_secs_f64());
        total
    }

    /// Files that belong to THIS track. A rooted package VFS (stock circuit)
    /// is everything under `content/tracks/<id>/`. A loose folder is only
    /// on-disk files — never the --base kspkg, or every other circuit
    /// would be planted on the drift map.
    pub fn own_keys(&self, ext: &str) -> Vec<String> {
        let dot = format!(".{}", ext.to_lowercase());
        self.starting(&self.root)
            .iter()
            .filter(|k| {
                if !k.ends_with(&dot) {
                    return false;
                }
                let low = k.to_lowercase();
                if low.contains("/irradiance") || low.contains("/physics") {
                    return false;
                }
                !self.root.is_empty() || matches!(self.table.entries.get(*k), Some(Src::File(_)))
            })
            .cloned()
            .collect()
    }

    /// The keys that start with `want` (which starts with the root), sorted.
    fn starting(&self, want: &str) -> &[String] {
        let all = self.under_root.get_or_init(|| {
            let mut v: Vec<String> = self.table.entries.keys().filter(|k| k.starts_with(&self.root)).cloned().collect();
            v.sort_unstable();
            v
        });
        let from = all.partition_point(|k| k.as_str() < want);
        let n = all[from..].partition_point(|k| k.starts_with(want));
        &all[from..from + n]
    }

    /// Files anywhere under `<car>/<subdir>` with the given extension.
    ///
    /// ⚠ Recursive on purpose. Cars with trim variants keep their materials in
    /// `materials/<variant>/`, so listing only the top level leaves nearly
    /// every batch on the fallback material - which is opaque grey, and drawn
    /// in the OPAQUE pass, so it also makes glass solid.
    pub fn list_rec(&self, subdir: &str, ext: &str) -> Vec<String> {
        self.memo_list(true, subdir, ext, || self.list_rec_inner(subdir, ext))
    }

    /// Drop the memoised listings (a file was added).
    fn forget_lists(&self) {
        self.listed.lock().unwrap().clear();
    }

    fn memo_list(&self, rec: bool, subdir: &str, ext: &str, f: impl FnOnce() -> Vec<String>) -> Vec<String> {
        if self.keep.is_none() {
            return f();
        }
        let id = (rec, subdir.to_lowercase(), ext.to_lowercase());
        if let Some(v) = self.listed.lock().unwrap().get(&id) {
            return v.clone();
        }
        let v = f();
        self.listed.lock().unwrap().insert(id, v.clone());
        v
    }

    fn list_rec_inner(&self, subdir: &str, ext: &str) -> Vec<String> {
        // An empty subdir must not become "/" or every relative key misses.
        let want = if subdir.is_empty() {
            self.root.clone()
        } else if self.root.is_empty() {
            format!("{}/", subdir.to_lowercase())
        } else {
            format!("{}{}/", self.root, subdir.to_lowercase())
        };
        let dot = format!(".{}", ext.to_lowercase());
        self.starting(&want).iter().filter(|k| k.ends_with(&dot)).cloned().collect()
    }

    /// Files directly under `<car>/<subdir>` with the given extension.
    pub fn list(&self, subdir: &str, ext: &str) -> Vec<String> {
        self.memo_list(false, subdir, ext, || self.list_inner(subdir, ext))
    }

    fn list_inner(&self, subdir: &str, ext: &str) -> Vec<String> {
        let want = if subdir.is_empty() {
            self.root.clone()
        } else {
            format!("{}{}/", self.root, subdir.to_lowercase())
        };
        let dot = format!(".{}", ext.to_lowercase());
        self.starting(&want).iter().filter(|k| k.ends_with(&dot) && !k[want.len()..].contains('/')).cloned().collect()
    }

    /// Resolve an engine reference by file name. `near` (a material's own
    /// folder) wins, which is what lets a livery texture beat the car default
    /// of the same name.
    pub fn find(&self, reference: &str, near: Option<&str>) -> Option<String> {
        let rel = reference.replace('\\', "/").to_lowercase();
        let base = rel.rsplit('/').next()?.to_string();
        let hits = self.table.by_base.get(&base)?;
        if let Some(n) = near {
            if let Some(h) = hits.iter().find(|k| parent_of(k) == n) {
                return Some(h.clone());
            }
        }
        // prefer an exact tail match over a bare name collision
        if let Some(h) = hits.iter().find(|k| k.ends_with(&rel) || rel.ends_with(*k)) {
            return Some(h.clone());
        }
        if rel.len() > 12 {
            if let Some(h) = hits.iter().find(|k| k.contains(&rel) || rel.contains(*k)) {
                return Some(h.clone());
            }
        }
        hits.first().cloned()
    }
}

/// The textures `paths` (materials) bind directly, resolved the way the
/// material passes resolve them, so they can be decoded in parallel first.
/// Anything this misses (sibling / companion lookups, tyre overrides) is
/// simply decoded later, in line.
fn material_texture_keys(vfs: &mut Vfs, paths: &[String]) -> Vec<String> {
    vfs.read_ahead(paths);
    let mut keys = Vec::new();
    for path in paths {
        let mb = vfs.read(path);
        let Some(m) = read_material_vfs(vfs, &mb, &base_of(path)) else { continue };
        let near = parent_of(path).to_string();
        let nothing = |reference: &str| {
            let low = reference.replace('\\', "/").to_lowercase();
            low.contains("default_material") || low.starts_with("editor/")
                || low.contains("/null.texture") || low.ends_with("null.texture")
        };
        for (slot, reference) in m.slots.iter() {
            if nothing(reference) {
                continue;
            }
            if let Some(found) = vfs.find(reference, Some(&near)) {
                if vfs.lazy {
                    let track = !vfs.src_prefix.is_empty();
                    let beside = |s: &str| m.slots.get(s).is_some_and(|r| !nothing(r));
                    if drawn_slot(slot, track) && !switched_off(&m.params, slot) && !passed_over(slot, track, m.shader.as_deref(), beside) {
                        vfs.drawn.insert(found.clone());
                    } else if track && (slot.ends_with("_RoughnessMap") || slot.ends_with("_AmbientOcclusionMap") && !switched_off(&m.params, slot)) {
                        vfs.meant.insert(found.clone());
                    }
                }
                keys.push(found);
            }
        }
    }
    keys
}

/// Is a material's texture in this slot known to be drawn? The others are not
/// read until someone asks for their pixels all the same (Vfs::elsewhere), so
/// a name missing here costs time and no picture (EVOVIEW_BOOT_LOG names it).
fn drawn_slot(slot: &str, track: bool) -> bool {
    DRAWN_SLOTS.binary_search(&slot).is_ok() && !(track && CAR_SLOTS.contains(&slot))
}

/// Does the material say that it does without this map (Red_HasNormalMap 0)
/// or its layer (Red_Enable 0)?
fn switched_off(params: &HashMap<String, f32>, slot: &str) -> bool {
    let off = |name: &str| params.get(name) == Some(&0.0);
    match slot.split_once('_') {
        Some((layer @ ("Base" | "Red" | "Green" | "Blue"), map)) => off(&format!("{layer}_Has{map}")) || layer != "Base" && off(&format!("{layer}_Enable")),
        _ => off(&format!("Has{slot}")),
    }
}

/// Is this map left for another one the material has (`beside`)? A track's
/// tx... slots are what Assetto Corsa's shaders read, kept beside the maps the
/// game draws; its road shader has maps of its own (track.rs).
fn passed_over(slot: &str, track: bool, shader: Option<&str>, beside: impl Fn(&str) -> bool) -> bool {
    if !track {
        return slot == "Green_AmbientOcclusionMap" && beside("Red_AmbientOcclusionMap");
    }
    if shader.is_some_and(|s| s.eq_ignore_ascii_case("DynamicTrack")) && beside("Base_BaseMap") && beside("Detail_Map") {
        return !["Base_BaseMap", "Detail_Map", "Variation_Map", "Detail_NormalMap", "Imperfections_Map", "PigmentMaskMap"].contains(&slot);
    }
    // (the video walls' picture is their txDiffuse)
    if shader.is_some_and(|s| s.eq_ignore_ascii_case("particle")) {
        return false;
    }
    // (signals.rs plain)
    if shader.is_some_and(|s| s.eq_ignore_ascii_case("semaphore")) {
        return slot.contains('_');
    }
    match slot {
        "txDiffuse" => beside("Base_BaseColorMap") || beside("BaseColorMap"),
        "txNormal" => beside("Base_NormalMap") || beside("NormalMap"),
        "txRoughness" => beside("Base_RoughnessMap") || beside("RoughnessMap"),
        _ => false,
    }
}

/// Those of them only a car's materials draw.
const CAR_SLOTS: &[&str] = &[
    "Red_RoughnessMap", "Green_RoughnessMap", "Blue_RoughnessMap", "Red_AmbientOcclusionMap",
    "Green_AmbientOcclusionMap", "Dirt_Map", "txAO",
];

const DRAWN_SLOTS: &[&str] = &[
    "AlbedoMap", "AmbientOcclusionMap", "BaseColorMap", "Base_AmbientOcclusionMap", "Base_BaseColorMap",
    "Base_BaseMap", "Base_ClearCoatMap", "Base_ClearCoatNormalMap", "Base_EmissiveMap", "Base_MetalnessMap",
    "Base_NormalMap", "Base_OpacityMap", "Base_RoughnessMap", "Blue_BaseColorMap", "Blue_ClearCoatNormalMap",
    "Blue_DetailMaskMap", "Blue_EmissiveMap", "Blue_NormalMap", "Blue_OpacityMap", "Blue_RoughnessMap", "DetailMap", "Detail_Map",
    "Detail_NormalMap", "DiffuseMap", "Dirt_Map", "EmissiveMap", "FunctionMask1", "FunctionMask2",
    "GlobalAo_AmbientOcclusionMap", "Green_AmbientOcclusionMap", "Green_BaseColorMap",
    "Green_ClearCoatNormalMap", "Green_DetailMaskMap", "Green_EmissiveMap", "Green_NormalMap", "Green_OpacityMap", "Green_RoughnessMap",
    "Imperfections_Map", "InteriorMapping_Texture", "LedMask", "MetalnessMap", "NormalMap", "OpacityMap", "PigmentMaskMap",
    "Red_AmbientOcclusionMap", "Red_BaseColorMap", "Red_ClearCoatNormalMap", "Red_DetailMaskMap",
    "Red_EmissiveMap", "Red_NormalMap", "Red_OpacityMap", "Red_RoughnessMap", "RoughnessMap", "SpatMap", "SplatMap", "SubsurfaceColorMap",
    "Variation_Map", "ksDiffuse", "txAO", "txDetail", "txDiffuse", "txNormal", "txOpacity", "txRoughness",
];

/// File name of a vfs key, lowercase.
pub(crate) fn base_of(key: &str) -> String {
    key.rsplit('/').next().unwrap_or(key).to_string()
}

fn collect_all(root: &Path, out: &mut Vec<PathBuf>) {
    let Ok(rd) = std::fs::read_dir(root) else { return };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            collect_all(&p, out);
        } else {
            out.push(p);
        }
    }
}

fn parent_of(key: &str) -> &str {
    match key.rfind('/') {
        Some(i) => &key[..i],
        None => "",
    }
}

pub struct Loaded {
    pub car: Car,
    pub skeleton: Skeleton,
    pub animations: Vec<Animation>,
}

/// Read a car - from an extracted folder or straight out of a .kspkg.
/// Everything a car can need from outside its own folder lives under one of
/// these. Widen only with a measurement: each extra prefix is load time.
const SHARED_PREFIXES: &[&str] = &[
    "content/cars/common_assets/",
    "content/tracks/common_assets/",
    // the driver: its parts, and the default outfits (~1.9k entries)
    "content/characters/",
    "system/saveddrivers/",
    // particle emitters, curves and textures (exhaust flames, tyre smoke)
    "content/particles/",
];

/// The same set in the archive's own backslash form, applied while the table is
/// being read so non-shared entries never get allocated at all.
const SHARED_PKG_PREFIXES: &[&str] = &[
    r"content\cars\common_assets\",
    r"content\tracks\common_assets\",
    r"content\characters\",
    r"system\saveddrivers\",
    r"content\particles\",
];

/// The files a car folder is loaded from (kept by livery.rs for switching).
pub fn car_dir_vfs(dir: &Path, asset_roots: &[PathBuf]) -> Result<Vfs, String> {
    if !dir.is_dir() {
        return Err(format!("{} is not a directory", dir.display()));
    }
    // Shared assets - tyres, paints, the studio environment - belong to the
    // player's own install, so we layer their content.kspkg underneath rather
    // than shipping a copy of Kunos' files. Entries in the car folder still win.
    //
    // Opening it costs ~300 ms: content.kspkg has ~80k entries and the whole
    // table has to be read to index any of them. Walking the car folder takes
    // about as long and needs no archive, so the two run together and the
    // archive is effectively free.
    let base_job = std::thread::spawn(|| {
        let path = crate::install::find_content_kspkg()?;
        match crate::pkg::Package::open_filtered(&path, SHARED_PKG_PREFIXES) {
            Ok(p) => Some((path, p)),
            Err(e) => {
                eprintln!("shared assets: {} could not be read ({e})", path.display());
                None
            }
        }
    });

    let mut vfs = Vfs::folder(dir, asset_roots);

    match base_job.join() {
        Ok(Some((path, p))) => {
            println!("shared assets: {}", path.display());
            vfs.under_prefixes(p, SHARED_PREFIXES);
        }
        _ => {
            if asset_roots.iter().all(|r| !r.exists()) {
                eprintln!("{}", crate::install::missing_note());
            }
        }
    }
    Ok(vfs)
}

/// Every car inside an archive, without loading any of them.
pub fn list_package(pkg_path: &Path) -> Result<Vec<String>, String> {
    Ok(crate::pkg::Package::open(pkg_path)?.cars())
}

/// Every track folder inside an archive that has static meshes.
pub fn list_tracks(pkg_path: &Path) -> Result<Vec<String>, String> {
    Ok(crate::pkg::Package::open(pkg_path)?.tracks())
}

/// Read one track out of an archive. Static meshes only - no vegetation kit.
/// `world` = Some(true) loads shipped Eifel/village containers; None infers
/// from the folder name (on for nurburgring).
pub fn load_track_from_package_opts(
    pkg_path: &Path,
    folder: &str,
    base: Option<&Path>,
    world: Option<bool>,
) -> Result<Loaded, String> {
    TRACK_4K_SEEN.store(0, std::sync::atomic::Ordering::Relaxed);
    let pkg = crate::pkg::Package::open_whole(pkg_path)?;
    if !pkg.any_under(&format!("content\\tracks\\{}\\", folder.to_lowercase().replace('/', "\\")), |_| true) {
        return Err(format!("{folder} is not in {}", pkg_path.display()));
    }
    let mut vfs = Vfs::package_track(pkg, folder);
    vfs.over_loose(&format!("content/tracks/{}/", folder.to_lowercase()));
    if let Some(b) = base {
        if b != pkg_path {
            vfs.under(crate::pkg::Package::open(b)?);
        }
    }
    load_track_opts(&mut vfs, world.unwrap_or(is_eifel_world_folder(folder)))
}

/// The sky's maps, into a track's textures: the cirrus layer, the stars, the
/// pattern of a head light (as shared by all tracks as they are), and
/// for the old sky alone (EVOVIEW_SKY_MODEL=old) the weather map its clouds
/// are laid out by.
fn sky_textures(read: [Option<Tex>; 4], env: &mut crate::track::TrackEnv, textures: &mut Vec<TextureEntry>, add: &mut dyn FnMut(Vec<u8>) -> [u64; 2]) {
    for (t, name) in read.into_iter().zip(["weather_map6", "cirrus_layer", "stars_skydome", "projection_light_1"]) {
        let Some(t) = t else { continue };
        let data = add(t.data);
        textures.push(TextureEntry { name: name.into(), format: t.format, width: t.width, height: t.height, levels: t.levels, srgb: t.srgb, data });
        let slot = match name {
            "cirrus_layer" => &mut env.cirrus_tex,
            "stars_skydome" => &mut env.stars_tex,
            "projection_light_1" => &mut env.beam_tex,
            _ => &mut env.weather_tex,
        };
        *slot = Some(textures.len() - 1);
    }
}

fn read_sky(vfs: &Vfs) -> [Option<Tex>; 4] {
    let old = crate::clouds::old_sky();
    [(old, "content/weather/weather_map6.texture"), (true, "content/weather/clouds/cirrus_layer.texture"),
     (!old, "content/tracks/common_assets/textures/sky/stars_skydome.texture"),
     (!old, "content/cars/common_assets/instruments/lights/projection_light_1.texture")].map(|(on, p)| vfs.full_texture(p).filter(|_| on).map(|t| t.1))
}

/// The game's clouds for a track that is not the game's (AC1, a map from
/// nothing): the noise volume and the two weather maps, out of content.kspkg,
/// and its table of what surfaces mirror.
/// They need nothing of the track, so a thread reads them beside it.
pub struct BorrowedSky {
    noise: Option<Vec<u8>>,
    maps: [Option<Tex>; 4],
    brdf: Option<(u32, Vec<u8>)>,
}

impl BorrowedSky {
    pub fn read(pkg: &Path) -> Option<BorrowedSky> {
        crate::perf::time("env: borrowed sky", || {
            let mut vfs = Vfs::package_track(crate::pkg::Package::open(pkg).ok()?, "common_assets");
            Some(BorrowedSky { noise: crate::track::load_cloud_noise(&mut vfs), maps: read_sky(&vfs), brdf: brdf_lut(&mut vfs) })
        })
    }

    pub fn put(self, env: &mut crate::track::TrackEnv, textures: &mut Vec<TextureEntry>, add: &mut dyn FnMut(Vec<u8>) -> [u64; 2]) {
        env.cloud_noise = self.noise;
        env.brdf = self.brdf;
        sky_textures(self.maps, env, textures, add);
    }
}

/// `track` is a folder id inside `pkg`, or a path to a loose imported track
/// folder (then `pkg`, the game's content.kspkg, backs it for shared assets).
pub fn load_track_any(pkg: &Path, track: &str, base: Option<&Path>) -> Result<Loaded, String> {
    // a map being made from nothing (src/edit)
    if track == crate::edit::open::NEW {
        return crate::edit::open::empty_track(pkg);
    }
    // ac1: an AC1 track folder [/layout], drawn from its kn5s (src/ac1)
    if let Some((folder, layout)) = crate::ac1::parse(track) {
        return crate::ac1::track::load(&folder, layout.as_deref(), Some(pkg));
    }
    let dir = Path::new(track);
    if dir.is_dir() {
        load_track_dir_opts(dir, Some(pkg), None)
    } else {
        // a mod track id: installed loose under Saved Games/ACE/mods
        let m = crate::envc::var_os("USERPROFILE")
            .map(|h| Path::new(&h).join("Saved Games").join("ACE").join("mods").join("content").join("tracks").join(track))
            .filter(|d| d.is_dir());
        match load_track_from_package_opts(pkg, track, base, None) {
            Err(e) if m.is_some() && e.contains("is not in") => {
                println!("track {track}: the mod {}", m.as_ref().unwrap().display());
                load_track_dir_opts(m.as_ref().unwrap(), Some(pkg), None)
            }
            r => r,
        }
    }
}

/// A loose imported track folder (a mod manager / ACECM install).
/// `base` is the game content.kspkg so vegetation in common_assets resolves.
pub fn load_track_dir_opts(
    dir: &Path,
    base: Option<&Path>,
    world: Option<bool>,
) -> Result<Loaded, String> {
    if !dir.is_dir() {
        return Err(format!("{} is not a directory", dir.display()));
    }
    // a fresh 4K budget per track, as the package path resets it
    TRACK_4K_SEEN.store(0, std::sync::atomic::Ordering::Relaxed);
    let mut vfs = Vfs::folder(dir, &[]);
    if let Some(b) = base {
        if let Ok(pkg) = crate::pkg::Package::open(b) {
            vfs.under(pkg);
        }
    }
    let infer = is_eifel_world_folder(
        dir.file_name().and_then(|s| s.to_str()).unwrap_or(""),
    );
    load_track_opts(&mut vfs, world.unwrap_or(infer))
}

struct SceneInst {
    /// (shared by the placements of one set: a million on the free roam map)
    path: std::sync::Arc<str>,
    pos: [f32; 3],
    euler: [f32; 3],
    scale: [f32; 3],
    /// the instance set it is one of (signals.rs numbers them; 0 = none), and
    /// which of it
    set: [u32; 2],
}

/// A number for an instance set of its own.
static SETS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(1);

fn next_set() -> u32 {
    SETS.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// The sets are counted from the start again: the track editor's look of a map
/// has its trees in the same colours each time it is loaded.
pub fn count_sets_anew() {
    SETS.store(1, std::sync::atomic::Ordering::Relaxed);
}

fn f3_at(buf: &[u8], i: usize) -> [f32; 3] {
    let o = i * 12;
    if o + 12 > buf.len() {
        return [0.0; 3];
    }
    [
        f32::from_le_bytes(buf[o..o + 4].try_into().unwrap()),
        f32::from_le_bytes(buf[o + 4..o + 8].try_into().unwrap()),
        f32::from_le_bytes(buf[o + 8..o + 12].try_into().unwrap()),
    ]
}

pub(crate) fn euler_rot(e: [f32; 3]) -> [[f32; 3]; 3] {
    // Scene eulers, left-handed Y-up (sine signs flipped vs RH); positions
    // are already in the viewer's Y-up space. ⚠ The order is X, then Y, then
    // Z (v * Rx * Ry * Rz), NOT Unity's ZXY: Imola's truss frames
    // (180, 65.8, 180) and (-173, -82.7, 173) only line up with the rows
    // their instances form - and stay upright - in this order; ZXY swung the
    // start gantry's truss diagonally. Yaw-only props and (180, yaw, 180)
    // spectators come out the same either way.
    let (sx, cx) = e[0].to_radians().sin_cos();
    let (sy, cy) = e[1].to_radians().sin_cos();
    let (sz, cz) = e[2].to_radians().sin_cos();
    let rx = [[1.0, 0.0, 0.0], [0.0, cx, sx], [0.0, -sx, cx]];
    let ry = [[cy, 0.0, -sy], [0.0, 1.0, 0.0], [sy, 0.0, cy]];
    let rz = [[cz, sz, 0.0], [-sz, cz, 0.0], [0.0, 0.0, 1.0]];
    mat3_mul(rx, mat3_mul(ry, rz))
}

/// A scene euler as the column-vector rotation everything placed from a
/// scene uses (instances, nodes, statics, colliders): euler_rot's transpose.
/// ⚠ euler_rot itself went in un-transposed, which mirrored every yaw: an
/// instance at (0, a, 0) turned -a and one at (180, a, 180) turned a the
/// wrong way, so Imola's pit-wall fence panels (180, 10.7, 180) sat 21 deg
/// across the wall in a zigzag. Transposed, all 20 of Imola's fence and
/// barrier rows line up with the line their instances form (< 0.1 deg).
/// Nodes used to get negated eulers to make up for it, which equals the
/// transpose only for a pure yaw.
fn scene_rot(e: [f32; 3]) -> [[f32; 3]; 3] {
    let r = euler_rot(e);
    std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]))
}

fn mat3_mul(a: [[f32; 3]; 3], b: [[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let mut m = [[0.0f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    m
}

/// Column-major world matrix for WGSL `mat4x4(c0,c1,c2,c3) * v`.
///
/// ⚠ The first version uploaded this row-major and relied on a transpose
/// that is correct for bone tables but inverted instance yaw/pitch. Trees
/// lay on their side and grass cards became white walls and floors.
/// Every collider mesh baked to world space (trackdrive.rs builds its grid
/// from this). One triangle list for the whole track, a surface per triangle.
/// The animated props' clips and bone slots (track.rs TrackAnim).
fn build_track_anim(vfs: &Vfs, meshes: &[MeshEntry], list: Vec<(usize, Vec<Bone>, String)>)
        -> Option<crate::track::TrackAnim> {
    if list.is_empty() {
        return None;
    }
    // each clip once, read and parsed side by side
    let mut seen = std::collections::HashSet::new();
    let paths: Vec<(&String, String)> = list.iter().map(|l| &l.2).filter(|p| seen.insert(p.to_lowercase()))
        .filter_map(|p| Some((p, vfs.find(&p.replace('\\', "/"), None)?))).collect();
    let files: Vec<(&str, usize, usize)> = paths.iter().map(|p| (p.1.as_str(), 0, usize::MAX)).collect();
    let mut read: Vec<Option<Animation>> = paths.iter().map(|_| None).collect();
    vfs.read_batch(&files, |i, b| (i, read_animation(b, paths[i].0)), |(i, a)| read[i] = a);
    let mut clips: Vec<Animation> = Vec::new();
    let mut clip_of: HashMap<String, usize> = HashMap::new();
    for ((p, _), a) in paths.iter().zip(read) {
        if let Some(a) = a {
            clip_of.insert(p.to_lowercase(), clips.len());
            clips.push(a);
        }
    }
    let mut out = crate::track::TrackAnim::default();
    for (mi, bones, path) in list {
        let ci = clip_of.get(&path.to_lowercase()).copied();
        let Some(ci) = ci else { continue };
        // a few phase-shifted copies, so a stand of identical spectators
        // does not wave in lockstep
        let n = meshes[mi].xforms.len().max(1);
        let variants = n.min(4) as u32;
        let nb = bones.len() as u32;
        out.meshes.push(crate::track::AnimMesh {
            mesh: mi, skel: Skeleton::build(bones), clip: ci, base: out.slots, variants,
        });
        out.slots += nb * variants;
    }
    out.clips = clips;
    // EVOVIEW_ANIM_DUMP=<mesh name part>: the skin matrices of that mesh at
    // frame 63 (debugging against an offline skin)
    if let Ok(want) = crate::envc::var("EVOVIEW_ANIM_DUMP") {
        for am in &out.meshes {
            if !meshes[am.mesh].name.contains(want.as_str()) || meshes[am.mesh].name.contains('#') {
                continue;
            }
            let a = &out.clips[am.clip];
            let p = am.skel.pose_many(&[(a, 63.0 / a.fps)]);
            for (i, b) in am.skel.bones.iter().enumerate() {
                if ["flag.013", "flag_Base", "A_Head", "RightHand"].contains(&b.name.as_str()) {
                    eprintln!("ANIMDUMP {} {} {:?}", meshes[am.mesh].name, b.name,
                              p[i].iter().map(|x| (x * 1000.0).round() / 1000.0).collect::<Vec<_>>());
                }
            }
        }
    }
    println!("track animation: {} animated mesh level(s), {} clip(s), {} bone slot(s)",
             out.meshes.len(), out.clips.len(), out.slots);
    (!out.meshes.is_empty()).then_some(out)
}

/// An instanced mesh's file, decoded (load_track_opts).
struct SetFile {
    lods: Vec<(f32, Lod)>,
    /// MeshData lodOut, ditheredLodOut
    out: (f32, f32),
    force_shadow: bool,
    others: crate::cull::Others,
    bounds: Option<[[f32; 3]; 2]>,
}

/// A mesh file's first LOD, for the collision: where the drawn mesh's
/// positions and indices lie in the track's blob, or read for this alone.
enum Geo {
    Blob([u64; 2], [u64; 2]),
    Own(Vec<u8>, Vec<u32>),
}

impl Geo {
    fn of<'a>(&'a self, blob: &'a crate::asset::Blob) -> (std::borrow::Cow<'a, [[f32; 3]]>, std::borrow::Cow<'a, [u32]>) {
        fn cast<T: bytemuck::AnyBitPattern + bytemuck::NoUninit>(b: &[u8]) -> std::borrow::Cow<'_, [T]> {
            let b = &b[..b.len() / std::mem::size_of::<T>() * std::mem::size_of::<T>()];
            match bytemuck::try_cast_slice(b) {
                Ok(s) => s.into(),
                Err(_) => b.chunks_exact(std::mem::size_of::<T>()).map(bytemuck::pod_read_unaligned).collect::<Vec<T>>().into(),
            }
        }
        match self {
            Geo::Blob(p, i) => (cast(blob.slice(p[0], p[1])), cast(blob.slice(i[0], i[1]))),
            Geo::Own(p, i) => (cast(p), i.as_slice().into()),
        }
    }
}

/// The collision's meshes that are not drawn (or were left out), read into
/// `geo` beside those the drawing passes put there.
fn collision_meshes(vfs: &Vfs, colliders: &[(SceneInst, String, bool)], wall_insts: &[(SceneInst, bool)], geo: &mut HashMap<String, Geo>) {
    let mut seen: std::collections::HashSet<String> = Default::default();
    let (mut paths, mut keys) = (Vec::new(), Vec::new());
    // (placements of one mesh come in runs)
    let mut last = "";
    for path in colliders.iter().map(|c| &*c.0.path).chain(wall_insts.iter().map(|w| &*w.0.path)) {
        if path == last {
            continue;
        }
        last = path;
        let low = path.to_lowercase();
        if !geo.contains_key(&low) && seen.insert(low.clone()) {
            if let Some(k) = vfs.find(path, None) {
                paths.push(low);
                keys.push(k);
            }
        }
    }
    let files = vfs.first_lods(&keys);
    vfs.read_batch(&files, |i, b| (i, read_mesh(b)), |(i, lod)| if let Some(l) = lod {
        geo.insert(paths[i].clone(), Geo::Own(l.positions, l.indices));
    });
}

fn build_collision(blob: &crate::asset::Blob, geo: &HashMap<String, Geo>, colliders: &[(SceneInst, String, bool)], wall_insts: &[(SceneInst, bool)])
        -> Option<crate::track::Collision> {
    if colliders.is_empty() {
        return None;
    }
    let t0 = std::time::Instant::now();
    let mut c = crate::track::Collision::default();
    // EVOVIEW_WALL_SRC="x,z": which collider / instance made the walls near a point
    let mut tri_src: Vec<(usize, usize, String)> = Vec::new();
    let wall_src: Option<(f32, f32)> = crate::envc::var("EVOVIEW_WALL_SRC").ok().and_then(|v| { let (a, b) = v.split_once(',')?; Some((a.trim().parse().ok()?, b.trim().parse().ok()?)) });
    let near = |x: f32, z: f32| wall_src.map_or(false, |(px, pz)| (x - px).powi(2) + (z - pz).powi(2) < 9.0);
    let mut failed: std::collections::HashSet<String> = Default::default();
    // one string per wall source (Collision.wall_src)
    let mut names: std::collections::HashSet<std::sync::Arc<str>> = Default::default();
    let mut intern = move |s: String| -> std::sync::Arc<str> {
        match names.get(s.as_str()) {
            Some(a) => a.clone(),
            None => {
                let a: std::sync::Arc<str> = s.into();
                names.insert(a.clone());
                a
            }
        }
    };
    for (inst, surf, hidden) in colliders {
        let low = inst.path.to_lowercase();
        let Some((pos, idx)) = geo.get(&low).map(|g| g.of(blob)).filter(|(p, i)| !p.is_empty() && i.len() >= 3) else {
            if failed.insert(low) {
                println!("collision: collider mesh {} did not load", inst.path);
            }
            continue;
        };
        let si = match c.surfaces.iter().position(|s| s == surf) {
            Some(i) => i,
            None => {
                c.surfaces.push(surf.clone());
                c.surfaces.len() - 1
            }
        } as u16;
        let m = inst_matrix(inst);
        let base = c.verts.len() as u32;
        for p in pos.iter() {
            c.verts.push([
                m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
                m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
                m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
            ]);
        }
        let tri0 = c.tris.len();
        for t in idx.chunks_exact(3) {
            if t.iter().all(|&i| (i as usize) < pos.len()) {
                c.tris.push([base + t[0], base + t[1], base + t[2]]);
                c.tri_surf.push(si);
            }
        }
        tri_src.push((tri0, c.tris.len(), if *hidden { format!("{} [physics only]", inst.path) } else { inst.path.to_string() }));
    }
    // EVOVIEW_TRI_SRC="x,z": every collider triangle over that point (XZ),
    // its height there and the mesh it came from
    if let Some((px, pz)) = crate::envc::var("EVOVIEW_TRI_SRC").ok().and_then(|v| { let (a, b) = v.split_once(',')?; Some((a.trim().parse::<f32>().ok()?, b.trim().parse::<f32>().ok()?)) }) {
        for (ti, t) in c.tris.iter().enumerate() {
            let [a, b, d] = t.map(|i| c.verts[i as usize]);
            let den = (b[2] - d[2]) * (a[0] - d[0]) + (d[0] - b[0]) * (a[2] - d[2]);
            if den.abs() < 1e-9 {
                continue;
            }
            let l1 = ((b[2] - d[2]) * (px - d[0]) + (d[0] - b[0]) * (pz - d[2])) / den;
            let l2 = ((d[2] - a[2]) * (px - d[0]) + (a[0] - d[0]) * (pz - d[2])) / den;
            if l1 < 0.0 || l2 < 0.0 || l1 + l2 > 1.0 {
                continue;
            }
            let y = l1 * a[1] + l2 * b[1] + (1.0 - l1 - l2) * d[1];
            let src = tri_src.iter().find(|r| ti >= r.0 && ti < r.1).map_or("?", |r| r.2.as_str());
            println!("TRISRC ({px}, {pz}) y {y:.3} surf {:?} {src}", c.surfaces.get(c.tri_surf[ti] as usize));
        }
    }
    // walls 1: the near-vertical triangles of the static colliders, as their
    // longest XZ edge with the triangle's height range
    // (the triangles come collider by collider: the one at hand, and its name
    // with the surface of the last wall - half a million walls)
    let mut at = 0usize;
    let mut last: Option<(usize, u16, std::sync::Arc<str>)> = None;
    for (ti, t) in c.tris.iter().enumerate() {
        let p = t.map(|i| c.verts[i as usize]);
        let e1 = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
        let e2 = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
        let n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if l < 1e-9 || n[1].abs() / l > 0.35 {
            continue;
        }
        let mut best = (0.0f32, 0usize, 1usize);
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let d = (p[a][0] - p[b][0]).powi(2) + (p[a][2] - p[b][2]).powi(2);
            if d > best.0 {
                best = (d, a, b);
            }
        }
        if best.0 < 0.01 {
            continue;
        }
        let ylo = p[0][1].min(p[1][1]).min(p[2][1]);
        let yhi = p[0][1].max(p[1][1]).max(p[2][1]);
        if yhi - ylo < 0.25 {
            continue;
        }
        // a sliver along a slope (a kerb's edge strip on a hill: 7 m long,
        // its y range 0.58 m from the slope alone) is no wall: the face's
        // own height is twice its area over its length in XZ (Imola's
        // 18KERB002 stopped the AC1 lap dead at 84 km/h every lap)
        if l / best.0.sqrt() < 0.25 {
            continue;
        }
        while tri_src.get(at).map_or(false, |r| ti >= r.1) {
            at += 1;
        }
        let surf = c.tri_surf[ti];
        let src = match last.as_ref().filter(|l| l.0 == at && l.1 == surf) {
            Some(l) => l.2.clone(),
            None => {
                let s = intern(format!("collider {} ({})", tri_src.get(at).map_or("?", |r| r.2.as_str()),
                    c.surfaces.get(surf as usize).map_or("?", |s| s.as_str())));
                last = Some((at, surf, s.clone()));
                s
            }
        };
        if yhi - ylo <= 2.0 {
            c.walls.push([p[best.1][0], p[best.1][2], p[best.2][0], p[best.2][2], ylo, yhi]);
            c.wall_src.push(src);
            c.wall_surf.push(c.tri_surf[ti]);
        } else {
            // A tall triangle may lean up to ~20 deg: one segment along its
            // longest edge for its whole height put the wall far from where
            // the face is at car height (Imola's 60 m 06WALL014 crossed the
            // racing line at Tamburello). Slice it every metre instead:
            // each slice is the face's own line at that height.
            let mut h = ylo + 0.5;
            while h < yhi {
                let mut pts: Vec<[f32; 2]> = Vec::new();
                for (a, b) in [(0usize, 1usize), (1, 2), (2, 0)] {
                    let (ya, yb) = (p[a][1], p[b][1]);
                    if (ya - h) * (yb - h) <= 0.0 && (ya - yb).abs() > 1e-6 {
                        let t = (h - ya) / (yb - ya);
                        pts.push([p[a][0] + (p[b][0] - p[a][0]) * t, p[a][2] + (p[b][2] - p[a][2]) * t]);
                    }
                }
                if pts.len() >= 2 {
                    let (q0, q1) = (pts[0], pts[1]);
                    if (q0[0] - q1[0]).powi(2) + (q0[1] - q1[1]).powi(2) > 1e-4 {
                        c.walls.push([q0[0], q0[1], q1[0], q1[1], (h - 0.5).max(ylo), (h + 0.5).min(yhi)]);
                        c.wall_src.push(src.clone());
                        c.wall_surf.push(c.tri_surf[ti]);
                    }
                }
                h += 1.0;
            }
        }
        if near(p[best.1][0], p[best.1][2]) {
            let src = tri_src.iter().find(|r| ti >= r.0 && ti < r.1).map_or("?", |r| r.2.as_str());
            println!("WALLSRC collider {src} surf {:?} y {ylo:.2}..{yhi:.2}", c.surfaces.get(c.tri_surf[ti] as usize));
        }
    }
    // walls 2: instanced solids (barriers, tyre walls, poles): the outline
    // of each instance's bounding box
    let mut boxes: HashMap<String, Option<([f32; 3], [f32; 3])>> = HashMap::new();
    let n_static_walls = c.walls.len();
    for (inst, hidden) in wall_insts {
        let bb = boxes.entry(inst.path.to_lowercase()).or_insert_with(|| {
            let (vs, _) = geo.get(&inst.path.to_lowercase())?.of(blob);
            // the footprint is what a car can hit: the vertices in the bottom
            // 1.2 m (a tree's trunk, not its 10 m crown - the crown's box
            // reached over Imola's track edge); the height stays the full one
            let y0 = vs.iter().map(|v| v[1]).fold(f32::MAX, f32::min);
            // ⚠ a tree's lowest leaves and a person's arms reach into the
            // bottom 1.2 m too: Imola's beech_7 measured 4.8 x 5.9 m there
            // (12 m scaled) against a 0.4 m trunk, and the M4 hit that box
            // at 215 km/h beside Tamburello with nothing in the way
            // (EVOVIEW_COLLIDE_LOG). Plants and people: the bottom 0.3 m
            // (the trunk, the feet). EVOVIEW_TRUNK_WALLS=0: the old box.
            let lpath = inst.path.to_lowercase();
            let band = if (lpath.contains("/vegetation/") || lpath.contains("/characters/"))
                && crate::envc::var("EVOVIEW_TRUNK_WALLS").as_deref() != Ok("0") { 0.3 } else { 1.2 };
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for v in vs.iter() {
                hi[1] = hi[1].max(v[1]);
                lo[1] = lo[1].min(v[1]);
                if v[1] <= y0 + band {
                    for i in [0, 2] {
                        lo[i] = lo[i].min(v[i]);
                        hi[i] = hi[i].max(v[i]);
                    }
                }
            }
            if crate::envc::var_os("EVOVIEW_WALL_BOX_LOG").is_some() {
                let (mut l3, mut h3) = ([f32::MAX; 2], [f32::MIN; 2]);
                for v in vs.iter().filter(|v| v[1] <= y0 + 0.3) {
                    l3 = [l3[0].min(v[0]), l3[1].min(v[2])];
                    h3 = [h3[0].max(v[0]), h3[1].max(v[2])];
                }
                println!("WALLBOX {} footprint {:.2} x {:.2} (bottom 0.3 m: {:.2} x {:.2}) height {:.2} verts {}", inst.path,
                         hi[0] - lo[0], hi[2] - lo[2], h3[0] - l3[0], h3[1] - l3[1], hi[1] - lo[1], vs.len());
            }
            // flat things (signs lying down, decals) are not walls
            (lo[0] < hi[0] && hi[1] - lo[1] > 0.2).then_some((lo, hi))
        });
        let Some((lo, hi)) = *bb else { continue };
        let m = inst_matrix(inst);
        let tf = |x: f32, y: f32, z: f32| [m[0] * x + m[4] * y + m[8] * z + m[12],
                                           m[1] * x + m[5] * y + m[9] * z + m[13],
                                           m[2] * x + m[6] * y + m[10] * z + m[14]];
        let cs = [tf(lo[0], lo[1], lo[2]), tf(hi[0], lo[1], lo[2]), tf(hi[0], lo[1], hi[2]), tf(lo[0], lo[1], hi[2])];
        let top = tf(0.5 * (lo[0] + hi[0]), hi[1], 0.5 * (lo[2] + hi[2]))[1];
        let ylo = cs.iter().map(|p| p[1]).fold(f32::MAX, f32::min);
        let src = intern(format!("instance {}{}", inst.path, if *hidden { " [physics only]" } else { "" }));
        for k in 0..4 {
            let (a, b) = (cs[k], cs[(k + 1) % 4]);
            c.walls.push([a[0], a[2], b[0], b[2], ylo, top.max(ylo + 0.3)]);
            c.wall_src.push(src.clone());
            c.wall_surf.push(u16::MAX);
            if near(a[0], a[2]) {
                println!("WALLSRC instance {} y {ylo:.2}..{top:.2}", inst.path);
            }
        }
    }
    // (grown by pushes: up to twice their length, kept for the session by
    // the ground that shares them)
    c.verts.shrink_to_fit();
    c.tris.shrink_to_fit();
    c.tri_surf.shrink_to_fit();
    c.walls.shrink_to_fit();
    c.wall_src.shrink_to_fit();
    c.wall_surf.shrink_to_fit();
    println!("collision: {} triangle(s), {} surface(s) from {} collider(s); {} wall segment(s) ({} from {} solid instance(s)), {:.2}s",
             c.tris.len(), c.surfaces.len(), colliders.len(), c.walls.len(),
             c.walls.len() - n_static_walls, wall_insts.len(), t0.elapsed().as_secs_f32());
    Some(c)
}

/// A scene node's transform as a matrix (inst_matrix's convention).
pub fn trs(pos: [f32; 3], euler: [f32; 3], scale: [f32; 3]) -> glam::Mat4 {
    glam::Mat4::from_cols_array(&inst_matrix(&SceneInst { path: "".into(), pos, euler, scale, set: [0; 2] }))
}

/// `m` back as (pos, euler, scale) for inst_matrix: column lengths are the
/// scale, the rest the rotation (scene_rot, euler_rot transposed).
fn untrs(m: glam::Mat4) -> ([f32; 3], [f32; 3], [f32; 3]) {
    let mut c = [m.x_axis.truncate(), m.y_axis.truncate(), m.z_axis.truncate()];
    let mut k = [c[0].length(), c[1].length(), c[2].length()];
    if c[0].cross(c[1]).dot(c[2]) < 0.0 {
        // mirrored: keep the flip in the scale
        k[0] = -k[0];
    }
    for j in 0..3 {
        if k[j].abs() > 1e-9 {
            c[j] /= k[j];
        }
    }
    // euler_rot's r[i][j] = c[i][j] (the matrix holds its transpose)
    let r = |i: usize, j: usize| c[i][j];
    let (x, y, z);
    let sy = (-r(0, 2)).clamp(-1.0, 1.0);
    if sy.abs() < 0.99999 {
        y = sy.asin();
        x = r(1, 2).atan2(r(2, 2));
        z = r(0, 1).atan2(r(0, 0));
    } else {
        y = sy.asin();
        x = (-r(2, 1)).atan2(r(1, 1));
        z = 0.0;
    }
    (m.w_axis.truncate().into(), [x.to_degrees(), y.to_degrees(), z.to_degrees()], k)
}

/// `inst` placed by its node / container (`node`), when that is not identity.
fn place(mut inst: SceneInst, node: glam::Mat4) -> SceneInst {
    if node.abs_diff_eq(glam::Mat4::IDENTITY, 1e-6) {
        return inst;
    }
    let (p, e, s) = untrs(node * trs(inst.pos, inst.euler, inst.scale));
    inst.pos = p;
    inst.euler = e;
    inst.scale = s;
    inst
}

fn inst_matrix(inst: &SceneInst) -> [f32; 16] {
    let r = scene_rot(inst.euler);
    let s = inst.scale;
    [
        r[0][0] * s[0], r[1][0] * s[0], r[2][0] * s[0], 0.0,
        r[0][1] * s[1], r[1][1] * s[1], r[2][1] * s[1], 0.0,
        r[0][2] * s[2], r[1][2] * s[2], r[2][2] * s[2], 0.0,
        inst.pos[0], inst.pos[1], inst.pos[2], 1.0,
    ]
}

/// The middle of a mesh file's box.
pub(crate) fn mesh_centre(d: &[u8]) -> Option<glam::Vec3> {
    let l = read_mesh(d)?;
    let ps: &[f32] = bytemuck::cast_slice(&l.positions);
    let (lo, hi) = ps.chunks_exact(3).map(glam::Vec3::from_slice).fold((glam::Vec3::MAX, glam::Vec3::MIN), |(a, b), v| (a.min(v), b.max(v)));
    (lo.x <= hi.x).then(|| (lo + hi) * 0.5)
}

fn mesh_span(pos: &[u8]) -> f32 {
    let n = pos.len() / 12;
    if n < 2 {
        return 0.0;
    }
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    let step = (n / 48).max(1);
    for i in (0..n).step_by(step) {
        let p = f3_at(pos, i);
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let dx = hi[0] - lo[0];
    let dy = hi[1] - lo[1];
    let dz = hi[2] - lo[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn material_is_helper(reference: &str) -> bool {
    let full = reference.replace('\\', "/").to_lowercase();
    let b = full
        .rsplit('/')
        .next()
        .unwrap_or(full.as_str())
        .trim_end_matches(".material");
    full.contains("editor/default")
        || b == "default"
        || b.starts_with("physics")
        || b.contains("physics")
        || b.starts_with("dummy")
        || b.contains("invis")
        || b.starts_with("transparent")
        || b.contains("collision")
}

fn lod_is_helper(lod: &Lod) -> bool {
    !lod.batches.is_empty() && lod.batches.iter().all(|b| material_is_helper(&b.material))
}

fn skip_track_mesh(name: &str, key: &str) -> bool {
    let n = name.to_lowercase();
    n.starts_with("physics")
        || n.starts_with("dummy")
        || n.starts_with("lowres")
        || n.starts_with("shadow")
        || n.starts_with("transparent")
        || n.starts_with("collision")
        || n.starts_with("wall_non_csp")
        || n.starts_with("null")
        || n.contains("collider")
        || n.contains("collision")
        || n.contains("shadow_cache")
        || n.contains("null_wall")
        || n.contains("_collision")
        || key.contains("irradiance")
        || key.contains("/physics")
}

fn parse_vec3(d: &[u8], s: usize, e: usize) -> [f32; 3] {
    let mut v = [0.0f32; 3];
    fields(d, s, e, |f, val| {
        let x = val.f32();
        match f {
            1 => v[0] = x,
            2 => v[1] = x,
            3 => v[2] = x,
            _ => {}
        }
    });
    v
}

pub(crate) fn parse_transform(d: &[u8], s: usize, e: usize) -> ([f32; 3], [f32; 3], [f32; 3]) {
    let mut pos = [0.0f32; 3];
    let mut rot = [0.0f32; 3];
    let mut scl = [0.0f32; 3];
    fields(d, s, e, |f, v| {
        let Some((a, b)) = v.range() else { return };
        match f {
            1 => pos = parse_vec3(d, a, b),
            2 => rot = parse_vec3(d, a, b),
            3 => scl = parse_vec3(d, a, b),
            _ => {}
        }
    });
    if scl[0] == 0.0 && scl[1] == 0.0 && scl[2] == 0.0 {
        scl = [1.0, 1.0, 1.0];
    }
    (pos, rot, scl)
}

fn xform_is_identity(pos: [f32; 3], euler: [f32; 3], scale: [f32; 3]) -> bool {
    pos.iter().all(|c| c.abs() < 0.001)
        && euler.iter().all(|c| c.abs() < 0.05)
        && scale.iter().all(|c| (c - 1.0).abs() < 0.001)
}

fn skip_logic_scene(path: &str) -> bool {
    let l = path.to_lowercase();
    l.contains("spawnpoint")
        || l.contains("timeline")
        || l.contains("camera_sequence")
        || l.contains("common_car_cam")
        || l.contains("tv1_camera")
        || l.contains("tv2_camera")
        || l.contains("tv_camera")
        || l.contains("/fmod_")
        || l.contains("\\fmod_")
        || l.contains("physics_20")
        || l.contains("drs_zone")
        // Driving Academy events (academy_event_NN, common atob_ / ta_ start
        // and end gates): the game loads them only for that event - left in,
        // their inflatable arch stands on Imola's racing line, collider and all.
        // EVOVIEW_ACADEMY=1 shows them.
        || ((l.contains("academy_event") || l.contains("academy_events")) && crate::envc::var_os("EVOVIEW_ACADEMY").is_none())
}

fn scene_basename(path: &str) -> String {
    path.replace('\\', "/")
        .rsplit('/')
        .next()
        .unwrap_or(path)
        .trim_end_matches(".scene")
        .to_lowercase()
}

/// Adenau / boulevard / industrial / open parks — the Eifel world around
/// the Ring. Official Free Roam points at a missing `eifel` folder; these
/// containers are what actually shipped.
fn is_world_container(path: &str) -> bool {
    let n = scene_basename(path);
    n.contains("boulevard")
        || n.contains("adenau")
        || n.contains("industrial")
        || n.contains("bistrot")
        || n.contains("people_")
        || n.contains("npc_")
        || n.contains("temp_people")
        || n.contains("spawns_ow")
        || n.contains("park_entrance_open")
        || n.contains("park_nordschleife_open")
        || n.contains("park_new_exit_open")
        || n.contains("cruise")
        || n.contains("tourist")
}

fn layout_key(path: &str) -> Option<String> {
    scene_basename(path)
        .strip_prefix("layout_")
        .map(|s| s.to_string())
        .filter(|s| !s.is_empty())
}

/// The layout the last track load chose (pick_race_layout), so the racing
/// line and spawn follow the scenery that was loaded (trackdrive.rs).
static LOADED_LAYOUT: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);

/// Online (mp.rs): the containers the server's session runs, which then ARE
/// the layout's set (lowercase '/' paths) instead of track_containers.table.
pub static SESSION_CONTAINERS: std::sync::RwLock<Vec<String>> = std::sync::RwLock::new(Vec::new());

pub fn loaded_layout() -> Option<String> {
    LOADED_LAYOUT.lock().ok().and_then(|g| g.clone())
}

fn pick_race_layout(containers: &[(String, bool)]) -> Option<String> {
    let lay = pick_race_layout_inner(containers);
    if lay.is_some() {
        if let Ok(mut g) = LOADED_LAYOUT.lock() {
            *g = lay.clone();
        }
    }
    lay
}

fn pick_race_layout_inner(containers: &[(String, bool)]) -> Option<String> {
    let mut keys: Vec<String> = containers
        .iter()
        .filter_map(|(p, _)| layout_key(p))
        .collect();
    keys.sort();
    keys.dedup();
    // --layout <id> / EVOVIEW_LAYOUT=<id> (the ACECM Drive tab sends the
    // racing-line id, layout_<id>.ideal_line): that layout's containers
    if let Ok(want) = crate::envc::var("EVOVIEW_LAYOUT") {
        let want = want.to_lowercase();
        if keys.iter().any(|k| *k == want) {
            return Some(want);
        }
        if !keys.is_empty() {
            println!("layout {want:?} not in this scene ({}); the default instead", keys.join(", "));
        }
    }
    for pref in ["nordschleife", "24h", "gp_strecke", "gp", "sprint"] {
        if keys.iter().any(|k| k == pref) {
            return Some(pref.to_string());
        }
    }
    keys.into_iter().next()
}

/// The game's per-layout container set: system/track_containers.table, f2
/// -> f3 -> f8 {1 mode name, 10 track name, 11 container path (repeated),
/// 14 layout name ("Nordschleife", "Gp Strecke"), 15 = 1 the layout's base
/// "No Game Mode" set} - plus the set of the mode one drives: a race's with
/// opponents (`RACE`), else the Hotlap mode's. The base set says which variant containers the
/// layout switches on: the Nordschleife wants t13_on, nords_connected_off
/// and the closed parks; the GP-Strecke mercedes_arena_on and so on.
/// Lowercase '/' paths; empty when the table does not know the layout.
fn layout_table_containers(vfs: &mut Vfs, layout: &str) -> Vec<String> {
    let d = vfs.read("system/track_containers.table");
    let mut root = vfs.root().to_string();
    // a loose mod track's folder has no root: every track's "gp" matched (174
    // containers of other tracks, not one of its own). Its id is its root
    // scene's name (ks_brands_bobr/ks_brands_bobr.scene).
    if root.is_empty() {
        let id = vfs.own_keys("scene").into_iter().find(|k| !k.contains('/'))
            .map(|k| k.trim_end_matches(".scene").to_lowercase());
        match id {
            Some(id) => root = format!("content/tracks/{id}/"),
            None => return Vec::new(),
        }
    }
    layout_containers(&d, &root, layout, RACE.load(std::sync::atomic::Ordering::Relaxed))
}

/// There are opponents: the track as in a race. (The Nordschleife's start line
/// and the grid boxes of Donington Park, Road Atlanta, Sebring and Watkins Glen
/// are in the race's set alone, the hot lap's own line at COTA, Laguna Seca and
/// Mount Panorama is not.) EVOVIEW_RACE_SET=1: for a lone car too.
pub static RACE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn layout_containers(d: &[u8], root: &str, layout: &str, race: bool) -> Vec<String> {
    let squash = |s: &str| s.chars().filter(|c| c.is_ascii_alphanumeric()).collect::<String>().to_lowercase();
    let want = squash(layout);
    let mut out: Vec<String> = Vec::new();
    // the Hotlap mode's set, the Hotstint mode's and the race's
    let mut laps: [Vec<String>; 3] = Default::default();
    let ours = |name: &str, paths: &[String]| squash(name) == want && paths.iter().any(|p| p.starts_with(root));
    fields(d, 0, d.len(), |f, v| {
        let (2, Val::Bytes(a, b)) = (f, v) else { return };
        fields(d, a, b, |f, v| {
            let (3, Val::Bytes(a, b)) = (f, v) else { return };
            fields(d, a, b, |f, v| {
                let (8, Val::Bytes(a, b)) = (f, v) else { return };
                let (mut name, mut base, mut paths) = (String::new(), false, Vec::new());
                let mut mode = String::new();
                fields(d, a, b, |f, v| match (f, v) {
                    (1, Val::Bytes(a, b)) => mode = text(d, (a, b)).to_lowercase(),
                    (11, Val::Bytes(a, b)) => paths.push(text(d, (a, b)).replace('\\', "/").to_lowercase()),
                    (14, Val::Bytes(a, b)) => name = text(d, (a, b)),
                    (15, Val::Varint(n)) => base = n != 0,
                    _ => {}
                });
                // plus the hotlap mode's set (what a lone car drives): its
                // gates and parks closed, the hotlap spawn. (⚠ Not the hot
                // stint's but where there is no other: the game's practice on
                // the Nordschleife has the race's scenery, as Hotlap does)
                let kind = if mode.contains("hotlap") { Some(0) } else if mode.contains("hotstint") { Some(1) } else if mode.ends_with(" race") { Some(2) } else { None };
                if let Some(k) = kind.filter(|_| ours(&name, &paths) && !base) {
                    laps[k].extend(paths);
                    return;
                }
                if crate::envc::var_os("EVOVIEW_CONTAINER_LOG").is_some() && paths.iter().any(|p| p.starts_with(root)) {
                    println!("track_containers.table: layout {name:?} mode {mode:?} base {base}: {} path(s)", paths.len());
                }
                if base && ours(&name, &paths) {
                    out.extend(paths);
                }
            });
        });
    });
    let [lap, stint, race_set] = laps;
    out.extend(if race && !race_set.is_empty() { race_set } else if lap.is_empty() { stint } else { lap });
    out.sort();
    out.dedup();
    out
}

/// A variant container (x_on / x_off, x_open / x_closed) whose sibling the
/// layout's table set picks instead.
fn variant_switched_off(path: &str, set: &[String]) -> bool {
    let p = path.to_lowercase().replace('\\', "/");
    if set.iter().any(|s| *s == p) {
        return false;
    }
    let Some(stem) = p.strip_suffix(".scene") else { return false };
    for (a, b) in [("_on", "_off"), ("_off", "_on"), ("_open", "_closed"), ("_closed", "_open")] {
        if let Some(head) = stem.strip_suffix(a) {
            if set.iter().any(|s| *s == format!("{head}{b}.scene")) {
                return true;
            }
        }
    }
    false
}

fn container_for_layout(path: &str, layout: Option<&str>) -> bool {
    let Some(key) = layout else {
        return false;
    };
    // a layout's own container (layout_<id>) only for that id: a converted
    // ks_nordschleife's "endurance" loaded layout_endurance_cup too, whose
    // VLN wall (21.kn5 02WALL017) closes the 24h chicane
    if let Some(k) = layout_key(path) {
        return k == key;
    }
    let n = scene_basename(path);
    if n.contains(key) {
        return true;
    }
    if key == "nordschleife" {
        if n.contains("nords_connected") || n.contains("tourist") {
            return false;
        }
        return n.contains("nords")
            || n.contains("bridges_nords")
            || n.contains("grail_park");
    }
    false
}

struct SceneGraph {
    /// each container's placement (parallel to `containers`)
    container_xf: Vec<glam::Mat4>,
    /// static meshes with a surface_id (drawn or physics_only): what a car
    /// drives on (trackdrive.rs)
    /// (.., surface_id, physics_only: not drawn)
    colliders: Vec<(SceneInst, String, bool)>,
    /// instanced meshes with a surface_id or a collider (barriers, tyre
    /// walls, poles): become wall outlines (trackdrive.rs)
    wall_insts: Vec<(SceneInst, bool)>,
    statics: Vec<SceneInst>,
    instances: Vec<SceneInst>,
    /// (scene_path, loaded_on_demand)
    containers: Vec<(String, bool)>,
    terrains: Vec<String>,
    physics_skip: usize,
    /// (mesh, clip) of the flag marshals; the meshes of the pit exit lights
    idle: Vec<(String, String)>,
    pit_exit: Vec<String>,
}

/// SceneData.scene_actors (field 2) → SceneActorData.actor (50) →
/// StaticMeshData (100) / InstancedStaticMeshData (105) / Container (121) /
/// TerrainActorDataNew (134). physics_only actors are not drawn.
/// `parent`: where the container that loaded this scene put it - every
/// node in a container is local to it (TV2 cameras, academy cones), and an
/// instance set is local to its own node (Imola's +101 m vegetation and
/// prop groups sat 101 m underground, a Ferris wheel at the origin).
fn parse_scene_graph(d: &[u8], parent: glam::Mat4) -> SceneGraph {
    let mut g = SceneGraph {
        container_xf: Vec::new(),
        colliders: Vec::new(),
        wall_insts: Vec::new(),
        statics: Vec::new(),
        instances: Vec::new(),
        containers: Vec::new(),
        terrains: Vec::new(),
        physics_skip: 0,
        idle: Vec::new(),
        pit_exit: Vec::new(),
    };
    fields(d, 0, d.len(), |f, v| {
        if f != 2 {
            return;
        }
        let Some((s, e)) = v.range() else { return };
        let mut enabled = true;
        let mut xf = ([0.0f32; 3], [0.0f32; 3], [1.0f32; 3]);
        let mut actor: Option<(usize, usize)> = None;
        fields(d, s, e, |sf, sv| match (sf, sv) {
            (2, Val::Varint(n)) => enabled = n != 0,
            (4, Val::Bytes(a, b)) => xf = parse_transform(d, a, b),
            (50, Val::Bytes(a, b)) => actor = Some((a, b)),
            _ => {}
        });
        if !enabled {
            return;
        }
        let Some((as_, ae)) = actor else { return };
        // A node turns by the same rotation as an instance (scene_rot). It
        // was negated while instances were mirrored (see scene_rot): on the
        // Nordschleife a node yawed -2.9 deg carries 4969 card trees, 240k
        // grass tufts and 445 props over kilometres, and the wrong sense
        // swung them onto other terrain - a forest floating up to 89 m in
        // the sky (EVOVIEW_TREE_CHECK). EVOVIEW_NODE_ROT=neg / none for
        // comparisons.
        let node = parent * trs(xf.0, match crate::envc::var("EVOVIEW_NODE_ROT").as_deref() {
            Ok("neg") => [-xf.1[0], -xf.1[1], -xf.1[2]],
            Ok("none") => [0.0; 3],
            _ => xf.1,
        }, xf.2);
        let at = |pos: [f32; 3], euler: [f32; 3], scale: [f32; 3]| -> ([f32; 3], [f32; 3], [f32; 3]) {
            if parent.abs_diff_eq(glam::Mat4::IDENTITY, 1e-6) {
                (pos, euler, scale)
            } else {
                untrs(parent * trs(pos, euler, scale))
            }
        };
        // A node's own static mesh (and its collider) turns with the node.
        // Checked on Imola: the trackside big screens face the track and the
        // pit-out board the pit lane (side-on when mirrored).
        // EVOVIEW_STATIC_ROT=neg for comparisons.
        let xf = if crate::envc::var("EVOVIEW_STATIC_ROT").as_deref() == Ok("neg") {
            at(xf.0, [-xf.1[0], -xf.1[1], -xf.1[2]], xf.2)
        } else {
            at(xf.0, xf.1, xf.2)
        };
        if crate::envc::var_os("EVOVIEW_STATIC_ROT_LOG").is_some() && xf.1.iter().any(|a| a.abs() > 0.5) {
            fields(d, as_, ae, |kf, kv| if kf == 100 {
                if let Some((hs, he)) = kv.range() {
                    fields(d, hs, he, |mf, mv| if let (1, Val::Bytes(a, b)) = (mf, mv) {
                        println!("STATROT {:?} {:?} {}", xf.0.map(|v| v.round()), xf.1.map(|v| (v * 10.0).round() / 10.0), text(d, (a, b)));
                    });
                }
            });
        }
        fields(d, as_, ae, |kf, kv| {
            let Some((hs, he)) = kv.range() else { return };
            match kf {
                100 => {
                    let mut path = String::new();
                    let mut physics_only = false;
                    let mut surface = String::new();
                    fields(d, hs, he, |mf, mv| match (mf, mv) {
                        (1, Val::Bytes(a, b)) => path = text(d, (a, b)),
                        (2, Val::Bytes(a, b)) => surface = text(d, (a, b)),
                        (3, Val::Varint(n)) => physics_only = n != 0,
                        _ => {}
                    });
                    // every static mesh is ground; untagged ones (terrain tiles,
                    // verges) get the fallback surface "" (trackdrive.rs)
                    if path.to_lowercase().ends_with(".mesh") {
                        g.colliders.push((SceneInst {
                            path: path.replace('\\', "/").into(),
                            pos: xf.0,
                            euler: xf.1,
                            scale: xf.2,
                            set: [0; 2],
                        }, surface, physics_only));
                    }
                    if physics_only {
                        g.physics_skip += 1;
                        return;
                    }
                    if path.to_lowercase().ends_with(".mesh") {
                        g.statics.push(SceneInst {
                            path: path.replace('\\', "/").into(),
                            pos: xf.0,
                            euler: xf.1,
                            scale: xf.2,
                            set: [0; 2],
                        });
                    }
                }
                105 => {
                    let mut path = String::new();
                    let mut physics_only = false;
                    let mut solid = false;
                    let mut pos_b = None;
                    let mut rot_b = None;
                    let mut scl_b = None;
                    fields(d, hs, he, |mf, mv| match (mf, mv) {
                        (1, Val::Bytes(a, b)) => path = text(d, (a, b)),
                        // surface_id (f3) or a collider (f10): it is solid
                        (3, Val::Bytes(a, b)) => {
                            solid |= b > a;
                            if crate::envc::var_os("EVOVIEW_COLLIDER_DUMP").is_some() {
                                println!("SURFID {path} {:?}", String::from_utf8_lossy(&d[a..b]));
                            }
                        }
                        (10, Val::Bytes(a, b)) => {
                            solid = true;
                            if crate::envc::var_os("EVOVIEW_COLLIDER_DUMP").is_some() {
                                let mut o = String::new();
                                fields(d, a, b, |g, w| o += &match w { Val::Bytes(x, y) => format!(" {g}=[{}B {:?}]", y - x, String::from_utf8_lossy(&d[x..y.min(x + 60)])), v => format!(" {g}={}", v.f32()) });
                                println!("COLLIDER {path} {o}");
                            }
                        }
                        (4, Val::Varint(n)) => physics_only = n != 0,
                        (7, Val::Bytes(a, b)) => {
                            fields(d, a, b, |tf, tv| {
                                if let Some(r) = tv.range() {
                                    match tf {
                                        2 => pos_b = Some(r),
                                        3 => rot_b = Some(r),
                                        4 => scl_b = Some(r),
                                        _ => {}
                                    }
                                }
                            });
                        }
                        _ => {}
                    });
                    // ground cover is never a wall, whatever the scene says
                    // (converted tracks flag 120k grass tufts solid)
                    // nor are people: race_scenery_gp stands a crowd of
                    // solid-flagged spectators on the GP-Strecke just after
                    // T1, and the M4 stopped dead in it at 108 km/h.
                    // EVOVIEW_CHARACTER_WALLS=1: they are walls again.
                    let soft = { let l = path.to_lowercase().replace('\\', "/"); l.contains("/vegetation/low/") || l.contains("/grass/")
                        || (l.contains("/characters/") && crate::envc::var_os("EVOVIEW_CHARACTER_WALLS").is_none()) };
                    if solid && !soft && path.to_lowercase().ends_with(".mesh") {
                        if let Some((ps, pe)) = pos_b {
                            for i in 0..(pe - ps) / 12 {
                                let sc = scl_b.filter(|r| r.1 > r.0).map(|r| f3_at(&d[r.0..r.1], i)).unwrap_or([1.0; 3]);
                                g.wall_insts.push((place(SceneInst {
                                    path: path.replace('\\', "/").into(),
                                    pos: f3_at(&d[ps..pe], i),
                                    euler: rot_b.filter(|r| r.1 > r.0).map(|r| f3_at(&d[r.0..r.1], i)).unwrap_or([0.0; 3]),
                                    scale: if sc == [0.0; 3] { [1.0; 3] } else { sc },
                                    set: [0; 2],
                                }, node), physics_only));
                            }
                        }
                    }
                    if physics_only {
                        g.physics_skip += 1;
                        return;
                    }
                    let Some((ps, pe)) = pos_b else { return };
                    let n = (pe - ps) / 12;
                    if n == 0 || !path.to_lowercase().ends_with(".mesh") {
                        return;
                    }
                    let rot = rot_b.unwrap_or((0, 0));
                    let scl = scl_b.unwrap_or((0, 0));
                    if crate::envc::var_os("EVOVIEW_NODE_LOG").is_some() {
                        let (s, r, tr) = node.to_scale_rotation_translation();
                        let first = f3_at(&d[ps..pe], 0);
                        println!("NODESET {path} n={n} node t=({:.1},{:.1},{:.1}) s=({:.2},{:.2},{:.2}) r={:.3?} parent_t=({:.1},{:.1},{:.1}) first=({:.1},{:.1},{:.1})",
                                 tr.x, tr.y, tr.z, s.x, s.y, s.z, r, parent.w_axis.x, parent.w_axis.y, parent.w_axis.z, first[0], first[1], first[2]);
                    }
                    let path: std::sync::Arc<str> = path.replace('\\', "/").into();
                    let set = next_set();
                    for i in 0..n {
                        let mut inst = SceneInst {
                            path: path.clone(),
                            pos: f3_at(&d[ps..pe], i),
                            euler: if rot.1 > rot.0 {
                                f3_at(&d[rot.0..rot.1], i)
                            } else {
                                [0.0; 3]
                            },
                            scale: if scl.1 > scl.0 {
                                f3_at(&d[scl.0..scl.1], i)
                            } else {
                                [1.0; 3]
                            },
                            set: [set, i as u32],
                        };
                        if inst.scale[0] == 0.0 && inst.scale[1] == 0.0 && inst.scale[2] == 0.0 {
                            inst.scale = [1.0; 3];
                        }
                        if let Some(f) = crate::envc::once!("EVOVIEW_INST_LOG", Option<String>, |v| v) {
                            if path.contains(f.as_str()) {
                                let (_, r, tr) = node.to_scale_rotation_translation();
                                println!("INST {path} pos={:.2?} euler={:.2?} scale={:.2?} node_t=({:.1},{:.1},{:.1}) node_r={:.3?}",
                                         inst.pos, inst.euler, inst.scale, tr.x, tr.y, tr.z, r);
                            }
                        }
                        g.instances.push(place(inst, node));
                    }
                }
                // MarshalData: a post of the race control (signals.rs) - its
                // mesh, and the clip a marshal with a flag stands idle in
                137 => {
                    let (mut path, mut idle, mut pit) = (String::new(), String::new(), false);
                    fields(d, hs, he, |mf, mv| match (mf, mv) {
                        (5, Val::Bytes(a, b)) => path = text(d, (a, b)).replace('\\', "/"),
                        (10, Val::Bytes(a, b)) => fields(d, a, b, |f, v| if let (3, Val::Bytes(a, b)) = (f, v) {
                            fields(d, a, b, |f, v| if let (1, Val::Bytes(a, b)) = (f, v) {
                                fields(d, a, b, |f, v| if let (1, Val::Bytes(a, b)) = (f, v) { idle = text(d, (a, b)); });
                            });
                        }),
                        (12, _) => pit = true,
                        _ => {}
                    });
                    if path.to_lowercase().ends_with(".mesh") {
                        if !idle.is_empty() {
                            g.idle.push((path.to_lowercase(), idle));
                        }
                        if pit {
                            g.pit_exit.push(path.to_lowercase());
                        }
                        g.instances.push(SceneInst { path: path.into(), pos: xf.0, euler: xf.1, scale: xf.2, set: [next_set(), 0] });
                    }
                }
                121 => {
                    let mut path = String::new();
                    let mut on_demand = false;
                    fields(d, hs, he, |mf, mv| match (mf, mv) {
                        (1, Val::Bytes(a, b)) => path = text(d, (a, b)),
                        (3, Val::Varint(n)) => on_demand = n != 0,
                        _ => {}
                    });
                    if !path.is_empty() {
                        g.containers.push((path.replace('\\', "/"), on_demand));
                        g.container_xf.push(node);
                    }
                }
                134 => {
                    fields(d, hs, he, |mf, mv| {
                        if mf == 1 {
                            if let Some(r) = mv.range() {
                                g.terrains.push(text(d, r).replace('\\', "/"));
                            }
                        }
                    });
                }
                _ => {}
            }
        });
    });
    g
}

/// TerrainDataNew.render_settings (5) → world_uv_scale (5).
fn parse_world_uv_scale(d: &[u8]) -> f32 {
    let mut scale = 0.0f32;
    fields(d, 0, d.len(), |f, v| {
        if f != 5 {
            return;
        }
        let Some((s, e)) = v.range() else { return };
        fields(d, s, e, |sf, sv| {
            if sf == 5 {
                let x = sv.f32();
                if x > 0.0 {
                    scale = x;
                }
            }
        });
    });
    scale
}

/// A per-vertex float stream of `n` components, or a constant fill when the
/// mesh does not ship one (or ships the wrong length).
fn track_vertex_stream(raw: &[u8], verts: usize, n: usize, fill: f32) -> Vec<u8> {
    if raw.len() == verts * n * 4 {
        return raw.to_vec();
    }
    let mut out = Vec::with_capacity(verts * n * 4);
    for _ in 0..verts * n {
        out.extend_from_slice(&fill.to_le_bytes());
    }
    out
}

fn is_eifel_world_folder(s: &str) -> bool {
    let l = s.to_lowercase();
    l.contains("nurburgring") || l.contains("eifel")
}

/// Static-mesh track. Same GPU-shaped `Car` as the car loader, no skeleton.
pub fn load_track_opts(vfs: &mut Vfs, include_world: bool) -> Result<Loaded, String> {
    // (hashes and tiles want every byte here)
    if crate::envc::var_os("EVOVIEW_LOAD_HASH").is_none() && crate::stress::opts().is_none() {
        vfs.first_load();
    }
    vfs.src_prefix = "track:";
    // per-section load timings for --bench (track load, phase by phase)
    let mut laps = crate::perf::Laps::new();
    let mut lap = |name: &'static str| laps.lap(name);
    // (in chunks and whole decoded buffers, not one Vec: asset::Blob)
    let mut blob = crate::asset::Blob::default();
    let mut meshes: Vec<MeshEntry> = Vec::new();
    let mut textures: Vec<TextureEntry> = Vec::new();
    let mut materials: Vec<MaterialEntry> = Vec::new();
    let mut tex_index: HashMap<String, usize> = HashMap::new();

    let add = |blob: &mut crate::asset::Blob, data: &[u8]| -> [u64; 2] { blob.add(data) };
    // a decoded texture: its buffer moves into the blob
    let add_tex = |blob: &mut crate::asset::Blob, data: Vec<u8>| -> [u64; 2] { blob.add_loose(data) };

    let scene_too_heavy = |key: &str, sz: u64| -> bool {
        let low = key.to_lowercase();
        // The root .scene is a catalog (Nürburg 54 MB). Never skip it —
        // that used to dump every mesh by file size and show the Eifel
        // freeroam village instead of the circuit.
        if !low.contains("/containers/") && !low.contains("/content/") {
            return false;
        }
        if low.contains("_base.scene") {
            return false;
        }
        let veg = low.contains("grass")
            || low.contains("flower")
            || low.contains("clover")
            || low.contains("vegetation")
            || low.contains("ground_grass")
            || low.contains("wild_");
        // The big ground-vegetation scenes (Imola ground_vegetation 40 MB,
        // Brands ground_grass 21 MB, the Ring's grass_3 / flowers_2) are
        // the carpet's own tufts, 1.1 M on Imola, whose trackside grass has
        // none without them. They were skipped until the carpet got its own
        // depth pass (track.rs CarpetPipes): +7.8 ms GPU at 3440x1440
        // turning on the spot on Imola's grass. EVOVIEW_LOAD_VEG=0 skips
        // them again.
        (veg && sz > 16_000_000 && crate::envc::var("EVOVIEW_LOAD_VEG").map_or(false, |v| v == "0"))
            || ((low.contains("/misc_") || low.contains("do_not_use")) && sz > 4_000_000)
    };

    // the light, lamps, decals and sky of its scenes: beside the meshes,
    // which take longer
    let env_job = {
        let mut vfs = vfs.again();
        std::thread::Builder::new().name("track env".into())
            .spawn(move || crate::perf::time("environment (thread)", || crate::track::load_env(&mut vfs)))
            .map_err(|e| e.to_string())?
    };
    let mesh_count = vfs.own_keys("mesh").len();
    let huge_track = mesh_count >= 1200;
    // ⚠ This cap DROPS geometry, keeping only the largest meshes by file
    // size - so a city track kept its roads and terrain and lost thousands of
    // individual buildings. Shutoko declares 4429 static meshes and stopped at
    // exactly 2203, which is what "the viewer is missing things that are in
    // the real map" turned out to be.
    //
    // It exists to stop a pathological folder eating all memory, so it stays -
    // just high enough to fit a real city. Shutoko renders 13M triangles at
    // ~105 fps, so there is headroom.
    let max_meshes: usize = if huge_track { 16000 } else { 4000 };

    // Root .scene plus ContainerActorData.scene_path. Spawn / timeline /
    // camera sequences are logic; layout + ground_grass are real content.
    lap("track: setup");
    let all_scenes = vfs.own_keys("scene");
    let mut queue: Vec<(String, glam::Mat4)> = all_scenes
        .iter()
        // a loose mod folder's keys have no root ("containers/x.scene"):
        // without this every layout's containers (and walls) loaded
        .filter(|k| !k.contains("/containers/") && !k.starts_with("containers/"))
        .map(|k| (k.clone(), glam::Mat4::IDENTITY))
        .collect();
    if queue.is_empty() {
        queue = all_scenes
            .iter()
            .filter(|k| !skip_logic_scene(k))
            .map(|k| (k.clone(), glam::Mat4::IDENTITY))
            .collect();
    }
    let mut visited: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut statics: Vec<SceneInst> = Vec::new();
    let mut colliders: Vec<(SceneInst, String, bool)> = Vec::new();
    let mut wall_insts: Vec<(SceneInst, bool)> = Vec::new();
    // (mesh index, its bones, clip path) of every animated instanced level
    let mut anim_meshes: Vec<(usize, Vec<Bone>, String)> = Vec::new();
    let mut insts: Vec<SceneInst> = Vec::new();
    let mut terrain_paths: Vec<String> = Vec::new();
    let mut physics_skip = 0usize;
    let mut idle: HashMap<String, String> = HashMap::new();
    let mut pit_exit: std::collections::HashSet<String> = Default::default();
    let mut chosen_layout: Option<String> = None;
    let mut layout_set: Vec<String> = Vec::new();
    let mut scene_defs: Option<(String, Vec<crate::track::SurfaceDef>)> = None;
    let mut terrain_surfs: Vec<(String, crate::track::SurfaceDef)> = Vec::new();
    while let Some((s, place_xf)) = queue.pop() {
        let key = vfs.find(&s, None).unwrap_or(s.clone());
        let low = key.to_lowercase();
        if !visited.insert(low.clone()) {
            continue;
        }
        // the layout's physics set (the Nordschleife's tagged tarmac lives in
        // physics_2024) loads; other physics_20xx stay out
        let layout_physics = low.contains("physics_20") && layout_set.iter().any(|p| *p == low);
        if skip_logic_scene(&low) && !layout_physics {
            continue;
        }
        let sz = vfs.size_of(&key);
        if scene_too_heavy(&key, sz) {
            println!("skip heavy scene {key} ({:.1} MB)", sz as f64 / 1e6);
            continue;
        }
        let bytes = vfs.read(&key);
        if bytes.is_empty() {
            continue;
        }
        let g = parse_scene_graph(&bytes, place_xf);
        physics_skip += g.physics_skip;
        // the first loaded scene with a surface-definition actor: where the
        // track's own root scenes carry none (the Nurburgring, Eifel), the
        // game's expanded physics scene still finds the container's
        if scene_defs.is_none() {
            if let Some(d) = crate::track::scene_surface_defs(&bytes) {
                scene_defs = Some((key.clone(), d));
            }
        }
        if chosen_layout.is_none() {
            chosen_layout = pick_race_layout(&g.containers);
            if let Some(ref lay) = chosen_layout {
                // EVOVIEW_LAYOUT_TABLE=0: the name heuristics alone, as before
                let session = SESSION_CONTAINERS.read().unwrap().clone();
                if !session.is_empty() {
                    layout_set = session.iter().map(|c| c.replace('\\', "/").to_lowercase()).collect();
                    println!("layout {lay}: {} container(s) from the server's session", layout_set.len());
                } else if crate::envc::var("EVOVIEW_LAYOUT_TABLE").map_or(true, |v| v != "0") {
                    layout_set = layout_table_containers(vfs, lay);
                    if !layout_set.is_empty() {
                        println!("layout {lay}: {} container(s) from system/track_containers.table", layout_set.len());
                    }
                }
                println!(
                    "layout: {lay}{}",
                    if include_world { " + eifel world" } else { "" }
                );
            } else if include_world {
                println!("layout: eifel world (shipped freeroam kit)");
            }
        }
        if !g.statics.is_empty() || !g.instances.is_empty() || !g.containers.is_empty() {
            println!(
                "scene {}: {} static, {} inst, {} physics_only, {} container(s)",
                key,
                g.statics.len(),
                g.instances.len(),
                g.physics_skip,
                g.containers.len()
            );
        }
        statics.extend(g.statics);
        colliders.extend(g.colliders);
        wall_insts.extend(g.wall_insts);
        insts.extend(g.instances);
        idle.extend(g.idle);
        pit_exit.extend(g.pit_exit);
        terrain_paths.extend(g.terrains);
        for ((c, on_demand), cxf) in g.containers.into_iter().zip(g.container_xf) {
            if crate::envc::var_os("EVOVIEW_CONTAINER_LOG").is_some() {
                println!("container {c} on_demand={on_demand} in_set={}", layout_set.iter().any(|p| *p == c.to_lowercase()));
            }
            // the layout's own set (track_containers.table) first: its
            // variants win over the world's open parks and the name rules
            let in_set = layout_set.iter().any(|p| *p == c.to_lowercase());
            if skip_logic_scene(&c) && !(in_set && c.to_lowercase().contains("physics_20")) {
                continue;
            }
            // (not the tourist drives' own where the layout has a table: its
            // trucks stood in the Nordschleife's race scenery, and the wall of
            // nords_exit_touristenfahrten across the race line)
            let world_bit = include_world && is_world_container(&c) && (layout_set.is_empty() || !scene_basename(&c).contains("tourist"));
            // (the on-demand ones only: the game loads every other container
            // with the track, and Spa's and Brands Hatch's crowds are
            // people_*.scene - the stands stood empty)
            if !include_world && on_demand && is_world_container(&c) && !in_set {
                continue;
            }
            // Open parks vs closed race gates: pick open when loading world.
            let n = scene_basename(&c);
            if include_world && n.contains("park") && n.contains("closed") && !in_set {
                continue;
            }
            if !layout_set.is_empty() && variant_switched_off(&c, &layout_set) {
                continue;
            }
            // On demand: the table's own and no other, where there is a table.
            // (By name the Nordschleife got nords_exit_touristenfahrten, whose
            // wall closes the race line - the M4 hit it at 255 km/h - and the
            // race's scenery on top of the hotlap's.)
            if on_demand && !in_set && !world_bit && (!layout_set.is_empty() || !container_for_layout(&c, chosen_layout.as_deref())) {
                continue;
            }
            queue.push((c, cxf));
        }
    }

    lap("track: scene files");
    // the rubber on this layout's road and its water (dyntrack.rs), while the
    // rest loads
    let surface = {
        let (mut vfs, layout) = (vfs.again(), chosen_layout.clone());
        std::thread::Builder::new().name("track surface".into())
            .spawn(move || crate::perf::time("track surface (thread)", || crate::dyntrack::load(&mut vfs, layout.as_deref()))).ok()
    };
    if crate::edit::on() {
        // (the track editor moves and copies them: src/edit/scenery.rs)
        use crate::edit::scenery::{keep, sort_of, Placed, Sort, PARKED, SPARE};
        let look = crate::edit::look::loading();
        let felt: HashMap<(String, [i32; 3]), &String> = colliders.iter().map(|c| ((c.0.path.to_lowercase(), c.0.pos.map(|v| (v * 100.0).round() as i32)), &c.1)).collect();
        let hard: std::collections::HashSet<String> = wall_insts.iter().map(|w| w.0.path.to_lowercase()).collect();
        let at = |i: &SceneInst| glam::Mat4::from_cols_array(&inst_matrix(i));
        if !look { keep(statics.iter().map(|i| Placed { path: i.path.clone(), at: at(i), set: false, surface: felt.get(&(i.path.to_lowercase(), i.pos.map(|v| (v * 100.0).round() as i32))).filter(|s| !s.is_empty()).map(|s| s.to_string()) })
            .chain(insts.iter().map(|i| Placed { path: i.path.clone(), at: at(i), set: true, surface: hard.contains(&i.path.to_lowercase()).then(|| "wall".to_string()) }))) }
        let mut names: Vec<std::sync::Arc<str>> = Vec::new();
        for i in &insts {
            if names.last() != Some(&i.path) && sort_of(&i.path) != Sort::Grass && !names.contains(&i.path) {
                names.push(i.path.clone());
            }
        }
        // (for what the map gets before its next look: src/edit/look.rs)
        if look { crate::edit::look::spares(&names) }
        for (i, n) in names.into_iter().enumerate() {
            let (x, many) = if look { (crate::edit::look::spare_at(i), crate::edit::look::SPARES) } else { (0.0, SPARE) };
            insts.extend((0..many).map(|k| SceneInst { path: n.clone(), pos: [x, PARKED - k as f32, 0.0], euler: [0.0; 3], scale: [1.0; 3], set: [0; 2] }));
        }
    }
    let mut world_uv_scale = 0.0f32;
    let mut terrain_splat: Option<std::sync::Arc<crate::terrainsplat::TerrainSplat>> = None;
    for t in &terrain_paths {
        if let Some(k) = vfs.find(t, None) {
            let d = vfs.read(&k);
            let s = parse_world_uv_scale(&d);
            if s > 0.0 {
                world_uv_scale = s;
            }
            if terrain_surfs.is_empty() {
                terrain_surfs = crate::track::terrain_surfaces(&d);
            }
            if terrain_splat.is_none() {
                terrain_splat = crate::terrainsplat::TerrainSplat::load(vfs, &k, &d).map(|mut t| {
                    if crate::terrain::wanted() {
                        t.drawn = crate::terrain::Source::load(vfs, &k, &d, s).map(std::sync::Arc::new);
                        lap("track: terrain maps");
                    }
                    if let Some(low) = crate::planting::lowest() {
                        let p = crate::planting::Plan::parse(&d, low, |p| {
                            let k = vfs.find(p, None)?;
                            let (m, mut kind) = (vfs.read(&k), 0);
                            fields(&m, 0, m.len(), |f, v| if let (14, crate::proto::Val::Varint(n)) = (f, v) { kind = n as u32 });
                            Some(kind)
                        });
                        // one of each, far under the ground, so its mesh and
                        // levels are here; the culler adds where it grows
                        // (placements of one mesh come in runs, over a million in
                        // all: each path is looked at once)
                        let mut placed: std::collections::HashMap<String, String> = Default::default();
                        let mut last = "";
                        for i in &insts {
                            if *i.path != *last {
                                last = &i.path;
                                placed.entry(last.to_lowercase().replace('\\', "/")).or_insert_with(|| last.to_string());
                            }
                        }
                        for s in &p.species {
                            let path = placed.get(&s.path).unwrap_or(&s.path).clone();
                            insts.push(SceneInst { path: path.into(), pos: [0.0, -5000.0, 0.0], euler: [0.0; 3], scale: [1.0; 3], set: [0; 2] });
                        }
                        t.plan = (t.drawn.is_some() && !p.species.is_empty()).then(|| std::sync::Arc::new(p));
                    }
                    std::sync::Arc::new(t)
                });
            }
        }
    }
    for ext in ["terrain", "terrainnew"] {
        for k in vfs.own_keys(ext) {
            let s = parse_world_uv_scale(&vfs.read(&k));
            if s > 0.0 {
                world_uv_scale = s;
            }
        }
    }
    if world_uv_scale > 0.0 {
        println!("terrain world_uv_scale = {world_uv_scale}");
    }

    lap("track: terrain");
    let mut mesh_files: Vec<String> = Vec::new();
    let mut seen_mesh: std::collections::HashSet<String> = std::collections::HashSet::new();
    // (placements of one mesh come in runs, half a million in all: a path
    // like the last one is not looked up again)
    let mut last = "";
    for inst in statics.iter().chain(insts.iter()) {
        if *inst.path != *last {
            last = &inst.path;
            if seen_mesh.insert(inst.path.to_lowercase()) {
                mesh_files.push(inst.path.to_string());
            }
        }
    }
    // Scene listed nothing drawable — last resort is every mesh in the folder.
    if statics.is_empty() && insts.is_empty() {
        mesh_files = vfs.own_keys("mesh");
        mesh_files.retain(|k| !skip_track_mesh(&base_of(k), k));
    }
    if mesh_files.len() > max_meshes {
        let mut sized: Vec<(u32, String)> = mesh_files
            .iter()
            .map(|k| {
                let resolved = vfs.find(k, None).unwrap_or_else(|| k.clone());
                let n = match vfs.table.entries.get(&resolved) {
                    Some(Src::Pkg(e, _)) => e.size,
                    Some(Src::File(p)) => {
                        std::fs::metadata(p).map(|m| m.len() as u32).unwrap_or(0)
                    }
                    Some(Src::Bytes(b)) => b.len() as u32,
                    None => 0,
                };
                (n, k.clone())
            })
            .collect();
        sized.sort_by(|a, b| b.0.cmp(&a.0));
        sized.truncate(max_meshes);
        mesh_files = sized.into_iter().map(|(_, k)| k).collect();
    }

    let mut static_by: HashMap<String, Vec<SceneInst>> = HashMap::new();
    for i in statics {
        static_by.entry(i.path.to_lowercase()).or_default().push(i);
    }

    let mut todo: Vec<(&String, String)> = Vec::new();
    for path in &mesh_files {
        if !insts.is_empty() && !static_by.contains_key(&path.to_lowercase()) {
            // instance-only paths are uploaded in the instance pass
            if static_by.is_empty() && insts.iter().any(|i| i.path.eq_ignore_ascii_case(path)) {
                continue;
            }
        }
        if !static_by.is_empty() && !static_by.contains_key(&path.to_lowercase()) {
            continue;
        }
        let Some(key) = vfs.find(path, None).or_else(|| {
            if vfs.exists(path) {
                Some(path.clone())
            } else {
                None
            }
        }) else {
            continue;
        };
        if skip_track_mesh(&base_of(&key), &key) {
            continue;
        }
        todo.push((path, key));
    }
    // read and decoded side by side in the order they lie on the disk, and
    // put into the blob as they come; the meshes keep their own order
    let mut far_known: HashMap<String, bool> = HashMap::new();
    let mut placed: Vec<Option<MeshEntry>> = todo.iter().map(|_| None).collect();
    let mut far: Vec<(usize, Vec<u8>)> = Vec::new();
    // where each mesh file's first LOD went, for the collision
    let mut geo: HashMap<String, Geo> = HashMap::new();
    let keys: Vec<String> = todo.iter().map(|t| t.1.clone()).collect();
    let solid: std::collections::HashSet<&str> = colliders.iter().map(|c| &*c.0.path).collect();
    let files = vfs.first_lods(&keys);
    let after = vfs.after_lods(&files);
    vfs.read_batch(&files, |i, b| (i, read_mesh(b), read_others(b)), |(at, lod, mut others)| {
        if let Some(o) = after.get(&at) {
            others = crate::cull::Others { out: others.out, ..*o };
        }
        let (path, key) = (todo[at].0, &todo[at].1);
        let Some(mut lod) = lod else { return };
        let dbg = crate::envc::var("EVOVIEW_MESH_LOG").is_ok();
        if lod.positions.is_empty() || lod.indices.is_empty() {
            if dbg { println!("MESHSKIP empty {path}"); }
            return;
        }
        lod.batches.retain(|b| !material_is_helper(&b.material));
        if lod.batches.is_empty() || lod_is_helper(&lod) {
            if dbg { println!("MESHSKIP helper {path}"); }
            // (not drawn, but it may be what the cars drive on)
            if solid.contains(path.as_str()) {
                geo.insert(path.to_lowercase(), Geo::Own(lod.positions, lod.indices));
            }
            return;
        }
        if dbg { println!("MESHOK {} tris={} span={:.0} {path}",
                          lod.batches.len(), lod.indices.len() / 3,
                          mesh_span(&lod.positions)); }
        let set = static_by.get(&path.to_lowercase());
        let xforms = match set {
            Some(set)
                if !set
                    .iter()
                    .all(|i| xform_is_identity(i.pos, i.euler, i.scale)) =>
            {
                // (each a mesh placed once: number 2, signals.rs)
                set.iter().map(|i| { let mut m = inst_matrix(i); m[7] = 3.0; m }).collect()
            }
            _ => Vec::new(),
        };
        let verts = lod.positions.len() / 12;
        // EVOVIEW_MESH_WHERE: each static mesh's world centre (finding a
        // landmark to aim a comparison camera at)
        if crate::envc::var_os("EVOVIEW_MESH_WHERE").is_some() {
            let ps: &[f32] = bytemuck::cast_slice(&lod.positions);
            let (mut lo, mut hi) = (glam::Vec3::splat(f32::MAX), glam::Vec3::splat(f32::MIN));
            for v in ps.chunks_exact(3) {
                let v = glam::Vec3::new(v[0], v[1], v[2]);
                lo = lo.min(v);
                hi = hi.max(v);
            }
            let m = xforms.first().map_or(glam::Mat4::IDENTITY, |m: &[f32; 16]| glam::Mat4::from_cols_array(m));
            let c = m.transform_point3((lo + hi) * 0.5);
            let mats: Vec<&str> = lod.batches.iter().map(|b| b.material.as_str()).collect();
            println!("WHERE {:.1} {:.1} {:.1} size {:.0} x{} {} {}", c.x, c.y, c.z, (hi - lo).length(), xforms.len().max(1), base_of(&key), mats.join(","));
        }
        place_dump(&key, &lod.positions, &xforms);
        let [normals, uvs, tangents, colors, uv1] = vertex_piece(&mut blob, &lod);
        let entry = MeshEntry {
            name: base_of(&key),
            vertices: verts as u32,
            batches: lod.batches.clone(),
            positions: Some(add(&mut blob, &lod.positions)),
            normals: Some(normals),
            uvs: Some(uvs),
            tangents: Some(tangents),
            // (added once their materials are known)
            bone_idx: None,
            bone_wgt: None,
            indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
            xforms,
            facing: lod.facing,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: Some(colors),
            uv1: Some(uv1),
            others: Some(others),
        };
        if let (Some(p), Some(i)) = (entry.positions, entry.indices) {
            geo.insert(path.to_lowercase(), Geo::Blob(p, i));
        }
        if !lod.far_uvs.is_empty() {
            far.push((at, std::mem::take(&mut lod.far_uvs)));
        }
        placed[at] = Some(entry);
    });
    for (at, uvs) in far {
        // (the far UV sets, in the bones' place: track.wgsl far_uvs)
        if let Some(m) = placed[at].as_mut().filter(|m| wants_far_uvs(vfs, &mut far_known, &m.batches)) {
            m.bone_idx = Some(add(&mut blob, &uvs));
        }
    }
    meshes.extend(placed.into_iter().flatten());
    println!(
        "scene graph: {} static mesh(es), physics_only skipped {}",
        meshes.len(),
        physics_skip
    );
    let mut by_path: HashMap<String, Vec<SceneInst>> = HashMap::new();
    let mut run: Vec<SceneInst> = Vec::new();
    for i in insts {
        if run.last().map_or(false, |l| l.path != i.path) {
            by_path.entry(run[0].path.to_lowercase()).or_default().append(&mut run);
        }
        run.push(i);
    }
    if let Some(l) = run.last() {
        by_path.entry(l.path.to_lowercase()).or_default().append(&mut run);
    }
    // grandstands_a + grandstands_b (and similar pairs) list the same
    // bleachers twice. Two copies at one pivot look like a twisted stand.
    // (each set by itself: side by side)
    // (what is left out is kept beside: the game has it, and counts it)
    let mut sets: Vec<(String, Vec<SceneInst>, Vec<SceneInst>)> = by_path.into_iter().map(|(p, s)| (p, s, Vec::new())).collect();
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get() / 2).clamp(1, 4);
    crate::simpool::Pool::new(threads).for_each_mut(&mut sets, |_, (_, set, twice)| {
        if set.len() < 2 {
            return;
        }
        set.sort_by(|a, b| {
            a.pos[0].total_cmp(&b.pos[0])
                .then(a.pos[2].total_cmp(&b.pos[2]))
                .then(a.pos[1].total_cmp(&b.pos[1]))
        });
        let mut kept = Vec::with_capacity(set.len());
        for inst in set.drain(..) {
            let dup = kept.last().is_some_and(|p: &SceneInst| {
                (p.pos[0] - inst.pos[0]).abs() < 0.15
                    && (p.pos[1] - inst.pos[1]).abs() < 0.15
                    && (p.pos[2] - inst.pos[2]).abs() < 0.15
            });
            if dup {
                twice.push(inst);
            } else {
                kept.push(inst);
            }
        }
        *set = kept;
    });
    lap("track: static meshes");
    // Trees / props first so a 200k grass dump cannot starve them.
    sets.sort_by(|a, b| {
        let rank = |p: &str| {
            let grass = p.contains("grass")
                || p.contains("/low/")
                || p.contains("vegetation/low")
                || p.contains("wild_grass");
            grass as u8
        };
        rank(&a.0).cmp(&rank(&b.0)).then_with(|| a.0.cmp(&b.0))
    });
    let mut inst_meshes = 0usize;
    let mut pit_meshes: Vec<usize> = Vec::new();
    let mut crowds: std::collections::HashSet<String> = Default::default();
    let mut inst_copies = 0usize;
    let mut inst_miss = 0usize;
    let mut inst_bad = 0usize;
    // ⚠ This used to be 48 000 with per-set caps of 24 / 1 500 / 8 000. Those
    // predate the per-instance culler (cull.rs: frustum, sub-pixel, LOD
    // bands) and kept as little as 10% of a track: the Nordschleife's
    // 340 000 forest trees came down to 101 and its 11 300 distant forest
    // cards (cf1_b, 40 vertices) to 24, which is why the far landscape looked
    // empty. The culler decides what is drawn now; this only guards memory
    // (80 bytes an instance). EVOVIEW_INST_BUDGET overrides.
    let max_inst_total: usize = crate::envc::var("EVOVIEW_INST_BUDGET").ok()
        .and_then(|v| v.parse().ok()).unwrap_or(1_500_000);
    // ⚠ Do NOT stop at the budget - spend it fairly.
    //
    // This used to `break` the moment the total was reached, which spends the
    // whole allowance on whatever sorted first and leaves every remaining mesh
    // TYPE with zero copies. Eleven of the nineteen tracks hit the cap exactly,
    // so on those the tail of the list - the grass, deliberately sorted last -
    // was not thinned, it was absent.
    //
    // Every set now gets a floor of its own before anything takes seconds, so
    // a track ends up with less of everything rather than all of some things
    // and none of the rest.
    let floor_each = if sets.is_empty() {
        0
    } else {
        (max_inst_total / sets.len().max(1) / 2).max(8)
    };
    let mut dropped_sets = 0usize;
    let mut inst_lods = 0usize;
    let mut carpet: Vec<Vec<MeshEntry>> = Vec::new();
    // the terrain's species: from which mesh on each set's are
    let mut set_at: Vec<usize> = Vec::with_capacity(sets.len());
    let set_keys: Vec<Option<String>> = sets.iter().map(|(p, ..)| vfs.find(p, None).filter(|_| !skip_track_mesh(&base_of(p), p))).collect();
    let mut ready: std::collections::VecDeque<(usize, SetFile)> = Default::default();
    for (si, (path, set, twice)) in sets.iter().enumerate() {
        set_at.push(meshes.len());
        if skip_track_mesh(&base_of(path), path) {
            inst_bad += 1;
            continue;
        }
        // debugging aid: EVOVIEW_SKIP=substr,substr drops matching instanced
        // meshes, which is how a bad placement gets bisected to one asset
        if let Ok(f) = crate::envc::var("EVOVIEW_SKIP") {
            if f.split(',').any(|t| !t.is_empty() && path.contains(t)) {
                inst_bad += 1;
                continue;
            }
        }
        let Some(key) = vfs.find(path, None) else {
            inst_miss += 1;
            continue;
        };
        // (read and decoded side by side, 256 MB of files ahead)
        while ready.front().is_some_and(|r| r.0 < si) {
            ready.pop_front();
        }
        if ready.is_empty() {
            let mut sum = 0u64;
            let some: Vec<usize> = (si..sets.len()).filter(|&i| set_keys[i].is_some())
                .take_while(|&i| { let go = sum == 0 || sum < 256 << 20; sum += vfs.size_of(set_keys[i].as_deref().unwrap_or("")); go }).collect();
            let keys: Vec<String> = some.iter().filter_map(|&i| set_keys[i].clone()).collect();
            ready = some.into_iter().zip(vfs.read_par(&keys, |b| SetFile { lods: read_mesh_lods(b), out: read_mesh_out(b), force_shadow: read_force_shadow_lod(b), others: read_others(b), bounds: read_box(b) })).collect();
        }
        let SetFile { mut lods, out: mesh_out, force_shadow, others, bounds: stated } = match ready.pop_front() {
            Some((i, f)) if i == si => f,
            other => {
                ready.extend(other);
                let b = vfs.read(&key);
                SetFile { lods: read_mesh_lods(&b), out: read_mesh_out(&b), force_shadow: read_force_shadow_lod(&b), others: read_others(&b), bounds: read_box(&b) }
            }
        };
        for l in lods.iter_mut() {
            if !l.1.far_uvs.is_empty() && !wants_far_uvs(vfs, &mut far_known, &l.1.batches) {
                l.1.far_uvs = Vec::new();
            }
        }
        if lods.is_empty() {
            inst_bad += 1;
            continue;
        }
        // the clip is named on some LODs only (the flagger: LOD3); every
        // level with its own bones plays it. A flag marshal: the one he
        // stands idle in, no flag is out
        if let Some(a) = idle.get(path).cloned().or_else(|| lods.iter().map(|l| l.1.anim.clone()).find(|a| !a.is_empty())) {
            for l in lods.iter_mut() {
                if !l.1.bones.is_empty() {
                    l.1.anim = a.clone();
                }
            }
        }
        let (_, src) = lods.remove(0);
        if src.positions.is_empty() || src.indices.is_empty() {
            inst_bad += 1;
            continue;
        }
        let mut src = src;
        src.batches.retain(|b| !material_is_helper(&b.material));
        if src.batches.is_empty() || lod_is_helper(&src) {
            inst_bad += 1;
            continue;
        }
        let verts = src.positions.len() / 12;
        let span = mesh_span(&src.positions);
        // EVOVIEW_COLOR_HIST=<substr>: the vertex colour bytes of matching
        // instanced meshes (are the wind masks 0/1 or gradients?)
        if let Ok(f) = crate::envc::var("EVOVIEW_COLOR_HIST") {
            if path.contains(f.as_str()) && !src.colors.is_empty() {
                let mut line = format!("COLORHIST {path} verts={verts} bytes={}", src.colors.len());
                let fl: &[f32] = bytemuck::cast_slice(&src.colors);
                for c in 0..4 {
                    let mut h = std::collections::BTreeMap::<i32, u32>::new();
                    for v in fl.chunks_exact(4) {
                        // in byte units (x255), to 0.1
                        *h.entry((v[c] * 2550.0).round() as i32).or_default() += 1;
                    }
                    let mut top: Vec<_> = h.into_iter().collect();
                    top.sort_by(|a, b| b.1.cmp(&a.1));
                    line += &format!(" | ch{c} distinct {} top {:?}", top.len(), &top[..top.len().min(6)]);
                }
                println!("{line}");
            }
        }
        let grass = path.contains("grass") || path.contains("/low/");
        let terrain_tile = span > 20.0
            && (grass
                || path.contains("forest")
                || path.contains("outer")
                || path.contains("land")
                || path.contains("terrain"));
        // A "grass" mesh tens of metres across is a terrain tile, not a tuft.
        // Instancing those even a few dozen times paints the striped white
        // slabs on Spa's hillsides.
        let cap = if terrain_tile {
            0
        } else {
            // the large low-poly forest cards and the trees too: the culler
            // and the LOD chain thin them by distance, the way the game does.
            // (⚠ over 20 m and 400 vertices it was 200 of a kind: Spa's 718
            // tall spruces, Fuji's 1240 parked cars)
            400_000
        };
        if cap == 0 {
            inst_bad += 1;
            continue;
        }
        // Ground-cover grass is the game's "grass carpet": hundreds of
        // thousands of tufts, drawn only near the camera. Taking a thinned
        // 1-in-150 sample (all the budget allowed) spread them so far apart
        // they read as specks. Keep EVERY instance aside for the track
        // renderer, which draws the ones within its fade distance.
        // (⚠ up to 4000 vertices it was: Brands Hatch's 163 000 dallis grasses
        // have 6400 in their first LOD, stood unthinned and turned its banks
        // into a hedge of brown stalks. Finer ones still, the free roam map's
        // million tundra grasses of 12 400, are props: the culler takes them one
        // by one, which costs less than their triangles beside the view)
        let grass = grass || others.kind == 2;
        if grass && span < 6.0 && verts <= 10_000 && set.len() > 2000
            && crate::envc::var("EVOVIEW_NO_CARPET").is_err()
        {
            let xforms: Vec<[f32; 16]> = set.iter().map(inst_matrix).collect();
            // every LOD level: MeshLodData f3 = switch distance in METRES
            // (grass: 5 / 20 / 40), f25 = fraction of tufts the level keeps
            let mut levels = vec![instanced_entry(&mut blob, base_of(path), &src, xforms,
                                                  Some([0.0, src.density]))];
            // MeshData lodOut / ditheredLodOut (grass: 120-180 m, 25 m):
            // how far the game draws the tufts (capped by the vegetation
            // distance, track.rs CarpetSet). Level 0 has no crossfade of its
            // own, so they ride in its lod_fade[2..4] as for scene props.
            let (out, dlo) = mesh_out;
            levels[0].lod_fade[2] = out;
            levels[0].lod_fade[3] = dlo;
            let mut last = 0.0f32;
            for (d, mut l) in lods.drain(..) {
                l.batches.retain(|b| !material_is_helper(&b.material));
                if d > last && !l.positions.is_empty() && !l.indices.is_empty() && !l.batches.is_empty() {
                    last = d;
                    let dens = l.density;
                    let mut e = instanced_entry(&mut blob, format!("{}#carpet{}", base_of(path), levels.len()),
                                                &l, Vec::new(), Some([d, dens]));
                    // its crossfade with the level before (track.rs CarpetSet)
                    if lod_fade_enabled() {
                        // the game's own widths only: grass sets them (2 m, 5 m) and a
                        // wider band draws thousands more tufts twice
                        e.lod_fade[0] = l.dlt;
                    }
                    if crate::envc::var("EVOVIEW_LOD_DUMP").is_ok() {
                        eprintln!("CARPET {:<60} level {} at {:.1}±{:.1} dens {:.2}", path, levels.len(), d, l.dlt, dens);
                    }
                    levels.push(e);
                }
            }
            carpet.push(levels);
            if crate::envc::var("EVOVIEW_INST").is_ok() {
                eprintln!("INST {:<62} verts={:<7} span={:<8.1} want={:<7} -> carpet", path, verts, span, set.len());
            }
            continue;
        }
        // the grass that is drawn as any prop is thinned as the carpet: by the
        // setting (as it is while the track loads) and by each level's share
        let kept = if others.kind == 2 { crate::track::grass_density() } else { 1.0 };
        let (rank, set): (Vec<f32>, Vec<&SceneInst>) = set.iter().enumerate().map(|(k, s)| (crate::track::tuft_hash(k as u32), s)).filter(|s| s.0 < kept).unzip();
        // Past the budget a set still gets its floor, never nothing.
        let remain = if inst_copies < max_inst_total {
            max_inst_total - inst_copies
        } else {
            dropped_sets += 1;
            floor_each
        };
        let take = cap.min(remain.max(floor_each.min(cap))).min(set.len());
        if crate::envc::var("EVOVIEW_INST").is_ok() {
            eprintln!(
                "INST {:<62} verts={:<7} span={:<8.1} want={:<7} cap={:<6} take={} facing={} {}",
                path, verts, span, set.len(), cap, take, src.facing,
                if terrain_tile { "terrain_tile" } else { "" });
        }
        if take == 0 {
            inst_bad += 1;
            continue;
        }
        let xforms: Vec<[f32; 16]> = {
            let step = (set.len() / take).max(1);
            let mut m: Vec<[f32; 16]> = set.iter().step_by(step).take(take).map(|i| inst_matrix(i)).collect();
            // the game's number of each copy (signals.rs), 1 up, in the
            // matrix's idle [1].w: track.wgsl picks the colour variant by it
            let [lo, hi] = stated.unwrap_or_else(|| {
                let ps: &[f32] = bytemuck::cast_slice(&src.positions);
                ps.chunks_exact(3).fold([[f32::MAX; 3], [f32::MIN; 3]], |[a, b], v| [std::array::from_fn(|k| a[k].min(v[k])), std::array::from_fn(|k| b[k].max(v[k]))])
            });
            // (⚠ with the copies left out above as doubles: without Bathurst's
            // few people who stand in one another the rest had other clothes)
            let mut of: Vec<([u32; 2], [f32; 16], usize)> = set.iter().step_by(step).take(take).zip(&m).enumerate().map(|(i, (s, m))| (s.set, *m, i))
                .chain(twice.iter().map(|s| (s.set, inst_matrix(s), usize::MAX))).collect();
            of.sort_unstable_by_key(|o| o.0);
            for g in of.chunk_by(|a, b| a.0[0] == b.0[0]) {
                let copies: Vec<[f32; 16]> = g.iter().map(|o| o.1).collect();
                for (o, n) in g.iter().zip(crate::signals::numbers(&copies, lo, hi)) {
                    if let Some(m) = m.get_mut(o.2) {
                        m[7] = n as f32 + 1.0;
                    }
                }
            }
            m
        };
        inst_meshes += 1;
        inst_copies += xforms.len();
        if pit_exit.contains(path) {
            pit_meshes.push(meshes.len());
        }
        // (MeshType_Crowd)
        if others.kind == 3 {
            crowds.extend(src.batches.iter().chain(lods.iter().flat_map(|l| l.1.batches.iter())).map(|b| norm_mat_path(&b.material)));
        }
        place_dump(path, &src.positions, &xforms);
        meshes.push(instanced_entry(&mut blob, base_of(path), &src, xforms.clone(), None));
        if let Some(MeshEntry { positions: Some(p), indices: Some(i), .. }) = meshes.last() {
            geo.insert(path.to_lowercase(), Geo::Blob(*p, *i));
        }
        if skinned(&src) {
            anim_meshes.push((meshes.len() - 1, src.bones.clone(), src.anim.clone()));
        }
        // Coarser LODs of an instanced prop become sibling meshes over the
        // same placements; the culler hands each instance to exactly one of
        // them by camera distance. Only levels whose distances increase are
        // kept, and only with real geometry.
        // The game crossfades each switch (MeshLodData f23
        // ditheredLodTransition, metres either side of it) and fades the
        // whole prop out past MeshData lodOut; lod_fade carries both to the
        // culler, which hands the shader a per-instance dither amount.
        if crate::envc::var("EVOVIEW_LOD_DUMP").map_or(false, |v| v == "2") {
            for (i, (d, l)) in lods.iter().enumerate() {
                eprintln!("RAWLOD {:<60} #{} in {:.1} v{} cast{} shlod{} proxy{} facing{} mats {:?}", path, i + 1, d, l.positions.len() / 12,
                          l.cast_shadows as u8, l.shadow_lod, l.shadow_proxy as u8, l.facing,
                          l.batches.iter().map(|b| b.material.rsplit('/').next().unwrap_or("").to_string()).collect::<Vec<_>>());
            }
        }
        if !xforms.is_empty() && lod_enabled() {
            let fade = lod_fade_enabled();
            let mut levels: Vec<(f32, Lod)> = Vec::new();
            let scale = lod_dist_scale();
            let (out, dlo) = if fade { mesh_out } else { (0.0, 0.0) };
            let out = out * scale;
            let kmin = if fade { lod_dither_min() } else { 0.0 };
            let dlo = dlo.max(out * kmin);
            let mut last = 0.0f32;
            // raw MeshLodData index of each kept level, and the levels not
            // drawn (shadow proxies: lodIn 0) that a shadowLod may name
            let raw_n = lods.len() + 1;
            let mut raw_of: Vec<usize> = Vec::new();
            let mut unkept: Vec<(usize, Lod)> = Vec::new();
            for (i, (d, mut l)) in lods.into_iter().enumerate() {
                l.batches.retain(|b| !material_is_helper(&b.material));
                let geo = !l.positions.is_empty() && !l.indices.is_empty() && !l.batches.is_empty();
                if d > last && geo {
                    last = d;
                    l.dlt = if fade { l.dlt.max(d * scale * kmin) } else { 0.0 };
                    levels.push((d * scale, l));
                    raw_of.push(i + 1);
                } else if geo {
                    unkept.push((i + 1, l));
                }
            }
            let lod0 = meshes.len() - 1;
            if crate::envc::var("EVOVIEW_LOD_DUMP").is_ok() {
                eprintln!("LODS {:<60} n={:<6} out={:<7.1} dlo={:<5.1} lod0 dens={:.2} sh{}/{} fsl{} | {}", path, xforms.len(), out, dlo,
                          src.density, src.cast_shadows as u8, src.shadow_lod, force_shadow,
                          levels.iter().map(|(d, l)| {
                              let ((a0, b0), (a1, b1)) = (bounds(&src.positions), bounds(&l.positions));
                              let off: f32 = (0..3).map(|i| ((a1[i] + b1[i]) - (a0[i] + b0[i])) * 0.5).map(|x| x * x).sum::<f32>().sqrt();
                              format!("{:.1}±{:.1} v{} dens{:.2} sh{}/{} c{:.2}", d, l.dlt, l.positions.len() / 12, l.density,
                                      l.cast_shadows as u8, l.shadow_lod, off)
                          })
                              .collect::<Vec<_>>().join(", "));
            }
            if !levels.is_empty() || out > 0.0 {
                let first = levels.first().map_or((f32::INFINITY, 0.0), |x| (x.0, x.1.dlt));
                meshes[lod0].lod = Some([0.0, first.0]);
                meshes[lod0].lod_fade = [0.0, first.1, out, dlo];
                for k in 0..levels.len() {
                    let next = levels.get(k + 1).map_or((f32::INFINITY, 0.0), |x| (x.0, x.1.dlt));
                    let (near, l) = &levels[k];
                    // (not where levels lend each other their shadows: those go
                    // by the copies' places in the list)
                    let thin = others.kind == 2 && l.density < kept && !force_shadow && xforms.len() == rank.len();
                    let own: Vec<_> = xforms.iter().zip(&rank).filter(|x| thin && *x.1 < l.density).map(|x| *x.0).collect();
                    let own = if own.is_empty() { xforms.clone() } else { own };
                    let mut e = instanced_entry(
                        &mut blob, format!("{}#lod{}", base_of(path), k + 1), l,
                        own, Some([*near, next.0]));
                    e.lod_fade = [l.dlt, next.1, out, dlo];
                    meshes.push(e);
                    if skinned(l) {
                        anim_meshes.push((meshes.len() - 1, l.bones.clone(), l.anim.clone()));
                    }
                    inst_lods += 1;
                }
                // Shadows (MeshData f10 forceShadowLod): each level casts with
                // the geometry of raw level min(shadowLod, last) - every
                // beech level with its shadow proxy, the crowd with its
                // coarsest body - or not at all without castShadows. So a
                // prop's shadow does not change shape as its LOD switches.
                // EVOVIEW_SHADOW_LOD=0: each level casts itself.
                if force_shadow && crate::envc::var("EVOVIEW_SHADOW_LOD").map_or(true, |v| v != "0") {
                    let mut raw_mesh: Vec<(usize, usize)> = vec![(0, lod0)];
                    raw_mesh.extend(raw_of.iter().enumerate().map(|(k, &r)| (r, lod0 + 1 + k)));
                    let casts: Vec<(bool, i32)> = std::iter::once((src.cast_shadows, src.shadow_lod))
                        .chain(levels.iter().map(|(_, l)| (l.cast_shadows, l.shadow_lod))).collect();
                    for (k, &(cast, sl)) in casts.iter().enumerate() {
                        let target = if !cast {
                            None
                        } else {
                            let t = (sl.max(0) as usize).min(raw_n - 1);
                            match raw_mesh.iter().find(|x| x.0 == t) {
                                Some(&(_, m)) => Some(m),
                                None => unkept.iter().find(|x| x.0 == t).map(|(_, l)| {
                                    // a level only shadows draw: never in a view
                                    let mut e = instanced_entry(&mut blob, format!("{}#shadow{}", base_of(path), t), l,
                                                                xforms.clone(), Some([f32::INFINITY, f32::INFINITY]));
                                    e.shadow_mesh = Some(None);
                                    meshes.push(e);
                                    if skinned(l) {
                                        anim_meshes.push((meshes.len() - 1, l.bones.clone(), l.anim.clone()));
                                    }
                                    raw_mesh.push((t, meshes.len() - 1));
                                    meshes.len() - 1
                                }),
                            }
                        };
                        meshes[lod0 + k].shadow_mesh = Some(target);
                    }
                }
                // EVOVIEW_LOD_FORCE=k: every prop draws its level k (its
                // coarsest when it has fewer) at every distance, no fades:
                // a still per k compares the levels' looks (lodpop audit)
                if let Some(f) = crate::envc::var("EVOVIEW_LOD_FORCE").ok().and_then(|v| v.parse::<usize>().ok()) {
                    let pick = f.min(levels.len());
                    for (j, m) in meshes[lod0..].iter_mut().enumerate() {
                        if m.name.contains("#shadow") {
                            continue;
                        }
                        m.lod = Some(if j == pick { [0.0, f32::INFINITY] } else { [f32::INFINITY, f32::INFINITY] });
                        m.lod_fade = [0.0; 4];
                    }
                }
            }
        }
        for m in &mut meshes[set_at[si]..] {
            m.others = Some(others);
        }
    }
    let mut planted: Vec<(usize, usize)> = Vec::new();
    if let Some(p) = terrain_splat.as_ref().and_then(|t| t.plan.as_ref()) {
        set_at.push(meshes.len());
        for (i, (path, ..)) in sets.iter().enumerate() {
            let path = path.replace('\\', "/");
            if let Some(k) = p.species.iter().position(|s| s.path == path) {
                planted.extend((set_at[i]..set_at[i + 1]).map(|m| (m, k)));
            }
        }
    }
    traffic_meshes(vfs, &mut blob, &mut meshes);
    if inst_lods > 0 {
        println!("scene instances: {inst_lods} coarser LOD level(s) added");
    }
    if inst_meshes + inst_miss + inst_bad > 0 {
        println!(
            "scene instances: {} unique meshes, {} placed (missed {} path(s), {} unread{})",
            inst_meshes, inst_copies, inst_miss, inst_bad,
            if dropped_sets > 0 {
                format!(", {dropped_sets} set(s) past the budget on their floor")
            } else {
                String::new()
            }
        );
    }

    if meshes.is_empty() {
        return Err("track meshes did not decode".into());
    }

    lap("track: instanced meshes");
    let mut mat_paths = vfs.own_keys("material");
    mat_paths.retain(|k| !k.to_lowercase().contains("/editor/"));
    mat_paths.sort();
    mat_paths.dedup();

    let push_material = |vfs: &mut Vfs,
                             path: &str,
                             blob: &mut crate::asset::Blob,
                             textures: &mut Vec<TextureEntry>,
                             tex_index: &mut HashMap<String, usize>,
                             materials: &mut Vec<MaterialEntry>| {
        let mb = vfs.read(path);
        let Some(m) = read_material_vfs(vfs, &mb, &base_of(path)) else { return };
        let mut resolved: HashMap<String, usize> = HashMap::new();
        for (slot, reference) in &slots_in_order(&m.slots) {
            let low = reference.replace('\\', "/").to_lowercase();
            if low.contains("default_material") || low.starts_with("editor/")
                || low.contains("/null.texture") || low.ends_with("null.texture") {
                continue;
            }
            let near = parent_of(path).to_string();
            let Some(found) = vfs.find(reference, Some(&near)) else {
                crate::strict::note("TR3", &m.file, format!("{slot}: {reference} not found"));
                continue;
            };
            let idx = if let Some(&i) = tex_index.get(&found) {
                i
            } else {
                let Some(t) = vfs.texture(&found, AUTO_MIP) else {
                    crate::strict::note("TR3", &m.file, format!("{slot}: {found} not decodable"));
                    continue;
                };
                let name = base_of(&found).replace(".texture", "");
                let data = vfs.elsewhere(&found, AUTO_MIP, &t).unwrap_or_else(|| add_tex(blob, t.data));
                textures.push(TextureEntry {
                    name,
                    format: t.format,
                    width: t.width,
                    height: t.height,
                    levels: t.levels, srgb: t.srgb,
                    data,
                });
                let i = textures.len() - 1;
                tex_index.insert(found.clone(), i);
                i
            };
            resolved.insert(slot.clone(), idx);
        }
        // DynamicTrack (Spa asph_spa*) lists only editor albedo2. Skipping
        // that left the ribbon unbound → white. Bind the shared asphalt tile.
        let shader_l = m.shader.as_deref().unwrap_or("").to_lowercase();
        let file_l = m.file.to_lowercase();
        let has_alb = resolved.keys().any(|k| {
            let k = k.to_lowercase();
            k.contains("basecolormap")
                || k.contains("txdiffuse")
                || k.contains("albedomap")
                || k == "diffusemap"
        });
        let wants_road = !has_alb
            && (file_l.contains("asph")
                || file_l.contains("tarmac")
                || (shader_l.contains("dynamictrack")
                    && !shader_l.contains("multilayer")
                    && !file_l.contains("line")));
        if wants_road {
            const CANDS: &[&str] = &[
                "content/tracks/common_assets/textures/asphalt/track_base_albedo.texture",
                "track_base_albedo.texture",
                "asphalt_fine_2_dark_albedo.texture",
            ];
            for cand in CANDS {
                let Some(found) = vfs.find(cand, None) else { continue };
                let idx = if let Some(&i) = tex_index.get(&found) {
                    i
                } else {
                    let Some(t) = vfs.texture(&found, AUTO_MIP) else { continue };
                    let name = base_of(&found).replace(".texture", "");
                    let data = vfs.elsewhere(&found, AUTO_MIP, &t).unwrap_or_else(|| add_tex(blob, t.data));
                    textures.push(TextureEntry {
                        name,
                        format: t.format,
                        width: t.width,
                        height: t.height,
                        levels: t.levels, srgb: t.srgb,
                        data,
                    });
                    let i = textures.len() - 1;
                    tex_index.insert(found.clone(), i);
                    i
                };
                resolved.insert("Base_BaseColorMap".into(), idx);
                println!("road albedo {}: {}", m.file, found);
                crate::strict::note("TR5", &m.file, base_of(&found));
                break;
            }
        }
        // ⚠ Some materials bind NO textures at all and rely on SIBLING FILES.
        // `bark_mat.material` (every vegetation folder) sits next to
        // `bark_albedo.texture`, `bark_normal.texture`,
        // `bark_roughness.texture` and names none of them - EVO resolves them
        // by filename convention. Without this, tree trunks render flat white
        // on every track that ships only the untextured copy (Brands Hatch,
        // Cota, Donington). This is the same trick `companion_alpha_ref`
        // already does for fence cutouts, generalised.
        //
        // Deliberately narrow: the candidate name has to be DERIVED FROM THIS
        // MATERIAL'S OWN NAME, so a glass material cannot adopt an unrelated
        // neighbour's albedo just by sharing a folder.
        {
            let stem = base_of(path).to_lowercase().replace(".material", "");
            let root = stem
                .strip_suffix("_mat")
                .or_else(|| stem.strip_suffix("_material"))
                .unwrap_or(&stem)
                .to_string();
            let near = parent_of(path).to_string();
            let adopt = |slot: &str, sfx: &[&str], resolved: &mut HashMap<String, usize>,
                             blob: &mut crate::asset::Blob, textures: &mut Vec<TextureEntry>,
                             tex_index: &mut HashMap<String, usize>, vfs: &mut Vfs| {
                if resolved.contains_key(slot) {
                    return;
                }
                for stemname in [root.as_str(), stem.as_str()] {
                    for s in sfx {
                        let cand = format!("{stemname}{s}.texture");
                        let Some(found) = vfs.find(&cand, Some(&near)) else { continue };
                        let idx = if let Some(&i) = tex_index.get(&found) {
                            Some(i)
                        } else {
                            vfs.texture(&found, AUTO_MIP).map(|t| {
                                let name = base_of(&found).replace(".texture", "");
                                let data = vfs.elsewhere(&found, AUTO_MIP, &t).unwrap_or_else(|| add_tex(blob, t.data));
                                textures.push(TextureEntry {
                                    name, format: t.format, width: t.width,
                                    height: t.height, levels: t.levels, srgb: t.srgb, data,
                                });
                                let i = textures.len() - 1;
                                tex_index.insert(found.clone(), i);
                                i
                            })
                        };
                        if let Some(i) = idx {
                            resolved.insert(slot.to_string(), i);
                            crate::strict::note("TR6", &m.file, format!("{slot} <- {cand}"));
                            if crate::envc::var("EVOVIEW_SIBLING_LOG").is_ok() {
                                eprintln!("SIBLING {} <- {}", m.file, cand);
                            }
                            return;
                        }
                    }
                }
            };
            let has_albedo = resolved.keys().any(|k| k.contains("BaseColorMap")
                || k == "txDiffuse" || k == "ksDiffuse");
            if !has_albedo {
                adopt("Base_BaseColorMap", &["_albedo", "_basecolor", "_color", "_c"],
                      &mut resolved, blob, textures, tex_index, vfs);
                adopt("Base_NormalMap", &["_normal", "_n"],
                      &mut resolved, blob, textures, tex_index, vfs);
                adopt("Base_RoughnessMap", &["_roughness", "_r"],
                      &mut resolved, blob, textures, tex_index, vfs);
            }
        }
        if let Some(aref) = companion_alpha_ref(&m) {
            crate::strict::note("TR7", &m.file, aref.clone());
            if let Some(found) = vfs.find(&aref, Some(&parent_of(path).to_string())) {
                if !resolved.contains_key("Base_OpacityMap") {
                    let idx = if let Some(&i) = tex_index.get(&found) {
                        Some(i)
                    } else {
                        vfs.texture(&found, AUTO_MIP).map(|t| {
                            let name = base_of(&found).replace(".texture", "");
                            let data = vfs.elsewhere(&found, AUTO_MIP, &t).unwrap_or_else(|| add_tex(blob, t.data));
                            textures.push(TextureEntry {
                                name,
                                format: t.format,
                                width: t.width,
                                height: t.height,
                                levels: t.levels, srgb: t.srgb,
                                data,
                            });
                            let i = textures.len() - 1;
                            tex_index.insert(found.clone(), i);
                            i
                        })
                    };
                    if let Some(i) = idx {
                        resolved.insert("Base_OpacityMap".into(), i);
                    }
                }
            }
        }
        let mut e = MaterialEntry {
            file: m.file,
            path: norm_mat_path(path),
            shader: m.shader,
            slots: resolved,
            params: m.params,
            colors: m.colors.into_iter().collect(),
        };
        crate::track::single_layer(&mut e);
        if e.shader.as_deref().map_or(false, |s| s.eq_ignore_ascii_case("Semaphore")) {
            crate::signals::plain(&mut e, false);
        } else if e.shader.as_deref().map_or(false, |s| s.eq_ignore_ascii_case("InteriorMapping")) {
            e.shader = Some(crate::track::ROOMS.to_string());
        }
        materials.push(e);
    };

    // the materials meshes name that the track's list does not (props, the
    // shared common_assets sets: 2.3 GB of Eifel's 5 GB of textures) are
    // looked up below; their textures go into the plan too, or they all
    // came in at full size past the budget
    let late = foreign_materials(vfs, meshes.iter().chain(carpet.iter().flatten()), &mat_paths.iter().map(|p| norm_mat_path(p)).collect::<Vec<_>>());
    let keys = material_texture_keys(vfs, &mat_paths.iter().chain(late.iter()).cloned().collect::<Vec<_>>());
    lap("track: texture list");
    // what VRAM is left for the textures once the geometry is in
    vfs.tex_budget = crate::vram::track_tex_budget(crate::vram::mesh_bytes(&meshes));
    lap("track: VRAM query");
    let mut env = env_job.join().map_err(|_| "reading the track's light failed".to_string())?;
    if env.surface_defs.is_empty() {
        if let Some((k, d)) = scene_defs {
            println!("surfaces: {} definition(s) from {k}", d.len());
            env.surface_defs = d;
        }
    }
    // Untagged ground stands in for the game's terrain where the terrain
    // carries its own splat surfaces (Eifel): the game collides with the
    // terrain heightfield and takes the record of the splat material under
    // the contact; evoview has no heightfield or splat lookup, so untagged
    // ground gets the record most of the materials share.
    if !env.surface_defs.iter().any(|d| d.id.is_empty()) {
        if let Some(mut t) = crate::track::terrain_main_surface(&terrain_surfs) {
            println!("surfaces: untagged ground = terrain {} (of {} splat material(s)): grip {} damping {} free roam {}",
                     t.id, terrain_surfs.len(), t.grip, t.damping, t.free_roam);
            t.id = String::new();
            env.surface_defs.push(t);
        }
    }
    lap("track: environment");
    // (a million placements and more: their matrices are in the meshes)
    drop((sets, set_keys, static_by, ready));
    collision_meshes(vfs, &colliders, &wall_insts, &mut geo);
    lap("track: collision meshes");
    // the collision (and the ground made of it, for a drive) is work for the
    // processor, the textures for the disk: side by side
    let ((c, g), (anim, pigment, sky)) = std::thread::scope(|sc| {
        // (the last few files, beside the many textures)
        let (v, meshes, pigment) = (vfs.again(), &meshes, env.pigment_path.clone());
        let last = sc.spawn(move || (build_track_anim(&v, meshes, anim_meshes), pigment.and_then(|p| v.full_texture(&p)), read_sky(&v)));
        let (blob, geo, colliders, wall_insts, defs) = (&blob, &geo, &colliders, &wall_insts, &env.surface_defs);
        let job = sc.spawn(move || {
            let mut c = crate::perf::time("collision (thread)", || build_collision(blob, geo, colliders, wall_insts));
            if let Some(c) = c.as_mut() {
                c.terrain = terrain_splat;
            }
            let want = WANT_GROUND.load(std::sync::atomic::Ordering::Relaxed);
            let g = c.as_ref().filter(|_| want).map(|c| crate::perf::time("ground (thread)", || std::sync::Arc::new(crate::trackdrive::Ground::new(c, defs))));
            (c, g)
        });
        vfs.prefetch_textures(&keys, AUTO_MIP);
        vfs.tex_budget = None;
        lap("track: textures");
        let ground = job.join().map_err(|_| "building the track's collision failed".to_string())?;
        Ok::<_, String>((ground, last.join().map_err(|_| "reading the track's animations failed".to_string())?))
    })?;
    (env.collision, env.ground) = (c, g);
    drop(geo);
    lap("track: collision (rest)");
    for path in &mat_paths.clone() {
        push_material(vfs, path, &mut blob, &mut textures, &mut tex_index, &mut materials);
    }

    if crate::envc::var("EVOVIEW_REF_LOG").is_ok() {
        let mut seen = std::collections::BTreeSet::new();
        for m in meshes.iter() {
            for b in m.batches.iter() {
                if b.material.contains('/') || b.material.contains('\\') {
                    seen.insert(format!("PATHED {}", b.material));
                } else {
                    seen.insert(format!("BARE   {}", b.material));
                }
            }
        }
        for s in seen.iter().take(25) { eprintln!("REF {s}"); }
        eprintln!("REF total distinct {}", seen.len());
    }
    let have: Vec<String> = materials.iter().map(|m| m.path.clone()).collect();
    for key in foreign_materials(vfs, meshes.iter().chain(carpet.iter().flatten()), &have) {
        let n = materials.len();
        push_material(vfs, &key, &mut blob, &mut textures, &mut tex_index, &mut materials);
        // (a second material of one name: a reference by the bare name still
        // means the track's own)
        let base = base_of(&key).to_lowercase();
        if let Some(m) = materials.get_mut(n).filter(|_| have.iter().any(|h| base_of(h) == base)) {
            m.file = format!("{}#{n}.material", m.file.trim_end_matches(".material"));
        }
    }
    // (the game lights them by their meshes' kind, evoview by the material)
    for m in &mut materials {
        if crowds.contains(&m.path) {
            m.params.insert("__crowd".into(), 1.0);
        }
    }
    // the light at the pit exit is on, and shares its material with the start
    // lights: one of its own
    let mut dark_parts: Vec<(usize, usize)> = Vec::new();
    for i in pit_meshes {
        // (one lamp of the signal, not all it has)
        if let MeshEntry { colors: Some(c), indices: Some(ix), .. } = meshes[i] {
            let col: Vec<bool> = crate::asset::as_floats(&blob.bytes(c[0], c[1])).chunks_exact(4).map(|c| crate::signals::pit_lamp(c.try_into().unwrap())).collect();
            let all: Vec<u32> = blob.bytes(ix[0], ix[1]).chunks_exact(4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).collect();
            let mut sorted = all.clone();
            let mut out = Vec::new();
            for b in std::mem::take(&mut meshes[i].batches) {
                let r = b.start as usize..(b.start + b.count) as usize;
                let Some(tris) = all.get(r.clone()) else { out.push((0, b)); continue };
                let (lit, dark): (Vec<_>, Vec<_>) = tris.chunks(3).partition(|t| t.iter().any(|v| col.get(*v as usize) == Some(&true)));
                let n = lit.len() as u32 * 3;
                sorted[r].iter_mut().zip(lit.iter().chain(&dark).flat_map(|t| t.iter())).for_each(|(o, v)| *o = *v);
                out.push((n, crate::asset::Batch { count: n, ..b.clone() }));
                out.push((0, crate::asset::Batch { start: b.start + n, count: b.count - n, ..b }));
            }
            meshes[i].indices = Some(blob_add(&mut blob, bytemuck::cast_slice(&sorted)));
            out.retain(|(_, b)| b.count > 0);
            // (a signal without such colours is lit as a whole)
            let any = out.iter().any(|(n, _)| *n > 0);
            dark_parts.extend(out.iter().enumerate().filter(|(_, (n, _))| any && *n == 0).map(|(k, _)| (i, k)));
            meshes[i].batches = out.into_iter().map(|(_, b)| b).collect();
        }
        for (k, b) in meshes[i].batches.iter_mut().enumerate() {
            if dark_parts.contains(&(i, k)) {
                continue;
            }
            let path = norm_mat_path(&b.material);
            let Some(m) = materials.iter().find(|m| m.path == path && m.shader.as_deref().map_or(false, |s| s.eq_ignore_ascii_case("Semaphore"))) else { continue };
            let mut m = m.clone();
            m.path = format!("{path}#pit");
            m.file = format!("{}#pit.material", m.file.trim_end_matches(".material"));
            crate::signals::plain(&mut m, true);
            b.material = m.path.clone();
            materials.push(m);
        }
    }

    println!(
        "track: {} mesh(es), {} texture(s), {} material(s)",
        meshes.len(),
        textures.len(),
        materials.len()
    );
    lap("track: materials");
    env.anim = anim.map(std::sync::Arc::new);
    env.n_materials = materials.len();
    if !carpet.is_empty() {
        println!("grass carpet: {} set(s), {} tuft(s)",
                 carpet.len(), carpet.iter().map(|m| m[0].xforms.len()).sum::<usize>());
    }
    env.carpet = carpet;
    // The pigment map (SceneGraphicsSettings.pigment) tints grass cards by
    // the ground under them; it is a plain texture, carried like any other.
    if let Some((found, t)) = pigment {
        let data = add_tex(&mut blob, t.data);
        textures.push(TextureEntry {
            name: base_of(&found).replace(".texture", ""),
            format: t.format,
            width: t.width,
            height: t.height,
            levels: t.levels, srgb: t.srgb,
            data,
        });
        env.pigment_tex = Some(textures.len() - 1);
    }
    sky_textures(sky, &mut env, &mut textures, &mut |d| add_tex(&mut blob, d));
    lap("track: animation, sky");
    vfs.drop_prefetched();
    let mut car = Car::from_parts(meshes, textures, materials, blob);
    if vfs.lazy {
        // (the graphics card has them by these names)
        car.tex_src = vec![String::new(); car.textures.len()];
        for (k, &i) in tex_index.iter().filter(|(_, &i)| crate::asset::is_later(car.textures[i].data[0])) {
            car.tex_src[i] = format!("{}{k}", vfs.src_prefix);
        }
    }
    car.world_uv_scale = world_uv_scale;
    env.brdf = brdf_lut(vfs);
    env.surface = surface.and_then(|t| t.join().ok()).flatten().map(std::sync::Arc::new);
    env.planted = planted;
    car.track_env = Some(Box::new(env));
    // EVOVIEW_STRESS: the track tiled / copied (limit finding)
    crate::stress::track(&mut car);
    load_hash(&car);
    load_sizes(&car);
    // ⚠ No studio here. This is the TRACK loader, and the studio cube is the
    // showroom the game paints cars in - an outdoor scene wants its own
    // reflection captures, which are a separate asset.
    Ok(Loaded {
        car,
        skeleton: Skeleton::build(Vec::new()),
        animations: Vec::new(),
    })
}

/// EVOVIEW_RAM_LOG=1: what a loaded track's memory is made of.
fn load_sizes(car: &Car) {
    if crate::envc::var_os("EVOVIEW_RAM_LOG").is_none() {
        return;
    }
    let mb = |n: u64| n >> 20;
    let of = |f: &dyn Fn(&MeshEntry) -> Vec<Option<[u64; 2]>>| mb(car.meshes.iter().flat_map(|m| f(m)).flatten().map(|r| r[1]).sum());
    println!("load sizes, MB: positions {} indices {} other vertex data {} bones / far uvs {} instances {} textures {}",
             of(&|m| vec![m.positions]), of(&|m| vec![m.indices]), of(&|m| vec![m.normals, m.uvs, m.tangents, m.colors, m.uv1]),
             of(&|m| vec![m.bone_idx, m.bone_wgt]), mb(car.meshes.iter().map(|m| m.xforms.len() as u64 * 64).sum()),
             mb(car.textures.iter().map(|t| t.data[1]).sum()));
    if let Some(c) = car.track_env.as_ref().and_then(|e| e.collision.as_ref()) {
        println!("load sizes, MB: collision vertices {} triangles {} walls {}", mb(c.verts.len() as u64 * 12), mb(c.tris.len() as u64 * 14),
                 mb(c.walls.len() as u64 * 42));
    }
}

/// EVOVIEW_LOAD_HASH=1: what a track load produced, as numbers to compare
/// with another build's: the loader may get faster, not different.
fn load_hash(car: &Car) {
    use std::hash::Hasher;
    if crate::envc::var_os("EVOVIEW_LOAD_HASH").is_none() {
        return;
    }
    let new = std::collections::hash_map::DefaultHasher::new;
    let env = car.track_env.as_ref();
    let mut h = new();
    let mesh = |h: &mut std::collections::hash_map::DefaultHasher, m: &MeshEntry| {
        h.write(m.name.as_bytes());
        for r in [m.positions, m.normals, m.uvs, m.tangents, m.bone_idx, m.bone_wgt, m.indices, m.colors, m.uv1] {
            h.write(&car.slice(r));
        }
        h.write(bytemuck::cast_slice(&m.xforms));
        h.write(format!("{:?} {:?} {:?} {} {:?}", m.batches, m.lod, m.lod_fade, m.facing, m.shadow_mesh).as_bytes());
    };
    car.meshes.iter().for_each(|m| mesh(&mut h, m));
    println!("load hash: {} meshes {:016x}", car.meshes.len(), h.finish());
    if let Some(e) = env {
        let mut h = new();
        e.carpet.iter().flatten().for_each(|m| mesh(&mut h, m));
        h.write(format!("{:?}", e.planted).as_bytes());
        println!("load hash: carpet, planted {:016x}", h.finish());
        if let Some(c) = e.collision.as_ref() {
            let mut h = new();
            h.write(bytemuck::cast_slice(&c.verts[..]));
            h.write(bytemuck::cast_slice(&c.tris[..]));
            h.write(bytemuck::cast_slice(&c.tri_surf[..]));
            let tris = h.finish();
            let mut h = new();
            h.write(bytemuck::cast_slice(&c.walls[..]));
            h.write(bytemuck::cast_slice(&c.wall_surf[..]));
            c.wall_src.iter().for_each(|s| h.write(s.as_bytes()));
            h.write(format!("{:?}", c.surfaces).as_bytes());
            println!("load hash: collision {} triangles {tris:016x}, {} walls {:016x}", c.tris.len(), c.walls.len(), h.finish());
        }
    }
    let mut h = new();
    for t in &car.textures {
        h.write(format!("{} {} {} {} {:?} {:?}", t.name, t.format, t.width, t.height, t.levels, t.srgb).as_bytes());
        h.write(&car.slice(Some(t.data)));
    }
    println!("load hash: {} textures {:016x}", car.textures.len(), h.finish());
    let mut h = new();
    for m in &car.materials {
        let mut s: Vec<String> = m.slots.iter().map(|x| format!("{x:?}")).chain(m.params.iter().map(|x| format!("{x:?}"))).chain(m.colors.iter().map(|x| format!("{x:?}"))).collect();
        s.sort_unstable();
        h.write(format!("{} {:?} {s:?}", m.file, m.shader).as_bytes());
    }
    println!("load hash: {} materials {:016x}", car.materials.len(), h.finish());
}

/// Read one car out of an archive. Nothing is written to disk.
pub fn load_from_package(
    pkg_path: &Path,
    car_id: &str,
    base: Option<&Path>,
) -> Result<Loaded, String> {
    load(&mut package_vfs(pkg_path, car_id, base)?)
}

/// The Vfs `load_from_package` reads from (kept by livery.rs for switching).
pub fn package_vfs(
    pkg_path: &Path,
    car_id: &str,
    base: Option<&Path>,
) -> Result<Vfs, String> {
    let pkg = crate::pkg::Package::open_whole(pkg_path)?;
    let id = car_id.to_lowercase();
    if id.starts_with("common") || !pkg.any_under(&format!("content\\cars\\{id}\\"), |k| k.contains("\\meshes\\") && k.ends_with(".mesh")) {
        return Err(format!("{car_id} is not in {}", pkg_path.display()));
    }
    let mut vfs = Vfs::package(pkg, car_id);
    vfs.over_loose(&format!("content/cars/{}/", car_id.to_lowercase()));
    if let Some(b) = base {
        if b != pkg_path {
            vfs.under(crate::pkg::Package::open(b)?);
        }
    }
    Ok(vfs)
}

pub fn load(vfs: &mut Vfs) -> Result<Loaded, String> {
    // ac1: an Assetto Corsa (2014) car folder is drawn from its kn5 (src/ac1)
    if let Some(dir) = vfs.ac1_car_dir() {
        return crate::ac1::car::load(vfs, &dir);
    }

    let mut laps = crate::perf::Laps::new();
    let mut blob: Vec<u8> = Vec::new();
    let mut meshes: Vec<MeshEntry> = Vec::new();
    let mut textures: Vec<TextureEntry> = Vec::new();
    let mut materials: Vec<MaterialEntry> = Vec::new();
    let mut tex_index: HashMap<String, usize> = HashMap::new();
    let mut unresolved: Vec<String> = Vec::new();

    let add = |blob: &mut Vec<u8>, data: &[u8]| -> [u64; 2] {
        let off = blob.len() as u64;
        blob.extend_from_slice(data);
        while blob.len() % 4 != 0 {
            blob.push(0);
        }
        [off, data.len() as u64]
    };

    // ---- meshes, and the skeleton that places the wheels ----
    let mut skeleton_bones: Vec<Bone> = Vec::new();
    let mut bone_index: HashMap<String, usize> = HashMap::new();
    let mut bone_owner: Vec<usize> = Vec::new();
    let mut attach_lods: Vec<(String, String, Lod)> = Vec::new();
    let mut wheel_pos: HashMap<String, [f32; 3]> = HashMap::new();
    let mut shared_materials: Vec<String> = Vec::new();
    let mut rim_lods: Vec<(String, Lod)> = Vec::new();
    // what was fitted where, for EVOVIEW_WHEEL_AUDIT
    let mut wheel_src: Vec<(String, String, [f32; 3])> = Vec::new();

    // What the game fits at each wheel, from the mech preset's .compatiblerim.
    // The older .rimmesh guess below is only for cars without one.
    let plan = wheel_plan(vfs);
    let (mut rim_files, mut tyre_files) = match &plan {
        Some(p) => {
            println!(
                "wheels: {} | rims {:?} | tyres {:?} | track {:?}",
                p.label,
                p.rims.iter().map(|r| r.as_deref().map(base_of)).collect::<Vec<_>>(),
                p.tyres.iter().map(|r| r.as_deref().map(base_of)).collect::<Vec<_>>(),
                p.track);
            let mut r: Vec<String> = Vec::new();
            for k in p.rims.iter().flatten() {
                if !r.contains(k) {
                    r.push(k.clone());
                }
            }
            (r, p.tyres.iter().flatten().cloned().collect())
        }
        None => rim_selection(vfs),
    };
    let planned_rims: Vec<String> = rim_files.iter().map(|k| base_of(k).to_lowercase()).collect();
    if rim_files.is_empty() || tyre_files.is_empty() {
        let refs = actor_refs(vfs);
        for r in &refs {
            let low = r.to_lowercase();
            if !low.ends_with(".mesh") {
                continue;
            }
            if low.contains("_rim_") && !low.contains("_rim_blur_") && rim_files.is_empty() {
                if let Some(k) = vfs.find(r, None) {
                    if !rim_files.contains(&k) {
                        rim_files.push(k);
                    }
                }
            } else if low.replace('\\', "/").contains("/tyres/") {
                if let Some(k) = vfs.find(r, None) {
                    if !tyre_files.contains(&k) {
                        tyre_files.push(k);
                    }
                }
            }
        }
    }
    // Parts the actor parents to a bone: the steering wheel and the number
    // plates. Keyed by file name, since the actor spells paths the package's
    // way and the plates live outside the car folder entirely.
    // Body kit and equipment the presets fit (parts.rs).
    let mech_preset = pick_mech_preset(vfs);
    let visual_preset = pick_visual_preset(vfs);
    let fs_parts = final_state(vfs).map(|f| f.parts).unwrap_or_default();
    let fitted = crate::parts::fitted_parts(vfs, mech_preset.as_deref(), visual_preset.as_deref(),
                                            &fs_parts);
    let mut stock_lods: Vec<(String, Lod)> = Vec::new();
    let mut attach: HashMap<String, String> = HashMap::new();
    let mut attach_files: Vec<String> = Vec::new();
    for (p, bone) in actor_attachments(vfs) {
        if bone.starts_with("WHEEL_") || bone.starts_with("TYRE_") {
            continue; // already placed, and rim styles are chosen elsewhere
        }
        let name = base_of(&p.replace('\\', "/"));
        attach.insert(name.to_lowercase(), bone);
        if let Some(k) = vfs.find(&p, None) {
            attach_files.push(k);
        }
    }

    let mut mesh_files = vfs.list("meshes", "mesh");
    for r in rim_files.iter().chain(attach_files.iter()) {
        if !mesh_files.contains(r) {
            mesh_files.push(r.clone());
        }
    }
    // ⚠ `_off` meshes are the NOT-FITTED state of a part - belt_off, net_off,
    // harness_off - and the actor lists them alongside the fitted version
    // rather than instead of it. Drawing both puts a slack belt through a
    // fastened one.
    // what happened to every mesh file considered (EVOVIEW_RENDER_AUDIT)
    let mut mesh_audit: Vec<(String, &'static str)> = Vec::new();
    // A mesh a .carpart names is optional equipment even when it sits in the
    // top-level meshes/ folder (the Caterham's track harness): drawn only
    // when a preset fits it (parts.rs), never wholesale with the body.
    let mut part_meshes: Vec<String> = Vec::new();
    for k in vfs.list_rec("presets", "carpart") {
        let d = vfs.read(&k);
        let mut refs = Vec::new();
        strings_under(&d, 0, d.len(), 0, &mut refs);
        for r in refs.iter().filter(|r| r.to_lowercase().ends_with(".mesh")) {
            if let Some(f) = vfs.find(r, None) {
                part_meshes.push(f);
            }
        }
    }
    mesh_files.retain(|k| {
        let opt = part_meshes.contains(k);
        if opt {
            mesh_audit.push((k.clone(), "skip: optional part (a .carpart's mesh, not fitted)"));
        }
        !opt
    });
    // a fitted part placed by parts.rs must not also load as stock geometry
    mesh_files.retain(|k| !fitted.iter().any(|p| &p.mesh == k));
    let fitted_files: Vec<String> = mesh_files.iter().map(|k| base_of(k)).collect();
    // ⚠ The actor names each base mesh's ROLE (CarActorData.BaseMeshes):
    // seatbelt / harness / safety net each come as an _on and an _off mesh,
    // and the file names do not pair up (belt_auto is harness_on next to
    // belt_off), so the name rule below missed ~65 cars and drew the slack
    // belt through the fastened one. With a driver in the seat the _on set
    // is fitted, with an empty seat the _off set.
    let roles = actor_base_meshes(vfs);
    let seated = crate::driver::setting().is_some();
    mesh_files.retain(|k| {
        let n = base_of(k);
        let keep = match roles.get(&n.to_lowercase()) {
            Some(r) if BASE_MESH_OFF.contains(r) => !seated,
            Some(r) if BASE_MESH_ON.contains(r) => seated,
            Some(_) => true,
            None => match n.strip_suffix("_off.mesh") {
                Some(stem) => !fitted_files.iter().any(|o| o == &format!("{stem}.mesh")),
                None => true,
            },
        };
        if !keep {
            mesh_audit.push((k.clone(), if seated { "skip: _off state (driver seated)" } else { "skip: _on state (empty seat)" }));
        }
        keep
    });
    // Wheels must come last: they are placed from the body's skeleton, so
    // every non-wheel mesh has to be read first.
    mesh_files.sort_by_key(|k| {
        let n = base_of(k);
        (n.contains("_rim"), n)
    });

    laps.lap("car: what is fitted");
    // read and decoded side by side, and of a car that is drawn by its first
    // LOD alone no more than that (a livery switch wants the files kept)
    let coarse = CAR_LODS.with(|c| c.get()) && crate::envc::var("EVOVIEW_CAR_LOD").map_or(true, |v| v != "0");
    let left_out = |name: &str| (name.contains("_rim") && name.contains("blur")) || name.contains("collider");
    let mut ahead: HashMap<String, (Option<Lod>, Vec<(f32, Lod)>)> = HashMap::new();
    if vfs.keep.is_none() {
        let keys: Vec<String> = mesh_files.iter().filter(|k| !left_out(&base_of(k))).cloned().collect();
        let files = if coarse { keys.iter().map(|k| (k.as_str(), 0, usize::MAX)).collect() } else { vfs.first_lods(&keys) };
        vfs.read_batch(&files, |i, b| (i, read_mesh(b), if coarse { read_mesh_lods(b) } else { Vec::new() }),
                       |(i, l, more)| { ahead.insert(keys[i].clone(), (l, more)); });
    }

    for key in &mesh_files.clone() {
        let name = base_of(key);
        // rim_blur is the spinning-wheel stand-in and overlays the real rim
        // ⚠ Match "blur" ANYWHERE, not "rim_blur": a car with wheel options
        // names the style in between (rim_ade_blur_static), and a blur mesh
        // that slips through is a smeared disc drawn over the real rim.
        if left_out(&name) {
            mesh_audit.push((key.clone(), if name.contains("collider") { "skip: collider" } else { "skip: rim blur" }));
            continue;
        }
        let (lod, more) = ahead.remove(key).unwrap_or_else(|| {
            let b = vfs.read(key);
            (read_mesh(&b), if coarse { read_mesh_lods(&b) } else { Vec::new() })
        });
        let mut lod = match lod {
            Some(l) => l,
            None => {
                mesh_audit.push((key.clone(), "SKIP: unreadable mesh"));
                continue;
            }
        };
        if lod.positions.is_empty() || lod.indices.is_empty() {
            mesh_audit.push((key.clone(), "SKIP: empty mesh"));
            continue;
        }
        // ⚠ Merge every mesh's skeleton into one table and rewrite that
        // mesh's bone indices to match. Taking the richest skeleton and
        // skinning everything against it left small meshes reading bones that
        // belong to something else. The merge also gathers bones that exist in
        // only one mesh - STEER_BASE lives in the interior, never the body -
        // which is what the attachment pass below needs.
        let map = merge_bones(&mut skeleton_bones, &mut bone_index, &mut bone_owner,
                              &lod.bones);
        if !lod.bone_idx.is_empty() {
            remap_bone_idx(&mut lod.bone_idx, &map);
        }
        // Parts the actor hangs off a bone are authored at the origin, and the
        // bone may come from a mesh not read yet, so place them in a second
        // pass once the whole skeleton is known.
        if let Some(bone) = attach.get(&name.to_lowercase()) {
            mesh_audit.push((key.clone(), "attachment"));
            attach_lods.push((name.clone(), bone.clone(), lod));
            continue;
        }
        // ⚠ Wheels are authored at the origin and placed by bone WHEEL_xx.
        // A rim mesh only exists per style and often only for the front pair,
        // so it is handled in a second pass below rather than here.
        if corner_of(&name).is_some() || planned_rims.contains(&name.to_lowercase()) {
            mesh_audit.push((key.clone(), "rim"));
            rim_lods.push((name.clone(), lod));
            continue;
        }
        // held back until the whole skeleton is known: a replacement part
        // hides stock geometry by bone (see parts.rs)
        mesh_audit.push((key.clone(), "stock"));
        let lod0_len = lod.indices.len();
        stock_lods.push((name.clone(), lod));
        // the coarser LODs (CAR_LODS), skinned to the same bones by name; a
        // LOD naming a bone LOD0 does not have is left out
        if coarse {
            // a LOD that keeps over 40% of the last kept one's triangles
            // costs its memory for little (an M4 GT3's body LOD1 is 54% of
            // LOD0): skipped, the finer one draws on to the next
            let mut last = lod0_len;
            for (k, (dist, mut l)) in more.into_iter().enumerate().skip(1) {
                if l.positions.is_empty() || l.indices.is_empty() || dist <= 0.0 || l.indices.len() * 5 > last * 2 {
                    continue;
                }
                last = l.indices.len();
                let map: Option<Vec<u32>> = l.bones.iter().map(|b| bone_index.get(&b.name).map(|&g| g as u32)).collect();
                let Some(map) = map else { continue };
                if !l.bone_idx.is_empty() {
                    remap_bone_idx(&mut l.bone_idx, &map);
                }
                stock_lods.push((format!("{name}@lod{k}@{dist}"), l));
            }
        }
    }

    laps.lap("car: meshes");
    // ---- wheels ----------------------------------------------------------
    // Corners come from the SKELETON, not from which rim files happen to
    // exist: a car whose .rimmesh names only the front pair still has four
    // WHEEL_xx bones, and deriving corners from the files leaves it on two
    // wheels. The same-side front rim is reused where a rear one is missing.
    let skel_now = Skeleton::build(skeleton_bones.clone());

    // ---- stock meshes, minus what the fitted parts replace -----------------
    let bone_names: Vec<String> = skel_now.bones.iter().map(|b| b.name.clone()).collect();
    let bone_parents: Vec<Option<usize>> = skel_now.bones.iter().map(|b| b.parent).collect();
    let hidden = crate::parts::hidden_bones(&fitted, &bone_names, &bone_parents);
    let mut hidden_tris: Vec<(String, usize)> = Vec::new();
    for (name, mut lod) in stock_lods {
        let n = crate::parts::hide_triangles(&mut lod.indices, &mut lod.batches, &lod.bone_idx,
                                             &lod.bone_wgt, &hidden);
        if n > 0 {
            lod.batches.retain(|b| b.count > 0);
            hidden_tris.push((name.clone(), n));
        }
        let verts = lod.positions.len() / 12;
        // unskinned stock geometry rides on the body, so it rolls and pitches
        // with it in drive mode
        if lod.bone_idx.is_empty() || lod.bone_wgt.is_empty() {
            let root = skel_now.index.get("CAR_BODY").copied().unwrap_or(0);
            let (i, w) = rigid_skin(verts, root);
            lod.bone_idx = i;
            lod.bone_wgt = w;
        }
        meshes.push(MeshEntry {
            name: name.clone(),
            vertices: verts as u32,
            batches: lod.batches.clone(),
            positions: Some(add(&mut blob, &lod.positions)),
            normals: Some(add(&mut blob, &lod.normals)),
            uvs: Some(add(&mut blob, &lod.uvs)),
            tangents: Some(add(&mut blob, &lod.tangents)),
            bone_idx: (!lod.bone_idx.is_empty()).then(|| add(&mut blob, &lod.bone_idx)),
            bone_wgt: (!lod.bone_wgt.is_empty()).then(|| add(&mut blob, &lod.bone_wgt)),
            indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
            xforms: Vec::new(),
            facing: lod.facing,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: None,
            uv1: None,
            others: None,
        });
    }
    if !fitted.is_empty() {
        println!("parts: {} fitted, {} stock triangles replaced", fitted.len(),
                 hidden_tris.iter().map(|h| h.1).sum::<usize>());
    }

    // ---- parts the actor parents to a bone --------------------------------
    // ⚠ Full transform, not just the translation used for rims. A steering
    // wheel is raked back and a number plate is raked with the bodywork;
    // translating alone lays them flat.
    for (name, bone, proto) in &attach_lods {
        let Some(&bi) = skel_now.index.get(bone.as_str()) else {
            eprintln!("attachment {name}: no bone {bone}");
            continue;
        };
        // a replacement part on this bone (a Nardi wheel on STEER_BASE)
        // takes the actor's own attachment's place
        if hidden[bi] {
            println!("attachment {name}: replaced by a fitted part on {bone}");
            continue;
        }
        let mut lod = clone_lod(proto);
        transform_lod(&mut lod, &skel_now.bind[bi]);
        let (lo, hi) = bounds(&lod.positions);
        println!(
            "attached {name} -> {bone} at ({:.2}, {:.2}, {:.2})",
            (lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0);
        let verts = lod.positions.len() / 12;
        let (bidx, bwgt) = rigid_skin(verts, bi);
        meshes.push(MeshEntry {
            name: name.clone(),
            vertices: verts as u32,
            batches: lod.batches.clone(),
            positions: Some(add(&mut blob, &lod.positions)),
            normals: Some(add(&mut blob, &lod.normals)),
            uvs: Some(add(&mut blob, &lod.uvs)),
            tangents: Some(add(&mut blob, &lod.tangents)),
            bone_idx: Some(add(&mut blob, &bidx)),
            bone_wgt: Some(add(&mut blob, &bwgt)),
            indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
            xforms: Vec::new(),
            facing: lod.facing,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: None,
            uv1: None,
            others: None,
        });
    }

    // ---- parts the presets fit (body kit, brakes, cockpit equipment) -------
    // ⚠ meshes/parts/, kouki/, sports/ ... are alternative equipment and are
    // never loaded wholesale; only what the mech preset FORCES (field 10) and
    // the visual preset's part_states are drawn, each in its attachment
    // bone's frame. The stock geometry a replacement part takes the place of
    // was dropped above. Skinned rigidly to that bone so a door trim swings
    // with its door.
    let mut parts_drawn: Vec<(String, String, bool)> = Vec::new();
    for p in &fitted {
        let Some(&bi) = skel_now.index.get(p.bone.as_str()) else {
            eprintln!("part {}: no bone {}", base_of(&p.mesh), p.bone);
            continue;
        };
        let bytes = vfs.read(&p.mesh);
        let Some(mut lod) = read_mesh(&bytes) else { continue };
        if lod.positions.is_empty() || lod.indices.is_empty() {
            continue;
        }
        let m = mat_mul(&p.local, &skel_now.bind[bi]);
        transform_lod(&mut lod, &m);
        if let Some(dk) = &p.design {
            let db = vfs.read(dk);
            let slots = read_design(&db);
            for b in lod.batches.iter_mut() {
                if let Some(s) = slots.iter().find(|s| s.id.eq_ignore_ascii_case(&b.name)
                    && !s.material.is_empty()) {
                    b.material = s.material.clone();
                }
            }
        }
        for b in &lod.batches {
            if !b.material.is_empty() {
                shared_materials.push(b.material.clone());
            }
        }
        let verts = lod.positions.len() / 12;
        let mut bidx = Vec::with_capacity(verts * 16);
        let mut bwgt = Vec::with_capacity(verts * 16);
        for _ in 0..verts {
            for k in 0..4 {
                bidx.extend_from_slice(&(if k == 0 { bi as f32 } else { 0.0 }).to_le_bytes());
                bwgt.extend_from_slice(&(if k == 0 { 1.0f32 } else { 0.0 }).to_le_bytes());
            }
        }
        println!("part {} -> {} ({})", base_of(&p.mesh), p.bone,
                 if p.additive { "additive" } else { "replacement" });
        parts_drawn.push((base_of(&p.mesh), p.bone.clone(), p.additive));
        meshes.push(MeshEntry {
            name: format!("part_{}", base_of(&p.mesh)),
            vertices: verts as u32,
            batches: lod.batches.clone(),
            positions: Some(add(&mut blob, &lod.positions)),
            normals: Some(add(&mut blob, &lod.normals)),
            uvs: Some(add(&mut blob, &lod.uvs)),
            tangents: Some(add(&mut blob, &lod.tangents)),
            bone_idx: Some(add(&mut blob, &bidx)),
            bone_wgt: Some(add(&mut blob, &bwgt)),
            indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
            xforms: Vec::new(),
            facing: lod.facing,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: None,
            uv1: None,
            others: None,
        });
    }
    if crate::envc::var_os("EVOVIEW_PARTS_AUDIT").is_some() {
        let hid: Vec<&str> = bone_names.iter().zip(&hidden).filter(|(_, h)| **h)
            .map(|(n, _)| n.as_str()).collect();
        println!("PARTS_AUDIT {}", serde_json::json!({
            "mech": mech_preset.as_deref().map(base_of),
            "visual": visual_preset.as_deref().map(base_of),
            "parts": parts_drawn.iter().map(|(m, b, a)| serde_json::json!(
                {"mesh": m, "bone": b, "additive": a})).collect::<Vec<_>>(),
            "hidden_bones": hid,
            "hidden_tris": hidden_tris,
        }));
    }

    // Bone transforms the tyres are placed with, per corner.
    let mut tyre_xf: HashMap<String, [f32; 16]> = HashMap::new();
    for (ci, corner) in ["LF", "RF", "LR", "RR"].into_iter().enumerate() {
        let Some(&bi) = skel_now.index.get(&format!("WHEEL_{corner}")) else { continue };
        let mut w = skel_now.bind[bi];
        // .compatiblerim track offset (spacers / wheel offset), outboard
        let off = plan.as_ref().map(|p| p.track[ci / 2]).unwrap_or(0.0);
        let out = if w[12] < 0.0 { -off } else { off };
        w[12] += out;
        let t = [w[12], w[13], w[14]];
        wheel_pos.insert(corner.to_string(), t);
        let mut tx = skel_now.index.get(&format!("TYRE_{corner}"))
            .map(|&i| skel_now.bind[i]).unwrap_or(w);
        if skel_now.index.contains_key(&format!("TYRE_{corner}")) {
            tx[12] += out;
        }
        tyre_xf.insert(corner.to_string(), tx);

        let side = &corner[0..1];
        let planned = plan.as_ref().and_then(|p| p.rims[ci].as_deref())
            .map(|k| base_of(k).to_lowercase());
        let src = planned
            .and_then(|want| rim_lods.iter().find(|(n, _)| n.to_lowercase() == want))
            .or_else(|| rim_lods.iter().find(|(n, _)| corner_of(n).as_deref() == Some(corner)))
            .or_else(|| {
                rim_lods.iter().find(|(n, _)| {
                    corner_of(n).map(|c| c.starts_with(side)).unwrap_or(false)
                })
            })
            .or_else(|| rim_lods.first());
        let Some((src_name, proto)) = src else { continue };
        wheel_src.push((format!("rim_{corner}"), src_name.clone(), t));
        let mut lod = clone_lod(proto);
        // ⚠ Never re-centre. The rim is authored at the ORIGIN, and its own
        // centre is not the wheel centre - it carries the hub and brake face
        // offset inboard. Re-centring on the bounding box pushes the rim into
        // the tyre and leaves it sitting as a small disc inside the wheel.
        // The bone's full transform carries the camber (3 deg on the F1 cars).
        transform_lod(&mut lod, &w);
        let verts = lod.positions.len() / 12;
        let (bidx, bwgt) = rigid_skin(verts, bi);
        meshes.push(MeshEntry {
            name: format!("rim_{corner}"),
            vertices: verts as u32,
            batches: lod.batches.clone(),
            positions: Some(add(&mut blob, &lod.positions)),
            normals: Some(add(&mut blob, &lod.normals)),
            uvs: Some(add(&mut blob, &lod.uvs)),
            tangents: Some(add(&mut blob, &lod.tangents)),
            bone_idx: Some(add(&mut blob, &bidx)),
            bone_wgt: Some(add(&mut blob, &bwgt)),
            indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
            xforms: Vec::new(),
            facing: lod.facing,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: None,
            uv1: None,
            others: None,
        });
        // The motion-blur rim (effects): <car>_rim_blur_<corner>, placed like
        // the rim. Its materials (VehicleRim, InverseVelocity 0) stay
        // invisible until the wheel spins (shader rim_visible), so a parked
        // car draws exactly what it did before.
        // ⚠ Opt-in (EVOVIEW_RIM_BLUR=1): the blur materials take their colour
        // from a constant Red splat layer and their alpha from the per-layer
        // Red/Green/Blue_OpacityMap, which material.rs does not read yet - they
        // render as a solid silver disc.
        let blur_name = src_name.to_lowercase().replacen("_rim_", "_rim_blur_", 1);
        if blur_name != src_name.to_lowercase() && crate::envc::var("EVOVIEW_RIM_BLUR").map_or(false, |v| v == "1") {
            if let Some(k) = vfs.find(&blur_name, None) {
                let bb = vfs.read(&k);
                if let Some(mut bl) = read_mesh(&bb) {
                    transform_lod(&mut bl, &w);
                    let verts = bl.positions.len() / 12;
                    meshes.push(MeshEntry {
                        name: format!("rimblur_{corner}"),
                        vertices: verts as u32,
                        batches: bl.batches.clone(),
                        positions: Some(add(&mut blob, &bl.positions)),
                        normals: Some(add(&mut blob, &bl.normals)),
                        uvs: Some(add(&mut blob, &bl.uvs)),
                        tangents: Some(add(&mut blob, &bl.tangents)),
                        bone_idx: None,
                        bone_wgt: None,
                        indices: Some(add(&mut blob, bytemuck::cast_slice(&bl.indices))),
                        xforms: Vec::new(),
                        facing: bl.facing,
                        lod: None,
                        lod_fade: [0.0; 4],
                        shadow_mesh: None,
                        colors: None,
                        uv1: None,
                        others: None,
                    });
                }
            }
        }
    }

    // ---- the rim design: which material each rim batch wears ----
    // ⚠ A design slot replaces a material by the BATCH NAME it is fitted to
    // (slot "EXT_RIM" -> every batch named EXT_RIM), not by material file
    // name. Rim styles keep their own materials (EXT_RIM_2, EXT_RIM_MG...),
    // so the old name-only override never reached them: the RS3's black
    // pack, the 296's two-tone and the STO's magnesium rims all stayed on
    // their style's default finish.
    if let Some(dk) = fitted_rim_design(vfs) {
        let enabled = preset_enabled_options(vfs);
        let db = vfs.read(&dk);
        let slots = read_design(&db);
        for me in meshes.iter_mut().filter(|m| m.name.starts_with("rim_")) {
            for b in me.batches.iter_mut() {
                // an optional slot (a logo option...) only when the preset turns it on
                let Some(slot) = slots.iter().find(|s| s.id.eq_ignore_ascii_case(&b.name)
                    && !s.material.is_empty()
                    && (!s.optional || enabled.contains(&base_name_lower(&s.material))))
                else { continue };
                if norm_mat_path(&slot.material) != norm_mat_path(&b.material) {
                    b.material = slot.material.clone();
                    shared_materials.push(slot.material.clone());
                }
            }
        }
    }
    // ---- the body's designs, likewise ----
    // Those with a material in skins/ go by design_overrides. ⚠ One elsewhere
    // was not fitted at all: the drift Supra's EXT_SKIN is a material of its
    // own, painted by the preset, and its mirrors and doors kept the standard
    // one's red.
    let rim = fitted_rim_design(vfs);
    let designs: Vec<String> = default_designs(vfs).into_iter().filter(|d| Some(d) != rim.as_ref()).collect();
    if !designs.is_empty() {
        let enabled = preset_enabled_options(vfs);
        for dk in designs {
            let slots = read_design(&vfs.read(&dk));
            let mut swapped: Vec<(String, String)> = Vec::new();
            for b in meshes.iter_mut().flat_map(|m| m.batches.iter_mut()) {
                let Some(slot) = slots.iter().find(|s| s.id.eq_ignore_ascii_case(&b.name)
                    && !s.material.is_empty()
                    && !norm_mat_path(&s.material).contains("/skins/")
                    && (!s.optional || enabled.contains(&base_name_lower(&s.material))))
                else { continue };
                if norm_mat_path(&slot.material) != norm_mat_path(&b.material) && vfs.find(&slot.material, None).is_some() {
                    swapped.push((format!("{} {}", b.name, base_name_lower(&b.material)), slot.material.clone()));
                    b.material = slot.material.clone();
                }
            }
            swapped.sort();
            swapped.dedup();
            for (from, to) in swapped {
                println!("design material: {from} -> {}", base_name_lower(&to));
                shared_materials.push(to);
            }
        }
    }

    // ---- tyres: shared geometry, placed on the same wheel bones ----
    let chosen_tyres = if let Some(p) = plan.as_ref().filter(|p| p.tyres.iter().any(|t| t.is_some())) {
        Some((p.tyres[0].clone().or_else(|| p.tyres[1].clone()),
              p.tyres[1].clone().or_else(|| p.tyres[0].clone())))
    } else if tyre_files.is_empty() {
        tyre_meshes(vfs)
    } else {
        Some((
            tyre_files.first().cloned(),
            tyre_files.get(1).or_else(|| tyre_files.first()).cloned(),
        ))
    };
    // each corner's tyre for the drawn flex (tyreflex.rs), and the tyre
    // material whose FlexMask it samples
    let mut flex_corners: [Option<crate::tyreflex::Corner>; 4] = [None; 4];
    let mut flex_mat: Option<String> = None;
    if let Some((front, rear)) = chosen_tyres {
        // (in corner order: wheel_pos is a HashMap, and walked as it comes
        // the four tyre meshes changed places in the mesh list run to run)
        let mut corners: Vec<(&String, &[f32; 3])> = wheel_pos.iter().collect();
        corners.sort_by(|a, b| a.0.cmp(b.0));
        for (corner, pos) in corners {
            let src = if corner.ends_with('R') { &rear } else { &front };
            let Some(src) = src.clone() else { continue };
            let tb = vfs.read(&src);
            let Some(mut lod) = read_mesh(&tb) else { continue };
            wheel_src.push((format!("tyre_{corner}"), base_of(&src), *pos));
            // ⚠ Turn, don't mirror. One tyre mesh serves all four corners and
            // only its +X sidewall carries the branding (the -X half of the
            // texture is the plain inner wall). On the right-hand side that
            // face has to point outward, so the tyre is turned 180 degrees
            // about the vertical axis. A mirror in X gets the face out too but
            // flips handedness: the sidewall lettering read backwards.
            use glam::Vec3;
            // the raw mesh's centre and u offset (tyreflex.rs), before placing
            let floats = |b: &[u8]| -> Vec<f32> { b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect() };
            let raw = floats(&lod.positions);
            let u_off = crate::tyreflex::u_offset(&raw, &floats(&lod.uvs));
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for v in raw.chunks_exact(3) {
                lo = lo.min(Vec3::new(v[0], v[1], v[2]));
                hi = hi.max(Vec3::new(v[0], v[1], v[2]));
            }
            let turned = pos[0] < 0.0;
            if turned {
                turn_about_y(&mut lod);
            }
            let turn = |v: Vec3| if turned { Vec3::new(-v.x, v.y, -v.z) } else { v };
            let raw_c = turn((lo + hi) * 0.5);
            let (fc, fa) = match tyre_xf.get(corner) {
                Some(m) => {
                    transform_lod(&mut lod, m);
                    let mm = glam::Mat4::from_cols_array(m);
                    (mm.transform_point3(raw_c), mm.transform_vector3(turn(Vec3::X)).normalize_or_zero())
                }
                None => {
                    place_tyre(&mut lod, *pos, false);
                    (Vec3::from(*pos), turn(Vec3::X))
                }
            };
            for b in &lod.batches {
                if !b.material.is_empty() {
                    shared_materials.push(b.material.clone());
                }
            }
            let verts = lod.positions.len() / 12;
            let tb = skel_now.index.get(&format!("TYRE_{corner}"))
                .or_else(|| skel_now.index.get(&format!("WHEEL_{corner}")));
            let mut skin = tb.map(|&b| rigid_skin(verts, b));
            // tagged for the drawn flex: bone index lane 3 = TAG + corner,
            // weight 0 (tyreflex.rs; skinning skips it)
            let ci = crate::carrig::CORNERS.iter().position(|c| c == corner);
            if let (Some(s), Some(ci)) = (skin.as_mut(), ci) {
                if tb.is_some_and(|&b| b < crate::render::MAX_BONES) {
                    for v in 0..verts {
                        s.0[v * 16 + 12..v * 16 + 16].copy_from_slice(&(crate::tyreflex::TAG + ci as f32).to_le_bytes());
                    }
                    flex_corners[ci] = Some(crate::tyreflex::Corner { centre: fc, axle: fa, u_off });
                    if flex_mat.is_none() {
                        flex_mat = lod.batches.iter().map(|b| b.material.clone()).find(|m| !m.is_empty());
                    }
                }
            }
            meshes.push(MeshEntry {
                name: format!("tyre_{corner}"),
                vertices: verts as u32,
                batches: lod.batches.clone(),
                positions: Some(add(&mut blob, &lod.positions)),
                normals: Some(add(&mut blob, &lod.normals)),
                uvs: Some(add(&mut blob, &lod.uvs)),
                tangents: Some(add(&mut blob, &lod.tangents)),
                bone_idx: skin.as_ref().map(|s| add(&mut blob, &s.0)),
                bone_wgt: skin.as_ref().map(|s| add(&mut blob, &s.1)),
                indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
                xforms: Vec::new(),
                facing: lod.facing,
                lod: None,
                lod_fade: [0.0; 4],
                shadow_mesh: None,
                colors: None,
                uv1: None,
                others: None,
            });
        }
    }

    laps.lap("car: parts, wheels");
    // ---- the driver, seated and posed (driver.rs) ----
    // Its rig joins the car skeleton (bones `drv:*`) so carrig.rs can steer,
    // pedal and shift it; past MAX_BONES it stays baked and static.
    let (driver_parts, rig) = crate::driver::load(vfs);
    let rig_off = skeleton_bones.len();
    let rig_fits = !rig.is_empty() && rig_off + rig.len() <= crate::render::MAX_BONES;
    if !rig.is_empty() && !rig_fits {
        println!("driver: rig of {} bones does not fit beside {} car bones; driver stays static",
                 rig.len(), rig_off);
    }
    if rig_fits {
        for b in &rig {
            skeleton_bones.push(Bone {
                name: b.name.clone(),
                parent: b.parent.map(|p| p + rig_off),
                local: b.local,
            });
        }
    }
    for (name, mut lod) in driver_parts {
        if rig_fits {
            for c in lod.bone_idx.chunks_exact_mut(4) {
                let v = f32::from_le_bytes(c.try_into().unwrap()) + rig_off as f32;
                c.copy_from_slice(&v.to_le_bytes());
            }
        } else {
            lod.bone_idx.clear();
            lod.bone_wgt.clear();
        }
        for b in &lod.batches {
            if !b.material.is_empty() {
                shared_materials.push(b.material.clone());
            }
        }
        let verts = lod.positions.len() / 12;
        meshes.push(MeshEntry {
            name,
            vertices: verts as u32,
            batches: lod.batches.clone(),
            positions: Some(add(&mut blob, &lod.positions)),
            normals: Some(add(&mut blob, &lod.normals)),
            uvs: Some(add(&mut blob, &lod.uvs)),
            tangents: Some(add(&mut blob, &lod.tangents)),
            bone_idx: (!lod.bone_idx.is_empty()).then(|| add(&mut blob, &lod.bone_idx)),
            bone_wgt: (!lod.bone_wgt.is_empty()).then(|| add(&mut blob, &lod.bone_wgt)),
            indices: Some(add(&mut blob, bytemuck::cast_slice(&lod.indices))),
            xforms: Vec::new(),
            facing: lod.facing,
            lod: None,
            lod_fade: [0.0; 4],
            shadow_mesh: None,
            colors: None,
            uv1: None,
            others: None,
        });
    }

    laps.lap("car: driver");
    // ---- materials ----
    let mut mat_paths = vfs.list_rec("materials", "material");
    // livery materials replace the car's own, so they must come last
    let overrides = design_overrides(vfs);
    let mut override_slot: HashMap<String, String> = HashMap::new();
    for (slot_id, p) in &overrides {
        override_slot.insert(p.clone(), slot_id.clone());
        mat_paths.push(p.clone());
    }
    // A liveried race car takes its colour from a replacement material, not a
    // paint file, so "no paint" is only a problem when there is no livery
    // either.
    println!("liveries: {}", overrides.len());
    for r in &shared_materials.clone() {
        if let Some(p) = vfs.find(r, None) {
            if !mat_paths.contains(&p) {
                mat_paths.push(p);
            }
        }
    }
    let tyre_maps = tyre_textures(vfs);

    // The seated driver's maps load one mip down: they are 2-4K authored for
    // the game's cockpit camera, and full size they cost ~150 MB of VRAM for
    // a figure that fills a few hundred pixels of any view this has.
    let lod = CAR_TEX_SKIP.load(std::sync::atomic::Ordering::Relaxed);
    let drv_skip = |p: &str| -> u32 {
        lod + if crate::material::is_driver(&norm_mat_path(p)) { 1 } else { 0 }
    };
    let (drv_paths, car_paths): (Vec<String>, Vec<String>) =
        mat_paths.iter().cloned().partition(|p| drv_skip(p) == lod + 1);
    laps.lap("car: material list");
    let keys = material_texture_keys(vfs, &car_paths);
    let mut bytes = vfs.prefetch_textures(&keys, lod);
    let keys = material_texture_keys(vfs, &drv_paths);
    bytes += vfs.prefetch_textures(&keys, lod + 1);
    laps.lap("car: textures");
    // with room for what comes after the materials' textures (the effects',
    // decals, numbers: tens of MB): at exactly `bytes` the first of those
    // doubled the blob - 1064 MB allocated, and 532 copied, for a GT3's 571
    blob.reserve(bytes + bytes / 4 + (32 << 20));
    for path in &mat_paths.clone() {
        let skip = drv_skip(path);
        let mb = vfs.read(path);
        let Some(mut m) = read_material_vfs(vfs, &mb, &base_of(path)) else { continue };
        if let Some(slot) = override_slot.get(path) {
            m.file = format!("{slot}.material");
        }
        if m.shader.as_deref().map(|s| s.eq_ignore_ascii_case("VehicleTyre")).unwrap_or(false) {
            for (k, v) in &tyre_maps {
                m.slots.insert(k.clone(), v.clone());
            }
        }
        let mut resolved: HashMap<String, usize> = HashMap::new();
        for (slot, reference) in &slots_in_order(&m.slots) {
            if editor_placeholder(slot, reference, m.shader.as_deref()) {
                continue;
            }
            let near = parent_of(path).to_string();
            let Some(found) = vfs.find(reference, Some(&near)) else {
                // a slot that does not resolve leaves the material sampling a
                // flat white texture, which reads as "untextured"
                unresolved.push(format!("{}:{}", base_of(path), slot));
                continue;
            };
            let idx = if let Some(&i) = tex_index.get(&found) {
                i
            } else {
                let Some(t) = vfs.texture(&found, skip) else { continue };
                if crate::envc::var_os("EVOVIEW_TEX_LOG").is_some() {
                    println!("car texture {:5}x{:<5} fmt {:2} {} {}", t.width, t.height, t.format, slot, found);
                }
                let name = base_of(&found).replace(".texture", "");
                let data = vfs.elsewhere(&found, skip, &t).unwrap_or_else(|| add(&mut blob, &t.data));
                textures.push(TextureEntry {
                    name,
                    format: t.format,
                    width: t.width,
                    height: t.height,
                    levels: t.levels, srgb: t.srgb,
                    data,
                });
                let i = textures.len() - 1;
                tex_index.insert(found.clone(), i);
                i
            };
            resolved.insert(slot.clone(), idx);
        }
        materials.push(MaterialEntry {
            file: m.file,
            path: norm_mat_path(path),
            shader: m.shader,
            slots: resolved,
            params: m.params,
            colors: m.colors.into_iter().collect(),
        });
    }
    // ⚠ A livery REPLACES a car material by NAME (it is renamed to the slot
    // id above). Lookup resolves by full path first, so the original's path
    // still won and every livery was silently dropped - the F2004 came out
    // plain red. Unregister the path of any material a livery overrides, so
    // its batches fall through to the name, which the livery owns.
    let overridden: std::collections::HashSet<String> = override_slot
        .values()
        .map(|s| s.to_lowercase())
        .collect();
    for me in materials.iter_mut() {
        let key = me.file.trim_end_matches(".material").to_lowercase();
        if overridden.contains(&key) && !override_slot.contains_key(&me.path)
            && !override_slot.keys().any(|k| norm_mat_path(k) == me.path)
        {
            me.path.clear();
        }
    }

    // ⚠ Some batches reference materials that live OUTSIDE the car - the
    // mirrors are in common_assets/materials. Resolve whatever is still
    // missing rather than leaving it on the fallback.
    let have: std::collections::HashSet<String> = materials
        .iter()
        .map(|m| m.file.to_lowercase().replace(".material", ""))
        .collect();
    let mut missing: Vec<String> = meshes
        .iter()
        .flat_map(|m| m.batches.iter())
        .map(|b| b.material.clone())
        .filter(|r| {
            let base = r
                .rsplit(['\\', '/'])
                .next()
                .unwrap_or(r)
                .to_lowercase()
                .replace(".material", "");
            !base.is_empty() && !have.contains(&base)
        })
        .collect();
    missing.sort();
    missing.dedup();
    for r in missing {
        let Some(key) = vfs.find(&r, None) else { continue };
        let mb = vfs.read(&key);
        let Some(m) = read_material_vfs(vfs, &mb, &base_of(&key)) else { continue };
        let mut resolved: HashMap<String, usize> = HashMap::new();
        for (slot, reference) in &slots_in_order(&m.slots) {
            // (a car built from another's parts - the Golf R's cabin is the
            // GTI's - gets all of them here: without this the checkerboard)
            if editor_placeholder(slot, reference, m.shader.as_deref()) {
                continue;
            }
            let near = parent_of(&key).to_string();
            let Some(found) = vfs.find(reference, Some(&near)) else { continue };
            let idx = if let Some(&i) = tex_index.get(&found) {
                i
            } else {
                let Some(t) = vfs.texture(&found, CAR_TEX_SKIP.load(std::sync::atomic::Ordering::Relaxed)) else { continue };
                let name = base_of(&found).replace(".texture", "");
                let data = vfs.elsewhere(&found, CAR_TEX_SKIP.load(std::sync::atomic::Ordering::Relaxed), &t).unwrap_or_else(|| add(&mut blob, &t.data));
                textures.push(TextureEntry {
                    name, format: t.format, width: t.width, height: t.height,
                    levels: t.levels, srgb: t.srgb, data,
                });
                let i = textures.len() - 1;
                tex_index.insert(found.clone(), i);
                i
            };
            resolved.insert(slot.clone(), idx);
        }
        materials.push(MaterialEntry {
            file: m.file, path: norm_mat_path(&key), shader: m.shader,
            slots: resolved,
            params: m.params, colors: m.colors.into_iter().collect(),
        });
    }

    if !unresolved.is_empty() {
        println!("unresolved textures: {} slot(s)", unresolved.len());
        let mut u = unresolved.clone();
        u.truncate(14);
        println!("  {}", u.join(", "));
    }
    laps.lap("car: materials");
    apply_paints(vfs, &mut materials);
    add_contact_decals(vfs, &wheel_pos, &mut meshes, &mut textures, &mut materials, &mut blob);
    // race numbers, projected onto the bodywork (numbers.rs)
    crate::numbers::add(vfs, &skel_now.index, &skel_now.bind, &mut meshes, &mut textures, &mut materials, &mut blob);
    laps.lap("car: paints, decals, numbers");
    // the shared windshield rain maps (rain.rs)
    let mut rain_tex = [None; 3];
    for (i, n) in ["rain_drop_mask", "rain_drop_alpha", "rain_drop_nm"].iter().enumerate() {
        let Some(found) = vfs.find(&format!("content/cars/common_assets/rain/{n}.texture"), None) else { continue };
        let hdr = vfs.read(&found);
        let mips = vfs.read(&mips_key(&found));
        let Some(t) = read_texture(&hdr, &mips) else { continue };
        // ⚠ the mask and alpha are format 27: single-channel BC4, which reads
        // as BC1 noise (the contact-shadow trap, contact.rs)
        let format = if t.format == "bc1" && i < 2 { "bc4".to_string() } else { t.format };
        let data = add(&mut blob, &t.data);
        textures.push(TextureEntry { name: n.to_string(), format, width: t.width, height: t.height, levels: t.levels, srgb: t.srgb, data });
        rain_tex[i] = Some(textures.len() - 1);
    }
    // the side windows' streak maps (Rain_RS*), decoded and packed
    let mut streak_tex = |n: &str| -> Option<Tex> {
        let found = vfs.find(&format!("content/cars/common_assets/rain/{n}.texture"), None)?;
        let hdr = vfs.read(&found);
        let mips = vfs.read(&mips_key(&found));
        read_texture(&hdr, &mips)
    };
    let flows = ["vertical", "diagonal", "horizontal"];
    let masks: Vec<Tex> = flows.iter().filter_map(|f| streak_tex(&format!("side_rain_flow{f}_mask"))).collect();
    let nms: Vec<Tex> = flows.iter().filter_map(|f| streak_tex(&format!("side_rain_flow{f}_nm"))).collect();
    let rain_streaks = crate::rain::pack_streaks(&masks, &nms).map(std::sync::Arc::new);

    laps.lap("car: rain maps");
    // ---- animations ----
    let mut anim_keys = vfs.list_rec("animations", "animation");
    if anim_keys.is_empty() {
        let refs = actor_refs(vfs);
        for r in &refs {
            if r.to_lowercase().ends_with(".animation") {
                if let Some(k) = vfs.find(r, None) {
                    if !anim_keys.contains(&k) {
                        anim_keys.push(k);
                    }
                }
            }
        }
        anim_keys.sort();
    }
    let animations: Vec<Animation> = anim_keys
        .iter()
        .filter_map(|k| {
            let b = vfs.read(k);
            read_animation(&b, base_of(k).trim_end_matches(".animation"))
        })
        .collect();
    // ⚠ A door is TWO animations. `<car>_ext_door_l` swings DOOR_L on the body
    // and `<car>_int_door_l` swings DOOR_L_1 on the interior - different files,
    // different bone names, one physical door. Playing either alone opens the
    // outer skin and leaves the trim panel hanging in the doorway. Fold each
    // ext/int pair into one animation so a single key moves the whole door.
    let mut merged: Vec<Animation> = Vec::new();
    let mut by_part: HashMap<String, usize> = HashMap::new();
    for a in animations {
        let part = a.name.replace("_ext_", "_").replace("_int_", "_");
        match by_part.get(&part) {
            Some(&i) => {
                let m = &mut merged[i];
                m.frames = m.frames.max(a.frames);
                m.tracks.extend(a.tracks);
            }
            None => {
                by_part.insert(part.clone(), merged.len());
                merged.push(Animation { name: part, ..a });
            }
        }
    }
    let mut animations = merged;
    animations.sort_by(|a, b| a.name.cmp(&b.name));

    if crate::envc::var_os("EVOVIEW_WHEEL_AUDIT").is_some() {
        wheel_audit(&wheel_src, &meshes, &materials, &textures, &tyre_maps);
    }
    laps.lap("car: animations");
    let mut skeleton = Skeleton::build(skeleton_bones);
    let rig = crate::carrig::Rig::build(vfs, &skeleton, &meshes, &blob);
    skeleton.rig = Some(Box::new(rig));
    laps.lap("car: rig");
    // lights, LEDs, displays, particles (fxdata.rs) - adds its textures
    let mut fx = crate::fxdata::load(vfs, &wheel_pos, &mut blob, &mut textures, &mut tex_index);
    if let Some(f) = fx.as_mut() {
        f.unresolved = unresolved.clone();
    }
    laps.lap("car: effects");
    vfs.drop_prefetched();
    // (the room reserved above, and any doubling past it, given back)
    blob.shrink_to_fit();
    missing_glass(&meshes, &mut materials);
    let mut car = Car::from_parts(meshes, textures, materials, blob);
    car.fx = fx;
    car.tex_src = vec![String::new(); car.textures.len()];
    for (k, &i) in &tex_index {
        if let Some(s) = car.tex_src.get_mut(i) {
            *s = k.clone();
        }
    }
    car.env = studio_env(vfs);
    car.brdf = brdf_lut(vfs);
    car.rain_tex = rain_tex;
    car.rain_streaks = rain_streaks;
    laps.lap("car: rest");
    if flex_corners.iter().any(Option::is_some) {
        car.tyre_flex = flex_mask(vfs, flex_mat.as_deref())
            .map(|mask| std::sync::Arc::new(crate::tyreflex::TyreFlex { mask, corners: flex_corners }));
    }
    if let Ok(mode) = crate::envc::var("EVOVIEW_RENDER_AUDIT") {
        render_audit(vfs, &car, &mesh_audit, &unresolved);
        if mode == "exit" {
            crate::outpipe::exit(0);
        }
    }
    Ok(Loaded {
        car,
        skeleton,
        animations,
    })
}

/// One JSON line (`RENDER_AUDIT {...}`): everything the car ships or its
/// actor names that could render, and what the load did with it - files
/// never opened (by folder and kind), what became of every mesh file, batch
/// materials that resolve to nothing, texture slots that did not resolve,
/// and which shaders the materials use.
fn render_audit(vfs: &Vfs, car: &Car, mesh_audit: &[(String, &'static str)], unresolved: &[String]) {
    let root = vfs.root().to_string();
    let rel = |k: &str| k.strip_prefix(root.as_str()).unwrap_or(k).to_string();
    let mut unread: std::collections::BTreeMap<String, Vec<String>> = Default::default();
    let mut counts: std::collections::BTreeMap<String, [u32; 2]> = Default::default();
    for (k, read) in vfs.audit_files() {
        let r = rel(&k);
        let ext = r.rsplit('.').next().unwrap_or("").to_string();
        // the folder (first two levels) and the kind
        let dir: Vec<&str> = r.split('/').collect();
        let folder = dir[..dir.len() - 1].iter().take(2).cloned().collect::<Vec<_>>().join("/");
        let key = format!("{}/*.{}", if folder.is_empty() { "." } else { &folder }, ext);
        let c = counts.entry(key.clone()).or_default();
        c[0] += 1;
        if read {
            c[1] += 1;
        } else if !r.ends_with(".texturemips") {
            unread.entry(key).or_default().push(r);
        }
    }
    // batches whose material resolves to nothing (Materials::lookup: full
    // path, then file name)
    let norm = |p: &str| p.replace('\\', "/").to_lowercase();
    let by_path: std::collections::HashSet<String> = car.materials.iter().map(|m| m.path.clone()).collect();
    let by_name: std::collections::HashSet<String> = car.materials.iter()
        .map(|m| base_name_lower(&m.file)).chain(car.materials.iter().map(|m| base_name_lower(&m.path))).collect();
    let mut no_mat: Vec<String> = Vec::new();
    let mut tris_no_mat = 0u64;
    for m in &car.meshes {
        for b in &m.batches {
            let ok = !b.material.is_empty()
                && (by_path.contains(&norm(&b.material)) || by_name.contains(&base_name_lower(&b.material)));
            if !ok {
                tris_no_mat += b.count as u64 / 3;
                no_mat.push(format!("{}:{} -> '{}'", m.name, b.name, b.material));
            }
        }
    }
    let mut shaders: std::collections::BTreeMap<String, u32> = Default::default();
    for m in &car.materials {
        *shaders.entry(m.shader.clone().unwrap_or_default()).or_default() += 1;
    }
    let meshes: Vec<_> = mesh_audit.iter().map(|(k, d)| serde_json::json!([rel(k), d])).collect();
    // what the actor names that was not read, or lives outside the car folder
    let mut external: Vec<serde_json::Value> = Vec::new();
    if let Some(a) = vfs.list("", "actor").into_iter().next() {
        let d = vfs.read_inner(&a);
        let mut refs = Vec::new();
        strings_under(&d, 0, d.len(), 0, &mut refs);
        refs.sort();
        refs.dedup();
        for r in refs {
            let low = norm(&r);
            let Some(ext) = low.rsplit_once('.').map(|x| x.1.to_string()) else { continue };
            if ext.is_empty() || ext.len() > 24 || low.contains(' ') {
                continue;
            }
            let k = vfs.find(&r, None);
            let read = k.as_deref().map_or(false, |k| vfs.was_read(k));
            if !read || k.as_deref().map_or(true, |k| !k.starts_with(root.as_str())) {
                external.push(serde_json::json!({"ref": r, "found": k.is_some(), "read": read}));
            }
        }
    }
    println!("RENDER_AUDIT {}", serde_json::json!({
        "root": root,
        "files": counts.iter().map(|(k, c)| (k.clone(), serde_json::json!(c))).collect::<serde_json::Map<_, _>>(),
        "unread": unread,
        "meshes": meshes,
        "batches_without_material": no_mat,
        "tris_without_material": tris_no_mat,
        "unresolved_slots": unresolved,
        "shaders": shaders,
        "actor_refs": external,
        "drawn_meshes": car.meshes.iter().map(|m| m.name.clone()).collect::<Vec<_>>(),
    }));
}

/// One JSON line (`WHEEL_AUDIT {...}`) saying what was fitted at each wheel
/// and which material every wheel batch really resolves to, the way
/// `Materials::lookup` will: by full path, then by file name.
fn wheel_audit(
    src: &[(String, String, [f32; 3])],
    meshes: &[MeshEntry],
    materials: &[MaterialEntry],
    textures: &[TextureEntry],
    tyre_maps: &HashMap<String, String>,
) {
    use serde_json::json;
    let resolve = |r: &str| -> Option<&MaterialEntry> {
        let np = norm_mat_path(r);
        materials.iter().rev().find(|m| !m.path.is_empty() && m.path == np).or_else(|| {
            let b = base_name_lower(r).trim_end_matches(".material").to_string();
            materials.iter().rev().find(|m| m.file.to_lowercase().trim_end_matches(".material") == b)
        })
    };
    let mat_json = |m: &MaterialEntry| {
        let mut slots: Vec<(String, String)> = m.slots.iter()
            .map(|(k, &v)| (k.clone(), textures.get(v).map(|t| t.name.clone()).unwrap_or_default()))
            .collect();
        slots.sort();
        let col = |k: &str| m.colors.get(k).cloned();
        json!({"file": m.file, "path": m.path, "shader": m.shader,
               "slots": slots, "base": col("Base_Basecolor"), "red": col("Red_Basecolor"),
               "metal": m.params.get("Base_Metalness").or(m.params.get("Red_Metalness"))})
    };
    let mut wheels = Vec::new();
    for (name, from, pos) in src {
        let Some(me) = meshes.iter().find(|m| &m.name == name) else { continue };
        let batches: Vec<_> = me.batches.iter().map(|b| json!({
            "name": b.name, "ref": base_name_lower(&b.material),
            "mat": resolve(&b.material).map(|m| mat_json(m)),
        })).collect();
        wheels.push(json!({"mesh": name, "from": from, "pos": pos, "batches": batches}));
    }
    let calipers: Vec<_> = materials.iter()
        .filter(|m| { let f = m.file.to_lowercase(); f.contains("calip") || f.contains("brake") || f.contains("disc") })
        .map(|m| mat_json(m)).collect();
    let parts: Vec<&str> = meshes.iter().filter(|m| m.name.starts_with("part_"))
        .map(|m| m.name.as_str()).collect();
    println!("WHEEL_AUDIT {}", json!({"wheels": wheels, "calipers": calipers,
                                       "tyre_maps": tyre_maps, "parts": parts}));
}

/// Which rim meshes and tyre this car actually fits, from its `.rimmesh`.
///
/// ⚠ Not every car keeps its rims in `meshes/`. Cars with wheel options put
/// each set in `meshes/rims/<option>/` and name the chosen one in a
/// `.rimmesh` under `skins/`, which also names the `.tyremesh`. Reading the
/// top level only leaves those cars with no wheels at all; loading every
/// subfolder stacks five rim sets on top of each other.
///
/// `meshes/parts/` is never loaded wholesale: those are alternative fitments
/// (seats, steering wheels, roll cage). parts.rs draws the ones the presets fit.
/// The car's visual preset - i.e. which TRIM it wears.
///
/// ⚠ Never just take the first one. A car ships one visual preset per trim
/// (the AE86 has four), so `.next()` renders every trim identically - the
/// exact bug that made a whole fleet of "different" trims look the same.
/// A player's own look (online, mp.rs): their CarFinalStateData {10 body {2
/// design "presets/x.visualcarpreset", 3 multilayer_states {1 key, 2 state}}}.
/// The state has the visual preset's field-8 layout (1 material, 2-4
/// channels {10 oem colour}, 5 optional), so the design's own preset with
/// its field-8 entries swapped for the player's is their look as a preset.
pub(crate) fn netcar_visual(vfs: &mut Vfs, fs: &[u8]) -> Option<Vec<u8>> {
    let mut design = String::new();
    let mut states: Vec<(usize, usize)> = Vec::new();
    fields(fs, 0, fs.len(), |f, v| {
        let (10, Some((a, b))) = (f, v.range()) else { return };
        fields(fs, a, b, |f, v| match (f, v.range()) {
            (2, Some(r)) => design = text(fs, r),
            (3, Some((a, b))) => fields(fs, a, b, |f, v| {
                if let (2, Some(r)) = (f, v.range()) {
                    states.push(r);
                }
            }),
            _ => {}
        });
    });
    // a player's design names a visual preset; anything else (a mesh, a
    // texture - any file in the car) is not read as one
    let key = vfs.find(&design, None)?;
    if !key.to_ascii_lowercase().ends_with(".visualcarpreset") {
        return None;
    }
    let base = vfs.read(&key);
    let mut out = Vec::with_capacity(base.len() + fs.len());
    // the preset's fields but its field-8 entries, verbatim
    let mut i = 0usize;
    let mut keep: Vec<(usize, usize)> = Vec::new();
    while i < base.len() {
        let start = i;
        let Some((tag, ni)) = read_varint(&base, i) else { break };
        i = ni;
        let (f, wt) = (tag >> 3, tag & 7);
        let end = match wt {
            0 => match read_varint(&base, i) { Some((_, n)) => n, None => break },
            1 => i + 8,
            // checked: a huge length must not wrap past the `end > len` test
            2 => match read_varint(&base, i).and_then(|(l, n)| n.checked_add(usize::try_from(l).ok()?)) { Some(e) => e, None => break },
            5 => i + 4,
            _ => break,
        };
        if end > base.len() {
            break;
        }
        if f != 8 {
            keep.push((start, end));
        }
        i = end;
    }
    for (a, b) in keep {
        out.extend_from_slice(&base[a..b]);
    }
    for (a, b) in states {
        let st = custom_paints(vfs, &fs[a..b]);
        put_len(&mut out, 8, &st);
    }
    Some(out)
}

pub(crate) fn put_varint(out: &mut Vec<u8>, mut v: u64) {
    while v >= 0x80 {
        out.push((v as u8) | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

fn put_len(out: &mut Vec<u8>, field: u32, body: &[u8]) {
    put_varint(out, ((field as u64) << 3) | 2);
    put_varint(out, body.len() as u64);
    out.extend_from_slice(body);
}

/// The raw fields of `d`: (field, wire type, whole field's byte range, the
/// payload's range).
fn raw_fields(d: &[u8]) -> Vec<(u32, u64, (usize, usize), (usize, usize))> {
    let mut out = Vec::new();
    let mut i = 0usize;
    while i < d.len() {
        let start = i;
        let Some((tag, ni)) = read_varint(d, i) else { break };
        i = ni;
        let (f, wt) = ((tag >> 3) as u32, tag & 7);
        let (ps, end) = match wt {
            0 => match read_varint(d, i) { Some((_, n)) => (i, n), None => break },
            1 => (i, i + 8),
            // checked: a wrapped `n + l` (network bytes) would pass `end > len`
            // and hand custom_paints a reversed range
            2 => match read_varint(d, i).and_then(|(l, n)| Some((n, n.checked_add(usize::try_from(l).ok()?)?))) { Some(r) => r, None => break },
            5 => (i, i + 4),
            _ => break,
        };
        if end > d.len() {
            break;
        }
        out.push((f, wt, (start, end), (ps, end)));
        i = end;
    }
    out
}

/// A player's material state (1 material, 2-4 channels {1 colour {x y z}, 2
/// metalness, 3 roughness, 4 clear coat, 5 its roughness, 6 normal
/// intensity, 10 oem colour path}): a channel painted in a CUSTOM colour
/// (a colour, no oem path) gets a made-up .oemmultilayercolor {3 colour, 4
/// metallic, 5 roughness, 6 clear coat, 7 its roughness, 8 normal} added
/// to the car and named in its field 10 - the paint code only reads oem files.
/// An empty colour (unused channels carry one) is left alone.
fn custom_paints(vfs: &mut Vfs, st: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(st.len() + 64);
    for (f, wt, whole, pay) in raw_fields(st) {
        if !(2..=4).contains(&f) || wt != 2 {
            out.extend_from_slice(&st[whole.0..whole.1]);
            continue;
        }
        let ch = &st[pay.0..pay.1];
        let cf = raw_fields(ch);
        let has_oem = cf.iter().any(|c| c.0 == 10 && c.3.1 > c.3.0);
        let colour = cf.iter().find(|c| c.0 == 1 && c.1 == 2).map(|c| &ch[c.3.0..c.3.1]).filter(|c| !c.is_empty());
        let Some(colour) = colour.filter(|_| !has_oem) else {
            out.extend_from_slice(&st[whole.0..whole.1]);
            continue;
        };
        let mut oem = Vec::new();
        put_len(&mut oem, 3, colour);
        for (from, to) in [(2u32, 4u32), (3, 5), (4, 6), (5, 7), (6, 8)] {
            if let Some(c) = cf.iter().find(|c| c.0 == from && c.1 == 5) {
                put_varint(&mut oem, ((to as u64) << 3) | 5);
                oem.extend_from_slice(&ch[c.3.0..c.3.1]);
            }
        }
        let mut h: u64 = 0xcbf29ce484222325;
        for b in &oem {
            h = (h ^ *b as u64).wrapping_mul(0x100000001b3);
        }
        let name = format!("mp_c_{h:016x}.oemmultilayercolor");
        vfs.add_file(&format!("presets/{name}"), oem);
        let mut nch = ch.to_vec();
        put_len(&mut nch, 10, name.as_bytes());
        put_len(&mut out, f, &nch);
    }
    out
}

fn read_varint(d: &[u8], mut i: usize) -> Option<(u64, usize)> {
    let mut r = 0u64;
    let mut s = 0u32;
    loop {
        let b = *d.get(i)?;
        i += 1;
        r |= ((b & 0x7F) as u64) << s;
        if b & 0x80 == 0 {
            return Some((r, i));
        }
        s += 7;
        if s > 63 {
            return None;
        }
    }
}

/// The car the game hands a player who has not chosen a preset: the car's
/// first `.carfinalstate` by file name, i.e. its body (CarFinalStateData
/// f10: CarFinalStates f1 the `.mechanicalcarpreset`, f2 the
/// `.visualcarpreset`). Returns the (mech, visual) vfs keys.
///
/// Each car select tile is one car model; the UI (uiresources/js/
/// components.js getModels / showPresets) keeps the FIRST CarModel the
/// native "Models" reply holds for a model name and opens on it
/// (`VEHICLES.setCurrent(selected ?? presets.items[0])`), the native side
/// fills the reply from the garage (CarSelectionClientCommunication
/// requestModels, 20260907 0x141589b10, the car map at DAT_146709f68 that
/// the SavedCars loader 0x1413b07e0 fills), and the cars the game puts in a
/// garage by itself are this pair: all 95 game-made garage cars in the
/// player's Saved Games (66 made by the 20261209 build, 29 with the
/// 00000000-..-0000000000xx ids) wear their car's first final state - the
/// 992 GT3 Cup's is mech_1 + visual_3, its visual_1 / visual_2 have none.
/// The player's own choice is stored per car in Saved Games/ACE/ProfileData/
/// <id>/OpenData/SavedCars/<car>_<guid>.carfinalstatewithconsumable
/// (CarFinalStateWithConsumable f2, its own f10 pair), and a multiplayer
/// join sends that car (CarSpawnData car_final_state). The Abarth's
/// `dummycar_` copy (the same pair) is skipped. On the stock cars this is the
/// car's first mech preset in name order and the first visual it lists, and
/// the actor's own list order (CarActorData f13 Customization f10 / f11)
/// agrees.
pub(crate) fn default_final_pair(vfs: &mut Vfs) -> Option<(String, String)> {
    let mechs = vfs.list("presets", "mechanicalcarpreset");
    let visuals = vfs.list("presets", "visualcarpreset");
    let mut states = vfs.list("presets", "carfinalstate");
    states.sort_by_key(|k| base_name_lower(k));
    for k in states {
        if base_name_lower(&k).starts_with("dummycar") {
            continue;
        }
        let d = vfs.read(&k);
        let (mut m, mut v) = (String::new(), String::new());
        fields(&d, 0, d.len(), |f, val| {
            if let (10, Some((a, b))) = (f, val.range()) {
                fields(&d, a, b, |sf, sv| match (sf, sv.range()) {
                    (1, Some(r)) => m = base_name_lower(&text(&d, r)),
                    (2, Some(r)) => v = base_name_lower(&text(&d, r)),
                    _ => {}
                });
            }
        });
        let mk = mechs.iter().find(|k| base_name_lower(k) == m);
        let vk = visuals.iter().find(|k| base_name_lower(k) == v);
        if let (Some(mk), Some(vk)) = (mk, vk) {
            return Some((mk.clone(), vk.clone()));
        }
    }
    None
}

/// ACECM names the trim it wants in EVOVIEW_VISUAL (e.g. preset_ae86_visual_2);
/// honour that, and fall back to the first only when nothing matches.
pub(crate) fn pick_visual_preset(vfs: &mut Vfs) -> Option<String> {
    let all = vfs.list("presets", "visualcarpreset");
    let wanted = crate::envc::var("EVOVIEW_VISUAL")
        .unwrap_or_default()
        .to_lowercase();
    // Exact match on the file stem: `contains` let "visual_1" pick visual_10.
    let wanted = wanted.trim().trim_end_matches(".visualcarpreset").to_string();
    if !wanted.is_empty() {
        if let Some(hit) = all.iter().find(|k| {
            k.replace('\\', "/")
                .rsplit('/')
                .next()
                .unwrap_or(k)
                .to_lowercase()
                .trim_end_matches(".visualcarpreset")
                == wanted
        }) {
            return Some(hit.clone());
        }
        println!("EVOVIEW_VISUAL {wanted}: no such visual preset, using the first");
    }
    // A chosen mech preset (EVOVIEW_MECH, or a mod's json) wears its own
    // default trim: the first of its visual_preset_paths (field 8), which is
    // the pairing the game's thumbnails and final states use.
    let mech = crate::envc::var("EVOVIEW_MECH").unwrap_or_default().to_lowercase();
    let mech = mech.trim().trim_end_matches(".mechanicalcarpreset");
    if !mech.is_empty() {
        let mk = vfs.list("presets", "mechanicalcarpreset").into_iter()
            .find(|k| base_name_lower(k).trim_end_matches(".mechanicalcarpreset") == mech);
        if let Some(mk) = mk {
            let d = vfs.read(&mk);
            let mut first = None;
            fields(&d, 0, d.len(), |f, v| {
                if let (8, Some(r)) = (f, v.range()) {
                    if first.is_none() {
                        let b = base_name_lower(&text(&d, r));
                        first = all.iter().find(|k| base_name_lower(k) == b).cloned();
                    }
                }
            });
            if first.is_some() {
                return first;
            }
        }
    }
    // Nothing chosen: the game's default car's trim.
    if mech.is_empty() {
        if let Some((_, v)) = default_final_pair(vfs) {
            return Some(v);
        }
    }
    all.into_iter().next()
}

/// The paints the car's visual preset actually selects.
///
/// ⚠ A design lists every colour a slot COULD wear; the preset says which one
/// it does. Taking the design's first option instead gives whatever the artist
/// happened to list first - usually white or silver - so most of the fleet
/// came out white despite being "painted".
pub(crate) fn preset_paints(vfs: &mut Vfs) -> Vec<String> {
    let Some(preset) = pick_visual_preset(vfs) else {
        return Vec::new();
    };
    let d = vfs.read(&preset);
    let mut refs = Vec::new();
    strings_under(&d, 0, d.len(), 0, &mut refs);
    refs.iter()
        .filter(|r| r.to_lowercase().ends_with(".oemmultilayercolor"))
        .map(|r| {
            r.replace('\\', "/")
                .rsplit('/')
                .next()
                .unwrap_or(r)
                .to_lowercase()
        })
        .collect()
}

/// The design files the car wears BY DEFAULT: its body design and its rim
/// design, as named by the first visual preset.
///
/// ⚠ A car can ship several designs (the RS6 has Nardo Grey, Nogaro Blue and
/// more). Applying them all in turn means the last one silently wins, so the
/// colour is arbitrary and the rim paint can target a rim variant the car is
/// not actually wearing - leaving the fitted rims unpainted. Pick one.
fn default_designs(vfs: &mut Vfs) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    // ⚠ The preset lists a rim design for EVERY rim style (field 6); only the
    // one the fitted rims accept is worn. Painting them all let the last
    // style's colour win on a shared material.
    let fitted_rim = fitted_rim_design(vfs);
    if let Some(r) = &fitted_rim {
        out.push(r.clone());
    }
    if let Some(preset) = pick_visual_preset(vfs) {
        let d = vfs.read(&preset);
        let mut refs = Vec::new();
        strings_under(&d, 0, d.len(), 0, &mut refs);
        let mut rim_designs: Vec<String> = Vec::new();
        fields(&d, 0, d.len(), |f, v| {
            if let (6, Some(r)) = (f, v.range()) {
                rim_designs.push(text(&d, r));
            }
        });
        if fitted_rim.is_some() {
            refs.retain(|r| !rim_designs.contains(r));
        }
        for r in &refs {
            let low = r.to_lowercase();
            if low.ends_with(".cardesign") {
                // a .cardesign points at the .design that holds the slots
                if let Some(k) = vfs.find(r, None) {
                    let cd = vfs.read(&k);
                    let mut inner = Vec::new();
                    strings_under(&cd, 0, cd.len(), 0, &mut inner);
                    for i in inner {
                        if i.to_lowercase().ends_with(".design") {
                            if let Some(dk) = vfs.find(&i, None) {
                                if !out.contains(&dk) {
                                    out.push(dk);
                                }
                            }
                        }
                    }
                }
            } else if low.ends_with(".design") {
                if let Some(k) = vfs.find(r, None) {
                    if !out.contains(&k) {
                        out.push(k);
                    }
                }
            }
        }
    }
    if out.is_empty() {
        out = vfs.list("skins", "design").into_iter().take(1).collect();
    }
    out
}

/// Everything the car's `.actor` points at.
///
/// ⚠ Some cars are VARIANTS: the Golf R ships four body meshes and nothing
/// else, and takes its rims, tyres and animations from the GTI's folder. Their
/// own `meshes/`, `skins/` and `animations/` are empty, so without reading the
/// actor they load with no wheels and no animations at all.
/// CarActorData.BaseMeshes roles worn with a driver in the seat (seatbelt_on,
/// safety_net_on, harness_on) and with the seat empty (seatbelt_off,
/// harness_off, safety_net_off).
const BASE_MESH_ON: [u32; 3] = [12, 13, 23];
const BASE_MESH_OFF: [u32; 3] = [22, 24, 25];

/// The actor's base meshes by role: lowercase file name -> BaseMeshes field
/// (ActorData f103 car -> f12 base_meshes -> role {f1 mesh_path}).
fn actor_base_meshes(vfs: &mut Vfs) -> HashMap<String, u32> {
    let mut out = HashMap::new();
    let Some(a) = vfs.list("", "actor").into_iter().next() else { return out };
    let d = vfs.read(&a);
    fields(&d, 0, d.len(), |f, v| {
        let (103, Some((a, b))) = (f, v.range()) else { return };
        fields(&d, a, b, |f, v| {
            let (12, Some((a, b))) = (f, v.range()) else { return };
            fields(&d, a, b, |role, v| {
                // f1 body_mesh is a plain path, every other role a BaseMesh
                let (true, Some((a, b))) = (role != 1, v.range()) else { return };
                fields(&d, a, b, |f, v| {
                    if let (1, Some(r)) = (f, v.range()) {
                        out.insert(base_name_lower(&text(&d, r)), role);
                    }
                });
            });
        });
    });
    out
}

fn actor_refs(vfs: &mut Vfs) -> Vec<String> {
    let Some(a) = vfs.list("", "actor").into_iter().next() else { return Vec::new() };
    let d = vfs.read(&a);
    let mut refs = Vec::new();
    strings_under(&d, 0, d.len(), 0, &mut refs);
    refs
}

/// Which bone the car's `.actor` parents each mesh to.
///
/// The actor is the game's own answer to "what is fitted, and where does it
/// go": every entry pairs a mesh path with an optional bone name. Wheels
/// (`WHEEL_xx`) and tyres (`TYRE_xx`) were already placed by matching names,
/// but 30 cars also hang a high-detail steering wheel off `STEER_BASE` and 43
/// hang a number plate off `PLATE_R`/`PLATE_F`. Those parts are authored at
/// the ORIGIN, so without the actor they load as ordinary body meshes and are
/// drawn on the ground under the car.
///
/// Read structurally, not by field number: find any submessage whose field 1
/// is a `.mesh` path and whose field 2 is a bone name.
fn actor_attachments(vfs: &mut Vfs) -> Vec<(String, String)> {
    let Some(a) = vfs.list("", "actor").into_iter().next() else { return Vec::new() };
    let d = vfs.read(&a);
    let mut out = Vec::new();
    scan_attachments(&d, 0, d.len(), 0, &mut out);
    out
}

fn scan_attachments(
    d: &[u8],
    s: usize,
    e: usize,
    depth: u32,
    out: &mut Vec<(String, String)>,
) {
    if depth > 8 {
        return;
    }
    let mut slot: [Option<String>; 2] = [None, None];
    fields(d, s, e, |f, v| {
        let Some((a, b)) = v.range() else { return };
        let t = &d[a..b];
        let printable = !t.is_empty() && t.iter().all(|c| (0x20..0x7f).contains(c));
        if printable {
            if f == 1 || f == 2 {
                slot[f as usize - 1] = Some(String::from_utf8_lossy(t).into_owned());
            }
        } else {
            scan_attachments(d, a, b, depth + 1, out);
        }
    });
    if let (Some(p), Some(bone)) = (&slot[0], &slot[1]) {
        if p.to_lowercase().ends_with(".mesh") && !bone.is_empty() {
            out.push((p.clone(), bone.clone()));
        }
    }
}

pub(crate) fn base_name_lower(p: &str) -> String {
    p.replace('\\', "/").rsplit('/').next().unwrap_or_default().to_lowercase()
}

/// The game's resolved state for the active mech + visual preset pair: a
/// `presets/<car>_<mech>_<visual>.carfinalstate` (CarFinalStateData,
/// Customization.proto in the exe).
///   10 body  {1 mech preset path, 2 visual preset path, 3 material states}
///   20 rims  {1 .compatiblerim, 2 rim .design}
///   30 parts [{1 .compatiblepart, 2 design}]
/// The fleet ships 271 of them (not one per pair), and every car a
/// third-party tool builds ships one per visual preset. ⚠ For those cars it
/// is the ONLY place that fits anything: their mech preset names a stock
/// compatiblerim and no parts, the actor lists the body kit as an
/// aftermarket option (CarActorData.Customization f21 - availability, not a
/// fitment) and the final state fits it, plus a swapped wheel set.
#[derive(Default, Debug, Clone)]
pub(crate) struct FinalState {
    pub rims: Option<String>,
    pub rim_design: Option<String>,
    pub parts: Vec<String>,
}

/// The raw `.carfinalstate` of the active mech + visual pair.
pub(crate) fn final_state_bytes(vfs: &mut Vfs) -> Option<Vec<u8>> {
    let mech = base_name_lower(&pick_mech_preset(vfs)?);
    let vis = base_name_lower(&pick_visual_preset(vfs)?);
    for k in vfs.list("presets", "carfinalstate") {
        let d = vfs.read(&k);
        let (mut bm, mut bv) = (String::new(), String::new());
        fields(&d, 0, d.len(), |f, v| {
            if let (10, Some((a, b))) = (f, v.range()) {
                fields(&d, a, b, |sf, sv| match (sf, sv.range()) {
                    (1, Some(r)) => bm = base_name_lower(&text(&d, r)),
                    (2, Some(r)) => bv = base_name_lower(&text(&d, r)),
                    _ => {}
                });
            }
        });
        if bm == mech && bv == vis {
            return Some(d);
        }
    }
    None
}

pub(crate) fn final_state(vfs: &mut Vfs) -> Option<FinalState> {
    let mech = base_name_lower(&pick_mech_preset(vfs)?);
    let vis = base_name_lower(&pick_visual_preset(vfs)?);
    for k in vfs.list("presets", "carfinalstate") {
        let d = vfs.read(&k);
        let (mut bm, mut bv) = (String::new(), String::new());
        let mut fs = FinalState::default();
        fields(&d, 0, d.len(), |f, v| {
            let Some((a, b)) = v.range() else { return };
            match f {
                10 => fields(&d, a, b, |sf, sv| match (sf, sv.range()) {
                    (1, Some(r)) => bm = base_name_lower(&text(&d, r)),
                    (2, Some(r)) => bv = base_name_lower(&text(&d, r)),
                    _ => {}
                }),
                20 => fields(&d, a, b, |sf, sv| match (sf, sv.range()) {
                    (1, Some(r)) => fs.rims = Some(text(&d, r)),
                    (2, Some(r)) => fs.rim_design = Some(text(&d, r)),
                    _ => {}
                }),
                30 => fields(&d, a, b, |sf, sv| {
                    if let (1, Some(r)) = (sf, sv.range()) {
                        fs.parts.push(text(&d, r));
                    }
                }),
                _ => {}
            }
        });
        if bm == mech && bv == vis {
            return Some(fs);
        }
    }
    None
}

/// The first rim design the visual preset fits (field 6), as a lowercase
/// file name, e.g. `rimdesign_ae86_intra.design`.
fn preset_rim_design(vfs: &mut Vfs) -> Option<String> {
    let preset = pick_visual_preset(vfs)?;
    let d = vfs.read(&preset);
    let mut first = None;
    fields(&d, 0, d.len(), |f, v| {
        if f == 6 && first.is_none() {
            if let Some(r) = v.range() {
                first = Some(base_name_lower(&text(&d, r)));
            }
        }
    });
    first
}

/// The car's MECHANICAL preset, which is what fits the wheels.
///
/// A thumbnail is named `<mech preset>-<visual preset>`, and it is the mech
/// preset that names the `.compatiblerim`. EVOVIEW_MECH picks one by file
/// stem; with nothing chosen the game's default car (`default_final_pair`);
/// with a chosen trim (EVOVIEW_VISUAL) the first mech preset that offers the visual preset (its field 8 lists them), else
/// the first one.
pub(crate) fn pick_mech_preset(vfs: &mut Vfs) -> Option<String> {
    let all = vfs.list("presets", "mechanicalcarpreset");
    let stem = |k: &str| base_name_lower(k).trim_end_matches(".mechanicalcarpreset").to_string();
    let wanted = crate::envc::var("EVOVIEW_MECH").unwrap_or_default().to_lowercase();
    let wanted = wanted.trim().trim_end_matches(".mechanicalcarpreset").to_string();
    if !wanted.is_empty() {
        if let Some(hit) = all.iter().find(|k| stem(k) == wanted) {
            return Some(hit.clone());
        }
        static WARNED: std::sync::Once = std::sync::Once::new();
        WARNED.call_once(|| println!("EVOVIEW_MECH {wanted}: no such mechanical preset"));
    }
    // Nothing chosen: the game's default car (its first final state). A
    // chosen trim (EVOVIEW_VISUAL) keeps the rule below.
    let visual_set = crate::envc::var("EVOVIEW_VISUAL").is_ok_and(|v| !v.trim().is_empty());
    if !visual_set {
        if let Some((m, _)) = default_final_pair(vfs) {
            return Some(m);
        }
    }
    if let Some(vis) = pick_visual_preset(vfs).map(|v| base_name_lower(&v)) {
        for k in &all {
            let d = vfs.read(k);
            let mut hit = false;
            fields(&d, 0, d.len(), |f, v| {
                if let (8, Some(r)) = (f, v.range()) {
                    hit |= base_name_lower(&text(&d, r)) == vis;
                }
            });
            if hit {
                return Some(k.clone());
            }
        }
    }
    all.into_iter().next()
}

/// What the game fits at each wheel, read the way the game reads it.
///
///   mechanical preset f5 -> `.compatiblerim`
///     f1 front `.rimmesh`  f3 front `.tyremesh`  f2 front track offset (m)
///     f4 rear  `.rimmesh`  f6 rear  `.tyremesh`  f5 rear  track offset (m)
///   `.rimmesh` f5 left mesh, f6 right mesh, f10 the rim designs it takes
///   `.tyremesh` f7 the tyre mesh
///
/// ⚠ Front and rear are SEPARATE `.rimmesh` files on every staggered car (the
/// GTAm runs 8.5J/265 front and 10.5J/285 rear). Taking one `.rimmesh` - the
/// old "only the first one" rule - put the rear rim and tyre on all four
/// corners, or the front on all four, depending on how the sizes sorted.
/// And a car with rim options keeps every style's meshes side by side, so
/// matching rim files by corner name picked whichever style sorted first.
struct WheelPlan {
    /// vfs keys for LF, RF, LR, RR
    rims: [Option<String>; 4],
    /// tyre `.mesh` keys, front and rear
    tyres: [Option<String>; 2],
    /// lateral offset per axle, + = outboard
    track: [f32; 2],
    /// rim design files (lowercase base names) the fitted `.rimmesh`es accept
    designs: Vec<String>,
    /// "mech preset -> compatiblerim", for the log
    label: String,
}

/// The fitted `.compatiblerim` (vfs key) and the mech preset it came from:
/// the final state's wheel set, else the mech preset's f5 (MechanicalCarPresetData
/// compatible_rim). Shared by the renderer (wheel_plan) and the physics'
/// tyre list (carphys::setup_tyres: the rim's f7 compatible_tyre_compounds).
pub(crate) fn fitted_compatible_rim(vfs: &mut Vfs) -> Option<(String, String)> {
    let mech = pick_mech_preset(vfs)?;
    let md = vfs.read(&mech);
    let mut crim_ref = None;
    fields(&md, 0, md.len(), |f, v| {
        if let (5, Some(r)) = (f, v.range()) {
            crim_ref.get_or_insert_with(|| text(&md, r));
        }
    });
    // The final state's wheel set wins over the mech preset's: a swapped
    // set (the AZ-1 conversion's Supra MkIV rims) is only named there.
    let fs_rim = final_state(vfs).and_then(|f| f.rims).and_then(|r| vfs.find(&r, None));
    let crim = match fs_rim {
        Some(k) => k,
        None => vfs.find(&crim_ref?, None)?,
    };
    Some((mech, crim))
}

fn wheel_plan(vfs: &mut Vfs) -> Option<WheelPlan> {
    let (mech, crim) = fitted_compatible_rim(vfs)?;
    let cd = vfs.read(&crim);
    let mut refs: [Option<String>; 7] = Default::default();
    let mut track = [0.0f32; 2];
    fields(&cd, 0, cd.len(), |f, v| match (f, v) {
        (2, Val::F32(x)) => track[0] = x,
        (5, Val::F32(x)) => track[1] = x,
        (1 | 3 | 4 | 6, v) => {
            if let Some(r) = v.range() {
                refs[f as usize] = Some(text(&cd, r));
            }
        }
        _ => {}
    });
    let mut plan = WheelPlan { rims: Default::default(), tyres: Default::default(), track,
                               designs: Vec::new(), label: format!("{} -> {}", base_of(&mech), base_of(&crim)) };
    for (axle, (rf, tf)) in [(1usize, 3usize), (4, 6)].into_iter().enumerate() {
        if let Some(rk) = refs[rf].as_ref().and_then(|r| vfs.find(r, None)) {
            let d = vfs.read(&rk);
            fields(&d, 0, d.len(), |f, v| {
                let Some(r) = v.range() else { return };
                match f {
                    5 | 6 => plan.rims[axle * 2 + (f as usize - 5)] = Some(text(&d, r)),
                    10 => plan.designs.push(base_name_lower(&text(&d, r))),
                    _ => {}
                }
            });
        }
        if let Some(tk) = refs[tf].as_ref().and_then(|r| vfs.find(r, None)) {
            let d = vfs.read(&tk);
            fields(&d, 0, d.len(), |f, v| {
                if let (7, Some(r)) = (f, v.range()) {
                    plan.tyres[axle].get_or_insert_with(|| text(&d, r));
                }
            });
        }
    }
    for r in plan.rims.iter_mut().chain(plan.tyres.iter_mut()) {
        *r = r.take().and_then(|p| vfs.find(&p, None));
    }
    plan.rims.iter().any(|r| r.is_some()).then_some(plan)
}

/// The rim design the car wears: the visual preset lists one per rim STYLE
/// (field 6), and the right one is the first the fitted `.rimmesh` accepts.
/// ⚠ Not simply the first: the RS3's presets list Rim 1 Silver before Rim 2
/// Anthracite, but its mech preset fits Rim 2.
fn fitted_rim_design(vfs: &mut Vfs) -> Option<String> {
    let accepted = wheel_plan(vfs)?.designs;
    // the final state names the design outright (a swapped wheel set's own
    // design is in no visual preset)
    if let Some(d) = final_state(vfs).and_then(|f| f.rim_design)
        .filter(|d| accepted.is_empty() || accepted.contains(&base_name_lower(d)))
        .and_then(|d| vfs.find(&d, None))
    {
        return Some(d);
    }
    let preset = pick_visual_preset(vfs)?;
    let d = vfs.read(&preset);
    let mut out = None;
    fields(&d, 0, d.len(), |f, v| {
        if let (6, Some(r)) = (f, v.range()) {
            let p = text(&d, r);
            if out.is_none() && accepted.contains(&base_name_lower(&p)) {
                out = Some(p);
            }
        }
    });
    out.and_then(|p| vfs.find(&p, None))
}

/// Tyre compound textures: the visual preset's own (field 17, then 7), else the set
/// that dresses the mech preset's default compound, else the actor's (field
/// 18). ⚠ Not "the first road compound": the fleet uses 20 different sets
/// (Pirelli P Zero, DHF slicks, vintage, eco...).
///
/// `Some(None)`: the compound has no branded set (the F40 LM's and M2 CS
/// Racing's compound 10, the 101 "street" tyres) - the game shows a plain
/// tyre, i.e. the tyre material's own default maps, not some other brand.
fn fitted_tyre_textures(vfs: &mut Vfs) -> Option<Option<String>> {
    // A livery can dress its own tyres: field 17 lists them (slick first,
    // then wet) - the 992 Cup's Fanatec car runs yellow Dunlops. Field 7 is
    // only taken when there is no list.
    let wet = std::env::args().any(|a| a == "--drive-car") && crate::carphys::wants_wet();
    let (mut listed, mut single) = (None, None);
    if let Some(p) = pick_visual_preset(vfs) {
        let d = vfs.read(&p);
        fields(&d, 0, d.len(), |f, v| {
            let Some(r) = v.range() else { return };
            let t = text(&d, r);
            if !t.to_lowercase().ends_with(".tyretextures") {
                return;
            }
            match f {
                17 if wet => listed = Some(t),
                17 => { listed.get_or_insert(t); }
                7 => { single.get_or_insert(t); }
                _ => {}
            }
        });
    }
    let pick = listed.or(single);
    if let Some(p) = pick {
        return Some(vfs.find(&p, None));
    }
    let actor = actor_refs(vfs).into_iter()
        .find(|r| r.to_lowercase().ends_with(".tyretextures"))
        .and_then(|p| vfs.find(&p, None));
    // ⚠ The tyre BRAND follows the compound the mech preset fits by default
    // (field 7; proto3 omits 0). Each .tyretextures lists the compound ids it
    // dresses (field 4, packed): 20 = Pirelli DHF slick (yellow letters),
    // 55 = Bridgestone F1, 301 = Pirelli P Zero... The actor's tyre textures
    // are only the editor default - every GT3 and GT2 car's actor says
    // "Pirelli P Zero" road tyres, and the F2004's says Michelin.
    // A car that is driven wears what it drives on: the compound of its
    // setup (the SF-25's red softs, not the preset's yellow mediums; wets in
    // the rain), in the set the car's own tyre list gives it, if any.
    let driven = if std::env::args().any(|a| a == "--drive-car") { crate::carphys::fitted_compound(vfs) } else { None };
    if let Some(p) = driven.as_ref().and_then(|d| d.1.as_ref()).and_then(|p| vfs.find(p, None)) {
        return Some(Some(p));
    }
    if let Some(mech) = pick_mech_preset(vfs) {
        let md = vfs.read(&mech);
        let mut compound = 0u64;
        fields(&md, 0, md.len(), |f, v| {
            if let (7, Val::Varint(x)) = (f, v) {
                compound = x;
            }
        });
        if let Some((id, _)) = driven {
            compound = id.into();
        }
        let mut all: Vec<String> = vfs.table.entries.keys()
            .filter(|k| k.ends_with(".tyretextures")).cloned().collect();
        all.sort();
        let mut hits = Vec::new();
        for k in all {
            let d = vfs.read(&k);
            let mut ids = Vec::new();
            fields(&d, 0, d.len(), |f, v| match (f, v) {
                (4, Val::Varint(x)) => ids.push(x),
                (4, Val::Bytes(a, b)) => ids.extend(varints(&d, a, b).into_iter().map(u64::from)),
                _ => {}
            });
            if ids.contains(&compound) {
                hits.push(k);
            }
        }
        // two sets can share a compound (the 2025 and 2026 F1 Pirellis):
        // the actor's own choice breaks the tie
        if let Some(a) = actor.as_ref().filter(|a| hits.contains(a)) {
            return Some(Some(a.clone()));
        }
        return Some(hits.into_iter().next());
    }
    actor.map(Some)
}

fn rim_selection(vfs: &mut Vfs) -> (Vec<String>, Vec<String>) {
    let mut rims = Vec::new();
    let mut tyres = Vec::new();
    // ⚠ Only the FIRST .rimmesh. A car with wheel options ships one per
    // style, and taking them all fits five sets of wheels at once.
    //
    // ⚠ And not the first ALPHABETICALLY: the visual preset names the fitted
    // rim design (VisualCarPresetData.rim_design_paths, field 6), and each
    // .rimmesh names its design. The AE86 Trueno wears the silver "Intra"
    // rims, but rim_ae86_black sorts first, so it got the gold Black Limited.
    let all_rims = vfs.list("skins", "rimmesh");
    let wanted = preset_rim_design(vfs);
    let pick = wanted
        .and_then(|w| {
            all_rims.iter().find(|f| {
                let d = vfs.read(f);
                let mut refs = Vec::new();
                strings_under(&d, 0, d.len(), 0, &mut refs);
                refs.iter().any(|r| base_name_lower(r) == w)
            }).cloned()
        })
        .or_else(|| all_rims.first().cloned());
    for f in pick.into_iter() {
        let d = vfs.read(&f);
        let mut refs = Vec::new();
        strings_under(&d, 0, d.len(), 0, &mut refs);
        for r in refs {
            let low = r.to_lowercase();
            if low.contains("blur") {
                continue;               // spinning-wheel stand-in
            }
            if low.ends_with(".mesh") {
                if let Some(p) = vfs.find(&r, None) {
                    if !rims.contains(&p) {
                        rims.push(p);
                    }
                }
            } else if low.ends_with(".tyremesh") {
                // a .tyremesh is a descriptor; the geometry is the .mesh it names
                if let Some(tm) = vfs.find(&r, None) {
                    {
                        let td = vfs.read(&tm);
                        let mut tr = Vec::new();
                        strings_under(&td, 0, td.len(), 0, &mut tr);
                        for t in tr {
                            if t.to_lowercase().ends_with(".mesh") {
                                if let Some(p) = vfs.find(&t, None) {
                                    if !tyres.contains(&p) {
                                        tyres.push(p);
                                    }
                                }
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
    (rims, tyres)
}

/// Fold one mesh's private skeleton into the car-wide one, by NAME.
///
/// ⚠ Bone indices in a mesh are LOCAL to that mesh's own bone table. The body
/// has ~85 bones, the interior 11, the steering wheel 6 - and index 3 means a
/// different bone in each. Skinning every mesh against one chosen skeleton
/// therefore transformed the small meshes by whatever bone happened to sit at
/// that index, which is what threw steering wheels onto the floor.
///
/// Returns local index -> car-wide index. Where two meshes share a bone name,
/// the definition from the RICHEST skeleton wins: a belt mesh carrying a stub
/// CAR_BODY must not overwrite the body's real one, and meshes are read in
/// name order, so "first wins" would let it.
fn merge_bones(
    global: &mut Vec<Bone>,
    index: &mut HashMap<String, usize>,
    owner: &mut Vec<usize>,
    local: &[Bone],
) -> Vec<u32> {
    let mut map = vec![0u32; local.len()];
    for (i, b) in local.iter().enumerate() {
        // parents always precede children, so a parent is already merged
        let parent = b
            .parent
            .and_then(|p| local.get(p))
            .and_then(|pb| index.get(&pb.name).copied());
        if let Some(&g) = index.get(&b.name) {
            if local.len() > owner[g] {
                global[g].local = b.local;
                global[g].parent = parent;
                owner[g] = local.len();
            }
            map[i] = g as u32;
            continue;
        }
        let g = global.len();
        global.push(Bone { name: b.name.clone(), parent, local: b.local });
        index.insert(b.name.clone(), g);
        owner.push(local.len());
        map[i] = g as u32;
    }
    map
}

/// Rewrite a mesh's local bone indices to car-wide ones. Indices are stored by
/// the engine as f32, four per vertex.
fn remap_bone_idx(idx: &mut [u8], map: &[u32]) {
    for c in idx.chunks_exact_mut(4) {
        let v = f32::from_le_bytes(c.try_into().unwrap());
        let g = map.get(v as usize).copied().unwrap_or(0);
        c.copy_from_slice(&(g as f32).to_le_bytes());
    }
}

/// Bake a bone's world transform into a mesh, for parts the engine parents at
/// runtime rather than skins. Row-major, row-vector: v' = v * m.
fn transform_lod(lod: &mut Lod, m: &[f32; 16]) {
    let xf = |v: [f32; 3], w: f32| -> [f32; 3] {
        let mut o = [0.0f32; 3];
        for c in 0..3 {
            o[c] = v[0] * m[c] + v[1] * m[4 + c] + v[2] * m[8 + c] + w * m[12 + c];
        }
        o
    };
    let dir = |buf: &mut Vec<u8>, stride: usize| {
        for i in 0..buf.len() / stride {
            let o = i * stride;
            let v = [
                f32::from_le_bytes(buf[o..o + 4].try_into().unwrap()),
                f32::from_le_bytes(buf[o + 4..o + 8].try_into().unwrap()),
                f32::from_le_bytes(buf[o + 8..o + 12].try_into().unwrap()),
            ];
            let mut n = xf(v, 0.0);
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if len > 1e-8 {
                for a in 0..3 {
                    n[a] /= len;
                }
            }
            for a in 0..3 {
                buf[o + a * 4..o + a * 4 + 4].copy_from_slice(&n[a].to_le_bytes());
            }
        }
    };
    for i in 0..lod.positions.len() / 12 {
        let o = i * 12;
        let v = [
            f32::from_le_bytes(lod.positions[o..o + 4].try_into().unwrap()),
            f32::from_le_bytes(lod.positions[o + 4..o + 8].try_into().unwrap()),
            f32::from_le_bytes(lod.positions[o + 8..o + 12].try_into().unwrap()),
        ];
        let p = xf(v, 1.0);
        for a in 0..3 {
            lod.positions[o + a * 4..o + a * 4 + 4].copy_from_slice(&p[a].to_le_bytes());
        }
    }
    let mut normals = std::mem::take(&mut lod.normals);
    dir(&mut normals, 12);
    lod.normals = normals;
    let mut tangents = std::mem::take(&mut lod.tangents);
    dir(&mut tangents, 16); // 4th float is the bitangent sign, leave it
    lod.tangents = tangents;
}

/// Skin every vertex fully to one bone: (indices, weights) as the engine's
/// f32 x4 streams. Parts baked into car space at their bone's rest transform
/// (rims, tyres, the steering wheel, plates) then follow that bone when the
/// rig moves it, and stay exactly where they were while it does not.
pub(crate) fn rigid_skin(verts: usize, bone: usize) -> (Vec<u8>, Vec<u8>) {
    let mut bidx = Vec::with_capacity(verts * 16);
    let mut bwgt = Vec::with_capacity(verts * 16);
    for _ in 0..verts {
        for k in 0..4 {
            bidx.extend_from_slice(&(if k == 0 { bone as f32 } else { 0.0 }).to_le_bytes());
            bwgt.extend_from_slice(&(if k == 0 { 1.0f32 } else { 0.0 }).to_le_bytes());
        }
    }
    (bidx, bwgt)
}

fn clone_lod(l: &Lod) -> Lod {
    Lod {
        positions: l.positions.clone(),
        normals: l.normals.clone(),
        uvs: l.uvs.clone(),
        tangents: l.tangents.clone(),
        bone_idx: Vec::new(),
        bone_wgt: Vec::new(),
        indices: l.indices.clone(),
        batches: l.batches.clone(),
        bones: Vec::new(),
        facing: l.facing,
        colors: l.colors.clone(),
        uv1: l.uv1.clone(),
        far_uvs: l.far_uvs.clone(),
        density: l.density,
        dlt: l.dlt,
        anim: String::new(),    cast_shadows: l.cast_shadows,
        shadow_lod: l.shadow_lod,
        shadow_proxy: l.shadow_proxy,
    }
}

fn bounds(pos: &[u8]) -> ([f32; 3], [f32; 3]) {
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for i in 0..pos.len() / 12 {
        for a in 0..3 {
            let o = i * 12 + a * 4;
            let v = f32::from_le_bytes(pos[o..o + 4].try_into().unwrap());
            lo[a] = lo[a].min(v);
            hi[a] = hi[a].max(v);
        }
    }
    (lo, hi)
}

/// Which wheel a rim mesh belongs to.
///
/// ⚠ The corner suffix is not always straight after "rim": a car with wheel
/// options names the style in between, e.g. `..._rim_black_lf.mesh`. Matching
/// only `_rim_<corner>` misses those, and the rim then loads as an ordinary
/// body mesh and is drawn at the ORIGIN inside the car while the wheels stay
/// bare.
fn corner_of(name: &str) -> Option<String> {
    let n = name.strip_suffix(".mesh")?;
    if !n.contains("_rim") || n.contains("blur") {
        return None;
    }
    for c in ["lf", "rf", "lr", "rr"] {
        if n.ends_with(&format!("_{c}")) {
            return Some(c.to_uppercase());
        }
    }
    None
}

/// Rotate a mesh 180 degrees about +Y in place: (x, y, z) -> (-x, y, -z) for
/// positions, normals and tangents. Determinant +1, so the winding stays.
fn turn_about_y(lod: &mut Lod) {
    let flip = |buf: &mut Vec<u8>, stride: usize| {
        for i in 0..buf.len() / stride {
            for a in [0usize, 2] {
                let o = i * stride + a * 4;
                let v = -f32::from_le_bytes(buf[o..o + 4].try_into().unwrap());
                buf[o..o + 4].copy_from_slice(&v.to_le_bytes());
            }
        }
    };
    flip(&mut lod.positions, 12);
    flip(&mut lod.normals, 12);
    flip(&mut lod.tangents, 16);
}

/// Put a tyre on a wheel. ⚠ Mirroring flips winding: without reversing the
/// indices the mirrored tyres are back-face culled and the car looks like it
/// has two wheels.
/// The tyre material's FlexMask (the shared Tyre_Flex_Mask when it names
/// none), decoded and packed for the bone buffer (tyreflex.rs)
fn flex_mask(vfs: &mut Vfs, material: Option<&str>) -> Option<Vec<u32>> {
    let from_mat = material.and_then(|p| {
        let key = vfs.find(p, None)?;
        let d = vfs.read(&key);
        read_material_vfs(vfs, &d, &base_of(&key))?.slots.get("FlexMask").cloned()
    });
    let path = from_mat.unwrap_or_else(|| "content/cars/common_assets/parts/tyres/textures/common/Tyre_Flex_Mask.texture".into());
    let key = vfs.find(&path, None)?;
    let hdr = vfs.read(&key);
    let mips = vfs.read(&mips_key(&key));
    let t = read_texture(&hdr, &mips)?;
    let (w, h) = (t.width as usize, t.height as usize);
    let bytes = t.levels.first().map_or(t.data.len(), |l| l.bytes as usize).min(t.data.len());
    let mut px = vec![0u32; w * h];
    match t.format.as_str() {
        "bc7" => texture2ddecoder::decode_bc7(&t.data[..bytes], w, h, &mut px).ok()?,
        "bc1" => texture2ddecoder::decode_bc1(&t.data[..bytes], w, h, &mut px).ok()?,
        _ => return None,
    }
    crate::tyreflex::pack_mask(w, h, &px)
}

/// A material and what it inherits: map paths, numbers, vectors.
#[allow(clippy::type_complexity)]
pub(crate) fn material_vfs(vfs: &mut Vfs, d: &[u8], key: &str)
    -> Option<(HashMap<String, String>, HashMap<String, f32>, HashMap<String, Vec<f32>>)> {
    let m = read_material_vfs(vfs, d, &base_of(key))?;
    Some((m.slots, m.params, m.colors))
}

fn place_tyre(lod: &mut Lod, centre: [f32; 3], mirror: bool) {
    let n = lod.positions.len() / 12;
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for i in 0..n {
        for a in 0..3 {
            let o = i * 12 + a * 4;
            let v = f32::from_le_bytes(lod.positions[o..o + 4].try_into().unwrap());
            lo[a] = lo[a].min(v);
            hi[a] = hi[a].max(v);
        }
    }
    let src = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5];
    let sx = if mirror { -1.0 } else { 1.0 };
    for i in 0..n {
        for a in 0..3 {
            let o = i * 12 + a * 4;
            let mut v = f32::from_le_bytes(lod.positions[o..o + 4].try_into().unwrap()) - src[a];
            if a == 0 {
                v *= sx;
            }
            lod.positions[o..o + 4].copy_from_slice(&(v + centre[a]).to_le_bytes());
        }
    }
    if mirror {
        for i in 0..lod.normals.len() / 12 {
            let o = i * 12;
            let v = -f32::from_le_bytes(lod.normals[o..o + 4].try_into().unwrap());
            lod.normals[o..o + 4].copy_from_slice(&v.to_le_bytes());
        }
        for i in 0..lod.tangents.len() / 16 {
            let o = i * 16;
            let x = -f32::from_le_bytes(lod.tangents[o..o + 4].try_into().unwrap());
            lod.tangents[o..o + 4].copy_from_slice(&x.to_le_bytes());
            let w = -f32::from_le_bytes(lod.tangents[o + 12..o + 16].try_into().unwrap());
            lod.tangents[o + 12..o + 16].copy_from_slice(&w.to_le_bytes());
        }
        for t in 0..lod.indices.len() / 3 {
            lod.indices.swap(t * 3, t * 3 + 2);
        }
    }
}

/// Front and rear tyre mesh for this car, from its own .compatibletyres.
fn tyre_meshes(vfs: &mut Vfs) -> Option<(Option<String>, Option<String>)> {
    let mut sizes: Vec<String> = Vec::new();
    for p in vfs.list("presets", "compatibletyres") {
        let d = vfs.read(&p);
        let s = String::from_utf8_lossy(&d);
        for part in s.split(".tyre") {
            // ⚠ sizes are not all road-shaped: 235_45_17 but also 355_660_13
            let tail: String = part.chars().rev().take(14).collect::<String>().chars().rev().collect();
            if let Some(sz) = size_in(&tail) {
                if !sizes.contains(&sz) {
                    sizes.push(sz);
                }
            }
        }
    }
    if sizes.is_empty() {
        return None;
    }
    let front = sizes[0].clone();
    let rear = sizes.get(1).cloned().unwrap_or_else(|| front.clone());
    Some((
        vfs.find(&format!("tyre_{front}.mesh"), None),
        vfs.find(&format!("tyre_{rear}.mesh"), None),
    ))
}

/// The `<width>_<profile>_<rim>` size inside a tyre file name.
///
/// ⚠ Take the FIRST match scanning left to right, and never start mid-number:
/// keeping the last match instead turns 355_660_13 into 55_660_13, which then
/// matches no mesh at all and the car silently loses its tyres.
fn size_in(s: &str) -> Option<String> {
    let b: Vec<char> = s.chars().collect();
    for i in 0..b.len() {
        if i > 0 && b[i - 1].is_ascii_digit() {
            continue;
        }
        let rest: String = b[i..].iter().collect();
        let parts: Vec<&str> = rest.split('_').collect();
        if parts.len() >= 3 {
            let (a, c, d) = (parts[0], parts[1], parts[2]);
            if (2..=3).contains(&a.len())
                && a.chars().all(|x| x.is_ascii_digit())
                && (2..=3).contains(&c.len())
                && c.chars().all(|x| x.is_ascii_digit())
                && d.len() == 2
                && d.chars().all(|x| x.is_ascii_digit())
            {
                return Some(format!("{a}_{c}_{d}"));
            }
        }
    }
    None
}

/// Which compound's textures to fit, from the car's own physics tyre paths.
/// ⚠ Never just take the first .tyretextures found: once shared assets hold
/// more than one set, "first" is alphabetical and a road car wears F1 slicks.
fn tyre_textures(vfs: &mut Vfs) -> HashMap<String, String> {
    match fitted_tyre_textures(vfs) {
        Some(Some(p)) => return read_tyretextures(vfs, &p),
        Some(None) => return HashMap::new(),
        None => {}
    }
    let mut family = "road_".to_string();
    for p in vfs.list("presets", "compatibletyres") {
        {
            let d = vfs.read(&p);
            let s = String::from_utf8_lossy(&d).to_lowercase();
            if let Some(i) = s.find("tyres\\") {
                let rest = &s[i + 6..];
                let fam: String = rest.chars().take_while(|c| *c != '\\').collect();
                family = if fam.starts_with("f1") {
                    "f1".into()
                } else if fam.starts_with("racing") || fam.contains("slick") {
                    "racing".into()
                } else {
                    "road_".into()
                };
                break;
            }
        }
    }
    let mut hits: Vec<String> = vfs
        .table.entries
        .keys()
        .filter(|k| k.ends_with(".tyretextures"))
        .cloned()
        .collect();
    hits.sort();
    let pick = hits
        .iter()
        .find(|k| base_of(k).contains(&family))
        .or_else(|| hits.first())
        .cloned();
    match pick {
        Some(p) => read_tyretextures(vfs, &p),
        None => HashMap::new(),
    }
}

/// `.tyretextures`: f5 colour, f6 normal, f7 AO (f8 a second normal, f9-12
/// the motion-blurred set) -> the tyre material's slots.
fn read_tyretextures(vfs: &mut Vfs, p: &str) -> HashMap<String, String> {
    let mut out = HashMap::new();
    let d = vfs.read(p);
    fields(&d, 0, d.len(), |f, v| {
        if let Some((a, b)) = v.range() {
            let slot = match f {
                5 => "Base_BaseColorMap",
                6 => "Base_NormalMap",
                7 => "Base_AmbientOcclusionMap",
                _ => return,
            };
            out.insert(slot.to_string(), text(&d, (a, b)));
        }
    });
    out
}

/// Livery materials a design substitutes for the car's own.
fn design_overrides(vfs: &mut Vfs) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let enabled = preset_enabled_options(vfs);
    // the fitted rim design is applied to the rim batches by name instead
    let fitted_rim = fitted_rim_design(vfs);
    for f in default_designs(vfs) {
        if Some(&f) == fitted_rim.as_ref() {
            continue;
        }
        let db = vfs.read(&f);
        for slot in read_design(&db) {
            let m = slot.material.replace('\\', "/").to_lowercase();
            if !m.contains("/skins/") {
                continue; // the car's own material, not an override
            }
            // ⚠ An optional slot is only fitted when the preset enables it.
            // Applying every one put the AE86 Trueno's optional red interior
            // into a car the game shows with the standard dark-blue one.
            if slot.optional && !enabled.contains(&base_name_lower(&m)) {
                continue;
            }
            if let Some(p) = vfs.find(&m, None) {
                out.push((slot.id.clone(), p));
            }
        }
    }
    out
}

/// Apply every painted design slot. ⚠ The paint belongs to the RED splat
/// layer, not the base: base is only the fallback for wherever the splat map
/// is black, so painting it colours the trim and carbon too.
/// The game's contact shadows (see contact.rs): a body decal and one per
/// tyre, stamped flat on the ground the tyres stand on.
///
/// ⚠ The ground is the bottom of the placed TYRES, not y = 0 and not the
/// whole car's bounds: the floor quad sits at the scene's lowest point, which
/// is the tyre contact patch, and a decal 1 cm off it either z-fights or
/// floats visibly when the camera is low.
fn add_contact_decals(
    vfs: &mut Vfs,
    wheel_pos: &HashMap<String, [f32; 3]>,
    meshes: &mut Vec<MeshEntry>,
    textures: &mut Vec<TextureEntry>,
    materials: &mut Vec<MaterialEntry>,
    blob: &mut Vec<u8>,
) {
    let Some(a) = vfs.list("", "actor").into_iter().next() else { return };
    let actor = vfs.read(&a);
    if let Some(t) = crate::contact::read_tyres(&actor) {
        for m in materials.iter_mut().filter(|m| m.shader.as_deref().is_some_and(|s| s.eq_ignore_ascii_case("VehicleTyre"))) {
            m.params.insert("GlobalAo_AmbientOcclusion".into(), t.shade);
            m.params.insert("Sheen_Maximum".into(), t.sheen);
            for (n, v) in ["Base_Roughness", "Base_Reflectance", "Base_ClearCoat", "Base_ClearCoatRoughness"].iter().zip(t.base) {
                if v != 0.0 {
                    m.params.insert(n.to_string(), v);
                }
            }
        }
    }
    if crate::envc::var("EVOVIEW_NO_CONTACT").is_ok() {
        return;
    }
    let decals = crate::contact::read_actor(&actor);
    if decals.body.is_none() && decals.front.is_none() && decals.rear.is_none() {
        return;
    }
    let add = |blob: &mut Vec<u8>, data: &[u8]| -> [u64; 2] {
        let off = blob.len() as u64;
        blob.extend_from_slice(data);
        while blob.len() % 4 != 0 {
            blob.push(0);
        }
        [off, data.len() as u64]
    };
    // Lowest tyre vertex = the ground.
    let mut ground = f32::MAX;
    for m in meshes.iter().filter(|m| m.name.starts_with("tyre_")) {
        // chunks_exact, not bytemuck::cast_slice (panics on a range not a
        // multiple of 4 or unaligned - asset.rs Car::floats); a bogus range
        // reads as nothing
        if let Some(b) = m.positions.and_then(|[o, n]| blob.get(o as usize..o.checked_add(n)? as usize)) {
            for v in b.chunks_exact(12) {
                ground = ground.min(f32::from_le_bytes(v[4..8].try_into().unwrap()));
            }
        }
    }
    if ground == f32::MAX {
        ground = 0.0;
    }
    // A few mm up so the decal wins the depth test against the floor without
    // a depth bias; the blended pass does not write depth.
    let y = ground + 0.004;
    let mut push = |name: &str, d: &crate::contact::Decal, centres: &[(f32, f32)],
                    meshes: &mut Vec<MeshEntry>, textures: &mut Vec<TextureEntry>,
                    materials: &mut Vec<MaterialEntry>, blob: &mut Vec<u8>| {
        let Some(found) = vfs.find(&d.texture, None) else {
            eprintln!("contact shadow {name}: {} not found", d.texture);
            return;
        };
        let hdr = vfs.read(&found);
        let mips = vfs.read(&mips_key(&found));
        let Some(t) = read_texture(&hdr, &mips) else { return };
        // ⚠ Format 27 is 4 bpp and was read as BC1, but the shadow masks are
        // single-channel BC4: decoded as BC1 they come out as purple noise.
        let fmt = if t.format == "bc1" && crate::envc::var("EVOVIEW_CONTACT_BC1").is_err() {
            "bc4".to_string()
        } else {
            t.format.clone()
        };
        let data = add(blob, &t.data);
        textures.push(TextureEntry {
            name: base_of(&found).replace(".texture", ""),
            format: fmt, width: t.width, height: t.height, levels: t.levels, srgb: t.srgb, data,
        });
        let ti = textures.len() - 1;
        let file = format!("evoview_contact_{name}.material");
        let mut slots = HashMap::new();
        slots.insert("Base_BaseColorMap".to_string(), ti);
        let mut params = HashMap::new();
        params.insert("blendMode".to_string(), 1.0);
        let k = (name != "body") as usize;
        params.insert("SunExponent".to_string(), crate::contact::SUN[k] * d.sun);
        params.insert("AoExponent".to_string(), crate::contact::AO[k] * d.ao);
        materials.push(MaterialEntry {
            file: file.clone(),
            path: format!("evoview/contact/{file}"),
            shader: Some(crate::contact::SHADER.to_string()),
            slots, params, colors: HashMap::new(),
        });
        for (i, &(cx, cz)) in centres.iter().enumerate() {
            let q = crate::contact::quad(cx, y, cz, d.width, d.length);
            meshes.push(MeshEntry {
                name: format!("contact_{name}_{i}"),
                vertices: 4,
                batches: vec![Batch { name: String::new(), material: file.clone(),
                                      start: 0, count: 6 }],
                positions: Some(add(blob, &q.positions)),
                normals: Some(add(blob, &q.normals)),
                uvs: Some(add(blob, &q.uvs)),
                tangents: Some(add(blob, &q.tangents)),
                bone_idx: None,
                bone_wgt: None,
                indices: Some(add(blob, bytemuck::cast_slice(&q.indices))),
                xforms: Vec::new(),
                facing: 0,
                lod: None,
                lod_fade: [0.0; 4],
                shadow_mesh: None,
                colors: None,
                uv1: None,
                others: None,
            });
        }
        println!("contact shadow {name}: {:.2} x {:.2} m, {} decal(s), {}",
                 d.width, d.length, centres.len(), base_of(&found));
    };
    if let Some(d) = &decals.body {
        let had = textures.len();
        push("body", d, &[(0.0, d.z_offset)], meshes, textures, materials, blob);
        // the body's box is tall enough to stand on the tyres too: they
        // darken toward the road (material.rs, the tyre's `under`)
        if textures.len() > had {
            for m in materials.iter_mut().filter(|m| m.shader.as_deref().is_some_and(|s| s.eq_ignore_ascii_case("VehicleTyre"))) {
                m.slots.insert("BodyShadowMap".to_string(), had);
                m.colors.insert("BodyShadowBox".to_string(), vec![d.width, d.length, d.z_offset, d.height]);
                m.colors.insert("BodyShadowPower".to_string(), vec![crate::contact::SUN[0] * d.sun, crate::contact::AO[0] * d.ao, d.y_offset]);
            }
        }
    }
    let axle = |front: bool| -> Vec<(f32, f32)> {
        let mut v: Vec<(f32, f32)> = wheel_pos
            .iter()
            .filter(|(c, _)| c.ends_with('F') == front)
            .map(|(_, p)| (p[0], p[2] + 0.0))
            .collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        v
    };
    if let Some(d) = &decals.front {
        push("front", d, &axle(true), meshes, textures, materials, blob);
    }
    if let Some(d) = &decals.rear {
        push("rear", d, &axle(false), meshes, textures, materials, blob);
    }
}

/// The body colours the car's design offers (its EXT_SKIN slot's paint
/// options, lowercase file names) - what EVOVIEW_PAINT picks between.
pub(crate) fn body_paints(vfs: &mut Vfs) -> Vec<String> {
    let mut out = Vec::new();
    for f in default_designs(vfs) {
        let db = vfs.read(&f);
        for slot in read_design(&db) {
            if !slot.id.starts_with("EXT_SKIN") {
                continue;
            }
            for p in &slot.paints {
                let b = base_name_lower(p);
                if !out.contains(&b) {
                    out.push(b);
                }
            }
        }
    }
    out
}

fn apply_paints(vfs: &mut Vfs, materials: &mut [MaterialEntry]) {
    let wanted = crate::envc::var("EVOVIEW_PAINT").unwrap_or_default().to_lowercase();
    let chosen = preset_paints(vfs);
    // materials the preset paints channel by channel (apply_preset_paints)
    let by_preset: std::collections::HashSet<String> = preset_material_paints(vfs)
        .into_iter().map(|(m, _)| m).collect();
    let mut painted = 0usize;
    for f in default_designs(vfs) {
        let db = vfs.read(&f);
        for slot in read_design(&db) {
            if slot.paints.is_empty() {
                continue;
            }
            // ⚠ A material the preset lists is painted per channel below. This
            // name-matching pass always writes the PRIMARY layer, so where the
            // preset paints only another channel it put that colour on the
            // whole part: the STO's blue centre-lock (channel 3) turned its
            // black rims solid blue.
            let target_m = base_name_lower(&slot.material).trim_end_matches(".material").to_string();
            let hand_picked = !wanted.is_empty() && slot.id.starts_with("EXT_SKIN");
            if by_preset.contains(&target_m) && !hand_picked {
                continue;
            }
            // what the preset selects wins; the design's first option is only
            // a fallback
            let mut pick = slot
                .paints
                .iter()
                .find(|p| {
                    let b = p.replace('\\', "/").rsplit('/').next().unwrap_or(p).to_lowercase();
                    chosen.contains(&b)
                })
                .cloned()
                .unwrap_or_else(|| slot.paints[0].clone());
            // ⚠ starts_with, not ==. A trim can paint a DIFFERENT body
            // material - the AE86 "Kouki" uses EXT_SKIN_KOUKI_1 - so an exact
            // match silently skipped the override on exactly the trims that
            // needed it, and the car came out in its showroom colour.
            if !wanted.is_empty() && slot.id.starts_with("EXT_SKIN") {
                if let Some(m) = slot
                    .paints
                    .iter()
                    .find(|p| p.to_lowercase().contains(&wanted))
                {
                    pick = m.clone();
                }
            }
            let Some(pf) = vfs.find(&pick, None) else { continue };
            let pb = vfs.read(&pf);
            let Some(paint) = read_paint(&pb) else { continue };
            let target = slot
                .material
                .replace('\\', "/")
                .rsplit('/')
                .next()
                .unwrap_or_default()
                .to_lowercase()
                .replace(".material", "");
            for m in materials.iter_mut() {
                if m.file.to_lowercase().replace(".material", "") != target {
                    continue;
                }
                // ⚠ The options can belong to a SECONDARY channel - the
                // Camaro's and STO's lists are centre-lock colours - and
                // painting them onto the primary layer made silver rims of
                // black ones.
                if let Some(ch @ 1..=2) = slot.paint_channel {
                    let layer = if ch == 1 { "Green" } else { "Blue" };
                    apply_paint_layer(m, layer, &paint);
                    painted += 1;
                    println!("  paint {:9} {:32} -> {} ({layer})", slot.id, paint.name, target);
                    continue;
                }
                let layer = if m.slots.contains_key("SpatMap") { "Red" } else { "Base" };
                m.colors.insert(
                    format!("{layer}_Basecolor"),
                    vec![paint.rgb[0], paint.rgb[1], paint.rgb[2], 1.0],
                );
                if layer != "Base" {
                    m.params.insert(format!("{layer}OverrideReplace_BaseColor"), 1.0);
                    m.params.insert(format!("{layer}OverrideMultiply_BaseColor"), 0.0);
                }
                if paint.ignore_material {
                    painted += 1;
                    continue;
                }
                m.params.insert(format!("{layer}_ClearCoatRoughness"), paint.clearcoat_rough);
                m.params.insert(format!("{layer}_NormalScale"), paint.normal_intensity);
                m.params.insert(format!("{layer}_Metalness"), paint.metallic);
                m.params.insert(format!("{layer}_Roughness"), paint.roughness);
                let cc = if paint.clearcoat > 0.0 { paint.clearcoat } else { 1.0 };
                m.params.insert(format!("{layer}_ClearCoat"), cc);
                m.params.insert("ClearCoat".into(), cc);
                painted += 1;
                println!(
                    "  paint {:9} {:32} rgb=[{:.3}, {:.3}, {:.3}] -> {}",
                    slot.id, paint.name, paint.rgb[0], paint.rgb[1], paint.rgb[2], target
                );
            }
        }
    }
    painted += apply_preset_paints(vfs, materials, &wanted);
    painted += apply_paint_links(vfs, materials);
    println!("paints: {painted}");
}

/// The visual preset's own per-material paint choice.
///
/// VisualCarPresetData.multilayer_material_states (field 8) is a list of
/// { 1 material_replacement_path, 2/3/4 primary/secondary/tertiary channel
/// state { 10 oem_color_path } } (Customization.proto in the exe). The
/// primary/secondary/tertiary channels drive the Red/Green/Blue layers.
///
/// ⚠ This is the ONLY place that says which colour goes on which material.
/// The design-slot pass above matches paint NAMES against the preset, and a
/// slot that offers both colours the preset uses (Caterham: red body, black
/// option panels) got whichever the design listed first - a black Caterham.
fn preset_material_paints(vfs: &mut Vfs) -> Vec<(String, [Option<String>; 3])> {
    let Some(preset) = pick_visual_preset(vfs) else { return Vec::new() };
    let d = vfs.read(&preset);
    let mut out = Vec::new();
    fields(&d, 0, d.len(), |f, v| {
        let (8, Some((s, e))) = (f, v.range()) else { return };
        let mut mat = String::new();
        let mut ch: [Option<String>; 3] = [None, None, None];
        fields(&d, s, e, |cf, cv| {
            let Some((a, b)) = cv.range() else { return };
            match cf {
                1 => mat = text(&d, (a, b)),
                2..=4 => fields(&d, a, b, |sf, sv| {
                    if let (10, Some(r)) = (sf, sv.range()) {
                        let path = text(&d, r);
                        if !path.is_empty() {
                            ch[cf as usize - 2] = Some(path);
                        }
                    }
                }),
                _ => {}
            }
        });
        if !mat.is_empty() {
            let base = mat.replace('\\', "/").rsplit('/').next().unwrap_or_default()
                .to_lowercase().replace(".material", "");
            out.push((base, ch));
        }
    });
    out
}

/// Material files the visual preset switches on as options:
/// multilayer_material_states (field 8) with is_optional_enabled (field 5),
/// and what follows them in the designs. ⚠ The preset names one material of an
/// option: the red seats of the drift Supra had their middles in the standard
/// cloth, and 28 looks of 17 cars wore half a trim.
fn preset_enabled_options(vfs: &mut Vfs) -> std::collections::HashSet<String> {
    let mut out = std::collections::HashSet::new();
    let Some(preset) = pick_visual_preset(vfs) else { return out };
    let d = vfs.read(&preset);
    fields(&d, 0, d.len(), |f, v| {
        let (8, Some((s, e))) = (f, v.range()) else { return };
        let mut mat = String::new();
        let mut on = false;
        fields(&d, s, e, |cf, cv| match (cf, cv) {
            (1, Val::Bytes(a, b)) => mat = text(&d, (a, b)),
            (5, Val::Varint(x)) => on = x != 0,
            _ => {}
        });
        if on && !mat.is_empty() {
            out.insert(base_name_lower(&mat));
        }
    });
    if !out.is_empty() {
        for f in default_designs(vfs) {
            let slots = read_design(&vfs.read(&f));
            let more = followers(&slots, &out);
            out.extend(more);
        }
    }
    out
}

/// The materials that go with the options in `on`.
fn followers(slots: &[Slot], on: &std::collections::HashSet<String>) -> Vec<String> {
    let lead: std::collections::HashSet<u64> = slots.iter()
        .filter(|s| s.group != 0 && !s.follows && on.contains(&base_name_lower(&s.material)))
        .map(|s| s.group).collect();
    slots.iter().filter(|s| s.follows && lead.contains(&s.group)).map(|s| base_name_lower(&s.material)).collect()
}

/// Design channels that are LINKED to another material's channel (mode 3).
///
/// ⚠ This is what makes a "Solid" rim solid: the M2's 930M Solid design links
/// the rim's second channel (the machined faces) to its first, so both wear
/// the preset's Black Gloss; the Bicolour design leaves it unlinked and the
/// faces keep their machined finish. Without the link every solid rim
/// rendered two-tone. Runs after the preset paints, copying what the source
/// channel actually received.
fn apply_paint_links(vfs: &mut Vfs, materials: &mut [MaterialEntry]) -> usize {
    let mut chosen: HashMap<String, [Option<String>; 3]> = preset_material_paints(vfs)
        .into_iter().collect();
    // (a body colour picked by hand is copied too, not the preset's)
    let wanted = crate::envc::var("EVOVIEW_PAINT").unwrap_or_default().to_lowercase();
    if !wanted.is_empty() {
        for f in default_designs(vfs) {
            for slot in read_design(&vfs.read(&f)) {
                let pick = slot.paints.iter().find(|p| p.to_lowercase().contains(&wanted));
                if let Some(p) = pick.filter(|_| slot.id.starts_with("EXT_SKIN")) {
                    let key = base_name_lower(&slot.material).trim_end_matches(".material").to_string();
                    chosen.entry(key).or_default()[slot.paint_channel.unwrap_or(0)] = Some(p.clone());
                }
            }
        }
    }
    let mut n = 0;
    for f in default_designs(vfs) {
        let db = vfs.read(&f);
        for slot in read_design(&db) {
            let target = base_name_lower(&slot.material).trim_end_matches(".material").to_string();
            for (ch, src, src_ch) in &slot.links {
                let src_key = base_name_lower(src).trim_end_matches(".material").to_string();
                let Some(path) = chosen.get(&src_key).and_then(|c| c[*src_ch].clone()) else { continue };
                let Some(pf) = vfs.find(&path, None) else { continue };
                let pb = vfs.read(&pf);
                let Some(paint) = read_paint(&pb) else { continue };
                for m in materials.iter_mut() {
                    let by_path = base_name_lower(&m.path).trim_end_matches(".material").to_string();
                    let by_file = m.file.to_lowercase().trim_end_matches(".material").to_string();
                    if by_path != target && by_file != target {
                        continue;
                    }
                    let layer = match ch {
                        0 if m.slots.contains_key("SpatMap")
                            || m.params.get("Splatmap_UseConstant").copied().unwrap_or(0.0) > 0.5 => "Red",
                        0 => "Base",
                        1 => "Green",
                        _ => "Blue",
                    };
                    apply_paint_layer(m, layer, &paint);
                    n += 1;
                    println!("  linked paint {:6} {:32} -> {} (from {} ch{})",
                             layer, paint.name, target, src_key, src_ch);
                }
            }
        }
    }
    n
}

/// Write one paint into a material's layer.
fn apply_paint_layer(m: &mut MaterialEntry, layer: &str, paint: &Paint) {
    m.colors.insert(format!("{layer}_Basecolor"),
                    vec![paint.rgb[0], paint.rgb[1], paint.rgb[2], 1.0]);
    // A customization colour IS the layer's colour, whatever blend mode the
    // material was authored with (many ship neither replace nor multiply).
    if layer != "Base" {
        m.params.insert(format!("{layer}OverrideReplace_BaseColor"), 1.0);
        m.params.insert(format!("{layer}OverrideMultiply_BaseColor"), 0.0);
    }
    if paint.ignore_material {
        return;
    }
    m.params.insert(format!("{layer}_ClearCoatRoughness"), paint.clearcoat_rough);
    m.params.insert(format!("{layer}_NormalScale"), paint.normal_intensity);
    m.params.insert(format!("{layer}_Metalness"), paint.metallic);
    m.params.insert(format!("{layer}_Roughness"), paint.roughness);
    let cc = if paint.clearcoat > 0.0 { paint.clearcoat } else { 1.0 };
    m.params.insert(format!("{layer}_ClearCoat"), cc);
    if layer == "Red" || layer == "Base" {
        m.params.insert("ClearCoat".into(), cc);
    }
}

fn apply_preset_paints(vfs: &mut Vfs, materials: &mut [MaterialEntry], wanted: &str) -> usize {
    // Only materials a design slot offers paints for are customizable. A
    // livery material the preset also lists (Huracan ST EVO2
    // ext_skin_presentation -> Verde STO) keeps its printed livery.
    let mut paintable: std::collections::HashSet<String> = std::collections::HashSet::new();
    for f in default_designs(vfs) {
        let db = vfs.read(&f);
        for slot in read_design(&db) {
            if !slot.paints.is_empty() {
                paintable.insert(slot.material.replace('\\', "/").rsplit('/').next()
                    .unwrap_or_default().to_lowercase().replace(".material", ""));
            }
        }
    }
    let mut n = 0;
    for (target, ch) in preset_material_paints(vfs) {
        if !paintable.contains(&target) {
            continue;
        }
        for (i, path) in ch.iter().enumerate() {
            let Some(path) = path else { continue };
            // EVOVIEW_PAINT picks the body colour by hand; leave it alone.
            if i == 0 && !wanted.is_empty() && target.starts_with("ext_skin") {
                continue;
            }
            let Some(pf) = vfs.find(path, None) else { continue };
            let pb = vfs.read(&pf);
            let Some(paint) = read_paint(&pb) else { continue };
            for m in materials.iter_mut() {
                // Livery overrides are renamed to their slot id, so match the
                // source path as well as the file name.
                let by_path = m.path.replace('\\', "/").rsplit('/').next().unwrap_or_default()
                    .to_lowercase().replace(".material", "");
                let by_file = m.file.to_lowercase().replace(".material", "");
                if by_path != target && by_file != target {
                    continue;
                }
                let layer = match i {
                    0 if m.slots.contains_key("SpatMap")
                        || m.params.get("Splatmap_UseConstant").copied().unwrap_or(0.0) > 0.5 => "Red",
                    0 => "Base",
                    1 => "Green",
                    _ => "Blue",
                };
                apply_paint_layer(m, layer, &paint);
                n += 1;
                println!("  preset paint {:6} {:32} rgb=[{:.3}, {:.3}, {:.3}] -> {}",
                         layer, paint.name, paint.rgb[0], paint.rgb[1], paint.rgb[2], target);
            }
        }
    }
    n
}

// ------------------------------------------------------------- fx helpers --
// Narrow doors for fxdata.rs / dash.rs, which read the effect data (lights,
// LEDs, particles, displays) after the car itself is loaded.

/// Decode one texture (an engine reference) into the car's tables, deduped
/// through `tex_index` so livery reloads and TexCache see a stable source.
pub(crate) fn push_fx_texture(
    vfs: &mut Vfs,
    reference: &str,
    blob: &mut Vec<u8>,
    textures: &mut Vec<TextureEntry>,
    tex_index: &mut HashMap<String, usize>,
) -> Option<usize> {
    let found = vfs.find(reference, None)?;
    if let Some(&i) = tex_index.get(&found) {
        return Some(i);
    }
    let t = vfs.texture(&found, 0)?;
    let data = vfs.elsewhere(&found, 0, &t).unwrap_or_else(|| {
        let off = blob.len() as u64;
        blob.extend_from_slice(&t.data);
        while blob.len() % 4 != 0 {
            blob.push(0);
        }
        [off, t.data.len() as u64]
    });
    textures.push(TextureEntry {
        name: base_of(&found).replace(".texture", ""),
        format: t.format, width: t.width, height: t.height, levels: t.levels, srgb: t.srgb,
        data,
    });
    let i = textures.len() - 1;
    tex_index.insert(found, i);
    Some(i)
}

/// A material's (shader, texture slot -> reference, scalar params, vectors).
pub(crate) fn fx_material(vfs: &mut Vfs, d: &[u8], file: &str)
    -> Option<(Option<String>, HashMap<String, String>, HashMap<String, f32>, HashMap<String, Vec<f32>>)> {
    let m = read_material_vfs(vfs, d, file)?;
    Some((m.shader, m.slots, m.params, m.colors))
}

#[cfg(test)]
mod node_xf_tests {
    use super::{trs, untrs};

    #[test]
    fn untrs_round_trips() {
        for e in [[0.0, -13.05, 0.0], [160.3, -77.9, -161.5], [5.6, -72.2, -3.8], [180.0, 26.4, 180.0], [30.0, 90.0, 10.0], [-40.0, 20.0, 75.0]] {
            for s in [[1.0, 1.0, 1.0], [1.26, 1.26, 1.26], [2.0, 0.5, 1.5]] {
                let m = trs([86.1, 17.3, -352.5], e, s);
                let (p, e2, s2) = untrs(m);
                let m2 = trs(p, e2, s2);
                assert!(m.abs_diff_eq(m2, 1e-3), "{e:?} {s:?} -> {e2:?} {s2:?}");
            }
        }
    }
}

// ------------------------------------------------------------- tex audit --

/// `--tex-audit <content.kspkg>`: every `.texture` in the package through the
/// same decode the renderer uses, and every way one can come out wrong:
/// header / payload missing, unknown format, no levels, truncated or short mip
/// chains (distant shimmer), all-zero payloads, non-finite floats. One line per
/// problem texture (TEXAUDIT kind key detail) and a summary. The last line,
/// `TEXAUDIT PROBLEMS n`, counts only what would render wrong: editor / dev UI
/// content is left out, and so are the formats with loaders of their own (30
/// irradiance volumes, 8 / 11 the IBL tables) and the short chains that
/// mipfill.rs completes at upload. Rerun after a game update.
///
/// `pkg_path` may also be a folder of loose files (a mods folder, an unpacked
/// mod): every `.texture` under it, keyed by its path below the folder.
pub fn tex_audit(pkg_path: &Path) {
    // (key -> package entry) or (key -> file on disk)
    let pkg = if pkg_path.is_dir() { None } else {
        match crate::pkg::Package::open_filtered(pkg_path, &["content\\"]) {
            Ok(p) => Some(p),
            Err(e) => {
                println!("TEXAUDIT cannot-open {} {e}", pkg_path.display());
                println!("TEXAUDIT PROBLEMS 1");
                return;
            }
        }
    };
    let mut files: HashMap<String, PathBuf> = HashMap::new();
    if pkg.is_none() {
        let mut stack = vec![pkg_path.to_path_buf()];
        while let Some(d) = stack.pop() {
            let Ok(rd) = std::fs::read_dir(&d) else { continue };
            for e in rd.flatten() {
                let p = e.path();
                if p.is_dir() {
                    stack.push(p);
                } else if let Ok(rel) = p.strip_prefix(pkg_path) {
                    files.insert(rel.to_string_lossy().to_lowercase().replace('/', "\\"), p);
                }
            }
        }
    }
    let read = |k: &str| -> Vec<u8> {
        match pkg.as_ref() {
            Some(pk) => pk.by_path.get(k).map(|e| pk.read(*e)).unwrap_or_default(),
            None => files.get(k).and_then(|p| std::fs::read(p).ok()).unwrap_or_default(),
        }
    };
    let mut keys: Vec<String> = match pkg.as_ref() {
        Some(pk) => pk.by_path.keys().filter(|k| k.ends_with(".texture")).cloned().collect(),
        None => files.keys().filter(|k| k.ends_with(".texture")).cloned().collect(),
    };
    keys.sort();
    let mut counts: std::collections::BTreeMap<&'static str, usize> = Default::default();
    let mut fmts: std::collections::BTreeMap<u64, usize> = Default::default();
    let bump = |c: &mut std::collections::BTreeMap<&'static str, usize>, k: &'static str| *c.entry(k).or_default() += 1;
    let mut problems = 0usize;
    for key in &keys {
        let rendered = !key.contains(r"content\editor\") && !key.contains(r"content\devui\");
        let mut problem = |what: &str, detail: String| {
            println!("TEXAUDIT {what} {key} {detail}");
            if rendered {
                problems += 1;
            }
        };
        let hdr = read(key);
        let mk = mips_key(&key);
        let mut raw = read(&mk);
        // a package's missing payload may sit in the game's loose override
        // root (Vfs::over_loose), as mods with their own textures ship it
        if raw.is_empty() && pkg.is_some() {
            if let Some(home) = crate::envc::var_os("USERPROFILE") {
                let p = Path::new(&home).join("Saved Games").join("ACE").join("mods").join(&mk);
                raw = std::fs::read(p).unwrap_or_default();
            }
        }
        let (mut w, mut h, mut mips, mut fmt, mut faces) = (0u64, 0u64, 1u64, 0u64, 1u64);
        fields(&hdr, 0, hdr.len(), |f, v| match (f, v) {
            (1, Val::Varint(n)) => w = n,
            (2, Val::Varint(n)) => h = n,
            (3, Val::Varint(n)) => mips = n,
            (4, Val::Varint(n)) => fmt = n,
            (6, Val::Varint(n)) => faces = n,
            _ => {}
        });
        *fmts.entry(fmt).or_default() += 1;
        if faces == 6 {
            bump(&mut counts, "cubemap (separate path)");
            continue;
        }
        if hdr.is_empty() || w == 0 || h == 0 {
            problem("bad-header", format!("{w}x{h}"));
            bump(&mut counts, "bad header");
            continue;
        }
        if raw.is_empty() {
            // a car's generated thumbnail: the game renders its own, and
            // nothing in evoview draws it
            if key.contains(r"\generated\thumbnails\") {
                bump(&mut counts, "generated thumbnail header only (game renders it)");
                continue;
            }
            problem("no-payload", format!("{w}x{h} fmt {fmt}"));
            bump(&mut counts, "no payload");
            continue;
        }
        let Some((kind, _, _, _)) = format_of(fmt) else {
            if matches!(fmt, 30 | 8 | 11) {
                bump(&mut counts, "own loader (irradiance volumes / IBL tables)");
            } else {
                problem("unknown-format", format!("{w}x{h} fmt {fmt}"));
                bump(&mut counts, "unknown format");
            }
            continue;
        };
        let Some(t) = read_texture_lod_inner(&hdr, &raw, 0, 0) else {
            problem("decode-failed", format!("{w}x{h} {kind}"));
            bump(&mut counts, "decode failed");
            continue;
        };
        if t.levels.is_empty() {
            problem("no-levels", format!("{w}x{h} {kind} payload {} B", raw.len()));
            bump(&mut counts, "no levels");
            continue;
        }
        // (a payload holding just the tail of its chain decodes from the
        // first level it has: smaller, not wrong)
        let first = mips as usize - t.levels.len().min(mips as usize);
        let tail = first > 0 && t.width == ((w as u32) >> first).max(1);
        if (t.levels.len() as u64) < mips && !tail {
            problem("truncated", format!("{w}x{h} {kind} {}/{} levels, payload {} B", t.levels.len(), mips, raw.len()));
            bump(&mut counts, "truncated chain");
        } else if tail {
            bump(&mut counts, "tail-only payload (decoded from its first level)");
        }
        let last = t.levels.last().unwrap();
        if last.width.max(last.height) > 16 && w.max(h) > 64 {
            println!("TEXAUDIT short-chain {key} {w}x{h} {kind} smallest {}x{}", last.width, last.height);
            bump(&mut counts, "short chain (completed at upload)");
        }
        let l0 = t.levels[0].bytes as usize;
        if t.data[..l0.min(t.data.len())].iter().all(|&b| b == 0) {
            println!("TEXAUDIT all-zero {key} {w}x{h} {kind}");
            bump(&mut counts, "all-zero level 0");
        }
        if kind == "rgba16f" {
            let bad = t.data.chunks_exact(2).filter(|c| {
                let v = u16::from_le_bytes([c[0], c[1]]);
                (v & 0x7c00) == 0x7c00
            }).count();
            if bad > 0 {
                problem("non-finite", format!("{w}x{h} {bad} half(s)"));
                bump(&mut counts, "non-finite floats");
            }
        }
        bump(&mut counts, "checked");
    }
    println!("TEXAUDIT SUMMARY {} textures", keys.len());
    for (k, n) in &counts {
        println!("TEXAUDIT   {k}: {n}");
    }
    for (f, n) in &fmts {
        println!("TEXAUDIT   format {f} ({}): {n}", format_of(*f).map_or("UNKNOWN", |x| x.0));
    }
    println!("TEXAUDIT PROBLEMS {problems}");
}

/// `--mat-audit <content.kspkg | mod .kspkg | folder>`: every `.material`'s
/// shader template, counted per tree (cars / tracks / other), each marked
/// whether evoview models it (track.rs KNOWN, material.rs CAR_SHADERS) or
/// falls back to a generic PBR surface. A material with a parent (f20) has
/// the parent's shader.
pub fn mat_audit(path: &Path, known_track: &[&str], known_car: &[&str]) {
    let pkg = if path.is_dir() { None } else {
        match crate::pkg::Package::open_filtered(path, &["content\\"]) {
            Ok(p) => Some(p),
            Err(e) => {
                println!("MATAUDIT cannot-open {} {e}", path.display());
                return;
            }
        }
    };
    let mut files: HashMap<String, PathBuf> = HashMap::new();
    if pkg.is_none() {
        let mut stack = vec![path.to_path_buf()];
        while let Some(d) = stack.pop() {
            let Ok(rd) = std::fs::read_dir(&d) else { continue };
            for e in rd.flatten() {
                let p = e.path();
                if p.is_dir() {
                    stack.push(p);
                } else if let Ok(rel) = p.strip_prefix(path) {
                    files.insert(rel.to_string_lossy().to_lowercase().replace('/', "\\"), p);
                }
            }
        }
    }
    let keys: Vec<String> = match pkg.as_ref() {
        Some(pk) => pk.by_path.keys().filter(|k| k.ends_with(".material")).cloned().collect(),
        None => files.keys().filter(|k| k.ends_with(".material")).cloned().collect(),
    };
    // EVOVIEW_MATAUDIT_REFS=<text>: every non-texture file naming it (who
    // uses a material)
    if let (Ok(want), Some(pk)) = (crate::envc::var("EVOVIEW_MATAUDIT_REFS"), pkg.as_ref()) {
        let w = want.to_lowercase().into_bytes();
        let mut n = 0;
        for k in pk.by_path.keys() {
            if k.ends_with(".texturemips") || k.ends_with(".texture") || k.ends_with(".bank") {
                continue;
            }
            let d = pk.read(pk.by_path[k]);
            let low: Vec<u8> = d.iter().map(|b| b.to_ascii_lowercase()).collect();
            if low.windows(w.len()).any(|x| x == &w[..]) {
                println!("MATREF {k}");
                n += 1;
            }
        }
        println!("MATREF {n} file(s)");
    }
    let mut counts: std::collections::BTreeMap<(String, String), (usize, String)> = Default::default();
    let read = |k: &str| match pkg.as_ref() {
        Some(pk) => pk.by_path.get(k).map(|e| pk.read(*e)),
        None => files.get(k).and_then(|p| std::fs::read(p).ok()),
    };
    for k in &keys {
        let d = read(k).unwrap_or_default();
        let tree = if k.contains(r"\cars\") { "cars" } else if k.contains(r"\tracks\") { "tracks" } else { "other" };
        let mut m = read_material(&d, k);
        if let Some(p) = m.as_ref().and_then(|m| read(&norm_mat_path(m.base.as_ref()?).replace('/', "\\"))) {
            m = read_material(&p, k);
        }
        let sh = m.and_then(|m| m.shader).map_or_else(|| "(none)".to_string(), |s| s.to_lowercase());
        // EVOVIEW_MATAUDIT_LIST=<shader>: every material on it
        if crate::envc::var("EVOVIEW_MATAUDIT_LIST").map_or(false, |v| v.eq_ignore_ascii_case(&sh)) {
            println!("MATLIST {sh} {k}");
        }
        let e = counts.entry((tree.to_string(), sh)).or_insert((0, k.clone()));
        e.0 += 1;
    }
    let mut unmodelled = 0usize;
    for ((tree, sh), (n, ex)) in &counts {
        let known = sh.contains("glass") || match tree.as_str() {
            "cars" => known_car.contains(&sh.as_str()) || known_track.contains(&sh.as_str()),
            _ => known_track.contains(&sh.as_str()) || known_car.contains(&sh.as_str()),
        };
        if !known {
            unmodelled += n;
        }
        println!("MATAUDIT {tree:6} {:9} {n:6}  {sh}  e.g. {ex}", if known { "modelled" } else { "GENERIC" });
    }
    println!("MATAUDIT {} materials, {unmodelled} on a shader evoview draws as generic PBR", keys.len());
}

/// Physics parity audit hooks (tools/parity.py):
/// - EVOVIEW_READ_DUMP=<dir>: every file read is also written there (key with
///   separators made '#'), so the audit can decode exactly what was loaded;
/// - EVOVIEW_PERTURB=<key suffix>@<byte offset>:<f32|f64|varint>: one value in
///   that file nudged (floats x1.25, or 0.5 when 0; varints +1, bools flipped)
///   to see whether anything evoview computes depends on it.
fn perturb_hooks(key: &str, r: &mut Vec<u8>) {
    if let Some(dir) = crate::envc::var_os("EVOVIEW_READ_DUMP") {
        let name: String = key.chars().map(|c| if c == '\\' || c == '/' || c == ':' { '#' } else { c }).collect();
        let _ = std::fs::write(std::path::Path::new(&dir).join(name), &r[..]);
    }
    let Ok(spec) = crate::envc::var("EVOVIEW_PERTURB") else { return };
    let Some((suffix, rest)) = spec.rsplit_once('@') else { return };
    if !key.to_lowercase().replace('/', "\\").ends_with(&suffix.to_lowercase().replace('/', "\\")) {
        return;
    }
    let Some((off, kind)) = rest.split_once(':') else { return };
    let Ok(o) = off.parse::<usize>() else { return };
    match kind {
        "f32" if o + 4 <= r.len() => {
            let v = f32::from_le_bytes(r[o..o + 4].try_into().unwrap());
            let n = if v == 0.0 { 0.5 } else { v * 1.25 };
            r[o..o + 4].copy_from_slice(&n.to_le_bytes());
            eprintln!("perturb: {key}@{o} f32 {v} -> {n}");
        }
        "f64" if o + 8 <= r.len() => {
            let v = f64::from_le_bytes(r[o..o + 8].try_into().unwrap());
            let n = if v == 0.0 { 0.5 } else { v * 1.25 };
            r[o..o + 8].copy_from_slice(&n.to_le_bytes());
            eprintln!("perturb: {key}@{o} f64 {v} -> {n}");
        }
        // a one-byte varint only (the audit offers no others): 0<->1, else +1
        "varint" if o < r.len() && r[o] < 0x7f => {
            let v = r[o];
            r[o] = if v <= 1 { 1 - v } else { v + 1 };
            eprintln!("perturb: {key}@{o} varint {v} -> {}", r[o]);
        }
        _ => {}
    }
}

#[cfg(test)]
#[path = "mechpresetxc.rs"]
mod mechpresetxc;

#[cfg(test)]
mod layout_container_tests {
    use super::container_for_layout;

    #[test]
    fn a_layout_container_is_only_its_own_layouts() {
        let c = |n: &str| format!("content/tracks/ks_nordsc_s7bo/containers/{n}.scene");
        assert!(container_for_layout(&c("layout_endurance"), Some("endurance")));
        assert!(!container_for_layout(&c("layout_endurance_cup"), Some("endurance")));
        assert!(container_for_layout(&c("layout_endurance_cup"), Some("endurance_cup")));
        // other containers still go by the name
        assert!(container_for_layout(&c("pitlane_zones_endurance"), Some("endurance")));
        assert!(container_for_layout(&c("bridges_nords"), Some("nordschleife")));
        assert!(!container_for_layout(&c("layout_endurance"), None));
    }
}

#[cfg(test)]
mod format_tests {
    /// An option switched on brings what follows its lead, and nothing of the
    /// other options or of what does not follow.
    #[test]
    fn an_option_brings_its_followers() {
        let s = |m: &str, group, follows| super::Slot { id: "A".into(), material: format!("content/x/{m}.material"), paints: vec![],
            optional: true, group, follows, links: vec![], paint_channel: None };
        let all = [s("leather_1", 1, false), s("leather_2", 1, true), s("red_1", 2, false), s("red_2", 2, true), s("red_3", 2, false), s("loose", 0, true)];
        let on = |m: &str| [format!("{m}.material")].into_iter().collect::<std::collections::HashSet<_>>();
        assert_eq!(super::followers(&all, &on("red_1")), ["red_2.material"]);
        assert_eq!(super::followers(&all, &on("leather_1")), ["leather_2.material"]);
        // (a follower alone leads nothing)
        assert!(super::followers(&all, &on("red_2")).is_empty() && super::followers(&all, &on("loose")).is_empty());
    }

    /// Files read in one go, whole, from a byte on, to a byte and in parts,
    /// are the files read one by one.
    #[test]
    fn a_batch_is_the_files_one_by_one() {
        const KEY: [u8; 8] = [0xc1, 0x35, 0x11, 0x7d, 0xa9, 0x21, 0x97, 0x9f];
        let xor = |b: &[u8]| -> Vec<u8> { b.iter().enumerate().map(|(i, x)| x ^ KEY[i % 8]).collect() };
        let (mut data, mut table) = (Vec::new(), Vec::new());
        let sizes = [5usize, 0, 70_000, 3, 200_000, 9_000_000, 17, 40_000, 1];
        for (i, &n) in sizes.iter().enumerate() {
            let plain = i % 3 == 2;
            // (every fourth one after a hole too wide to read over)
            data.resize(data.len() + if i % 4 == 3 { 100_000 } else { 13 }, 0xee);
            let body: Vec<u8> = (0..n).map(|k| (k * 7 + i * 31 + k / 256) as u8).collect();
            let mut b = [0u8; 256];
            let name = format!("content\\tracks\\t\\f{i}.{}", if plain { "texturemips" } else { "mesh" });
            b[..name.len()].copy_from_slice(name.as_bytes());
            b[240..244].copy_from_slice(&(n as u32).to_le_bytes());
            b[248..256].copy_from_slice(&(data.len() as u64).to_le_bytes());
            table.extend(xor(&b));
            data.extend(if plain { body } else { xor(&body) });
        }
        while table.len() < 64 << 20 {
            table.extend_from_slice(&KEY.repeat(32));
        }
        data.extend(table);
        let f = std::env::temp_dir().join(format!("evoview_batch_{}.kspkg", std::process::id()));
        std::fs::write(&f, data).unwrap();
        let mut vfs = super::Vfs::package_track(crate::pkg::Package::open(&f).unwrap(), "t");
        let keys: Vec<String> = (0..sizes.len()).map(|i| format!("content/tracks/t/f{i}.{}", if i % 3 == 2 { "texturemips" } else { "mesh" })).collect();
        let one: Vec<Vec<u8>> = keys.iter().map(|k| vfs.read(k)).collect();
        assert!(one.iter().zip(&sizes).all(|(o, n)| o.len() == *n) && one[4][300] == (300 * 7 + 4 * 31 + 1) as u8);
        assert_eq!(vfs.read_par(&keys, |b| b.to_vec()), one);
        // the table shared by the whole archive says the same
        let shared = super::Vfs::package_track(crate::pkg::Package::open_whole(&f).unwrap(), "t");
        assert_eq!(shared.read_starts(&keys, 60_000), one.iter().map(|b| b[..b.len().min(60_000)].to_vec()).collect::<Vec<_>>());
        for v in [&vfs, &shared, &shared.again()] {
            assert_eq!(v.own_keys("mesh"), ["f0", "f3", "f4", "f6", "f7"].map(|n| format!("content/tracks/t/{n}.mesh")));
            assert_eq!(v.list("", "texturemips").len(), 3);
            assert_eq!(v.find("f4.mesh", None).as_deref(), Some("content/tracks/t/f4.mesh"));
        }
        let files: Vec<(&str, usize, usize)> = keys.iter().enumerate().map(|(i, k)| (k.as_str(), i * 5, 60_000 + i)).collect();
        let parts: Vec<Vec<(usize, usize)>> = (0..sizes.len()).map(|i| if i == 5 { vec![(10, 20), (50_000, 50_100)] } else { Vec::new() }).collect();
        for parts in [&[][..], &parts] {
            let mut n = 0;
            vfs.read_batch_parts(&files, parts, |i, b| (i, b.to_vec()), |(i, b)| {
                n += 1;
                let end = files[i].2.min(one[i].len());
                let want = &one[i][files[i].1.min(end)..end];
                match parts.get(i).filter(|p| !p.is_empty()) {
                    // (the bytes between the parts were not read)
                    Some(p) => assert!(b.len() == want.len() && p.iter().all(|&(x, y)| b[x..y] == want[x..y]) && b[30..40] == [0; 10]),
                    None => assert_eq!(b, want, "file {i}"),
                }
            });
            assert_eq!(n, keys.len());
        }
        let _ = std::fs::remove_file(&f);
    }

    #[test]
    fn which_slots_are_drawn() {
        assert!(super::DRAWN_SLOTS.windows(2).all(|w| w[0] < w[1]), "looked up by halving");
        assert!(super::drawn_slot("Red_RoughnessMap", false) && !super::drawn_slot("Red_RoughnessMap", true) && !super::drawn_slot("Damage_Map", false));
        let p: std::collections::HashMap<String, f32> = [("Base_HasNormalMap", 0.0), ("Red_Enable", 0.0), ("Green_Enable", 1.0), ("HasOpacityMap", 0.0), ("Base_Enable", 0.0)]
            .map(|(k, v)| (k.to_string(), v)).into();
        let off = |s: &str| super::switched_off(&p, s);
        assert!(off("Base_NormalMap") && off("Red_BaseColorMap") && off("OpacityMap"));
        assert!(!off("Base_BaseColorMap") && !off("Green_NormalMap") && !off("txDiffuse"));
        let has = |s: &str| ["Base_BaseColorMap", "Base_BaseMap", "Detail_Map"].contains(&s);
        assert!(super::passed_over("txDiffuse", true, Some("UberMaterial"), has) && !super::passed_over("txNormal", true, Some("UberMaterial"), has));
        assert!(super::passed_over("RoughnessMap", true, Some("DynamicTrack"), has) && !super::passed_over("Detail_Map", true, Some("DynamicTrack"), has));
        assert!(!super::passed_over("txDiffuse", false, Some("UberMaterial"), has));
    }

    /// A texture read without its skipped levels and without the padding of
    /// its small ones is the same texture.
    #[test]
    fn a_texture_from_its_used_parts() {
        for fmt in 0..40u64 {
            let Some((kind, _, tw, th)) = super::format_of(fmt) else { continue };
            for (w, h) in [(1024u32, 512u32), (300, 200), (2048, 2048)] {
                let mips = 32 - w.max(h).leading_zeros();
                let mut hdr = Vec::new();
                for (f, v) in [(1u8, w as u64), (2, h as u64), (3, mips as u64), (4, fmt)] {
                    hdr.push(f << 3);
                    let mut v = v;
                    while v > 127 {
                        hdr.push((v & 127) as u8 | 128);
                        v >>= 7;
                    }
                    hdr.push(v as u8);
                }
                let pages: u32 = (0..mips).map(|m| (w >> m).max(1).div_ceil(tw) * (h >> m).max(1).div_ceil(th)).sum();
                let raw: Vec<u8> = (0..pages as usize * super::PAGE).map(|i| (i * 31 + i / 251) as u8 | 1).collect();
                for skip in [0, 1, 3] {
                    let base = super::mips_skip_bytes(&hdr, raw.len(), skip);
                    let parts = super::mips_parts(&hdr, raw.len(), skip, base);
                    let mut some = vec![0u8; raw.len() - base];
                    for &(a, b) in &parts {
                        some[a..b].copy_from_slice(&raw[base + a..base + b]);
                    }
                    let (a, b) = (super::read_texture_lod(&hdr, &raw, skip).unwrap(), super::read_texture_tail(&hdr, &some, base, skip).unwrap());
                    assert!(!parts.is_empty() && a.data == b.data && a.levels.len() == b.levels.len() && a.width == b.width, "{kind} {w}x{h} skip {skip}");
                    // ... and its header says all but the pixels
                    let h = super::read_texture_head(&hdr, raw.len(), skip).unwrap();
                    let of = |t: &super::Tex| (t.format.clone(), t.srgb, t.width, t.height, t.levels.iter().map(|l| (l.width, l.height, l.bytes)).collect::<Vec<_>>());
                    assert!(h.data.is_empty() && of(&h) == of(&a) && a.data.len() as u64 == a.levels.iter().map(|l| l.bytes).sum::<u64>());
                }
            }
        }
    }

    /// Everything is the parent's but what the child flags as its own.
    #[test]
    fn a_child_material_has_its_parents_values() {
        let msg = |f: u32, d: &[u8]| {
            let mut o = Vec::new();
            for mut n in [f << 3 | 2, d.len() as u32] {
                while n > 127 { o.push(n as u8 | 128); n >>= 7; }
                o.push(n as u8);
            }
            o.extend(d);
            o
        };
        let int = |f: u32, v: u8| { let t = f << 3; if t > 127 { vec![t as u8 | 128, (t >> 7) as u8, v] } else { vec![t as u8, v] } };
        let num = |f: u32, v: f32| [&[(f << 3 | 5) as u8][..], &v.to_le_bytes()].concat();
        let var = |k: &str, v: Vec<u8>| msg(4, &[msg(1, k.as_bytes()), msg(2, &v)].concat());
        let tex = |k: &str, t: &str| msg(5, &[msg(1, k.as_bytes()), msg(2, &if t.is_empty() { vec![] } else { msg(2, t.as_bytes()) })].concat());
        let own = |f: u32, k: &str, on: u8| msg(f, &[msg(1, k.as_bytes()), int(2, on)].concat());
        let rgb = |c: [f32; 3]| msg(4, &[num(1, c[0]), num(2, c[1]), num(3, c[2])].concat());
        let old = [msg(1, b"Fence"), var("Speckle", num(1, 9.0))].concat();
        let parent = [
            msg(1, b"VehicleWindow"), int(2, 1), int(6, 2), num(9, 1.5), msg(20, b"content\\m\\old.material"),
            var("Roughness", num(1, 0.4)), var("Metalness", num(1, 1.0)), var("Coat", vec![]), var("Colour", rgb([0.1, 0.2, 0.3])),
            tex("Map", "a.texture"), tex("Normal", "n.texture"), tex("Mask", "m.texture"),
        ].concat();
        let says = [
            msg(1, b"VehicleGlassInterior"), int(2, 2), num(10, 0.7),
            var("Roughness", num(1, 0.9)), var("Metalness", vec![]), var("Coat", num(1, 1.0)), var("Colour", rgb([1.0; 3])), var("New", num(1, 5.0)),
            tex("Map", "b.texture"), tex("Normal", "o.texture"), tex("Mask", ""), tex("Extra", "x.texture"),
        ].concat();
        let flags = [own(21, "Roughness", 1), own(21, "Metalness", 1), own(21, "Colour", 0), own(21, "Gone", 1), own(22, "Map", 1), own(22, "Mask", 1)].concat();
        let mut vfs = super::Vfs::folder(std::path::Path::new("no such folder"), &[]);
        vfs.put_key("content/m/old.material", old);
        vfs.put_key("content/m/parent.material", parent);
        let mut read = |d: &[&[u8]]| super::read_material_vfs(&mut vfs, &d.concat(), "child.material").unwrap();
        let of = msg(20, b"content\\M\\PARENT.material");
        for _ in 0..2 {
            let m = read(&[&says, &of, &flags]);
            assert_eq!((m.file.as_str(), m.shader.as_deref()), ("child.material", Some("VehicleWindow")));
            assert_eq!([m.params["__blend"], m.params["__cull"], m.params["__a2c_scale"]], [1.0, 2.0, 1.5]);
            assert!(!m.params.contains_key("__a2c_cutoff"));
            // flagged; flagged without a value; its own copy of an unset one;
            // flagged as not its own; one the parent has not; the parent's
            // parent's
            assert_eq!([m.params["Roughness"], m.params["Metalness"]], [0.9, 0.0]);
            assert_eq!(m.colors["Colour"], [0.1, 0.2, 0.3]);
            assert!(["Coat", "New", "Speckle", "Gone"].iter().all(|k| !m.params.contains_key(*k)));
            assert_eq!([&m.slots["Map"], &m.slots["Normal"], &m.slots["Mask"]], ["b.texture", "n.texture", "m.texture"]);
            assert!(!m.slots.contains_key("Extra"));
        }
        // no list: nothing is its own; no parent, or one that is not there:
        // what it says
        let m = read(&[&says, &of]);
        assert_eq!((m.params["Roughness"], m.slots["Map"].as_str()), (0.4, "a.texture"));
        for m in [read(&[&says, &flags]), read(&[&says, &msg(20, b"content\\q\\parent.material"), &flags])] {
            assert_eq!((m.shader.as_deref(), m.params["Coat"], m.slots["Extra"].as_str()), (Some("VehicleGlassInterior"), 1.0, "x.texture"));
        }
    }

    /// A race takes the race's containers, a lone car the hot lap's, another
    /// track's or layout's stay out.
    #[test]
    fn a_race_has_the_races_scenery() {
        let msg = |f: u8, d: &[u8]| { let mut o = vec![f << 3 | 2]; let mut n = d.len(); while n > 127 { o.push(n as u8 | 128); n >>= 7; } o.push(n as u8); o.extend(d); o };
        let mode = |name: &str, layout: &str, base: bool, paths: &[&str]| {
            let mut m = msg(1, name.as_bytes());
            for p in paths { m.extend(msg(11, p.as_bytes())); }
            m.extend(msg(14, layout.as_bytes()));
            if base { m.extend([15 << 3, 1]); }
            msg(2, &msg(3, &msg(8, &m)))
        };
        let t = "content\\tracks\\ring\\containers\\";
        let d: Vec<u8> = [
            mode("No Game Mode", "Nord", true, &[&format!("{t}t13_on.scene")]),
            mode("Nord Hotlap", "Nord", false, &[&format!("{t}lap.scene")]),
            mode("Nord Race", "Nord", false, &[&format!("{t}race.scene")]),
            mode("Nord Instant Race", "Nord", false, &[&format!("{t}race.scene")]),
            mode("GP Race", "GP", false, &[&format!("{t}gp.scene")]),
            mode("Nord Race", "Nord", false, &["content\\tracks\\other\\x.scene"]),
        ].concat();
        let get = |race| super::layout_containers(&d, "content/tracks/ring/", "nord", race).iter().map(|p| p.rsplit('/').next().unwrap_or("").to_string()).collect::<Vec<_>>();
        assert_eq!(get(false), ["lap.scene", "t13_on.scene"]);
        assert_eq!(get(true), ["race.scene", "t13_on.scene"]);
    }

    /// MeshData lodOut 400, type road, ground, twice as far in mirrors, not in
    /// a reflection, with a LOD between them.
    #[test]
    fn a_mesh_says_what_mirrors_make_of_it() {
        let mut d = vec![0x25];
        d.extend(400.0f32.to_le_bytes());
        d.extend([0x2a, 2, 0x10, 1, 0x70, 6, 0x78, 1, 0xb0, 0x08, 1, 0xb8, 0x08, 2]);
        let o = super::read_others(&d);
        assert_eq!(o, crate::cull::Others { kind: 6, hide: 2, far: 1, always: false, ground: true, out: 400.0 });
    }

    #[test]
    fn the_first_lod_ends_where_the_second_begins() {
        // f1 a string, f4 a float, two f5 messages
        let d = [&[0x0a, 2, 1, 2, 0x25, 0, 0, 0, 0, 0x2a, 3, 7, 7, 7][..], &[0x2a, 1, 9]].concat();
        assert_eq!(super::first_lod_end(&d), Some(14));
        // the head alone is enough; without the length it is not
        assert_eq!(super::first_lod_end(&d[..11]), Some(14));
        assert_eq!(super::first_lod_end(&d[..9]), None);
    }

    /// The third and fourth UV set side by side, a missing one read as the
    /// second.
    #[test]
    fn far_uv_sets() {
        let f = |v: &[f32]| -> Vec<u8> { v.iter().flat_map(|x| x.to_le_bytes()).collect() };
        let mut l = super::empty_lod();
        l.positions = f(&[0.0; 6]);
        l.uvs = f(&[9.0; 4]);
        l.uv1 = f(&[1.0, 2.0, 3.0, 4.0]);
        let got = super::far_uvs(&[], &f(&[5.0, 6.0, 7.0, 8.0]), &l);
        assert_eq!(got, f(&[1.0, 2.0, 5.0, 6.0, 3.0, 4.0, 7.0, 8.0]));
        assert!(super::far_uvs(&[], &[], &l).is_empty());
    }

    /// What a surface mirrors: pages of 128 x 128 become rows, the last one first.
    #[test]
    fn the_brdf_table_is_put_in_order() {
        let mut raw = Vec::new();
        for (py, px) in [(0u8, 0u8), (0, 1), (1, 0), (1, 1)] {
            for (y, x) in (0..128u8).flat_map(|y| (0..128u8).map(move |x| (y, x))) {
                raw.extend_from_slice(&[py, px, y, x]);
            }
        }
        let t = super::brdf_rows(&raw, 256).unwrap();
        let at = |y: usize, x: usize| [0, 1, 2, 3].map(|k| t[(y * 256 + x) * 4 + k] as usize);
        for (y, x) in [(0, 0), (0, 130), (127, 255), (128, 5), (255, 200)] {
            let v = 255 - y;
            assert_eq!(at(y, x), [v / 128, x / 128, v % 128, x % 128]);
        }
        assert!(super::brdf_rows(&raw[1..], 256).is_none());
    }

    /// Enum 35 is two channels, not a colour: a flat normal reads back flat.
    #[test]
    fn a_box_grows_by_its_upper_corner() {
        let f = |k: u8, x: f32| [vec![k << 3 | 5], x.to_le_bytes().to_vec()].concat();
        let corner = |k: u8, v: Vec<u8>| [vec![k << 3 | 2, v.len() as u8], v].concat();
        // (a coordinate of 0 is left out of the file)
        let lo = corner(6, [f(1, -4.0), f(2, -0.5)].concat());
        let hi = corner(7, [f(1, 4.0), f(2, 11.5)].concat());
        let times = [vec![(18 << 3 | 5) as u8 | 0x80, 1], 10.0f32.to_le_bytes().to_vec()].concat();
        assert_eq!(super::read_box(&[lo.clone(), hi.clone()].concat()), Some([[-4.0, -0.5, 0.0], [4.0, 11.5, 0.0]]));
        assert_eq!(super::read_box(&[lo, hi, times].concat()), Some([[-4.0, -0.5, 0.0], [40.0, 115.0, 0.0]]));
        assert_eq!(super::read_box(&[]), None);
    }

    #[test]
    fn packed_normals_are_bc5() {
        assert_eq!(super::format_of(35).map(|f| f.0), Some("bc5"));
        let mut px = [0u32; 16];
        let flat = [128, 128, 0, 0, 0, 0, 0, 0, 128, 128, 0, 0, 0, 0, 0, 0];
        texture2ddecoder::decode_bc5(&flat, 4, 4, &mut px).unwrap();
        assert!(px.iter().all(|p| p >> 16 & 255 == 128 && p >> 8 & 255 == 128));
    }
}
