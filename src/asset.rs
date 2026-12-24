//! Loading the .evocar produced by tools/export_car.py.
//!
//! The file is deliberately dumb: a JSON manifest describing offsets into one
//! blob of already-GPU-shaped arrays. Loading is a read plus slices - no
//! parsing, no per-vertex work on the CPU.

use serde::Deserialize;
use std::path::Path;

#[derive(Deserialize, Debug, Clone)]
pub struct Batch {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub material: String,
    #[serde(default)]
    pub start: u32,
    #[serde(default)]
    pub count: u32,
}

#[derive(Deserialize, Debug, Clone)]
pub struct MeshEntry {
    pub name: String,
    pub vertices: u32,
    #[serde(default)]
    pub batches: Vec<Batch>,
    // [offset, length] into the blob
    pub positions: Option<[u64; 2]>,
    pub normals: Option<[u64; 2]>,
    pub uvs: Option<[u64; 2]>,
    pub tangents: Option<[u64; 2]>,
    /// 4 bone indices per vertex (the engine stores them as f32)
    #[serde(default)]
    pub bone_idx: Option<[u64; 2]>,
    /// 4 bone weights per vertex
    #[serde(default)]
    pub bone_wgt: Option<[u64; 2]>,
    pub indices: Option<[u64; 2]>,
    /// World matrices for instanced props/vegetation. Empty = draw once at origin.
    #[serde(default)]
    pub xforms: Vec<[f32; 16]>,
    /// MeshLodData.cameraFacingMode (0 none, 1 Y, 2 XAndY, 3/4 KeepParent).
    #[serde(default)]
    pub facing: u32,
    /// [near, far) camera distance in metres this mesh draws at, when it is
    /// one LOD of an instanced prop (see cull.rs). None = always. Paths with
    /// no culler draw only the near=0 level.
    #[serde(default)]
    pub lod: Option<[f32; 2]>,
    /// The crossfade around that band (load.rs, cull.rs): [metres the
    /// switch-in at `near` blends over, metres the switch-out at `far` blends
    /// over, the whole prop's fade-out start (0 = never), its width].
    #[serde(default)]
    pub lod_fade: [f32; 4],
    /// What casts this LOD's shadow (MeshData forceShadowLod + MeshLodData
    /// shadowLod/castShadows): None = itself, Some(None) = nothing,
    /// Some(Some(i)) = the geometry of mesh i (an index into Car::meshes).
    #[serde(default)]
    pub shadow_mesh: Option<Option<usize>>,
    /// Track meshes only: raw vertex colour, 4 floats/vertex as the engine
    /// stores it (colour / 255). Carries splat weights, AO and variation.
    #[serde(default)]
    pub colors: Option<[u64; 2]>,
    /// Track meshes only: second UV set, 2 floats/vertex.
    #[serde(default)]
    pub uv1: Option<[u64; 2]>,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Level {
    pub width: u32,
    pub height: u32,
    pub bytes: u64,
}

#[derive(Deserialize, Debug, Clone)]
pub struct TextureEntry {
    pub name: String,
    pub format: String,
    pub width: u32,
    pub height: u32,
    pub levels: Vec<Level>,
    /// the file's own format is sRGB / is not (load.rs srgb_of); None: the
    /// slot decides (AC1, generated textures)
    #[serde(default)]
    pub srgb: Option<bool>,
    pub data: [u64; 2],
}

#[derive(Deserialize, Debug, Clone, Default)]
pub struct MaterialEntry {
    pub file: String,
    /// Full archive path, lowercased with `/` separators.
    ///
    /// ⚠ The basename is NOT unique. A track ships several `bark_mat.material`
    /// in different vegetation folders, and keying the lookup on the basename
    /// let them overwrite each other - last one loaded won, so a mesh could get
    /// another folder's material. Fuji ships 3 and Spa 4; Nurburgring has 26
    /// names that collide with a materially different entry.
    #[serde(default)]
    pub path: String,
    #[serde(default)]
    pub shader: Option<String>,
    /// slot name -> index into `textures`
    #[serde(default)]
    pub slots: std::collections::HashMap<String, usize>,
    #[serde(default)]
    pub params: std::collections::HashMap<String, f32>,
    /// vector params (rgb / rgba), e.g. Base_Basecolor
    #[serde(default)]
    pub colors: std::collections::HashMap<String, Vec<f32>>,
}

impl MaterialEntry {
    /// First slot that exists, trying each name in order. The shader exposes
    /// many aliases for the same idea (Base_BaseColorMap, txDiffuse, ...), and
    /// which one a material uses varies.
    pub fn slot(&self, names: &[&str]) -> Option<usize> {
        names.iter().find_map(|n| self.slots.get(*n).copied())
    }
    /// First colour param that exists, as rgba.
    pub fn color(&self, names: &[&str], default: [f32; 4]) -> [f32; 4] {
        for n in names {
            if let Some(v) = self.colors.get(*n) {
                if v.len() >= 3 {
                    return [v[0], v[1], v[2], *v.get(3).unwrap_or(&1.0)];
                }
            }
        }
        default
    }

    /// Is any of these params / colours authored at all?
    pub fn has(&self, names: &[&str]) -> bool {
        names.iter().any(|n| self.params.contains_key(*n) || self.colors.get(*n).map_or(false, |v| v.len() >= 3))
    }

    pub fn param(&self, names: &[&str], default: f32) -> f32 {
        names
            .iter()
            .find_map(|n| self.params.get(*n).copied())
            .unwrap_or(default)
    }
}

#[derive(Deserialize, Debug)]
struct Manifest {
    meshes: Vec<MeshEntry>,
    textures: Vec<TextureEntry>,
    materials: Vec<MaterialEntry>,
}

/// A scene's bytes: one run (`main`, what a car loader fills and the scene
/// builders append cars to) plus any number of buffers of their own
/// (`segs`, what the track loader fills).
///
/// A range's offset names its buffer in the bits from SEG_SHIFT up (0 =
/// `main`, n = `segs[n - 1]`) and the place inside it below. A track's
/// bytes all sit in segments: its meshes in chunks that are filled and
/// never grown, each decoded texture as the buffer it was decoded into.
/// As one Vec the track was copied whenever the Vec grew (the
/// Nordschleife's 3.7 GB ended in a 5.2 GB allocation), every texture was
/// copied out of its decoded buffer while both were held, and appending
/// the cars could move it all once more.
#[derive(Default)]
pub struct Blob {
    pub main: Vec<u8>,
    segs: Vec<Vec<u8>>,
    /// the chunk `add` is filling (an index into `segs`)
    open: Option<usize>,
    /// pieces that can be freed one by one (`free`), as soon as the graphics
    /// card has its copy: a track's textures and vertex data
    loose: Vec<std::sync::Mutex<Option<std::sync::Arc<Vec<u8>>>>>,
}

/// Bytes as f32s: where they lie if that is a place for a float, else copied.
pub fn as_floats(b: &[u8]) -> std::borrow::Cow<'_, [f32]> {
    let b = &b[..b.len() / 4 * 4];
    match bytemuck::try_cast_slice(b) {
        Ok(f) => f.into(),
        Err(_) => b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect::<Vec<f32>>().into(),
    }
}

/// Bytes of a blob: a part of it, or a loose piece, which stays while this
/// is held.
pub enum Bytes<'a> {
    Part(&'a [u8]),
    Loose(std::sync::Arc<Vec<u8>>, std::ops::Range<usize>),
}

impl std::ops::Deref for Bytes<'_> {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        match self {
            Bytes::Part(b) => b,
            Bytes::Loose(b, r) => &b[r.clone()],
        }
    }
}

/// Set in a loose piece's offsets (the piece's number is where a segment's
/// is).
const LOOSE: u64 = 1 << 62;

/// Set in the offset of a texture whose bytes are not held at all: it went to
/// the graphics card as it was read, or nothing is known to draw it. The rest
/// is a number of its own; who asks for its bytes after all (`Blob::bytes`)
/// has them read again (`later`).
const LATER: u64 = 1 << 63;
type Again = std::sync::Arc<dyn Fn() -> Vec<u8> + Send + Sync>;
static AGAIN: std::sync::Mutex<Vec<Again>> = std::sync::Mutex::new(Vec::new());

/// A range of `n` bytes that `again` reads when they are asked for.
pub fn later(n: u64, again: Again) -> [u64; 2] {
    let mut a = AGAIN.lock().unwrap_or_else(|e| e.into_inner());
    a.push(again);
    [LATER | (a.len() as u64 - 1), n]
}

/// Is a range one of `later`'s (not to be moved with its blob)?
pub fn is_later(off: u64) -> bool {
    off & LATER != 0
}

/// The scene is on the card and its CPU side dropped: nobody asks any more.
pub fn forget_later() {
    AGAIN.lock().unwrap_or_else(|e| e.into_inner()).clear();
}

const SEG_SHIFT: u32 = 40;
/// A mesh chunk's size, and the size from which a piece is a segment of
/// its own instead (so a chunk's unused tail stays under this).
const CHUNK: usize = 32 << 20;
const OWN_SEG: usize = 4 << 20;

impl From<Vec<u8>> for Blob {
    fn from(main: Vec<u8>) -> Self {
        Blob { main, ..Default::default() }
    }
}

impl Blob {
    /// Append `data` to a chunk, 4-byte aligned; returns its [offset, length].
    pub fn add(&mut self, data: &[u8]) -> [u64; 2] {
        let k = match self.open.filter(|&k| self.segs[k].capacity() - self.segs[k].len() >= data.len() + 3) {
            Some(k) => k,
            None => {
                if data.len() >= OWN_SEG {
                    self.segs.push(data.to_vec());
                    return [(self.segs.len() as u64) << SEG_SHIFT, data.len() as u64];
                }
                self.segs.push(Vec::with_capacity(CHUNK));
                self.open = Some(self.segs.len() - 1);
                self.segs.len() - 1
            }
        };
        let s = &mut self.segs[k];
        let off = s.len() as u64;
        s.extend_from_slice(data);
        while s.len() % 4 != 0 {
            s.push(0);
        }
        [((k as u64 + 1) << SEG_SHIFT) + off, data.len() as u64]
    }

    /// `add` for a buffer the caller is done with: a large one becomes a
    /// segment as it is (no copy).
    pub fn add_owned(&mut self, data: Vec<u8>) -> [u64; 2] {
        if data.len() < OWN_SEG / 16 {
            return self.add(&data);
        }
        let n = data.len() as u64;
        self.segs.push(data);
        [(self.segs.len() as u64) << SEG_SHIFT, n]
    }

    /// Take `data` as a piece of its own that can be freed again.
    pub fn add_loose(&mut self, data: Vec<u8>) -> [u64; 2] {
        let n = data.len() as u64;
        self.loose.push(std::sync::Mutex::new(Some(std::sync::Arc::new(data))));
        [LOOSE | ((self.loose.len() as u64 - 1) << SEG_SHIFT), n]
    }

    fn loose(&self, off: u64) -> Option<&std::sync::Mutex<Option<std::sync::Arc<Vec<u8>>>>> {
        (off & (LOOSE | LATER) == LOOSE).then(|| self.loose.get(((off & !LOOSE) >> SEG_SHIFT) as usize)).flatten()
    }

    /// Free the loose piece a range lies in; nothing for any other. Its
    /// ranges are empty from here on.
    pub fn free(&self, off: u64) {
        if let Some(l) = self.loose(off) {
            l.lock().unwrap_or_else(|e| e.into_inner()).take();
        }
    }

    /// `slice`, of a loose piece too.
    pub fn bytes(&self, off: u64, len: u64) -> Bytes<'_> {
        if is_later(off) {
            let again = AGAIN.lock().unwrap_or_else(|e| e.into_inner()).get((off & !LATER) as usize).cloned();
            let b = again.map_or(Vec::new(), |f| crate::perf::time("texture read again", || f()));
            let n = b.len().min(len as usize);
            return Bytes::Loose(std::sync::Arc::new(b), 0..n);
        }
        let Some(l) = self.loose(off) else { return Bytes::Part(self.slice(off, len)) };
        let a = (off & ((1u64 << SEG_SHIFT) - 1)) as usize;
        match l.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            Some(b) if a.checked_add(len as usize).is_some_and(|e| e <= b.len()) => Bytes::Loose(b.clone(), a..a + len as usize),
            _ => Bytes::Part(&[]),
        }
    }

    /// The bytes of a range, or an empty slice if the range is bogus (or a
    /// loose piece's: `bytes`).
    pub fn slice(&self, off: u64, len: u64) -> &[u8] {
        let buf: &[u8] = match (off >> SEG_SHIFT) as usize {
            0 => &self.main,
            k => match self.segs.get(k - 1) {
                Some(s) => s,
                None => return &[],
            },
        };
        let a = off & ((1u64 << SEG_SHIFT) - 1);
        // checked: a hostile manifest's off + len must not wrap to a
        // reversed range (a > b) that slips past the length test
        match a.checked_add(len) {
            Some(b) if b <= buf.len() as u64 => &buf[a as usize..b as usize],
            _ => &[],
        }
    }

    /// Bytes held, and allocated.
    pub fn size(&self) -> (u64, u64) {
        let loose: u64 = self.loose.iter().filter_map(|l| l.lock().ok().and_then(|l| l.as_ref().map(|b| b.len() as u64))).sum();
        self.segs.iter().fold((self.main.len() as u64 + loose, self.main.capacity() as u64 + loose),
            |a, s| (a.0 + s.len() as u64, a.1 + s.capacity() as u64))
    }
}

pub struct Car {
    pub meshes: Vec<MeshEntry>,
    pub textures: Vec<TextureEntry>,
    pub materials: Vec<MaterialEntry>,
    blob: Blob,
    /// TerrainRenderSettings.world_uv_scale. 0 = not authored; the viewer
    /// keeps its 0.085 / metre grass-tile fallback.
    pub world_uv_scale: f32,
    /// The game's own environment cubemap, when the package was available to
    /// read it from. None falls back to the analytic studio in the shader.
    pub env: Option<crate::load::Cube>,
    /// The game's split-sum BRDF table: (edge, RG16F bytes).
    pub brdf: Option<(u32, Vec<u8>)>,
    /// Track-wide environment (irradiance volumes, location), tracks only.
    pub track_env: Option<Box<crate::track::TrackEnv>>,
    /// Where each texture came from (vfs key), parallel to `textures`; empty
    /// when unknown. Basenames are NOT unique (every SF-25 livery folder has
    /// its own ext_skin_d.texture), so this is what identifies a texture
    /// across reloads (material::TexCache, livery switching).
    pub tex_src: Vec<String>,
    /// Effect data (lights, LEDs, displays, particles), fxdata.rs. None for
    /// tracks and bare .evocar exports.
    pub fx: Option<Box<crate::fxdata::CarFx>>,
    /// common_assets/rain rain_drop_mask / _alpha / _nm (rain.rs)
    pub rain_tex: [Option<usize>; 3],
    /// the side windows' streak maps, packed (rain::pack_streaks)
    pub rain_streaks: Option<std::sync::Arc<Vec<u8>>>,
    /// the tyres' flex mask and corners (tyreflex.rs); None without them
    pub tyre_flex: Option<std::sync::Arc<crate::tyreflex::TyreFlex>>,
    /// Built to be appended to a running scene (online: a late joiner's
    /// car, replayscene::load_net_car): its materials are taken on by the
    /// scene's (`Materials::append`), so they need no environment, BRDF or
    /// grading tables of their own and must not reset the scene's env LOD.
    pub appended: bool,
}

impl Car {
    /// Build from parts already in memory - what the direct folder loader
    /// produces, so nothing has to round-trip through a file.
    pub fn from_parts(
        meshes: Vec<MeshEntry>,
        textures: Vec<TextureEntry>,
        materials: Vec<MaterialEntry>,
        blob: impl Into<Blob>,
    ) -> Self {
        Car {
            meshes,
            textures,
            materials,
            blob: blob.into(),
            world_uv_scale: 0.0,
            env: None,
            brdf: None,
            track_env: None,
            tex_src: Vec::new(),
            fx: None,
            rain_tex: [None; 3],
            rain_streaks: None,
            tyre_flex: None,
            appended: false,
        }
    }

    /// More data for it: where it lies (a texture added later).
    pub fn add_data(&mut self, d: &[u8]) -> [u64; 2] {
        self.blob.add(d)
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        if bytes.len() < 24 || &bytes[0..8] != b"EVOCAR01" {
            return Err("not an .evocar file (bad magic)".into());
        }
        let json_len = u32::from_le_bytes(bytes[20..24].try_into().unwrap()) as usize;
        let json_end = 24 + json_len;
        if json_end > bytes.len() {
            return Err("truncated manifest".into());
        }
        let m: Manifest = serde_json::from_slice(&bytes[24..json_end])
            .map_err(|e| format!("bad manifest: {e}"))?;
        Ok(Car {
            meshes: m.meshes,
            textures: m.textures,
            materials: m.materials,
            blob: bytes[json_end..].to_vec().into(),
            world_uv_scale: 0.0,
            env: None,
            brdf: None,
            track_env: None,
            tex_src: Vec::new(),
            fx: None,
            rain_tex: [None; 3],
            rain_streaks: None,
            tyre_flex: None,
            appended: false,
        })
    }

    /// A CAR's whole data blob (its loader fills `Blob::main` only).
    /// Needed when several loaded cars are merged into one scene, which
    /// has to concatenate blobs and shift every range. ⚠ Not a track's:
    /// its bytes are in segments (`take_blob`, and merge its entries at
    /// offset 0).
    pub fn blob(&self) -> &[u8] {
        assert!(self.blob.segs.is_empty(), "Car::blob on a segmented (track) blob");
        &self.blob.main
    }

    /// Take the blob out, leaving this car's ranges pointing at nothing.
    /// Scene building moves the (multi-GB) track blob into the scene rather
    /// than copying it and holding both until the build ends.
    pub fn take_blob(&mut self) -> Blob {
        std::mem::take(&mut self.blob)
    }

    /// A slice of the data blob, or an empty slice if the range is bogus.
    pub fn slice(&self, r: Option<[u64; 2]>) -> Bytes<'_> {
        match r {
            Some([off, len]) => self.blob.bytes(off, len),
            None => Bytes::Part(&[]),
        }
    }

    /// The graphics card has its copy: free a range's bytes, if they are a
    /// piece of their own (Blob::free).
    pub fn free(&self, r: Option<[u64; 2]>) {
        if let Some([off, _]) = r {
            self.blob.free(off);
        }
    }

    /// A blob range as f32s.
    ///
    /// ⚠ Do NOT bytemuck::cast_slice the raw bytes: the blob is a Vec<u8>, so
    /// its base pointer carries no alignment guarantee and the cast panics
    /// with TargetAlignmentGreaterAndInputNotAligned on some allocations. The
    /// copy happens once per mesh at load and costs nothing measurable.
    pub fn floats(&self, r: Option<[u64; 2]>) -> Vec<f32> {
        let b = self.slice(r);
        b.chunks_exact(4)
            .map(|c| f32::from_le_bytes(c.try_into().unwrap()))
            .collect()
    }

    /// A blob range as u32s (mesh indices).
    pub fn u32s(&self, r: Option<[u64; 2]>) -> Vec<u32> {
        let b = self.slice(r);
        b.chunks_exact(4)
            .map(|c| u32::from_le_bytes(c.try_into().unwrap()))
            .collect()
    }

    pub fn tex_data(&self, t: &TextureEntry) -> Bytes<'_> {
        self.slice(Some(t.data))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bytes_read_when_asked_for() {
        let mut b = Blob::default();
        let here = b.add(&[1, 2, 3, 4, 5]);
        let there = later(3, std::sync::Arc::new(|| vec![7, 8, 9]));
        assert!(is_later(there[0]) && !is_later(here[0]));
        assert_eq!(&b.bytes(there[0], there[1])[..], [7, 8, 9]);
        // (not freed with the loose pieces: it can be asked for again)
        b.free(there[0]);
        assert_eq!((&b.bytes(there[0], there[1])[..], &b.bytes(here[0], here[1])[..]), (&[7u8, 8, 9][..], &[1u8, 2, 3, 4, 5][..]));
    }

    #[test]
    fn floats_wherever_they_lie() {
        let v: Vec<u8> = [0.0f32, 1.5, -2.0, 1e9].iter().flat_map(|f| f.to_le_bytes()).collect();
        let mut odd = vec![0u8];
        odd.extend(&v);
        assert_eq!((&as_floats(&v)[..], &as_floats(&odd[1..])[..]), (&[0.0f32, 1.5, -2.0, 1e9][..], &[0.0f32, 1.5, -2.0, 1e9][..]));
    }
}
