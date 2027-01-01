//! Track rendering, kept apart from the car path.
//!
//! A circuit gets its own pipeline (track.wgsl) with its own bind groups:
//!   group 0  frame: camera, sun, haze, the irradiance-volume atlas
//!   group 1  per-material constants and up to twelve textures
//! Car materials (a replay puts cars on the track) keep the car pipeline.
//!
//! What is read from the game here, and nowhere else:
//!   * Irradiance Probe entities in the track's root .scene: one per 72 m
//!     column, `IrradianceVolumeActorData` = { f1 bounced_sky texture, f2
//!     groundInterval 4.5, f3/f4/f5 layer heights 1.5/5.5/13.5, f6 256 ground
//!     heights }. The texture is 64x3x16 R11G11B10: x = 16 cells x 4
//!     coefficients interleaved, y = 3 height layers, z = 16 cells.
//!   * Track Info: latitude / longitude, for the sun.
//!   * the material parameters of each track material (splat layers, tile
//!     scales, vertex AO), interpreted in `TrackMatUniform::from_entry`.

use crate::asset::{Car, MaterialEntry};
use crate::load::Vfs;
use crate::material::Blend;
use crate::proto::{fields, text, Val};
use bytemuck::{Pod, Zeroable};
use std::collections::HashMap;
use wgpu::util::DeviceExt;

// ------------------------------------------------------------------ data ---

/// The irradiance volumes of one track, packed into one 3D texture:
/// width 16*nx cells, height 24, depth 16*nz. Rows 0..12 are the bounced sky
/// (4 coefficients x 3 layers), rows 12..24 the same for the NIGHT
/// irradiance (IrradianceVolumeActorData f12: the track's lamps, baked).
/// RGBA16F, rgb = coefficient, a = ground height of that column.
pub struct IvAtlas {
    pub origin: [f32; 2],
    pub interval: f32,
    pub nx: u32,
    pub nz: u32,
    pub elev: [f32; 3],
    pub texels: Vec<u16>,
}

/// Everything track-wide the renderer needs, read at load time.
#[derive(Default)]
pub struct TrackEnv {
    pub iv: Option<IvAtlas>,
    /// the garages' and tunnels' reflection probes
    pub boxes: crate::boxprobe::BoxProbes,
    pub decals: Option<crate::decals::Decals>,
    /// (mesh, species of the terrain's `planting::Plan`): stands where that
    /// species grows, besides its own placements
    pub planted: Vec<(usize, usize)>,
    /// the driving ground, when it was built with the collision (load.rs
    /// WANT_GROUND)
    pub ground: Option<std::sync::Arc<crate::trackdrive::Ground>>,
    pub lat: f64,
    pub lon: f64,
    pub has_geo: bool,
    /// average ground height (world y) of the irradiance columns, haze base
    pub ground_y: f32,
    /// how many of the scene's materials (from index 0) are the track's
    pub n_materials: usize,
    /// SceneGraphicsSettings: haze_minimum_altitude (f1)
    pub haze_min_alt: Option<f32>,
    /// SceneGraphicsSettings f8 haze_start_distance (metres): no haze nearer
    /// than this (Kyalami 150, Monza 350, Brands Hatch 1000, Imola 2500)
    pub haze_start: Option<f32>,
    /// f41 haze_density (0.01 Spa .. 0.02 Red Bull Ring); evoview's own
    /// density is scaled by it relative to 0.01
    pub haze_k: Option<f32>,
    /// the same settings as the game takes them (skyfog.rs), and f5
    /// clouds_raymarch_sphere_offset, metres
    pub air: crate::skyfog::Place,
    pub cloud_lift: f32,
    /// f50 night_irradiance_gamma, f51 night_irradiance_clamp (skyamb.rs)
    pub night_gamma: Option<f32>,
    pub night_clamp: Option<f32>,
    /// SceneGraphicsSettings.pigment: texture path, XZ rect (min x, min z,
    /// size x, size z) from its transform
    pub pigment_path: Option<String>,
    pub pigment_rect: [f32; 4],
    /// Pigment.world_align: not laid over the track but repeated all over the
    /// world, this many times a metre (x, z)
    pub pigment_tile: Option<[f32; 2]>,
    /// index into Car::textures once the loader has read it
    pub pigment_tex: Option<usize>,
    /// Ground-cover grass with ALL its instances (blob ranges into the Car);
    /// drawn near the camera only, by TrackRender.
    /// per tuft mesh, its LOD levels (level 0 holds the instances;
    /// MeshEntry.lod = [switch-in metres, density])
    pub carpet: Vec<Vec<crate::asset::MeshEntry>>,
    /// animated instanced props (spectators, flag marshals): load.rs
    /// build_track_anim
    pub anim: Option<std::sync::Arc<TrackAnim>>,
    /// Track Info f5: the game's TimeZone enum (sky.rs)
    pub tz: u32,
    /// LightData actors (f101) and instanced lights (f139) of every scene
    pub lights: Vec<TrackLight>,
    /// content/weather/cloud_noise.dds mip 0: 64 BC6H slices of 512x512
    /// (the game's volumetric cloud noise), uploaded as a 2D array
    pub cloud_noise: Option<Vec<u8>>,
    /// how much of the light round it a surface mirrors (load.rs brdf_lut)
    pub brdf: Option<(u32, Vec<u8>)>,
    /// content/weather/clouds/cirrus_layer.texture, index into Car::textures:
    /// three high-cloud patterns, one per channel (R streaky cirrus, G
    /// cirrocumulus speckle, B soft veil)
    pub cirrus_tex: Option<usize>,
    /// content/weather/weather_map6.texture (clouds_settings/setting_1's
    /// weatherMapPath): 2048 x 64, R cloud cover, B rain
    pub weather_tex: Option<usize>,
    /// the pattern a head light throws (content/cars/common_assets/instruments/
    /// lights/projection_light_1.texture)
    pub beam_tex: Option<usize>,
    /// the night's stars, a round map of the sky
    pub stars_tex: Option<usize>,
    /// what a car drives on: every static mesh with a surface_id, baked to
    /// world space (load.rs build_collision)
    pub collision: Option<Collision>,
    /// SurfaceDefinitionActorData (actor f109): grip and bumps per surface
    pub surface_defs: Vec<SurfaceDef>,
    /// the rubber on the road and where its water gathers (dyntrack.rs)
    pub surface: Option<std::sync::Arc<crate::dyntrack::Ground>>,
}

/// A Vec the track's colliders and the driving ground built from them
/// (trackdrive::Ground) share: a clone is another handle on the same
/// buffer, not a copy. A free roam map's 2.7 M triangles and 1.9 M walls
/// were held twice from the load to the end of the renderer's setup.
/// Writing through a handle that is not the only one copies first.
pub struct SharedVec<T>(std::sync::Arc<Vec<T>>);

impl<T> Default for SharedVec<T> {
    fn default() -> Self {
        SharedVec(Default::default())
    }
}

impl<T> Clone for SharedVec<T> {
    fn clone(&self) -> Self {
        SharedVec(self.0.clone())
    }
}

impl<T> From<Vec<T>> for SharedVec<T> {
    fn from(v: Vec<T>) -> Self {
        SharedVec(std::sync::Arc::new(v))
    }
}

impl<T> std::ops::Deref for SharedVec<T> {
    type Target = Vec<T>;
    #[inline]
    fn deref(&self) -> &Vec<T> {
        &self.0
    }
}

impl<T: Clone> std::ops::DerefMut for SharedVec<T> {
    #[inline]
    fn deref_mut(&mut self) -> &mut Vec<T> {
        std::sync::Arc::make_mut(&mut self.0)
    }
}

/// World-space collider triangles, one surface index per triangle.
#[derive(Default, Clone)]
pub struct Collision {
    pub verts: SharedVec<[f32; 3]>,
    pub tris: SharedVec<[u32; 3]>,
    pub tri_surf: SharedVec<u16>,
    /// surface_id strings, indexed by tri_surf
    pub surfaces: Vec<String>,
    /// walls in XZ: [x0, z0, x1, z1, y low, y high]
    pub walls: SharedVec<[f32; 6]>,
    /// what each wall came from (a collider's or an instance's mesh path):
    /// one string per source, shared by all its walls (a String each was
    /// ~250 MB of the free roam map's 1.9 M walls, and as much again in the
    /// ground's copy)
    pub wall_src: SharedVec<std::sync::Arc<str>>,
    /// each wall's collider surface (index into `surfaces`), u16::MAX for
    /// an instance's box
    pub wall_surf: Vec<u16>,
    /// the free roam terrain's splat materials, for contacts on untagged
    /// ground (terrainsplat.rs)
    pub terrain: Option<std::sync::Arc<crate::terrainsplat::TerrainSplat>>,
}

/// LogicScene.proto SurfaceDefinitionData.
#[derive(Clone, Debug, Default)]
pub struct SurfaceDef {
    pub id: String,
    /// f2 collisionCategory
    pub category: u32,
    /// f3 gripMod (1 = full road grip)
    pub grip: f32,
    /// f10 sinHeight / f11 sinLength: the surface's bumps (m)
    pub sin_height: f32,
    pub sin_length: f32,
    /// f12 damping
    pub damping: f32,
    /// f13 granularity: a fixed three-octave ripple under the tyre's probes
    pub granularity: f32,
    /// f8 isValidTrack
    pub valid: bool,
    /// f7 dirtAdditiveK: how fast a tyre picks up dirt on the surface (the
    /// physics copy's +0x18, read by the tyre's dirt step 20260907
    /// FUN_1423740c0 / 20261209 0x142625cf0); 1 on grass, sand and gravel,
    /// 0 on the road
    pub dirt_k: f32,
    /// f20 surface_type: 0 asphalt, 1 extra turf, 2 kerb, 3 grass, 4 sand, 5 flat kerb
    pub kind: u32,
    /// an AC1 track's: its WAV (surfaces.ini) without the ending, lower case
    pub wav: Option<String>,
    /// f14 vibrationGain / f15 vibrationLength (m): the kerb buzz the
    /// FFB's curbs channel plays (a sawtooth over distance travelled)
    pub vibration_gain: f32,
    pub vibration_length: f32,
    /// f18 frictionRain / f19 frictionRainGamma: the surface's grip when wet
    pub friction_rain: f32,
    pub friction_rain_gamma: f32,
    /// f21 is_free_roam: the game's surface record has it at +0x40, the
    /// flag the soft-ground terms of the tyre step test (FUN_1426236f0,
    /// FUN_142624350)
    pub free_roam: bool,
    /// f22 road_noise / f23 road_features: the tiled noise and the 5 m
    /// cell bumps and dips the probe step adds to each hit (FUN_142b4e520)
    pub road_noise: f32,
    pub road_features: f32,
}

/// One SurfaceDefinitionData record (LogicScene.proto) in d[i..j].
pub fn surface_def(d: &[u8], i: usize, j: usize) -> SurfaceDef {
    let mut s = SurfaceDef { grip: 1.0, ..Default::default() };
    fields(d, i, j, |f, v| match (f, v) {
        (1, Val::Bytes(p, q)) => s.id = text(d, (p, q)),
        (2, Val::Varint(n)) => s.category = n as u32,
        (3, v) => s.grip = v.f32(),
        (7, v) => s.dirt_k = v.f32(),
        (8, Val::Varint(n)) => s.valid = n != 0,
        (10, v) => s.sin_height = v.f32(),
        (11, v) => s.sin_length = v.f32(),
        (12, v) => s.damping = v.f32(),
        (13, v) => s.granularity = v.f32(),
        (14, v) => s.vibration_gain = v.f32(),
        (15, v) => s.vibration_length = v.f32(),
        (20, Val::Varint(n)) => s.kind = n as u32,
        (18, v) => s.friction_rain = v.f32(),
        (19, v) => s.friction_rain_gamma = v.f32(),
        (21, Val::Varint(n)) => s.free_roam = n != 0,
        (22, v) => s.road_noise = v.f32(),
        (23, v) => s.road_features = v.f32(),
        _ => {}
    });
    s
}

/// The records of a SurfaceDefinitionActorData (actor f109) in d[x..y].
pub fn surface_defs_in(d: &[u8], x: usize, y: usize) -> Vec<SurfaceDef> {
    let mut out = Vec::new();
    fields(d, x, y, |sf, sv| {
        let (1, Some((i, j))) = (sf, sv.range()) else { return };
        let s = surface_def(d, i, j);
        if !s.id.is_empty() {
            out.push(s);
        }
    });
    out
}

/// The surface definitions of the first entity in a .scene that carries a
/// SurfaceDefinitionActorData (actor f109), if any. The game's physics
/// scene load (FUN_141576470, 20261209) walks the expanded scene's actors
/// and takes the FIRST one whose component type is 0x6d (FUN_1415860e0);
/// on the Nurburgring and the Eifel free roam map that actor lives in a
/// container, content/tracks/nurburgring/containers/nurburgring_base.scene.
pub fn scene_surface_defs(d: &[u8]) -> Option<Vec<SurfaceDef>> {
    let mut found: Option<Vec<SurfaceDef>> = None;
    fields(d, 0, d.len(), |f, v| {
        let (2, Some((s, e)), None) = (f, v.range(), found.as_ref()) else { return };
        fields(d, s, e, |ef, ev| {
            let (50, Some((a, b))) = (ef, ev.range()) else { return };
            fields(d, a, b, |af, av| {
                if let (109, Some((x, y)), None) = (af, av.range(), found.as_ref()) {
                    found = Some(surface_defs_in(d, x, y));
                }
            });
        });
    });
    found
}

/// The terrain's own surfaces: TerrainDataNew (.terrainnew) splatmap f4,
/// materials f6, each SplatmapMaterial's surface f5. The game builds one
/// surface record per splat material with the same FUN_141585f60 the
/// collider surfaces use (FUN_141576470, 20261209: the terrain branch) and
/// picks the record under a contact from the splat map. Returns (material
/// name, record).
pub fn terrain_surfaces(d: &[u8]) -> Vec<(String, SurfaceDef)> {
    let mut out = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        let (4, Some((s, e))) = (f, v.range()) else { return };
        fields(d, s, e, |mf, mv| {
            let (6, Some((a, b))) = (mf, mv.range()) else { return };
            let mut name = String::new();
            let mut surf: Option<SurfaceDef> = None;
            fields(d, a, b, |kf, kv| match (kf, kv.range()) {
                (1, Some(r)) => name = text(d, r),
                (5, Some((i, j))) => surf = Some(surface_def(d, i, j)),
                _ => {}
            });
            if let Some(sd) = surf {
                out.push((name, sd));
            }
        });
    });
    out
}

/// Every splat material of a TerrainDataNew in order, the default record
/// where one has none: the game's per-material SurfaceDef list, indexed by
/// a splatmap texel's material (FUN_141576470, FUN_1419279a0).
pub fn terrain_surfaces_indexed(d: &[u8]) -> Vec<(String, SurfaceDef)> {
    let mut out = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        let (4, Some((s, e))) = (f, v.range()) else { return };
        fields(d, s, e, |mf, mv| {
            let (6, Some((a, b))) = (mf, mv.range()) else { return };
            let mut name = String::new();
            let mut surf = SurfaceDef::default();
            fields(d, a, b, |kf, kv| match (kf, kv.range()) {
                (1, Some(r)) => name = text(d, r),
                (5, Some((i, j))) => surf = surface_def(d, i, j),
                _ => {}
            });
            out.push((name, surf));
        });
    });
    out
}

/// The record most of the terrain's splat materials share (by count of
/// identical records; ties go to the first): what evoview's untagged ground
/// stands in for on a map with a splat-surfaced terrain. Eifel: 14 of its
/// 33 materials are GRASS grip 0.7, damping 0.03, is_free_roam.
pub fn terrain_main_surface(t: &[(String, SurfaceDef)]) -> Option<SurfaceDef> {
    let key = |s: &SurfaceDef| format!("{:?}", SurfaceDef { id: s.id.to_lowercase(), ..s.clone() });
    let mut best: Option<(usize, &SurfaceDef)> = None;
    for (_, s) in t {
        let n = t.iter().filter(|(_, o)| key(o) == key(s)).count();
        if best.map_or(true, |(m, _)| n > m) {
            best = Some((n, s));
        }
    }
    best.map(|(_, s)| s.clone())
}

/// The game's default cloud deck (content/weather/clouds_settings/setting_1):
/// base 1100 m, thickness 1000 m, scale 1, erosion 35.05 / 0.223 / 0.081,
/// density 0.125, coverage 0.294.
pub const CLOUD_SLICES: u32 = 64;
pub const CLOUD_DIM: u32 = 512;

/// Read the cloud noise volume's first mip out of its DDS (DX10 header,
/// BC6H_UF16, 512x512x64). The old sky's alone: the game makes the noises
/// its clouds use itself (skyclouds.rs).
pub fn load_cloud_noise(vfs: &mut Vfs) -> Option<Vec<u8>> {
    if !crate::clouds::old_sky() {
        return None;
    }
    let key = vfs.find("content/weather/cloud_noise.dds", None)?;
    let d = vfs.read(&key);
    if d.len() < 148 || &d[0..4] != b"DDS " || &d[84..88] != b"DX10" {
        return None;
    }
    let u = |o: usize| u32::from_le_bytes(d[o..o + 4].try_into().unwrap());
    let (h, w, depth, dxgi, dim) = (u(12), u(16), u(24), u(128), u(132));
    if (w, h, depth, dxgi, dim) != (CLOUD_DIM, CLOUD_DIM, CLOUD_SLICES, 95, 4) {
        eprintln!("cloud noise: unexpected layout {w}x{h}x{depth} dxgi {dxgi} dim {dim}");
        return None;
    }
    let n = (CLOUD_DIM as usize / 4) * (CLOUD_DIM as usize / 4) * 16 * CLOUD_SLICES as usize;
    (d.len() >= 148 + n).then(|| d[148..148 + n].to_vec())
}

/// One of the track's own lamps (LogicScene.proto LightData).
#[derive(Clone, Copy, Debug)]
pub struct TrackLight {
    pub pos: [f32; 3],
    /// the way a spot points (local -Y, see load_lights)
    pub dir: [f32; 3],
    pub color: [f32; 3],
    pub intensity: f32,
    pub radius: f32,
    /// inner / outer cone half-angles, degrees (spot only)
    pub inner: f32,
    pub outer: f32,
    /// f21: 0 = inverse-square, else UE's (1 - (d/r)^2)^exp; below 0 an AC1
    /// lamp: full up to -falloff - 1 of the radius, then a square ramp to 0
    pub falloff: f32,
    pub spot: bool,
    /// f17 disable_auto_switch_off: lit by day as well
    pub always_on: bool,
    /// f14 specular_scale (none given is 0: 37 of the 132 lamps in a captured
    /// frame have no highlight)
    pub gloss: f32,
    pub casts: crate::lampshadow::Casts,
}

fn f32_to_f16(v: f32) -> u16 {
    let b = v.to_bits();
    let sign = ((b >> 16) & 0x8000) as u16;
    let exp = ((b >> 23) & 0xff) as i32;
    let man = b & 0x7f_ffff;
    if exp == 255 {
        return sign | 0x7c00;
    }
    let e = exp - 127 + 15;
    if e >= 31 {
        return sign | 0x7bff;
    }
    if e <= 0 {
        if e < -10 {
            return sign;
        }
        let m = (man | 0x80_0000) >> (1 - e + 13);
        return sign | m as u16;
    }
    sign | ((e as u16) << 10) | ((man >> 13) as u16)
}

fn r11g11b10(u: u32) -> [f32; 3] {
    fn f(bits: u32, mb: u32) -> f32 {
        let m = bits & ((1 << mb) - 1);
        let e = bits >> mb;
        if e == 0 {
            m as f32 / (1u32 << mb) as f32 * 2f32.powi(-14)
        } else if e == 31 {
            65000.0
        } else {
            (1.0 + m as f32 / (1u32 << mb) as f32) * 2f32.powi(e as i32 - 15)
        }
    }
    [f(u & 0x7ff, 6), f((u >> 11) & 0x7ff, 6), f(u >> 22, 5)]
}

/// The heights above ground at which the game's shaders read a volume's three
/// probe layers. The layers were baked at `elev` (1.5 / 5.5 / 13.5 m, the
/// middles of 0-3, 3-8 and 8-19 m), but the lookup (038cea10, every surface
/// shader) spans the texture over the first two of those bands only: v = h/3
/// x 0.5 up to 3 m, then 0.5 + (h - 3)/5 x 0.5 (irradianceVolumeLower /
/// MidElevationMax in the Imola capture). Texel centres at 1/6, 1/2, 5/6 put
/// the layers at 1, 3 and 6.33 m: tree crowns read the open top layer.
/// EVOVIEW_IV_HEIGHTS=baked: at the heights they were baked at.
fn probe_read_heights(elev: [f32; 3]) -> [f32; 3] {
    if crate::envc::var("EVOVIEW_IV_HEIGHTS").map_or(false, |v| v == "baked") {
        return elev;
    }
    let lower = 2.0 * elev[0];
    let mid = 2.0 * elev[1] - lower;
    if !(lower > 0.0 && mid > lower) {
        return elev;
    }
    [lower / 3.0, lower, lower + (mid - lower) * 2.0 / 3.0]
}

/// How much of the sky's light a volume texel lets on (skyamb.rs `occ`), from
/// its first coefficient.
fn sky_share(b0: [f32; 3]) -> f32 {
    let lum = 0.2127 * b0[0].max(0.0) + 0.7152 * b0[1].max(0.0) + 0.0722 * b0[2].max(0.0);
    (lum / 0.175).clamp(0.0, 1.0).powf(2.75).max(0.1)
}

struct Probe {
    pos: [f32; 3],
    tex: String,
    /// f12 night_irradiance_texture (empty when the track has none)
    night: String,
    interval: f32,
    elev: [f32; 3],
    ground: Vec<f32>,
}

fn vec3_of(d: &[u8], s: usize, e: usize) -> [f32; 3] {
    let mut p = [0.0f32; 3];
    fields(d, s, e, |f, v| {
        if (1..=3).contains(&f) {
            p[(f - 1) as usize] = v.f32();
        }
    });
    p
}

/// Read the track-wide environment from the root scene.
/// Track props that play a clip (MeshLodData f24): spectators, flag
/// marshals, the sky dancer. Each animated mesh level owns `variants` bone
/// sets in one storage buffer, played phase-shifted; an instance picks one
/// by its index (instance row float 17 = slot + 1, see `skin_rows`).
#[derive(Default)]
pub struct TrackAnim {
    pub clips: Vec<crate::load::Animation>,
    pub meshes: Vec<AnimMesh>,
    /// bone matrices in the buffer
    pub slots: u32,
}

pub struct AnimMesh {
    /// index into the scene's meshes
    pub mesh: usize,
    pub skel: crate::load::Skeleton,
    pub clip: usize,
    pub base: u32,
    pub variants: u32,
}

impl TrackAnim {
    /// Each copy's clip time at `t`: the copies are spread over the loop
    /// (plus a little per mesh). EVOVIEW_TRACK_ANIM_SYNC: no phase shift
    /// (debugging a frame).
    fn times(&self, t: f32) -> impl Iterator<Item = (usize, u32, f32)> + '_ {
        let sync = crate::envc::var_os("EVOVIEW_TRACK_ANIM_SYNC").is_some();
        self.meshes.iter().enumerate().flat_map(move |(mi, m)| {
            let a = &self.clips[m.clip];
            let len = (a.frames as f32 / a.fps.max(1.0)).max(0.05);
            (0..m.variants).map(move |v| {
                let ph = if sync { 0.0 } else { (v as f32 / m.variants as f32 + m.mesh as f32 * 0.137) * len };
                (mi, v, (t + ph) % len)
            })
        })
    }

    /// `pose` into `out`, re-posing only the copies whose clip frame
    /// (pose_many rounds to frames) is not the one in `keys`. The copies are
    /// phase-shifted, so one or another steps nearly every frame, but each
    /// only at its clip's ~30 fps. False: nothing changed.
    pub fn pose_into(&self, t: f32, keys: &mut Vec<u32>, out: &mut Vec<[f32; 16]>) -> bool {
        let n = self.slots.max(1) as usize;
        if out.len() != n {
            *out = vec![crate::load::IDENTITY; n];
            keys.clear();
        }
        // the copies that step this frame: (mesh, clip time, bone offset)
        let mut jobs: Vec<(usize, f32, usize)> = Vec::new();
        for (k, (mi, v, ct)) in self.times(t).enumerate() {
            let m = &self.meshes[mi];
            let a = &self.clips[m.clip];
            let f = (ct * a.fps).round().max(0.0) as u32;
            if keys.get(k) == Some(&f) {
                continue;
            }
            if k >= keys.len() {
                keys.resize(k + 1, u32::MAX);
            }
            keys[k] = f;
            jobs.push((mi, ct, (m.base as usize) + v as usize * m.skel.bones.len()));
        }
        if jobs.is_empty() {
            return false;
        }
        let pose = |js: &[(usize, f32, usize)]| -> Vec<(usize, Vec<[f32; 16]>)> {
            js.iter().map(|&(mi, ct, o)| {
                let m = &self.meshes[mi];
                let mut p = m.skel.pose_many(&[(&self.clips[m.clip], ct)]);
                p.truncate(m.skel.bones.len());
                (o, p)
            }).collect()
        };
        // a Nordschleife's crowds step hundreds of copies a frame (~1 ms):
        // half of them on a second thread
        let done: Vec<(usize, Vec<[f32; 16]>)> = if jobs.len() >= 64 {
            let (a, b) = jobs.split_at(jobs.len() / 2);
            std::thread::scope(|sc| {
                let h = sc.spawn(|| pose(b));
                let mut r = pose(a);
                r.extend(h.join().unwrap_or_default());
                r
            })
        } else {
            pose(&jobs)
        };
        for (o, p) in done {
            if let Some(dst) = out.get_mut(o..o + p.len()) {
                dst.copy_from_slice(&p);
            }
        }
        true
    }

    /// Every bone set at time `t` (seconds), in buffer order.
    pub fn pose(&self, t: f32) -> Vec<[f32; 16]> {
        let mut out = vec![crate::load::IDENTITY; self.slots.max(1) as usize];
        for (mi, v, ct) in self.times(t) {
            let m = &self.meshes[mi];
            let a = &self.clips[m.clip];
            let nb = m.skel.bones.len();
            {
                let p = m.skel.pose_many(&[(a, ct)]);
                let o = (m.base as usize) + v as usize * nb;
                out[o..o + nb].copy_from_slice(&p[..nb]);
            }
        }
        out
    }
}

/// Write each instance's bone slot (row float 17) into packed 20-float
/// instance rows of scene mesh `src`. Rows of other meshes are left as they are.
pub fn skin_rows(car: &Car, src: usize, rows: &mut [f32]) {
    let Some(a) = car.track_env.as_ref().and_then(|e| e.anim.as_ref()) else { return };
    let Some(m) = a.meshes.iter().find(|m| m.mesh == src) else { return };
    let nb = m.skel.bones.len() as u32;
    for (k, r) in rows.chunks_exact_mut(20).enumerate() {
        r[17] = (m.base + (k as u32 % m.variants) * nb + 1) as f32;
    }
}

/// Write each instance's mesh height bounds (rows floats 18 / 19: local
/// min / max y) for the wind's height falloff.
pub fn wind_rows(pos: &[f32], rows: &mut [f32]) {
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for p in pos.chunks_exact(3) {
        lo = lo.min(p[1]);
        hi = hi.max(p[1]);
    }
    if lo > hi {
        return;
    }
    for r in rows.chunks_exact_mut(20) {
        r[18] = lo;
        r[19] = hi;
    }
}

/// Whether scene mesh `src` is one the track animates.
pub fn is_animated(car: &Car, src: usize) -> bool {
    car.track_env.as_ref().and_then(|e| e.anim.as_ref()).map_or(false, |a| a.meshes.iter().any(|m| m.mesh == src))
}

pub fn load_env(vfs: &mut Vfs) -> TrackEnv {
    let mut env = TrackEnv::default();
    let t0 = std::time::Instant::now();
    let mut laps = crate::perf::Laps::new();
    let roots: Vec<String> = vfs
        .own_keys("scene")
        .into_iter()
        .filter(|k| !k.to_lowercase().contains("/containers/"))
        .collect();
    let mut probes: Vec<Probe> = Vec::new();
    let mut boxes: Vec<(crate::boxprobe::BoxProbe, String)> = Vec::new();
    for key in roots {
        let d = vfs.read(&key);
        fields(&d, 0, d.len(), |f, v| {
            let Some((s, e)) = v.range() else { return };
            if f == 3 {
                // SceneGraphicsSettings
                let mut own = [0.0f32; 62];
                fields(&d, s, e, |gf, gv| match (gf, gv) {
                    (1 | 5 | 8 | 10 | 11 | 13 | 31 | 33 | 41, v) => own[gf as usize] = v.f32(),
                    (6 | 7 | 9 | 12 | 32 | 40 | 60, v) => own[gf as usize] = matches!(v, Val::Varint(n) if n != 0) as u32 as f32,
                    (61, Val::Bytes(a, b)) => env.air.near = Some(crate::skyfog::near_curve(&text(&d, (a, b)))),
                    _ => {}
                });
                // (a track's own number counts where its switch is on)
                let on = |k: usize| own[k] > 0.5;
                let std = crate::skyfog::Place::default();
                env.cloud_lift = own[5];
                env.air = crate::skyfog::Place {
                    haze: if on(40) { own[41] } else { std.haze },
                    start: if on(7) { own[8] } else { std.start },
                    haze_y: if on(6) { own[11] } else { own[1] },
                    haze_follows: on(6),
                    fog_y: if on(32) { own[33] } else { own[31] },
                    fog_follows: on(32),
                    far: if on(12) { own[13] } else { std.far },
                    sky: std.sky,
                    near: if on(9) { Some(crate::skyfog::Near::Fixed(own[10])) } else { env.air.near.filter(|_| on(60)) },
                };
                fields(&d, s, e, |gf, gv| match (gf, gv) {
                    (1, v) => env.haze_min_alt = Some(v.f32()),
                    (8, v) => env.haze_start = Some(v.f32()),
                    (41, v) => env.haze_k = Some(v.f32()),
                    (50, v) => env.night_gamma = Some(v.f32()),
                    (51, v) => env.night_clamp = Some(v.f32()),
                    (4, Val::Bytes(a, b)) => {
                        let mut pos = [0.0f32; 3];
                        let mut scale = [1.0f32; 3];
                        let (mut align, mut tile) = (false, [0.0f32; 2]);
                        fields(&d, a, b, |pf, pv| match (pf, pv) {
                            (1, Val::Bytes(x, y)) => fields(&d, x, y, |tf, tv| {
                                if let Some((i, j)) = tv.range() {
                                    match tf {
                                        1 => pos = vec3_of(&d, i, j),
                                        3 => scale = vec3_of(&d, i, j),
                                        _ => {}
                                    }
                                }
                            }),
                            (2, Val::Bytes(x, y)) => env.pigment_path = Some(text(&d, (x, y))),
                            (3, v) => align = matches!(v, Val::Varint(n) if n != 0),
                            (4, Val::Bytes(x, y)) => fields(&d, x, y, |tf, tv| if let 1 | 2 = tf { tile[tf as usize - 1] = tv.f32() }),
                            _ => {}
                        });
                        // the transform scales a unit [-1, 1] quad: scale is
                        // the HALF size (Road Atlanta: +-548 x +-1096 m)
                        env.pigment_rect = [pos[0] - scale[0], pos[2] - scale[2],
                                            (scale[0] * 2.0).max(1.0), (scale[2] * 2.0).max(1.0)];
                        env.pigment_tile = (align && tile[0] > 0.0 && tile[1] > 0.0).then_some(tile);
                    }
                    _ => {}
                });
                return;
            }
            if f != 2 {
                return;
            }
            let mut kind = String::new();
            let mut pos = [0.0f32; 3];
            let (mut rot, mut half) = ([0.0f32; 3], [1.0f32; 3]);
            let mut body: Option<(usize, usize)> = None;
            fields(&d, s, e, |ef, ev| {
                let Some((a, b)) = ev.range() else { return };
                match ef {
                    3 => {
                        let t = text(&d, (a, b));
                        if t == "Irradiance Probe" || t == "Track Info" || t == "Reflection Probe" {
                            kind = t;
                        }
                    }
                    4 => fields(&d, a, b, |tf, tv| match (tf, tv.range()) {
                        (1, Some((x, y))) => pos = vec3_of(&d, x, y),
                        (2, Some((x, y))) => rot = vec3_of(&d, x, y),
                        (3, Some((x, y))) => half = vec3_of(&d, x, y),
                        _ => {}
                    }),
                    50 => body = Some((a, b)),
                    _ => {}
                }
            });
            let Some((a, b)) = body else { return };
            // surface definitions (actor f109): any entity carrying them
            fields(&d, a, b, |af, av| {
                let (109, Some((x, y))) = (af, av.range()) else { return };
                env.surface_defs.extend(surface_defs_in(&d, x, y));
            });
            if kind == "Irradiance Probe" {
                fields(&d, a, b, |af, av| {
                    let (120, Some((x, y))) = (af, av.range()) else { return };
                    let mut p = Probe {
                        pos,
                        tex: String::new(),
                        night: String::new(),
                        interval: 4.5,
                        elev: [1.5, 5.5, 13.5],
                        ground: Vec::new(),
                    };
                    fields(&d, x, y, |pf, pv| match (pf, pv) {
                        (1, Val::Bytes(i, j)) => p.tex = text(&d, (i, j)),
                        (12, Val::Bytes(i, j)) => p.night = text(&d, (i, j)),
                        (2, v) => p.interval = v.f32(),
                        (3, v) => p.elev[0] = v.f32(),
                        (4, v) => p.elev[1] = v.f32(),
                        (5, v) => p.elev[2] = v.f32(),
                        (6, Val::Bytes(i, j)) => {
                            p.ground = d[i..j]
                                .chunks_exact(4)
                                .map(|c| f32::from_le_bytes(c.try_into().unwrap()))
                                .collect();
                        }
                        _ => {}
                    });
                    if !p.tex.is_empty() && p.interval > 0.0 {
                        probes.push(p);
                    }
                });
            } else if kind == "Reflection Probe" {
                fields(&d, a, b, |af, av| {
                    let (118, Some((x, y))) = (af, av.range()) else { return };
                    let mut p = crate::boxprobe::BoxProbe { pos, rot, half, importance: 0.0, intensity: 0.0, edge: 0.0, cube: 0 };
                    let (mut tex, mut not_box) = (String::new(), false);
                    fields(&d, x, y, |pf, pv| match (pf, pv) {
                        (1, Val::Bytes(i, j)) => tex = text(&d, (i, j)),
                        (2, Val::Bytes(i, j)) => fields(&d, i, j, |sf, sv| {
                            let (1, Some((k, l))) = (sf, sv.range()) else { return };
                            fields(&d, k, l, |qf, qv| match (qf, qv) {
                                (1, v) => p.importance = v.f32(),
                                (2, v) => p.intensity = v.f32(),
                                (3, v) => p.edge = v.f32(),
                                (5, Val::Varint(n)) => not_box = n != 0,
                                _ => {}
                            });
                        }),
                        _ => {}
                    });
                    // (an edgeBlend of 0 leaves a weight of 0)
                    if !tex.is_empty() && !not_box && p.edge > 0.0 {
                        boxes.push((p, tex));
                    }
                });
            } else if kind == "Track Info" {
                // f50.f111.f1.f4 = { f1 lon f64, f2 lat f64 }
                fields(&d, a, b, |x, xv| {
                    let (111, Some((i, j))) = (x, xv.range()) else { return };
                    fields(&d, i, j, |y, yv| {
                        let (1, Some((k, l))) = (y, yv.range()) else { return };
                        fields(&d, k, l, |z, zv| {
                            if let (5, Val::Varint(t)) = (z, zv) {
                                env.tz = t as u32;
                                return;
                            }
                            let (4, Some((m, n))) = (z, zv.range()) else { return };
                            fields(&d, m, n, |w, wv| match w {
                                1 => env.lon = wv.f32() as f64,
                                2 => {
                                    env.lat = wv.f32() as f64;
                                    env.has_geo = true;
                                }
                                _ => {}
                            });
                        });
                    });
                });
            }
        });
    }
    laps.lap("env: root scenes");
    // Spa's root scene sits 100 m below its road (as cams.rs and laps.rs
    // found of its cameras and splines): the ground heights its irradiance
    // columns carry against the racing line. ⚠ The whole track read the
    // volumes' top layer, 13.5 m up, and shade was lit like open ground.
    let ground_at = |probes: &[Probe], x: f32, z: f32| -> Option<f32> {
        let d2 = |p: &Probe| (p.pos[0] - x).powi(2) + (p.pos[2] - z).powi(2);
        let q = probes.iter().filter(|p| p.ground.len() >= 256).min_by(|a, b| d2(a).total_cmp(&d2(b)))?;
        (d2(q) < 80.0 * 80.0).then(|| q.ground.iter().sum::<f32>() / q.ground.len() as f32)
    };
    let line = vfs.own_keys("aisplinedata").into_iter().find(|k| k.to_lowercase().contains("ideal_line") && !k.to_lowercase().contains("pit"))
        .map(|k| crate::trackdrive::line_points(&vfs.read(&k))).unwrap_or_default();
    let dy = crate::boxprobe::datum(line.iter().step_by(25).filter_map(|p| Some(p.y - ground_at(&probes, p.x, p.z)?)).filter(|d| d.is_finite()).collect());
    if dy != 0.0 {
        println!("track env: the scene's light data is {dy:+.0} m off the road - moved");
        for p in &mut probes {
            p.ground.iter_mut().for_each(|g| *g += dy);
        }
        boxes.iter_mut().for_each(|(b, _)| b.pos[1] += dy);
    }
    laps.lap("env: line");
    if crate::envc::var("EVOVIEW_BOX_PROBES").map_or(true, |v| v != "0") {
        let mut names = Vec::new();
        for (p, tex) in boxes {
            let tex = tex.replace('\\', "/");
            env.boxes.add(p, tex.trim_end_matches(".texture"), &mut names, &mut |s| crate::load::load_cubemap(vfs, s));
        }
        if !env.boxes.probes.is_empty() {
            println!("track env: {} local reflection probe(s), {} cubemap(s)", env.boxes.probes.len(), env.boxes.cubes.len());
        }
    }
    laps.lap("env: cubemaps");
    if !probes.is_empty() {
        env.iv = build_atlas(vfs, &probes, crate::skyamb::night_params(env.night_gamma, env.night_clamp));
        if let Some(iv) = &env.iv {
            let mut sum = 0.0f64;
            let mut n = 0usize;
            for p in &probes {
                for g in &p.ground {
                    if g.is_finite() {
                        sum += *g as f64;
                        n += 1;
                    }
                }
            }
            env.ground_y = if n > 0 { (sum / n as f64) as f32 } else { 0.0 };
            println!(
                "track env: {} irradiance probe(s), atlas {}x12x{} at ({:.0},{:.0}), {:.2}s",
                probes.len(), iv.nx * 16, iv.nz * 16, iv.origin[0], iv.origin[1],
                t0.elapsed().as_secs_f32());
        }
    }
    if env.has_geo {
        println!("track env: lat {:.3} lon {:.3}, time zone {}", env.lat, env.lon,
                 crate::sky::TZ_NAMES.get(env.tz as usize).unwrap_or(&"?"));
        crate::sky::place(env.lat, env.lon, env.tz);
    }
    laps.lap("env: light volumes");
    env.lights = load_lights(vfs);
    laps.lap("env: lamps");
    env.decals = crate::decals::load(vfs).filter(|_| crate::envc::var("EVOVIEW_DECALS").map_or(true, |v| v != "0"));
    if dy != 0.0 {
        // the root scene's lamps with it, those in containers are right
        for l in &mut env.lights {
            if ground_at(&probes, l.pos[0], l.pos[2]).is_some_and(|g| (l.pos[1] + dy - g).abs() < (l.pos[1] - g).abs()) {
                l.pos[1] += dy;
            }
        }
    }
    laps.lap("env: decals");
    env.cloud_noise = load_cloud_noise(vfs);
    laps.lap("env: cloud noise");
    if env.cloud_noise.is_some() {
        println!("track env: cloud noise 512x512x64 BC6H");
    }
    if let Some(p) = &env.pigment_path {
        println!("track env: pigment {} over {:?}", p, env.pigment_rect);
    }
    env
}

/// A marshals' light panel ("dlp"), start light or pit exit light, which the
/// game colours by the flag of the moment: placeholder magenta on most
/// tracks, a fixed green or red on some. ⚠ Dark here, as no flag is out
/// (drawn as authored, they lit Monza's and Oulton Park's verges magenta).
fn signal_lamp(name: &str, c: [f32; 3]) -> bool {
    name.to_lowercase().contains("dlp") || c[0].min(c[2]) > 2.0 * c[1] + 0.2
}

/// Every LightData (actor f101) and InstancedLightData (f139) in the
/// track's scenes, containers included.
///
/// ⚠ Guesses (strict ids TL1..TL3): a spot shines along its local -Y (367 of
/// 490 spots at four circuits point down that way, 9 up; +Z would point 167
/// of them at the sky); container scenes are taken as placed at the world
/// origin; instanced positions are world positions, as the mesh loader
/// reads them.
///
/// Signal lamps are left out (signal_lamp).
pub fn load_lights(vfs: &mut Vfs) -> Vec<TrackLight> {
    let mut out = Vec::new();
    let keys = vfs.own_keys("scene");
    use crate::lampshadow::Casts;
    // (a lamp with a shadow map in a file of its own: Casts::Movers)
    let baked = std::cell::Cell::new(false);
    let parse_light = |d: &[u8], a: usize, b: usize| -> TrackLight {
        let mut l = TrackLight {
            pos: [0.0; 3], dir: [0.0, -1.0, 0.0], color: [1.0; 3], intensity: 1.0, radius: 10.0,
            inner: 0.0, outer: 45.0, falloff: 0.0, spot: false, always_on: false, gloss: 0.0, casts: Casts::No,
        };
        fields(d, a, b, |f, v| match (f, v) {
            (1, Val::Varint(t)) => l.spot = t == 1,
            (2, Val::Bytes(x, y)) => {
                let c = vec3_of(d, x, y);
                l.color = c;
            }
            (3, v) => l.intensity = v.f32(),
            (4, v) => l.radius = v.f32(),
            (5, v) => l.inner = v.f32(),
            (6, v) => l.outer = v.f32(),
            (14, v) => l.gloss = v.f32(),
            (7, Val::Varint(t)) if t != 0 => l.casts = Casts::All,
            (11, Val::Bytes(x, y)) if y > x => baked.set(true),
            (21, v) => l.falloff = v.f32(),
            (17, Val::Varint(t)) => l.always_on = t != 0,
            _ => {}
        });
        l
    };
    // where each container scene is placed (ContainerActorData f121 under a
    // node): the lamps inside are local to it. One level, like cams.rs.
    let norm = |p: &str| p.to_lowercase().replace('\\', "/");
    let mut placed: std::collections::HashMap<String, glam::Mat4> = Default::default();
    // (and which lamps are the race control's)
    let mut control = crate::signals::Lamps::default();
    for key in &keys {
        let d = vfs.read(key);
        control.scan(&d);
        fields(&d, 0, d.len(), |f, v| {
            let (2, Some((s, e))) = (f, v.range()) else { return };
            let mut xf = None;
            let mut path = None;
            fields(&d, s, e, |g, x| match (g, x.range()) {
                (4, Some((ta, tb))) => xf = Some(crate::load::parse_transform(&d, ta, tb)),
                (50, Some((ia, ib))) => fields(&d, ia, ib, |h, y| {
                    if let (121, Some((ca, cb))) = (h, y.range()) {
                        fields(&d, ca, cb, |m, z| if let (1, Some(r)) = (m, z.range()) { path = Some(text(&d, r)) });
                    }
                }),
                _ => {}
            });
            if let (Some(xf), Some(path)) = (xf, path) {
                placed.insert(norm(&path), crate::load::trs(xf.0, xf.1, xf.2));
            }
        });
    }
    control.place(|m| {
        let key = vfs.find(m, None)?;
        crate::load::mesh_centre(&vfs.read(&key))
    });
    for key in keys {
        let d = vfs.read(&key);
        let cont = placed.get(&norm(&key)).copied().unwrap_or(glam::Mat4::IDENTITY);
        if crate::envc::var_os("EVOVIEW_LIGHT_LOG").is_some() && cont != glam::Mat4::IDENTITY {
            println!("LIGHTCONT {key} at {:?}", cont.w_axis.truncate());
        }
        fields(&d, 0, d.len(), |f, v| {
            let (2, Some((s, e))) = (f, v.range()) else { return };
            let mut pos = [0.0f32; 3];
            let mut rot = [0.0f32; 3];
            let mut scl = [1.0f32; 3];
            let mut body = None;
            let mut name = String::new();
            let (mut guid, mut tagged) = ([0u64; 2], false);
            fields(&d, s, e, |ef, ev| {
                // (its guid, and the one it has within its own scene file)
                if let (12 | 17, Val::F64(g)) = (ef, ev) {
                    guid[(ef == 17) as usize] = g.to_bits();
                }
                let Some((a, b)) = ev.range() else { return };
                match ef {
                    1 => name = text(&d, (a, b)),
                    3 => tagged |= crate::signals::is_signal_tag(&d[a..b]),
                    4 => fields(&d, a, b, |tf, tv| {
                        if let Some((x, y)) = tv.range() {
                            match tf {
                                1 => pos = vec3_of(&d, x, y),
                                2 => rot = vec3_of(&d, x, y),
                                3 => scl = vec3_of(&d, x, y),
                                _ => {}
                            }
                        }
                    }),
                    50 => body = Some((a, b)),
                    _ => {}
                }
            });
            let Some((a, b)) = body else { return };
            // the node's transform: a lamp actor's own place, and the frame
            // an instanced set's positions are in (like instanced meshes,
            // load.rs). ⚠ Container scenes' own placement is not applied
            // here yet.
            let s0 = if scl == [0.0; 3] { [1.0; 3] } else { scl };
            let node = cont * crate::load::trs(pos, rot, s0);
            let down_m = |m: glam::Mat4| -> [f32; 3] {
                let v = -m.y_axis.truncate().normalize_or_zero();
                v.into()
            };
            fields(&d, a, b, |af, av| {
                let Some((x, y)) = av.range() else { return };
                if af == 101 {
                    let mut l = parse_light(&d, x, y);
                    // the race control's: dark but for the pit exit's
                    let Some(c) = control.colour(guid, pos.into(), tagged, l.color) else { return };
                    if c == l.color && signal_lamp(&name, l.color) {
                        return;
                    }
                    l.color = c;
                    l.pos = node.w_axis.truncate().into();
                    l.dir = down_m(node);
                    out.push(l);
                } else if af == 139 {
                    // { f1 max_distance, f2 fade, f3 LightData, f4 InstanceSetData }
                    let mut proto = None;
                    let (mut pb, mut rb) = (None, None);
                    fields(&d, x, y, |lf, lv| {
                        let Some((i, j)) = lv.range() else { return };
                        match lf {
                            3 => proto = Some(parse_light(&d, i, j)),
                            4 => fields(&d, i, j, |sf, sv| {
                                if let Some(r) = sv.range() {
                                    match sf {
                                        2 => pb = Some(r),
                                        3 => rb = Some(r),
                                        _ => {}
                                    }
                                }
                            }),
                            _ => {}
                        }
                    });
                    let (Some(p), Some((ps, pe))) = (proto, pb) else { return };
                    let f3 = |s: usize, i: usize| -> [f32; 3] {
                        std::array::from_fn(|k| f32::from_le_bytes(d[s + i * 12 + k * 4..s + i * 12 + k * 4 + 4].try_into().unwrap()))
                    };
                    if crate::envc::var_os("EVOVIEW_LIGHT_LOG").is_some() {
                        println!("LIGHTSET {} lamps node pos {pos:?} rot {rot:?}", (pe - ps) / 12);
                    }
                    for i in 0..(pe - ps) / 12 {
                        let mut l = p;
                        let e = match rb {
                            Some((rs, re)) if rs + (i + 1) * 12 <= re => f3(rs, i),
                            _ => [0.0; 3],
                        };
                        let m = node * crate::load::trs(f3(ps, i), e, [1.0; 3]);
                        l.pos = m.w_axis.truncate().into();
                        l.dir = down_m(m);
                        out.push(l);
                    }
                }
            });
        });
    }
    if baked.get() {
        out.iter_mut().filter(|l| l.casts == Casts::All).for_each(|l| l.casts = Casts::Movers);
    }
    if !out.is_empty() {
        let spots = out.iter().filter(|l| l.spot).count();
        println!("track env: {} lamp(s) ({} spot, {} point)", out.len(), spots, out.len() - spots);
        crate::strict::note("TL1", "track lamps", "spot lights shine along local -Y");
    }
    if crate::envc::var_os("EVOVIEW_LIGHT_LOG").is_some() {
        for l in &out {
            println!("LIGHT {:?} dir {:?} rgb {:?} I {} r {} in {} out {} fall {} spot {} on {}", l.pos, l.dir, l.color,
                     l.intensity, l.radius, l.inner, l.outer, l.falloff, l.spot, l.always_on);
        }
    }
    out
}

fn build_atlas(vfs: &mut Vfs, probes: &[Probe], night_iv: [f32; 2]) -> Option<IvAtlas> {
    let interval = probes[0].interval;
    let cell = interval * 16.0;
    let minx = probes.iter().map(|p| p.pos[0]).fold(f32::MAX, f32::min);
    let minz = probes.iter().map(|p| p.pos[2]).fold(f32::MAX, f32::min);
    let maxx = probes.iter().map(|p| p.pos[0]).fold(f32::MIN, f32::max);
    let maxz = probes.iter().map(|p| p.pos[2]).fold(f32::MIN, f32::max);
    let nx = ((maxx - minx) / cell).round() as u32 + 1;
    let nz = ((maxz - minz) / cell).round() as u32 + 1;
    if nx == 0 || nz == 0 || nx > 256 || nz > 256 {
        return None;
    }
    let (w, h, dpt) = ((nx * 16) as usize, 24usize, (nz * 16) as usize);
    let mut texels = vec![0u16; w * h * dpt * 4];
    let mut filled = vec![false; (nx * nz) as usize];
    // running mean, for columns no probe covers
    let mut mean = [[0.0f64; 3]; 4];
    let mut mean_g = 0.0f64;
    let mut count = 0usize;
    let mut decoded: Vec<(usize, usize, Vec<[f32; 3]>, Vec<f32>, Option<Vec<[f32; 3]>>)> = Vec::new();
    let mut n_night = 0usize;
    // (hundreds of small files: read side by side, as they lie on the disk)
    const BYTES: usize = 64 * 3 * 16 * 4;
    let file = |vfs: &Vfs, tex: &str| if tex.is_empty() { None } else { vfs.find(&format!("{tex}mips"), None) };
    let keys: Vec<String> = probes.iter().flat_map(|p| [&p.tex, &p.night]).filter_map(|t| file(vfs, t)).collect::<std::collections::BTreeSet<_>>().into_iter().collect();
    let raws: std::collections::HashMap<&str, Vec<u8>> = keys.iter().map(|k| k.as_str()).zip(vfs.read_starts(&keys, BYTES)).collect();
    let read_iv = |vfs: &Vfs, tex: &str| -> Option<Vec<[f32; 3]>> {
        let raw = raws.get(file(vfs, tex)?.as_str())?;
        if raw.len() < BYTES {
            return None;
        }
        Some(raw
            .chunks_exact(4)
            .take(64 * 3 * 16)
            .map(|c| r11g11b10(u32::from_le_bytes(c.try_into().unwrap())))
            .collect())
    };
    for p in probes {
        let ix = ((p.pos[0] - minx) / cell).round() as usize;
        let iz = ((p.pos[2] - minz) / cell).round() as usize;
        let Some(px) = read_iv(vfs, &p.tex) else { continue };
        let night = read_iv(vfs, &p.night);
        n_night += night.is_some() as usize;
        for (i, c) in px.iter().enumerate() {
            let coef = i % 4;
            for k in 0..3 {
                mean[coef][k] += c[k] as f64;
            }
        }
        let g: Vec<f32> = if p.ground.len() >= 256 { p.ground.clone() } else { vec![0.0; 256] };
        mean_g += g.iter().map(|x| *x as f64).sum::<f64>() / 256.0;
        count += 1;
        decoded.push((ix, iz, px, g, night));
    }
    if count == 0 {
        return None;
    }
    let n_px = (count * 16 * 3 * 16) as f64;
    let mean: Vec<[f32; 3]> = mean
        .iter()
        .map(|m| [(m[0] / n_px) as f32, (m[1] / n_px) as f32, (m[2] / n_px) as f32])
        .collect();
    let mean_g = (mean_g / count as f64) as f32;
    let mut put = |x: usize, y: usize, z: usize, c: [f32; 3], g: f32| {
        let o = ((z * h + y) * w + x) * 4;
        texels[o] = f32_to_f16(c[0]);
        texels[o + 1] = f32_to_f16(c[1]);
        texels[o + 2] = f32_to_f16(c[2]);
        texels[o + 3] = f32_to_f16(g);
    };
    for (ix, iz, px, g, night) in &decoded {
        filled[iz * nx as usize + ix] = true;
        for cz in 0..16 {
            for layer in 0..3 {
                for cx in 0..16 {
                    for coef in 0..4 {
                        let i = (cz * 3 + layer) * 64 + cx * 4 + coef;
                        // (a: the ground's height; in the second coefficient's rows the
                        // cell's share of the sky, which the game takes cell by cell)
                        let gh = if coef == 1 { sky_share(px[i - 1]) } else { g[cz * 16 + cx] };
                        put(ix * 16 + cx, coef * 3 + layer, iz * 16 + cz, px[i], gh);
                        // the game's pass (05153870) limits each texel, then
                        // samples between them: the other way round, every
                        // colour met the limit at its own height, and walls
                        // beside lamps were striped like a rainbow
                        let nc = night.as_ref().map_or([0.0; 3], |n| crate::skyamb::night_texel(n[i], night_iv));
                        put(ix * 16 + cx, 12 + coef * 3 + layer, iz * 16 + cz, nc, gh);
                    }
                }
            }
        }
    }
    if n_night > 0 {
        println!("track env: night irradiance on {n_night} of {} probe(s)", decoded.len());
    }
    for iz in 0..nz as usize {
        for ix in 0..nx as usize {
            if filled[iz * nx as usize + ix] {
                continue;
            }
            for cz in 0..16 {
                for y in 0..12 {
                    for cx in 0..16 {
                        put(ix * 16 + cx, y, iz * 16 + cz, mean[y / 3], if y / 3 == 1 { sky_share(mean[0]) } else { mean_g });
                        put(ix * 16 + cx, 12 + y, iz * 16 + cz, [0.0; 3], mean_g);
                    }
                }
            }
        }
    }
    Some(IvAtlas {
        origin: [minx, minz],
        interval,
        nx,
        nz,
        elev: probes[0].elev,
        texels,
    })
}

/// Sun direction (unit vector TO the sun, world Y up) for a latitude and a
/// local solar time on a day of the year.
///
/// ⚠ World orientation: taken as +X east, -Z north. The track files carry no
/// north vector that has been found yet; override with EVOVIEW_SUN=az,el
/// (degrees, azimuth clockwise from north).
pub fn sun_direction(lat_deg: f64, day: f64, solar_hour: f64) -> (f32, f32) {
    let decl = 23.44f64.to_radians() * ((360.0 / 365.0) * (day - 81.0)).to_radians().sin();
    let lat = lat_deg.to_radians();
    let ha = (15.0 * (solar_hour - 12.0)).to_radians();
    let el = (lat.sin() * decl.sin() + lat.cos() * decl.cos() * ha.cos()).asin();
    let az = (-ha.sin()).atan2(decl.tan() * lat.cos() - lat.sin() * ha.cos());
    let az = (az.to_degrees() + 360.0) % 360.0;
    (az as f32, el.to_degrees() as f32)
}

pub fn sun_vector(az_deg: f32, el_deg: f32) -> glam::Vec3 {
    let (az, el) = (az_deg.to_radians(), el_deg.to_radians());
    // north = -Z, east = +X
    glam::Vec3::new(az.sin() * el.cos(), el.sin(), -az.cos() * el.cos()).normalize()
}

// ------------------------------------------------------------------- GPU ---

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct FrameUniform {
    pub view_proj: [[f32; 4]; 4],
    pub inv_view_proj: [[f32; 4]; 4],
    pub eye: [f32; 4],
    pub sun: [f32; 4],
    pub sun_color: [f32; 4],
    pub haze: [f32; 4],
    pub iv_origin: [f32; 4],
    pub iv_elev: [f32; 4],
    pub misc: [f32; 4],
    /// the base's sun shadow map: world -> light clip, and its parameters
    pub light_vp: [[f32; 4]; 4],
    pub shadow: [f32; 4],
    /// the lead's grade: x exposure, y use LUT, z which LUT (1 outdoor)
    pub grade: [f32; 4],
    /// pigment map rect: x min x, y min z, z 1/size x, w 1/size z (0 = none)
    pub pigment: [f32; 4],
    /// EVOVIEW_TRACK_DEBUG: 1 albedo, 2 irradiance x10, 3 AO, 4 normal, 5 shadow, 8 LOD crossfade
    pub debug: [f32; 4],
    /// time of day (sky::Sky::pack)
    pub sky: [[f32; 4]; 4],
    /// lamp grid: x min x, y min z, z 1/cell, w cells across
    pub lamp_grid: [f32; 4],
    /// x cells deep, y lamp count, z lamp strength (EVOVIEW_LAMP_K x on), w night IV on
    pub lamps: [f32; 4],
    /// the far shadow cascade (render::Uniforms.light_vp_far / shadow_far)
    pub light_vp_far: [[f32; 4]; 4],
    pub shadow_far: [f32; 4],
    /// x haze start distance (m), y cloud steps (0 = default), z per-frame
    /// cloud-march offset (golden-ratio sequence)
    pub haze2: [f32; 4],
    /// clouds: x base height above the ground (m), y thickness, z coverage
    /// (0 = none), w density
    pub clouds: [f32; 4],
    /// x noise scale, y erosion detail scale, z erosion width, w erosion
    /// hardness
    pub clouds2: [f32; 4],
    /// x time (s, for wind), y wind x, z wind z (m/s), w 1 = noise present
    pub clouds3: [f32; 4],
    /// x cirrus amount (0 = none), y cirrus height above the ground (m),
    /// z 1 = cirrus texture present, w cloud-shadow strength on the ground
    pub clouds4: [f32; 4],
    /// weather map: x present, y length m, z width m, w angle rad
    pub clouds5: [f32; 4],
    /// cloud shadow map: x min x, y min z, z span (m), w 1 = drawn
    pub cmap: [f32; 4],
    /// x ground wetness, y falling rain (rain.rs), z time
    pub wet: [f32; 4],
    /// the middle cascade and the driven car's hero map
    /// (render::Uniforms.light_vp_mid / shadow_mid / _hero)
    pub light_vp_mid: [[f32; 4]; 4],
    pub shadow_mid: [f32; 4],
    pub light_vp_hero: [[f32; 4]; 4],
    pub shadow_hero: [f32; 4],
    /// x texture LOD bias (TAA's in the main view, 0 in the others)
    pub lod: [f32; 4],
    /// physical sky (sky_pano_pass): xyz the true sun direction (the key
    /// light is the moon at night), w 1 = on
    pub atm: [f32; 4],
    /// x the cloud panorama's history blend (1 = no history), y radiance
    /// scale, z cloud march steps in the panorama, w falling rain
    pub atm2: [f32; 4],
    /// cloud light: x sun gain, y ambient gain, z extinction scale toward
    /// the sun, w powder strength
    pub atm3: [f32; 4],
    /// x the deck's extinction as seen (not as shadow) over the shadow's,
    /// y the share of TAA's mip bias see-through materials take, zw the
    /// light wrap the sun's height leaves on grass / foliage and on ground
    pub atm4: [f32; 4],
    /// the cars' lamps on the road (BEAMS)
    pub beams: [Beam; BEAM_N],
    /// the game's ambient (skyamb.rs): per L1 coefficient rgb the sky's
    /// harmonics x 1.75, w the sun-bounce weight
    pub amb: [[f32; 4]; 4],
    /// night volumes: x multiplier; y sunShadowingFactor, what the hour and
    /// the weather leave of the sun; z 1 over the maps' anisotropy
    pub amb_night: [f32; 4],
    /// the sun's light at the cloud deck and at the cirrus (skyamb::high_sun)
    /// and the light from above under a closed deck (skyamb::deck_ambient), its
    /// w the eye's height, km (skyamb::eye)
    pub high_sun: [[f32; 4]; 3],
    /// the local reflection probes: bounds of all their boxes, lo.w how many;
    /// then box_reflection_probe_intensity_by_sun_elevation (rgb)
    pub boxes: [[f32; 4]; 3],
    /// the weather: rgb what the air scatters, w its haze; x the share of the
    /// sun it scatters, y 1 = the game's clouds and air, z the sun's disc,
    /// w 1 = this view lays the air near the ground over things itself; the
    /// sun's light here; the light above the air, w how blurred the road
    /// mirrors (sky::curves::ROAD_BLUR); x the twilight's own glow, y the
    /// stars, z how strong the air's light is drawn,
    /// w the wind (the light here's w: its gusts); skyfog::rows
    pub wx: [[f32; 4]; 5 + crate::skyfog::ROWS],
    /// where the track mirrors the cube round the driven car (probe::scenery_box)
    pub cube: [[f32; 4]; 4],
    /// the road's own rubber and water (dyntrack.rs): xy its corner (world x,
    /// z), z tiles a metre (0 = this track has none), w how much of the rubber
    /// is there
    pub ground: [f32; 4],
    /// the lamps' shadow maps (lampshadow.rs Told): the views, and which beams
    /// have the last two
    pub spots: [[[f32; 4]; 4]; crate::lampshadow::N],
    pub spot_heads: [f32; 4],
}

/// Track lamp radiance per unit of LightData intensity: 1 / 4 pi (the game's
/// light buffer, two captures). EVOVIEW_LAMP_K overrides.
pub fn lamp_k() -> f32 {
    crate::envc::f32_or("EVOVIEW_LAMP_K", 0.25 / std::f32::consts::PI)
}

/// How many car lamps light the track: the player's PLAYER_BEAMS (head, tail
/// and rain lights), then the nearest lit opponents' or traffic cars'.
pub const BEAM_N: usize = 14;
pub const PLAYER_BEAMS: usize = 5;

/// The game's shaders whose lamps reach round a surface (ligthWrapAtByLight):
/// by the meshes they drew in a captured frame, the plain Uber, the interiors,
/// people, trees and grass do without.
fn wraps_lamps(shader: &str) -> bool {
    ["uberbiplanar", "dynamictrack", "fence", "interiormapping", "terrainnew"].iter().any(|s| shader.starts_with(s))
}

/// The cameras of the shadow passes: the sun's three, then the lamps'
/// (render.rs numbers its layers with the hero map, the car's alone, between).
const SHADOW_CAMS: usize = 3 + crate::lampshadow::JOBS;

fn shadow_cam(layer: usize) -> usize {
    if layer > crate::render::LAYER_HERO as usize { layer - 1 } else { layer.min(2) }
}

/// A car's lamp on the road: xyz position + radius; xyz direction + the cosine
/// of the outer angle; rgb x intensity / 4 pi (0 = off) + the falloff's
/// exponent; the cosine of the inner angle, 1 = a flame's light all round, a
/// head light's pattern (1 as it lies, 2 mirrored, 0 none), how far the lamp
/// is rolled about its direction (radians).
pub type Beam = [[f32; 4]; 4];

/// This frame's (render.rs fills it from lights.rs `head_beams` and traffic.rs
/// `beams`; Track::update copies it into the frame uniform).
pub static BEAMS: std::sync::Mutex<[Beam; BEAM_N]> = std::sync::Mutex::new([[[0.0; 4]; 4]; BEAM_N]);

/// The cloud shadow map: texels across, and the ground it spans (m). The
/// noise itself is ~16 m a texel (8 km over 512), so 16 m texels lose nothing.
pub const CMAP_DIM: u32 = 512;

/// The clear sky's panorama (track.wgsl pano_uv): azimuth across, elevation
/// down from the zenith to 0.1 rad below the horizon, rows spaced by the
/// square root so the horizon band gets the most of them. a: how much of what
/// is behind the air comes through. (The clouds have a map of their own,
/// skyclouds.rs.)
pub struct SkyPano {
    pub on: bool,
    w: u32,
    h: u32,
    sky: wgpu::Texture,
    sky_hist_tex: wgpu::Texture,
    sky_view: wgpu::TextureView,
    pub sky_hist: wgpu::TextureView,
    /// what the sky now held was drawn from (`sky_inputs`)
    sky_from: Shared<Option<SkyFrom>>,
}

type SkyFrom = ([[f32; 4]; 12], [[f32; 4]; 4]);

/// A `Cell` the threads recording the frame's passes can share (render.rs
/// records the shadow, mirror, probe, car and motion passes on workers while
/// the main pass is recorded on the render thread; all of them read the
/// track's state through `&TrackRender`).
struct Shared<T: Copy>(std::sync::Mutex<T>);

impl<T: Copy> Shared<T> {
    fn new(v: T) -> Self {
        Shared(std::sync::Mutex::new(v))
    }
    fn get(&self) -> T {
        *self.0.lock().unwrap_or_else(|e| e.into_inner())
    }
    fn set(&self, v: T) {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = v;
    }
    fn replace(&self, v: T) -> T {
        std::mem::replace(&mut *self.0.lock().unwrap_or_else(|e| e.into_inner()), v)
    }
}

pub const PANO_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;

impl FrameUniform {
    /// Everything fs_sky_atm (track.wgsl sky_physical) reads of the frame
    /// (not wx[3].w, the road's blur, which moves with the water all the time).
    fn sky_inputs(&self) -> SkyFrom {
        let (s, w) = (&self.sky, &self.wx);
        ([self.sun, self.sun_color, s[0], s[1], s[2], s[3], self.atm, [self.haze[3], self.atm2[1], 0.0, 0.0], w[0], [w[1][0], 0.0, 0.0, 0.0], [w[3][0], w[3][1], w[3][2], 0.0], [self.high_sun[2][3], 0.0, 0.0, 0.0]], self.amb)
    }
}

impl SkyPano {
    fn new(device: &wgpu::Device) -> SkyPano {
        // EVOVIEW_SKY_MODEL=old: the gradient sky, clouds marched per pixel
        let on = !crate::clouds::old_sky();
        let (w, h) = if on {
            (crate::envc::f32_or("EVOVIEW_ATM_W", 512.0) as u32, crate::envc::f32_or("EVOVIEW_ATM_H", 256.0) as u32)
        } else {
            (1, 1)
        };
        let mk = |label: &str, usage: wgpu::TextureUsages| device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: PANO_FORMAT,
            usage,
            view_formats: &[],
        });
        let sky = mk("sky pano", wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC);
        let sky_hist_tex = mk("sky pano (read)", wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST);
        SkyPano {
            on,
            w,
            h,
            sky_view: sky.create_view(&Default::default()),
            sky_hist: sky_hist_tex.create_view(&Default::default()),
            sky,
            sky_hist_tex,
            sky_from: Shared::new(None),
        }
    }
}
pub const CMAP_SPAN: f32 = 8192.0;

/// Lamps on the GPU: 3 vec4 each (pos+radius, colour*intensity+falloff,
/// dir+cos outer, then cos inner / spot / -) in one storage buffer, and a
/// uniform XZ grid of index lists so a pixel only walks the lamps that can
/// reach it.
pub const LAMP_CELL: f32 = 24.0;
/// cells across at most
const LAMP_CELLS: u32 = 1024;
/// lamps the shader walks in a cell (track.wgsl local_light)
const LAMP_CELL_MAX: usize = 64;

pub struct LampGrid {
    pub lamps: Vec<[f32; 16]>,
    /// per cell: [start, count] into `index`, the count's upper half how many
    /// of them, the first, are lit by day
    pub cells: Vec<[u32; 2]>,
    pub index: Vec<u32>,
    pub rect: [f32; 4],
    pub nz: u32,
}

pub fn lamp_grid(lights: &[TrackLight]) -> Option<LampGrid> {
    if lights.is_empty() {
        return None;
    }
    let (mut x0, mut z0, mut x1, mut z1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    for l in lights {
        x0 = x0.min(l.pos[0] - l.radius);
        z0 = z0.min(l.pos[2] - l.radius);
        x1 = x1.max(l.pos[0] + l.radius);
        z1 = z1.max(l.pos[2] + l.radius);
    }
    // a large map (Shutoko, 30 km) gets larger cells, not lamps piled up in
    // the last row
    let cell_m = LAMP_CELL.max((x1 - x0).max(z1 - z0) / LAMP_CELLS as f32);
    let nx = (((x1 - x0) / cell_m).ceil() as u32).clamp(1, LAMP_CELLS);
    let nz = (((z1 - z0) / cell_m).ceil() as u32).clamp(1, LAMP_CELLS);
    let mut lists: Vec<Vec<u32>> = vec![Vec::new(); (nx * nz) as usize];
    let mut lamps = Vec::with_capacity(lights.len());
    for (i, l) in lights.iter().enumerate() {
        let cell = |v: f32, o: f32, n: u32| (((v - o) / cell_m).floor() as i64).clamp(0, n as i64 - 1) as u32;
        for cz in cell(l.pos[2] - l.radius, z0, nz)..=cell(l.pos[2] + l.radius, z0, nz) {
            for cx in cell(l.pos[0] - l.radius, x0, nx)..=cell(l.pos[0] + l.radius, x0, nx) {
                lists[(cz * nx + cx) as usize].push(i as u32);
            }
        }
        let (ci, co) = (l.inner.max(0.0).min(89.0).to_radians().cos(), l.outer.max(0.1).min(89.5).to_radians().cos());
        lamps.push([
            l.pos[0], l.pos[1], l.pos[2], l.radius.max(0.1),
            l.color[0] * l.intensity, l.color[1] * l.intensity, l.color[2] * l.intensity, l.falloff,
            l.dir[0], l.dir[1], l.dir[2], co,
            ci.max(co + 1e-3), if l.spot { l.casts.mark() } else { 0.0 }, if l.always_on { 1.0 } else { 0.0 }, l.gloss,
        ]);
    }
    let mut cells = Vec::with_capacity(lists.len());
    let mut index = Vec::new();
    for (c, l) in lists.iter_mut().enumerate() {
        if l.len() > LAMP_CELL_MAX {
            // the shader walks no more: the ones that light the cell most
            let (x, z) = (x0 + (c as u32 % nx) as f32 * cell_m, z0 + (c as u32 / nx) as f32 * cell_m);
            let w = |i: u32| {
                let l = &lights[i as usize];
                let (dx, dz) = (l.pos[0] - l.pos[0].clamp(x, x + cell_m), l.pos[2] - l.pos[2].clamp(z, z + cell_m));
                l.intensity * (1.0 - dx.hypot(dz) / l.radius)
            };
            l.sort_by(|a, b| w(*b).total_cmp(&w(*a)));
            l.truncate(LAMP_CELL_MAX);
        }
        // those that shine by day too come first: by day the shader walks no
        // others (all of them, each found dark, cost Imola's start 1 ms)
        l.sort_by_key(|i| !lights[*i as usize].always_on);
        let day = l.iter().filter(|i| lights[**i as usize].always_on).count() as u32;
        cells.push([index.len() as u32, l.len() as u32 | day << 16]);
        index.extend_from_slice(l);
    }
    if index.is_empty() {
        index.push(0);
    }
    Some(LampGrid { lamps, cells, index, rect: [x0, z0, 1.0 / cell_m, nx as f32], nz })
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Default)]
pub struct TrackMatUniform {
    pub base: [f32; 4],
    pub surf: [f32; 4],
    pub base_uv: [f32; 4],
    pub red: [f32; 4],
    pub green: [f32; 4],
    pub blue: [f32; 4],
    pub red_uv: [f32; 4],
    pub green_uv: [f32; 4],
    pub blue_uv: [f32; 4],
    pub layer_rough: [f32; 4],
    pub splat: [f32; 4],
    pub splat_const: [f32; 4],
    pub detail: [f32; 4],
    pub vao: [f32; 4],
    pub emissive: [f32; 4],
    pub flags: [f32; 4],
    /// x pigment tint on, y the pigment's share in the grass's subsurface
    /// colour, z specular scale, w flag bits
    pub extra: [f32; 4],
    /// vegetation wind (the game's MaterialVS, lifted): 0 weight channel,
    /// weight constant, phase channel, phase constant; 1 flutter channel,
    /// flutter constant, stiffness, intensity; 2 height intensity, frequency,
    /// height remap min, max (max <= min = no remap)
    pub wind: [[f32; 4]; 3],
    /// material AO map: x strength, y mode (0 none, 1 Uber family
    /// 1 + (map - 1) x strength, 2 Subsurface / Fence / Grass sat(map) x
    /// strength, 3 as 1 on the second UV set), zw unused
    pub ao: [f32; 4],
    /// x Detail_UseDetailMasks (the Detail tint fades by the layers' detail
    /// masks, not by the base weight), y the colour's alpha, zw wetness
    pub dmask: [f32; 4],
    /// LightWrap of the base and of the three splat layers
    pub wrap: [f32; 4],
    /// x 1 = the shader roughens by the bare surface's curvature, not by the
    /// bumps'; the sun's height on the light wrap (SunElevationParams_*):
    /// wrap x (y x curve + z), w which curve (1 = grass and foliage, 0 and
    /// -1 = surfaces; -1 = every lamp wraps it too, wraps_lamps)
    pub gi: [f32; 4],
    /// Subsurface light in the shade: x ShadowFactor, y HeightShadowFactor,
    /// zw AmbientOcclusionIntensity / Offset
    pub sss: [f32; 4],
    /// ShadowCameraFacing_*: x intensity (0 = off), y max, z power;
    /// w Pigment_BaseColorIntensity of the tree colours below
    pub scf: [f32; 4],
    /// MicroShadows of the base and of the three splat layers: how much of
    /// the AO's shadow the sun's light takes at a grazing angle
    pub micro: [f32; 4],
    /// The splat layers (lift 03ae7910): xyz their NormalScale, w 1 = by these
    /// (+ 2, 4, 8: that layer's map has its z rebuilt); xy the scale of the
    /// base roughness map's own UVs (Base_CustomPbrUV; 0 = the base's, below 0
    /// = on the second set)
    pub layer_ns: [f32; 4],
    pub rough_uv: [f32; 4],
    /// Pigment_ColorVar0..7: each tree or prop of a kind takes one
    pub vars: [[f32; 4]; 8],
    /// Metalness of the base and of the three splat layers (a layer that
    /// shares the base's map: -1)
    pub metal: [f32; 4],
    /// x 1 = the base has a metalness map, y its (Pbr) UV channel;
    /// props' Pigment: z Pigment_BaseColorIntensity (0 = off), w 1 = a mask
    /// map (in the opacity slot)
    pub maps: [f32; 4],
    /// The base's emission: x bits (1 map, 2 the base colour masked by its
    /// red, 4 the map x the colour, 8 vertex mask, 16 Detail adds it again,
    /// 32 through the finished colour instead), y Detail_EmissiveIntensity,
    /// z the vertex mask's strength, w its channel
    pub emit: [f32; 4],
    /// xy the emissive map's UV scale, z its channel; w what the base's
    /// roughness map is multiplied by
    pub emit_uv: [f32; 4],
    /// Flipbook (the Particle shader): x columns (0 = none), y rows,
    /// z frames a second, w 1 = blend from frame to frame
    pub flip: [f32; 4],
    /// Base, Red, Green, Blue (uv_place): cosine - 1 and sine of the layer's
    /// UV rotation, its UVpan
    pub place: [[f32; 4]; 4],
    /// the same four: 1 = the picture is there once across (UVcropU), 2 along
    pub crop: [f32; 4],
    /// the same four's normal maps where they have their own UV
    /// (CustomNormalUV): xy UVscaleNormal, z UVchannelNormal, w 1
    pub normal_uv: [[f32; 4]; 4],
    /// The splat map's own: xy Splatmap_UVscale, z UVcropU + 2 x UVcropV,
    /// w 1 = the crowd's, 2 = under the open sky, volumes or not; then uv_place's row
    pub splat_uv: [f32; 4],
    pub splat_place: [f32; 4],
    /// Base_Triplanar: xyz the base's scale in the world (0 = by its UVs);
    /// w which layers have an opacity map (1 red, 2 green, 4 blue)
    pub base_tri: [f32; 4],
    /// Red, Green, Blue: rgb the layer's light, colour x intensity; w 0 none,
    /// 1 as it is, 2 times its emissive map, 3 the layer's own colour (times
    /// the map's red). The opacity or emissive map is in the mask's slot.
    pub layer_glow: [[f32; 4]; 3],
    /// The rooms behind a window (the InteriorMapping shader, its picture in
    /// the opacity slot): xy UVScale, z Depth, w 1 = there is one
    pub room: [f32; 4],
    /// x BaseColorIntensity, y BaseColorStrength, z Strength (its light),
    /// w the UV channel, + 8 where it is tiled
    pub room_mix: [f32; 4],
    /// xyz Red_, Green_ and Blue_AmbientOcclusion, times their map (negative:
    /// the map is in the slot of the layer's mask) or its mean; w 0 = none, 1 =
    /// laid by weight, 2 = Splatmap_MultiplyAmbientOcclusion, below 0 = the
    /// same on a road, whose base has the older rule
    pub layer_ao: [f32; 4],
    /// The base over the finished layers: x Detail_NormalStrenght (0 = off),
    /// y Detail_AmbientOcclusionMultiplier (-1 = off), z 1 = not its colour
    pub detail2: [f32; 4],
    /// How strong the normal map of the base is, and which way the layers' go
    pub nscale: [f32; 4],
    /// x specularProbeDistance: how far off a thing in the cube round the car may
    /// be to be mirrored here, m (0 = the game's 800; a stand's glass front has
    /// 0.02 and mirrors the sky alone)
    pub cube: [f32; 4],
}

/// Where a layer's picture lies (Uber shaders, lift 039143a0): UVscale, then
/// UVpan, then cut to one picture (UVcropU / V), then turned (RotateUV).
fn uv_place(m: &MaterialEntry, layer: &str) -> ([f32; 4], f32) {
    let p = |n: &str| m.params.get(&format!("{layer}_{n}")).copied().unwrap_or(0.0);
    let pan = m.colors.get(&format!("{layer}_UVpan")).filter(|v| v.len() >= 2).map_or([0.0; 2], |v| [v[0], v[1]]);
    let a = if p("RotateUV") > 0.5 { p("UVRotationAngle").to_radians() } else { 0.0 };
    ([a.cos() - 1.0, a.sin(), pan[0], pan[1]], (p("UVcropU") > 0.5) as u32 as f32 + 2.0 * (p("UVcropV") > 0.5) as u32 as f32)
}

/// DynamicTrack's Wetness_* / Water_* for track.wgsl road_wet: 0 porosity,
/// the roughness of wet asphalt (Wetness_MinimumRoughness + WetRoughness), of
/// it under a puddle, of the water; 1 Wetness_WetnessStart, Full, RampShape,
/// Water_WetnessRange (where puddles begin); 2 Water_PuddlesFull,
/// PuddlesRampShape, PuddlesMultiplier, Reflectance.
fn road_wet_rows(p: &dyn Fn(&str, f32) -> f32) -> [[f32; 4]; 3] {
    let u = |n: &str| p(n, 0.0).clamp(0.0, 1.0);
    let range = u("Water_WetnessRange");
    // a ramp shape of 0 divides by zero; 0.5 is a straight line
    let shape = |n: &str| { let v = u(n); if v > 0.0 { v } else { 0.5 } };
    [
        [u("Wetness_Porosity"), (u("Wetness_MinimumRoughness") + p("Wetness_WetRoughness", 0.0)).clamp(0.0, 1.0),
         u("Wetness_PuddleRoughness"), u("Water_Roughness").max(0.045)],
        [u("Wetness_WetnessStart"), u("Wetness_WetnessFull"), shape("Wetness_RampShape"), range],
        [u("Water_PuddlesFull").max(range + 0.01), shape("Water_PuddlesRampShape"), p("Water_PuddlesMultiplier", 0.0).max(0.0),
         u("Water_Reflectance")],
    ]
}

/// Free-roam traffic lamp gains (front, rear, indicator) on the material's
/// lamp colours, EVOVIEW_TRAFFIC_LAMPS=f,r,i.
fn traffic_lamp_gains() -> [f32; 3] {
    let mut g = [4.0f32, 2.0, 3.0];
    if let Ok(v) = crate::envc::var("EVOVIEW_TRAFFIC_LAMPS") {
        for (k, x) in v.split(',').enumerate().take(3) {
            if let Ok(x) = x.trim().parse::<f32>() {
                g[k] = x.max(0.0);
            }
        }
    }
    g
}

/// How many of the scene's materials (from index 0) the track pipeline
/// shades - 0 when it is disabled (EVOVIEW_OLD_TRACK) or there is no track.
pub fn owned_material_count(car: &Car) -> usize {
    if crate::envc::var("EVOVIEW_OLD_TRACK").is_ok() {
        return 0;
    }
    car.track_env.as_ref().map_or(0, |e| e.n_materials)
}

/// Material key the way Materials::lookup sees it: basename, lowercase, no
/// extension.
fn mat_key(r: &str) -> String {
    r.rsplit(['\\', '/']).next().unwrap_or(r).trim_end_matches(".material").to_lowercase()
}

/// Ground cover that the game thins out with distance: grass tufts, low
/// plants. Judged from the mesh file name (the loader keeps only that).
pub fn grass_mesh_name(name: &str) -> bool {
    let n = name.to_lowercase();
    ["grass", "clover", "flower", "crowberry", "fern", "weed", "plant", "tundra", "heather"]
        .iter()
        .any(|k| n.contains(k))
        && !n.contains("terrain")
}

/// The texture slots a track material binds, by role.
#[cfg_attr(test, derive(Default))]
struct Slots {
    base: Option<usize>,
    base_n: Option<usize>,
    base_r: Option<usize>,
    splat: Option<usize>,
    red: Option<usize>,
    red_n: Option<usize>,
    green: Option<usize>,
    green_n: Option<usize>,
    blue: Option<usize>,
    blue_n: Option<usize>,
    detail: Option<usize>,
    opacity: Option<usize>,
    /// the base map is the loader's shared asphalt, not the material's own
    base_is_road_fallback: bool,
    /// the base's map says where a cutout has holes, and nothing of its colour
    base_alpha: bool,
    /// the base map is the legacy txDiffuse (DynamicTrack roads)
    base_is_tx: bool,
    /// a DynamicTrack road with the road shader's own maps (after material
    /// inheritance): base = Base_BaseMap (packed n n a r), detail =
    /// Detail_Map (a r a o), red = Variation_Map, red_n = Detail_NormalMap
    dt: bool,
    /// the Variation_Map has a g channel (r colour, g roughness); a
    /// one-channel BC4 reads g = 0
    red_rg: bool,
}

fn v2(m: &MaterialEntry, name: &str, d: [f32; 2]) -> [f32; 2] {
    if let Some(v) = m.colors.get(name) {
        if v.len() >= 2 {
            return [v[0], v[1]];
        }
    }
    if let Some(v) = m.params.get(name) {
        return [*v, *v];
    }
    d
}

/// Whether single-sided track materials drop the face the game culls
/// (EVOVIEW_TRACK_CULL=0: everything two-sided, as before).
fn track_cull() -> bool {
    crate::envc::var("EVOVIEW_TRACK_CULL").map_or(true, |v| v != "0")
}

/// The game's InteriorMapping shader (03894990: the Uber ones' layers, and a
/// room behind the base's) under the name that says so (load.rs).
pub const ROOMS: &str = "uberinteriormapping";

/// Track shader templates evoview models (others: a generic surface; strict TR25).
pub const KNOWN_SHADERS: &[&str] = &["uberbiplanarmaterial", "ubermaterial", "uberinteriormaterial", "dynamictrackmultilayer",
    "dynamictrack", "defaultmaterial", "fence", "subsurface", "grass", ROOMS, "semaphore", "particle",
    "trafficvehiclematerial"];

/// Drawn as the game's Particle shader. ⚠ Not its cutouts (a daffodil),
/// whose depth pass reads the plain map.
fn is_flipbook(m: &MaterialEntry) -> bool {
    m.shader.as_deref().map_or(false, |s| s.eq_ignore_ascii_case("particle"))
        && m.params.get("blendMode").map_or(true, |v| *v < 1.5)
}

/// The Uber shaders and the roads built from them (StaticRoad: the free
/// roam map's and 78 more materials), which share layers, UV rules, Lambert
/// sunlight and decals. `s` in lower case.
fn uber_family(s: &str) -> bool {
    s.starts_with("uber") && !s.contains("vehicle") || s == "staticroad"
}

/// The shaders of plants and cloth: one layer, no splat map.
fn plant_shader(s: &str) -> bool {
    ["subsurface", "grass", "crossimpostor", "impostor"].iter().any(|k| s.eq_ignore_ascii_case(k))
}

/// Their materials, and those of road signs (Retroreflective), as the shaders
/// read them (038e1700, 03bbdf70, 039255c0, 038d1ca0): by the names without a
/// layer, a map where its Has flag says so. ⚠ The Base_* and Red_* names
/// beside them are left over from a layered shader the material had before: by
/// those first, two of Bathurst's trees mirrored the sky 17 and 5 times too
/// much, garden flowers were all one flower, forty road signs showed another
/// sign and the flags of the crowd were black against the sun. ⚠ Three signs
/// now show another one than their folder is named for (type_1/274_80 and
/// 274_1, type_5/102): not looked at in the game.
pub fn single_layer(e: &mut MaterialEntry) {
    if !e.shader.as_deref().map_or(false, |s| plant_shader(s) || s.eq_ignore_ascii_case("retroreflective")) || e.params.contains_key("ac1") {
        return;
    }
    let own = |k: &str| k == "Modulation_BaseColor"
        || !["Base_", "Red_", "Green_", "Blue_", "Detail_", "Splatmap_", "Modulation_Base"].iter().any(|p| k.starts_with(p));
    let has = |n: &str| e.params.get(n).map_or(false, |v| *v > 0.5);
    let keep: Vec<(&str, usize)> = [("HasBaseColorMap", "txDiffuse", "Base_BaseColorMap"), ("HasNormalMap", "NormalMap", "Base_NormalMap"),
        ("HasRoughnessMap", "RoughnessMap", "Base_RoughnessMap"), ("HasOpacityMap", "OpacityMap", ""), ("HasMetalnessMap", "MetalnessMap", ""),
        ("HasAmbientOcclusionMap", "AmbientOcclusionMap", ""), ("HasSubsurfaceColorMap", "SubsurfaceColorMap", ""), ("Pigment_MaskMap", "PigmentMaskMap", "")]
        // (the last: a map found by the file's name, load.rs `adopt`)
        .iter().filter(|(f, ..)| has(f)).filter_map(|(_, s, old)| e.slot(&[*s, *old]).map(|i| (*s, i))).collect();
    e.slots = keep.into_iter().map(|(s, i)| (s.to_string(), i)).collect();
    e.params.retain(|k, _| own(k));
    e.colors.retain(|k, _| own(k));
}

/// Whether `opacity` is a map the material names and does not use: of what
/// blends, the base's opacity map counts under its flag alone (03d755c0). The
/// tower windows at Brands Hatch had theirs twice, the layer's and this.
fn unused_opacity(m: &MaterialEntry, opacity: Option<usize>) -> bool {
    opacity.is_some() && opacity == m.slot(&["Base_OpacityMap"])
        && uber_family(&m.shader.as_deref().unwrap_or("").to_lowercase())
        && m.params.get("__blend").is_some_and(|b| matches!(*b as i32, 2 | 3))
        && m.params.get("Base_HasOpacityMap") == Some(&0.0)
}

/// A splat layer that is its constant colour: enabled, no colour map asked
/// for, not told to leave the colour alone (`<Layer>Ignore_BaseColor`).
/// GlobalIllumination_SpecularOcclusion in four bits: tenths up to 1, then
/// powers of 1.5 (track.wgsl spec_occ). ⚠ It goes past 1 (24 materials: 1.5,
/// the grass of Brands Hatch 7.66) and only what it makes is clamped, lift
/// 03e2db20: cut at 1 that grass had a blue film of sky in the mirrors.
fn spec_occ_code(k: f32) -> f32 {
    if k <= 1.0 { (k.max(0.0) * 10.0).round() } else { (10.0 + k.ln() / 1.5f32.ln()).round().min(15.0) }
}

fn const_layer(m: &MaterialEntry, name: &str) -> bool {
    let p = |n: &str| m.params.get(&format!("{name}{n}")).copied().unwrap_or(0.0);
    let s = m.shader.as_deref().unwrap_or("").to_lowercase();
    (uber_family(&s) || s == "dynamictrackmultilayer" || s == "fence")
        && m.params.get("ac1").map_or(true, |v| *v < 0.5)
        && p("_Enable") > 0.5 && p("_HasBaseColorMap") < 0.5 && p("Ignore_BaseColor") < 0.5
        && m.colors.contains_key(&format!("{name}_Basecolor"))
}

impl TrackMatUniform {
    fn from_entry(m: &MaterialEntry, s: &Slots, grass: bool) -> (Self, Blend) {
        let shader = m.shader.as_deref().unwrap_or("").to_lowercase();
        let file = m.file.to_lowercase();
        let p = |n: &str, d: f32| m.param(&[n], d);
        let mut u = TrackMatUniform::default();
        u.cube[0] = p("specularProbeDistance", 0.0).max(0.0);
        let kind = if shader.contains("multilayer") {
            2.0
        } else if shader.contains("dynamictrack") {
            1.0
        } else if shader == "fence" || shader == "subsurface" || file.contains("leaf")
            || file.contains("leaves") || file.contains("tree") || file.contains("bush")
            || file.contains("shrub") || file.contains("billboard") || grass
        {
            3.0
        } else if shader.contains("glass") {
            4.0
        } else {
            0.0
        };
        let w = |id: &'static str, d: String| crate::strict::note(id, &m.file, d);
        if !shader.is_empty() && !KNOWN_SHADERS.contains(&shader.as_str()) && !shader.contains("glass") {
            w("TR25", m.shader.clone().unwrap_or_default());
        }
        if kind == 2.0 {
            w("TR26", "road shaded as a generic surface".into());
        }
        if kind == 3.0 && shader != "fence" && shader != "subsurface" && !grass {
            w("TR44", "foliage by file name".into());
        }
        let blend_mode = p("blendMode", 0.0) as i32;
        // blendMode 3 (DefaultTranslucent, lift 034d3730): tinted
        // transmission - the background x (T + (1 - a)(1 - T)), T the glass
        // colour, plus the lit surface x a. A plain alpha blend at a is that
        // within a x (1 - T) of the background (4% on the stock trucks'
        // windows, a = 0.04). It was a cutout at 0.5, which deleted it.
        if blend_mode == 3 {
            w("TR45", "blendMode 3 (tinted transmission) drawn as an alpha blend".into());
        }
        // The material's own pipeline (load.rs) decides. ⚠ It was the shader's
        // variable and the material's name: Brands Hatch's plank fence, a
        // blended material whose shader knows no such mode and leaves its
        // alpha at 1, was cut down to its wires.
        let own = m.params.get("__blend").copied();
        let blend = if let Some(b) = own {
            match b as i32 {
                0 => Blend::Opaque,
                1 | 4 => Blend::Cutout,
                _ if matches!(blend_mode, 1 | 3) => Blend::Alpha,
                _ => Blend::Opaque,
            }
        } else if kind == 4.0 || blend_mode == 1 || blend_mode == 3 {
            Blend::Alpha
        } else if kind == 3.0 || blend_mode >= 2 || s.opacity.is_some() {
            Blend::Cutout
        } else {
            Blend::Opaque
        };
        // A bound albedo carries the colour; Base_Basecolor then is a tint
        // (often 1). Without one it IS the colour.
        // (⚠ the layered shaders read the Base_ names alone: under the plain
        // Modulation_BaseColor beside them the soil along Brands Hatch's road
        // was multiplied by a black nobody uses)
        let layered = (uber_family(&shader) || shader == "fence") && m.slot(&["Base_BaseColorMap"]).is_some();
        let base_mod = p("Modulation_BaseBaseColor", 0.0) > 0.5
            || p("Base_ModulateBaseColor", 0.0) > 0.5
            || !layered && p("Modulation_BaseColor", 0.0) > 0.5;
        if s.base.is_none() && !m.has(&["Base_Basecolor", "Basecolor", "ksBaseColor"]) {
            w("TR12", "no albedo, no base colour".into());
        }
        let tint = if s.base.is_some() && !s.base_alpha {
            if base_mod {
                m.color(&["Base_Basecolor", "Basecolor"], [1.0, 1.0, 1.0, 1.0])
            } else {
                [1.0, 1.0, 1.0, 1.0]
            }
        } else {
            m.color(&["Base_Basecolor", "Basecolor", "ksBaseColor"], [0.6, 0.6, 0.6, 1.0])
        };
        // ⚠ Foliage's Base_Basecolor is a near-black subsurface tint. (The
        // Fence shader, 03bdf000, is the Uber ones' layers: a colour, where
        // the material says so - Spa's nets are green by it)
        // ⚠ Only the Grass shader: props (crowd, seats, trucks) also carry
        // Pigment_Enable, but there it means a per-object colour mask.
        let pigment = p("Pigment_Enable", 0.0) > 0.5 && shader == "grass";
        // the game's tree shaders (AC1's trees come under a shader of ours)
        let foliage = matches!(shader.as_str(), "subsurface" | "crossimpostor" | "impostor") && p("ac1", 0.0) < 0.5;
        let tint = if pigment {
            // Grass cards are grey; Basecolor (~2) x the pigment map gives the
            // ground's own colour.
            // (⚠ a colour, not a number: read as one it was missing, so 1,
            // and every tuft was half as bright as the ground around it)
            m.color(&["Basecolor"], [1.0; 4])
        } else if foliage && s.base.is_some() {
            // (Fence and foliage of other shaders: see above)
            if p("Modulation_BaseColor", 0.0) > 0.5 { m.color(&["Basecolor"], [1.0; 4]) } else { [1.0; 4] }
        } else if kind == 3.0 && shader != "fence" && s.base.is_some() && p("ac1", 0.0) < 0.5 {
            [1.0, 1.0, 1.0, 1.0]
        } else {
            // (AC1's trees and tufts keep theirs, how strongly AC1 lights
            // them: without it Spa's grass was 3.5 times too bright)
            tint
        };
        // DynamicTrack with only editor placeholders gets the shared asphalt
        // base map from the loader; the game's asphalt_dynamic material tints
        // that map by 0.25, not by the track's 0.58 grey.
        let tint = if kind == 1.0 && s.base_is_road_fallback { [0.25, 0.25, 0.25, 1.0] } else { tint };
        if kind == 1.0 && (s.base_is_road_fallback || s.base_is_tx) {
            w("TR41", "road drawn from one asphalt map".into());
        }
        // DynamicTrack: the runtime road shader builds the asphalt from
        // several packed maps we do not decode; the material's legacy
        // txDiffuse (a plain asphalt photo at UVscale) tinted by its
        // Base_Basecolor is the closest single map.
        let road_tx = kind == 1.0 && s.base_is_tx;
        let tint = if road_tx {
            let c = m.color(&["Base_Basecolor"], [0.5, 0.5, 0.5, 1.0]);
            [(c[0] * 1.6).min(1.0), (c[1] * 1.6).min(1.0), (c[2] * 1.6).min(1.0), 1.0]
        } else {
            tint
        };
        // (an AC1 material lit well past its neighbours: its tone curve
        // brings it back under 1. The game's as authored, the shader clamps
        // the finished colour. ⚠ Cut at 2, the grooves across Spa's grid,
        // 16 x a nearly black picture, were black)
        let top = if p("ac1", 0.0) > 0.5 { 8.0 } else { 64.0 };
        u.base = [tint[0].min(top), tint[1].min(top), tint[2].min(top), kind];
        // the colour's alpha (lift 034e5ce0: the base alpha is Base_Basecolor.w
        // x map.a under Modulation_BaseBaseColor, .w alone without a map):
        // dropped, every untextured glass (Imola's glass.material, the trucks'
        // windows) was drawn fully opaque. Blended materials only - a
        // cutout's coverage stays its map's.
        u.dmask[1] = if matches!(blend, Blend::Alpha) && !pigment && !road_tx { tint[3].max(0.0) } else { 1.0 };
        // Rain (track.wgsl shade): dmask.z < 0 is the road's own water,
        // anything else the game's generic wetness: z Wetness_Porosity, w
        // Wetness_MinimumRoughness and Wetness_UpwardsImportance in 1/255ths,
        // + 65536 for Wetness_HasPuddles. All default to 0 (material
        // constants of the Imola capture); Hydrophobic stays dry (z = 9).
        // AC1 materials carry none of it: the road's, but for soft ground.
        let ac1 = p("ac1", 0.0) > 0.5;
        let soft = ["grass", "gras", "erba", "terrain", "sand", "gravel", "dirt"].iter().any(|k| file.contains(k));
        if s.dt && p("Wetness_WetnessFull", 0.0) > p("Wetness_WetnessStart", 0.0) {
            // the road shader's own wetness and water layer (track.wgsl
            // road_wet); a road never sways, so the wind's rows carry it
            u.dmask[2] = -2.0;
        } else if (shader.starts_with("dynamictrack") && kind != 2.0) || road_tx || (ac1 && !soft) {
            u.dmask[2] = -1.0;
        } else if p("Wetness_Hydrophobic", 0.0) > 0.5 {
            u.dmask[2] = 9.0;
        } else {
            let (por, rough) = if ac1 { (0.6, 0.25) } else { (0.0, 0.0) };
            u.dmask[2] = p("Wetness_Porosity", por).clamp(0.0, 1.0);
            let b = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round();
            u.dmask[3] = b(p("Wetness_MinimumRoughness", rough)) + 256.0 * b(p("Wetness_UpwardsImportance", 0.0))
                + if p("Wetness_HasPuddles", 0.0) > 0.5 { 65536.0 } else { 0.0 };
            if kind == 2.0 {
                // (a layered road's puddles, track.wgsl lit; it never sways)
                u.wind = [[0.0, 0.0, 0.0, p("Water_Roughness", 0.0).clamp(0.045, 1.0)],
                          [p("Water_AmbientOcclusion", 0.0).clamp(0.0, 1.0), 0.0, 0.0, 0.0],
                          [p("Water_WetnessRange", 0.0).clamp(0.0, 0.99), p("Water_PuddlesMultiplier", 0.0).max(0.0),
                           p("Water_Reflectance", 0.0).clamp(0.0, 1.0), 0.0]];
            }
        }
        // bits 17..20 of w: GlobalIllumination_SpecularOcclusion (spec_occ_code)
        u.dmask[3] += 131072.0 * spec_occ_code(p("GlobalIllumination_SpecularOcclusion", 0.0));
        // the local reflection probes light the interiors' shaders alone (43
        // of the game's 305 read them: UberInterior, TerrainNew, a car's)
        if matches!(shader.as_str(), "uberinteriormaterial" | "terrainnew") {
            u.dmask[3] += 2097152.0;
        }
        // an occluded spot is lit by its own colour (Jimenez' multi-bounce) in
        // the game's cars, glass and plain materials, not in these
        if !ac1 && (uber_family(&shader) && !shader.contains("vehicle") && !shader.ends_with("ccmaterial")
            || ["dynamictrack", "staticroad", "subsurface", "grass", "fence", "terrain", "interiormapping", "crossimpostor"].iter().any(|k| shader.starts_with(k))) {
            u.dmask[3] += 4194304.0;
        }
        if !m.has(&["Base_Roughness", "Roughness"]) {
            w("TR14", "no roughness (0.8)".into());
        }
        // ⚠ Legacy-slot materials (the real albedo is txDiffuse; the Base_*
        // maps are editor placeholders the loader drops) take the
        // unprefixed constants. Spa's background_trees has Base_Roughness 0
        // beside Roughness 1: read as 0 its tree-line walls were mirrors of
        // the sky - the blue-grey "curtains" across the hills.
        let legacy = m.slot(&["Base_BaseColorMap"]).is_none() && m.slot(&["txDiffuse"]).is_some();
        let (refl, rough) = if legacy {
            (p("Reflectance", p("Base_Reflectance", 0.5)), p("Roughness", p("Base_Roughness", 0.8)))
        } else {
            (p("Base_Reflectance", p("Reflectance", 0.5)), p("Base_Roughness", p("Roughness", 0.8)))
        };
        let (refl, rough) = (refl.clamp(0.0, 1.0), rough.clamp(0.05, 1.0));
        // the engine's cutout from the material's top-level a2c fields
        // (SPEC_small §1): 50 % coverage at cutoff + 0.5 / scale
        // ⚠ A scale without a cutoff is a cutoff of 0 (the files leave a
        // zero out): the coverage is the alpha itself. Taken as "no fields"
        // it read alpha 0.3 as nearly nothing and 0.7 as all: leaves and
        // blades of grass stood solid where the game's are a loose dither.
        // (f110..f112, where a material has them: its values for the plain
        // test. ⚠ That a tree with blendMode 1 is cut by them is not read in
        // the exe: its outlines at Bathurst, Laguna, Brands Hatch and Imola
        // are the game's this way, not as a dither)
        let at = p("__at_scale", 0.0) > 0.0 && blend == Blend::Cutout;
        let (a2s, a2c) = if at { (p("__at_scale", 0.0), p("__at_cutoff", 0.0).max(0.0)) } else { (p("__a2c_scale", 0.0), p("__a2c_cutoff", 0.0).max(0.0)) };
        let ac1_cut = p("ac1", 0.0) > 0.5;
        // ⚠ Two kinds of cutout, by the file's blendMode (f2). 1,
        // AlphaToCoverage: the dither below (trees, nets). 4, AlphaTest: a
        // prepass of its own (03633c50, 036370a0) that keeps a pixel where
        // the coverage is a half or more, no dither. That is the grass; as
        // a dither it was a see-through smear.
        let test = !ac1_cut && (at || p("__blend", 0.0) == 4.0);
        // EVOVIEW_CUTOUT_DITHER=0: the old hard threshold, at its old place
        let dith = blend == Blend::Cutout && crate::envc::f32_or("EVOVIEW_CUTOUT_DITHER", 1.0) > 0.5;
        let cutoff = if blend != Blend::Cutout { 0.0 }
            else if !dith && a2s > 0.0 && m.has(&["__a2c_cutoff"]) { (a2c + 0.5 / a2s).clamp(0.05, 0.95) }
            else if dith && a2s > 0.0 { (a2c + 0.5 / a2s).clamp(0.05, if ac1_cut { 0.95 } else { 2.0 }) }
            else { p("a2cCutoff", 0.5).clamp(0.05, 0.95) };
        // The game does not threshold: its cutout prepass (0x03350b70) keeps a
        // pixel where sat(scale x (alpha - cutoff)) beats a temporally shifted
        // 4x4 Bayer, and TAA turns that into partial coverage. The shader
        // rebuilds it as sat(scale x (alpha - surf.w) + 0.5) around the 50 %
        // point above. Materials without the fields get the cars' 2.0, made
        // steep enough that alpha 0 stays at no coverage and 1 at full (a
        // leaf card thresholded at 0.05 would otherwise dither its whole
        // empty rectangle at 40 %).
        let a2_scale = if !dith { 0.0 } else if test { -1.0 } else if a2s > 0.0 && !ac1_cut { a2s } else {
            (if a2s > 0.0 { a2s } else { 2.0 }).max(0.5 / cutoff.max(0.01)).max(0.5 / (1.0 - cutoff).max(0.01))
        };
        // (signed, as the shaders take it: Spa's ivy has -1, bumps the other
        // way round)
        // (shrubs have -15)
        let top = if !ac1 && plant_shader(&shader) { 16.0 } else { 3.0 };
        let nscale = p("Base_NormalScale", p("NormalScale", 1.0)).clamp(-top, top);
        u.surf = [rough, refl, nscale.abs().max(0.01).copysign(nscale), cutoff];
        // (the layered shaders: every map by its own, lift 03935340, and
        // below 0 it is turned over: the ivy of Spa was lit from below. A
        // scale that is declared and left empty is 0. ⚠ The base's went over
        // the finished surface, layers and all, or was NormalScale's where it
        // is empty: the cladding of Brands Hatch's tower had cracks. The
        // layers' own are layer_ns; the sign is for the shaders without it)
        u.nscale = [1.0; 4];
        if p("ac1", 0.0) < 0.5 && (uber_family(&shader) || shader == "fence") {
            u.surf[2] = 1.0;
            for (i, l) in ["Base", "Red", "Green", "Blue"].iter().enumerate() {
                let has = p(&format!("{l}_HasNormalMap"), 0.0) > 0.5;
                let k = p(&format!("{l}_NormalScale"), if has { 0.0 } else if i == 0 { p("NormalScale", 1.0) } else { 1.0 });
                u.nscale[i] = if i == 0 || k == 0.0 { k } else { k.signum() };
            }
        }
        // ao.z opacity scale (0 = the old hard threshold, below: the game's
        // alpha test), ao.w the alpha read's own
        // mip bias (top-level f11)
        u.ao[2] = a2_scale;
        u.ao[3] = if dith { p(if at { "__at_mip" } else { "__a2c_mip" }, 0.0).clamp(-4.0, 4.0) } else { 0.0 };
        let buv = if road_tx {
            v2(m, "UVscale", [1.0, 1.0])
        } else {
            v2(m, "Base_UVscale", v2(m, "UVscale", [1.0, 1.0]))
        };
        u.base_uv = [buv[0], buv[1], p("Base_UVchannel", 0.0), match s.base { Some(_) if s.base_alpha => 2.0, Some(_) => 1.0, None => 0.0 }];

        // ⚠ Modulation_<Layer>BaseColor is NOT "layer over base". Per the
        // spec (SPEC_evo_shading 2.1) it chooses whether the map MULTIPLIES the
        // layer's constant colour (1) or REPLACES it (0). Reading it as a
        // multiply onto the base map made every grass hill 4x too dark.
        // TrafficVehicleMaterial (free-roam traffic): UberVehicleMaterial's
        // layers (SPEC_uber 5) - a layer with no map is its constant colour,
        // and it touches only what its override flags name
        let vehicle = shader == "trafficvehiclematerial";
        let layer = |name: &str, tex: Option<usize>| -> ([f32; 4], [f32; 4], f32) {
            let ovr = |what: &str| p(&format!("{name}OverrideReplace_{what}"), 0.0) > 0.5
                || p(&format!("{name}OverrideMultiply_{what}"), 0.0) > 0.5;
            // (509 stock layers have a colour and no map. Dropped, their
            // weight went to the Base layer: white lines were a third too
            // dark)
            let plain = tex.is_none() && const_layer(m, name);
            let on = p(&format!("{name}_Enable"), 0.0) > 0.5 && (tex.is_some() || plain || vehicle && ovr("BaseColor"));
            let modulate = p(&format!("Modulation_{name}BaseColor"), 0.0) > 0.5 || plain || vehicle && tex.is_none();
            let c = if modulate {
                m.color(&[&format!("{name}_Basecolor")], [1.0, 1.0, 1.0, 1.0])
            } else {
                [1.0, 1.0, 1.0, 1.0]
            };
            let uv = v2(m, &format!("{name}_UVscale"), [1.0, 1.0]);
            // (<Layer>_WorldAlign is the editor's older name of it: the
            // game's shaders have no such member)
            let trip = p(&format!("{name}_Triplanar"), 0.0) > 0.5;
            if on && !m.has(&[&format!("{name}_Roughness")]) {
                crate::strict::note("TR15", &m.file, format!("{name}_Roughness absent (0.9)"));
            }
            let ts = if trip {
                v2(m, &format!("{name}_TriplanarScale"), [0.1, 0.1])[0].abs().max(0.002)
            } else {
                0.0
            };
            let ch = p(&format!("{name}_UVchannel"), 0.0);
            (
                // (as authored, up to 28: the shader clamps the finished
                // colour. ⚠ Cut at 2.5, Imola's garage floors were black)
                // (w: 0 off, else 1 + the colour's own alpha, past 1 as well:
                // only the finished alpha is clamped, lift 03bfffa0. ⚠ Cut at 1
                // the cloth round the video screens, 1.78 times a weave, was a
                // film, and 37 materials' fences and nets were too thin)
                [c[0], c[1], c[2], if on { 1.0 + c[3].max(0.0) } else { 0.0 }],
                if trip && !ac1 {
                    // (track.wgsl world_sample; the game adds the 0.01)
                    let s = m.colors.get(&format!("{name}_TriplanarScale"));
                    let s = |i: usize| s.and_then(|s| s.get(i)).copied().unwrap_or(0.0) + 0.01;
                    let sides = shader == "ubermaterial" || shader == "uberinteriormaterial";
                    [s(0), s(2), if sides { 200.0 } else { 100.0 }, s(1)]
                } else {
                    [uv[0], uv[1], ts, ch]
                },
                // (vehicle: -1 = the layer leaves the roughness)
                if vehicle && !ovr("Roughness") { -1.0 } else { p(&format!("{name}_Roughness"), 0.9).clamp(0.05, 1.0) },
            )
        };
        if !ac1 && !vehicle && (uber_family(&shader) || shader == "fence" || shader == "dynamictrackmultilayer") {
            for (i, l) in ["Base", "Red", "Green", "Blue"].iter().enumerate() {
                (u.place[i], u.crop[i]) = uv_place(m, l);
                if p(&format!("{l}_CustomNormalUV"), 0.0) > 0.5 {
                    let s = v2(m, &format!("{l}_UVscaleNormal"), [1.0, 1.0]);
                    u.normal_uv[i] = [s[0], s[1], p(&format!("{l}_UVchannelNormal"), 0.0), 1.0];
                }
            }
        }
        // (⚠ the splat map's were not read: 18 fences had their cables in the
        // wrong places, 26 verges and kerbs their edge)
        u.splat_uv = [1.0, 1.0, 0.0, if p("__open_sky", 0.0) > 0.5 { 2.0 } else { p("__crowd", 0.0) }];
        if !ac1 && !vehicle && (uber_family(&shader) || shader == "fence" || shader == "dynamictrackmultilayer") {
            let sc = v2(m, "Splatmap_UVscale", [0.0; 2]);
            (u.splat_place, u.splat_uv[2]) = uv_place(m, "Splatmap");
            if sc != [0.0; 2] {
                (u.splat_uv[0], u.splat_uv[1]) = (sc[0], sc[1]);
            }
        }
        let (r, ruv, rr) = layer("Red", s.red);
        let (g, guv, gr) = layer("Green", s.green);
        let (b, bv, br) = layer("Blue", s.blue);
        u.red = r;
        u.green = g;
        u.blue = b;
        u.red_uv = ruv;
        u.green_uv = guv;
        u.blue_uv = bv;
        u.layer_rough = [rr, gr, br, 0.0];
        let any_layer = r[3] + g[3] + b[3] > 0.5;
        let use_const = p("Splatmap_UseConstant", 0.0) > 0.5;
        let use_vertex = p("Splatmap_UseVertexInsteadOfTexture", 0.0) > 0.5;
        let mode = if !any_layer {
            0.0
        } else if use_const {
            3.0
        } else if use_vertex {
            2.0
        } else if s.splat.is_some() {
            1.0
        } else {
            // no source of weights: Red alone, the way Splatmap_Constant=1 reads
            w("TR20", "no splat weights; Red alone".into());
            3.0
        };
        let sc = m.color(&["Splatmap_Constant"], [1.0, 0.0, 0.0, 0.0]);
        let sc = if m.colors.contains_key("Splatmap_Constant") {
            [sc[0], sc[1], sc[2]]
        } else if let Some(v) = m.params.get("Splatmap_Constant") {
            [*v, 0.0, 0.0]
        } else if use_const && !ac1 {
            // (the file gives a constant of zeros: no layer, the base alone.
            // ⚠ Read as Red alone, an empty layer lay on ten stock
            // materials: the flags of the Red Bull Ring were black)
            [0.0; 3]
        } else {
            [1.0, 0.0, 0.0]
        };
        let mut nmask = 0u32;
        if s.red_n.is_some() { nmask |= 1; }
        if s.green_n.is_some() { nmask |= 2; }
        if s.blue_n.is_some() { nmask |= 4; }
        // (these four read no height map at all, whatever their materials say)
        let flat = matches!(shader.as_str(), "ubermaterial" | "uberbiplanarmaterial" | "uberbiplanarccmaterial" | "staticroad");
        let contrast = if p("Splatmap_UseHeightBlend", 0.0) > 0.5 && !flat { 1.6 } else { 1.0 };
        if contrast > 1.0 {
            w("TR19", "height blend approximated".into());
        }
        u.splat = [mode, p("Splatmap_UVchannel", 0.0), nmask as f32, contrast];
        let vscale = m.color(&["Splatmap_VertexColorScale"], [1.0, 1.0, 1.0, 1.0])[0].max(0.01);
        u.splat_const = [sc[0], sc[1], sc[2], vscale];
        // Detail = the base map re-tinting the splat result (see track.wgsl)
        let det_on = p("Detail_Enable", 0.0) > 0.5 && (kind != 3.0 || shader == "fence");
        // detailMultiplier reads as tiles per metre on the tracks surveyed
        // (0.125 = an 8 m tile); keep it in a sane band.
        // z: how far the finished roughness goes back to the base's own
        // (Detail_Roughness; a strength of 0 counts as 1), w the same of its
        // metal (lifts 034e5ce0, 0392e150)
        let with = |on: &str, s: &str, zero: f32| if det_on && !ac1 && p(on, 0.0) > 0.5 {
            let v = p(s, 0.0);
            if v != 0.0 { v } else { zero }
        } else { 0.0 };
        u.detail = [if det_on { 1.0 } else { 0.0 }, p("Detail_BaseColorMultiplier", 1.0),
                    with("Detail_Roughness", "Detail_RoughnessStrenght", 1.0),
                    with("Detail_Metalness", "Detail_MetalnessStrenght", 0.0)];
        let game = det_on && !ac1;
        u.detail2 = [with("Detail_Normal", "Detail_NormalStrenght", 0.0),
                     if game && p("Detail_AmbientOcclusion", 0.0) > 0.5 { p("Detail_AmbientOcclusionMultiplier", 1.0).max(0.0) } else { -1.0 },
                     if game && p("Detail_BaseColor", 1.0) < 0.5 { 1.0 } else { 0.0 }, 0.0];
        let vao_on = p("Vertex_UseVertexAmbientOcclusion", 0.0) > 0.5;
        u.vao = [
            if vao_on { 1.0 } else { 0.0 },
            p("Vertex_AmbientOcclusionIntensity", 255.0),
            p("Vertex_AmbientOcclusionOffset", 0.0),
            p("Vertex_AmbientOcclusionChannel", 3.0),
        ];
        let own_glow = p("ac1", 0.0) < 0.5 && (shader.starts_with("uber") && !shader.contains("vehicle")
            || shader.starts_with("default") || shader == "retroreflective" || shader == "semaphore");
        let ec = m.color(&["Base_EmissiveColor", "EmissiveColor"], [0.0, 0.0, 0.0, 0.0]);
        let ei = p("Base_EmissiveIntensity", p("EmissiveIntensity", 0.0));
        if file.contains("emissive") && ei <= 0.0 {
            w("TR22", "glows by file name".into());
        }
        let e = if file.contains("emissive") || ei > 0.0 {
            let k = (ei.max(1.0)).min(40.0) * 0.08;
            [ec[0] * k, ec[1] * k, ec[2] * k]
        } else {
            [0.0; 3]
        };
        u.emissive = [e[0], e[1], e[2], 0.0];
        // The Base layer's emission shows where the Base layer does (lift
        // 0392e150: x its weight): w -1. Imola's garages paint their light
        // panels that way. ⚠ Their floors and ceilings glowed as well, at a
        // strength by eye; without a map it is the authored one up to 1.
        // ⚠ Layers' own emission and Detail_EmissiveUseAsMask: not read.
        if ei > 0.0 && u.splat[0] > 0.5 && !ac1 {
            if p("Base_HasEmissiveMap", p("HasEmissiveMap", 0.0)) < 0.5 && ei <= 1.0 {
                u.emissive = [ec[0] * ei, ec[1] * ei, ec[2] * ei, 0.0];
            }
            u.emissive[3] = -1.0;
        }
        // (blended ones: a pane is a box, and its far side showed through)
        let culls = track_cull() && (blend == Blend::Opaque || own.is_some() && blend == Blend::Alpha
            || !ac1 && blend == Blend::Cutout && (matches!(shader.as_str(), "grass" | "subsurface" | "crossimpostor" | "impostor")
                // ⚠ railings, nets and grids too: from both sides each bar of
                // the Red Bull Ring's stands was there twice, a little apart,
                // and hid the seats behind
                || own.is_some() && (uber_family(&shader) || shader == "fence")));
        // (ac1) the texture itself glows: w 1 at night, 2 by day as well;
        // + 2: where the roughness map's alpha says
        // The game's sum (lift 0392e150, SPEC_uber 4): colour or map x
        // intensity in the scene's own light, day and night alike. Most are
        // 0.01 to 0.05: nothing by day, a lit window under the night's
        // exposure. ⚠ It was 0.08 for all of them, without the maps, dimmed
        // at night. ⚠ Layers' own emission is not read.
        if own_glow {
            let on = |a: &str, b: &str| p(a, p(b, 0.0)) > 0.5;
            let ei = p("Base_EmissiveIntensity", p("EmissiveIntensity", p("Emissive_Intensity", 0.0))).max(0.0);
            let vm = p("Vertex_UseVertexEmissiveMask", 0.0) > 0.5;
            let det = p("Detail_Enable", 0.0) > 0.5 && p("Detail_Emissive", 0.0) > 0.5;
            let bits = (on("Base_HasEmissiveMap", "HasEmissiveMap") as u32)
                | (on("Base_EmissiveIsBaseColorAndEmissiveMapMasks", "Emissive_UseBaseColorAsEmissive") as u32) << 1
                | (on("Modulation_BaseEmissive", "Modulation_Emissive") as u32) << 2
                | (vm as u32) << 3
                | (det as u32) << 4
                | ((det && p("Detail_EmissiveUseAsMask", 0.0) > 0.5) as u32) << 5;
            let di = p("Detail_EmissiveIntensity", 0.0);
            u.emit = [bits as f32, if di > 0.0 { di } else { 1.0 }, p("Vertex_EmissiveMaskIntensity", 0.0), p("Vertex_EmissiveMaskChannel", 3.0)];
            u.emit_uv = if p("Base_CustomEmissiveUV", 0.0) > 0.5 {
                let s = v2(m, "Base_UVscaleEmissive", [1.0, 1.0]);
                [s[0], s[1], p("Base_UVchannelEmissive", 0.0), 0.0]
            } else {
                [u.base_uv[0], u.base_uv[1], u.base_uv[2], 0.0]
            };
            // w -2: this way, rgb the colour x the intensity
            u.emissive = if ei > 0.0 { [ec[0], ec[1], ec[2], -2.0 - ei] } else { [0.0; 4] };
        }
        // The Particle shader (lift 038eb360): big screens, garage TVs,
        // warning lights, rivers. A sheet of frames in txDiffuse, lit, and
        // giving off Emissive_Intensity x its own colour. (Its Base_* maps,
        // the LED dots, belong to another shader: not read)
        if is_flipbook(m) {
            let on = |n: &str| p(n, 0.0) > 0.5;
            if on("Flipbook_Enable") {
                let (c, r) = (p("Flipbook_Columns", 1.0).max(1.0), p("Flipbook_Rows", 1.0).max(1.0));
                let d = p("Flipbook_Duration", 0.0);
                u.flip = [c, r, if d > 0.0 { c * r / d } else { 0.0 }, on("Flipbook_FrameBlending") as u32 as f32];
            }
            let c = if s.base.is_none() || on("Modulation_BaseColor") { m.color(&["Basecolor"], [1.0; 4]) } else { [1.0; 4] };
            for k in 0..3 { u.base[k] = c[k]; }
            let uv = v2(m, "UVscale", [1.0, 1.0]);
            u.base_uv = [uv[0], uv[1], 0.0, s.base.is_some() as u32 as f32];
            let own = on("Emissive_UseBaseColorAsEmissive");
            let e = m.color(&["Emissive_Color"], [0.0; 4]);
            u.emissive = [e[0], e[1], e[2], -2.0 - p("Emissive_Intensity", 0.0).max(0.0)];
            u.emit = [if own { 2.0 } else { 0.0 }, 1.0, 0.0, 3.0];
        }
        // A roughness map is the roughness; the constant scales it only under
        // its Modulation flag (SPEC_uber 4). ⚠ AC1's keep evoview's 1.25.
        u.emit_uv[3] = if ac1 { u.surf[0] * 1.25 }
            else if p("Modulation_BaseRoughness", 0.0) > 0.5 || !layered && p("Modulation_Roughness", 0.0) > 0.5 { u.surf[0] }
            else { 1.0 };
        if let Some(g) = m.colors.get("ac1Glow") {
            u.emissive = [g[0], g[1], g[2], g[3]];
        }
        u.extra = [
            if pigment { 1.0 } else { 0.0 },
            // (the grass': past 1 as well, times a mask: track.wgsl surface)
            if pigment || foliage { p("Pigment_SubsurfaceIntensity", 0.0).clamp(0.0, if pigment { 8.0 } else { 1.0 }) } else { 0.0 },
            // (the plants' shaders alone have it, and an empty one is 0: no
            // glint of the sun on most trees and flags. Below 0: by distance)
            if ac1 || shader == "terrainnew" { p("SpecularScale", 1.0).clamp(0.0, 2.0) }
                else if !plant_shader(&shader) { 1.0 }
                else if p("SpecularScaleOverDistance", 0.0) > 0.5 { -1.0 }
                else { p("SpecularScale", 0.0).clamp(0.0, 2.0) },
            // bit 0 Splatmap_MultiplyBaseColor: the layers' colours are
            // multiplied, not averaged (Sebring's concrete, whose cracks
            // layer is white; the game's shaders never read the editor's
            // older Splatmap_UseMultiply), bit 1 DisableRestrictBlendToTwoLayers,
            // bit 2 doNotInvertNormalOnBackside (tree-line walls authored with
            // up-facing normals: flipped on the back face they faced the
            // ground and turned into grey curtains)
            ((p("Splatmap_MultiplyBaseColor", 0.0) > 0.5) as u32
                | (((p("Splatmap_DisableRestrictBlendToTwoLayers", 0.0) > 0.5) as u32) << 1)
                | (((p("doNotInvertNormalOnBackside", 0.0) > 0.5) as u32) << 2)
                // bit 3 MaterialData.windable (vegetation wind, track.wgsl vs_main)
                | (((p("__windable", 0.0) > 0.5 && crate::envc::var_os("EVOVIEW_NO_WIND").is_none()) as u32) << 3)
                // bits 4 / 5: MaterialData.cullMode Front / Back - the face
                // the game culls is discarded (track.wgsl shade). Opaque
                // materials and the Grass / Subsurface cards (the grass
                // tufts are single-sided: drawn from behind too, every second
                // blade was lit from below); not the other cutouts, foliage
                // chosen by file name and turned cards.
                // EVOVIEW_TRACK_CULL=0 two-sided.
                | (((culls && p("__cull", 0.0) < 0.5) as u32) << 4)
                | (((culls && (p("__cull", 0.0) - 1.0).abs() < 0.5) as u32) << 5)
                // bit 6: alpha-blended (fences, nets, screens): their own
                // texture LOD bias (track.wgsl lod_bias). Not the cutouts:
                // grass and foliage cards went visibly soft at 0
                | (((blend == Blend::Alpha) as u32) << 6)
                // bit 7: TrafficVehicleMaterial - the vehicle splat, and the
                // instance's body colour on its paint (track.wgsl)
                | ((vehicle as u32) << 7)
                // bit 8 (ac1): ksTree's crossed cards - the sun's shadow only
                // part-darkens them (AC1 lights trees mostly by ambient; the
                // cards shadowing each other drew black wedges)
                | (((p("ac1SoftShadow", 0.0) > 0.5) as u32) << 8)
                // bit 9 Splatmap_MultiplyRoughness: likewise the roughness
                | (((p("Splatmap_MultiplyRoughness", 0.0) > 0.5) as u32) << 9)
                // bit 10: the sun's diffuse light is plain Lambert. Every
                // Uber and DynamicTrack pixel shader of the game (43 of 43
                // and 6 of 6); vehicles, foliage, grass, particles and the
                // terrain have the roughness-normalised Burley term
                | (((!ac1 && !vehicle && (uber_family(&shader) || shader == "fence" || shader.starts_with("dynamictrack"))) as u32) << 10)
                // bit 11: takes the track's decals (decals.rs)
                | (((!ac1 && !vehicle && (uber_family(&shader) || shader.starts_with("dynamictrack"))) as u32) << 11)
                // bit 12 (ac1): the sss row is ac1/material.rs `tone`
                | ((m.colors.contains_key("ac1Tone") as u32) << 12)
                // bit 13: rougher by the level its base map is read at
                | (((!ac1 && shader == "fence" && s.base.is_some() && !s.base_alpha && p("Base_Triplanar", 0.0) < 0.5) as u32) << 13)) as f32,
        ];
        if u.extra[2] < 0.0 {
            let d = p("SpecularScaleCloserDistance", 0.0);
            u.green_uv = [p("SpecularScaleCloser", 0.0), p("SpecularScaleFar", 0.0), d, 1.0 / (p("SpecularScaleFarDistance", 0.0) - d).max(0.01)];
        }
        // Light wrap: Grass / Subsurface have one, the Uber family and Fence
        // one per splat layer, blended by the layers' weights; absent = 0.
        // SunElevationParams scale it by a curve over the sun's height (lifts
        // 0377ca30, 0350dcb0, 0358d6d0, 037b7fa0). ⚠ AC1 cards and foliage
        // of other shaders keep evoview's 0.5.
        let one = foliage || shader == "grass";
        let own = one || shader.starts_with("uber") || shader == "fence" || shader.starts_with("dynamictrack");
        u.wrap = if own && !ac1 {
            let l = |n: &str| p(n, 0.0).clamp(0.0, 1.0);
            if one { [l("LightWrap"), 0.0, 0.0, 0.0] }
            else { [l("Base_LightWrap"), l("Red_LightWrap"), l("Green_LightWrap"), l("Blue_LightWrap")] }
        } else {
            [p("LightWrap", p("Base_LightWrap", if kind == 3.0 { 0.5 } else { 0.0 })).clamp(0.0, 1.0); 4]
        };
        // MicroShadows likewise (lifts 035578c0, 037b7fa0; 0377ca30 and
        // 038cea10 for Grass / Subsurface): 0.9 on Imola's poplars, 0.225 on
        // most surfaces. ⚠ AC1 and shaders not lifted keep evoview's 0.5.
        u.micro = if own && !ac1 && !shader.starts_with("dynamictrack") {
            let l = |n: &str| p(n, 0.0).clamp(0.0, 1.0);
            if one { [l("MicroShadows"); 4] }
            else { [l("Base_MicroShadows"), l("Red_MicroShadows"), l("Green_MicroShadows"), l("Blue_MicroShadows")] }
        } else { [0.5; 4] };
        if !ac1 && !vehicle && uber_family(&shader) && p("Base_CustomPbrUV", 0.0) > 0.5 {
            let s = v2(m, "Base_UVscalePbr", [0.0, 0.0]).map(|s| if s == 0.0 { 1.0 } else { s.abs() });
            u.rough_uv[0] = if p("Base_UVchannelPbr", 0.0) > 0.5 { -s[0] } else { s[0] };
            u.rough_uv[1] = s[1];
        }
        if !ac1 && !vehicle && (uber_family(&shader) || shader == "dynamictrackmultilayer") && u.splat[0] > 0.5 {
            let (on, l) = (|n: &str| p(n, 0.0) > 0.5, ["Red", "Green", "Blue"]);
            for (k, l) in l.iter().enumerate() {
                u.layer_ns[k] = p(&format!("{l}_NormalScale"), 0.0).clamp(-8.0, 8.0);
            }
            // 1, and a bit for each layer whose map has its z rebuilt
            u.layer_ns[3] = l.iter().enumerate().fold(1.0, |b, (k, l)| b + if on(&format!("{l}_PackedNormal")) { (2 << k) as f32 } else { 0.0 });
            // their Reflectance, eight bits each (24 are exact in a float)
            u.layer_rough[3] = l.iter().rev().fold(0.0, |a, l| {
                a * 256.0 + (p(&format!("{l}_Reflectance"), 0.0).clamp(0.0, 1.0) * 255.0).round()
            });
        }
        let sun_wrap = !ac1 && (one || shader == "uberbiplanarmaterial" || shader == "fence")
            && p("SunElevationParams_LightWrapEnable", 0.0) > 0.5;
        u.gi = [
            (!ac1 && matches!(shader.as_str(), "ubermaterial" | "uberinteriormaterial")) as u32 as f32,
            if sun_wrap { p("SunElevationParams_LightWrapMultiply", 0.0) } else { 0.0 },
            if sun_wrap { p("SunElevationParams_LightWrapAdd", 0.0) } else { 1.0 },
            if ac1 { 0.0 } else if one { 1.0 } else if wraps_lamps(&shader) { -1.0 } else { 0.0 },
        ];
        u.flags = [
            if s.base_n.is_some() { 1.0 } else { 0.0 },
            if s.base_r.is_some() { 1.0 } else { 0.0 },
            if s.opacity.is_some() { 1.0 } else { 0.0 },
            if grass { 1.0 } else { 0.0 },
        ];
        // proto3: an absent wind parameter is 0 (channel 0 = vertex red)
        if kind != 2.0 {
            u.wind = [
                [p("Wind_WeightChannel", 0.0), p("Wind_WeightConstant", 0.0), p("Wind_PhaseChannel", 0.0), p("Wind_PhaseConstant", 0.0)],
                [p("Wind_FlutterChannel", 0.0), p("Wind_FlutterConstant", 0.0), p("Wind_Stiffness", 0.0), p("Wind_Intensity", 0.0)],
                [p("Wind_HeightIntensity", 0.0), p("Wind_Frequency", 0.0), p("Height_RemapMin", 0.0), p("Height_RemapMax", 0.0)],
            ];
        }
        // TrafficVehicleMaterial never sways: its wind rows carry the lamps
        // (track.wgsl traffic_lamp) - 0 ColorFrontLights, 1 ColorBackLights,
        // 2 our gains front / rear / indicator (EVOVIEW_TRAFFIC_LAMPS=f,r,i;
        // the game's runtime FrontLights / BackLights are unknown, so these
        // are by eye against the drive's own lamps)
        if vehicle {
            let cf = m.color(&["ColorFrontLights"], [0.91, 1.0, 0.62, 1.0]);
            let cb = m.color(&["ColorBackLights"], [0.6, 0.002, 0.002, 1.0]);
            let g = traffic_lamp_gains();
            u.wind = [[cf[0], cf[1], cf[2], 0.0], [cb[0], cb[1], cb[2], 0.0], [g[0], g[1], g[2], 0.0]];
        }
        // The Grass shader's subsurface (lift 0350dcb0): sunlight through the
        // blades, a lobe 2^(Subsurface_Power (v.-l - 1)) round the sun seen
        // through them, in SubsurfaceColorMap x Subsurface_Color x Amount.
        // Carried in the blue layer (grass has no splat layers): rgb colour,
        // w 1 + amount; layer_rough.w the power.
        // (also the trees' shaders, lifts 0350dcb0 / 03549950: they light up
        // from behind, and Subsurface_ShadowFactor of the sun still reaches
        // the canopy's shade)
        u.vars = [[1.0; 4]; 8];
        if foliage && p("Pigment_Enable", 0.0) > 0.5 {
            for (i, v) in u.vars.iter_mut().enumerate() {
                *v = m.color(&[&format!("Pigment_ColorVar{i}")], [0.0; 4]);
            }
        }
        u.scf[3] = if foliage || pigment { p("Pigment_BaseColorIntensity", if pigment { 1.0 } else { 0.0 }).clamp(0.0, if pigment { 8.0 } else { 1.0 }) } else { 0.0 };
        // Props in several colours (lift 0392e150): the same eight, through a
        // mask map's channel (instance % 3)
        let env_uber = !ac1 && shader.starts_with("uber") && !shader.contains("vehicle");
        if env_uber && p("Pigment_Enable", 0.0) > 0.5 {
            for (i, v) in u.vars.iter_mut().enumerate() {
                *v = m.color(&[&format!("Pigment_ColorVar{i}")], [0.0; 4]);
            }
            u.maps[2] = p("Pigment_BaseColorIntensity", 0.0).max(0.0);
            u.maps[3] = if p("Pigment_MaskMap", 0.0) > 0.5 { 1.0 } else { 0.0 };
        }
        if shader == ROOMS && p("InteriorMapping_Enable", 0.0) > 0.5 {
            let s = v2(m, "InteriorMapping_UVScale", [0.0, 0.0]);
            u.room = [s[0], s[1], p("InteriorMapping_Depth", 0.0).clamp(0.0, 0.99), 1.0];
            u.room_mix = [p("InteriorMapping_BaseColorIntensity", 0.0), p("InteriorMapping_BaseColorStrength", 0.0), p("InteriorMapping_Strength", 0.0).max(0.0),
                p("InteriorMapping_UVChannel", 0.0) + if p("InteriorMapping_Tiling", 0.0) > 0.5 { 8.0 } else { 0.0 }];
        }
        if (env_uber || !ac1 && matches!(shader.as_str(), "fence" | "staticroad")) && p("Base_Triplanar", 0.0) > 0.5 {
            let s = m.color(&["Base_TriplanarScale"], [0.0; 4]);
            // (y 0: from above alone, as the layers of such a shader)
            let sides = shader == "ubermaterial" || shader == "uberinteriormaterial";
            u.base_tri = [s[0].abs() + 0.01, if sides { s[1].abs() + 0.01 } else { 0.0 }, s[2].abs() + 0.01, 0.0];
        }
        // Metalness: constants, the base's under its map if it has one (the
        // layers' own maps: TrackRender::new).
        if env_uber || !ac1 && shader == "fence" {
            let l = |n: &str| p(n, 0.0).clamp(0.0, 1.0);
            u.metal[0] = p("Base_Metalness", p("Metalness", 0.0)).clamp(0.0, 1.0);
            for (k, n) in ["Red", "Green", "Blue"].iter().enumerate() {
                if p(&format!("{n}Ignore_Metalness"), 0.0) < 0.5 {
                    let own = m.slot(&[&format!("{n}_MetalnessMap")]);
                    let same = l(&format!("{n}_HasMetalnessMap")) > 0.5 && own.is_some() && own == m.slot(&["Base_MetalnessMap"]);
                    u.metal[k + 1] = if same { -1.0 } else { l(&format!("{n}_Metalness")) };
                }
            }
            u.maps[1] = if p("Base_CustomPbrUV", 0.0) > 0.5 && p("Base_UVchannelPbr", 0.0) > 0.5 { 1.0 } else { p("Base_UVchannel", 0.0).min(1.0) };
        }
        // (without a map the light is Subsurface_Color's, at the full amount:
        // flags, tents, nets)
        let plain = s.blue.is_none() && !ac1;
        if (pigment || shader == "subsurface" || foliage) && p("Subsurface_Amount", 0.0) > 0.0 && (s.blue.is_some() || plain) && s.splat.is_none() {
            let sc = if foliage && !plain && p("Modulation_Subsurface", 0.0) < 0.5 { [1.0; 4] }
                else { m.color(&["Subsurface_Color"], if plain { [0.0; 4] } else { [1.0; 4] }) };
            // w: 1 + the amount; layer_rough.x: the amount is x the map's alpha
            u.blue = [sc[0], sc[1], sc[2], 1.0 + p("Subsurface_Amount", 1.0).max(0.0)];
            u.layer_rough[0] = if !plain && p("Subsurface_AmountInTextureAlpha", 0.0) > 0.5 { 1.0 } else { 0.0 };
            u.layer_rough[3] = p("Subsurface_Power", 3.0).max(0.1);
            let ao = foliage && p("Subsurface_UseAmbientOcclusion", 0.0) > 0.5;
            u.sss = [p("Subsurface_ShadowFactor", 0.0).clamp(0.0, 1.0),
                     if foliage { p("Subsurface_HeightShadowFactor", 0.0) } else { 0.0 },
                     if ao { p("Subsurface_AmbientOcclusionIntensity", 0.0) } else { 1.0 },
                     if ao { p("Subsurface_AmbientOcclusionOffset", 0.0) } else { 1.0 }];
        }
        if let Some(t) = m.colors.get("ac1Tone") {
            u.sss = std::array::from_fn(|k| t[k]);
        }
        if foliage && p("ShadowCameraFacing_Enable", 0.0) > 0.5 {
            u.scf = [p("ShadowCameraFacing_Intensity", 0.0).max(0.0), p("ShadowCameraFacing_Max", 0.0).clamp(0.0, 1.0),
                     p("ShadowCameraFacing_Pow", 1.0), u.scf[3]];
        }
        if s.dt {
            // DynamicTrack, the road shader's own recipe (splat.x = 9 picks
            // it in track.wgsl surface()):
            //   colour = Base_Basecolor x BaseMap.z x Detail.r (world XZ)
            //            -> toward x Variation.r x Variation_Basecolor
            //   normal = BaseMap.xy, plus the detail normal in world XZ
            let v2 = |n: &str, d: [f32; 2]| m.colors.get(n).filter(|v| v.len() >= 2).map_or(d, |v| [v[0], v[1]]);
            let v3 = |n: &str, d: [f32; 3]| m.colors.get(n).filter(|v| v.len() >= 3).map_or(d, |v| [v[0], v[1], v[2]]);
            let bc = m.color(&["Base_Basecolor"], [0.2, 0.2, 0.2, 1.0]);
            let buv = v2("Base_UVscale", [1.0, 1.0]);
            let vc = m.color(&["Variation_Basecolor"], [1.0, 1.0, 1.0, 1.0]);
            let vuv = v2("Variation_UVscale", [1.0, 1.0]);
            let dc = m.color(&["Detail_Basecolor"], [1.0, 1.0, 1.0, 1.0]);
            let ds = v3("Detail_BiplanarScale", [0.55, 0.55, 0.55]);
            // (y: its colour in a mirror, track.wgsl road_surface)
            u.splat = [9.0, p("Mirror_ColorMultiplier", 0.0).max(0.0), 0.0, 0.0];
            if u.dmask[2] < -1.5 {
                u.wind = road_wet_rows(&p);
            }
            u.wrap[0] = p("Detail_LightWrap", 0.0).clamp(0.0, 1.0);
            u.micro[0] = p("Detail_MicroShadows", 0.0).clamp(0.0, 1.0);
            u.base = [bc[0], bc[1], bc[2], kind];
            u.base_uv = [if buv[0] != 0.0 { buv[0] } else { 1.0 }, if buv[1] != 0.0 { buv[1] } else { 1.0 }, p("Base_ModulateBaseColor", 0.0), 1.0];
            u.red = [vc[0], vc[1], vc[2], if s.red.is_some() { p("Variation_Enable", 1.0) } else { 0.0 }];
            u.red_uv = [if vuv[0] != 0.0 { vuv[0] } else { 1.0 }, if vuv[1] != 0.0 { vuv[1] } else { 1.0 },
                        p("Variation_UVchannel", 1.0), p("Variation_ModulateBaseColor", 0.0)];
            u.green = [dc[0], dc[1], dc[2], p("Detail_ModulateBaseColor", 0.0)];
            // the variation map's roughness (its g): x Variation_Roughness,
            // y Variation_ModulateRoughness, z 1 = the map has a g channel
            // w: Vertex_UseVertexVariation - the variation only where the
            // vertex colour marks it, by saturate((c + offset) x intensity):
            // 0 off, else 1 + Vertex_VariationChannel (0 r .. 3 a, the lift's
            // switch). Offset / intensity ride in ao.zw (a road has no
            // cutout, so cutout_drop never reads them)
            u.layer_rough = [p("Variation_Roughness", 1.0), p("Variation_ModulateRoughness", 0.0),
                             if s.red_rg { 1.0 } else { 0.0 },
                             if p("Vertex_UseVertexVariation", 0.0) > 0.5 { 1.0 + p("Vertex_VariationChannel", 0.0).clamp(0.0, 3.0).round() } else { 0.0 }];
            u.ao[2] = p("Vertex_VariationOffset", 0.0);
            u.ao[3] = p("Vertex_VariationIntensity", 1.0);
            u.green_uv = [ds[0] + 0.01, ds[2] + 0.01, p("Detail_NormalScale", 0.8),
                          if s.red_n.is_some() { p("Detail_HasNormalMap", 1.0) } else { 0.0 }];
            u.blue = [p("Base_Roughness", 0.7), p("Detail_Roughness", 1.0), p("Base_NormalScale", 0.75),
                      p("Detail_RoughnessStrenght", 0.5)];
            u.flags = [0.0, 0.0, if s.opacity.is_some() { 1.0 } else { 0.0 }, if grass { 1.0 } else { 0.0 }];
            // The Imperfections layer (lifts 036c4720, 03ad1530): dirt, oil
            // and wear in world XZ over everything, its map packed (normal
            // x y, albedo, AO). Rides in the trees' colour rows, which a road
            // has no use for: 0 scale x z, normal scale, on; 1 tint, AO; 2
            // Detail_AmbientOcclusion.
            let is = v3("Imperfections_BiplanarScale", [0.0, 0.0, 0.0]);
            let on = |n: &str| p(n, 0.0) > 0.5;
            let ic = if on("Imperfections_ModulateBaseColor") { m.color(&["Imperfections_Basecolor"], [0.0; 4]) } else { [1.0; 4] };
            u.vars[0] = [is[0] + 0.01, is[2] + 0.01, p("Imperfections_NormalScale", 0.0),
                         if on("Imperfections_Enable") { 1.0 } else { 0.0 }];
            u.vars[1] = [ic[0], ic[1], ic[2],
                         if on("Imperfections_ModulateAmbientOcclusion") { p("Imperfections_AmbientOcclusion", 0.0) } else { 1.0 }];
            // (3: the reflectance: Detail_ReflectanceMinMax, Detail_Reflectance,
            // Detail_ReflectanceUseRoughAsAlpha)
            let f = |n: &str| if on(n) { 1.0 } else { 0.0 };
            u.vars[2] = [p("Detail_AmbientOcclusion", 0.0).max(0.0), f("Detail_ModulateAmbientOcclusion"),
                         f("Base_ModulateRoughness"), f("Detail_ModulateRoughness")];
            let mm = v2("Detail_ReflectanceMinMax", [0.0, 0.0]);
            u.vars[3] = [mm[0], mm[1], p("Detail_Reflectance", 0.0), f("Detail_ReflectanceUseRoughAsAlpha")];
            // (4 to 7: what rubber makes of it, track.wgsl road_surface)
            let shape = |n: &str| { let v = p(n, 0.0).clamp(0.0, 1.0); if v > 0.0 { v } else { 0.001 } };
            let rc = m.color(&["Rubbering_Basecolor"], [0.0; 4]);
            u.vars[4] = [shape("Rubbering_BaseColorResponse"), p("Rubbering_BaseColorStrength", 0.0),
                         shape("Rubbering_SkidResponse"), p("Rubbering_SkidStrength", 0.0)];
            u.vars[5] = [rc[0], rc[1], rc[2], p("Rubbering_VariationRemoval", 0.0)];
            u.vars[6] = [shape("Rubbering_PbrResponse"), p("Rubbering_PbrStrength", 0.0),
                         p("Rubbering_Roughness", 0.0), p("Rubbering_Reflectance", 0.0)];
            u.vars[7] = [p("Rubbering_AmbientOcclusion", 0.0), p("Rubbering_NormalFlattening", 0.0),
                         p("Rubbering_NormalFlatteningMax", 0.0), p("Water_AmbientOcclusion", 0.0).clamp(0.0, 1.0)];
            crate::strict::note("TR60", &m.file, "DynamicTrack road: lifted colour recipe");
        }
        if let Ok(f) = crate::envc::var("EVOVIEW_MAT_PARAMS") {
            if m.file.contains(f.as_str()) {
                let mut ks: Vec<String> = m.params.iter().map(|(k, v)| format!("{k}={v}")).collect();
                ks.extend(m.colors.iter().map(|(k, v)| format!("{k}={v:?}")));
                ks.extend(m.slots.iter().map(|(k, v)| format!("{k}->#{v}")));
                ks.sort();
                eprintln!("MATP {} [{}] :: {}", m.file, m.shader.as_deref().unwrap_or("?"), ks.join(" "));
            }
        }
        // EVOVIEW_TRACKMAT_HL=a,b: those track materials (file name contains)
        // drawn flat magenta, to find which one owns a pixel
        if let Ok(hl) = crate::envc::var("EVOVIEW_TRACKMAT_HL") {
            if hl.split(',').any(|k| !k.is_empty() && m.file.contains(k)) {
                u.base = [1.0, 0.0, 1.0, u.base[3]];
                u.base_uv[3] = 0.0;
                u.red[3] = 0.0;
                u.green[3] = 0.0;
                u.blue[3] = 0.0;
                u.splat[0] = 0.0;
                u.detail[0] = 0.0;
            }
        }
        // EVOVIEW_TRACKMAT_CLASSMAP=<file>: lines "<substring>\t<r>,<g>,<b>";
        // each track material is drawn flat in the colour of the first line
        // whose substring its file name (last path part) contains, the rest flat grey - a
        // per-class mask render for colour measurements
        if let Some(map) = classmap() {
            let f = m.file.to_lowercase().replace('/', "\\");
            let f = f.rsplit('\\').next().unwrap_or("").to_string();
            let c = map.iter().find(|(k, _)| f.contains(k.as_str())).map(|x| x.1).unwrap_or([0.5, 0.5, 0.5]);
            u.base = [c[0], c[1], c[2], u.base[3]];
            u.base_uv[3] = 0.0;
            u.red[3] = 0.0;
            u.green[3] = 0.0;
            u.blue[3] = 0.0;
            u.splat[0] = 0.0;
            u.detail[0] = 0.0;
        }
        (u, blend)
    }
}

/// Per-draw data for one owned material.
struct TrackMat {
    group: wgpu::BindGroup,
    blend: Blend,
    /// MaterialData.windable (extra.w bit 3): drawn into the motion vectors
    wind: bool,
    /// shade() can drop no pixel of it but by a LOD's dither: no cutout, no
    /// grass fade, both sides drawn (track.wgsl NO_DISCARD)
    whole: bool,
    /// cullMode Front: only its outer side is there
    single: bool,
    /// the side it does not show: 0 none, 1 its back, 2 its front
    face: usize,
}

pub struct TrackRender {
    /// Whether the cube the cars mirror has the blended scenery. The game's
    /// has none: of the 53 blended objects of a captured frame (nets, panes,
    /// painted lines) not one is in its lists for the cube, a truck there has
    /// its solid parts alone. ⚠ Its mirrors do have them: the photos show the
    /// white lines and nets. An AC1 track's cube keeps them.
    cube_blended: bool,
    opaque: wgpu::RenderPipeline,
    /// `opaque` for what drops no pixel: compiled without the discards, so a
    /// hidden pixel is found hidden before it is shaded
    /// (by the side the card itself culls: `face_index`)
    opaque_whole: [wgpu::RenderPipeline; 3],
    /// the main view's opaque meshes this frame, nearest first: (GPU mesh, a
    /// placement of it is dithering, none is mirrored). Empty: the scene's
    /// order, `opaque` for all
    /// (RwLocks, this and the next three: the passes read them side by side,
    /// each for as long as it records)
    order: std::sync::RwLock<Vec<(u32, bool, bool)>>,
    /// `opaque_whole` for the mirrors and the probe, and the meshes none of
    /// whose placements is mirrored. (There a level fading in is not
    /// dithered: nothing to see in a mirror)
    views_whole: Option<[wgpu::RenderPipeline; 3]>,
    upright: std::sync::RwLock<Vec<bool>>,
    /// what the car's reflection cube has in part (cull.rs half_lost)
    half_lost: std::sync::RwLock<Vec<usize>>,
    /// draws of the main view's opaque, cutout and alpha scenery, last frame
    main_draws: [std::sync::atomic::AtomicU64; 3],
    cutout: wgpu::RenderPipeline,
    /// the main view's cutouts as a depth prepass and a shading pass at
    /// depth Equal (`cut_prepass`); None = one pass, as the other views
    cut_pre: Option<(wgpu::RenderPipeline, wgpu::RenderPipeline)>,
    once: std::sync::RwLock<Vec<bool>>,
    /// the main view's plants in rings (cull.rs)
    rings: std::sync::RwLock<Vec<(u32, crate::cull::Rings, bool, bool)>>,
    /// the depth, shading and one-pass pipelines of the cutouts with the back
    /// faces culled, for plants of a single-sided material: a far tree is
    /// three cards, each there twice, back to back
    cut_front: Option<[wgpu::RenderPipeline; 3]>,
    /// the grass carpet's depth and shading steps (None: drawn as the other
    /// cutouts)
    carpet_pipes: Option<CarpetPipes>,
    blended: wgpu::RenderPipeline,
    sky: wgpu::RenderPipeline,
    /// after the sky: the picture's alpha to 1 (AirPass reads it)
    clear: wgpu::RenderPipeline,
    /// opaque, cutout, blended, sky for the other views (mirror, probe,
    /// rear camera), whose passes have no SSR targets; None without SSR
    view_pipes: Option<[wgpu::RenderPipeline; 4]>,
    /// the free roam map's ground
    ground: Option<crate::terrain::Terrain>,
    /// what its hills keep the sun from
    pub hills: Option<crate::hills::Hills>,
    hills_buf: wgpu::Buffer,
    frame_bg: wgpu::BindGroup,
    /// the local reflection probes in the shader's buffer
    boxes: Vec<crate::boxprobe::BoxProbe>,
    pub frame_buf: wgpu::Buffer,
    /// the clouds' shadow on the ground around the eye, drawn each frame
    /// (cloud_map_pass) so a track pixel reads one texel instead of
    /// marching the deck itself (12 noise reads; ~0.5 ms at 3440x1440)
    cmap_view: wgpu::TextureView,
    cmap_bg: wgpu::BindGroup,
    cmap_pipe: wgpu::RenderPipeline,
    /// the sky as a panorama around the eye (sky_pano_pass): the physical
    /// atmosphere and the cloud deck, marched once per texel instead of once
    /// per screen pixel, and averaged over frames so the march's jitter
    /// never reaches the screen
    pano: SkyPano,
    pano_bg: wgpu::BindGroup,
    /// that sky as the track mirrors it
    sky_cube: crate::skycube::SkyCube,
    clouds: Option<std::sync::Arc<crate::skyclouds::SkyClouds>>,
    clear_sky: Option<crate::skyclouds::ClearSky>,
    air: crate::skyfog::Place,
    atm_pipe: wgpu::RenderPipeline,
    /// indexed by the scene's material index (the same index Materials uses)
    mats: Vec<Option<TrackMat>>,
    pub sun_dir: glam::Vec3,
    sun_e: f32,
    exposure: f32,
    ambient: f32,
    haze_density: f32,
    /// metres from the eye before haze begins
    haze_start: f32,
    haze_base: f32,
    iv_origin: [f32; 4],
    iv_elev: [f32; 4],
    pigment: [f32; 4],
    pub lit: bool,
    carpet: Vec<CarpetSet>,
    /// furthest carpet reach, metres (the grass fade ends there)
    carpet_reach: f32,
    /// MSAA with alpha-to-coverage on the cutout pipeline
    a2c: bool,
    /// camera-facing cards (MeshLodData f20): EVOVIEW_TRACK_FACING 0 off, 1
    /// aligned to the view direction, 2 turned toward the eye (the game's)
    facing: f32,
    /// lamp grid rect and (cells deep, lamp count)
    lamp_rect: [f32; 4],
    lamp_info: [f32; 2],
    /// the lamps as uploaded (LampGrid::lamps), for the cars' own shading
    pub lamp_list: Vec<[f32; 16]>,
    /// (None: the track editor's, src/edit/gpu.rs)
    lamp_buf: Option<wgpu::Buffer>,
    /// Alpha-tested shadow casting for cutout materials (tree and forest
    /// cards): the car-style shadow pass has no fragment stage, so a card
    /// threw its whole rectangle as a solid shadow - the dark slabs and
    /// triangles across Spa's hillsides. One frame buffer + group per
    /// cascade, its view_proj the light matrix, with a stand-in at the
    /// shadow-map slot (the map is being written).
    shadow_cut: wgpu::RenderPipeline,
    shadow_bufs: [wgpu::Buffer; SHADOW_CAMS],
    shadow_bgs: [wgpu::BindGroup; SHADOW_CAMS],
    /// animated props and their bone buffer (binding 14)
    anim: Option<std::sync::Arc<TrackAnim>>,
    /// the clip frames last written (TrackAnim::frame_key): the clips step
    /// at their own ~30 fps, so most frames have nothing new to pose
    anim_key: std::sync::Mutex<(Vec<u32>, Vec<[f32; 16]>)>,
    bone_buf: wgpu::Buffer,
    /// motion vectors for the animated props and wind-swayed vegetation
    /// (draw_motion): last frame's bone sets, the pipelines (plain, with
    /// DLSS's RG copy), their group 2, and which scene meshes animate
    prev_bone_buf: wgpu::Buffer,
    mv_pipes: [wgpu::RenderPipeline; 2],
    mv_bgl: wgpu::BindGroupLayout,
    mv_buf: wgpu::Buffer,
    anim_src: std::collections::HashSet<usize>,
    /// last frame's clock, once a frame has been drawn since a reset
    mv_prev_t: Shared<Option<f32>>,
    /// mirror views: their own frame uniform, built from the main one
    mirror_buf: wgpu::Buffer,
    mirror_bg: wgpu::BindGroup,
    /// the reflection probe's faces (probe.rs), likewise
    probe_buf: wgpu::Buffer,
    probe_bg: wgpu::BindGroup,
    /// the rear-view camera screen, likewise
    rear_buf: wgpu::Buffer,
    rear_bg: wgpu::BindGroup,
    last_frame: Shared<Option<FrameUniform>>,
    /// which scene meshes have batches of each phase (`phase_meshes`)
    phase_meshes: std::sync::RwLock<std::sync::Arc<PhaseMeshes>>,
    /// the dry line (rain::dry_map), and whether it has been written yet
    dry_tex: wgpu::Texture,
    /// FrameUniform.ground's first three
    surface_at: [f32; 3],
    dry_on: Shared<bool>,
    /// the head lights' pattern is there
    beam_map: bool,
    /// the track editor's look of the map: its lamps' buffers, for the editor
    pub edit_lamps: Option<[wgpu::Buffer; 3]>,
}

pub const EXTRA_FLOATS: usize = 6;

/// The scene meshes that have a batch of each phase (opaque, cutout,
/// alpha) drawn by the track pipelines, in scene order. Every view of every
/// frame walked ALL the scene's meshes three times - the cars' too, and each
/// mesh for the two phases it has nothing in (~15 walks a frame with the
/// shadow maps: 0.67 ms per 2,000 meshes, drawn or not).
/// EVOVIEW_TRACK_LISTS=0: every mesh in every list, as before.
#[derive(Default)]
struct PhaseMeshes {
    /// the mesh list these were made for: its length and address, and the
    /// vertex buffers of the first and the last track mesh (a list rebuilt
    /// or shifted since does not match)
    key: (usize, usize, [(usize, usize); 2]),
    phase: [Vec<u32>; 3],
    /// every other mesh (`owns_mesh` is false): the cars, the props the
    /// track's pipelines do not draw
    rest: Vec<u32>,
}

fn phase_index(phase: Blend) -> usize {
    match phase {
        Blend::Opaque => 0,
        Blend::Cutout => 1,
        _ => 2,
    }
}

/// Grass carpet: one tuft mesh with every one of its instances on the CPU,
/// bucketed into cells; only the cells near the camera are uploaded. Each
/// MeshLodData level is its own GPU mesh: near tufts get the full mesh, far
/// ones the cheap cards, and each level keeps only its `density` fraction
/// (MeshLodData f25) - the way the game thins its carpet with distance.
struct CarpetLevel {
    /// split streams (render.rs track_split): 12 floats a vertex, and
    /// `bones` all zero
    bones: Option<wgpu::Buffer>,
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    extra: wgpu::Buffer,
    instances: wgpu::Buffer,
    cap: u32,
    count: Shared<u32>,
    draws: Vec<(u32, u32, usize)>,
    /// switch-in distance, metres
    near: f32,
    /// metres before `near` it starts to dither in (and after it, the
    /// level before dithers out)
    dlt: f32,
    /// fraction of tufts kept at this level
    density: f32,
    /// where the uploaded tufts stand, in rows' order, and the runs of rows
    /// this frame's view can see (`in_view`)
    segs: std::sync::Mutex<Vec<CarpetSeg>>,
    runs: std::sync::Mutex<Vec<(u32, u32)>>,
}

/// Rows `at..end` of a level, all inside a box.
#[derive(Clone, Copy)]
struct CarpetSeg {
    at: u32,
    end: u32,
    lo: glam::Vec3,
    hi: glam::Vec3,
}

/// Past a tuft's own place: its blades, the wind and TAA's jitter, metres.
const TUFT_REACH: f32 = 1.5;
/// Cells nearer than this are drawn in squares of CARPET_CELL / 4.
const CARPET_NEAR: f32 = 48.0;
/// Seen runs with fewer unseen rows than this between them are one draw.
const RUN_GAP: u32 = 48;

/// The rows of `segs` in view: `planes` (xyz the inward normal, w) of the
/// view's sides and front.
fn runs_in_view(segs: &[CarpetSeg], planes: &[glam::Vec4], out: &mut Vec<(u32, u32)>) {
    out.clear();
    for s in segs.iter().filter(|s| s.end > s.at) {
        let (c, h) = ((s.lo + s.hi) * 0.5, (s.hi - s.lo) * 0.5 + glam::Vec3::splat(TUFT_REACH));
        if planes.iter().any(|p| p.truncate().dot(c) + p.w < -p.truncate().abs().dot(h)) {
            continue;
        }
        match out.last_mut() {
            Some(r) if s.at <= r.1 + RUN_GAP => r.1 = s.end,
            _ => out.push((s.at, s.end)),
        }
    }
}

/// A tuft as `CarpetSet::update` walks them: where it stands, and its row.
/// (Out of the rows, 64 bytes each and in another order, every tuft in
/// reach was a cache miss: 1.2 ms a set to keep 2,000.)
struct Tuft {
    p: glam::Vec3,
    k: u32,
}

struct CarpetSet {
    levels: Vec<CarpetLevel>,
    cells: HashMap<(i32, i32), Vec<Tuft>>,
    /// mean ground height of each cell, for a true 3D distance test
    cell_y: HashMap<(i32, i32), f32>,
    /// each tuft's matrix; its instance row is this and `tail`
    rows: Vec<[f32; 16]>,
    /// the last four floats of every row: facing, 0, and the tuft mesh's
    /// height range (a copy per tuft was 16 bytes x 3 M on a free roam map)
    tail: [f32; 4],
    /// the rows of the last upload, per level: the memory is used again
    out_rows: std::sync::Mutex<Vec<Vec<f32>>>,
    /// 1: a level was full at the last upload
    full: Shared<u32>,
    last_eye: Shared<Option<glam::Vec3>>,
    /// the lodDistanceScale of the last upload
    last_scale: Shared<f32>,
    /// the view direction of the last upload (cells behind it are skipped)
    last_fwd: Shared<Option<glam::Vec3>>,
    /// beyond this nothing is drawn (the shader has faded it by then)
    reach: f32,
    /// MeshData lodOut (raw metres, x lodDistanceScale at use) and
    /// ditheredLodOut: the tufts fade out over `dlo` metres past it, and
    /// never past the vegetation distance (`veg_far`). 0 = the old reach.
    out: f32,
    dlo: f32,
}

/// EVOVIEW_GRASS_DENSITY=k: no carpet level keeps more than the share k of
/// the tufts (1: the authored MeshLodData densities). By itself it follows the
/// scenery setting with the numbers of the game's Grass Density: Low 0.15,
/// Medium 0.35, High 0.75, Ultra 1.0 (getter FUN_141c911e0, build 20260907).
/// Read at every re-sort: the menu changes the setting (a change of it makes
/// one due, by the LOD scale). A scale given as a number takes the preset at
/// or above it.
pub(crate) fn grass_density() -> f32 {
    let q = crate::envc::var("EVOVIEW_LOD_QUALITY").unwrap_or_default().trim().to_lowercase();
    crate::envc::f32_or("EVOVIEW_GRASS_DENSITY", preset_density(&q)).max(0.0)
}

/// The share of its tufts a level draws. The game gives each tuft one random
/// number, leaves out those above the setting's share as it loads the set
/// (0x141e9f910, the setting read for MeshType 2 alone) and, frame by frame,
/// those above the level's own (0373af10, packedDensityTreshold): the lower of
/// the two counts. ⚠ Not their product: far grass was a third of the game's.
fn level_density(level: f32, kept: f32) -> f32 {
    level.min(kept).clamp(0.0, 1.0)
}

fn preset_density(quality: &str) -> f32 {
    match quality {
        "low" => 0.15,
        "high" => 0.75,
        "ultra" | "static" => 1.0,
        v => match v.parse::<f32>().unwrap_or(1.0) {
            s if s <= 0.5 => 0.15,
            s if s <= 1.0 => 0.35,
            s if s <= 1.25 => 0.75,
            _ => 1.0,
        },
    }
}

/// Draw the grass carpet as far as the game does: each tuft set to its
/// lodOut x lodDistanceScale (120-180 m raw on Imola), capped at the video
/// settings' vegetation distance (300 m on Medium), fading out over
/// ditheredLodOut. EVOVIEW_VEG_FAR=0: the old reach, 1.75 x the last LOD
/// switch (~70-105 m), with the shader's distance fade.
pub fn veg_far() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_VEG_FAR").map_or(true, |v| v != "0"))
}

const CARPET_CELL: f32 = 16.0;
/// a cell's bounding radius: its half diagonal, plus the tufts' height and
/// the ground's rise across it
const CARPET_CELL_R: f32 = 16.0;
/// how far past the view's edge (radians) the carpet is uploaded, so a turn
/// of the head shows no unfilled ground before the next re-upload
const CARPET_CULL_MARGIN: f32 = 0.3;

/// A tuft's stable thinning hash (its instance number scrambled): kept by a
/// level when under that level's density.
fn tuft_hash_bits(k: u32) -> u32 {
    k.wrapping_mul(2654435761) >> 8
}

pub(crate) fn tuft_hash(k: u32) -> f32 {
    tuft_hash_bits(k) as f32 / 16777216.0
}
/// instances per level uploaded at once (nearest first past this)
const CARPET_CAP: u32 = 30_000;

impl CarpetLevel {
    fn new(device: &wgpu::Device, car: &Car, m: &crate::asset::MeshEntry,
           lookup: &dyn Fn(&str) -> usize, cap: u32) -> Option<Self> {
        let pos = car.floats(m.positions);
        let nrm = car.floats(m.normals);
        let uv = car.floats(m.uvs);
        let tan = car.floats(m.tangents);
        let col = car.floats(m.colors);
        let uv1 = car.floats(m.uv1);
        let idx = car.u32s(m.indices);
        let n = m.vertices as usize;
        if n == 0 || idx.is_empty() || pos.len() < n * 3 {
            return None;
        }
        let split = crate::render::track_split();
        let fpv = if split { crate::render::SPLIT_FLOATS } else { crate::render::FLOATS_PER_VERTEX };
        let mut v = vec![0f32; n * fpv];
        let mut e = vec![0f32; n * EXTRA_FLOATS];
        for i in 0..n {
            let o = i * fpv;
            v[o..o + 3].copy_from_slice(&pos[i * 3..i * 3 + 3]);
            if nrm.len() >= n * 3 { v[o + 3..o + 6].copy_from_slice(&nrm[i * 3..i * 3 + 3]); } else { v[o + 4] = 1.0; }
            if uv.len() >= n * 2 { v[o + 6..o + 8].copy_from_slice(&uv[i * 2..i * 2 + 2]); }
            if tan.len() >= n * 4 { v[o + 8..o + 12].copy_from_slice(&tan[i * 4..i * 4 + 4]); }
            let q = i * EXTRA_FLOATS;
            if col.len() >= n * 4 { e[q..q + 4].copy_from_slice(&col[i * 4..i * 4 + 4]); } else { e[q..q + 4].copy_from_slice(&[1.0 / 255.0; 4]); }
            if uv1.len() >= n * 2 { e[q + 4..q + 6].copy_from_slice(&uv1[i * 2..i * 2 + 2]); }
        }
        let draws = m.batches.iter()
            .filter(|b| b.count > 0 && b.start as usize + b.count as usize <= idx.len()) // widened: u32 sum wraps
            .map(|b| (b.start, b.count, lookup(&b.material)))
            .collect();
        let [near, density] = m.lod.unwrap_or([0.0, 1.0]);
        let dlt = m.lod_fade[0];
        Some(CarpetLevel {
            // (a new buffer reads as zeros)
            bones: split.then(|| device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("carpet bones"),
                size: (n * crate::render::BONE_FLOATS * 4) as u64,
                usage: wgpu::BufferUsages::VERTEX,
                mapped_at_creation: false,
            })),
            vertices: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.name), contents: bytemuck::cast_slice(&v), usage: wgpu::BufferUsages::VERTEX,
            }),
            indices: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.name), contents: bytemuck::cast_slice(&idx), usage: wgpu::BufferUsages::INDEX,
            }),
            extra: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.name), contents: bytemuck::cast_slice(&e), usage: wgpu::BufferUsages::VERTEX,
            }),
            instances: device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("carpet instances"),
                size: cap as u64 * 80,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }),
            cap,
            count: Shared::new(0),
            segs: Default::default(),
            runs: Default::default(),
            draws,
            near,
            dlt,
            density,
        })
    }
}

impl CarpetSet {
    /// `levels[0]` carries the instances; the rest are its coarser LODs.
    fn new(device: &wgpu::Device, car: &Car, levels: &[crate::asset::MeshEntry],
           lookup: &dyn Fn(&str) -> usize) -> Option<Self> {
        let m = levels.first()?;
        let cap = CARPET_CAP.min(m.xforms.len() as u32).max(1);
        let lv: Vec<CarpetLevel> = levels.iter()
            .filter_map(|l| CarpetLevel::new(device, car, l, lookup, cap))
            .collect();
        if lv.is_empty() {
            return None;
        }
        let mut cells: HashMap<(i32, i32), Vec<Tuft>> = HashMap::new();
        let mut rows = Vec::with_capacity(m.xforms.len());
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for p in car.floats(m.positions).chunks_exact(3) {
            lo = lo.min(p[1]);
            hi = hi.max(p[1]);
        }
        if lo > hi {
            (lo, hi) = (0.0, 0.0);
        }
        for (k, xf) in m.xforms.iter().enumerate() {
            let key = ((xf[12] / CARPET_CELL).floor() as i32, (xf[14] / CARPET_CELL).floor() as i32);
            cells.entry(key).or_default().push(Tuft { p: glam::Vec3::new(xf[12], xf[13], xf[14]), k: k as u32 });
            rows.push(*xf);
        }
        // each cell in thinning-hash order: a level keeps the tufts with
        // hash < its density, so `update` stops walking a cell at the first
        // tuft no level there can keep (the far cells, at the last level's
        // 4-30 %, cost that fraction of a full walk)
        for v in cells.values_mut() {
            v.sort_by_key(|t| tuft_hash_bits(t.k));
            v.shrink_to_fit();
        }
        // the wind's height falloff (wind_rows does it for scene meshes):
        // without bounds every tuft moved whole, its root sliding
        let tail = [m.facing as f32, 0.0, lo, hi];
        let cell_y: HashMap<(i32, i32), f32> = cells
            .iter()
            .map(|(k, v)| (*k, v.iter().map(|t| t.p.y).sum::<f32>() / v.len().max(1) as f32))
            .collect();
        // the last level is drawn out to 1.75x its switch-in distance
        // (EVOVIEW_VEG_FAR=0, or a tuft mesh with no lodOut)
        let last = lv.last().map_or(40.0, |l| l.near.max(20.0));
        if crate::envc::var_os("EVOVIEW_CARPET_LOG").is_some() {
            let mut top: Vec<(&(i32, i32), usize)> = cells.iter().map(|(k, v)| (k, v.len())).collect();
            top.sort_by(|a, b| b.1.cmp(&a.1));
            println!("CARPET set {} tufts {} level tris {:?} near {:?} density {:?} out {:.0} dlo {:.0}; densest cells (x, y, z, n): {:?}", m.name, m.xforms.len(),
                     lv.iter().map(|l| l.draws.iter().map(|d| d.1 / 3).sum::<u32>()).collect::<Vec<_>>(), lv.iter().map(|l| l.near).collect::<Vec<_>>(), lv.iter().map(|l| l.density).collect::<Vec<_>>(),
                     m.lod_fade[2], m.lod_fade[3],
                     top.iter().take(6).map(|(k, n)| ((k.0 as f32 + 0.5) * CARPET_CELL, cell_y[k], (k.1 as f32 + 0.5) * CARPET_CELL, *n))
                         .collect::<Vec<_>>());
        }
        let (out, dlo) = if veg_far() { (m.lod_fade[2], m.lod_fade[3].max(1.0)) } else { (0.0, 0.0) };
        Some(CarpetSet {
            levels: lv,
            cells,
            cell_y,
            rows,
            tail,
            out_rows: Default::default(),
            full: Shared::new(0),
            last_eye: Shared::new(None),
            last_scale: Shared::new(0.0),
            last_fwd: Shared::new(None),
            reach: last * 1.75,
            out,
            dlo,
        })
    }

    /// Where the tufts end at lodDistanceScale `s`, and the width of their
    /// fade-out before it: the game's lodOut + ditheredLodOut, capped at the
    /// vegetation distance; or the old reach (the shader fades those).
    fn end(&self, s: f32) -> (f32, f32) {
        if self.out > 0.0 {
            let veg = crate::cull::view_distances().vegetation;
            ((self.out * s + self.dlo).min(veg), self.dlo)
        } else {
            (self.reach * s, 0.0)
        }
    }

    /// Does `update` have to re-sort (the eye moved a step, the view
    /// turned or the scale changed)?
    fn due(&self, eye: glam::Vec3, s: f32, view: Option<(glam::Vec3, f32)>) -> bool {
        // Re-sorted every EVOVIEW_CARPET_STEP metres of camera travel: at
        // the old 4 m a tuft's crossfade (2 m / 5 m wide) jumped a whole
        // band in one update, so the grass switched in visible bursts.
        static STEP: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
        let step = *STEP.get_or_init(|| crate::envc::f32_or("EVOVIEW_CARPET_STEP", 1.0));
        let Some(l) = self.last_eye.get() else { return true };
        // the scale within 2 %: a TV camera eases its FOV every frame,
        // and an exact compare re-walked the whole carpet each frame
        let turned = match (view, self.last_fwd.get()) {
            (Some((f, _)), Some(g)) => f.dot(g) < (CARPET_CULL_MARGIN * 0.5).cos(),
            (a, b) => a.is_some() != b.is_some(),
        };
        !(l.distance(eye) < step && (self.last_scale.get() - s).abs() <= 0.02 * s && !turned)
    }

    /// Upload the tufts within reach of `eye`, nearest cells first, each to
    /// the level its distance selects (thinned to that level's density).
    /// `s` is the lodDistanceScale (cull.rs lod_scale): the switch distances
    /// (past the first: carpet_lod_scale) and the reach scale with it, the
    /// dither widths do not (033aa890).
    ///
    /// `view`: the view's forward direction and its half-angle (to the
    /// screen corner, radians). Only cells in that cone, widened by
    /// CARPET_CULL_MARGIN, are uploaded; turning further than half the
    /// margin re-uploads. ⚠ The carpet used to upload every tuft all round
    /// the eye, so ~2/3 of its vertex work was behind the camera.
    /// (Called only when `due`.)
    fn update(&self, queue: &wgpu::Queue, eye: glam::Vec3, max_radius: f32, s: f32,
              view: Option<(glam::Vec3, f32)>) {
        self.last_fwd.set(view.map(|v| v.0));
        self.last_eye.set(Some(eye));
        self.last_scale.set(s);
        let t0 = std::time::Instant::now();
        let (end, fade) = self.end(s);
        // each level's switch-in distance (carpet_lod_scale)
        let sl = carpet_lod_scale(s);
        let mut sw: Vec<f32> = Vec::with_capacity(self.levels.len());
        for (i, l) in self.levels.iter().enumerate() {
            let d = l.near * if i <= 1 { s } else { sl };
            sw.push(d.max(sw.last().copied().unwrap_or(0.0)));
        }
        let radius = end.min(max_radius);
        let fade_from = end - fade;
        let r = (radius / CARPET_CELL).ceil() as i32 + 1;
        let (cx, cz) = ((eye.x / CARPET_CELL).floor() as i32, (eye.z / CARPET_CELL).floor() as i32);
        let mut near: Vec<(f32, &Vec<Tuft>)> = Vec::new();
        for dz in -r..=r {
            for dx in -r..=r {
                if let Some(v) = self.cells.get(&(cx + dx, cz + dz)) {
                    let c = glam::Vec2::new((cx + dx) as f32 + 0.5, (cz + dz) as f32 + 0.5) * CARPET_CELL;
                    // 3D: from a camera high above the track the grass right
                    // under it is still too far to be drawn
                    let dy = eye.y - self.cell_y.get(&(cx + dx, cz + dz)).copied().unwrap_or(eye.y);
                    let d = (c.distance_squared(glam::Vec2::new(eye.x, eye.z)) + dy * dy).sqrt();
                    if d < radius + CARPET_CELL {
                        // in the view cone, widened by the margin and by the
                        // cell's own angular size
                        if let Some((f, half)) = view.filter(|_| d > CARPET_CELL_R) {
                            let dir = (glam::Vec3::new(c.x, eye.y - dy, c.y) - eye) / d;
                            let a = dir.dot(f).clamp(-1.0, 1.0).acos();
                            if a > half + CARPET_CULL_MARGIN + (CARPET_CELL_R / d).asin() {
                                continue;
                            }
                        }
                        near.push((d, v));
                    }
                }
            }
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let nl = self.levels.len();
        // The near cells nearest first; the others by bearing, so what a view
        // sees of them is a run or two of rows. (Nearest first throughout
        // where a level has been full: what is left out is then the farthest.)
        if self.full.get() == 0 {
            let far = near.partition_point(|c| c.0 < CARPET_NEAR);
            near[far..].sort_by_cached_key(|(d, v)| {
                let q = v[0].p - eye;
                (((q.x.atan2(q.z) + std::f32::consts::PI) * 12.0) as u32, (*d * 16.0) as u32)
            });
        }
        let mut segs: Vec<Vec<CarpetSeg>> = vec![Vec::with_capacity(near.len()); nl];
        let mut square: Vec<(u32, &Tuft)> = Vec::new();
        let kept = grass_density();
        let density: Vec<f32> = self.levels.iter().map(|l| level_density(l.density, kept)).collect();
        let mut data = self.out_rows.lock().unwrap_or_else(|e| e.into_inner());
        data.resize_with(nl, Vec::new);
        data.iter_mut().for_each(Vec::clear);
        let mut n = vec![0u32; nl];
        let r2 = radius * radius;
        // (the track editor: not where the map is another one by now)
        let cut = crate::edit::on().then(crate::edit::look::mask).flatten().filter(|m| m.any);
        for (dc, v) in near {
            // the densest level any tuft of this cell can draw at: the levels
            // from the cell's nearest corner out, and the one before for its
            // crossfade (cells are in hash order: stop past it)
            let lo = (dc - CARPET_CELL).max(0.0);
            let first = sw.iter().rposition(|&w| w <= lo).unwrap_or(0).saturating_sub(1);
            let keep = density[first..].iter().copied().fold(0.0f32, f32::max);
            // (a near cell square by square: half of it is often behind)
            square.clear();
            let (cell, quarter) = (dc < CARPET_NEAR, CARPET_CELL / 4.0);
            square.extend(v.iter().take_while(|t| tuft_hash(t.k) < keep).map(|t| {
                let q = |x: f32| (x.rem_euclid(CARPET_CELL) / quarter) as u32;
                (if cell { q(t.p.x) * 4 + q(t.p.z) } else { 0 }, t)
            }));
            if cell {
                square.sort_by_key(|s| s.0);
            }
            let mut at = u32::MAX;
            for &(sq, t) in &square {
                let k = t.k;
                if sq != at {
                    at = sq;
                    for (l, s) in segs.iter_mut().enumerate() {
                        s.push(CarpetSeg { at: n[l], end: n[l], lo: glam::Vec3::splat(f32::MAX), hi: glam::Vec3::splat(f32::MIN) });
                    }
                }
                let d2 = t.p.distance_squared(eye);
                if d2 > r2 || cut.as_ref().is_some_and(|m| m.has(t.p.x, t.p.z)) {
                    continue;
                }
                let row = &self.rows[k as usize];
                let d = d2.sqrt();
                let lvl = sw.iter().rposition(|&w| w <= d).unwrap_or(0);
                // a stable per-tuft hash, so thinning does not flicker
                let h = tuft_hash(k);
                // The game's crossfade (cull.rs Band): the level whose band
                // holds d draws whole; the next one dithers in over the dlt
                // metres before its switch, the previous one out over the dlt
                // after. A tuft the coarser level's density drops fades out
                // instead of vanishing.
                // past lodOut the whole tuft dithers out (cull.rs Band)
                let out_cov = if fade > 0.0 && d > fade_from { (end - d) / fade } else { 1.0 };
                let mut put = |li: usize, cov: f32| {
                    let cov = cov * out_cov;
                    let l = &self.levels[li];
                    if h >= density[li] || n[li] >= l.cap || cov <= 0.0 {
                        return;
                    }
                    let at = data[li].len();
                    data[li].extend_from_slice(row);
                    data[li].extend_from_slice(&self.tail);
                    data[li][at + 3] = 1.0 - (cov.min(1.0) * 63.0).floor() / 63.0;
                    n[li] += 1;
                    if let Some(s) = segs[li].last_mut() {
                        (s.end, s.lo, s.hi) = (n[li], s.lo.min(t.p), s.hi.max(t.p));
                    }
                };
                put(lvl, 1.0);
                if let Some(nx) = self.levels.get(lvl + 1) {
                    if nx.dlt > 0.0 && d >= sw[lvl + 1] - nx.dlt {
                        put(lvl + 1, (d - (sw[lvl + 1] - nx.dlt)) / nx.dlt);
                    }
                }
                let cur = &self.levels[lvl];
                if lvl > 0 && cur.dlt > 0.0 && d < sw[lvl] + cur.dlt {
                    put(lvl - 1, 1.0 - (d - sw[lvl]) / cur.dlt);
                }
            }
        }
        let full = self.levels.iter().zip(&n).any(|(l, &n)| n as f32 >= l.cap as f32 * if self.full.get() > 0 { 0.8 } else { 1.0 });
        self.full.set(full as u32);
        for ((i, l), s) in self.levels.iter().enumerate().zip(segs) {
            *l.segs.lock().unwrap_or_else(|e| e.into_inner()) = s;
            if n[i] > 0 {
                queue.write_buffer(&l.instances, 0, bytemuck::cast_slice(&data[i]));
            }
            l.count.set(n[i]);
        }
        if crate::bench::held() && crate::envc::var_os("EVOVIEW_TRI_DUMP").is_some() {
            println!("TRIC {:?} runs {:?} tris {:?}", n, self.levels.iter().map(|l| l.runs.lock().map_or((0, 0), |r| (r.len(), r.iter().map(|r| r.1 - r.0).sum()))).collect::<Vec<_>>(), self.levels.iter().map(|l| l.draws.iter().map(|d| d.1 / 3).sum::<u32>()).collect::<Vec<_>>());
        }
        // EVOVIEW_CARPET_LOG=1: each re-sort's reach and tufts per level
        if crate::envc::var_os("EVOVIEW_CARPET_LOG").is_some() {
            println!("CARPET update end {end:.0} m fade {fade:.0} levels {:?} caps {:?} {:.2} ms",
                     n, self.levels.iter().map(|l| l.cap).collect::<Vec<_>>(), t0.elapsed().as_secs_f64() * 1e3);
        }
    }
}

/// The grass carpet's lodDistanceScale: the props' (cull.rs lod_scale, the
/// game's preset / fov term), or 1 with EVOVIEW_CARPET_SCALE=0 (the
/// carpet's raw distances, as before).
fn carpet_scale(view_proj: glam::Mat4) -> f32 {
    if crate::envc::var("EVOVIEW_CARPET_SCALE").map_or(false, |v| v == "0") {
        return 1.0;
    }
    let fy = view_proj.row(1).truncate().length().max(1e-6);
    crate::cull::lod_scale(Some(2.0 * (1.0 / fy).atan()))
}

/// The grass carpet's two pipelines in the main view: its depth from the
/// alpha alone (fs_carpet_pre; under MSAA with alpha-to-coverage), then
/// shade() at depth Equal with no discard (NO_DISCARD), so every pixel is
/// shaded once. In one pass with the other cutouts, the discards put the
/// depth test after the fragment stage and every blade layer was shaded in
/// full: standing on Imola's verge at 3440x1440 its vegetation scenes cost
/// +8.0 ms (MSAA), +3.9 ms with the cutouts' own prepass (no MSAA), nearly
/// all of it in shade(); now +2.3-2.9 / +2.1 ms (with carpet_lod_scale), most of
/// it the depth pass's blade triangles. EVOVIEW_CARPET_PREPASS=0: as before.
struct CarpetPipes {
    depth: wgpu::RenderPipeline,
    shade: wgpu::RenderPipeline,
}

/// EVOVIEW_CARPET_PREPASS=0: the carpet drawn as the other cutouts, as before.
fn carpet_prepass() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_CARPET_PREPASS").map_or(true, |v| v != "0"))
}

/// The scale of the carpet's LOD switches past the first (and of all those of
/// grass drawn as props: cull.rs), for
/// lodDistanceScale `s`: the LOD preset's, without the field-of-view term
/// (those switches as the game makes them at a vertical fov of 80 deg or
/// more). The first switch (the full tuft to LOD1, where the density first
/// drops) and the reach (lodOut) keep the full scale. A tuft's blades are
/// single thin triangles and their count is the carpet's cost: at a 45 deg
/// view the fov term held the 105-blade LOD1 out to 35 m instead of 20 m,
/// ~1 ms at 3440x1440 standing on Imola's verge, for a mid-distance verge
/// that looks the same. EVOVIEW_GRASS_LOD=game: the full scale; =<k>: k x
/// the preset.
pub(crate) fn carpet_lod_scale(s: f32) -> f32 {
    static K: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
    let k = *K.get_or_init(|| match crate::envc::var("EVOVIEW_GRASS_LOD").ok().as_deref() {
        Some("game") => None,
        Some(v) => Some(v.parse().unwrap_or(1.0)),
        None => Some(1.0),
    });
    k.map_or(s, |k| k * crate::cull::lod_scale(None).min(s))
}

/// EVOVIEW_CUT_PREPASS=0: the main view's cutouts in one pass, as before;
/// 2: the second step at plain depth Equal, the last fragment winning a
/// depth tie (see `cut_pre`).
fn cut_prepass() -> u8 {
    static ON: std::sync::OnceLock<u8> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_CUT_PREPASS").ok().and_then(|v| v.parse().ok()).unwrap_or(1))
}

/// Where the game's mirrors and reflections have shadows: the first cascade
/// of its main view, as world -> -1..1. That is the cube, along the light,
/// round the ball about what the camera sees up to 51.45 m (Csm[0] of two
/// frame captures and of the frames read beside the reference pictures).
fn near_shadow_box(eye: [f32; 4], view_proj: [[f32; 4]; 4], to_sun: glam::Vec3) -> glam::Mat4 {
    const SPLIT: f32 = 51.4494;
    const MID: f32 = (0.1 + SPLIT) * 0.5;
    let vp = glam::Mat4::from_cols_array_2d(&view_proj);
    let ahead = vp.row(3).truncate().normalize_or_zero();
    let corner = glam::Vec2::new(vp.row(0).truncate().length(), vp.row(1).truncate().length()).max(glam::Vec2::splat(1e-3)).recip().length();
    let r = (SPLIT - MID).hypot(SPLIT * corner);
    let up = if to_sun.y.abs() > 0.95 { glam::Vec3::Z } else { glam::Vec3::Y };
    glam::Mat4::from_scale(glam::Vec3::splat(1.0 / r))
        * glam::Mat4::look_at_rh(glam::Vec3::ZERO, -to_sun, up)
        * glam::Mat4::from_translation(-(glam::Vec3::new(eye[0], eye[1], eye[2]) + ahead * MID))
}

impl TrackRender {
    /// Build the track pipeline and the owned materials. Returns None when the
    /// scene has no track materials (a car on its own).
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        car: &Car,
        format: wgpu::TextureFormat,
        samples: u32,
        shadow_view: &wgpu::TextureView,
        hero_shadow: &wgpu::TextureView,
        lamp_shadows: &wgpu::TextureView,
        shadow_samp: &wgpu::Sampler,
        lut_view: &wgpu::TextureView,
        materials: &crate::material::Materials,
        clouds: &crate::clouds::CloudGpu,
        car_cube: Option<&wgpu::TextureView>,
    ) -> Option<Self> {
        // (asked once: this also runs on a thread of its own while the editor starts)
        let editing = crate::edit::on();
        if crate::envc::var("EVOVIEW_OLD_TRACK").is_ok() {
            return None;
        }
        // The track loader's materials come first (a replay scene merges the
        // track before any car), so ownership is just an index range.
        let n_track = owned_material_count(car);
        let owned: Vec<bool> = (0..car.materials.len()).map(|i| i < n_track).collect();
        if !owned.iter().any(|x| *x) {
            return None;
        }
        let t0 = std::time::Instant::now();
        let tex_entry = |binding: u32, dim: wgpu::TextureViewDimension| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: dim,
                multisampled: false,
            },
            count: None,
        };
        let storage_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: true },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let frame_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("track frame bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                tex_entry(1, wgpu::TextureViewDimension::D3),
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                    count: None,
                },
                // the lead's grading LUT (grade.rs), so tracks and cars grade alike
                tex_entry(5, wgpu::TextureViewDimension::D3),
                // pigment map (ground colour for grass cards)
                tex_entry(6, wgpu::TextureViewDimension::D2),
                // the track's lamps: lamps, grid cells, cell index lists
                storage_entry(7),
                storage_entry(8),
                storage_entry(9),
                // cloud noise (64 slices) + a repeating sampler
                tex_entry(10, wgpu::TextureViewDimension::D2Array),
                // cirrus layer
                tex_entry(12, wgpu::TextureViewDimension::D2),
                // weather map
                tex_entry(13, wgpu::TextureViewDimension::D2),
                // the cloud shadow map (cloud_map_pass)
                tex_entry(15, wgpu::TextureViewDimension::D2),
                // the dry line (rain::dry_map)
                tex_entry(16, wgpu::TextureViewDimension::D2),
                // the sky panorama (sky_pano_pass): clear sky, cloud deck
                tex_entry(17, wgpu::TextureViewDimension::D2),
                tex_entry(18, wgpu::TextureViewDimension::D2),
                wgpu::BindGroupLayoutEntry {
                    binding: 11,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                // animated props' bones (TrackAnim)
                wgpu::BindGroupLayoutEntry {
                    binding: 14,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                // the driven car's hero shadow map (render.rs hero_shadow_target)
                wgpu::BindGroupLayoutEntry {
                    binding: 19,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                // the local reflection probes (boxprobe.rs)
                tex_entry(20, wgpu::TextureViewDimension::CubeArray),
                storage_entry(21),
                // the tracks' decals (decals.rs)
                tex_entry(22, wgpu::TextureViewDimension::D2Array),
                storage_entry(23),
                // the hills in the sun's way (hills.rs)
                storage_entry(24),
                // the cube round the driven car (probe.rs)
                tex_entry(25, wgpu::TextureViewDimension::Cube),
                // the game's table of what a surface mirrors
                tex_entry(26, wgpu::TextureViewDimension::D2),
                // the sky as surfaces mirror it (skycube.rs)
                tex_entry(27, wgpu::TextureViewDimension::Cube),
                // the rubber on the road and its water (dyntrack.rs)
                tex_entry(28, wgpu::TextureViewDimension::D2),
                // the lamps' shadow maps (lampshadow.rs)
                wgpu::BindGroupLayoutEntry {
                    binding: 29,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
            ],
        });
        let anim = car.track_env.as_ref().and_then(|e| e.anim.clone());
        let bone_buf = {
            // EVOVIEW_TRACK_ANIM_T: the time a still shot is posed at
            let t0 = crate::envc::var("EVOVIEW_TRACK_ANIM_T").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
            let p = anim.as_ref().map_or(vec![crate::load::IDENTITY], |a| a.pose(t0));
            wgpu::util::DeviceExt::create_buffer_init(device, &wgpu::util::BufferInitDescriptor {
                label: Some("track bones"),
                contents: bytemuck::cast_slice(&p),
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC,
            })
        };
        let prev_bone_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track bones, last frame"),
            size: bone_buf.size(),
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut mat_entries = vec![
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
        ];
        for b in 2..=19 {
            mat_entries.push(tex_entry(b, wgpu::TextureViewDimension::D2));
        }
        crate::perf::vram_note("track: bones");
        let mat_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("track material bgl"),
            entries: &mat_entries,
        });

        // ---- irradiance atlas ----
        let env = car.track_env.as_deref();
        let (box_view, box_buf, boxes) = crate::boxprobe::BoxProbes::upload(env.map(|e| &e.boxes), device, queue);
        let hills = env.and_then(|e| e.collision.as_ref()).and_then(|c| c.terrain.as_ref()).and_then(|t| t.drawn.clone()).and_then(crate::hills::Hills::new);
        let hills_buf = crate::hills::buffer(device, hills.is_some());
        let (decal_view, decal_buf) = crate::decals::upload(env.and_then(|e| e.decals.as_ref()), device, queue);
        let (iv_view, iv_origin, iv_elev) = match env.and_then(|e| e.iv.as_ref()) {
            Some(iv) => {
                let size = wgpu::Extent3d {
                    width: iv.nx * 16,
                    height: 24,
                    depth_or_array_layers: iv.nz * 16,
                };
                let tex = device.create_texture_with_data(
                    queue,
                    &wgpu::TextureDescriptor {
                        label: Some("irradiance atlas"),
                        size,
                        mip_level_count: 1,
                        sample_count: 1,
                        dimension: wgpu::TextureDimension::D3,
                        format: wgpu::TextureFormat::Rgba16Float,
                        usage: wgpu::TextureUsages::TEXTURE_BINDING,
                        view_formats: &[],
                    },
                    Default::default(),
                    bytemuck::cast_slice(&iv.texels),
                );
                let wm = iv.nx as f32 * 16.0 * iv.interval;
                let dm = iv.nz as f32 * 16.0 * iv.interval;
                (
                    tex.create_view(&Default::default()),
                    [iv.origin[0], iv.origin[1], 1.0 / wm, 1.0 / dm],
                    {
                        let h = probe_read_heights(iv.elev);
                        [h[0], h[1], h[2], 1.0]
                    },
                )
            }
            None => {
                let tex = device.create_texture_with_data(
                    queue,
                    &wgpu::TextureDescriptor {
                        label: Some("irradiance none"),
                        size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
                        mip_level_count: 1,
                        sample_count: 1,
                        dimension: wgpu::TextureDimension::D3,
                        format: wgpu::TextureFormat::Rgba16Float,
                        usage: wgpu::TextureUsages::TEXTURE_BINDING,
                        view_formats: &[],
                    },
                    Default::default(),
                    bytemuck::cast_slice(&[0u16; 4]),
                );
                (tex.create_view(&Default::default()), [0.0; 4], [1.5, 5.5, 13.5, 0.0])
            }
        };
        crate::perf::vram_note("track: irradiance");
        let clamp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("track clamp"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let pig_view = env
            .and_then(|e| e.pigment_tex)
            .and_then(|i| crate::material::upload(device, queue, car, i, true));
        let pigment = match (env, pig_view.is_some()) {
            (Some(e), true) if e.pigment_tile.is_some() => e.pigment_tile.map_or([0.0; 4], |t| [0.0, 0.0, -t[0], -t[1]]),
            (Some(e), true) => [e.pigment_rect[0], e.pigment_rect[1],
                                1.0 / e.pigment_rect[2], 1.0 / e.pigment_rect[3]],
            _ => [0.0; 4],
        };
        let pig_view = pig_view.unwrap_or_else(|| crate::material::solid(device, queue, [128, 128, 128, 255]));
        let frame_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        // ---- clouds (shared with the car pipeline, clouds.rs) ----
        let (cloud_view, cirrus_view, weather_view, cloud_samp) =
            (&clouds.noise, &clouds.cirrus, &clouds.weather, &clouds.samp);

        // ---- lamps ----
        let grid = env.and_then(|e| lamp_grid(&e.lights));
        let storage = |label: &str, bytes: &[u8]| device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some(label),
            contents: bytes,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        });
        let lamp_list = grid.as_ref().map_or(Vec::new(), |g| g.lamps.clone());
        let (lamp_buf, cell_buf, index_buf, lamp_rect, lamp_info) = match &grid {
            Some(g) => (
                storage("track lamps", bytemuck::cast_slice(&g.lamps)),
                storage("track lamp cells", bytemuck::cast_slice(&g.cells)),
                storage("track lamp index", bytemuck::cast_slice(&g.index)),
                g.rect,
                [g.nz as f32, g.lamps.len() as f32],
            ),
            None => (storage("track lamps", &[0u8; 64]), storage("track lamp cells", &[0u8; 8]),
                     storage("track lamp index", &[0u8; 4]), [0.0; 4], [0.0; 2]),
        };
        // (a map being edited: room for the lamps still to be put down)
        let (lamp_buf, cell_buf, index_buf) = if editing { crate::edit::gpu::lamp_room(device) } else { (lamp_buf, cell_buf, index_buf) };
        // (the editor takes it below)
        let mut lamp_buf = Some(lamp_buf);
        crate::perf::vram_note("track: lamps + storage");
        let pano = SkyPano::new(device);
        let cmap_view = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("cloud shadow map"),
            size: wgpu::Extent3d { width: CMAP_DIM, height: CMAP_DIM, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::R16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        }).create_view(&Default::default());
        // the game's clouds and their shadow, or stand-ins for the old sky
        let none = crate::material::solid(device, queue, [0, 0, 0, 0]);
        let (cloud_map, shade_map) = clouds.game.as_ref().map_or((&none, &cmap_view), |g| (&g.shown, &g.shadow));
        let clear_sky = clouds.game.as_ref().map(|g| g.clear_sky(device, &pano.sky_hist));
        let sky_cube = crate::skycube::texture(device);
        let dry_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("track dry line"),
            size: wgpu::Extent3d { width: crate::rain::DRY_DIM as u32, height: crate::rain::DRY_DIM as u32, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::R8Unorm,
            usage: wgpu::TextureUsages::COPY_DST | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let dry_view = dry_tex.create_view(&Default::default());
        let surface = env.and_then(|e| e.surface.as_ref()).filter(|g| g.height() as u32 <= device.limits().max_texture_dimension_2d);
        crate::dyntrack::set_live(surface.cloned());
        let surface_at = surface.map_or([0.0; 3], |g| [g.min[0], g.min[1], 1.0 / g.tile]);
        let ground_view = surface.map_or_else(|| crate::material::solid(device, queue, [0, 0, 0, 0]), |g| {
            wgpu::util::DeviceExt::create_texture_with_data(device, queue, &wgpu::TextureDescriptor {
                label: Some("track surface"),
                size: wgpu::Extent3d { width: crate::dyntrack::WIDTH as u32, height: g.height() as u32, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rg8Unorm,
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            }, wgpu::util::TextureDataOrder::LayerMajor, &g.texels).create_view(&Default::default())
        });
        let frame_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("track frame bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: frame_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&iv_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&clamp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(shadow_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(shadow_samp) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lut_view) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&pig_view) },
                wgpu::BindGroupEntry { binding: 7, resource: lamp_buf.as_ref().unwrap().as_entire_binding() },
                wgpu::BindGroupEntry { binding: 8, resource: cell_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 9, resource: index_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(cloud_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(cloud_samp) },
                wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(cirrus_view) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(weather_view) },
                wgpu::BindGroupEntry { binding: 14, resource: bone_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(shade_map) },
                wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dry_view) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&pano.sky_hist) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(cloud_map) },
                wgpu::BindGroupEntry { binding: 19, resource: wgpu::BindingResource::TextureView(hero_shadow) },
                wgpu::BindGroupEntry { binding: 20, resource: wgpu::BindingResource::TextureView(&box_view) },
                wgpu::BindGroupEntry { binding: 21, resource: box_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 22, resource: wgpu::BindingResource::TextureView(&decal_view) },
                wgpu::BindGroupEntry { binding: 23, resource: decal_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 24, resource: hills_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 25, resource: wgpu::BindingResource::TextureView(car_cube.unwrap_or(&materials.env_view)) },
                wgpu::BindGroupEntry { binding: 26, resource: wgpu::BindingResource::TextureView(&materials.brdf_view) },
                wgpu::BindGroupEntry { binding: 27, resource: wgpu::BindingResource::TextureView(&sky_cube.1) },
                wgpu::BindGroupEntry { binding: 28, resource: wgpu::BindingResource::TextureView(&ground_view) },
                wgpu::BindGroupEntry { binding: 29, resource: wgpu::BindingResource::TextureView(lamp_shadows) },
            ],
        });
        // the car's mirrors (render.rs): the same frame, another camera
        let mirror_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track mirror frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mirror_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("track mirror frame bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: mirror_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&iv_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&clamp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(shadow_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(shadow_samp) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lut_view) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&pig_view) },
                wgpu::BindGroupEntry { binding: 7, resource: lamp_buf.as_ref().unwrap().as_entire_binding() },
                wgpu::BindGroupEntry { binding: 8, resource: cell_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 9, resource: index_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(cloud_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(cloud_samp) },
                wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(cirrus_view) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(weather_view) },
                wgpu::BindGroupEntry { binding: 14, resource: bone_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(shade_map) },
                wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dry_view) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&pano.sky_hist) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(cloud_map) },
                wgpu::BindGroupEntry { binding: 19, resource: wgpu::BindingResource::TextureView(hero_shadow) },
                wgpu::BindGroupEntry { binding: 20, resource: wgpu::BindingResource::TextureView(&box_view) },
                wgpu::BindGroupEntry { binding: 21, resource: box_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 22, resource: wgpu::BindingResource::TextureView(&decal_view) },
                wgpu::BindGroupEntry { binding: 23, resource: decal_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 24, resource: hills_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 25, resource: wgpu::BindingResource::TextureView(&materials.env_view) },
                wgpu::BindGroupEntry { binding: 26, resource: wgpu::BindingResource::TextureView(&materials.brdf_view) },
                wgpu::BindGroupEntry { binding: 27, resource: wgpu::BindingResource::TextureView(&sky_cube.1) },
                wgpu::BindGroupEntry { binding: 28, resource: wgpu::BindingResource::TextureView(&ground_view) },
                wgpu::BindGroupEntry { binding: 29, resource: wgpu::BindingResource::TextureView(lamp_shadows) },
            ],
        });

        // the car's reflection probe (probe.rs): the same again
        let probe_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track probe frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let probe_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("track probe frame bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: probe_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&iv_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&clamp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(shadow_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(shadow_samp) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lut_view) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&pig_view) },
                wgpu::BindGroupEntry { binding: 7, resource: lamp_buf.as_ref().unwrap().as_entire_binding() },
                wgpu::BindGroupEntry { binding: 8, resource: cell_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 9, resource: index_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(cloud_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(cloud_samp) },
                wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(cirrus_view) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(weather_view) },
                wgpu::BindGroupEntry { binding: 14, resource: bone_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(shade_map) },
                wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dry_view) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&pano.sky_hist) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(cloud_map) },
                wgpu::BindGroupEntry { binding: 19, resource: wgpu::BindingResource::TextureView(hero_shadow) },
                wgpu::BindGroupEntry { binding: 20, resource: wgpu::BindingResource::TextureView(&box_view) },
                wgpu::BindGroupEntry { binding: 21, resource: box_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 22, resource: wgpu::BindingResource::TextureView(&decal_view) },
                wgpu::BindGroupEntry { binding: 23, resource: decal_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 24, resource: hills_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 25, resource: wgpu::BindingResource::TextureView(&materials.env_view) },
                wgpu::BindGroupEntry { binding: 26, resource: wgpu::BindingResource::TextureView(&materials.brdf_view) },
                wgpu::BindGroupEntry { binding: 27, resource: wgpu::BindingResource::TextureView(&sky_cube.1) },
                wgpu::BindGroupEntry { binding: 28, resource: wgpu::BindingResource::TextureView(&ground_view) },
                wgpu::BindGroupEntry { binding: 29, resource: wgpu::BindingResource::TextureView(lamp_shadows) },
            ],
        });

        // the rear-view camera screen (mirrors.rs): every frame, its own camera
        let rear_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track rear camera frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let rear_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("track rear camera frame bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: rear_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&iv_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&clamp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(shadow_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(shadow_samp) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lut_view) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&pig_view) },
                wgpu::BindGroupEntry { binding: 7, resource: lamp_buf.as_ref().unwrap().as_entire_binding() },
                wgpu::BindGroupEntry { binding: 8, resource: cell_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 9, resource: index_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(cloud_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(cloud_samp) },
                wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(cirrus_view) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(weather_view) },
                wgpu::BindGroupEntry { binding: 14, resource: bone_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(shade_map) },
                wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dry_view) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&pano.sky_hist) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(cloud_map) },
                wgpu::BindGroupEntry { binding: 19, resource: wgpu::BindingResource::TextureView(hero_shadow) },
                wgpu::BindGroupEntry { binding: 20, resource: wgpu::BindingResource::TextureView(&box_view) },
                wgpu::BindGroupEntry { binding: 21, resource: box_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 22, resource: wgpu::BindingResource::TextureView(&decal_view) },
                wgpu::BindGroupEntry { binding: 23, resource: decal_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 24, resource: hills_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 25, resource: wgpu::BindingResource::TextureView(&materials.env_view) },
                wgpu::BindGroupEntry { binding: 26, resource: wgpu::BindingResource::TextureView(&materials.brdf_view) },
                wgpu::BindGroupEntry { binding: 27, resource: wgpu::BindingResource::TextureView(&sky_cube.1) },
                wgpu::BindGroupEntry { binding: 28, resource: wgpu::BindingResource::TextureView(&ground_view) },
                wgpu::BindGroupEntry { binding: 29, resource: wgpu::BindingResource::TextureView(lamp_shadows) },
            ],
        });

        let shadow_standin = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("track shadow stand-in"),
            size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        }).create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            ..Default::default()
        });
        // (and for the hero map, which a shadow pass writes too)
        let hero_standin = crate::render::hero_shadow_target(device, 1);
        let shadow_bufs: [wgpu::Buffer; SHADOW_CAMS] = std::array::from_fn(|_| device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track shadow frame"),
            size: std::mem::size_of::<FrameUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        }));
        let shadow_bgs: [wgpu::BindGroup; SHADOW_CAMS] = std::array::from_fn(|i| device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("track shadow frame bg"),
            layout: &frame_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: shadow_bufs[i].as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&iv_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&clamp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&shadow_standin) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(shadow_samp) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lut_view) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&pig_view) },
                wgpu::BindGroupEntry { binding: 7, resource: lamp_buf.as_ref().unwrap().as_entire_binding() },
                wgpu::BindGroupEntry { binding: 8, resource: cell_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 9, resource: index_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(cloud_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(cloud_samp) },
                wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(cirrus_view) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(weather_view) },
                wgpu::BindGroupEntry { binding: 14, resource: bone_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(shade_map) },
                wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dry_view) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&pano.sky_hist) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(cloud_map) },
                wgpu::BindGroupEntry { binding: 19, resource: wgpu::BindingResource::TextureView(&hero_standin) },
                wgpu::BindGroupEntry { binding: 20, resource: wgpu::BindingResource::TextureView(&box_view) },
                wgpu::BindGroupEntry { binding: 21, resource: box_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 22, resource: wgpu::BindingResource::TextureView(&decal_view) },
                wgpu::BindGroupEntry { binding: 23, resource: decal_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 24, resource: hills_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 25, resource: wgpu::BindingResource::TextureView(&materials.env_view) },
                wgpu::BindGroupEntry { binding: 26, resource: wgpu::BindingResource::TextureView(&materials.brdf_view) },
                wgpu::BindGroupEntry { binding: 27, resource: wgpu::BindingResource::TextureView(&sky_cube.1) },
                wgpu::BindGroupEntry { binding: 28, resource: wgpu::BindingResource::TextureView(&ground_view) },
                wgpu::BindGroupEntry { binding: 29, resource: wgpu::BindingResource::TextureView(&shadow_standin) },
            ],
        }));

        // The materials (their textures' upload) here, the pipelines beside
        // them on a thread: neither needs the other.
        let make_mats = || {
        // ---- materials ----
        let [wrap, wrap_ac1] = [false, true].map(|ac1| device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("track wrap"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            anisotropy_clamp: crate::taa::anisotropy(ac1),
            ..Default::default()
        }));
        let white = crate::material::solid(device, queue, [255, 255, 255, 255]);
        let flat = crate::material::solid(device, queue, [128, 128, 255, 255]);
        let black = crate::material::solid(device, queue, [0, 0, 0, 255]);
        // ⚠ One upload per TEXTURE, not per material: the same grass tile is
        // named by a dozen terrain materials.
        crate::perf::vram_note("track: frame/env buffers");
        // The shared texture cache Materials::build filled (material::TexCache):
        // one GPU copy per (texture, sRGB), whoever binds it.
        let rough_means: std::cell::RefCell<HashMap<usize, Option<f32>>> = Default::default();
        let mut n_get = std::collections::HashSet::new();
        let mut get = |i: Option<usize>, srgb: bool| -> Option<std::sync::Arc<wgpu::TextureView>> {
            let i = i?;
            n_get.insert((i, srgb));
            let v = materials.textures.get(device, queue, car, i, srgb);
            // the last use of its bytes, if no other colour space of it can
            // be asked for (only its mean may be: mean_r)
            if crate::material::first_load() && crate::material::one_space(car, i) {
                rough_means.borrow_mut().entry(i).or_insert_with(|| crate::material::mean_r(car, i));
                car.free(car.textures.get(i).map(|t| t.data));
            }
            v
        };
        // which materials does a grass-ish mesh use
        let mut grass_mats: std::collections::HashSet<String> = Default::default();
        let carpet_meshes: Vec<&crate::asset::MeshEntry> =
            env.map_or(Vec::new(), |e| e.carpet.iter().flatten().collect());
        for mesh in car.meshes.iter().chain(carpet_meshes.iter().copied()) {
            if !mesh.xforms.is_empty() && grass_mesh_name(&mesh.name) {
                for b in &mesh.batches {
                    grass_mats.insert(mat_key(&b.material));
                }
            }
        }
        let mut mats: Vec<Option<TrackMat>> = Vec::with_capacity(car.materials.len());
        let mut n_splat = 0;
        for (mi, m) in car.materials.iter().enumerate() {
            if !owned[mi] {
                mats.push(None);
                continue;
            }
            let sl = |names: &[&str]| m.slot(names);
            let slots = Slots {
                base: sl(&["Base_BaseColorMap", "BaseColorMap", "txDiffuse", "DiffuseMap", "AlbedoMap"]),
                base_n: sl(&["Base_NormalMap", "NormalMap", "txNormal"]),
                base_r: sl(&["Base_RoughnessMap", "RoughnessMap", "txRoughness"]),
                splat: sl(&["SpatMap", "SplatMap"]),
                red: sl(&["Red_BaseColorMap"]),
                red_n: sl(&["Red_NormalMap"]),
                green: sl(&["Green_BaseColorMap"]),
                green_n: sl(&["Green_NormalMap"]),
                blue: sl(&["Blue_BaseColorMap"]),
                blue_n: sl(&["Blue_NormalMap"]),
                detail: sl(&["txDetail", "Detail_BaseColorMap", "DetailMap"]),
                opacity: sl(&["Base_OpacityMap", "OpacityMap", "txOpacity"]),
                base_is_road_fallback: false,
                base_alpha: false,
                base_is_tx: false,
                red_rg: false,
                dt: false,
            };
            let mut slots = slots;
            // the road shader's own maps (lift of DynamicTrack, road/lift_036c4720)
            let is_dt = m.shader.as_deref().map_or(false, |s| s.eq_ignore_ascii_case("DynamicTrack"));
            if is_dt {
                if let (Some(bm), Some(dm)) = (m.slot(&["Base_BaseMap"]), m.slot(&["Detail_Map"])) {
                    slots.base = Some(bm);
                    slots.detail = Some(dm);
                    slots.red = m.slot(&["Variation_Map"]);
                    slots.red_rg = slots.red.and_then(|i| car.textures.get(i)).map_or(false, |t| t.format != "bc4");
                    slots.red_n = m.slot(&["Detail_NormalMap"]);
                    slots.base_n = None;
                    slots.base_r = None;
                    slots.splat = None;
                    slots.green = None;
                    slots.green_n = None;
                    slots.blue = None;
                    slots.blue_n = None;
                    slots.dt = true;
                }
            }
            // the game samples a layer map only under its Has*Map flag (and a
            // layer only when enabled); inherited materials keep the parent's
            // map bound even where the child switched it off (whiteline's
            // Red_BaseColorMap is the parent asphalt, Red_HasBaseColorMap=0)
            if !slots.dt {
                let off = |n: &str| m.params.get(n).map_or(false, |v| *v == 0.0);
                if off("Base_HasBaseColorMap") && m.slot(&["Base_BaseColorMap"]).is_some() && slots.base == m.slot(&["Base_BaseColorMap"]) {
                    slots.base = None;
                }
                // (nor an older shader's in its place: the layered ones read
                // the Base_ names alone - Imola's tower had a photograph of
                // the paddock in its windows)
                let sh = m.shader.as_deref().unwrap_or("").to_lowercase();
                if (uber_family(&sh) || sh == "fence") && off("Base_HasBaseColorMap") && !m.params.contains_key("ac1") {
                    // (the wire round the stones at Brands Hatch: a colour of
                    // its own, its holes in the map's alpha all the same)
                    let cut = m.params.get("__blend").map_or(false, |b| matches!(*b as i32, 1 | 4));
                    slots.base = m.slot(&["Base_BaseColorMap"]).filter(|_| cut && m.params.get("Base_HasOpacityMap").map_or(true, |v| *v == 0.0));
                    slots.base_alpha = slots.base.is_some();
                }
                if off("Base_HasNormalMap") && slots.base_n == m.slot(&["Base_NormalMap"]) {
                    slots.base_n = None;
                }
                if off("Base_HasRoughnessMap") && slots.base_r == m.slot(&["Base_RoughnessMap"]) {
                    slots.base_r = None;
                }
                if unused_opacity(m, slots.opacity) {
                    slots.opacity = None;
                }
                for (l, c, n) in [("Red", &mut slots.red, &mut slots.red_n),
                                  ("Green", &mut slots.green, &mut slots.green_n),
                                  ("Blue", &mut slots.blue, &mut slots.blue_n)] {
                    if off(&format!("{l}_HasBaseColorMap")) || off(&format!("{l}_Enable")) {
                        *c = None;
                    }
                    if off(&format!("{l}_HasNormalMap")) || off(&format!("{l}_Enable")) {
                        *n = None;
                    }
                }
            }
            if is_flipbook(m) {
                let has = |f: &str, t: &[&str]| if m.params.get(f).map_or(false, |v| *v > 0.5) { m.slot(t) } else { None };
                slots = Slots {
                    base: has("HasBaseColorMap", &["txDiffuse"]),
                    base_n: has("HasNormalMap", &["NormalMap"]),
                    base_r: has("HasRoughnessMap", &["RoughnessMap"]),
                    splat: None, red: None, red_n: None, green: None, green_n: None, blue: None, blue_n: None, detail: None,
                    opacity: has("HasOpacityMap", &["OpacityMap"]),
                    ..slots
                };
            }
            let shader_l = m.shader.as_deref().unwrap_or("").to_lowercase();
            let _ = &shader_l;
            slots.base_is_road_fallback = slots.base
                .and_then(|i| car.textures.get(i))
                .map_or(false, |t| t.name.to_lowercase().starts_with("track_base_albedo"));
            // grass-card treatment (cutout, pigment tint, distance fade) is for
            // the Grass / Subsurface card shaders only: Spa's ground
            // (grass.material, UberBiplanar) is also placed by an instanced
            // grass-named mesh, and as a card it was alpha-tested into holes
            // that showed the sky
            let grass = grass_mats.contains(&mat_key(if m.path.is_empty() { &m.file } else { &m.path }))
                && !m.shader.as_deref().unwrap_or("").to_lowercase().starts_with("uber");
            // the Grass shader's subsurface colour map rides in the unused
            // blue layer slot (track.wgsl grass_sss)
            let mut slots = slots;
            let sss_shader = m.shader.as_deref().map_or(false, plant_shader);
            if sss_shader && slots.splat.is_none() && slots.blue.is_none()
                && m.params.get("HasSubsurfaceColorMap").map_or(false, |v| *v > 0.5) {
                slots.blue = m.slot(&["SubsurfaceColorMap"]);
            }
            if crate::envc::var("EVOVIEW_MAT_PARAMS").map_or(false, |f| m.file.contains(f.as_str())) {
                let nm = |s: Option<usize>| s.and_then(|i| car.textures.get(i)).map_or("-".to_string(), |t| t.name.clone());
                eprintln!("MATSLOTS {} base={} base_n={} base_r={} splat={} red={} red_n={} green={} green_n={} blue={} blue_n={} detail={} opacity={}",
                          m.file, nm(slots.base), nm(slots.base_n), nm(slots.base_r), nm(slots.splat), nm(slots.red), nm(slots.red_n),
                          nm(slots.green), nm(slots.green_n), nm(slots.blue), nm(slots.blue_n), nm(slots.detail), nm(slots.opacity));
            }
            if crate::envc::var("EVOVIEW_MAT_PARAMS").map_or(false, |f| m.file.contains(f.as_str())) {
                let mut l: Vec<String> = m.slots.iter().map(|(k, i)| format!("{k}={} {:?}", car.textures.get(*i).map_or("-", |t| t.name.as_str()), crate::material::mean_r(car, *i))).collect();
                l.sort();
                eprintln!("MATMEANS {} :: {}", m.file, l.join(" | "));
            }
            let (mut u, blend) = TrackMatUniform::from_entry(m, &slots, grass);
            // AO map. Uber / UberBiplanar (lift 034e5ce0): Base_AmbientOcclusion
            // x Base_AmbientOcclusionMap.r under Base_HasAmbientOcclusionMap -
            // their top-level AmbientOcclusionMap is not read (the scene's
            // ambientOcclusionMapIndex is the SSAO buffer). StaticRoad and
            // Fence are the same family. Subsurface (lift
            // 0414eeb0): AmbientOcclusion x sat(AmbientOcclusionMap.r) under
            // HasAmbientOcclusionMap. Grass taken to be the same
            // (strict TR63). Applied like the car Uber's AO: ambient only.
            let shader_lc = m.shader.as_deref().unwrap_or("").to_lowercase();
            let pv = |k: &str, d: f32| m.params.get(k).copied().unwrap_or(d);
            let (ao_slot, ao_mode, ao_k) = if shader_lc.starts_with("uber") || (shader_lc == "staticroad" || shader_lc == "fence") && pv("ac1", 0.0) < 0.5 {
                (if pv("Base_HasAmbientOcclusionMap", 0.0) > 0.5 { m.slot(&["Base_AmbientOcclusionMap"]) } else { None },
                 1.0, pv("Base_AmbientOcclusion", 1.0).max(0.0))
            } else if matches!(shader_lc.as_str(), "subsurface" | "fence" | "grass") {
                if shader_lc != "subsurface" {
                    crate::strict::note("TR63", &m.file, "AO map read as the Subsurface shader's");
                }
                (if pv("HasAmbientOcclusionMap", 0.0) > 0.5 { m.slot(&["AmbientOcclusionMap"]) } else { None },
                 2.0, pv("AmbientOcclusion", 1.0).max(0.0))
            } else {
                (None, 0.0, 1.0)
            };
            // (a road: its Imperfections_Map rides in the AO slot)
            let ao_view = if slots.dt { get(m.slot(&["Imperfections_Map"]), false) } else { get(ao_slot, false) };
            if slots.dt && ao_view.is_none() {
                u.vars[0][3] = 0.0;
            }
            let metal_view = if !slots.dt && pv("Base_HasMetalnessMap", pv("HasMetalnessMap", 0.0)) > 0.5 && u.maps[1] >= 0.0
                && (shader_lc.starts_with("uber") || shader_lc == "fence") {
                get(m.slot(&["Base_MetalnessMap", "MetalnessMap"]), false)
            } else { None };
            u.maps[0] = metal_view.is_some() as u32 as f32;
            // A layer's roughness is its map's, the constant scales it only
            // under its Modulation flag (SPEC_uber 5). The map rides in a slot
            // this material has free: Red's in the road's detail map, Green's
            // in the metalness map, Blue's in the splat map; else its mean.
            // (1,497 stock layers have a constant of 0 beside a map: read
            // alone it made their plaster and concrete all but mirrors)
            let mut layer_r = [None, None, None];
            if (uber_family(&shader_lc) || shader_lc == "fence") && !slots.dt && (u.extra[3] as u32 & 128) == 0 && pv("ac1", 0.0) < 0.5 {
                for (k, l) in ["Red", "Green", "Blue"].iter().enumerate() {
                    if pv(&format!("{l}_HasRoughnessMap"), 0.0) < 0.5 || pv(&format!("{l}_Enable"), 0.0) < 0.5 {
                        continue;
                    }
                    let Some(i) = m.slot(&[&format!("{l}_RoughnessMap")]) else { continue };
                    // (let go of the table before `get` asks for it)
                    let mean = *rough_means.borrow_mut().entry(i).or_insert_with(|| crate::material::mean_r(car, i));
                    if let Some(r) = mean {
                        let c = if pv(&format!("Modulation_{l}Roughness"), 0.0) > 0.5 { pv(&format!("{l}_Roughness"), 0.0) } else { 1.0 };
                        u.layer_rough[k] = (r * c).clamp(0.045, 1.0);
                        let own_uv = pv(&format!("{l}_CustomPbrUV"), 0.0) > 0.5 && pv(&format!("{l}_Triplanar"), 0.0) < 0.5;
                        if own_uv || u.layer_ns[3] < 0.5 || k == 1 && metal_view.is_some() || k == 2 && u.splat[0] == 1.0 {
                            continue;
                        }
                        layer_r[k] = get(Some(i), false);
                        if layer_r[k].is_some() {
                            u.layer_rough[k] = -c.max(1e-3);
                        }
                    }
                }
                // Their metalness the same way. ⚠ By the constant beside its
                // map the black glass of Brands Hatch's tower was chrome
                for (k, l) in ["Red", "Green", "Blue"].iter().enumerate() {
                    if u.metal[k + 1] < 0.0 || pv(&format!("{l}_HasMetalnessMap"), 0.0) < 0.5 || pv(&format!("{l}Ignore_Metalness"), 0.0) > 0.5 || pv(&format!("{l}_Enable"), 0.0) < 0.5 {
                        continue;
                    }
                    let Some(i) = m.slot(&[&format!("{l}_MetalnessMap")]) else { continue };
                    if let Some(r) = *rough_means.borrow_mut().entry(i).or_insert_with(|| crate::material::mean_r(car, i)) {
                        let c = if pv(&format!("Modulation_{l}Metalness"), 0.0) > 0.5 { pv(&format!("{l}_Metalness"), 0.0) } else { 1.0 };
                        u.metal[k + 1] = (r * c).clamp(0.0, 1.0);
                    }
                }
            }
            // Detail_UseDetailMasks (lift 034e5ce0): the Detail tint fades
            // by 1 - sat(sum of layer weight x that layer's DetailMask.r),
            // a missing mask reading 1 (= the white placeholder). Imola's
            // grass (Detail_BaseColorMultiplier 15) clipped to flat lime
            // with the base weight in its place.
            let use_masks = !slots.dt && u.detail[0] > 0.5 && pv("Detail_UseDetailMasks", 0.0) > 0.5;
            let mut dmask = |l: &str| if use_masks && pv(&format!("{l}_HasDetailMaskMap"), 0.0) > 0.5 {
                get(m.slot(&[&format!("{l}_DetailMaskMap")]), false)
            } else { None };
            // (or, where there are none, the layer's opacity or emissive map:
            // 17 nets and road edges have the one, 26 lit windows the other)
            let mut lmask = [dmask("Red"), dmask("Green"), dmask("Blue")];
            if !use_masks && !slots.dt && (uber_family(&shader_lc) || shader_lc == "fence") && pv("ac1", 0.0) < 0.5 {
                for (k, l) in ["Red", "Green", "Blue"].iter().enumerate() {
                    if pv(&format!("{l}_Enable"), 0.0) < 0.5 {
                        continue;
                    }
                    if pv(&format!("{l}_HasOpacityMap"), 0.0) > 0.5 && blend == Blend::Alpha {
                        // (the map stands alone but under its Modulation flag)
                        lmask[k] = get(m.slot(&[&format!("{l}_OpacityMap")]), false);
                        let own = if pv(&format!("Modulation_{l}BaseColor"), 0.0) > 0.5 { 9 << k } else { 1 << k };
                        u.base_tri[3] += if lmask[k].is_some() { own as f32 } else { 0.0 };
                        continue;
                    }
                    let i = pv(&format!("{l}_EmissiveIntensity"), 0.0);
                    if i <= 0.0 {
                        continue;
                    }
                    let map = if pv(&format!("{l}_HasEmissiveMap"), 0.0) > 0.5 { get(m.slot(&[&format!("{l}_EmissiveMap")]), true) } else { None };
                    let own = pv(&format!("{l}_EmissiveIsBaseColorAndEmissiveMapMasks"), 0.0) > 0.5;
                    // (a map stands alone but under its Modulation flag, 034e5ce0)
                    let c = if map.is_some() && pv(&format!("Modulation_{l}Emissive"), 0.0) > 0.5 || map.is_none() && !own { m.color(&[&format!("{l}_EmissiveColor")], [0.0; 4]) } else { [1.0; 4] };
                    u.layer_glow[k] = [c[0] * i, c[1] * i, c[2] * i, if own { 3.0 } else if map.is_some() { 2.0 } else { 1.0 }];
                    lmask[k] = map;
                }
            }
            let [red_m, green_m, blue_m] = lmask;
            u.dmask[0] = if use_masks && crate::envc::var("EVOVIEW_DETAIL_MASKS").map_or(true, |v| v != "0") { 1.0 } else { 0.0 };
            // Base_CustomPbrUV: the AO map on a UV set of its own, the second
            // (155 of the tracks' buildings and garages bake it there).
            // ⚠ Read with the base map's it was another part's shadows.
            // ⚠ Only at scale 1, as all but a handful are.
            let ao_mode = if ao_mode == 1.0 && m.param(&["Base_CustomPbrUV"], 0.0) > 0.5
                && (m.param(&["Base_UVchannelPbr"], 0.0) - 1.0).abs() < 0.5 { 3.0 } else { ao_mode };
            u.ao = [ao_k, if ao_view.is_some() { ao_mode } else { 0.0 }, u.ao[2], u.ao[3]];
            // The occlusion of the splat layers: its strength times its map,
            // always (there is no Modulation flag for it, lift 03935340). The
            // map rides in the slot of the layer's mask; where something is
            // there its mean stands in (there is no room for another texture:
            // 32 is what a card must offer)
            let mut layer_m = [red_m, green_m, blue_m];
            let uber = (uber_family(&shader_lc) || shader_lc == "fence") && !slots.dt && (u.extra[3] as u32 & 128) == 0 && pv("ac1", 0.0) < 0.5;
            if uber || u.layer_ns[3] > 0.5 {
                let w = 1.0 + pv("Splatmap_MultiplyAmbientOcclusion", 0.0).round();
                u.layer_ao = [1.0, 1.0, 1.0, if uber { w } else { -w }];
                if uber {
                    u.ao[0] = pv("Base_AmbientOcclusion", 1.0).max(0.0);
                }
                for (k, (l, slot)) in ["Red", "Green", "Blue"].iter().zip(&mut layer_m).enumerate() {
                    if pv(&format!("{l}_Enable"), 0.0) < 0.5 {
                        continue;
                    }
                    let c = pv(&format!("{l}_AmbientOcclusion"), 1.0).max(0.0);
                    u.layer_ao[k] = c;
                    let Some(i) = m.slot(&[&format!("{l}_AmbientOcclusionMap")]).filter(|_| pv(&format!("{l}_HasAmbientOcclusionMap"), 0.0) > 0.5) else { continue };
                    // (on UVs of its own, like its roughness map: the mean.
                    // Suzuka's pit roof had black dashes along its edge)
                    let own_uv = pv(&format!("{l}_CustomPbrUV"), 0.0) > 0.5 && pv(&format!("{l}_Triplanar"), 0.0) < 0.5;
                    let map = if c <= 0.0 || use_masks || own_uv || slot.is_some() { None } else { get(Some(i), false) };
                    if map.is_some() {
                        *slot = map;
                        u.layer_ao[k] = -c;
                    } else if let Some(r) = *rough_means.borrow_mut().entry(i).or_insert_with(|| crate::material::mean_r(car, i)) {
                        u.layer_ao[k] = r * c;
                    }
                }
            }
            let [red_m, green_m, blue_m] = layer_m;
            // textures; a missing map clears its flag so the shader never
            // samples a placeholder as if it were data
            #[allow(clippy::type_complexity)]
            let (base, base_n, base_r, opacity, splat, red, green, blue, red_n, green_n, blue_n, detail) = if slots.dt {
                // the road shader's packed maps are DATA (normal xy, albedo,
                // roughness, AO in channels): linear, never sRGB - read as
                // sRGB the albedo channels came out ~30x too dark
                let base = get(slots.base, false);
                if base.is_none() { u.base_uv[3] = 0.0; }
                let detail = get(slots.detail, false);
                let red = get(slots.red, false);
                if red.is_none() { u.red[3] = 0.0; }
                let red_n = get(slots.red_n, false);
                if red_n.is_none() { u.green_uv[3] = 0.0; }
                let opacity = get(slots.opacity, false);
                if opacity.is_none() { u.flags[2] = 0.0; }
                (base, None, None, opacity, None, red, None, None, red_n, None, None, detail)
            } else {
                let base = get(slots.base, true);
                if base.is_none() { u.base_uv[3] = 0.0; }
                let base_n = get(slots.base_n, false);
                if base_n.is_none() { u.flags[0] = 0.0; }
                let base_r = get(slots.base_r, false);
                if base_r.is_none() { u.flags[1] = 0.0; }
                let opacity = get(slots.opacity, false);
                if opacity.is_none() { u.flags[2] = 0.0; }
                let splat = if u.splat[0] == 1.0 { get(slots.splat, false) } else { None };
                if u.splat[0] == 1.0 && splat.is_none() { u.splat[0] = 3.0; }
                // (TrafficVehicleMaterial, extra.w bit 7: a layer with no map
                // is its constant colour - the white default x the colour)
                let mapless = (u.extra[3] as u32 & 128) != 0;
                let red = if u.red[3] > 0.5 { get(slots.red, true) } else { None };
                if red.is_none() && !mapless && !const_layer(m, "Red") { u.red[3] = 0.0; }
                let green = if u.green[3] > 0.5 { get(slots.green, true) } else { None };
                if green.is_none() && !mapless && !const_layer(m, "Green") { u.green[3] = 0.0; }
                let blue = if u.blue[3] > 0.5 { get(slots.blue, true) } else { None };
                // (a plant's or a cloth's light through it may have no map)
                let through = slots.blue.is_none() && sss_shader;
                if blue.is_none() && !mapless && !through && !const_layer(m, "Blue") { u.blue[3] = 0.0; }
                let mut nmask = u.splat[2] as u32;
                let red_n = if u.red[3] > 0.5 && !mapless { get(slots.red_n, false) } else { None };
                if red_n.is_none() { nmask &= !1; }
                let green_n = if u.green[3] > 0.5 && !mapless { get(slots.green_n, false) } else { None };
                if green_n.is_none() { nmask &= !2; }
                let blue_n = if u.blue[3] > 0.5 && !mapless { get(slots.blue_n, false) } else { None };
                if blue_n.is_none() { nmask &= !4; }
                u.splat[2] = nmask as f32;
                if u.red[3] + u.green[3] + u.blue[3] < 0.5 {
                    u.splat[0] = 0.0;
                }
                if u.splat[0] > 0.5 {
                    n_splat += 1;
                }
                (base, base_n, base_r, opacity, splat, red, green, blue, red_n, green_n, blue_n, None)
            };
            // a prop's colour mask rides in the opacity slot (opaque ones)
            let mut opacity = opacity;
            if u.maps[3] > 0.5 {
                if opacity.is_none() {
                    opacity = get(m.slot(&["PigmentMaskMap"]), false);
                }
                if opacity.is_none() || u.flags[2] > 0.5 {
                    // no mask to read: all of it takes the colour
                    u.maps[3] = 0.0;
                }
            }
            // (a window's room: 03894990)
            if u.room[3] > 0.5 {
                opacity = get(m.slot(&["InteriorMapping_Texture"]), true);
                if opacity.is_none() || u.flags[2] > 0.5 || u.maps[3] > 0.5 {
                    u.room[3] = 0.0;
                }
            }
            let [red_r, green_r, blue_r] = layer_r;
            let (detail, metal_view, splat) = (detail.or(red_r), metal_view.or(green_r), splat.or(blue_r));
            let emis_view = if u.emissive[3] < -1.5 && (u.emit[0] as u32 & 1) != 0 {
                get(m.slot(&["Base_EmissiveMap", "EmissiveMap"]), true)
            } else { None };
            if emis_view.is_none() && u.emissive[3] < -1.5 {
                u.emit[0] = (u.emit[0] as u32 & !5) as f32;
            }
            let buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.file),
                contents: bytemuck::bytes_of(&u),
                usage: wgpu::BufferUsages::UNIFORM,
            });
            let view = |t: &Option<std::sync::Arc<wgpu::TextureView>>, d: &wgpu::TextureView| -> *const wgpu::TextureView {
                match t {
                    Some(r) => &**r as *const _,
                    None => d as *const _,
                }
            };
            // Raw pointers only to dodge borrowck on the Rc clones above; every
            // view outlives this call (they live in `cache` or are locals).
            let views: [*const wgpu::TextureView; 18] = [
                view(&base, &white), view(&base_n, &flat), view(&base_r, &white),
                view(&splat, &black), view(&red, &white), view(&red_n, &flat),
                view(&green, &white), view(&green_n, &flat), view(&blue, &white),
                view(&blue_n, &flat), view(&detail, &white), view(&opacity, &white),
                view(&ao_view, &white), view(&red_m, &white), view(&green_m, &white),
                view(&blue_m, &white), view(&metal_view, &black),
                view(&emis_view, &white),
            ];
            let mut entries = vec![
                wgpu::BindGroupEntry { binding: 0, resource: buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(
                    if m.param(&["ac1"], 0.0) > 0.5 { &wrap_ac1 } else { &wrap }) },
            ];
            for (k, v) in views.iter().enumerate() {
                // SAFETY: see above.
                let v: &wgpu::TextureView = unsafe { &**v };
                entries.push(wgpu::BindGroupEntry {
                    binding: 2 + k as u32,
                    resource: wgpu::BindingResource::TextureView(v),
                });
            }
            let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(&m.file),
                layout: &mat_bgl,
                entries: &entries,
            });
            if crate::envc::var("EVOVIEW_TRACKMAT_LOG").is_ok() {
                eprintln!(
                    "TRACKMAT {:<40} kind={} splat={} R={} G={} B={} base={} grass={} cut={}/{}/{}/{} blend={} shader={}",
                    m.file, u.base[3], u.splat[0], u.red[3], u.green[3], u.blue[3],
                    u.base_uv[3], grass, u.surf[3], u.ao[2],
                    m.params.get("__a2c_cutoff").copied().unwrap_or(-1.0), u.ao[3],
                    match blend { Blend::Opaque => "opaque", Blend::Cutout => "cutout", Blend::Alpha => "alpha", _ => "glass" },
                    m.shader.as_deref().unwrap_or("?"));
            }
            // (nor anything the pipelines without discards leave out: LEAN)
            let whole = blend == Blend::Opaque && u.surf[3] <= 0.0 && u.flags[3] <= 0.5
                && u.room[3] <= 0.5 && u.base_tri[0] <= 0.0 && u.layer_glow.iter().all(|g| g[3] <= 0.5);
            let face = match (u.extra[3] + 0.5) as u32 & 48 {
                0 => 0,
                16 => 1,
                _ => 2,
            };
            mats.push(Some(TrackMat { group, blend, wind: (u.extra[3] as u32 & 8) != 0, whole, single: face == 1, face }));
        }
        crate::perf::vram_note("track: material loop + carpet");
        if crate::envc::var_os("EVOVIEW_VRAM_LOG").is_some() {
            use std::sync::atomic::Ordering::Relaxed;
            println!("vram: textures uploaded so far {:.0} MB, of which {:.0} MB second colour-space copies",
                     crate::material::TEX_BYTES.load(Relaxed) as f64 / 1048576.0,
                     crate::material::TEX_DUP_BYTES.load(Relaxed) as f64 / 1048576.0);
        }
        let uploaded = n_get.len();
            (mats, n_splat, uploaded, wrap)
        };
        let ac1_track = car.materials.iter().any(|m| m.colors.contains_key("ac1Tone"));
        let make_pipes = || {
        // ---- pipelines ----
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("track shader"),
            // EVOVIEW_TRACK_SHADER=<path> loads the WGSL from disk, for
            // tuning without a rebuild (like EVOVIEW_SHADER for cars)
            source: wgpu::ShaderSource::Wgsl(
                {
                    let src = crate::envc::var("EVOVIEW_TRACK_SHADER")
                        .ok()
                        .and_then(|p| std::fs::read_to_string(p).ok())
                        .map(|t| crate::clouds::track_source(&t))
                        .unwrap_or_else(|| crate::clouds::track_source(include_str!("track.wgsl")));
                    // TAA resolves the track: its texture LOD bias (taa.rs),
                    // per view from the frame uniform (`lod`)
                    let src = if editing { crate::edit::gpu::shader(&src) } else { src };
                    crate::render::prepass_invariant(&crate::taa::with_mip_bias_expr(&src, "lod_bias()"))
                        .replace("const AC1_TRACK: bool = false;", if ac1_track { "const AC1_TRACK: bool = true;" } else { "const AC1_TRACK: bool = false;" })
                        .replace("MV_DEPTH", if samples > 1 { "texture_depth_multisampled_2d" } else { "texture_depth_2d" })
                        .into()
                }),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("track layout"),
            bind_group_layouts: &[&frame_bgl, &mat_bgl],
            push_constant_ranges: &[],
        });
        // The vertex streams of every track pipeline: the mesh's vertex,
        // its instances, its colour + uv1 - and, with split streams
        // (render.rs GpuMesh::split), the bones as a fourth, the first
        // then the vertex's 12 floats without them.
        const EXTRA_ATTRS: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![11 => Float32x4, 12 => Float32x2];
        let split = crate::render::track_split();
        let mut track_buffers = vec![
            if split {
                wgpu::VertexBufferLayout {
                    array_stride: (crate::render::SPLIT_FLOATS * 4) as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &crate::render::VERTEX_SPLIT,
                }
            } else {
                wgpu::VertexBufferLayout {
                    array_stride: (crate::render::FLOATS_PER_VERTEX * 4) as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &crate::render::VERTEX_FULL,
                }
            },
            wgpu::VertexBufferLayout { array_stride: 80, step_mode: wgpu::VertexStepMode::Instance, attributes: &crate::render::VERTEX_INSTANCE },
            wgpu::VertexBufferLayout { array_stride: (EXTRA_FLOATS * 4) as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &EXTRA_ATTRS },
        ];
        if split {
            track_buffers.push(wgpu::VertexBufferLayout {
                array_stride: (crate::render::BONE_FLOATS * 4) as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &crate::render::VERTEX_BONES,
            });
        }
        // `ssr`: the main pass's SSR targets (ssr.rs) after the colour, Some(true)
        // where the material writes them; None for the other views' passes
        // NO_DISCARD (track.wgsl): shade() without its discards, for a pass
        // whose depth was laid down by its own depth pass
        // LEAN: without what no cutout and few opaque materials have
        let consts = |k: &[&str]| -> HashMap<String, f64> { k.iter().map(|k| (k.to_string(), 1.0)).collect() };
        let (no_discard, lean, no_consts) = (consts(&["NO_DISCARD", "LEAN"]), consts(&["LEAN"]), consts(&[]));
        let make_ep = |label: &str, blend: Option<wgpu::BlendState>, depth_write: bool, a2c: bool, ssr: Option<bool>, cmp: wgpu::CompareFunction, nd: bool, vs: &str, cull: Option<wgpu::Face>| {
            let mut targets = vec![Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })];
            // blended: covers the reflection change behind by its alpha
            let cover = ssr == Some(false) && blend.is_some();
            match ssr {
                Some(_) if cover => targets.extend(crate::ssr::behind_targets(crate::ssr::Behind::Cover)),
                Some(w) => targets.extend(crate::ssr::extra_targets(w)),
                None => {}
            }
            let entry = match ssr {
                _ if !crate::ssr::active() => "fs_main",
                Some(true) => "fs_main_ssr",
                Some(false) if cover => "fs_main_cover",
                _ => "fs_main",
            };
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: vs,
                    compilation_options: Default::default(),
                    buffers: &track_buffers,
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: entry,
                    compilation_options: wgpu::PipelineCompilationOptions {
                        // (the cutouts': the main ones, at depth Equal, the plants')
                        constants: if nd { &no_discard } else if a2c || cmp == wgpu::CompareFunction::Equal || cull.is_some() { &lean } else { &no_consts },
                        ..Default::default()
                    },
                    targets: &targets,
                }),
                primitive: wgpu::PrimitiveState { cull_mode: cull, ..Default::default() },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: depth_write,
                    depth_compare: cmp,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: samples,
                    alpha_to_coverage_enabled: a2c && samples > 1,
                    ..Default::default()
                },
                multiview: None,
                cache: None,
            })
        };
        let make_cmp = |label: &str, blend: Option<wgpu::BlendState>, depth_write: bool, a2c: bool, ssr: Option<bool>, cmp: wgpu::CompareFunction|
            make_ep(label, blend, depth_write, a2c, ssr, cmp, false, "vs_main", None);
        // The grass carpet in two steps, in the main view (CarpetPipes)
        let carpet_pipes = || carpet_prepass().then(|| CarpetPipes {
            depth: device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("carpet depth"),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: "vs_carpet_pre",
                    compilation_options: Default::default(),
                    buffers: &track_buffers,
                },
                // (inside the main pass: its targets, none written; under
                // MSAA the alpha is the coverage)
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: "fs_carpet_pre",
                    compilation_options: Default::default(),
                    targets: &std::iter::once(Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::empty() }))
                        .chain(crate::ssr::extra_targets(false)).collect::<Vec<_>>(),
                }),
                primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: true,
                    depth_compare: wgpu::CompareFunction::Less,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState { count: samples, alpha_to_coverage_enabled: samples > 1, ..Default::default() },
                multiview: None,
                cache: None,
            }),
            shade: make_ep("carpet shade (depth equal)", None, false, false, Some(true), wgpu::CompareFunction::Equal, true, "vs_carpet", None),
        });
        let make = |label: &str, blend: Option<wgpu::BlendState>, depth_write: bool, a2c: bool, ssr: Option<bool>|
            make_cmp(label, blend, depth_write, a2c, ssr, wgpu::CompareFunction::Less);
        let opaque = || make("track opaque", None, true, false, Some(true));
        // (a one-sided surface: the card culls its other side, where no
        // placement is mirrored)
        const FACES: [Option<wgpu::Face>; 3] = [None, Some(wgpu::Face::Back), Some(wgpu::Face::Front)];
        let opaque_whole = || FACES.map(|f| make_ep("track opaque (no discard)", None, true, false, Some(true), wgpu::CompareFunction::Less, true, "vs_main", f));
        let views_whole = || crate::ssr::active().then(|| FACES.map(|f|
            make_ep("track opaque (views, no discard)", None, true, false, None, wgpu::CompareFunction::Less, true, "vs_main", f)));
        // Alpha-to-coverage on cutouts under MSAA: leaf and grass edges get
        // sub-pixel coverage instead of a hard, shimmering discard.
        let cutout = || make("track cutout", None, true, true, Some(true));
        let blended = || make("track blended", Some(wgpu::BlendState { alpha: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::Zero, dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha, operation: wgpu::BlendOperation::Add,
        }, ..wgpu::BlendState::ALPHA_BLENDING }), false, false, Some(false));
        // The main view's cutouts in two steps (cut_prepass): their depth
        // first, through a fragment stage that only makes shade()'s discards,
        // then shaded at depth Equal without depth writes. A shader that
        // discards AND writes depth gets no early depth test, so in one pass
        // every leaf card was shaded in full however many stood in front of
        // it (4.4 ms of cutouts at 3440x1440 on the Nordschleife, 2.8 of it
        // lighting); now about one fragment a pixel is.
        // Depth Equal alone lets the LAST fragment at the final depth win,
        // where one pass kept the FIRST (Less) - and there are many such
        // ties: foliage modelled as coincident two-sided cards, and distant
        // trees sharing a depth value. So the prepass also clears the
        // colour target's alpha where a cutout owns the pixel, and the
        // shading pass blends by it: the first fragment lands whole and
        // sets alpha to 1, later ones change nothing (mode 1). Mode 2 is
        // plain Equal.
        let cut_pre_of = |cull: Option<wgpu::Face>| (samples == 1 && cut_prepass() != 0).then(|| (
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("track cutout depth"),
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: "vs_main",
                    compilation_options: Default::default(),
                    buffers: &track_buffers,
                },
                // (inside the main pass: its targets, none written)
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: "fs_pre",
                    compilation_options: Default::default(),
                    targets: &std::iter::once(Some(wgpu::ColorTargetState { format, blend: None,
                            write_mask: if cut_prepass() == 2 { wgpu::ColorWrites::empty() } else { wgpu::ColorWrites::ALPHA } }))
                        .chain(crate::ssr::extra_targets(false)).collect::<Vec<_>>(),
                }),
                primitive: wgpu::PrimitiveState { cull_mode: cull, ..Default::default() },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: true,
                    depth_compare: wgpu::CompareFunction::Less,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                multiview: None,
                cache: None,
            }),
            make_ep("track cutout (depth equal)", (cut_prepass() != 2).then_some(wgpu::BlendState {
                color: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::OneMinusDstAlpha, dst_factor: wgpu::BlendFactor::DstAlpha,
                                              operation: wgpu::BlendOperation::Add },
                alpha: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::Zero,
                                              operation: wgpu::BlendOperation::Add },
            }), false, false, Some(true), wgpu::CompareFunction::Equal, false, "vs_main", cull),
        ));
        let cut_pre = || cut_pre_of(None);
        // the plants' (TrackRender::cut_front)
        let cut_front = || env.is_some_and(|e| !e.planted.is_empty()).then(|| {
            let back = Some(wgpu::Face::Back);
            let one = make_ep("plants (one pass)", None, true, false, Some(true), wgpu::CompareFunction::Less, false, "vs_main", back);
            cut_pre_of(back).map(|(a, b)| [a, b, one])
        }).flatten();
        let shadow_cut = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("track shadow cutout"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_main",
                compilation_options: Default::default(),
                buffers: &track_buffers,
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_shadow",
                compilation_options: Default::default(),
                targets: &[],
            }),
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            // same bias as the car-style shadow pipeline (render.rs)
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 },
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        // ---- motion vectors (draw_motion) ----
        let mv_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("track motion bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2, multisampled: samples > 1 },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: true }, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
            ],
        });
        let mv_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("track motion layout"),
            bind_group_layouts: &[&frame_bgl, &mat_bgl, &mv_bgl],
            push_constant_ranges: &[],
        });
        let make_mv = |rg: bool| {
            let t = |f| Some(wgpu::ColorTargetState { format: f, blend: None, write_mask: wgpu::ColorWrites::ALL });
            let targets = [t(crate::motion::FORMAT), t(crate::motion::RG_FORMAT)];
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("track motion vectors"),
                layout: Some(&mv_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: "vs_motion",
                    compilation_options: Default::default(),
                    buffers: &track_buffers,
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: if rg { "fs_motion_rg" } else { "fs_motion" },
                    compilation_options: Default::default(),
                    targets: &targets[..if rg { 2 } else { 1 }],
                }),
                primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: None,
                multisample: Default::default(),
                multiview: None,
                cache: None,
            })
        };
        let mv_pipes = || [make_mv(false), make_mv(true)];
        let mv_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("track motion"),
            size: 160,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let anim_src = anim.as_ref().map(|a| a.meshes.iter().map(|m| m.mesh).collect()).unwrap_or_default();
        let sky_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky layout"),
            bind_group_layouts: &[&frame_bgl],
            push_constant_ranges: &[],
        });
        let make_sky = |ssr: bool| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("track sky"),
            layout: Some(&sky_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_sky",
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_sky",
                compilation_options: Default::default(),
                targets: &{
                    let mut t = vec![Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })];
                    if ssr {
                        t.extend(crate::ssr::extra_targets(false));
                    }
                    t
                },
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
            multiview: None,
            cache: None,
        });
        let sky = || make_sky(true);
        // (from here on the picture's alpha is how much of a pixel comes
        // through the panes and nets in front of it: skyfog.rs AirPass)
        let clear = || device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("track: nothing in front"),
            layout: Some(&sky_layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: "vs_sky", compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_clear",
                compilation_options: Default::default(),
                targets: &std::iter::once(Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALPHA }))
                    .chain(crate::ssr::extra_targets(false)).collect::<Vec<_>>(),
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: false,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
            multiview: None,
            cache: None,
        });
        // side by side (see render.rs side_by_side)
        let (v_opaque, v_cutout, v_blended, v_sky) = (
            || make("track opaque (views)", None, true, false, None),
            || make("track cutout (views)", None, true, true, None),
            || make("track blended (views)", Some(wgpu::BlendState::ALPHA_BLENDING), false, false, None),
            || make_sky(false),
        );
        let views = crate::ssr::active();
        let (carpet_pipes, cut_pre, cut_front, mv_pipes, [opaque, cutout, blended, sky, clear], (opaque_whole, views_whole), view_pipes) = std::thread::scope(|s| {
            let (a, b, c, f) = (s.spawn(&carpet_pipes), s.spawn(&cut_pre), s.spawn(&mv_pipes), s.spawn(&cut_front));
            let v = s.spawn(|| views.then(|| crate::render::side_by_side([&v_opaque, &v_cutout, &v_blended, &v_sky])));
            let (w, vw) = (s.spawn(&opaque_whole), s.spawn(&views_whole));
            let main = crate::render::side_by_side([&opaque, &cutout, &blended, &sky, &clear]);
            (a.join().unwrap(), b.join().unwrap(), f.join().unwrap(), c.join().unwrap(), main, (w.join().unwrap(), vw.join().unwrap()), v.join().unwrap())
        });
            (shader, shadow_cut, mv_bgl, mv_buf, anim_src, mv_pipes, carpet_pipes, cut_pre, cut_front, [opaque, cutout, blended, sky, clear], (opaque_whole, views_whole), view_pipes)
        };
        let ((mats, n_splat, uploaded, wrap), (shader, shadow_cut, mv_bgl, mv_buf, anim_src, mv_pipes, carpet_pipes, cut_pre, cut_front, [opaque, cutout, blended, sky, clear], (opaque_whole, views_whole), view_pipes)) = std::thread::scope(|s| {
            let p = s.spawn(|| crate::perf::time("track pipelines (thread)", make_pipes));
            let m = crate::perf::time("track materials", make_mats);
            (m, p.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
        });

        // the free roam map's ground: this shader and frame, its own maps
        let ground = env.and_then(|e| e.collision.as_ref()).and_then(|c| c.terrain.as_ref()).and_then(|t| t.drawn.clone()).filter(|_| crate::terrain::wanted()).map(|src| {
            use wgpu::util::DeviceExt;
            let u = TrackMatUniform {
                base: [1.0, 1.0, 1.0, 0.0],
                surf: [0.9, 0.3, 1.0, 0.0],
                gi: [0.0, 0.0, 1.0, -1.0],
                // ⚠ one wetness for all: most of the materials' own values
                // (Porosity 0.5, MinimumRoughness 0.2, puddles)
                dmask: [0.0, 1.0, 0.5, 51.0 + 65536.0],
                extra: [0.0, 0.0, 1.0, 2048.0],
                ..Default::default()
            };
            let mat = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("terrain material"), contents: bytemuck::bytes_of(&u), usage: wgpu::BufferUsages::UNIFORM });
            crate::terrain::Terrain::new(device, queue, src, &frame_bgl, &shader, &wrap, &mat, format, samples)
        });
        // the track editor's ground, roads and things (src/edit): likewise
        // (its look of the map comes later and is drawn beside them)
        let mut edit_lamps = None;
        if crate::edit::look::loading() {
            edit_lamps = lamp_buf.take().map(|l| [l, cell_buf, index_buf]);
        } else if editing {
            use wgpu::util::DeviceExt;
            let u = TrackMatUniform {
                base: [1.0, 1.0, 1.0, 0.0],
                surf: [0.9, 0.3, 1.0, 0.0],
                gi: [0.0, 0.0, 1.0, -1.0],
                dmask: [0.0, 1.0, 0.5, 51.0 + 65536.0],
                extra: [0.0, 0.0, 1.0, 0.0],
                ..Default::default()
            };
            let mat = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("edit material"), contents: bytemuck::bytes_of(&u), usage: wgpu::BufferUsages::UNIFORM });
            crate::edit::gpu::Scene::make(device, &frame_bgl, &shader, &wrap, &mat, format, samples);
            crate::edit::gpu::scene(|s| s.lamp_bufs(lamp_buf.take().unwrap(), cell_buf, index_buf, env.map_or(Vec::new(), |e| e.lights.clone())));
        }

        // the cloud shadow map: only the frame and the cloud textures (the
        // map itself is not bound while it is drawn)
        let cmap_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("cloud map bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                tex_entry(10, wgpu::TextureViewDimension::D2Array),
                tex_entry(13, wgpu::TextureViewDimension::D2),
                wgpu::BindGroupLayoutEntry {
                    binding: 11,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let cmap_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("cloud map bg"),
            layout: &cmap_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: frame_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(cloud_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(cloud_samp) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(weather_view) },
            ],
        });
        let cmap_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("cloud map layout"),
            bind_group_layouts: &[&cmap_bgl],
            push_constant_ranges: &[],
        });
        let cmap_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("cloud shadow map"),
            layout: Some(&cmap_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_sky",
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_cloud_map",
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: wgpu::TextureFormat::R16Float,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        // the clear sky's panorama: the frame alone
        let pano_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sky pano bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let pano_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sky pano bg"),
            layout: &pano_bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: frame_buf.as_entire_binding() }],
        });
        let pano_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky pano layout"),
            bind_group_layouts: &[&pano_bgl],
            push_constant_ranges: &[],
        });
        let pano_target = Some(wgpu::ColorTargetState { format: PANO_FORMAT, blend: None, write_mask: wgpu::ColorWrites::ALL });
        let atm_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky atmosphere"),
            layout: Some(&pano_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_sky",
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_sky_atm",
                compilation_options: Default::default(),
                targets: &[pano_target],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });

        let sky_cube = crate::skycube::SkyCube::new(device, queue, &sky_cube.0, &shader, &frame_buf, [&clamp, cloud_samp], &pano.sky_hist, cloud_map);

        // ---- sun ----
        // ⚠ The base renders its shadow map from render::SUN; the lighting
        // has to use the very same direction or every surface self-shadows.
        // The solar position from the track's latitude is only used when
        // EVOVIEW_SUN_GEO is set (and then shadows are wrong until the shadow
        // pass takes its direction from here).
        let (az, el) = match crate::envc::var("EVOVIEW_SUN").ok().and_then(|v| {
            let p: Vec<f32> = v.split(',').filter_map(|x| x.parse().ok()).collect();
            (p.len() == 2).then(|| (p[0], p[1]))
        }) {
            Some(ae) => ae,
            None if crate::envc::var("EVOVIEW_SUN_GEO").is_ok() => {
                let lat = env.filter(|e| e.has_geo).map(|e| e.lat).unwrap_or(45.0);
                sun_direction(lat, crate::envc::f32_or("EVOVIEW_SUN_DAY", 160.0) as f64,
                              crate::envc::f32_or("EVOVIEW_SUN_HOUR", 15.5) as f64)
            }
            None => {
                let d = crate::render::SUN.normalize();
                let el = d.y.asin().to_degrees();
                let az = (d.x.atan2(-d.z).to_degrees() + 360.0) % 360.0;
                (az, el)
            }
        };
        let sun_dir = sun_vector(az, el.max(3.0));
        println!(
            "track render: {} material(s) owned, {} splat, {} texture(s) uploaded, sun az {:.0} el {:.0}, {:.2}s",
            mats.iter().filter(|m| m.is_some()).count(), n_splat, uploaded, az, el,
            t0.elapsed().as_secs_f32());
        if crate::sky::active() {
            let k = crate::sky::key_dir();
            println!("  time of day: {}; key light az {:.0} el {:.0}", crate::sky::now().describe(),
                     (k.x.atan2(-k.z).to_degrees() + 360.0) % 360.0, k.y.asin().to_degrees());
        }
        let carpet: Vec<CarpetSet> = env
            .map(|e| e.carpet.iter()
                .filter_map(|lv| CarpetSet::new(device, car, lv, &|r| materials.lookup(r)))
                .collect())
            .unwrap_or_default();
        Some(TrackRender {
            cube_blended: crate::envc::var("EVOVIEW_CUBE_BLENDED").map_or(ac1_track, |v| v == "1"),
            opaque,
            opaque_whole,
            views_whole,
            upright: Default::default(),
            half_lost: Default::default(),
            main_draws: Default::default(),
            order: Default::default(),
            cutout,
            cut_pre,
            once: Default::default(),
            rings: Default::default(),
            cut_front,
            hills,
            hills_buf,
            carpet_pipes,
            blended,
            sky,
            clear,
            view_pipes,
            ground,
            frame_bg,
            boxes,
            cmap_view,
            cmap_bg,
            cmap_pipe,
            pano,
            pano_bg,
            sky_cube,
            clouds: clouds.game.clone(),
            clear_sky,
            atm_pipe,
            frame_buf,
            mats,
            sun_dir,
            sun_e: crate::envc::f32_or("EVOVIEW_SUN_E", 6.0),
            exposure: crate::envc::f32_or("EVOVIEW_TRACK_EXPOSURE", 1.0),
            // 9 (was 2.75): sunlit / shaded ground is ~3.4:1 in the game's own
            // track previews (Monza tarmac, Spa grass); 2.75 gave ~8.9:1 and
            // shade went near black
            // 9 matched one preview's sun / shade ratio but flattened every
            // other view (shade near sunlit, contrast 2.7 vs the game's 6);
            // 3.5 with the vivid grade lands Monza / Laguna on the previews'
            // contrast and saturation
            ambient: crate::envc::f32_or("EVOVIEW_TRACK_AMBIENT", 3.5),
            // ⚠ Was 0.0007/m from the camera outwards, which washed every
            // hill past ~1.5 km into milk. The game holds haze off until the
            // track's haze_start_distance and sets a per-track density; the
            // unit of that density is not known, so evoview keeps its own
            // scale and follows the track's ratio to Spa's 0.01 (strict TR20).
            haze_density: crate::envc::f32_or("EVOVIEW_HAZE", 0.0004)
                * env.and_then(|e| e.haze_k).map_or(1.0, |k| (k / 0.01).clamp(0.25, 4.0)),
            haze_start: crate::envc::f32_or("EVOVIEW_HAZE_START",
                                env.and_then(|e| e.haze_start).unwrap_or(500.0)),
            haze_base: env.map(|e| e.ground_y).unwrap_or(0.0),
            air: env.map(|e| e.air).unwrap_or_default(),
            iv_origin,
            iv_elev,
            pigment,
            lit: true,
            carpet_reach: carpet.iter().map(|c| c.reach).fold(0.0f32, f32::max).max(40.0),
            carpet,
            a2c: samples > 1,
            facing: crate::envc::var("EVOVIEW_TRACK_FACING").ok().and_then(|v| v.parse().ok()).unwrap_or(2.0),
            lamp_rect,
            lamp_info,
            lamp_list,
            lamp_buf,
            shadow_cut,
            shadow_bufs,
            shadow_bgs,
            anim,
            anim_key: Default::default(),
            bone_buf,
            prev_bone_buf,
            mv_pipes,
            mv_bgl,
            mv_buf,
            anim_src,
            mv_prev_t: Shared::new(None),
            mirror_buf,
            mirror_bg,
            probe_buf,
            probe_bg,
            rear_buf,
            rear_bg,
            last_frame: Shared::new(None),
            phase_meshes: Default::default(),
            dry_tex,
            surface_at,
            dry_on: Shared::new(false),
            beam_map: clouds.has_beam,
            edit_lamps,
        })
    }

    /// Its materials are the scene's from number `mats` on, its meshes'
    /// sources from `srcs` on (built on its own, then appended to a scene: the
    /// track editor's look of the map).
    pub fn shift(&mut self, mats: usize, srcs: usize) {
        self.mats.splice(0..0, (0..mats).map(|_| None));
        for l in self.carpet.iter_mut().flat_map(|c| c.levels.iter_mut()) {
            l.draws.iter_mut().for_each(|d| d.2 += mats);
        }
        self.anim_src = self.anim_src.iter().map(|s| s + srcs).collect();
    }

    /// The look of what a map adds to this track: its materials and its grass
    /// after this one's (`l` has been shifted).
    pub fn join(&mut self, l: TrackRender, from: usize) {
        self.mats.resize_with(from, || None);
        self.mats.extend(l.mats.into_iter().skip(from));
        self.carpet.extend(l.carpet);
        *self.phase_meshes.get_mut().unwrap_or_else(|e| e.into_inner()) = Default::default();
    }

    /// Back to `mats` materials and `sets` kinds of grass.
    pub fn part(&mut self, mats: usize, sets: usize) {
        self.mats.truncate(mats);
        self.carpet.truncate(sets);
        *self.phase_meshes.get_mut().unwrap_or_else(|e| e.into_inner()) = Default::default();
    }

    pub fn grass_sets(&self) -> usize {
        self.carpet.len()
    }

    /// Its scenery is gone from the scene: without its grass, and the lists
    /// that name its meshes.
    pub fn bare(&mut self) {
        self.carpet.clear();
        self.order.get_mut().unwrap_or_else(|e| e.into_inner()).clear();
        self.once.get_mut().unwrap_or_else(|e| e.into_inner()).clear();
        self.rings.get_mut().unwrap_or_else(|e| e.into_inner()).clear();
        self.upright.get_mut().unwrap_or_else(|e| e.into_inner()).clear();
        self.half_lost.get_mut().unwrap_or_else(|e| e.into_inner()).clear();
        *self.phase_meshes.get_mut().unwrap_or_else(|e| e.into_inner()) = Default::default();
    }

    /// The grass is gone through again: other squares are left out of it.
    pub fn resow(&self) {
        self.carpet.iter().for_each(|c| c.last_eye.set(None));
    }

    /// Advance the animated props to `t` seconds.
    pub fn animate(&self, queue: &wgpu::Queue, t: f32) {
        if let Some(a) = self.anim.as_ref() {
            let mut c = self.anim_key.lock().unwrap_or_else(|e| e.into_inner());
            let (keys, out) = &mut *c;
            if a.pose_into(t, keys, out) {
                queue.write_buffer(&self.bone_buf, 0, bytemuck::cast_slice(out));
            }
        }
    }

    /// Motion vectors for what moves on the track: the animated props (from
    /// this and last frame's bone sets) and the vegetation in the wind
    /// (from this and last frame's clock), drawn over motion.rs's target
    /// after its own pass. Without them a waving flag reprojected as static
    /// scenery and TAA kept a faint ghost of it. `prev_vp`: the camera
    /// motion.rs reprojected through; `reset`: no last frame (a cut).
    /// EVOVIEW_MOTION_TRACK=0 off; EVOVIEW_MOTION_WIND=<m>: vegetation within
    /// that range of the eye gets them too. Off (0) by default: every tree's
    /// vertices still run, +0.6 ms at 3440x1440 even at 30 m, for sway well
    /// under a pixel a frame; the props alone cost ~0.05 ms.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_motion(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        enc: &mut wgpu::CommandEncoder,
        target: (&wgpu::TextureView, Option<&wgpu::TextureView>),
        depth: &wgpu::TextureView,
        rsize: (u32, u32),
        vp: glam::Mat4,
        prev_vp: glam::Mat4,
        reset: bool,
        meshes: &[crate::render::GpuMesh],
        count: &dyn Fn(usize, u32) -> u32,
    ) {
        static ON: std::sync::OnceLock<(bool, f32)> = std::sync::OnceLock::new();
        let (on, wind_m) = *ON.get_or_init(|| (crate::envc::var("EVOVIEW_MOTION_TRACK").map_or(true, |v| v != "0"),
                                               crate::envc::f32_or("EVOVIEW_MOTION_WIND", 0.0)));
        let wind = wind_m > 0.0;
        if !on {
            return;
        }
        let Some(f) = self.last_frame.get() else { return };
        let t = f.clouds3[0];
        if reset {
            self.mv_prev_t.set(None);
        }
        let prev_t = match self.mv_prev_t.get() {
            Some(p) => p,
            None => {
                // no last frame: it is this one (zero motion)
                enc.copy_buffer_to_buffer(&self.bone_buf, 0, &self.prev_bone_buf, 0, self.bone_buf.size());
                t
            }
        };
        let mut u = [0.0f32; 40];
        u[..16].copy_from_slice(&vp.to_cols_array());
        u[16..32].copy_from_slice(&prev_vp.to_cols_array());
        u[32..36].copy_from_slice(&[rsize.0 as f32, rsize.1 as f32, 1.0 / rsize.0.max(1) as f32, 1.0 / rsize.1.max(1) as f32]);
        u[36] = prev_t;
        u[37] = wind_m;
        queue.write_buffer(&self.mv_buf, 0, bytemuck::cast_slice(&u));
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("track motion bg"),
            layout: &self.mv_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.mv_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(depth) },
                wgpu::BindGroupEntry { binding: 2, resource: self.prev_bone_buf.as_entire_binding() },
            ],
        });
        let att = |v| Some(wgpu::RenderPassColorAttachment {
            view: v,
            resolve_target: None,
            ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
        });
        let atts = [att(target.0), target.1.and_then(att)];
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("track motion vectors"),
                color_attachments: &atts[..if target.1.is_some() { 2 } else { 1 }],
                ..Default::default()
            });
            pass.set_pipeline(&self.mv_pipes[target.1.is_some() as usize]);
            pass.set_bind_group(0, &self.frame_bg, &[]);
            pass.set_bind_group(2, &bg, &[]);
            let mut last_group = usize::MAX;
            for (gi, m) in meshes.iter().enumerate() {
                let Some(extra) = m.extra.as_ref() else { continue };
                if m.split.is_some() != crate::render::track_split() {
                    continue;
                }
                let anim = self.anim_src.contains(&m.src);
                let n = count(gi, m.instance_count);
                if n == 0 {
                    continue;
                }
                let mut bound = false;
                for &(start, cnt, mi) in &m.draws {
                    let Some(tm) = self.mats.get(mi).and_then(|m| m.as_ref()) else { continue };
                    if !matches!(tm.blend, Blend::Opaque | Blend::Cutout) || !(anim || (wind && tm.wind)) {
                        continue;
                    }
                    if !bound {
                        match m.split.as_ref() {
                            Some((v, bones)) => {
                                pass.set_vertex_buffer(0, v.slice(..));
                                pass.set_vertex_buffer(3, bones.slice(..));
                            }
                            None => pass.set_vertex_buffer(0, m.vertices.slice(..)),
                        }
                        pass.set_vertex_buffer(1, m.instances.slice(..));
                        pass.set_vertex_buffer(2, extra.slice(..));
                        pass.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                        bound = true;
                    }
                    if last_group != mi {
                        pass.set_bind_group(1, &tm.group, &[]);
                        last_group = mi;
                    }
                    pass.draw_indexed(start..start + cnt, 0, 0..n);
                }
            }
        }
        enc.copy_buffer_to_buffer(&self.bone_buf, 0, &self.prev_bone_buf, 0, self.bone_buf.size());
        self.mv_prev_t.set(Some(t));
    }

    pub fn owns(&self, mi: usize) -> bool {
        self.mats.get(mi).map_or(false, |m| m.is_some())
    }

    /// Draw the cutout materials into shadow `layer` with their alpha test.
    /// `inst` gives each mesh's (instance buffer, count) for that cascade.
    pub fn draw_shadow_cutouts<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        layer: usize,
        meshes: &'a [crate::render::GpuMesh],
        inst: &dyn Fn(usize) -> (&'a wgpu::Buffer, u32),
    ) {
        // the track editor's ground and things cast too (src/edit)
        if crate::edit::on() {
            crate::edit::gpu::scene(|s| s.draw_shadow(pass, &self.shadow_bgs[shadow_cam(layer)], layer));
        }
        let mut set = false;
        let mut geo: *const wgpu::Buffer = std::ptr::null();
        let lists = self.phase_meshes(meshes);
        for &gi in &lists.phase[phase_index(Blend::Cutout)] {
            let gi = gi as usize;
            let m = &meshes[gi];
            let Some(extra) = m.extra.as_ref() else { continue };
            if m.split.is_some() != crate::render::track_split() {
                continue;
            }
            if !m.draws.iter().any(|d| self.blend(d.2) == Some(Blend::Cutout)) {
                continue;
            }
            let (buf, n) = inst(gi);
            if n == 0 {
                continue;
            }
            if !set {
                pass.set_pipeline(&self.shadow_cut);
                pass.set_bind_group(0, &self.shadow_bgs[shadow_cam(layer)], &[]);
                set = true;
            }
            if !std::ptr::eq(geo, std::sync::Arc::as_ptr(&m.vertices)) {
                match m.split.as_ref() {
                    Some((v, bones)) => {
                        pass.set_vertex_buffer(0, v.slice(..));
                        pass.set_vertex_buffer(3, bones.slice(..));
                    }
                    None => pass.set_vertex_buffer(0, m.vertices.slice(..)),
                }
                pass.set_vertex_buffer(2, extra.slice(..));
                pass.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                geo = std::sync::Arc::as_ptr(&m.vertices);
            }
            pass.set_vertex_buffer(1, buf.slice(..));
            for &(start, cnt, mi) in &m.draws {
                if self.blend(mi) != Some(Blend::Cutout) {
                    continue;
                }
                let Some(tm) = self.mats[mi].as_ref() else { continue };
                pass.set_bind_group(1, &tm.group, &[]);
                pass.draw_indexed(start..start + cnt, 0, 0..n);
            }
        }
    }

    /// Does the track draw material `mi` into the shadow map itself?
    pub fn casts_cutout(&self, mi: usize) -> bool {
        self.blend(mi) == Some(Blend::Cutout)
    }

    pub fn blend(&self, mi: usize) -> Option<Blend> {
        self.mats.get(mi).and_then(|m| m.as_ref()).map(|m| m.blend)
    }

    /// Write this frame's constants.
    /// `cam` is the base's camera uniform of this frame: its shadow matrix
    /// and parameters are reused so track and car shadows agree.
    pub fn update(&self, queue: &wgpu::Queue, view_proj: glam::Mat4, eye: glam::Vec3, lit: bool,
                  cam: &crate::render::Uniforms) {
        crate::skyamb::set_eye(eye.y);
        if crate::edit::on() {
            crate::edit::gpu::scene(|s| s.view(view_proj, eye));
        }
        let (lamp_rect, lamp_info) = crate::edit::on().then(|| crate::edit::gpu::scene(|s| s.lamp_head)).flatten().unwrap_or((self.lamp_rect, self.lamp_info));
        if let Some(g) = &self.ground {
            g.update(queue, view_proj, eye);
            if let Some(h) = self.hills.as_ref() {
                h.update(queue, &self.hills_buf, eye, crate::sky::key_dir());
            }
        }
        // Time of day (sky.rs). Until one is chosen the block is the fixed
        // calibrated sun at strength 1, so nothing below changes.
        let sky = crate::sky::block();
        let timed = crate::sky::active();
        let sun_dir = if timed { crate::sky::key_dir() } else { self.sun_dir };
        let sun_col = [1.0f32 * sky[1][0], 0.94 * sky[1][1], 0.84 * sky[1][2]];
        let sky_k = sky[1][3];
        // lamps light up with the night (curve night_gsaa_vehicle_itensity)
        let night = if timed { sky[2][3] } else { 0.0 };
        let lamp_k = if timed { lamp_k() } else { 0.0 };
        if let Some(m) = crate::rain::dry_map(eye.x, eye.z) {
            let n = crate::rain::DRY_DIM as u32;
            queue.write_texture(
                wgpu::ImageCopyTexture { texture: &self.dry_tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                &m,
                wgpu::ImageDataLayout { offset: 0, bytes_per_row: Some(n), rows_per_image: Some(n) },
                wgpu::Extent3d { width: n, height: n, depth_or_array_layers: 1 },
            );
            self.dry_on.set(true);
        }
        // (the lit ones first: the shader walks no others)
        let mut beams = *BEAMS.lock().unwrap();
        if !self.beam_map {
            beams.iter_mut().for_each(|b| b[3][2] = 0.0);
        }
        let lit_beam = |b: &Beam| b[2][..3].iter().any(|c| *c > 0.0);
        beams.sort_by_key(|b| !lit_beam(b));
        let n_beams = beams.iter().filter(|b| lit_beam(b)).count();
        // the light above the weather, the weather's air, and what of it lies
        // between the eye and things (skyfog.rs)
        let above = if timed { crate::sky::light_above() } else { (self.sun_dir, crate::skyamb::Air::CLEAR.sun) };
        let weather = crate::weather::now();
        let air = crate::skyamb::Air::of(weather.dull(), above.1);
        let (amb, quad) = (crate::skyamb::rows(above.0, &air), crate::skyamb::quad(above.0, &air));
        // the floor in the reflections, by the sun through this weather's air
        let floor = {
            let lum = |a: &crate::skyamb::Air| crate::skyamb::light_here(above.0, a).dot(glam::Vec3::new(0.2126, 0.7152, 0.0722));
            self.sun_e * crate::sky::floor() * lum(&air) / lum(&crate::skyamb::Air { sun: above.1, ..crate::skyamb::Air::CLEAR }).max(1e-6)
        };
        let wx = {
            let lux = crate::skyamb::light_here(above.0, &air);
            let game = self.clouds.is_some();
            let shade = self.clouds.as_ref().map_or(1.0, |c| c.shade());
            let fog = |gain: f32| crate::skyfog::rows(&self.air, eye, &amb, &quad, above.0, &air, shade, weather.ground_fog(), gain);
            let haze = crate::skyfog::sky_haze(&self.air, weather.dull());
            // a pass of its own lays it over the whole scene where that runs
            let resolve = game && crate::skyfog::in_resolve();
            crate::skyfog::set_resolve(resolve.then(|| (fog(self.exposure * cam.grade[0]), haze)));
            // (the sun's, even when the light is the moon's)
            let zenith = if timed { crate::sky::now().zenith } else { above.0.y.acos().to_degrees() };
            let night = timed && crate::sky::now().sun.y < -0.1;
            let mut w = [[0.0f32; 4]; 5 + crate::skyfog::ROWS];
            w[0] = [air.ray.x, air.ray.y, air.ray.z, air.haze];
            // the disc: 14680 x sun_in_sky_main_pass_luminance_multiplier 0.01
            // x what the weather leaves of it; no disc for the moon
            w[1] = [air.sun_share, game as u32 as f32, if night { 0.0 } else { 146.8 * (1.0 - weather.dull()) }, if resolve { 0.0 } else { haze }];
            w[2] = [lux.x, lux.y, lux.z, weather.gust];
            w[3] = [above.1.x, above.1.y, above.1.z, if game { crate::sky::curves::ROAD_BLUR.at(crate::rain::surface_wetness()) } else { 0.55 }];
            use crate::sky::curves::{SKY_GLOW, SKY_SCALE, STARS};
            w[4] = [SKY_GLOW.at(zenith), STARS.at(zenith) * (1.0 - weather.dull()), SKY_SCALE.at(zenith), weather.wind];
            w[5..].copy_from_slice(&fog(1.0));
            w
        };
        let told = *crate::lampshadow::TOLD.lock().unwrap_or_else(|e| e.into_inner());
        let u = FrameUniform {
            view_proj: view_proj.to_cols_array_2d(),
            inv_view_proj: view_proj.inverse().to_cols_array_2d(),
            eye: [eye.x, eye.y, eye.z, 1.0],
            sun: [sun_dir.x, sun_dir.y, sun_dir.z, self.sun_e * sky[0][3]],
            sun_color: [sun_col[0], sun_col[1], sun_col[2], self.exposure],
            haze: [self.haze_density * (1.0 + 3.0 * crate::rain::rain()), crate::envc::f32_or("EVOVIEW_HAZE_H", 180.0), self.haze_base,
                   crate::envc::f32_or("EVOVIEW_SKY", 1.0) * sky_k],
            iv_origin: self.iv_origin,
            iv_elev: self.iv_elev,
            // negative: the game's lighting (`amb` follows the sky itself;
            // EVOVIEW_GAME_AMBIENT scales it for A/B)
            misc: [if crate::grade::track_uses_game_grade() { -crate::envc::f32_or("EVOVIEW_GAME_AMBIENT", 1.0) } else { self.ambient * sky_k }, if lit && self.lit { 1.0 } else { 0.0 },
                   crate::envc::f32_or("EVOVIEW_GRASS_FADE0", self.grass_fade(view_proj)[0]),
                   crate::envc::f32_or("EVOVIEW_GRASS_FADE1", self.grass_fade(view_proj)[1])],
            light_vp: cam.light_vp,
            shadow: cam.shadow,
            grade: cam.grade,
            pigment: self.pigment,
            // w: emissive scale. The viewer's emissives are set by eye for the
            // daylight exposure; under the ~1000x night exposure they would
            // blow out, so they are divided back by most of it (strict SKY3).
            debug: [crate::envc::f32_or("EVOVIEW_TRACK_DEBUG", 0.0), if self.a2c { 1.0 } else { 0.0 },
                    self.facing,
                    if timed { crate::sky::exposure().powf(-crate::envc::f32_or("EVOVIEW_EMISSIVE_ADAPT", 0.8)) } else { 1.0 }],
            sky,
            lamp_grid: lamp_rect,
            // night IV: x its curve (10) x EVOVIEW_NIGHT_IV (unit guess)
            lamps: [lamp_info[0], lamp_info[1], lamp_k,
                    night * crate::envc::f32_or("EVOVIEW_NIGHT_IV", 0.01)],
            light_vp_far: cam.light_vp_far,
            shadow_far: cam.shadow_far,
            // y: EVOVIEW_CLOUD_STEPS (cloud raymarch steps, 0 = 40), + 1000 x
            // EVOVIEW_CLOUD_NOISE (1 = the old golden-ratio jitter, 2 = white
            // noise per frame: the default under DLSS)
            // w: frame number mod 4096 (LOD dither shift, cloud noise)
            // z: a golden-ratio step per frame for the cloud march's start
            // offset. It was time x 7.31, only ~0.05 a frame at 140 fps, so
            // TAA's short history never saw the full range and the dither
            // stayed on screen as a checkerboard over every cloud edge.
            haze2: {
                static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
                let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                [self.haze_start, crate::envc::f32_or("EVOVIEW_CLOUD_STEPS", 0.0) + 1000.0 * crate::envc::f32_or("EVOVIEW_CLOUD_NOISE",
                     if crate::dlss::wanted() { 2.0 } else { 0.0 }),
                 (n as f64 * 0.618_033_988_75).fract() as f32, (n % 4096) as f32]
            },
            // EVOVIEW_CLOUDS = coverage 0..1 (0 = clear sky)
            clouds: cam.clouds[0],
            clouds2: cam.clouds[1],
            clouds3: cam.clouds[2],
            clouds4: cam.clouds[3],
            clouds5: cam.clouds[4],
            // snapped to whole texels, so the map does not crawl as the eye moves
            cmap: {
                let t = CMAP_SPAN / CMAP_DIM as f32;
                let h = CMAP_SPAN * 0.5;
                let on = crate::envc::var("EVOVIEW_CLOUD_MAP").map_or(true, |v| v != "0");
                [(eye.x / t).round() * t - h, (eye.z / t).round() * t - h, CMAP_SPAN, if on { 1.0 } else { 0.0 }]
            },
            // w: the dry-line map is live
            wet: [crate::rain::surface_wetness(), crate::rain::rain(), crate::clouds::time(), if self.dry_on.get() { 1.0 } else { 0.0 }],
            light_vp_mid: cam.light_vp_mid,
            shadow_mid: cam.shadow_mid,
            light_vp_hero: cam.light_vp_hero,
            shadow_hero: cam.shadow_hero,
            // y: a headlight beam (or a jet) is lit somewhere
            // (w: an AC1 track's bias over the game's)
            lod: [crate::taa::track_mip_bias(), n_beams as f32, 0.0,
                  if crate::taa::track_mip_bias() == 0.0 { 1.0 } else { crate::taa::mip_bias() / crate::taa::track_mip_bias() }],
            atm: {
                let d = above.0;
                [d.x, d.y, d.z, if self.pano.on { 1.0 } else { 0.0 }]
            },
            // (x, z: track.wgsl's floor below the horizon)
            atm2: [floor, crate::envc::f32_or("EVOVIEW_ATM_K", 1.0) * crate::envc::f32_or("EVOVIEW_SKY", 1.0),
                   crate::envc::f32_or("EVOVIEW_SKY_FLOOR", 1.0), crate::weather::now().dull()],
            atm3: [crate::envc::f32_or("EVOVIEW_CLOUD_SUN", 2.5), crate::envc::f32_or("EVOVIEW_CLOUD_AMB", if self.pano.on { 0.6 } else { 1.0 }),
                   crate::envc::f32_or("EVOVIEW_CLOUD_SUN_EXT", 1.0), crate::envc::f32_or("EVOVIEW_CLOUD_POWDER", 0.5)],
            // ⚠ The 0.16 extinction scale is a guess (strict SKY4); seen
            // through, it gave thin, fuzzy, uniformly white puffs. Real
            // cumulus is optically thick (crisp edges, grey bases): 8x as
            // seen. The ground shadow keeps the old scale.
            // y: the share of TAA's mip bias see-through materials take (lod_bias)
            atm4: [if self.pano.on { crate::envc::f32_or("EVOVIEW_CLOUD_VIEW_DENSITY", 8.0) } else { 1.0 },
                   crate::envc::f32_or("EVOVIEW_SEETHROUGH_MIP_K", 1.0),
                   if timed { crate::sky::curves::GRASS_WRAP.at(crate::sky::now().zenith) } else { 0.1 },
                   if timed { crate::sky::curves::SURFACE_WRAP.at(crate::sky::now().zenith) } else { 0.0 }],
            beams,
            amb,
            // (x: its curve holds one value all night: in the atlas already)
            amb_night: [if timed { sky[3][3] / crate::skyamb::NIGHT_MULT } else { 0.0 },
                        if timed { crate::sky::low_sun_at(crate::sky::now().sun.y) } else { 1.0 } * weather.sun(),
                        1.0 / crate::taa::anisotropy(false) as f32, 0.0],
            high_sun: if timed {
                let s = crate::sky::now().sun;
                let [a, b] = [cam.clouds[0][0] + 0.5 * cam.clouds[0][1], cam.clouds[3][1]].map(|m| crate::skyamb::high_sun(s, m));
                [a, b, crate::skyamb::deck_ambient(s, &air).extend(crate::skyamb::eye()).into()]
            } else {
                [[0.0; 4], [0.0; 4], [0.0, 0.0, 0.0, crate::skyamb::eye()]]
            },
            boxes: {
                let (lo, hi) = crate::boxprobe::bounds(&self.boxes);
                // ⚠ rgb as it is, not x the fourth channel (it was, a guess):
                // at Spa at eight in the evening the boxes were 13 times too
                // dark with it
                let c = if timed { crate::sky::curves::BOX_REFLECTION.map(|c| c.at(crate::sky::now().zenith)) } else { [1.0; 4] };
                [[lo[0], lo[1], lo[2], self.boxes.len() as f32], [hi[0], hi[1], hi[2], 0.0], [c[0], c[1], c[2], 0.0]]
            },
            wx,
            // (once the cube is whole: render.rs)
            cube: if cam.clouds[5][2] > 0.0 {
                crate::probe::scenery_box(&cam.probe_box, if timed { crate::sky::now().sun.y } else { 1.0 }, crate::probe::car_view())
            } else {
                [[0.0; 4]; 4]
            },
            ground: [self.surface_at[0], self.surface_at[1], self.surface_at[2], crate::dyntrack::session_rubber() * crate::rain::rubber_left()],
            spots: told.vp,
            spot_heads: told.heads,
        };
        queue.write_buffer(&self.frame_buf, 0, bytemuck::bytes_of(&u));
        self.last_frame.set(Some(u));
        for (i, vp) in [cam.light_vp, cam.light_vp_far, cam.light_vp_mid].into_iter().enumerate() {
            let mut s = u;
            s.view_proj = vp;
            // no grass fade / LOD dithering by the light's "distance"
            s.misc[2] = 1.0e9;
            s.misc[3] = 1.0e9;
            queue.write_buffer(&self.shadow_bufs[i], 0, bytemuck::bytes_of(&s));
        }
        let radius = crate::envc::f32_or("EVOVIEW_GRASS_FADE1", 1.0e9);
        let s = carpet_scale(view_proj);
        // the view cone for the carpet's cell culling (EVOVIEW_CARPET_CULL=0
        // uploads all round, as before): forward, and the half-angle to the
        // screen's corner from the projection's x / y scales
        static CULL: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let view = CULL.get_or_init(|| crate::envc::var("EVOVIEW_CARPET_CULL").map_or(true, |v| v != "0")).then(|| {
            let (fx, fy) = (view_proj.row(0).truncate().length(), view_proj.row(1).truncate().length());
            let (tx, ty) = (1.0 / fx.max(1e-6), 1.0 / fy.max(1e-6));
            (crate::render::view_forward(view_proj), (tx * tx + ty * ty).sqrt().atan())
        });
        // the sets that re-sort this frame, side by side: Imola's three
        // with its vegetation scene took 2-3 ms in a row at every metre of
        // travel (every frame at speed)
        let due: Vec<&CarpetSet> = self.carpet.iter().filter(|c| c.due(eye, s, view)).collect();
        // (a small one is done before a thread for it has started)
        let (big, small): (Vec<&CarpetSet>, Vec<&CarpetSet>) = due.into_iter().partition(|c| c.rows.len() > 400_000);
        std::thread::scope(|sc| {
            for c in big.iter().skip(1) {
                sc.spawn(move || c.update(queue, eye, radius, s, view));
            }
            for c in big.first().into_iter().chain(&small) {
                c.update(queue, eye, radius, s, view);
            }
        });
        // what of it this very view sees (EVOVIEW_CARPET_RUNS=0: all of it)
        let whole = crate::envc::var("EVOVIEW_CARPET_RUNS").map_or(false, |v| v == "0");
        let r = [view_proj.row(0), view_proj.row(1), view_proj.row(2), view_proj.row(3)];
        let planes = [r[3] + r[0], r[3] - r[0], r[3] + r[1], r[3] - r[1], r[3]];
        for l in self.carpet.iter().flat_map(|c| &c.levels) {
            let mut runs = l.runs.lock().unwrap_or_else(|e| e.into_inner());
            if whole {
                *runs = vec![(0, l.count.get())];
            } else {
                runs_in_view(&l.segs.lock().unwrap_or_else(|e| e.into_inner()), &planes, &mut runs);
            }
        }
    }

    /// The sky's harmonics now (skyamb::rows).
    fn amb_rows(&self) -> [[f32; 4]; 4] {
        let (d, sun) = if crate::sky::active() { crate::sky::light_above() } else { (self.sun_dir, crate::skyamb::Air::CLEAR.sun) };
        crate::skyamb::rows(d, &crate::skyamb::Air::of(crate::weather::now().dull(), sun))
    }

    /// The sun's light (lux / 20000) and the open sky's radiance straight up:
    /// what the game's smoke is lit by (fx.wgsl game_smoke).
    pub fn smoke_light(&self) -> [glam::Vec3; 2] {
        let sky = crate::sky::block();
        let r = self.amb_rows();
        let v = |k: usize| glam::Vec3::new(r[k][0], r[k][1], r[k][2]);
        // the cube's 4th mip, looking up: the upward irradiance over pi
        let up = (v(0) * 0.886_227 - v(1) * 1.0233) / std::f32::consts::PI;
        [glam::Vec3::new(sky[1][0], 0.94 * sky[1][1], 0.84 * sky[1][2]) * (self.sun_e * sky[0][3]), up.max(glam::Vec3::ZERO)]
    }

    /// The light a white puff of smoke, dust or spray scatters outdoors, in
    /// the game's units: half the sun over pi (a sphere's worth of facings)
    /// plus the open sky's mean and what the ground sends back up.
    pub fn puff_light(&self) -> glam::Vec3 {
        use std::f32::consts::PI;
        let timed = crate::sky::active();
        let sky = crate::sky::block();
        let d = if timed { crate::sky::key_dir() } else { self.sun_dir };
        let sun = glam::Vec3::new(sky[1][0], 0.94 * sky[1][1], 0.84 * sky[1][2]) * (self.sun_e * sky[0][3]);
        let r = self.amb_rows()[0];
        let amb = glam::Vec3::new(r[0], r[1], r[2]) * (0.886_227 / PI);
        let ground = (sun * d.y.max(0.0) / PI + amb) * 0.1 * 0.5;
        sun * (0.5 / PI) + amb + ground
    }

    /// The open sky's harmonics x 1.75, as the frame last had them
    /// (skyamb::rows).
    pub fn sky_rows(&self) -> Option<[[f32; 4]; 4]> {
        self.last_frame.get().map(|u| u.amb)
    }

    /// The grass materials' distance fade (track.wgsl shade, frame.misc.zw):
    /// with EVOVIEW_VEG_FAR the vegetation distance's last 25 m (the carpet
    /// fades itself per tuft before that, at its lodOut), else the old
    /// 0.7..1 x the carpet's reach.
    fn grass_fade(&self, view_proj: glam::Mat4) -> [f32; 2] {
        if veg_far() {
            let v = crate::cull::view_distances().vegetation;
            [(v - 25.0).max(0.0), v.max(1.0)]
        } else {
            let r = self.carpet_reach * carpet_scale(view_proj);
            [r * 0.7, r]
        }
    }

    /// The meshes of `meshes` with batches of each phase (see `PhaseMeshes`).
    fn phase_meshes(&self, meshes: &[crate::render::GpuMesh]) -> std::sync::Arc<PhaseMeshes> {
        let at = |gi: usize| meshes.get(gi).map_or(0, |m| std::sync::Arc::as_ptr(&m.vertices) as usize);
        {
            let l = self.phase_meshes.read().unwrap_or_else(|e| e.into_inner());
            if l.key.0 == meshes.len() && l.key.1 == meshes.as_ptr() as usize && !meshes.is_empty()
                && l.key.2.iter().all(|&(gi, p)| at(gi) == p) {
                return l.clone();
            }
        }
        static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let on = *ON.get_or_init(|| crate::envc::var("EVOVIEW_TRACK_LISTS").map_or(true, |v| v != "0"));
        let mut phase: [Vec<u32>; 3] = Default::default();
        let rest = (0..meshes.len()).filter(|&gi| !on || !self.owns_mesh(&meshes[gi])).map(|gi| gi as u32).collect();
        let (mut first, mut last) = (None, None);
        for (gi, m) in meshes.iter().enumerate() {
            if m.extra.is_none() && on {
                continue;
            }
            if m.extra.is_some() {
                first.get_or_insert(gi);
                last = Some(gi);
            }
            for (k, ph) in [Blend::Opaque, Blend::Cutout, Blend::Alpha].into_iter().enumerate() {
                if !on || m.draws.iter().any(|d| self.blend(d.2) == Some(ph)) {
                    phase[k].push(gi as u32);
                }
            }
        }
        let ends = [first.unwrap_or(0), last.unwrap_or(0)].map(|gi| (gi, at(gi)));
        let l = std::sync::Arc::new(PhaseMeshes { key: (meshes.len(), meshes.as_ptr() as usize, ends), phase, rest });
        *self.phase_meshes.write().unwrap_or_else(|e| e.into_inner()) = l.clone();
        l
    }

    /// The meshes to walk for what the track's pipelines do not draw, in the
    /// scene's order (all of them with EVOVIEW_TRACK_LISTS=0: `owns_mesh`
    /// still tells).
    pub fn others(&self, meshes: &[crate::render::GpuMesh]) -> Vec<u32> {
        self.phase_meshes(meshes).rest.clone()
    }

    /// Every batch of this mesh is drawn by the track pipeline.
    pub fn owns_mesh(&self, m: &crate::render::GpuMesh) -> bool {
        m.extra.is_some() && m.draws.iter().all(|d| self.owns(d.2))
    }

    /// Draw every owned batch of `phase`, one pipeline switch for the lot.
    /// `count(mesh, default)` is the culler's visible instance count (the
    /// culler compacts visible instances into the mesh's instance buffer).
    pub fn draw_phase<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        meshes: &'a [crate::render::GpuMesh],
        phase: Blend,
        count: &dyn Fn(usize, u32) -> u32,
    ) {
        self.draw_phase_view(pass, meshes, phase, count, &|_| None, 0);
    }

    /// `inst`: another view's culled instance buffer per GPU mesh (None =
    /// the mesh's own); `view`: 0 the main camera, 1 the mirror camera,
    /// 2 the reflection probe's, 3 the rear-view camera's (the extra views
    /// draw no grass carpet).
    pub fn draw_phase_view<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        meshes: &'a [crate::render::GpuMesh],
        phase: Blend,
        count: &dyn Fn(usize, u32) -> u32,
        inst: &dyn Fn(usize) -> Option<&'a wgpu::Buffer>,
        view: usize,
    ) {
        self.draw_phase_part(pass, meshes, phase, count, inst, view, None, (0, u64::MAX));
    }

    /// The meshes the car's reflection cube draws with holes (cull.rs half_lost).
    pub fn set_half_lost(&self, v: Vec<usize>) {
        *self.half_lost.write().unwrap_or_else(|e| e.into_inner()) = v;
    }

    /// Where to cut the main view's opaque scenery into `n` runs of draws for
    /// as many threads, by last frame's draws: a run is (first, end) for
    /// `draw_run`, one after the other all of them in the order of
    /// `draw_phase`.
    pub fn cuts(&self, n: u64) -> Vec<(u64, u64)> {
        let t = self.main_draws[0].load(std::sync::atomic::Ordering::Relaxed);
        (0..n).map(|k| (t * k / n, if k + 1 == n { u64::MAX } else { t * (k + 1) / n })).collect()
    }

    /// Last frame's draws of the main view's opaque (0), cutout (1) or alpha
    /// (2) scenery.
    pub fn main_draws(&self, phase: usize) -> u64 {
        self.main_draws[phase].load(std::sync::atomic::Ordering::Relaxed)
    }

    /// One run (`cuts`) of the main view's opaque scenery.
    pub fn draw_run<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>, meshes: &'a [crate::render::GpuMesh], count: &dyn Fn(usize, u32) -> u32, run: (u64, u64)) {
        self.draw_phase_part(pass, meshes, Blend::Opaque, count, &|_| None, 0, None, run);
    }

    /// The main view's opaque scenery nearest first (`near`, metres), `fades`:
    /// does a placement of the mesh dither? `on` false: in the scene's order
    /// through one pipeline, as the other views (EVOVIEW_OPAQUE_WHOLE=0).
    pub fn set_order(&self, meshes: &[crate::render::GpuMesh], on: bool, near: &dyn Fn(usize) -> f32, fades: &dyn Fn(usize) -> bool, upright: &dyn Fn(usize) -> bool) {
        let mut o = self.order.write().unwrap_or_else(|e| e.into_inner());
        o.clear();
        let mut u = self.upright.write().unwrap_or_else(|e| e.into_inner());
        u.clear();
        if on {
            u.extend((0..meshes.len()).map(upright));
            let mut v: Vec<(f32, u32)> = self.phase_meshes(meshes).phase[phase_index(Blend::Opaque)].iter().map(|&gi| (near(gi as usize), gi)).collect();
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            o.extend(v.into_iter().map(|(_, gi)| (gi, fades(gi as usize), upright(gi as usize))));
        }
    }

    /// The main view's cutouts that are drawn in one pass, by mesh: small ones
    /// (far trees and bushes, a fence down the road), whose depth pass costs
    /// its triangles again and saves next to no shading.
    /// (Not the grass carpet: its far levels in one pass cost 0.7 ms more
    /// shading for the 0.4 ms of depth pass saved.)
    pub fn set_once(&self, once: impl Iterator<Item = bool>) {
        let mut o = self.once.write().unwrap_or_else(|e| e.into_inner());
        o.clear();
        o.extend(once);
    }

    /// The terrain's plants, in rings (`cull::RINGS`), for the main view.
    pub fn set_rings(&self, rings: &[(u32, crate::cull::Rings, bool, bool)]) {
        let mut r = self.rings.write().unwrap_or_else(|e| e.into_inner());
        r.clear();
        r.extend_from_slice(rings);
    }

    /// One step of the main view's cutouts, for the bench's split of the main
    /// pass (`CUT_PARTS`): 0 the scenery's depth, 1 its shading, 2 / 3 the
    /// grass carpet's.
    pub fn draw_cutout_part<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        meshes: &'a [crate::render::GpuMesh],
        count: &dyn Fn(usize, u32) -> u32,
        part: usize,
    ) {
        self.draw_phase_part(pass, meshes, Blend::Cutout, count, &|_| None, 0, Some(part), (0, u64::MAX));
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_phase_part<'a>(
        &'a self,
        pass: &mut wgpu::RenderPass<'a>,
        meshes: &'a [crate::render::GpuMesh],
        phase: Blend,
        count: &dyn Fn(usize, u32) -> u32,
        inst: &dyn Fn(usize) -> Option<&'a wgpu::Buffer>,
        view: usize,
        part: Option<usize>,
        run: (u64, u64),
    ) {
        if view == 2 && phase == Blend::Alpha && !self.cube_blended {
            return;
        }
        // the draw at hand in the phase's whole order; only those of `run`
        // are recorded
        let mut nth = 0u64;
        let vp = self.view_pipes.as_ref().filter(|_| view != 0);
        let pipe = match phase {
            Blend::Opaque => vp.map_or(&self.opaque, |p| &p[0]),
            Blend::Cutout => vp.map_or(&self.cutout, |p| &p[1]),
            Blend::Alpha => vp.map_or(&self.blended, |p| &p[2]),
            // tinted-transmission glass is a car feature; track glass is Alpha
            _ => return,
        };
        // (counted here and added once: several threads record views at once)
        let (mut n_draws, mut n_tris) = (0u64, 0u64);
        let lists = self.phase_meshes(meshes);
        let split = crate::render::track_split();
        // the main view's cutouts: depth, then shading (cut_pre)
        let two = self.cut_pre.as_ref().filter(|_| phase == Blend::Cutout && view == 0);
        let steps: [Option<&wgpu::RenderPipeline>; 2] = match two {
            Some((pre, eq)) => [Some(pre), Some(eq)],
            None => [Some(pipe), None],
        };
        // the main view's opaque scenery: nearest first, and without discards
        // what has none (`set_order`)
        let order = self.order.read().unwrap_or_else(|e| e.into_inner());
        let sorted = view == 0 && phase == Blend::Opaque && !order.is_empty();
        let up = self.upright.read().unwrap_or_else(|e| e.into_inner());
        let part_lost = self.half_lost.read().unwrap_or_else(|e| e.into_inner());
        let whole = if sorted {
            Some(&self.opaque_whole)
        } else {
            self.views_whole.as_ref().filter(|_| view != 0 && phase == Blend::Opaque && !up.is_empty())
        };
        let holes = |gi: usize| whole.is_none() || view == 2 && part_lost.contains(&gi);
        let steps = if let Some(w) = whole { [Some(&w[0]), Some(pipe)] } else { steps };
        // which cutouts go in one pass after all (`set_once`)
        let once = self.once.read().unwrap_or_else(|e| e.into_inner());
        let one = |gi: usize| two.is_some() && once.get(gi).copied().unwrap_or(false);
        let last: Option<&wgpu::RenderPipeline> = two.map(|_| pipe);
        let rings = self.rings.read().unwrap_or_else(|e| e.into_inner());
        let rings = if view == 0 && phase == Blend::Cutout { &rings[..] } else { &[][..] };
        'steps: for (step, pipe) in steps.into_iter().chain([last]).enumerate().filter_map(|(i, p)| Some((i, p?))) {
        let mut set = false;
        let mut cur: *const wgpu::RenderPipeline = pipe;
        // what never drops a pixel, by the side the card culls
        let sided = whole.filter(|_| step == 0);
        let mut last_group = usize::MAX;
        let mut geo: *const wgpu::Buffer = std::ptr::null();
        let list = if part.map_or(true, |p| p == step.min(1)) && !sorted { &lists.phase[phase_index(phase)][..] } else { &[][..] };
        // plants: their first ring with the others, then all of them ring by ring
        let further = (1..rings.first().map_or(0, |r| r.1.len())).flat_map(|k| rings.iter().map(move |r| (r.0 as usize, (true, true), k)))
            .filter(|_| !list.is_empty());
        for (gi, (fades, mirrored), ring) in list.iter().map(|&gi| (gi as usize, (holes(gi as usize), !up.get(gi as usize).copied().unwrap_or(false)))).chain(order.iter().filter(|_| sorted).map(|o| (o.0 as usize, (o.1, !o.2))))
            .map(|(gi, f)| (gi, f, 0)).chain(further) {
            let m = &meshes[gi];
            let Some(extra) = m.extra.as_ref() else { continue };
            // (the pipelines take the mesh's vertex one way or the other)
            if m.split.is_some() != split || one(gi) != (step == 2) {
                continue;
            }
            let n = count(gi, m.instance_count);
            let (from, n, lean) = match rings.iter().find(|r| r.0 as usize == gi) {
                Some((_, r, up, _)) => (if ring == 0 { 0 } else { r[ring - 1].min(n) }, r[ring].min(n), *up),
                None => (0, n, false),
            };
            if from >= n {
                continue;
            }
            let mut bound = false;
            for &(start, cnt, mi) in &m.draws {
                if self.blend(mi) != Some(phase) {
                    continue;
                }
                let Some(tm) = self.mats[mi].as_ref() else { continue };
                if whole.is_some() && (tm.whole && !fades && !(mirrored && tm.face != 0)) != (step == 0) {
                    continue;
                }
                nth += 1;
                if nth <= run.0 {
                    continue;
                }
                if nth > run.1 {
                    break 'steps;
                }
                if !set {
                    pass.set_pipeline(pipe);
                    pass.set_bind_group(0, self.view_bg(view), &[]);
                    set = true;
                }
                // a single-sided plant through the culling twin
                let twin = self.cut_front.as_ref().filter(|_| lean && tm.single && two.is_some()).map(|c| &c[step]);
                let want = twin.or(sided.map(|s| &s[tm.face])).unwrap_or(pipe);
                if !std::ptr::eq(cur, want) {
                    cur = want;
                    pass.set_pipeline(want);
                }
                if !bound {
                    // (meshes share their geometry buffers with their
                    // neighbours in the scene: render.rs GeomArena)
                    if !std::ptr::eq(geo, std::sync::Arc::as_ptr(&m.vertices)) {
                        match m.split.as_ref() {
                            Some((v, bones)) => {
                                pass.set_vertex_buffer(0, v.slice(..));
                                pass.set_vertex_buffer(3, bones.slice(..));
                            }
                            None => pass.set_vertex_buffer(0, m.vertices.slice(..)),
                        }
                        pass.set_vertex_buffer(2, extra.slice(..));
                        pass.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                        geo = std::sync::Arc::as_ptr(&m.vertices);
                    }
                    pass.set_vertex_buffer(1, inst(gi).unwrap_or(&m.instances).slice(..));
                    bound = true;
                }
                if last_group != mi {
                    pass.set_bind_group(1, &tm.group, &[]);
                    last_group = mi;
                }
                pass.draw_indexed(start..start + cnt, 0, from..n);
                n_draws += 1;
                n_tris += cnt as u64 / 3 * (n - from) as u64;
            }
        }
        // the carpet: with the other cutouts in each step, or in its own two
        // (CarpetPipes) once they are done
        let own = self.carpet_pipes.as_ref().filter(|_| phase == Blend::Cutout);
        if view == 0 && nth >= run.0 && nth < run.1 && (own.is_none() || two.map_or(true, |(_, eq)| std::ptr::eq(eq, pipe))) {
            let carpet_steps: [&wgpu::RenderPipeline; 2] = match own {
                Some(c) => [&c.depth, &c.shade],
                None => [pipe, pipe],
            };
            for (cs, cp) in carpet_steps.into_iter().take(if own.is_some() { 2 } else { 1 }).enumerate() {
                if part.map_or(false, |p| p != 2 + cs) {
                    continue;
                }
                let mut set = false;
                for l in self.carpet.iter().flat_map(|c| c.levels.iter()) {
                    let runs = l.runs.lock().unwrap_or_else(|e| e.into_inner());
                    if l.count.get() == 0 || runs.is_empty() {
                        continue;
                    }
                    let mut bound = false;
                    for &(start, cnt, mi) in &l.draws {
                        if self.blend(mi) != Some(phase) {
                            continue;
                        }
                        let Some(tm) = self.mats.get(mi).and_then(|m| m.as_ref()) else { continue };
                        if !set {
                            pass.set_pipeline(cp);
                            pass.set_bind_group(0, &self.frame_bg, &[]);
                            set = true;
                        }
                        if !bound {
                            pass.set_vertex_buffer(0, l.vertices.slice(..));
                            if let Some(b) = l.bones.as_ref() {
                                pass.set_vertex_buffer(3, b.slice(..));
                            }
                            pass.set_vertex_buffer(1, l.instances.slice(..));
                            pass.set_vertex_buffer(2, l.extra.slice(..));
                            pass.set_index_buffer(l.indices.slice(..), wgpu::IndexFormat::Uint32);
                            bound = true;
                        }
                        pass.set_bind_group(1, &tm.group, &[]);
                        for &(a, b) in runs.iter() {
                            pass.draw_indexed(start..start + cnt, 0, a..b);
                            n_draws += 1;
                            n_tris += cnt as u64 / 3 * (b - a) as u64;
                        }
                    }
                }
            }
        }
        }
        // (last: what stands on it hides most of it. In the main view after
        // the cutouts too: woods cover the hills)
        let last = if view == 0 { phase == Blend::Cutout && part.map_or(true, |p| p == 3) } else { phase == Blend::Opaque };
        let last = last && run.1 == u64::MAX;
        if view == 0 && run.1 == u64::MAX && part.is_none() {
            self.main_draws[phase_index(phase)].store(nth, std::sync::atomic::Ordering::Relaxed);
        }
        if let Some(g) = self.ground.as_ref().filter(|_| last) {
            let (d, t) = g.draw(pass, self.view_bg(view), view);
            n_draws += d;
            n_tris += t;
        }
        if last && crate::edit::on() {
            crate::edit::gpu::scene(|s| s.draw(pass, self.view_bg(view), view));
        }
        crate::bench::count_draws(view, n_draws, n_tris);
        if view == 0 {
            crate::bench::count(["track draws opaque", "track draws cutout", "track draws alpha"][phase_index(phase).min(2)], n_draws);
        }
    }

    /// The sky, after the opaque pass: fills every pixel nothing covered.
    /// Draws the cloud shadow map for this frame's constants (after
    /// `update`, before anything samples the track's frame).
    pub fn cloud_map_pass(&self, enc: &mut wgpu::CommandEncoder) {
        // (the game's clouds draw their own: skyclouds.rs)
        if self.clouds.is_some() {
            return;
        }
        let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("cloud shadow map"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &self.cmap_view,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::WHITE), store: wgpu::StoreOp::Store },
            })],
            ..Default::default()
        });
        p.set_pipeline(&self.cmap_pipe);
        p.set_bind_group(0, &self.cmap_bg, &[]);
        p.draw(0..3, 0..1);
    }

    /// The sky for this frame's constants (after `update`, before anything
    /// samples the track's frame): the clear sky, then the game's clouds,
    /// which take their light from it.
    pub fn sky_pano_pass(&self, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder) {
        let pn = &self.pano;
        let Some(u) = self.last_frame.get().filter(|_| pn.on) else { return };
        // The clear sky again only when something it is made of has changed (the
        // sun, the weather): 0.25 ms a frame for the same picture.
        // EVOVIEW_SKY_KEEP=0: every frame.
        let from = Some(u.sky_inputs());
        let kept = pn.sky_from.replace(from) == from && crate::envc::var("EVOVIEW_SKY_KEEP").map_or(true, |v| v != "0");
        if !kept {
            {
                let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("sky pano"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &pn.sky_view,
                        resolve_target: None,
                        ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                    })],
                    ..Default::default()
                });
                p.set_pipeline(&self.atm_pipe);
                p.set_bind_group(0, &self.pano_bg, &[]);
                p.draw(0..3, 0..1);
            }
            let size = wgpu::Extent3d { width: pn.w, height: pn.h, depth_or_array_layers: 1 };
            enc.copy_texture_to_texture(pn.sky.as_image_copy(), pn.sky_hist_tex.as_image_copy(), size);
        }
        crate::bench::mark(enc, "sky atm");
        if let (Some(c), Some(clear)) = (&self.clouds, &self.clear_sky) {
            c.frame(queue, enc, glam::Vec3::new(u.eye[0], u.eye[1], u.eye[2]), clear, !kept);
            self.sky_cube.draw(enc);
        }
        crate::bench::mark(enc, "sky clouds");
    }

    pub fn draw_sky<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>) {
        self.draw_sky_view(pass, 0);
        pass.set_pipeline(&self.clear);
        pass.draw(0..3, 0..1);
    }

    fn view_bg(&self, view: usize) -> &wgpu::BindGroup {
        match view {
            1 => &self.mirror_bg,
            2 => &self.probe_bg,
            3 => &self.rear_bg,
            _ => &self.frame_bg,
        }
    }

    pub fn draw_sky_view<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>, view: usize) {
        pass.set_pipeline(self.view_pipes.as_ref().filter(|_| view != 0).map_or(&self.sky, |p| &p[3]));
        pass.set_bind_group(0, self.view_bg(view), &[]);
        pass.draw(0..3, 0..1);
    }

    /// A mirror's camera on this frame's uniform (call after `update`);
    /// `rear`: the rear-view camera's own (drawn in the same frame).
    pub fn update_mirror(&self, queue: &wgpu::Queue, view_proj: glam::Mat4, eye: glam::Vec3, rear: bool) {
        let Some(mut u) = self.last_frame.get() else { return };
        // (of the main view's camera, before it is this one's)
        u.light_vp_hero = near_shadow_box(u.eye, u.view_proj, crate::sky::key_dir()).to_cols_array_2d();
        u.view_proj = view_proj.to_cols_array_2d();
        u.inv_view_proj = view_proj.inverse().to_cols_array_2d();
        u.eye = [eye.x, eye.y, eye.z, 1.0];
        // no TAA there: TAA's sharpening bias only aliased, and no resolve
        // to lay the air over it
        u.lod[0] = 0.0;
        u.cube[3][3] = 0.0;
        // (its roads by the game's shader for such views, and no sun's disc)
        u.lod[2] = 1.0;
        // nor the driven car's own shadow (the virtual mirror at Bathurst,
        // the sun ahead: a bare road)
        u.shadow_hero = [0.0; 4];
        // (track.wgsl mirror_fog)
        let sun = glam::Vec3::new(u.wx[8][3], u.wx[9][3], u.wx[10][3]);
        let above = if crate::sky::active() { crate::sky::light_above().1 } else { crate::skyamb::Air::CLEAR.sun };
        let air = crate::skyamb::Air::of(crate::weather::now().dull(), above);
        u.wx[1][3] = 1.0 + crate::skyamb::deck_ambient(sun, &air).dot(glam::Vec3::new(0.2127, 0.7152, 0.0722));
        queue.write_buffer(if rear { &self.rear_buf } else { &self.mirror_buf }, 0, bytemuck::bytes_of(&u));
    }

    /// The far cascade's pass draws on `vp`: not the map the frame reads
    /// while the next one is being made (farmap.rs).
    pub fn update_lamp(&self, queue: &wgpu::Queue, job: usize, vp: glam::Mat4) {
        let Some(mut s) = self.last_frame.get() else { return };
        s.view_proj = vp.to_cols_array_2d();
        s.misc[2] = 1.0e9;
        s.misc[3] = 1.0e9;
        queue.write_buffer(&self.shadow_bufs[3 + job], 0, bytemuck::bytes_of(&s));
    }

    /// Lamp `i` has shadow map `map` (track.wgsl lamp_shadow), or none.
    pub fn lamp_map(&self, queue: &wgpu::Queue, i: usize, map: Option<usize>) {
        let v = map.map_or(1.5, |m| 2.0 + m as f32);
        let Some(b) = &self.lamp_buf else { return };
        queue.write_buffer(b, (i * 64 + 13 * 4) as u64, bytemuck::bytes_of(&v));
    }

    pub fn update_far(&self, queue: &wgpu::Queue, vp: glam::Mat4) {
        let Some(mut s) = self.last_frame.get() else { return };
        s.view_proj = vp.to_cols_array_2d();
        s.misc[2] = 1.0e9;
        s.misc[3] = 1.0e9;
        queue.write_buffer(&self.shadow_bufs[1], 0, bytemuck::bytes_of(&s));
    }

    /// A reflection-probe face's camera on this frame's uniform.
    pub fn update_probe(&self, queue: &wgpu::Queue, view_proj: glam::Mat4, eye: glam::Vec3) {
        let Some(mut u) = self.last_frame.get() else { return };
        // (of the main view's camera, before it is this one's)
        u.light_vp_hero = near_shadow_box(u.eye, u.view_proj, crate::sky::key_dir()).to_cols_array_2d();
        u.view_proj = view_proj.to_cols_array_2d();
        u.inv_view_proj = view_proj.inverse().to_cols_array_2d();
        u.eye = [eye.x, eye.y, eye.z, 1.0];
        // without the car's own shadow, as the game's cube: the car is not in
        // it, and the dark patch filled the view down, so everything on the
        // car that faces the road reflected the shade
        u.shadow_hero = [0.0; 4];
        // unexposed: the car shader reads it as light, and exposes it with
        // the car (HDR, tonemap() then only scales)
        u.grade[0] = 1.0;
        // nor the sun's disc: the game's sky shader draws it in the main view
        // only (04a02080, MainPass) - it stood on tyres and wet paint as a
        // sharp second highlight
        // (the game reads every map of its cube two levels blurrier:
        // globalMaterialMipBias and albedoMipBias are 2 in that pass)
        (u.lod[0], u.lod[3]) = (crate::envc::f32_or("EVOVIEW_PROBE_MIP", 2.0), 1.0);
        u.cube[3][3] = 0.0;
        u.lod[2] = 2.0;
        u.wx[1][3] = crate::skyfog::sky_haze(&self.air, crate::weather::now().dull());
        queue.write_buffer(&self.probe_buf, 0, bytemuck::bytes_of(&u));
    }
}

/// EVOVIEW_TRACKMAT_CLASSMAP (see its use): (lower-case substring, colour).
fn classmap() -> Option<&'static Vec<(String, [f32; 3])>> {
    static MAP: std::sync::OnceLock<Option<Vec<(String, [f32; 3])>>> = std::sync::OnceLock::new();
    MAP.get_or_init(|| {
        let p = crate::envc::var("EVOVIEW_TRACKMAT_CLASSMAP").ok()?;
        let t = std::fs::read_to_string(p).ok()?;
        Some(t.lines().filter_map(|l| {
            let (k, v) = l.split_once('\t')?;
            let c: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            (c.len() == 3 && !k.is_empty()).then(|| (k.to_lowercase().replace('/', "\\"), [c[0], c[1], c[2]]))
        }).collect())
    }).as_ref()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Eifel's tarmac_no_lines: the dashed line is there once across the
    /// road, 1.3 pictures along from the mesh's edge.
    #[test]
    fn a_road_line_is_not_repeated_across_the_road() {
        let mut m = MaterialEntry::default();
        m.colors.insert("Blue_UVpan".into(), vec![1.3, 0.0]);
        m.params.insert("Blue_UVcropU".into(), 1.0);
        assert_eq!(uv_place(&m, "Blue"), ([0.0, 0.0, 1.3, 0.0], 1.0));
        assert_eq!(uv_place(&m, "Red"), ([0.0; 4], 0.0));
        // a turn only counts when it is switched on
        m.params.insert("Red_UVRotationAngle".into(), 90.0);
        assert_eq!(uv_place(&m, "Red").0, [0.0; 4]);
        m.params.insert("Red_RotateUV".into(), 1.0);
        let r = uv_place(&m, "Red").0;
        assert!((r[0] + 1.0).abs() < 1e-6 && (r[1] - 1.0).abs() < 1e-6);
    }

    #[test]
    fn specular_occlusion_survives_its_four_bits() {
        let back = |q: f32| if q > 10.5 { 1.5f32.powf(q - 10.0) } else { q * 0.1 };
        for k in [0.0, 0.3, 0.5, 1.0, 1.5, 7.66] {
            let q = spec_occ_code(k);
            assert!((0.0..=15.0).contains(&q) && (back(q) - k).abs() <= 0.01 + k * 0.02, "{k} -> {q} -> {}", back(q));
        }
        assert_eq!((spec_occ_code(-1.0), spec_occ_code(100.0)), (0.0, 15.0));
    }

    /// glass_blend.material's opacity map is named, switched off, and the
    /// layer's counts instead; a cut-out or a map in use keeps its own.
    #[test]
    fn a_blended_material_uses_its_opacity_map_under_its_flag() {
        let of = |shader: &str, blend: f32, has: Option<f32>, slot: Option<usize>| {
            let mut m = MaterialEntry { shader: Some(shader.into()), ..Default::default() };
            m.slots.insert("Base_OpacityMap".into(), 4);
            m.slots.insert("Red_OpacityMap".into(), 5);
            m.params.insert("__blend".into(), blend);
            if let Some(h) = has {
                m.params.insert("Base_HasOpacityMap".into(), h);
            }
            unused_opacity(&m, slot)
        };
        assert!(of("UberSplatmap", 2.0, Some(0.0), Some(4)) && of("UberSplatmap", 3.0, Some(0.0), Some(4)));
        assert!(!of("UberSplatmap", 2.0, Some(1.0), Some(4)) && !of("UberSplatmap", 2.0, None, Some(4)));
        assert!(!of("UberSplatmap", 1.0, Some(0.0), Some(4)), "a cut-out");
        assert!(!of("UberSplatmap", 2.0, Some(0.0), Some(5)) && !of("UberSplatmap", 2.0, Some(0.0), None), "another map");
        assert!(!of("UberVehicle", 2.0, Some(0.0), Some(4)) && !of("Fence", 2.0, Some(0.0), Some(4)));
    }

    /// The first cascade of the game's own frames: Imola's pit lane in a
    /// capture (40 degrees high), and the cockpit in Spa's rain (55).
    #[test]
    fn the_shadow_box_of_a_mirror_is_the_games_first_cascade() {
        use glam::Vec3;
        let of = |eye: Vec3, dir: Vec3, fov: f32, sun: Vec3| {
            let vp = glam::Mat4::perspective_infinite_rh(fov.to_radians(), 3424.0 / 1353.0, 0.1) * glam::Mat4::look_to_rh(eye, dir, Vec3::Y);
            near_shadow_box([eye.x, eye.y, eye.z, 1.0], vp.to_cols_array_2d(), sun)
        };
        let r = |b: &glam::Mat4| 1.0 / b.transform_vector3(Vec3::Y).length();
        let b = of(Vec3::new(-64.667, 1.772, 183.041), Vec3::new(0.7422, -0.27439, -0.61141), 40.0, Vec3::new(-0.31989, 0.81402, 0.48481));
        assert!((r(&b) - 57.1).abs() < 0.3 && b.transform_point3(Vec3::new(-45.5, -5.3, 167.3)).length() < 0.01, "{} {b}", r(&b));
        let spa = of(Vec3::new(-1112.84, 121.63, -1960.77), Vec3::new(-0.53544, 0.01845, -0.84437), 55.0, Vec3::new(-0.5562, 0.69321, 0.45836));
        assert!((r(&spa) - 0.5 / 0.006467).abs() < 0.3, "{}", r(&spa));
        // 40 m behind that car there are shadows, 80 m behind none
        let back = |m: f32| spa.transform_point3(Vec3::new(-1112.84 + 0.53544 * m, 120.0, -1960.77 + 0.84437 * m)).abs().max_element();
        assert!(back(40.0) < 1.0 && back(80.0) > 1.0, "{} {}", back(40.0), back(80.0));
    }

    fn mat(shader: &str, params: &[(&str, f32)], colors: &[(&str, &[f32])]) -> MaterialEntry {
        MaterialEntry {
            file: "x.material".into(),
            path: String::new(),
            shader: Some(shader.into()),
            slots: Default::default(),
            params: params.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            colors: colors.iter().map(|(k, v)| (k.to_string(), v.to_vec())).collect(),
        }
    }

    #[test]
    fn probe_layers_at_the_games_heights() {
        // Imola's volumes and the capture's constants (lower 3 m, mid 8 m)
        let h = probe_read_heights([1.5, 5.5, 13.5]);
        for (a, b) in h.iter().zip([1.0, 3.0, 3.0 + 5.0 * 2.0 / 3.0]) {
            assert!((a - b).abs() < 1e-4, "{h:?}");
        }
        // nonsense heights stay as they are
        assert_eq!(probe_read_heights([0.0, 5.5, 13.5]), [0.0, 5.5, 13.5]);
    }

    #[test]
    fn micro_shadows_are_the_materials_own() {
        let u = |s: &str, ps: &[(&str, f32)]| TrackMatUniform::from_entry(&mat(s, ps, &[]), &Slots::default(), false).0.micro;
        assert_eq!(u("Subsurface", &[("MicroShadows", 0.9), ("Base_MicroShadows", 0.225)]), [0.9; 4]);
        assert_eq!(u("UberMaterial", &[("MicroShadows", 0.5), ("Base_MicroShadows", 0.225), ("Green_MicroShadows", 1.0)]),
                   [0.225, 0.0, 1.0, 0.0]);
    }

    /// A constant layer mix of zeros is the base alone (the flags of the Red
    /// Bull Ring); without a source of weights it is Red, as is an AC1 one's.
    #[test]
    fn no_layer_where_the_mix_is_zero() {
        let s = Slots { red: Some(0), ..Default::default() };
        let u = |ps: &[(&str, f32)], cs: &[(&str, &[f32])]| TrackMatUniform::from_entry(&mat("UberBiplanarMaterial", ps, cs), &s, false).0.splat_const;
        assert_eq!(u(&[("Blue_Enable", 1.0), ("Splatmap_UseConstant", 1.0)], &[])[..3], [0.0; 3]);
        assert_eq!(u(&[("Blue_Enable", 1.0), ("Splatmap_UseConstant", 1.0)], &[("Splatmap_Constant", &[0.0, 0.0, 1.0])])[..3], [0.0, 0.0, 1.0]);
        assert_eq!(u(&[("Red_Enable", 1.0)], &[])[..3], [1.0, 0.0, 0.0]);
        assert_eq!(u(&[("Red_Enable", 1.0), ("Splatmap_UseConstant", 1.0), ("ac1", 1.0)], &[])[..3], [1.0, 0.0, 0.0]);
    }

    #[test]
    fn layers_laid_by_the_world() {
        let s = Slots { red: Some(0), ..Default::default() };
        let u = |sh: &str, ps: &[(&str, f32)]| {
            let mut p = vec![("Red_Enable", 1.0), ("Red_UVchannel", 2.0), ("Splatmap_UseHeightBlend", 1.0)];
            p.extend_from_slice(ps);
            TrackMatUniform::from_entry(&mat(sh, &p, &[("Red_TriplanarScale", &[0.3, 0.0, 0.2]), ("Red_UVscale", &[4.0, 5.0])]), &s, false).0
        };
        let near = |a: [f32; 4], b: [f32; 4]| assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-5), "{a:?} {b:?}");
        // from above by x and z, from three sides on walls; 0.01 on every scale
        near(u("UberBiplanarMaterial", &[("Red_Triplanar", 1.0)]).red_uv, [0.31, 0.21, 100.0, 0.01]);
        near(u("UberMaterial", &[("Red_Triplanar", 1.0)]).red_uv, [0.31, 0.21, 200.0, 0.01]);
        // the editor's older switch does nothing; AC1's own layers as before
        near(u("UberMaterial", &[("Red_WorldAlign", 1.0)]).red_uv, [4.0, 5.0, 0.0, 2.0]);
        near(u("UberMaterial", &[("Red_Triplanar", 1.0), ("ac1", 1.0)]).red_uv, [4.0, 5.0, 0.3, 2.0]);
        // which maps have their z rebuilt; no blend by height in this shader
        let u = u("UberMaterial", &[("Red_PackedNormal", 1.0), ("Blue_PackedNormal", 1.0), ("Red_Reflectance", 0.2), ("Blue_Reflectance", 1.5)]);
        assert_eq!((u.layer_ns[3], u.splat[3]), (1.0 + 2.0 + 8.0, 1.0));
        assert_eq!(u.layer_rough[3], 51.0 + 255.0 * 65536.0);
        // Bathurst's walls: the roughness map repeats more often than the
        // picture; on the second set of UVs it is below 0
        let m = |ch: f32| mat("UberMaterial", &[("Base_CustomPbrUV", 1.0), ("Base_UVchannelPbr", ch)], &[("Base_UVscalePbr", &[1.69, 4.98])]);
        let dt = |ch: f32| TrackMatUniform::from_entry(&m(ch), &s, false).0.rough_uv;
        assert_eq!((dt(0.0), dt(1.0)), ([1.69, 4.98, 0.0, 0.0], [-1.69, 4.98, 0.0, 0.0]));
    }

    #[test]
    fn lamps_go_round_the_ground() {
        let w = |sh: &str, ac1: f32| TrackMatUniform::from_entry(&mat(sh, &[("ac1", ac1)], &[]), &Slots { base: Some(0), ..Default::default() }, false).0.gi[3];
        for sh in ["UberBiplanarMaterial", "DynamicTrack", "DynamicTrackMultilayer", "Fence", "InteriorMapping"] {
            assert_eq!(w(sh, 0.0), -1.0, "{sh}");
        }
        assert_eq!((w("UberMaterial", 0.0), w("UberInteriorMaterial", 0.0), w("UberBiplanarMaterial", 1.0)), (0.0, 0.0, 0.0));
    }

    #[test]
    fn grass_tint_is_a_colour() {
        // Basecolor is a vector: read as a number it was missing, and the
        // tufts came out at half the ground's brightness
        let m = mat("Grass", &[("Pigment_Enable", 1.0), ("LightWrap", 1.0), ("SunElevationParams_LightWrapEnable", 1.0),
                               ("SunElevationParams_LightWrapMultiply", 1.0), ("blendMode", 4.0)],
                    &[("Basecolor", &[1.9989271, 1.9989271, 1.9989271])]);
        let (u, _) = TrackMatUniform::from_entry(&m, &Slots { base: Some(0), ..Default::default() }, true);
        assert!((u.base[0] - 1.9989).abs() < 1e-3, "{:?}", u.base);
        assert_eq!((u.wrap[0], u.gi), (1.0, [0.0, 1.0, 0.0, 1.0]));
        // cullMode 0: single-sided
        assert_eq!(u.extra[3] as u32 & 48, 16);
        // the ground's colour in full, or as much as the material says
        assert_eq!(u.scf[3], 1.0);
        let m = mat("Grass", &[("Pigment_Enable", 1.0), ("Pigment_BaseColorIntensity", 0.8)], &[]);
        assert_eq!(TrackMatUniform::from_entry(&m, &Slots { base: Some(0), ..Default::default() }, true).0.scf[3], 0.8);
    }

    #[test]
    fn tree_colours_and_shade() {
        // Imola's beech
        let p = [("Pigment_Enable", 1.0), ("Pigment_BaseColorIntensity", 1.0), ("Pigment_SubsurfaceIntensity", 0.5),
                 ("Modulation_BaseColor", 1.0), ("Subsurface_Amount", 1.0), ("Subsurface_ShadowFactor", 0.4),
                 ("Subsurface_HeightShadowFactor", 0.9), ("Subsurface_UseAmbientOcclusion", 1.0),
                 ("Subsurface_AmbientOcclusionIntensity", 0.5), ("Subsurface_AmbientOcclusionOffset", 0.1)];
        let c: [(&str, &[f32]); 2] = [("Basecolor", &[1.4, 1.5, 1.3]), ("Pigment_ColorVar7", &[0.45, 0.53, 0.4])];
        let s = Slots { base: Some(0), blue: Some(1), ..Default::default() };
        let (u, _) = TrackMatUniform::from_entry(&mat("Subsurface", &p, &c), &s, false);
        assert_eq!((u.base[1], u.extra[1], u.scf[3]), (1.5, 0.5, 1.0));
        assert_eq!(u.sss, [0.4, 0.9, 0.5, 0.1]);
        assert_eq!(u.vars[7][..3], [0.45, 0.53, 0.4]);
        // no colour variants: white, so the shader's pick changes nothing
        let (u, _) = TrackMatUniform::from_entry(&mat("Subsurface", &p[1..], &c), &s, false);
        assert_eq!(u.vars, [[1.0; 4]; 8]);
    }

    #[test]
    fn cutouts_as_the_game_reads_them() {
        let s = Slots { base: Some(0), ..Default::default() };
        let u = |ps: &[(&str, f32)]| {
            let (u, _) = TrackMatUniform::from_entry(&mat("Grass", ps, &[]), &s, false);
            (u.ao[2], u.surf[3], u.surf[2])
        };
        // alpha test: cut where the coverage is a half; dithered otherwise
        assert_eq!(u(&[("blendMode", 4.0), ("__blend", 4.0), ("__a2c_scale", 2.0)]), (-1.0, 0.25, 1.0));
        assert_eq!(u(&[("blendMode", 2.0), ("__blend", 1.0), ("__a2c_scale", 2.0), ("__a2c_cutoff", 0.25)]), (2.0, 0.5, 1.0));
        // a tree of Bathurst: its own values for the plain test
        assert_eq!(u(&[("blendMode", 2.0), ("__blend", 1.0), ("__a2c_scale", 3.0), ("__at_scale", 1.25)]), (-1.0, 0.4, 1.0));
        // a normal map read the other way round
        assert_eq!(u(&[("NormalScale", -1.0)]).2, -1.0);
        assert_eq!(["low", "", "high", "ultra", "1.25", "3"].map(preset_density), [0.15, 0.35, 0.75, 1.0, 0.75, 1.0]);
        // (Brands Hatch's verges on Medium: the setting's share to 60 m)
        assert_eq!([1.0, 0.8, 0.4, 0.3].map(|l| level_density(l, 0.35)), [0.35, 0.35, 0.35, 0.3]);
        // (a narrow view keeps props' levels further out, not the grass's)
        assert_eq!([1.0, 1.6, 0.5].map(carpet_lod_scale), [1.0, 1.0, 0.5]);
    }

    #[test]
    fn plants_and_cloth_have_one_layer() {
        // a tree of Bathurst, a layered shader's names beside its own
        let mut m = mat("Subsurface", &[("Base_Reflectance", 0.5), ("Reflectance", 0.12), ("Base_NormalScale", 1.0), ("NormalScale", -2.0),
            ("HasBaseColorMap", 1.0), ("Base_HasBaseColorMap", 1.0), ("HasNormalMap", 0.0), ("Modulation_BaseColor", 1.0),
            ("Red_Enable", 1.0), ("Subsurface_Amount", 0.4), ("Subsurface_AmountInTextureAlpha", 1.0)],
            &[("Basecolor", &[0.78, 0.78, 0.69]), ("Base_Basecolor", &[0.4; 3]), ("Subsurface_Color", &[1.0, 0.9, 0.8])]);
        for (i, k) in ["Base_BaseColorMap", "txDiffuse", "NormalMap", "SpatMap", "Red_BaseColorMap"].iter().enumerate() {
            m.slots.insert(k.to_string(), i);
        }
        let layered = MaterialEntry { shader: Some("UberMaterial".into()), ..m.clone() };
        single_layer(&mut m);
        assert_eq!(m.slots.iter().map(|(k, i)| (k.as_str(), *i)).collect::<Vec<_>>(), [("txDiffuse", 1)]);
        let u = TrackMatUniform::from_entry(&m, &Slots { base: m.slot(&["txDiffuse"]), ..Default::default() }, false).0;
        assert_eq!((u.surf[1], u.surf[2], u.base[0], u.splat[0]), (0.12, -2.0, 0.78, 0.0));
        // no map of the light through it: its colour, and all of the amount
        assert_eq!((u.blue, u.layer_rough[0]), ([1.0, 0.9, 0.8, 1.4], 0.0));
        let mut same = layered.clone();
        single_layer(&mut same);
        assert_eq!(same.slots.len(), layered.slots.len());
    }

    #[test]
    fn signal_lamps_stay_dark() {
        // Oulton Park's marshal panel, Sebring's unnamed one, a green one
        assert!(signal_lamp("dlp_light 1", [1.0, 0.0, 0.967]));
        assert!(signal_lamp("New light 4", [1.0, 0.0, 0.924]));
        assert!(signal_lamp("light_dlp_right", [0.0, 1.0, 0.655]));
        // Monza's street lamps and a violet-ish white
        assert!(!signal_lamp("New light 1", [1.0, 0.741, 0.33]));
        assert!(!signal_lamp("box_light", [1.0, 0.85, 1.0]));
    }

    #[test]
    fn screens_props_and_lamps() {
        let u = |s: &str, ps: &[(&str, f32)], cs: &[(&str, &[f32])], base| TrackMatUniform::from_entry(
            &mat(s, ps, cs), &Slots { base, ..Default::default() }, false).0;
        // the garages' TV: 64 frames in 8 s, giving off 0.05 of its colour
        let p = [("Flipbook_Enable", 1.0), ("Flipbook_Columns", 8.0), ("Flipbook_Rows", 8.0), ("Flipbook_Duration", 8.0),
                 ("Flipbook_FrameBlending", 1.0), ("Emissive_Intensity", 0.05), ("Emissive_UseBaseColorAsEmissive", 1.0),
                 ("Base_EmissiveIntensity", 0.5)];
        let t = u("Particle", &p, &[], Some(0));
        assert_eq!((t.flip, t.emit[0]), ([8.0, 8.0, 8.0, 1.0], 2.0));
        assert!((t.emissive[3] + 2.05).abs() < 1e-5);
        // a barrier post is metal, its glow the map x the colour
        let t = u("UberInteriorMaterial", &[("Base_Metalness", 1.0), ("RedIgnore_Metalness", 1.0), ("Red_Metalness", 1.0),
            ("Base_HasEmissiveMap", 1.0), ("Modulation_BaseEmissive", 1.0), ("Base_EmissiveIntensity", 15.0)], &[], Some(0));
        assert_eq!((t.metal, t.emit[0], t.emissive[3]), ([1.0, 0.0, 0.0, 0.0], 5.0, -17.0));
        // the refuelling cart's colours; a grass card's Pigment is another
        let p = [("Pigment_Enable", 1.0), ("Pigment_BaseColorIntensity", 1.0), ("Pigment_MaskMap", 1.0)];
        let c: [(&str, &[f32]); 1] = [("Pigment_ColorVar5", &[0.4263, 0.4263, 0.4263])];
        let t = u("UberInteriorMaterial", &p, &c, Some(0));
        assert_eq!((t.maps[2], t.maps[3], t.vars[5][0]), (1.0, 1.0, 0.4263));
        assert_eq!(u("Grass", &p, &c, Some(0)).maps[2], 0.0);
        // Paul Ricard's white run-off: 0.7 of the way back to the base's
        // roughness; a strength of 0 is all the way
        let p = [("Detail_Enable", 1.0), ("Detail_Roughness", 1.0), ("Detail_RoughnessStrenght", 0.7)];
        assert_eq!(u("UberBiplanarMaterial", &p, &[], Some(0)).detail[2..], [0.7, 0.0]);
        assert_eq!(u("UberBiplanarMaterial", &p[..2], &[], Some(0)).detail[2], 1.0);
        assert_eq!(u("UberBiplanarMaterial", &p[..1], &[], Some(0)).detail[2], 0.0);
    }

    #[test]
    fn road_wetness_rows() {
        // Imola's tarmac
        let m = mat("DynamicTrack", &[("Wetness_Porosity", 0.9), ("Wetness_MinimumRoughness", 0.03), ("Wetness_WetRoughness", 0.1),
                                      ("Wetness_PuddleRoughness", 0.45), ("Wetness_WetnessStart", 0.1), ("Wetness_WetnessFull", 0.65),
                                      ("Wetness_RampShape", 0.65), ("Water_WetnessRange", 0.55), ("Water_PuddlesFull", 0.9),
                                      ("Water_PuddlesRampShape", 0.055), ("Water_PuddlesMultiplier", 1.0), ("Water_Reflectance", 0.5)], &[]);
        let s = Slots { base: Some(0), dt: true, ..Default::default() };
        let (u, _) = TrackMatUniform::from_entry(&m, &s, false);
        assert_eq!(u.dmask[2], -2.0);
        assert!((u.wind[0][1] - 0.13).abs() < 1e-6 && u.wind[0][3] == 0.045 && u.wind[1][3] == 0.55 && u.wind[2][0] == 0.9);
        // a road without the settings keeps evoview's own rule
        let (u, _) = TrackMatUniform::from_entry(&mat("DynamicTrack", &[], &[]), &s, false);
        assert_eq!((u.dmask[2], u.wind), (-1.0, [[0.0; 4]; 3]));
    }
}

#[cfg(test)]
mod carpet_tests {
    use super::*;

    #[test]
    fn runs_hold_all_that_is_in_view() {
        // squares of 4 m in a ring round the eye, in bearing order
        let mut segs = Vec::new();
        for k in 0..360u32 {
            let a = (k as f32).to_radians();
            let c = glam::Vec3::new(a.sin(), 0.0, a.cos()) * (10.0 + (k * 7 % 90) as f32);
            segs.push(CarpetSeg { at: k * 100, end: k * 100 + if k % 5 == 0 { 0 } else { 100 }, lo: c - glam::Vec3::new(2.0, 0.1, 2.0), hi: c + glam::Vec3::new(2.0, 0.1, 2.0) });
        }
        let vp = glam::Mat4::perspective_infinite_rh(1.0, 2.4, 0.1) * glam::Mat4::look_to_rh(glam::Vec3::Y, glam::Vec3::Z, glam::Vec3::Y);
        let r = [vp.row(0), vp.row(1), vp.row(2), vp.row(3)];
        let mut runs = Vec::new();
        runs_in_view(&segs, &[r[3] + r[0], r[3] - r[0], r[3] + r[1], r[3] - r[1], r[3]], &mut runs);
        let drawn: u32 = runs.iter().map(|r| r.1 - r.0).sum();
        assert!(drawn > 5_000 && drawn < 18_000, "{drawn}");
        for s in segs.iter().filter(|s| s.end > s.at) {
            // every corner on screen is in a run
            for k in 0..8 {
                let p = glam::Vec3::select(glam::BVec3::new(k & 1 > 0, k & 2 > 0, k & 4 > 0), s.lo, s.hi);
                let q = vp * p.extend(1.0);
                if q.w > 0.0 && q.x.abs() < q.w && q.y.abs() < q.w {
                    assert!(runs.iter().any(|r| r.0 <= s.at && r.1 >= s.end));
                }
            }
        }
    }
}
