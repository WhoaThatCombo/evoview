//! Window, device, pipeline, draw loop.
//!
//! Scene upload and pipeline creation are shared with the headless screenshot
//! path (shot.rs) so both render exactly the same thing - a screenshot that
//! did not match the window would be worthless for checking anything.

use crate::asset::Car;
use crate::material::{Blend, Materials};
use crate::camera::{Fly, Orbit};
use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use std::sync::Arc;
use wgpu::util::DeviceExt;
use std::collections::HashSet;
use winit::{
    event::{ElementState, Event, MouseButton, MouseScrollDelta, WindowEvent},
    keyboard::{KeyCode, PhysicalKey},
    event_loop::EventLoop,
    window::WindowBuilder,
};

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Uniforms {
    pub view_proj: [[f32; 4]; 4],
    pub eye: [f32; 4],
    /// xyz ground centre, w plane height
    pub ground: [f32; 4],
    /// xy car half-extents (contact shadow), z shadow strength, w floor radius
    pub extent: [f32; 4],
    /// x = 1 outdoor / track, 0 studio / car
    /// y = 1 lit, 0 unlit albedo
    pub mode: [f32; 4],
    /// World -> light clip, for the sun shadow map.
    pub light_vp: [[f32; 4]; 4],
    /// x = shadows on, y = depth bias, z = world metres per shadow texel,
    /// w = the normal offset in metres (track shader; uniforms_shadowed).
    pub shadow: [f32; 4],
    /// x = exposure multiplier, y = 1 use the game's grading LUT (0 = ACES),
    /// z = which LUT (0 studio, 1 outdoor), w = studio softbox rig scale.
    pub grade: [f32; 4],
    /// Effects state for the frame (lights::fx_block).
    pub fx: [[f32; 4]; crate::lights::FX_VEC4],
    /// Time of day (sky::Sky::pack): key light dir + strength, key colour +
    /// sky multiplier, sky zenith colour + night, horizon colour + night IV.
    pub sky: [[f32; 4]; 4],
    /// The far shadow cascade (layer 1 of the shadow map): world -> light
    /// clip, and x on, y depth bias, z metres per texel, w radius covered.
    pub light_vp_far: [[f32; 4]; 4],
    pub shadow_far: [f32; 4],
    /// the cloud deck (clouds.rs CloudGpu::block), for cloud shadows on cars
    pub clouds: [[f32; 4]; 6],
    /// rain on the glass and the wipers (rain.rs Rain::block)
    pub rain: [[f32; 4]; crate::rain::ROWS],
    /// The middle cascade (layer 2): world -> light clip, and x on, y depth
    /// bias, z metres per texel, w normal offset (m).
    pub light_vp_mid: [[f32; 4]; 4],
    pub shadow_mid: [f32; 4],
    /// The driven car's hero map (a HERO_DIM texture of its own): world
    /// -> light clip, and x on, y depth bias, z metres per texel, w normal
    /// offset (m). The car casts into this one only.
    pub light_vp_hero: [[f32; 4]; 4],
    pub shadow_hero: [f32; 4],
    /// The AI cars' lamps (lights::ai_fx_block): their per-function
    /// intensities brake off / brake on, scaled per instance.
    pub ai_fx: [[f32; 4]; crate::lights::AI_FX_VEC4],
    /// The reflection probe's look-up box (probe.rs BOX): the car's left, up
    /// and forward over the box's half sides, and where the cube is drawn
    /// from (w 1 = the box is on).
    pub probe_box: [[f32; 4]; 4],
    /// The open sky's harmonics x 1.75 (track.rs sky_rows), for the cabin;
    /// all 0 = not known.
    pub sky_sh: [[f32; 4]; 4],
    /// The shadow maps of the track's lamps on the car (lights.rs
    /// track_spots, row by row; lampshadow.rs): their views, and which map
    /// each has (-1: none).
    pub lamp_vp: [[[f32; 4]; 4]; crate::lights::MAX_SPOTS],
    pub lamp_map: [f32; crate::lights::MAX_SPOTS],
    /// x: the last level of the cabin's cube (probe.rs), 0 none; the rest free
    pub cabin: [f32; 4],
    /// the box it is looked up in (probe.rs Cabin::look_up)
    pub cabin_box: [[f32; 4]; 4],
}

/// The sun direction the outdoor branch shades with. Kept here so the shadow
/// pass and the shader cannot drift apart - they have to agree exactly or
/// every surface self-shadows.
pub const SUN: Vec3 = Vec3::new(0.48, 0.68, 0.32);

/// How much of the world one shadow map covers, in metres.
///
/// ⚠ A circuit is kilometres across. One map over the whole thing at 4096px is
/// about a metre per texel, which cannot resolve a kerb, a post or a tree
/// trunk. So the map follows the CAMERA TARGET and covers a neighbourhood
/// instead - 0.1 m/texel at 400 m, which is what makes the shadows read as
/// contact rather than as blur.
pub const SHADOW_SPAN: f32 = 400.0;
pub const SHADOW_DIM: u32 = 4096;

/// The far cascade: 4 km at ~1 m a texel. The near map stops 200 m from
/// the camera target; without this everything past it - the hills, the
/// grandstands across the circuit, the forest - sat in flat unshadowed light.
pub const SHADOW_FAR_SPAN: f32 = 4000.0;

/// The far cascade is snapped to this grid, so it is only redrawn when the
/// camera target has moved a long way (its texels are a metre wide, and
/// re-rendering a whole circuit's casters every frame is not cheap).
pub const SHADOW_FAR_SNAP: f32 = 250.0;

/// The middle cascade: 1.2 km at ~0.3 m a texel, between the near map's
/// 0.1 m and the far one's 1 m - past the near map's ~250 m reach the road,
/// the barriers and the grandstand roofs sat in 1 m blocks.
pub const SHADOW_MID_SPAN: f32 = 1200.0;
/// Snapped like the far cascade, so it only redraws every ~100 m of travel.
pub const SHADOW_MID_SNAP: f32 = 96.0;

/// The array layers of the sun shadow map.
pub const LAYER_MID: u32 = 2;
/// The hero map's shadow pass. Not an array layer: the map is a texture of
/// its own (`hero_shadow_target`).
pub const LAYER_HERO: u32 = 3;
pub const SHADOW_LAYERS: u32 = 3;

/// Whether tracks get the middle cascade (EVOVIEW_SHADOW_MID=0 turns it off).
pub fn mid_cascade() -> bool {
    cascades() && crate::envc::var("EVOVIEW_SHADOW_MID").map_or(true, |v| v != "0")
}

/// Whether the driven car gets its own hero map (EVOVIEW_DRIVE_HERO=0: the
/// car is drawn into the near cascade over the cached scenery, as before).
/// The driven car as free-roam traffic sees it: race.rs's contact box
/// (footprint), velocity, mass and yaw inertia.
fn traffic_player(td: &crate::trackdrive::TrackDrive) -> crate::traffic::Player {
    let (hw, zf, zr) = td.footprint();
    let f = td.forward();
    let fwd = glam::Vec3::new(f.x, 0.0, f.z).normalize_or(glam::Vec3::Z);
    let m = td.mass_kg();
    crate::traffic::Player {
        c: td.pos + f * (zf + zr) * 0.5,
        fwd,
        half_w: hw,
        half_l: (zf - zr) * 0.5,
        vel: td.vel(),
        mass: m,
        iz: m * (td.a + td.b).powi(2) * 0.28,
        origin: td.pos,
    }
}

/// Free-roam traffic gets motion vectors (EVOVIEW_TRAFFIC_MV=0: not).
fn traffic_mv() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_TRAFFIC_MV").map_or(true, |v| v != "0"))
}

pub fn drive_hero() -> bool {
    crate::envc::var("EVOVIEW_DRIVE_HERO").map_or(true, |v| v != "0")
}

/// Whether tracks get the far cascade (EVOVIEW_NO_CASCADE=1 turns it off).
pub fn cascades() -> bool {
    crate::envc::var_os("EVOVIEW_NO_CASCADE").is_none()
}

/// Orthographic world -> light clip matrix, centred on `at`; what stands more
/// than `reach` towards the sun of it casts no shadow into this map.
pub fn light_matrix(at: Vec3, reach: f32) -> glam::Mat4 {
    light_matrix_reach(at, SHADOW_SPAN, reach)
}

/// How far towards the sun of the near map's middle `ahead` (from the eye) its
/// casters stand. The game's first cascade is a cube, so what the eye has
/// within 51 m gets no shadow from anything further than about 90 m from the
/// middle of that: at Imola at seven in the evening the trees at the end of the
/// straight stand before the sun, and the road still shines. (Csm[0] of two
/// captures and of the frames beside the reference pictures: a half side of 77
/// to 100 m by the view's width, 26 m ahead. In steps, or every turn of the head
/// drew the map again; `was`, the last one, is kept until it is well past the
/// middle between two.) From 51 m on the next map counts too: track.wgsl
/// sun_shadow. With the sun over 20 degrees up nothing is that tall.
pub fn near_reach(ahead: Vec3, was: f32) -> f32 {
    if crate::envc::var("EVOVIEW_SHADOW_REACH").map_or(false, |v| v == "far") {
        return SHADOW_SPAN * 2.0;
    }
    near_reach_to(ahead, crate::sky::key_dir(), was)
}

fn near_reach_to(ahead: Vec3, dir: Vec3, was: f32) -> f32 {
    if dir.y > LOW_SUN {
        return SHADOW_SPAN * 2.0;
    }
    let out = ahead.normalize_or_zero().dot(dir) * 26.0 + 90.0;
    let r = out - ahead.dot(dir);
    if (r - was).abs() < 12.0 { was } else { (r / 16.0).round() * 16.0 }
}

/// (track.wgsl sun_shadow has it too)
const LOW_SUN: f32 = 0.35;

/// The near cascade while driving (the scenery cache): snapped to a 32 m
/// grid, so the cache is redrawn only when the cell changes (each redraw is
/// ~3 ms of GPU; at 8 m, centred 120 m out along the view, every turn of
/// the head swept it through cells and it redrew several times a second).
pub fn light_matrix_cell(at: Vec3, reach: f32) -> glam::Mat4 {
    let g = 32.0;
    light_matrix(Vec3::new((at.x / g).round() * g, (at.y / g).round() * g, (at.z / g).round() * g), reach)
}

/// The far cascade's matrix, centred on `at` snapped to SHADOW_FAR_SNAP.
pub fn light_matrix_far(at: Vec3) -> glam::Mat4 {
    let s = SHADOW_FAR_SNAP;
    let at = Vec3::new((at.x / s).round() * s, (at.y / s).round() * s, (at.z / s).round() * s);
    light_matrix_span(at, SHADOW_FAR_SPAN)
}

/// The middle cascade's matrix, centred on `at` snapped to SHADOW_MID_SNAP.
pub fn light_matrix_mid(at: Vec3) -> glam::Mat4 {
    let s = SHADOW_MID_SNAP;
    let at = Vec3::new((at.x / s).round() * s, (at.y / s).round() * s, (at.z / s).round() * s);
    light_matrix_span(at, SHADOW_MID_SPAN)
}

/// Where the middle cascade goes: on the eye. Its +-600 m already covers
/// everything past the near map's ~260 m reach that is not the far map's
/// business, and a box that does not swing with the view is not redrawn
/// when the head turns (each redraw is a ~2 ms spike).
pub fn view_focus_mid(_view_proj: glam::Mat4, eye: Vec3) -> Vec3 {
    eye - Vec3::Y * 2.0
}

/// The driven car's hero map: an orthographic box round the car's bounding
/// sphere (centre `c`, radius `r`) along the sun, deep enough behind it to
/// reach the road the shadow falls on at a low sun. Drawn into a HERO_DIM
/// corner of its layer (~6 mm a texel for a GT3), centred on the car
/// itself, so the car's own shadow does not crawl as it moves.
/// Returns the matrix (to the whole box's clip space; the shader scales its
/// uv into the corner) and the texel size.
pub fn hero_light_matrix(c: Vec3, r: f32) -> (glam::Mat4, f32) {
    let dir = crate::sky::key_dir();
    let up = if dir.y.abs() > 0.95 { Vec3::Z } else { Vec3::Y };
    let eye = c + dir * (r + 2.0);
    let view = glam::Mat4::look_at_rh(eye, c, up);
    let half = r + 0.2;
    let proj = glam::Mat4::orthographic_rh(-half, half, -half, half, 0.05, r + 2.0 + r + 60.0);
    (proj * view, 2.0 * half / hero_dim() as f32)
}

/// A perspective view's forward direction: clip w is forward . p + c, so
/// it is row 3 of the matrix. ⚠ Not by unprojecting a point at 2x the near
/// plane and subtracting the eye: that 6 cm vector carried ~1 mm of rounding
/// at 10 km (up to ~1 degree), and the shadow cell it picks flickered.
pub fn view_forward(view_proj: glam::Mat4) -> Vec3 {
    view_proj.row(3).truncate().normalize_or_zero()
}

/// Where a track view's near shadow map goes: ahead of the eye along the
/// view, on the level of the eye's ground, so the map covers what is seen.
/// ⚠ It used to follow the ORBIT camera's target, which the free and drive
/// cameras never move: the sharp map sat at the circuit's middle and every
/// view got only the 1 m far cascade (no small casters, blurry short shade).
pub fn view_focus(view_proj: glam::Mat4, eye: Vec3) -> Vec3 {
    let f = view_forward(view_proj);
    let flat = Vec3::new(f.x, 0.0, f.z).normalize_or_zero();
    // the map spans 400 m: centre it ~a third of the way out, so the ground
    // at the eye's feet is still inside
    eye + flat * (SHADOW_SPAN * 0.3) - Vec3::Y * 2.0
}

pub fn light_matrix_span(at: Vec3, span: f32) -> glam::Mat4 {
    light_matrix_reach(at, span, span.max(SHADOW_SPAN * 2.0))
}

fn light_matrix_reach(at: Vec3, span: f32, reach: f32) -> glam::Mat4 {
    // the time of day's key light (sky.rs); SUN until one is chosen
    let dir = crate::sky::key_dir();
    let half = span * 0.5;
    // Far enough back that nothing within the span is clipped out behind the
    // light, and deep enough that tall scenery still casts.
    let depth = span.max(SHADOW_SPAN * 2.0) * 2.0;
    let up = if dir.y.abs() > 0.95 { Vec3::Z } else { Vec3::Y };
    // snap the centre to whole texels in the light's own plane: a map that
    // slides by fractions of a texel as the camera moves makes every shadow
    // edge crawl
    let texel = span / SHADOW_DIM as f32;
    let rot = glam::Mat4::look_at_rh(Vec3::ZERO, -dir, up);
    let l = rot.transform_point3(at);
    let l = Vec3::new((l.x / texel).round() * texel, (l.y / texel).round() * texel, l.z);
    let at = rot.inverse().transform_point3(l);
    let eye = at + dir * reach;
    let view = glam::Mat4::look_at_rh(eye, at, up);
    let proj = glam::Mat4::orthographic_rh(-half, half, -half, half, 0.1, depth * 1.5);
    proj * view
}

/// The showroom sun the car's hero shadow is cast from: 83 deg elevation (the
/// game's white_showroom forces it there) on the studio key light's azimuth.
/// The shader reads the direction back out of the light matrix, so changing
/// `car_sun()` (e.g. for a sky-dome car environment) is all it takes.
pub const CAR_SUN: Vec3 = Vec3::new(0.10446, 0.99255, 0.06268);

/// The sun the car hero map is cast from, in the current car environment.
pub fn car_sun() -> Vec3 {
    // The thumbnail studio's own sun (shader TH_SUN_DIR): the map has to be
    // cast from the light that th_sun() shades with, or shadows and
    // highlights disagree.
    if crate::grade::studio() == crate::grade::Studio::Thumbnail {
        TH_SUN
    } else {
        CAR_SUN
    }
}

/// Must match TH_SUN_DIR in shader.wgsl.
pub const TH_SUN: Vec3 = Vec3::new(0.25, 0.85, 0.45);

/// Edge of the car hero map. A quarter of the track map's edge: fitted to
/// one car's light-space box that is ~5 mm a texel, whose 5x5 optimized-PCF
/// footprint (~2.5 cm) reads as a soft but attached penumbra - at 4096 every
/// edge was a razor line. Measured: 1024 costs ~half of 2048 at 1080p and is
/// visually the same (see the shadows report).
pub const HERO_DIM: u32 = 1024;

/// HERO_DIM, or EVOVIEW_HERO_DIM (512..4096) for quality/perf comparisons.
pub fn hero_dim() -> u32 {
    crate::envc::var("EVOVIEW_HERO_DIM").ok().and_then(|v| v.parse().ok())
        .map(|d: u32| d.clamp(512, 4096)).unwrap_or(HERO_DIM)
}

/// Orthographic light matrix fitted around the car - the game's separate
/// high-resolution "hero" shadow map. Returns it with the world size of one
/// texel (for the shader's normal offset).
///
/// Fitted to the car's bounding BOX in light space, not its sphere: the box
/// is ~4.6 x 2.0 m in light space against a sphere diameter of ~5.2 m, so
/// texels go where the car is, and floor pixels outside the box exit early.
pub fn car_light_matrix(lo: Vec3, hi: Vec3) -> (glam::Mat4, f32) {
    let c = (lo + hi) * 0.5;
    let r = ((hi - lo).length() * 0.5).max(0.5);
    let dir = car_sun().normalize();
    let eye = c + dir * (r * 3.0);
    let view = glam::Mat4::look_at_rh(eye, c, Vec3::Z);
    let (mut mn, mut mx) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for i in 0..8 {
        let p = Vec3::new(
            if i & 1 == 0 { lo.x } else { hi.x },
            if i & 2 == 0 { lo.y } else { hi.y },
            if i & 4 == 0 { lo.z } else { hi.z },
        );
        let q = view.transform_point3(p);
        mn = mn.min(q);
        mx = mx.max(q);
    }
    // Margin for the shadow thrown on the floor beside the car (at 83 deg,
    // ~0.12 m per metre of height) and for the PCF taps at the edge.
    let m = 0.25;
    let half = (mx.x - mn.x).max(mx.y - mn.y) * 0.5 + m;
    let cx = (mx.x + mn.x) * 0.5;
    let cy = (mx.y + mn.y) * 0.5;
    // the view looks down -Z, so near/far are the negated z extremes
    let near = (-mx.z - 0.5).max(0.01);
    let far = -mn.z + 1.0;
    let proj = glam::Mat4::orthographic_rh(cx - half, cx + half, cy - half, cy + half, near, far);
    (proj * view, 2.0 * half / hero_dim() as f32)
}

/// Uniforms with the car hero shadow on (shadow.x = 2 tells the shader it is
/// the car map: no edge fade, normal offset by shadow.z).
pub fn uniforms_car_shadowed(u: Uniforms, lo: Vec3, hi: Vec3) -> Uniforms {
    let (m, texel) = car_light_matrix(lo, hi);
    let mut u = u;
    u.light_vp = m.to_cols_array_2d();
    u.shadow = [2.0, 0.0004, texel, 0.0];
    u
}

/// Same, at a chosen edge size (the car hero map is HERO_DIM).
///
/// Always an array: layer 0 is the near map (or the showroom's car map),
/// layer 1 the far cascade, 2 the middle one (the driven car's hero map is
/// `hero_shadow_target`). Returns the sampling view (2D array), the
/// sampler, and one render view per layer for the shadow passes.
pub fn shadow_target_dim(device: &wgpu::Device, dim: u32)
        -> (wgpu::TextureView, wgpu::Sampler, Vec<wgpu::TextureView>) {
    let (v, s, l, _) = shadow_target_tex(device, dim);
    (v, s, l)
}

/// The driven car's hero shadow map, `dim` square, as the one view the hero
/// pass draws into and the shaders sample. It was a HERO_DIM corner of a
/// fourth SHADOW_DIM layer of the cascade array: 64 MB for the 4 MB in use.
/// 1 x 1 where no hero map is drawn (never sampled: shadow_hero.x is 0).
pub fn hero_shadow_target(device: &wgpu::Device, dim: u32) -> wgpu::TextureView {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("shadow map (hero)"),
        size: wgpu::Extent3d { width: dim, height: dim, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth32Float,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    }).create_view(&Default::default())
}

/// shadow_target_dim and the texture itself (COPY_DST, for the cached
/// static cascade copied in while driving)
pub fn shadow_target_tex(device: &wgpu::Device, dim: u32)
        -> (wgpu::TextureView, wgpu::Sampler, Vec<wgpu::TextureView>, wgpu::Texture) {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("shadow map"),
        size: wgpu::Extent3d {
            width: dim,
            height: dim,
            depth_or_array_layers: SHADOW_LAYERS,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth32Float,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING
            | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let view = tex.create_view(&wgpu::TextureViewDescriptor {
        dimension: Some(wgpu::TextureViewDimension::D2Array),
        ..Default::default()
    });
    let layers: Vec<wgpu::TextureView> = (0..SHADOW_LAYERS).map(|l| tex.create_view(&wgpu::TextureViewDescriptor {
        dimension: Some(wgpu::TextureViewDimension::D2),
        base_array_layer: l,
        array_layer_count: Some(1),
        ..Default::default()
    })).collect();
    let samp = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("shadow sampler"),
        address_mode_u: wgpu::AddressMode::ClampToEdge,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        address_mode_w: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        compare: Some(wgpu::CompareFunction::LessEqual),
        ..Default::default()
    });
    (view, samp, layers, tex)
}

/// Highest mip index of the game's environment cube, or -1 when there is none.
///
/// Set once, when the materials are built, and read by every uniform update.
/// The alternative was threading it through a dozen `uniforms_*` call sites
/// that have nothing else to do with the environment.
pub static ENV_MAX_LOD: std::sync::atomic::AtomicI32 =
    std::sync::atomic::AtomicI32::new(-1);

/// Exposure + LUT selection, decided once per process.
/// The HDR scene pipeline (tracks): the scene shaders write exposed linear
/// light into an Rgba16Float target and the post pass tonemaps once, through
/// the game's LUT, after TAA, fog, bloom and auto exposure (grade.y = 2).
pub static HDR: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// The view is from inside the car (cockpit or dash camera).
/// seconds since the first call (EVOVIEW_MP_TRACE)
pub fn trace_clock() -> f64 {
    static T0: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    T0.get_or_init(std::time::Instant::now).elapsed().as_secs_f64()
}

pub static INTERIOR: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// The dash screens are drawn every frame (an in-car camera, the showroom);
/// false: the camera is outside a driven / replayed car and they refresh at
/// 10 Hz (fxgpu.rs update).
pub static DASH_LIVE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
/// Our car's screens are not on screen at all (another car is watched):
/// their pages are not refreshed (fxgpu.rs).
pub static DASH_HIDDEN: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub const HDR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;

fn grade_uniform(outdoor: bool) -> [f32; 4] {
    static G: std::sync::OnceLock<(f32, f32, bool, f32)> = std::sync::OnceLock::new();
    let &(s, o, lut, rig) = G.get_or_init(|| {
        let (s, o) = crate::grade::exposure();
        (s, o, crate::grade::use_lut(), crate::grade::rig())
    });
    let hdr = outdoor && HDR.load(std::sync::atomic::Ordering::Relaxed);
    // from inside the car the eye adapts to the darker cabin: 3/4 stop
    // back (EVOVIEW_EV_COCKPIT), or the world outside the screen reads dim
    static COCKPIT: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    let ck = if INTERIOR.load(std::sync::atomic::Ordering::Relaxed) {
        *COCKPIT.get_or_init(|| crate::envc::var("EVOVIEW_EV_COCKPIT").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.75).exp2())
    } else { 1.0 };
    // the game's grade + auto exposure (EVOVIEW_GRADE_TRACK=game): its
    // key / adapted average is the whole outdoor exposure
    let game = if hdr { crate::post::game_exposure() } else { None };
    [if outdoor { game.unwrap_or_else(|| o * ck * crate::sky::exposure() * crate::post::ae_mult()) } else { s },
     if hdr { 2.0 } else if lut { 1.0 } else { 0.0 },
     if outdoor { 1.0 } else { 0.0 }, rig]
}

/// Set when the car brought the game's own contact-shadow decals
/// (contact.rs). The analytic ellipse under the car is then switched off -
/// stacking both double-darkens the floor.
pub static CONTACT_DECALS: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

pub fn uniforms_mode(view_proj: glam::Mat4, e: Vec3, lo: Vec3, hi: Vec3, outdoor: bool) -> Uniforms {
    uniforms_lit(view_proj, e, lo, hi, outdoor, outdoor)
}

pub fn uniforms_lit(
    view_proj: glam::Mat4,
    e: Vec3,
    lo: Vec3,
    hi: Vec3,
    outdoor: bool,
    lit: bool,
) -> Uniforms {
    let centre = (lo + hi) * 0.5;
    let radius = (hi - lo).length();
    let env_lod = ENV_MAX_LOD.load(std::sync::atomic::Ordering::Relaxed) as f32;
    Uniforms {
        view_proj: view_proj.to_cols_array_2d(),
        eye: [e.x, e.y, e.z, 1.0],
        ground: [centre.x, lo.y, centre.z, lo.y],
        extent: [(hi.x - lo.x) * 0.62, (hi.z - lo.z) * 0.62,
                 if CONTACT_DECALS.load(std::sync::atomic::Ordering::Relaxed) { 0.0 } else { 0.88 },
                 radius * 6.0],
        mode: [
            if outdoor { 1.0 } else { 0.0 },
            if lit { 1.0 } else { 0.0 },
            // 2 = the thumbnail studio (analytic, see shader th_*), 1 = the
            // game's cube, 0 = the analytic fallback studio
            if !outdoor && crate::grade::studio() == crate::grade::Studio::Thumbnail {
                2.0
            } else if env_lod >= 0.0 { 1.0 } else { 0.0 },
            env_lod.max(0.0),
        ],
        light_vp: light_matrix(centre, SHADOW_SPAN * 2.0).to_cols_array_2d(),
        shadow: [0.0, 0.0, SHADOW_SPAN / SHADOW_DIM as f32, SHADOW_SPAN * 0.5],
        grade: grade_uniform(outdoor),
        fx: crate::lights::fx_block(None, &crate::fxstate::FxState::default(), outdoor),
        sky: crate::sky::block(),
        light_vp_far: light_matrix_far(centre).to_cols_array_2d(),
        shadow_far: [0.0; 4],
        clouds: [[0.0; 4]; 6],
        rain: [[0.0; 4]; crate::rain::ROWS],
        light_vp_mid: light_matrix_far(centre).to_cols_array_2d(),
        shadow_mid: [0.0; 4],
        light_vp_hero: light_matrix_far(centre).to_cols_array_2d(),
        shadow_hero: [0.0; 4],
        ai_fx: [[0.0; 4]; crate::lights::AI_FX_VEC4],
        probe_box: [[0.0; 4]; 4],
        sky_sh: [[0.0; 4]; 4],
        lamp_vp: [[[0.0; 4]; 4]; crate::lights::MAX_SPOTS],
        lamp_map: [-1.0; crate::lights::MAX_SPOTS],
        cabin: [0.0; 4],
        cabin_box: [[0.0; 4]; 4],
    }
}

/// A cascade's constant depth bias, in its own light-depth units: ~1.5 of its
/// texels (EVOVIEW_SHADOW_BIAS_TX), over the depth range light_matrix_span
/// gives that span. The normal offset does the rest. ⚠ The far cascade used a
/// flat 0.0006 of its 12 km deep box - ~7 m, so nothing under ~8 m (cars,
/// walls, small trees, a stand's roof edge) cast past the middle cascade, and
/// the hills lay in flat light.
pub fn cascade_bias(span: f32) -> f32 {
    let depth = span.max(SHADOW_SPAN * 2.0) * 2.0 * 1.5;
    let tx = crate::envc::var("EVOVIEW_SHADOW_BIAS_TX").ok().and_then(|v| v.parse().ok()).unwrap_or(1.5f32);
    tx * (span / SHADOW_DIM as f32) / depth
}

/// The filter a coarse cascade's shadow vec4 asks for in its x (still > 0.5
/// = on): 1 the game's 5x5 tent, 3 a 3x3 tent, 2 one bilinear compare.
/// ⚠ The 5x5 tent is 5 texels wide whatever the texel: 1.5 m of edge blur in
/// the middle cascade and 5 m in the far one, while the near map's is 0.5 m.
/// EVOVIEW_SHADOW_KERNEL="mid,far" in texels (5, 3 or 2; default 3,3).
pub fn cascade_kernel(far: bool) -> f32 {
    let v: Vec<u32> = crate::envc::var("EVOVIEW_SHADOW_KERNEL").ok()
        .map(|s| s.split(',').filter_map(|x| x.trim().parse().ok()).collect())
        .unwrap_or_default();
    match v.get(far as usize).copied().unwrap_or(3) {
        5 => 1.0,
        2 => 2.0,
        _ => 3.0,
    }
}

/// Texels of normal offset for the sun shadow (EVOVIEW_SHADOW_NOFS).
pub fn shadow_nofs() -> f32 {
    crate::envc::var("EVOVIEW_SHADOW_NOFS").ok().and_then(|v| v.parse().ok()).unwrap_or(1.5)
}

/// Same, but with the shadow map enabled and aimed at `focus`.
pub fn uniforms_shadowed(
    view_proj: glam::Mat4,
    e: Vec3,
    lo: Vec3,
    hi: Vec3,
    outdoor: bool,
    lit: bool,
    focus: Vec3,
) -> Uniforms {
    let mut u = uniforms_lit(view_proj, e, lo, hi, outdoor, lit);
    u.light_vp = light_matrix(focus, if outdoor { near_reach(focus - e, 0.0) } else { SHADOW_SPAN * 2.0 }).to_cols_array_2d();
    u.shadow[0] = 1.0;
    // Slope-scaled bias is applied in the shader; this is the constant floor.
    // ⚠ In light-depth units of a ~2400 m deep box: 0.0015 was 3.6 m, so
    // nothing shorter than that - every car, post and kerb - ever shaded
    // the ground; only buildings and trees did. 5e-5 is ~0.12 m (0.6 m at
    // grazing with the slope term). EVOVIEW_SHADOW_BIAS overrides.
    u.shadow[1] = crate::envc::var("EVOVIEW_SHADOW_BIAS").ok().and_then(|v| v.parse().ok())
        .unwrap_or(cascade_bias(SHADOW_SPAN));
    // w: the normal offset the track shader samples at, metres - this
    // many texels along the normal at grazing sun (the game's resolve,
    // normalOffsetScale); EVOVIEW_SHADOW_NOFS
    let nofs = shadow_nofs();
    u.shadow[3] = nofs * u.shadow[2];
    if outdoor && cascades() {
        u.light_vp_far = light_matrix_far(focus).to_cols_array_2d();
        // ~1.5 of its ~1 m texels, in its 12 km deep box's units (cascade_bias)
        let t = SHADOW_FAR_SPAN / SHADOW_DIM as f32;
        u.shadow_far = [cascade_kernel(true), cascade_bias(SHADOW_FAR_SPAN), t, nofs * t];
    }
    u
}

/// uniforms_shadowed with the middle cascade aimed at `focus_mid`.
pub fn uniforms_shadowed_mid(u: Uniforms, focus_mid: Vec3) -> Uniforms {
    let mut u = u;
    if u.shadow_far[0] > 0.5 && mid_cascade() {
        u.light_vp_mid = light_matrix_mid(focus_mid).to_cols_array_2d();
        // ~1.5 of its 0.3 m texels in its 3.6 km deep box's units (cascade_bias)
        let t = SHADOW_MID_SPAN / SHADOW_DIM as f32;
        u.shadow_mid = [cascade_kernel(false), cascade_bias(SHADOW_MID_SPAN), t, shadow_nofs() * t];
    }
    u
}

/// 5th–95th percentile of sampled vertices, so one runaway mesh cannot
/// pull the camera to the moon.
pub fn robust_bounds(car: &Car) -> Option<(Vec3, Vec3)> {
    let mut xs = Vec::new();
    let mut ys = Vec::new();
    let mut zs = Vec::new();
    for m in &car.meshes {
        // coarser LODs repeat LOD0's placements; counting them again would
        // shift the percentiles and with them the start camera
        if m.lod.map_or(false, |l| l[0] > 0.0) {
            continue;
        }
        if !m.xforms.is_empty() {
            let step = (m.xforms.len() / 64).max(1);
            for xf in m.xforms.iter().step_by(step) {
                xs.push(xf[12]);
                ys.push(xf[13]);
                zs.push(xf[14]);
            }
            continue;
        }
        let pos: Vec<f32> = car.floats(m.positions);
        let n = pos.len() / 3;
        if n == 0 {
            continue;
        }
        let step = (n / 48).max(1);
        for i in (0..n).step_by(step) {
            xs.push(pos[i * 3]);
            ys.push(pos[i * 3 + 1]);
            zs.push(pos[i * 3 + 2]);
        }
    }
    if xs.len() < 16 {
        return None;
    }
    // ⚠ `partial_cmp().unwrap_or(Equal)` is NOT a total order once a NaN is in
    // the data: NaN compares Equal to everything, so `a < b`, `b < c` and
    // `a == c` can all hold at once. Rust's sort detects that and PANICS
    // ("user-provided comparison function does not correctly implement a total
    // order"), which made the `interns` track fail to open at all. `total_cmp`
    // is a real total order over every f32 including NaN.
    let pct = |v: &mut Vec<f32>, t: f32| -> f32 {
        v.retain(|x| x.is_finite());
        if v.is_empty() {
            return 0.0;
        }
        v.sort_by(|a, b| a.total_cmp(b));
        v[(((v.len() - 1) as f32) * t) as usize]
    };
    Some((
        Vec3::new(pct(&mut xs, 0.12), pct(&mut ys, 0.12), pct(&mut zs, 0.12)),
        Vec3::new(pct(&mut xs, 0.88), pct(&mut ys, 0.88), pct(&mut zs, 0.88)),
    ))
}

/// A large quad under the car. Built here rather than exported: it is scenery,
/// not car data.
pub fn ground_quad(device: &wgpu::Device, lo: Vec3, hi: Vec3) -> GpuMesh {
    let c = (lo + hi) * 0.5;
    let r = (hi - lo).length() * 14.0;
    let y = lo.y;
    let mut v = [0f32; 4 * FLOATS_PER_VERTEX];
    let corners = [
        (c.x - r, c.z - r, 0.0, 0.0),
        (c.x + r, c.z - r, 1.0, 0.0),
        (c.x + r, c.z + r, 1.0, 1.0),
        (c.x - r, c.z + r, 0.0, 1.0),
    ];
    for (i, (px, pz, u, vv)) in corners.iter().enumerate() {
        let o = i * FLOATS_PER_VERTEX;
        v[o] = *px;
        v[o + 1] = y;
        v[o + 2] = *pz;
        v[o + 4] = 1.0; // normal +Y
        v[o + 6] = *u;
        v[o + 7] = *vv;
        v[o + 8] = 1.0; // tangent +X
        v[o + 11] = 1.0;
    }
    let i: [u32; 6] = [0, 1, 2, 0, 2, 3];
    let identity = pack_instances(&[], 0);
    GpuMesh {
        vertices: std::sync::Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("ground"),
            contents: bytemuck::cast_slice(&v),
            usage: wgpu::BufferUsages::VERTEX,
        })),
        indices: std::sync::Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("ground"),
            contents: bytemuck::cast_slice(&i),
            usage: wgpu::BufferUsages::INDEX,
        })),
        instances: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("ground-inst"),
            contents: bytemuck::cast_slice(&identity),
            usage: wgpu::BufferUsages::VERTEX,
        }),
        instance_count: 1,
        index_count: 6,
        draws: vec![],
        src: usize::MAX,
        extra: None,
        split: None,
        radius: 0.0,
    }
}

/// One uploaded mesh. Attributes are interleaved once at load: the game stores
/// them as separate arrays, the GPU prefers a single stream.
pub struct GpuMesh {
    /// Shared between meshes with identical contents (`car_geometry`):
    /// every AI / online look of one model is the same geometry.
    pub vertices: std::sync::Arc<wgpu::Buffer>,
    pub indices: std::sync::Arc<wgpu::Buffer>,
    pub instances: wgpu::Buffer,
    pub instance_count: u32,
    pub index_count: u32,
    /// (first_index, index_count, material bind-group index) - one draw each
    pub draws: Vec<(u32, u32, usize)>,
    /// Index of the source mesh in `Car::meshes`.
    ///
    /// ⚠ build_scene drops meshes (rim_blur, empty ones), so this is NOT the
    /// position in the returned list. Replay playback addresses cars by source
    /// index and needs the mapping back. `usize::MAX` for meshes with no
    /// source, like the studio floor.
    pub src: usize,
    /// Track meshes only: vertex colour (4) + uv1 (2) per vertex, the second
    /// vertex stream of the track pipeline. None = not track geometry.
    ///
    /// Track meshes share their three geometry buffers with their
    /// neighbours in the scene (`GeomArena`): `draws` index the shared index
    /// buffer, whose indices point at the mesh's own vertices in the shared
    /// vertex buffers. Bind them whole, as for a mesh with buffers of its own.
    pub extra: Option<std::sync::Arc<wgpu::Buffer>>,
    /// Track meshes, with `track_split`: the vertex as the track pipelines
    /// take it, in two streams - (position, normal, uv, tangent: 12 floats;
    /// bone indices and weights: 8 floats). Most track geometry has no
    /// bones: its second stream is one shared buffer of zeros, and the 32
    /// bytes a vertex they took (of 104) are not uploaded at all.
    ///
    /// ⚠ A mesh ONLY the track pipelines draw (every batch a track material,
    /// none emissive) has no interleaved copy: its `vertices` IS the first
    /// stream here. Anything that binds `vertices` as the 20-float vertex
    /// must stay away from meshes the track owns (`TrackRender::owns_mesh`),
    /// as the car passes do.
    pub split: Option<(std::sync::Arc<wgpu::Buffer>, std::sync::Arc<wgpu::Buffer>)>,
    /// The farthest vertex from the mesh origin (m, unskinned): carcull.rs
    /// bounds each moving car's instance with it. 0 where unused.
    pub radius: f32,
}

pub const FLOATS_PER_VERTEX: usize = 20; // pos3 nrm3 uv2 tan4 boneidx4 bonewgt4
/// The same vertex as two streams (`GpuMesh::split`): its first 12 floats,
/// and the bones' 8.
pub const SPLIT_FLOATS: usize = 12;
pub const BONE_FLOATS: usize = FLOATS_PER_VERTEX - SPLIT_FLOATS;

/// Whether track meshes keep their bones as a stream of their own
/// (`GpuMesh::split`), which the track pipelines are then built for.
/// EVOVIEW_TRACK_SPLIT=0: the interleaved vertex everywhere, as before.
pub fn track_split() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_TRACK_SPLIT").map_or(true, |v| v != "0")
        && crate::envc::var("EVOVIEW_OLD_TRACK").is_err())
}

/// The vertex buffer layouts of a pipeline drawing track meshes with the
/// car vertex shader's inputs (the shadow maps): interleaved, or split.
pub const VERTEX_FULL: [wgpu::VertexAttribute; 6] = wgpu::vertex_attr_array![
    0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4];
pub const VERTEX_SPLIT: [wgpu::VertexAttribute; 4] = wgpu::vertex_attr_array![
    0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Float32x4];
pub const VERTEX_BONES: [wgpu::VertexAttribute; 2] = wgpu::vertex_attr_array![4 => Float32x4, 5 => Float32x4];
pub const VERTEX_INSTANCE: [wgpu::VertexAttribute; 5] = wgpu::vertex_attr_array![
    6 => Float32x4, 7 => Float32x4, 8 => Float32x4, 9 => Float32x4, 10 => Float32x4];

/// Track geometry gathered into shared buffers while a scene is built.
///
/// A track is thousands of small meshes, each drawn with a handful of
/// calls: every pass bound a mesh's vertex, colour/uv1 and index buffers
/// before its draws (three of the six calls a track draw cost, in the main
/// pass, the mirror, the probe and the shadow maps). Meshes that follow
/// each other in the scene now sit in the same three buffers - up to
/// ARENA_BYTES of vertices each - with their indices offset to their own
/// vertices, so a pass binds the buffers once per run of meshes. The
/// buffers hold exactly what the per-mesh ones held.
/// EVOVIEW_GEOM_ARENA=0: buffers per mesh, as before.
struct GeomArena {
    /// 20 floats a vertex, or 12 with the bones split off (`split`)
    verts: Vec<f32>,
    /// split, skinned meshes: the bones' 8 floats a vertex. Empty in a split
    /// arena: no mesh in it has bones (one shared buffer of zeros serves)
    bones: Vec<f32>,
    extra: Vec<f32>,
    idx: Vec<u32>,
    /// the meshes (positions in the scene's list) waiting for these buffers
    members: Vec<usize>,
    split: bool,
    /// its buffers stay in system memory (vram::geometry_in_ram)
    ram: bool,
}

const ARENA_BYTES: usize = 64 << 20;
/// Vertices in a chunk of split meshes (the shared zero bones are this many).
const ARENA_SPLIT_VERTS: usize = 1 << 19;

impl GeomArena {
    /// Upload what has been gathered and hand the buffers to its meshes.
    fn new(split: bool) -> Self {
        GeomArena { verts: Vec::new(), bones: Vec::new(), extra: Vec::new(), idx: Vec::new(), members: Vec::new(), split, ram: false }
    }

    /// `zeros`: the bones of a split arena whose meshes have none.
    /// `queue`: the first load's, to count each buffer's staging copy
    /// (material::stage).
    fn flush(&mut self, device: &wgpu::Device, queue: Option<&wgpu::Queue>, meshes: &mut [GpuMesh], zeros: Option<&std::sync::Arc<wgpu::Buffer>>) {
        if self.members.is_empty() {
            return;
        }
        let ram = if self.ram { wgpu::BufferUsages::MAP_WRITE } else { wgpu::BufferUsages::empty() };
        let buf = |label: &str, bytes: &[u8], usage| {
            let usage = usage | ram;
            if let Some(q) = queue.filter(|_| !self.ram) {
                crate::material::stage(device, q, bytes.len() as u64);
            }
            std::sync::Arc::new(device.create_buffer_init(
                &wgpu::util::BufferInitDescriptor { label: Some(label), contents: bytes, usage }))
        };
        let t0 = std::time::Instant::now();
        let v = buf("track vertices", bytemuck::cast_slice(&self.verts), wgpu::BufferUsages::VERTEX);
        let e = buf("track vertices (colour, uv1)", bytemuck::cast_slice(&self.extra), wgpu::BufferUsages::VERTEX);
        let i = buf("track indices", bytemuck::cast_slice(&self.idx), wgpu::BufferUsages::INDEX);
        let bones = match (self.split, self.bones.is_empty(), zeros) {
            (false, ..) => None,
            (true, true, Some(z)) => Some(z.clone()),
            (true, ..) => {
                // (no zeros handed in: every vertex its own, all zero)
                if self.bones.is_empty() {
                    self.bones.resize(self.verts.len() / SPLIT_FLOATS * BONE_FLOATS, 0.0);
                }
                Some(buf("track vertices (bones)", bytemuck::cast_slice(&self.bones), wgpu::BufferUsages::VERTEX))
            }
        };
        crate::perf::add("scene upload: buffers", t0.elapsed().as_secs_f64());
        for &k in &self.members {
            meshes[k].vertices = v.clone();
            meshes[k].indices = i.clone();
            meshes[k].extra = Some(e.clone());
            meshes[k].split = bones.as_ref().map(|b| (v.clone(), b.clone()));
        }
        self.verts.clear();
        self.bones.clear();
        self.extra.clear();
        self.idx.clear();
        self.members.clear();
    }
}

/// A car mesh's vertex and index buffers, shared with any mesh already on
/// the GPU whose contents are the same. Each AI look and each online player
/// is its own slot of meshes, and a grid of one model held one copy of its
/// geometry per look (~30-40 MB for a GT3 each). Keyed by a 128-bit hash of
/// the final vertex and index data; held weakly, so a geometry nobody draws
/// any more is freed. Track meshes are unique and are not looked up.
fn car_geometry(device: &wgpu::Device, label: &str, verts: &[f32], idx: &[u32])
        -> (std::sync::Arc<wgpu::Buffer>, std::sync::Arc<wgpu::Buffer>) {
    use std::sync::{Arc, Mutex, Weak};
    type Geom = (Weak<wgpu::Buffer>, Weak<wgpu::Buffer>);
    static CACHE: Mutex<Option<std::collections::HashMap<(u64, u64, usize, usize), Geom>>> = Mutex::new(None);
    // two multiplicative lanes over the bytes, 8 at a time
    let mut h = (0x9e37_79b9_7f4a_7c15u64, 0xc2b2_ae3d_27d4_eb4fu64);
    let mut eat = |b: &[u8]| {
        let mut ch = b.chunks_exact(8);
        for c in &mut ch {
            let x = u64::from_le_bytes(c.try_into().unwrap());
            h.0 = (h.0.rotate_left(5) ^ x).wrapping_mul(0x517c_c1b7_2722_0a95);
            h.1 = (h.1.rotate_left(7) ^ x).wrapping_mul(0x9e37_79b1_85eb_ca87);
        }
        for &x in ch.remainder() {
            h.0 = (h.0.rotate_left(5) ^ x as u64).wrapping_mul(0x517c_c1b7_2722_0a95);
            h.1 = (h.1.rotate_left(7) ^ x as u64).wrapping_mul(0x9e37_79b1_85eb_ca87);
        }
    };
    eat(bytemuck::cast_slice(verts));
    eat(bytemuck::cast_slice(idx));
    let key = (h.0, h.1, verts.len(), idx.len());
    let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    let map = cache.get_or_insert_with(Default::default);
    if let Some((v, i)) = map.get(&key).and_then(|(v, i)| Some((v.upgrade()?, i.upgrade()?))) {
        return (v, i);
    }
    let v = Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents: bytemuck::cast_slice(verts),
        usage: wgpu::BufferUsages::VERTEX,
    }));
    let i = Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents: bytemuck::cast_slice(idx),
        usage: wgpu::BufferUsages::INDEX,
    }));
    map.retain(|_, (v, _)| v.strong_count() > 0);
    map.insert(key, (Arc::downgrade(&v), Arc::downgrade(&i)));
    (v, i)
}

/// Instance buffer: 16 floats of column-major world matrix + 4-float facing.
pub fn pack_instances(xforms: &[[f32; 16]], facing: u32) -> Vec<f32> {
    let f = facing as f32;
    if xforms.is_empty() {
        let mut v = vec![0.0f32; 20];
        v[0] = 1.0;
        v[5] = 1.0;
        v[10] = 1.0;
        v[15] = 1.0;
        v[16] = f;
        return v;
    }
    let mut out = Vec::with_capacity(xforms.len() * 20);
    for xf in xforms {
        out.extend_from_slice(xf);
        out.extend_from_slice(&[f, 0.0, 0.0, 0.0]);
    }
    out
}
/// Matches MAX_BONES in shader.wgsl.
///
/// ⚠ Not "one body's bones". Every mesh carries its OWN skeleton and they are
/// merged by name into one car-wide table, so the body's ~85 plus the
/// interior, the belts and the steering wheel comfortably pass 128.
pub const MAX_BONES: usize = 256;

/// Upload every mesh, returning them plus the model bounds and triangle count.
pub fn build_scene(
    device: &wgpu::Device,
    car: &Car,
    mats: Option<&Materials>,
) -> (Vec<GpuMesh>, Vec3, Vec3, u32) {
    build_scene_impl(device, None, car, mats, false)
}

/// `build_scene` for a session's first scene, nothing else pending on the
/// queue: the buffers' staging copies are let go as the upload goes.
///
/// Every buffer made with its contents (create_buffer_init) is written
/// through a staging copy that lives until the next submit completes: all
/// the scene's geometry a second time in system memory (1 GB on the
/// Nordschleife) on top of the scene itself, at the load's peak. Counted
/// and submitted with the textures' staging (material::stage).
pub fn build_scene_flushing(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    car: &Car,
    mats: Option<&Materials>,
) -> (Vec<GpuMesh>, Vec3, Vec3, u32) {
    let r = build_scene_impl(device, Some(queue), car, mats, false);
    flush_scene_staging(device, queue);
    r
}

fn flush_scene_staging(device: &wgpu::Device, queue: &wgpu::Queue) {
    let t = std::time::Instant::now();
    queue.submit(std::iter::empty());
    device.poll(wgpu::Maintain::Wait);
    crate::perf::add("scene upload: staging flush", t.elapsed().as_secs_f64());
}

/// `build_scene` for a car whose `Materials` do not exist yet (a late
/// joiner's, on the "mp cars" worker): the same meshes and buffers, but each
/// draw's material is its batch's index in its source mesh (`usize::MAX` =
/// the fallback), turned into material indices by `resolve_materials` once
/// the materials are built. Not for a track (its split streams need them).
pub fn build_scene_deferred(device: &wgpu::Device, car: &Car) -> (Vec<GpuMesh>, Vec3, Vec3, u32) {
    build_scene_impl(device, None, car, None, true)
}

/// A `build_scene_deferred` result's draws pointed at `mats` - what
/// `build_scene(device, car, Some(mats))` would have given.
pub fn resolve_materials(car: &Car, meshes: &mut [GpuMesh], mats: &Materials) {
    for g in meshes.iter_mut() {
        let batches = car.meshes.get(g.src).map(|m| m.batches.as_slice()).unwrap_or(&[]);
        for d in g.draws.iter_mut() {
            d.2 = match batches.get(d.2) {
                Some(b) if d.2 != usize::MAX => mats.lookup(&b.material),
                _ => mats.fallback,
            };
        }
    }
    let tris = meshes.iter().map(|g| g.index_count / 3).sum();
    report_scene(car, meshes, tris, mats);
}

fn build_scene_impl(
    device: &wgpu::Device,
    // Some: submit as the upload goes (build_scene_flushing)
    queue: Option<&wgpu::Queue>,
    car: &Car,
    mats: Option<&Materials>,
    defer: bool,
) -> (Vec<GpuMesh>, Vec3, Vec3, u32) {
    // (a mesh counts before its buffers are made; one that joins a chunk
    // counts again when the chunk is uploaded - early is harmless)
    let stage = |bytes: usize| {
        if let Some(q) = queue {
            crate::material::stage(device, q, bytes as u64);
        }
    };
    // EVOVIEW_DET_LOG=1: what was loaded, one DS line per mesh, texture and
    // material with hashes of their data (two runs' lines diffed show a load
    // that did not repeat; DETERMINISM.md)
    if crate::bench::det_on() {
        let hb = crate::bench::det_bytes;
        for (i, m) in car.meshes.iter().enumerate() {
            println!("DS mesh {i} {} v{} x{} p{:016x} n{:016x} u{:016x} i{:016x} b{:016x} w{:016x} xf{:016x} {:?}", m.name, m.vertices, m.xforms.len(),
                hb(&car.slice(m.positions)), hb(&car.slice(m.normals)), hb(&car.slice(m.uvs)), hb(&car.slice(m.indices)), hb(&car.slice(m.bone_idx)), hb(&car.slice(m.bone_wgt)),
                hb(bytemuck::cast_slice(&m.xforms)),
                m.batches.iter().map(|b| format!("{}:{}+{}", b.material, b.start, b.count)).collect::<Vec<_>>());
        }
        for (i, t) in car.textures.iter().enumerate() {
            println!("DS tex {i} {} {} {}x{} l{} d{:016x}", t.name, t.format, t.width, t.height, t.levels.len(), hb(&car.tex_data(t)));
        }
        for (i, m) in car.materials.iter().enumerate() {
            let mut sl: Vec<_> = m.slots.iter().collect();
            sl.sort();
            let mut pa: Vec<_> = m.params.iter().map(|(k, v)| (k, v.to_bits())).collect();
            pa.sort();
            let mut co: Vec<_> = m.colors.iter().map(|(k, v)| (k, v.iter().map(|x| x.to_bits()).collect::<Vec<_>>())).collect();
            co.sort();
            println!("DS mat {i} {} {} {:?} {sl:?} {pa:?} {co:?}", m.file, m.path, m.shader);
        }
    }
    let mut meshes = Vec::new();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    let mut tris = 0u32;
    let arena_on = crate::envc::var("EVOVIEW_GEOM_ARENA").map_or(true, |v| v != "0");
    let mut arena = GeomArena::new(false);
    // Split vertex streams (GpuMesh::split) for the meshes only the track
    // pipelines draw: every batch one of the track's materials (the scene's
    // first ones: track.rs owned_material_count) and none emissive (the glow
    // pass draws those with the car vertex layout).
    let split_on = track_split() && mats.is_some();
    let n_track = if split_on { crate::track::owned_material_count(car) } else { 0 };
    let emissive = |mi: usize| mats.map_or(false, |x| x.light_srcs.get(mi).and_then(|s| s.as_ref())
        .map_or(false, |s| s.class != crate::lights::Class::None));
    // (meshes without bones, and with)
    let mut arena_static = GeomArena::new(true);
    let mut arena_skinned = GeomArena::new(true);
    // (what a small card has no room for)
    let mut arena_ram = GeomArena { ram: true, ..GeomArena::new(true) };
    let in_ram = if n_track > 0 && device.features().contains(wgpu::Features::MAPPABLE_PRIMARY_BUFFERS) {
        crate::vram::geometry_in_ram(&car.meshes)
    } else {
        Vec::new()
    };
    let mut zero_bones: Option<std::sync::Arc<wgpu::Buffer>> = None;
    // (stands in for an arena mesh's buffers until its chunk is uploaded)
    let mut arena_stub: Option<std::sync::Arc<wgpu::Buffer>> = None;

    // each mesh's vertices as the pipelines want them, made side by side a
    // few hundred meshes ahead of the uploads
    struct Ready {
        verts: Vec<f32>,
        idx: Vec<u32>,
        /// the track's second stream, and the first one split
        extra: Vec<f32>,
        v12: Vec<f32>,
        b8: Vec<f32>,
        lo: Vec3,
        hi: Vec3,
        /// its instance rows, and how far from its origin it reaches
        rows: Vec<f32>,
        radius: f32,
        /// (first index, count, material)
        draws: Vec<(u32, u32, usize)>,
        /// only the track pipelines draw it: `verts` is empty then
        pure: bool,
        /// a bone (or far UV set) that is not 0
        skinned: bool,
        /// the culler has it for certain (cull.rs Culler::build)
        culled: bool,
    }
    let grow = crate::cull::GROW_ROWS.load(std::sync::atomic::Ordering::Relaxed);
    let make_ready = |src_i: usize| -> Option<Ready> {
        let m = &car.meshes[src_i];
        // The rim_blur meshes are the spinning-wheel stand-ins: a smeared disc
        // the game swaps in above a speed threshold. Sitting still they overlay
        // the real rims and read as damage.
        if m.name.contains("rim_blur") || m.name.contains("_belt_off") {
            return None;
        }
        let raw = [m.positions, m.normals, m.uvs, m.tangents, m.bone_idx, m.bone_wgt].map(|r| car.slice(r));
        // The engine stores bone indices as f32, so both skin arrays are just
        // four floats per vertex.
        let [pos, nrm, uvs, tan, bidx, bwgt] = [0, 1, 2, 3, 4, 5].map(|k: usize| crate::asset::as_floats(&raw[k]));
        let idx: Vec<u32> = car.u32s(m.indices);
        let n = m.vertices as usize;
        if n == 0 || idx.is_empty() || pos.len() < n * 3 {
            return None;
        }
        // One draw per material batch. A mesh with no batches is drawn whole
        // with the fallback material rather than dropped.
        let mut draws: Vec<(u32, u32, usize)> = m
            .batches
            .iter()
            .enumerate()
            .filter(|(_, b)| b.count > 0 && b.start as usize + b.count as usize <= idx.len()) // widened: u32 sum wraps
            .map(|(k, b)| {
                let mi = if defer { k } else { mats.map(|x| x.lookup(&b.material)).unwrap_or(0) };
                (b.start, b.count, mi)
            })
            .collect();
        if draws.is_empty() {
            draws.push((0, idx.len() as u32, if defer { usize::MAX } else { mats.map(|x| x.fallback).unwrap_or(0) }));
        }
        // the two streams of the split layout (free-roam traffic keeps its
        // interleaved vertex as well: the motion vectors draw it like a car)
        let split = (m.colors.is_some() || m.uv1.is_some()) && split_on && n_track > 0;
        let pure = split && !m.name.starts_with("traffic:") && draws.iter().all(|d| d.2 < n_track && !emissive(d.2));
        let skins = bidx.len() >= n * 4 && bwgt.len() >= n * 4;
        let far = !skins && bidx.len() >= n * 4 && m.uv1.is_some();
        let skinned = split && (skins && (bidx[..n * 4].iter().any(|&x| x != 0.0) || bwgt[..n * 4].iter().any(|&x| x != 0.0))
            || far && bidx[..n * 4].iter().any(|&x| x != 0.0));
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let (mut v12, mut b8) = (Vec::new(), Vec::new());
        let mut verts = Vec::new();
        if pure {
            // (straight into them: a free roam map has 30 million vertices)
            let flat = nrm.len() < n * 3;
            v12.reserve_exact(n * SPLIT_FLOATS);
            for i in 0..n {
                let p = [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]];
                if m.xforms.is_empty() && !m.name.starts_with("contact_") {
                    lo = lo.min(Vec3::from(p));
                    hi = hi.max(Vec3::from(p));
                }
                v12.extend_from_slice(&p);
                v12.extend_from_slice(if flat { &[0.0, 1.0, 0.0] } else { &nrm[i * 3..i * 3 + 3] });
                v12.extend_from_slice(if uvs.len() >= n * 2 { &uvs[i * 2..i * 2 + 2] } else { &[0.0; 2] });
                v12.extend_from_slice(if tan.len() >= n * 4 { &tan[i * 4..i * 4 + 4] } else { &[0.0; 4] });
            }
            // (a mesh in a chunk without bones has none of its own)
            if skinned || !arena_on || n > ARENA_SPLIT_VERTS || idx.len() * 4 > ARENA_BYTES {
                b8 = vec![0f32; n * BONE_FLOATS];
                for (i, b) in b8.chunks_exact_mut(BONE_FLOATS).enumerate() {
                    if skins || far {
                        b[..4].copy_from_slice(&bidx[i * 4..i * 4 + 4]);
                    }
                    if skins {
                        b[4..].copy_from_slice(&bwgt[i * 4..i * 4 + 4]);
                    }
                }
            }
        } else {
            verts = vec![0f32; n * FLOATS_PER_VERTEX];
        }
        for i in 0..if pure { 0 } else { n } {
            let p = [pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]];
            // Contact-shadow decals are wider than the car; framing on them
            // would move the camera and the floor.
            if m.xforms.is_empty() && !m.name.starts_with("contact_") {
                lo = lo.min(Vec3::from(p));
                hi = hi.max(Vec3::from(p));
            }
            let o = i * FLOATS_PER_VERTEX;
            verts[o..o + 3].copy_from_slice(&p);
            // Normals and UVs are optional; fall back rather than drop a mesh.
            if nrm.len() >= n * 3 {
                verts[o + 3] = nrm[i * 3];
                verts[o + 4] = nrm[i * 3 + 1];
                verts[o + 5] = nrm[i * 3 + 2];
            } else {
                verts[o + 4] = 1.0;
            }
            if uvs.len() >= n * 2 {
                verts[o + 6] = uvs[i * 2];
                verts[o + 7] = uvs[i * 2 + 1];
            }
            // Real tangents, when the mesh has them. Deriving a tangent frame
            // from screen-space derivatives instead falls apart wherever the
            // UV derivative is near-degenerate - dense tread blocks, headlight
            // slats - and the normal map turns to salt-and-pepper noise.
            if tan.len() >= n * 4 {
                verts[o + 8] = tan[i * 4];
                verts[o + 9] = tan[i * 4 + 1];
                verts[o + 10] = tan[i * 4 + 2];
                verts[o + 11] = tan[i * 4 + 3];
            }
            // Unskinned geometry (tyres, the studio floor) keeps zero weights,
            // which the shader reads as "leave this vertex alone".
            if skins {
                for k in 0..4 {
                    verts[o + 12 + k] = bidx[i * 4 + k];
                    verts[o + 16 + k] = bwgt[i * 4 + k];
                }
            } else if far {
                // (a track mesh's third and fourth UV set, its weights zero)
                verts[o + 12..o + 16].copy_from_slice(&bidx[i * 4..i * 4 + 4]);
            }
        }
        let mut e = Vec::new();
        if m.colors.is_some() || m.uv1.is_some() {
            let raw = [m.colors, m.uv1].map(|r| car.slice(r));
            let (col, uv1) = (crate::asset::as_floats(&raw[0]), crate::asset::as_floats(&raw[1]));
            e = vec![0f32; n * crate::track::EXTRA_FLOATS];
            for i in 0..n {
                let o = i * crate::track::EXTRA_FLOATS;
                if col.len() >= n * 4 {
                    e[o..o + 4].copy_from_slice(&col[i * 4..i * 4 + 4]);
                } else {
                    e[o..o + 4].copy_from_slice(&[1.0 / 255.0; 4]);
                }
                if uv1.len() >= n * 2 {
                    e[o + 4] = uv1[i * 2];
                    e[o + 5] = uv1[i * 2 + 1];
                }
            }
            if split && !pure {
                v12.reserve(n * SPLIT_FLOATS);
                b8.reserve(n * BONE_FLOATS);
                for v in verts.chunks_exact(FLOATS_PER_VERTEX) {
                    v12.extend_from_slice(&v[..SPLIT_FLOATS]);
                    b8.extend_from_slice(&v[SPLIT_FLOATS..]);
                }
            }
        }
        let mut rows = pack_instances(&m.xforms, m.facing);
        crate::track::skin_rows(car, src_i, &mut rows);
        if car.track_env.is_some() {
            crate::track::wind_rows(&pos, &mut rows);
        }
        for xf in m.xforms.iter().step_by((m.xforms.len() / 32).max(1)) {
            let p = Vec3::new(xf[12], xf[13], xf[14]);
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let radius = pos[..n * 3].chunks_exact(3)
            .map(|v| v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).fold(0.0f32, f32::max).sqrt();
        let culled = pure && !crate::track::is_animated(car, src_i) && bwgt.iter().all(|&w| w == 0.0) && pos.iter().all(|x| x.is_finite());
        Some(Ready { verts, idx, extra: e, v12, b8, lo, hi, rows, radius, draws, pure, skinned, culled })
    };
    let pool = crate::simpool::Pool::new(std::thread::available_parallelism().map_or(4, |n| n.get() / 2).clamp(1, 8));
    let mut ready: std::collections::VecDeque<Option<Ready>> = Default::default();
    for (src_i, m) in car.meshes.iter().enumerate() {
        if ready.is_empty() {
            // (64 MB of vertices at a time)
            let mut sum = 0usize;
            let some = car.meshes[src_i..].iter().take(512).take_while(|m| { let go = sum < 64 << 20; sum += m.vertices as usize * 104 + m.xforms.len() * 80; go }).count();
            let mut jobs: Vec<(usize, Option<Ready>)> = (src_i..src_i + some).map(|i| (i, None)).collect();
            crate::perf::time("scene upload: vertices", || pool.for_each_mut(&mut jobs, |_, (i, r)| *r = make_ready(*i)));
            ready = jobs.into_iter().map(|j| j.1).collect();
        }
        let Some(Ready { verts, idx, extra: e, v12, b8, lo: l, hi: h, rows: inst_data, radius, mut draws, pure, skinned, culled }) = ready.pop_front().flatten() else { continue };
        let n = m.vertices as usize;
        (lo, hi) = (lo.min(l), hi.max(h));
        tris += (idx.len() / 3) as u32;
        stage((n * FLOATS_PER_VERTEX + idx.len()) * 4 + m.vertices as usize * 24 + m.xforms.len().max(1) * 80);
        // Track meshes carry a second vertex stream (vertex colour + uv1)
        // for the track pipeline.
        let mut extra = None;
        let mut in_arena = false;
        let mut split = None;
        // (its `vertices` is the first split stream: see GpuMesh::split)
        let mut split_only = false;
        if m.colors.is_some() || m.uv1.is_some() {
            let vbuf_of = |label: &str, f: &[f32]| std::sync::Arc::new(device.create_buffer_init(
                &wgpu::util::BufferInitDescriptor { label: Some(label), contents: bytemuck::cast_slice(f), usage: wgpu::BufferUsages::VERTEX }));
            let stub_of = |stub: &mut Option<std::sync::Arc<wgpu::Buffer>>| stub.get_or_insert_with(|| std::sync::Arc::new(
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("track geometry (pending)"),
                    size: 16,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::INDEX,
                    mapped_at_creation: false,
                }))).clone();
            if pure && arena_on && n <= ARENA_SPLIT_VERTS && idx.len() * 4 <= ARENA_BYTES {
                let a = if skinned { &mut arena_skinned } else if in_ram.get(src_i) == Some(&true) { &mut arena_ram } else { &mut arena_static };
                // (a chunk that this mesh would overfill is uploaded first)
                if a.verts.len() / SPLIT_FLOATS + n > ARENA_SPLIT_VERTS || (a.idx.len() + idx.len()) * 4 > ARENA_BYTES {
                    a.flush(device, queue, &mut meshes, zero_bones.as_ref());
                }
                if !skinned && zero_bones.is_none() {
                    // (a new buffer reads as zeros)
                    zero_bones = Some(std::sync::Arc::new(device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("track vertices (no bones)"),
                        size: (ARENA_SPLIT_VERTS * BONE_FLOATS * 4) as u64,
                        usage: wgpu::BufferUsages::VERTEX,
                        mapped_at_creation: false,
                    })));
                }
                let base = (a.verts.len() / SPLIT_FLOATS) as u32;
                let first = a.idx.len() as u32;
                a.verts.extend_from_slice(&v12);
                if skinned {
                    a.bones.extend_from_slice(&b8);
                }
                a.extra.extend_from_slice(&e);
                a.idx.extend(idx.iter().map(|&i| i + base));
                for d in draws.iter_mut() {
                    d.0 += first;
                }
                a.members.push(meshes.len());
                extra = Some(stub_of(&mut arena_stub));
                in_arena = true;
            } else if !v12.is_empty() {
                // Buffers of its own: too big for a chunk, or drawn by the
                // car pipelines as well (a batch of another material, or an
                // emissive one) - then the interleaved vertex stays too.
                split = Some((vbuf_of(&m.name, &v12), vbuf_of("track vertices (bones)", &b8)));
                split_only = pure;
                extra = Some(vbuf_of(&format!("{}-extra", m.name), &e));
            } else if arena_on && verts.len() * 4 <= ARENA_BYTES && idx.len() * 4 <= ARENA_BYTES {
                // (a chunk that this mesh would overfill is uploaded first)
                if (arena.verts.len() + verts.len()) * 4 > ARENA_BYTES || (arena.idx.len() + idx.len()) * 4 > ARENA_BYTES {
                    arena.flush(device, queue, &mut meshes, None);
                }
                let base = (arena.verts.len() / FLOATS_PER_VERTEX) as u32;
                let first = arena.idx.len() as u32;
                arena.verts.extend_from_slice(&verts);
                arena.extra.extend_from_slice(&e);
                arena.idx.extend(idx.iter().map(|&i| i + base));
                for d in draws.iter_mut() {
                    d.0 += first;
                }
                arena.members.push(meshes.len());
                extra = Some(stub_of(&mut arena_stub));
                in_arena = true;
            } else {
                extra = Some(vbuf_of(&format!("{}-extra", m.name), &e));
            }
        }
        if m.colors.is_some() && crate::material::first_load() {
            // (a track mesh's vertex data was wanted here for the last time)
            car.free(m.normals);
        }
        // car geometry is shared between identical meshes (car_geometry)
        let (vbuf, ibuf) = if in_arena {
            let stub = extra.clone().expect("an arena mesh has its stub");
            (stub.clone(), stub)
        } else if let Some((v, _)) = split.as_ref().filter(|_| split_only) {
            (v.clone(), std::sync::Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.name),
                contents: bytemuck::cast_slice(&idx),
                usage: wgpu::BufferUsages::INDEX,
            })))
        } else if extra.is_none() && crate::envc::var("EVOVIEW_SHARE_GEOMETRY").map_or(true, |v| v != "0") {
            car_geometry(device, &m.name, &verts, &idx)
        } else {
            (std::sync::Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.name),
                contents: bytemuck::cast_slice(&verts),
                usage: wgpu::BufferUsages::VERTEX,
            })),
             std::sync::Arc::new(device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&m.name),
                contents: bytemuck::cast_slice(&idx),
                usage: wgpu::BufferUsages::INDEX,
            })))
        };
        meshes.push(GpuMesh {
            draws,
            vertices: vbuf,
            indices: ibuf,
            instances: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(&format!("{}-inst", m.name)),
                // (cull.rs GROW_ROWS: those of the culled scenery as they come in sight)
                contents: bytemuck::cast_slice(&inst_data[..if grow && culled { inst_data.len().min(crate::cull::ROWS * 20) } else { inst_data.len() }]),
                // COPY_DST so replay playback can rewrite car transforms every
                // frame; static scenery simply never writes to it. COPY_SRC:
                // motion.rs keeps last frame's copy
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC,
            }),
            // A coarser LOD draws nothing until a culler assigns it
            // instances; paths without one (shots) draw LOD0 everywhere.
            instance_count: if m.lod.map_or(false, |l| l[0] > 0.0) {
                0
            } else {
                m.xforms.len().max(1) as u32
            },
            index_count: idx.len() as u32,
            src: src_i,
            extra,
            split,
            radius,
        });
    }
    arena.flush(device, queue, &mut meshes, None);
    arena_static.flush(device, queue, &mut meshes, zero_bones.as_ref());
    arena_skinned.flush(device, queue, &mut meshes, None);
    arena_ram.flush(device, queue, &mut meshes, zero_bones.as_ref());
    if let Some(m) = mats {
        report_scene(car, &meshes, tris, m);
    }
    (meshes, lo, hi, tris)
}

fn report_scene(car: &Car, meshes: &[GpuMesh], tris: u32, m: &Materials) {
    // A machine-readable line so a sweep over every car can tell a real
    // failure from an ugly render. Batches that fell back are the honest
    // signal that a material did not bind.
    {
        let fb: usize = meshes
            .iter()
            .flat_map(|x| x.draws.iter())
            .filter(|d| d.2 == m.fallback)
            .count();
        println!("scene: {} mesh(es), {} triangles, {} fallback batch(es)",
                 meshes.len(), tris, fb);
        // EVOVIEW_DRAW_STATS=1: how many of the car meshes' batches follow a
        // batch of the same material (they could be one draw)
        if crate::envc::var_os("EVOVIEW_DRAW_STATS").is_some() {
            let (mut n, mut adj, mut same) = (0, 0, 0);
            for x in meshes.iter().filter(|x| x.extra.is_none()) {
                n += x.draws.len();
                adj += x.draws.windows(2).filter(|w| w[0].2 == w[1].2 && w[0].0 + w[0].1 == w[1].0).count();
                let mut mats: Vec<usize> = x.draws.iter().map(|d| d.2).collect();
                mats.sort();
                mats.dedup();
                same += x.draws.len() - mats.len();
            }
            println!("draw stats: {n} car batches, {adj} adjacent to one of the same material, {same} sharing a material in their mesh");
        }
        if fb > 0 {
            // name what failed to bind, not just how many: "4 fallback
            // batches" is not actionable, "EXT_GLASS.material" is
            let mut names: Vec<String> = car
                .meshes
                .iter()
                .flat_map(|mesh| mesh.batches.iter())
                .filter(|b| m.lookup(&b.material) == m.fallback)
                .map(|b| {
                    b.material
                        .rsplit(['\\', '/'])
                        .next()
                        .unwrap_or(&b.material)
                        .to_string()
                })
                .collect();
            names.sort();
            names.dedup();
            println!("unbound materials: {}", names.join(", "));
        }
    }
}

/// Shading switches both material shaders (shader.wgsl, track.wgsl) read as
/// WGSL constants, so before/after can be compared without a uniform.
/// EVOVIEW_BITANGENT=old: green along w*cross(N,T) (+dP/dv of the mesh
/// data, MikkTSpace) instead of the game's w*cross(T,N) (lifts 034e5ce0,
/// 035a3710, road 034c6530: green = -dP/dv on 98% of Imola's triangles).
/// EVOVIEW_NORMAL_COFACTOR=0: normals through the plain model matrix, as the
/// game's vertex shader does (wrong under non-uniform scale).
/// EVOVIEW_GSAA=0: no specular anti-aliasing (roughness widening + spec fade).
pub fn shading_wgsl() -> String {
    let off = |k: &str| crate::envc::var(k).map_or(false, |v| v == "0" || v == "old");
    // EVOVIEW_GSAA_CAR=var,thr,max: the frameData vehicleGsaaVariance /
    // Threshold / RoughnessMax multipliers (read from a frame capture)
    let car: Vec<f32> = crate::envc::var("EVOVIEW_GSAA_CAR").ok()
        .map(|s| s.split(',').filter_map(|x| x.trim().parse().ok()).collect())
        .filter(|v: &Vec<f32>| v.len() == 3)
        .unwrap_or_else(|| vec![5.0, 0.5, 1.5]);
    format!("const BT_GAME: f32 = {:.1};\nconst NRM_COF: bool = {};\nconst GSAA: bool = {};\n\
             const GSAA_CAR: vec3<f32> = vec3<f32>({:?}, {:?}, {:?});\n{}",
            if off("EVOVIEW_BITANGENT") { -1.0 } else { 1.0 },
            !off("EVOVIEW_NORMAL_COFACTOR"),
            !off("EVOVIEW_GSAA"),
            car[0], car[1], car[2],
            include_str!("shading_common.wgsl"))
}

/// The car shader as built: the cloud functions appended, and on a track
/// (HDR, where TAA resolves) the TAA texture LOD bias.
fn car_wgsl(src: &str) -> String {
    // (with the tyre flex functions, tyreflex.wgsl)
    let s = crate::clouds::car_source(&format!("{src}\n{}", crate::tyreflex::WGSL));
    if HDR.load(std::sync::atomic::Ordering::Relaxed) {
        crate::taa::with_mip_bias(&s, crate::taa::mip_bias())
    } else {
        s
    }
}

pub fn build_pipeline(
    device: &wgpu::Device,
    format: wgpu::TextureFormat,
    uniform_buf: &wgpu::Buffer,
    samples: u32,
    material_layout: &wgpu::BindGroupLayout,
    bone_buf: &wgpu::Buffer,
    env_view: &wgpu::TextureView,
    env_samp: &wgpu::Sampler,
    brdf_view: &wgpu::TextureView,
    lut_view: &wgpu::TextureView,
    shadow_view: &wgpu::TextureView,
    hero_shadow: &wgpu::TextureView,
    lamp_shadows: &wgpu::TextureView,
    shadow_samp: &wgpu::Sampler,
    light_buf: &wgpu::Buffer,
    clouds: &crate::clouds::CloudGpu,
    probe: Option<&wgpu::TextureView>,
    cabin: Option<&wgpu::TextureView>,
    rain: [Option<&wgpu::TextureView>; 3],
    scene_copy: Option<&wgpu::TextureView>,
    streaks: &wgpu::TextureView,
) -> Pipelines {
    let copy_view = scene_copy.unwrap_or(brdf_view);
    // the windshield rain maps (rain.rs); any 2D texture stands in
    let rain_views: [&wgpu::TextureView; 3] = [rain[0].unwrap_or(brdf_view), rain[1].unwrap_or(brdf_view), rain[2].unwrap_or(brdf_view)];
    // the reflection probe (probe.rs); any cube stands in where there is none
    let probe_view = probe.unwrap_or(env_view);
    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("camera bgl"),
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
            // The environment is global, not per-material, so it lives with
            // the camera rather than being rebound for every draw.
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::Cube,
                    multisampled: false,
                },
                count: None,
            },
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
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 4,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2Array,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 5,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                count: None,
            },
            // The game's grading LUT, see grade.rs.
            wgpu::BindGroupLayoutEntry {
                binding: 6,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D3,
                    multisampled: false,
                },
                count: None,
            },
            // the cloud deck (clouds.rs): noise slices, sampler, weather map
            wgpu::BindGroupLayoutEntry {
                binding: 7,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2Array,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 8,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 9,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 10,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::Cube,
                    multisampled: false,
                },
                count: None,
            },
            // rain_drop_mask / _alpha / _nm
            wgpu::BindGroupLayoutEntry { binding: 11, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, count: None },
            wgpu::BindGroupLayoutEntry { binding: 12, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, count: None },
            wgpu::BindGroupLayoutEntry { binding: 13, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, count: None },
            // the scene behind the glass, for refraction (rain.rs SceneCopy)
            wgpu::BindGroupLayoutEntry { binding: 14, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, count: None },
            // the side windows' streak maps (rain::pack_streaks), 3 layers
            wgpu::BindGroupLayoutEntry { binding: 15, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2Array, multisampled: false }, count: None },
            // the driven car's hero shadow map (hero_shadow_target)
            wgpu::BindGroupLayoutEntry { binding: 16, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Depth, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, count: None },
            // the track lamps' shadow maps (lampshadow.rs)
            wgpu::BindGroupLayoutEntry { binding: 17, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Depth, view_dimension: wgpu::TextureViewDimension::D2Array, multisampled: false }, count: None },
            // the cabin's cube (probe.rs)
            wgpu::BindGroupLayoutEntry { binding: 18, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::Cube, multisampled: false }, count: None },
        ],
    });
    let camera_bg = |uniform_buf: &wgpu::Buffer, cabin: &wgpu::TextureView| device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("camera bg"),
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(env_view),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::Sampler(env_samp),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::TextureView(brdf_view),
            },
            wgpu::BindGroupEntry {
                binding: 4,
                resource: wgpu::BindingResource::TextureView(shadow_view),
            },
            wgpu::BindGroupEntry {
                binding: 5,
                resource: wgpu::BindingResource::Sampler(shadow_samp),
            },
            wgpu::BindGroupEntry {
                binding: 6,
                resource: wgpu::BindingResource::TextureView(lut_view),
            },
            wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(&clouds.noise) },
            wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::Sampler(&clouds.samp) },
            wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(clouds.shade_map()) },
            wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(probe_view) },
            wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::TextureView(rain_views[0]) },
            wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(rain_views[1]) },
            wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(rain_views[2]) },
            wgpu::BindGroupEntry { binding: 14, resource: wgpu::BindingResource::TextureView(copy_view) },
            wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(streaks) },
            wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(hero_shadow) },
            wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(lamp_shadows) },
            wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(cabin) },
        ],
    });
    let bind_group = camera_bg(uniform_buf, cabin.unwrap_or(env_view));
    // the mirrors' cameras, for the cars seen in them, and the cabin's cube's
    // (which cannot read itself)
    let [s0, s1, cabin_cam] = std::array::from_fn(|i| {
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mirror camera (cars)"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bg = camera_bg(&buf, cabin.filter(|_| i < 2).unwrap_or(env_view));
        (buf, bg)
    });
    let side = [s0, s1];
    // ⚠ The shadow pass reuses `vs_main` unchanged by binding a DIFFERENT
    // uniform buffer whose `view_proj` is the light matrix. That keeps skinning
    // and instancing identical between the two passes for free - a separate
    // depth-only vertex shader would be a second place for them to drift.
    //
    // ⚠ It must NOT bind the real shadow map at slot 4: that pass WRITES the
    // map as its depth attachment, and a texture cannot be sampled and
    // depth-written in the same pass ("conflicting usages ... DEPTH_STENCIL_WRITE
    // is an exclusive usage"). It is never sampled there - the pass has no
    // fragment stage - but the binding alone is enough to fail validation, so
    // it gets a 1x1 stand-in.
    let dummy_shadow = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("shadow stand-in"),
        size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth32Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    let dummy_shadow_view = dummy_shadow.create_view(&wgpu::TextureViewDescriptor {
        dimension: Some(wgpu::TextureViewDimension::D2Array),
        ..Default::default()
    });
    // (and for the hero map, which its own pass writes)
    let dummy_hero_view = dummy_shadow.create_view(&Default::default());
    // the far, middle and hero cascades' light cameras: same layout, their
    // own buffers
    let light_bg = |label: &str| {
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some(label),
            layout: &bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(env_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(env_samp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(brdf_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(&dummy_shadow_view) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::Sampler(shadow_samp) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(lut_view) },
                wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(&clouds.noise) },
                wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::Sampler(&clouds.samp) },
                wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(clouds.shade_map()) },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(probe_view) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::TextureView(rain_views[0]) },
                wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(rain_views[1]) },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(rain_views[2]) },
                wgpu::BindGroupEntry { binding: 14, resource: wgpu::BindingResource::TextureView(copy_view) },
                wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(streaks) },
                wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dummy_hero_view) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&dummy_shadow_view) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(env_view) },
            ],
        });
        (buf, bg)
    };
    let (light_buf_far, light_bind_group_far) = light_bg("light camera (far cascade)");
    // (the middle cascade's, the hero map's, the lamps')
    let light_x = std::array::from_fn(|_| light_bg("light camera"));
    let light_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("light bg"),
        layout: &bgl,
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: light_buf.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(env_view) },
            wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(env_samp) },
            wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(brdf_view) },
            wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(&dummy_shadow_view) },
            wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::Sampler(shadow_samp) },
            wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(lut_view) },
            wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(&clouds.noise) },
            wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::Sampler(&clouds.samp) },
            wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(clouds.shade_map()) },
            wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(probe_view) },
            wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::TextureView(rain_views[0]) },
            wgpu::BindGroupEntry { binding: 12, resource: wgpu::BindingResource::TextureView(rain_views[1]) },
            wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(rain_views[2]) },
            wgpu::BindGroupEntry { binding: 14, resource: wgpu::BindingResource::TextureView(copy_view) },
            wgpu::BindGroupEntry { binding: 15, resource: wgpu::BindingResource::TextureView(streaks) },
            wgpu::BindGroupEntry { binding: 16, resource: wgpu::BindingResource::TextureView(&dummy_hero_view) },
            wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(&dummy_shadow_view) },
            wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(env_view) },
        ],
    });
    let bone_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("bone bgl"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: true },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });
    let bone_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("bone bg"),
        layout: &bone_bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: bone_buf.as_entire_binding(),
        }],
    });
    // EVOVIEW_SHADER=<path>: load the WGSL from disk instead of the
    // built-in copy, so shading can be tuned without a rebuild.
    let wgsl = match crate::envc::var("EVOVIEW_SHADER").ok().and_then(|p| std::fs::read_to_string(p).ok()) {
        Some(src) => prepass_invariant(&car_wgsl(&src)),
        None => prepass_invariant(&car_wgsl(include_str!("shader.wgsl"))),
    };
    // (a second module and not an `override`: naga 22 rejects this shader
    // with one, "Function 'rain_slide' is invalid")
    let whole_src = wgsl.replace("const NO_DISCARD: bool = false;", "const NO_DISCARD: bool = true;");
    let module = |label, src: String| device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some(label),
        source: wgpu::ShaderSource::Wgsl(src.into()),
    });
    let (shader, shader_whole) = std::thread::scope(|s| {
        let w = s.spawn(|| module("shader (no discard)", whole_src));
        (module("shader", wgsl), w.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
    });
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("layout"),
        bind_group_layouts: &[&bgl, material_layout, &bone_bgl],
        push_constant_ranges: &[],
    });
    // Two pipelines off one shader. The only differences are the blend state
    // and depth write: transparent surfaces must not occlude what is behind
    // them, which for a car means the lamp reflectors inside the headlight and
    // the interior through the glass.
    // `ssr`: the main pass's SSR targets after the colour (ssr.rs): Some(true)
    // where the material writes them; see-through surfaces attenuate them
    // (ssr::Behind) - the alpha-blended by coverage, the glass by its tint
    let make_w = |label, entry: &str, blend: Option<wgpu::BlendState>, depth_write, format, cmp, ssr: Option<bool>, whole: bool, cull: Option<wgpu::Face>| {
        let mut targets = vec![Some(wgpu::ColorTargetState {
            format,
            blend,
            write_mask: wgpu::ColorWrites::ALL,
        })];
        let behind = match (entry, ssr) {
            ("fs_glass_tint", Some(_)) => Some(crate::ssr::Behind::Tint),
            ("fs_main", Some(false)) if blend == Some(wgpu::BlendState::ALPHA_BLENDING) => Some(crate::ssr::Behind::Cover),
            _ => None,
        };
        match (behind, ssr) {
            (Some(b), _) => targets.extend(crate::ssr::behind_targets(b)),
            (None, Some(w)) => targets.extend(crate::ssr::extra_targets(w)),
            (None, None) => {}
        }
        // the SSR entries only when there are SSR targets to write
        let entry = match (entry, ssr == Some(true), behind) {
            _ if !crate::ssr::active() => entry,
            ("fs_main", true, _) => "fs_main_ssr",
            (_, _, Some(crate::ssr::Behind::Tint)) => "fs_glass_tint_ssr",
            (_, _, Some(crate::ssr::Behind::Cover)) => "fs_main_cover",
            _ => entry,
        };
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(label),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_main",
                compilation_options: Default::default(),
                buffers: &[
                    wgpu::VertexBufferLayout {
                        array_stride: (FLOATS_PER_VERTEX * 4) as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &wgpu::vertex_attr_array![
                            0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Float32x4,
                            4 => Float32x4, 5 => Float32x4],
                    },
                    wgpu::VertexBufferLayout {
                        array_stride: 80,
                        step_mode: wgpu::VertexStepMode::Instance,
                        attributes: &wgpu::vertex_attr_array![
                            6 => Float32x4, 7 => Float32x4, 8 => Float32x4, 9 => Float32x4,
                            10 => Float32x4],
                    },
                ],
            },
            fragment: Some(wgpu::FragmentState {
                module: if whole { &shader_whole } else { &shader },
                entry_point: entry,
                compilation_options: Default::default(),
                targets: &targets,
            }),
            primitive: wgpu::PrimitiveState {
                cull_mode: cull,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: depth_write,
                depth_compare: cmp,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: samples,
                ..Default::default()
            },
            multiview: None,
            cache: None,
        })
    };
    let make_f = |label, entry: &str, blend, depth_write, format, cmp, ssr| make_w(label, entry, blend, depth_write, format, cmp, ssr, false, None);
    let make = |label, entry, blend, depth_write| make_f(label, entry, blend, depth_write, format, wgpu::CompareFunction::Less, Some(false));
    let pipeline = || make_f("opaque", "fs_main", None, true, format, wgpu::CompareFunction::Less, Some(true));
    // ... for materials that never drop a pixel (`car_whole`)
    let opaque_whole = || make_w("opaque (no discard)", "fs_main", None, true, format, wgpu::CompareFunction::Less, Some(true), true, None);
    // The driven car from its cockpit (car_prepass): its opaque parts'
    // depth first, then shaded only where they are the nearest surface.
    let opaque_eq = || make_f("opaque (depth equal)", "fs_main", None, false, format, wgpu::CompareFunction::Equal, Some(true));
    // each of the three for what is seen from its front only (`one_sided`)
    let front = Some(wgpu::Face::Back);
    let one0 = || make_w("opaque, one side", "fs_main", None, true, format, wgpu::CompareFunction::Less, Some(true), false, front);
    let one1 = || make_w("opaque (depth equal), one side", "fs_main", None, false, format, wgpu::CompareFunction::Equal, Some(true), false, front);
    let one2 = || make_w("opaque (no discard), one side", "fs_main", None, true, format, wgpu::CompareFunction::Less, Some(true), true, front);
    let depth_pre = [None, front].map(|cull| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("car depth prepass"),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: "vs_main",
            compilation_options: Default::default(),
            buffers: &[
                wgpu::VertexBufferLayout { array_stride: (FLOATS_PER_VERTEX * 4) as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &VERTEX_FULL },
                wgpu::VertexBufferLayout { array_stride: 80, step_mode: wgpu::VertexStepMode::Instance, attributes: &VERTEX_INSTANCE },
            ],
        },
        // (it runs inside the main pass: the pass's targets, none written)
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: "fs_depth",
            compilation_options: Default::default(),
            targets: &std::iter::once(Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::empty() }))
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
        multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
        multiview: None,
        cache: None,
    }));
    // Bloom source (fxgpu.rs): emission only, HDR, on the main pass's depth.
    let glow = || make_f("glow", "fs_glow", Some(wgpu::BlendState {
        color: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add },
        alpha: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add },
    }), false, crate::fxgpu::GLOW_FORMAT, wgpu::CompareFunction::LessEqual, None);
    let blended = || make("blended", "fs_main", Some(wgpu::BlendState::ALPHA_BLENDING), false);
    // Glass, EVO's way (SPEC_evo_shading 4.1): dst = reflection + dst * tint.
    // The game does it in one draw with dual-source blending; two draws of the
    // same few triangles do the same without needing that device feature.
    let keep_alpha = wgpu::BlendComponent {
        src_factor: wgpu::BlendFactor::Zero,
        dst_factor: wgpu::BlendFactor::One,
        operation: wgpu::BlendOperation::Add,
    };
    let glass_tint = || make("glass tint", "fs_glass_tint", Some(wgpu::BlendState {
        color: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::Zero,
            dst_factor: wgpu::BlendFactor::Src,
            operation: wgpu::BlendOperation::Add,
        },
        alpha: keep_alpha,
    }), false);
    let glass_add = || make("glass add", "fs_main", Some(wgpu::BlendState {
        color: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::One,
            dst_factor: wgpu::BlendFactor::One,
            operation: wgpu::BlendOperation::Add,
        },
        alpha: keep_alpha,
    }), false);
    // side by side: with nothing in the driver's shader cache (a first start,
    // a new driver) each takes seconds to compile
    let [pipeline, opaque_eq, opaque_whole, glow, blended, glass_tint, glass_add, one0, one1, one2] = side_by_side([&pipeline, &opaque_eq, &opaque_whole, &glow, &blended, &glass_tint, &glass_add, &one0, &one1, &one2]);
    // Depth-only, single-sampled, front faces culled. Culling the FRONT rather
    // than the back pushes the stored depth to the far side of a solid, which
    // is the cheapest way to keep near-flat ground from shadowing itself.
    // (track meshes with their bones as a stream of their own: GpuMesh::split)
    let shadow_full = [
        wgpu::VertexBufferLayout { array_stride: (FLOATS_PER_VERTEX * 4) as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &VERTEX_FULL },
        wgpu::VertexBufferLayout { array_stride: 80, step_mode: wgpu::VertexStepMode::Instance, attributes: &VERTEX_INSTANCE },
    ];
    let shadow_split = [
        wgpu::VertexBufferLayout { array_stride: (SPLIT_FLOATS * 4) as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &VERTEX_SPLIT },
        wgpu::VertexBufferLayout { array_stride: 80, step_mode: wgpu::VertexStepMode::Instance, attributes: &VERTEX_INSTANCE },
        wgpu::VertexBufferLayout { array_stride: (BONE_FLOATS * 4) as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &VERTEX_BONES },
    ];
    let shadow_with = |label: &str, cull: Option<wgpu::Face>, split: bool| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(label),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: "vs_main",
            compilation_options: Default::default(),
            buffers: if split { &shadow_split } else { &shadow_full },
        },
        fragment: None,
        primitive: wgpu::PrimitiveState {
            cull_mode: cull,
            ..Default::default()
        },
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
    // ⚠ Track casters are two-sided as well: with the front faces culled a
    // single-sided panel facing the sun - a roof, a canopy, a board, a
    // bridge deck - left nothing in the map and cast no shadow. The depth
    // that put on every sunlit surface is covered by the bias (cascade_bias
    // + the normal offset + this pass's slope-scaled bias).
    // EVOVIEW_SHADOW_CULL=front: the old front-face culling, for A/B.
    let track_cull = crate::envc::var("EVOVIEW_SHADOW_CULL").map_or(false, |v| v == "front")
        .then_some(wgpu::Face::Front);
    let shadow_pipeline = shadow_with("shadow", track_cull, false);
    let shadow_split = shadow_with("shadow (split vertex)", track_cull, true);
    // ⚠ Cars cast two-sided: with the front faces culled only the underbody
    // was left, ~15 cm off the road - inside the bias - so cars cast nothing.
    let shadow_car = shadow_with("shadow (cars)", None, false);
    Pipelines { pipeline, blended, glass_tint, glass_add, shadow: shadow_pipeline, shadow_car, shadow_split, bind_group,
                light_bind_group, light_buf_far, light_bind_group_far, light_x, side, cabin_cam, bone_bg, glow, opaque_eq, opaque_whole, one_side: [one0, one1, one2], depth_pre }
}

/// How the frame is drawn - samples a pixel, the format the scene is drawn in -
/// and the switches the shaders are made with. Before the first pipeline.
fn frame_setup(device: &wgpu::Device, fly: bool, driving: bool, dlss: bool, format: wgpu::TextureFormat) -> (u32, wgpu::TextureFormat) {
    // Tracks used to run without MSAA: every foliage card, fence and kerb edge
    // crawled and the user read it as "track quality is far below cars".
    // 4x everywhere; EVOVIEW_TRACK_MSAA=1 trades it back for speed.
    let samples = if fly {
        // EVOVIEW_TRACK_MSAA = 1 | 4 (default 4; WebGPU only guarantees 1 and 4)
        // driving: 1 (TAA anti-aliases; 4x cost 3 ms at 3440x1440 and the
        // frame no longer fit its vsync slot)
        match crate::envc::var("EVOVIEW_TRACK_MSAA").ok().as_deref() {
            // DLSS / FSR take the aliased, jittered frame (and a single-sample depth)
            _ if dlss || crate::fsr::wanted() => 1,
            Some("1") => 1,
            Some("4") => 4,
            _ if driving => 1,
            _ => 4,
        }
    } else {
        4
    };
    // Driving: 24 cloud steps instead of 40 (TAA integrates the per-frame
    // dither; ~2 ms at 3440x1440). EVOVIEW_CLOUD_STEPS still wins.
    if driving && crate::envc::var_os("EVOVIEW_CLOUD_STEPS").is_none() {
        crate::envc::set_var("EVOVIEW_CLOUD_STEPS", "24");
    }
    // and 12 fog steps / 8 AO samples instead of 24 / 12 (taa.wgsl; the
    // history averages the per-frame jitter of both)
    if driving {
        for (k, v) in [("EVOVIEW_FOG_STEPS", "12"), ("EVOVIEW_AO_SAMPLES", "8")] {
            if crate::envc::var_os(k).is_none() {
                crate::envc::set_var(k, v);
            }
        }
    }
    // HDR on tracks (EVOVIEW_HDR=0 off): every pipeline drawing into the
    // main pass targets scene_format
    let hdr = fly && crate::envc::var("EVOVIEW_HDR").map_or(true, |v| v != "0");
    HDR.store(hdr, std::sync::atomic::Ordering::Relaxed);
    let scene_format = if hdr { HDR_FORMAT } else { format };
    // screen-space reflections (ssr.rs): the HDR scene, single-sampled (driving,
    // or EVOVIEW_TRACK_MSAA=1), through TAA; every main-pass pipeline then
    // declares its two extra targets
    crate::ssr::set_active(hdr && samples == 1 && crate::ssr::wanted()
        && device.features().contains(wgpu::Features::FLOAT32_FILTERABLE));
    (samples, scene_format)
}

/// Every pipeline made once for a scene of nothing, while the real one is
/// still being read (early.rs), and dropped: with nothing in the graphics
/// driver's cache - the first start of a build, a new driver - it takes
/// seconds to compile them, and finds them when `run` asks for the same.
pub fn rehearse(device: &wgpu::Device, queue: &wgpu::Queue, fly: bool, driving: bool, dlss: bool, ac1: bool) {
    let out = wgpu::TextureFormat::Bgra8UnormSrgb;
    let (samples, scene_format) = frame_setup(device, fly, driving, dlss, out);
    let mut car = Car::from_parts(Vec::new(), Vec::new(), Vec::new(), Vec::new());
    // (only its layouts are used: no tables of its own, no global changed)
    car.appended = true;
    if fly {
        car.materials.push(crate::asset::MaterialEntry {
            file: "none.material".into(), path: String::new(), shader: None, slots: Default::default(), params: Default::default(),
            colors: ac1.then(|| ("ac1Tone".to_string(), vec![0.0; 4])).into_iter().collect(),
        });
        car.track_env = Some(Box::new(crate::track::TrackEnv { n_materials: 1, planted: vec![(0, 0)], ..Default::default() }));
    }
    let mats = Materials::build(device, queue, &car);
    let uniform = |label| device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label), size: std::mem::size_of::<Uniforms>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
    let (camera, light) = (uniform("camera"), uniform("light camera"));
    let bones = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("bones"), size: ((MAX_BONES + crate::tyreflex::MATS) * 64) as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::STORAGE, mapped_at_creation: false });
    let (shadow, samp, _, _) = shadow_target_tex(device, 16);
    let hero = hero_shadow_target(device, 16);
    let clouds = crate::clouds::CloudGpu::new(device, queue, &car);
    let streaks = crate::rain::streak_view(device, queue, None);
    std::thread::scope(|s| {
        s.spawn(|| build_pipeline(device, scene_format, &camera, samples, &mats.layout, &bones, &mats.env_view, &mats.env_samp, &mats.brdf_view,
                                  &mats.lut_view, &shadow, &hero, &crate::lampshadow::Maps::new(device).view, &samp, &light, &clouds, None, None, [None; 3], None, &streaks));
        s.spawn(|| crate::fxgpu::FxGpu::new(device, queue, &car, &mats, scene_format, samples, &camera));
        s.spawn(|| crate::hud::Hud::new(device, out));
        if fly {
            s.spawn(|| crate::track::TrackRender::new(device, queue, &car, scene_format, samples, &shadow, &hero, &crate::lampshadow::Maps::new(device).view, &samp, &mats.lut_view, &mats, &clouds, None));
            s.spawn(|| crate::rainfall::Rainfall::new(device, scene_format));
            s.spawn(|| crate::taa::Taa::new(device, scene_format, 64, 64, 64, 64, samples));
            s.spawn(|| crate::ssr::active().then(|| crate::ssr::Ssr::new(device, scene_format, 64, 64)));
            s.spawn(|| crate::motion::Motion::new(device, 64, 64, samples, dlss || crate::fsr::wanted(), bones.size()));
            s.spawn(|| crate::post::Post::new(device, scene_format, out, 64, 64, samples, &mats.lut_view));
        }
    });
}

/// The jobs' results, each made on a thread of its own.
pub fn side_by_side<T: Send, const N: usize>(jobs: [&(dyn Fn() -> T + Sync); N]) -> [T; N] {
    std::thread::scope(|s| jobs.map(|j| s.spawn(j)).map(|t| t.join().unwrap_or_else(|e| std::panic::resume_unwind(e))))
}

/// What `build_pipeline` hands back. Grew past what a tuple should carry once
/// the shadow pass needed its own pipeline and camera binding.
pub struct Pipelines {
    pub pipeline: wgpu::RenderPipeline,
    pub blended: wgpu::RenderPipeline,
    /// glass pass 1 (multiply by tint) and pass 2 (add reflection)
    pub glass_tint: wgpu::RenderPipeline,
    pub glass_add: wgpu::RenderPipeline,
    pub shadow: wgpu::RenderPipeline,
    pub shadow_car: wgpu::RenderPipeline,
    /// `shadow` for meshes with split vertex streams (GpuMesh::split):
    /// slot 0 the vertex's first 12 floats, 1 the instances, 2 the bones
    pub shadow_split: wgpu::RenderPipeline,
    pub bind_group: wgpu::BindGroup,
    pub light_bind_group: wgpu::BindGroup,
    /// the far shadow cascade's light camera
    pub light_buf_far: wgpu::Buffer,
    pub light_bind_group_far: wgpu::BindGroup,
    /// the middle cascade's, the driven car's hero map's and the lamps' maps'
    /// (lampshadow.rs) light cameras
    pub light_x: [(wgpu::Buffer, wgpu::BindGroup); 2 + crate::lampshadow::JOBS],
    /// the cameras of a mirror and of the rear-view screen, with all the
    /// main one binds
    pub side: [(wgpu::Buffer, wgpu::BindGroup); 2],
    /// the cabin's cube's (probe.rs)
    pub cabin_cam: (wgpu::Buffer, wgpu::BindGroup),
    pub bone_bg: wgpu::BindGroup,
    /// emissive-only pass into the bloom buffer (fxgpu.rs)
    pub glow: wgpu::RenderPipeline,
    /// the opaque pipeline at depth Equal, no depth write, and the depth-only
    /// pass before it (`car_prepass`)
    pub opaque_eq: wgpu::RenderPipeline,
    /// the opaque pipeline without discards (`car_whole`)
    pub opaque_whole: wgpu::RenderPipeline,
    /// the opaque pipeline, `opaque_eq` and `opaque_whole` with the back faces
    /// left out (`one_sided`)
    pub one_side: [wgpu::RenderPipeline; 3],
    /// (and with the back faces left out)
    pub depth_pre: [wgpu::RenderPipeline; 2],
}

/// The depth prepasses (car_prepass, track.rs cut_prepass) shade at depth
/// Equal: both passes must give a vertex the same depth to the bit. They
/// run the same vertex shader, and on the GPUs tried that is enough.
/// EVOVIEW_PREPASS_INVARIANT=1 marks the position `@invariant` for a
/// driver that compiles the two differently (speckled holes in the cabin
/// or the foliage would be the sign). Not the default: it also stops the
/// compiler fusing the multiply-adds of world -> clip, and 16 km from the
/// origin that moved every edge of the Nordschleife by a fraction of a
/// pixel (mean 1.0 of 255 against the build before).
pub fn prepass_invariant(src: &str) -> String {
    if crate::envc::var("EVOVIEW_PREPASS_INVARIANT").map_or(false, |v| v == "1") {
        src.replace("    @builtin(position) clip: vec4<f32>,", "    @invariant @builtin(position) clip: vec4<f32>,")
    } else {
        src.to_string()
    }
}

/// The driven car's opaque parts get a depth-only pass before they are
/// shaded, from the cockpit cameras: the cabin is layer over layer of
/// two-sided panels in load order, and every one was shaded in full
/// (car opaque 3.6 ms at 3440x1440 against 0.8 from the chase camera).
/// EVOVIEW_CAR_PREPASS=0 off, 2 from every camera.
/// Does an opaque car material never drop a pixel (shader.wgsl shade()'s
/// discards: a fading rim, an AC1 light bar's steps, a cutout)?
fn car_whole(u: &crate::material::MaterialUniform) -> bool {
    u.fx_m[2] < 0.5 && u.gl_em[2] <= 8.5 && u.misc[1] <= 0.5
}

/// Is an opaque car material seen from its front only (MaterialData.cullMode
/// 0, most of them; material.rs misc.x)? Drawn from behind too, folds of the
/// driver's skin and the insides of panels showed. EVOVIEW_CAR_CULL=0: all
/// two-sided.
fn one_sided(u: &crate::material::MaterialUniform) -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    u.misc[0] < -0.5 && *ON.get_or_init(|| crate::envc::var("EVOVIEW_CAR_CULL").map_or(true, |v| v != "0"))
}

fn car_prepass() -> u8 {
    static ON: std::sync::OnceLock<u8> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_CAR_PREPASS").ok().and_then(|v| v.parse().ok()).unwrap_or(1))
}

/// Everything needed to animate a replay: the motion data, and which merged
/// meshes carry which drivers' instances.
pub struct Playback {
    pub replay: crate::replay::Replay,
    pub slots: Vec<crate::replayscene::Slot>,
    pub wheels: crate::replayscene::Wheels,
    /// where playback starts, seconds (--time)
    pub start: f32,
    /// laps and running order (replaytiming.rs), when the track has a line
    pub timing: Option<std::sync::Arc<crate::replaytiming::ReplayTiming>>,
}

/// Which replay camera is live beyond `follow` (see `rep_cam` in run).
struct RepCam {
    /// the auto director picks the car and the camera (director.rs)
    auto: bool,
    /// the track's TV cameras
    tv: bool,
    /// on Onboard: the watched car's camera (Slot::cams)
    car: usize,
}

impl RepCam {
    /// C: auto -> TV -> chase -> the car's own cameras -> side -> orbit ->
    /// free -> auto (TV and auto where there are TV cameras / lap timing)
    fn next(&mut self, follow: crate::camera::Follow, has_tv: bool, n_car: usize, has_auto: bool) -> crate::camera::Follow {
        use crate::camera::Follow::*;
        if self.auto {
            self.auto = false;
            self.tv = has_tv;
            self.car = 0;
            return Chase;
        }
        if self.tv {
            self.tv = false;
            return Chase;
        }
        match follow {
            Onboard if self.car + 1 < n_car => {
                self.car += 1;
                Onboard
            }
            Chase => {
                self.car = 0;
                Onboard
            }
            Free if has_auto => {
                self.auto = true;
                Chase
            }
            Free if has_tv => {
                self.tv = true;
                Chase
            }
            f => f.next(),
        }
    }

    fn name(&self, follow: crate::camera::Follow, pb: &Playback, car: Option<usize>) -> String {
        if self.auto {
            return "Auto".into();
        }
        if self.tv {
            return "TV".into();
        }
        if follow == crate::camera::Follow::Onboard {
            if let Some(c) = car.and_then(|ci| pb.slots.iter().find(|s| s.cars.contains(&ci)))
                .and_then(|s| s.cams.get(self.car.min(s.cams.len().saturating_sub(1)))) {
                return c.name.clone();
            }
        }
        follow.name().to_string()
    }
}

pub struct ViewOpts {
    pub start_fly: bool,
    pub ground: bool,
    pub title: String,
    /// Present for a replay; the car instances are then rewritten every frame.
    pub playback: Option<Playback>,
    /// Where to put the camera on load. A replay opens on the grid, which is
    /// nowhere near the middle of the track the generic framing would pick.
    pub focus: Option<Vec3>,
    /// content.kspkg, so engine banks can be read for the car being watched.
    pub pkg: Option<std::path::PathBuf>,
    /// `--bench`: fixed orbit, uncapped, prints stats and exits.
    pub bench: Option<crate::bench::Opts>,
    /// The car kept open so V / Shift+V (and `livery ...` on stdin) can
    /// switch its livery (livery.rs).
    pub livery: Option<crate::livery::Switcher>,
    /// 0 off, 1 keyboard drive, 2 scripted demo loop, 3 replay feed (drive.rs)
    pub drive: u8,
    /// `--replay-car`: one recorded car drives the rig
    pub replay_feed: Option<crate::drive::ReplayFeed>,
    /// `--track <id> --drive-car <car>`: one car driven on the track
    /// (trackdrive.rs); its slot's instances are rewritten every frame.
    pub track_drive: Option<crate::trackdrive::TrackDrive>,
    /// the track's TV cameras for the driven car (cams.rs)
    pub tv: Option<crate::cams::TvDirector>,
    /// EVOVIEW_DRIVE_LINE=1: the racing-line driver drives instead of the keys (0: nobody does;
    /// <track>/<layout>: along another track's line)
    pub line_driver: Option<crate::trackdrive::LineDriver>,
    /// the driven car's id (its camera settings in Saved Games)
    pub car_id: Option<String>,
    /// the track driven on (the setups folder files under it)
    pub track_id: Option<String>,
    /// free roam (freeroam.rs): Places and saved spots in the pause menu
    pub freeroam: bool,
    pub places: Vec<(String, Vec3, f32)>,
    /// the driven car's pit lane, stop and garage (pits.rs)
    pub pits: Option<crate::pits::Pits>,
    /// the driven car's lap timing and the leaderboard (laps.rs)
    pub laps: Option<crate::laps::Session>,
    /// `--ai N`: the opponents (race.rs), and their render slots (the
    /// scene's slots 1..; the AI's `slot` field counts from 1)
    pub race: Option<crate::race::Race>,
    pub ai_slots: Vec<crate::replayscene::Slot>,
    /// EVOVIEW_MP: online (mp.rs); the race's cars are the other players
    pub mp: Option<crate::mp::Mp>,
    /// `--edit`: the track editor over the drive (src/edit)
    pub edit: Option<Box<crate::edit::view::Editor>>,
}

impl Default for ViewOpts {
    fn default() -> Self {
        Self {
            start_fly: false,
            ground: true,
            title: "evoview - AC EVO".into(),
            playback: None,
            focus: None,
            pkg: None,
            bench: None,
            livery: None,
            drive: 0,
            replay_feed: None,
            track_drive: None,
            line_driver: None,
            tv: None,
            car_id: None,
            track_id: None,
            freeroam: false,
            places: Vec::new(),
            pits: None,
            laps: None,
            race: None,
            ai_slots: Vec::new(),
            mp: None,
            edit: None,
        }
    }
}

/// Every key the window understands, printed at startup and on F1. Keep in
/// step with main.rs's header and README. No key has two meanings: drive
/// mode's keys only exist in drive mode, the effects live on the F-keys and
/// the navigation block, free-look owns WASD Q E.
pub const KEYS: &str = "\
KEYS
  driving  (track drive: the original Assetto Corsa's keys) arrows drive, Z / X gear down / up,
           Space handbrake, H horn, L lights, Esc pause menu (car setup, pits, quit)
  cameras  F1 / C the car's driving cameras (Shift back), F6 its onboard cameras,
           F3 TV cameras, F5 orbit, F7 free (WASD, Q / E, right mouse), Ctrl + / - field of view
  toggles  Ctrl+A ABS, Ctrl+T traction control, T DRS (shuts on the brakes), N hybrid boost (held), Ctrl+H hide the HUD, Ctrl+O back to the pits,
           F9 leaderboard, Ctrl+Num 1 / 2 / 3 watch the previous / your / next car,
           Ctrl+F2..F12 the effects below (plain F-keys are the cameras while driving)
  view     drag orbit, wheel zoom, F free-look (WASD move, Q/E down/up, Shift fast,
           Alt slow), G floor, L track lighting, C camera (replays), M mute
  car      H light switch (off / stage 1 / 2 / 3), B driver, V / Shift+V livery,
           [ ] , . P 0 Enter animations, 1-9 doors and lids (in drive mode)
  pits     (track drive) P pit limiter, Tab pit menu (arrows / Shift / Enter in it),
           Home back to the pits (instant, setup menu up); stop on the box marker for the pit stop
  cluster  (track drive) drag it with the mouse, ` show / hide, Shift+` back to its place
  laps     (track drive) Backspace leaderboard on / off (it also shows after each lap)
  race     (--ai N) R radar automatic / on / off; Numpad 4 / 6 watch the other cars
           (online: the other players), Numpad 5 back to yours
  drive    N mode (off / keyboard / demo / replay), Up/I throttle, Down/K brake,
           Left/J Right/L steer, Space handbrake, X / Z gear up / down,
           Y wipers, T DRS
  aids     (track drive) Numpad 7/1 TC up/down, 8/2 ABS up/down, 9/3 brake
           bias front/rear; Ctrl+T / Ctrl+A switch TC / ABS off. Wheel: the game's own
           buttons, or --wheel-setup tc_up tc_down abs_up abs_down bias_up bias_down
  pad      (track drive, XInput; EVOVIEW_PAD=0 off) left stick steer, RT throttle,
           LT brake, A handbrake, RB / LB gear up / down, Y camera, X car lights,
           B pit limiter, Start pause menu (d-pad moves, A picks, B back, RB / LB section), Back leaderboard,
           d-pad up / down TC, right / left ABS, left stick click starter,
           right stick held back to the pits. Touch the pad and it drives; a
           driving key hands the car back to the keyboard. Stick and arrow keys
           both steer through the grip-limit assist (EVOVIEW_PAD_ASSIST=0 /
           EVOVIEW_KEY_ASSIST=0: without)
  effects  F1 this list, F2 night, F3 bloom, F4 dirt 0 / 0.5 / 1, F5 wet,
           F6 brake-disc temperature, F7 backfire, F8 tyre smoke, F9 dust,
           F10 indicators (off / left / right / hazard), F11 rain / fog light,
           F12 hot exhaust
  manual   (drive mode off) PageUp/PageDown rpm, Shift+PageUp/PageDown gear,
           Home/End speed, Insert brake pedal, Delete reverse
  replay   Space / P play, Left / Right 5 s (Shift 30 s), Up / Down or - = speed, , . scrub,
           R restart, C camera, [ ] car, Tab car list, ` hide the overlay; click / drag the timeline
  Esc quit (driving: the pause menu - car setup, pit strategy, back to the pits, quit)
";

/// No card with a Vulkan driver, in the player's words.
const NO_CARD: &str = "no graphics card with a working Vulkan driver was found. Install the newest driver from NVIDIA, AMD or Intel, and start the PC again";

pub async fn run(car: Car, skeleton: Option<crate::load::Skeleton>, animations: Vec<crate::load::Animation>, mut opts: ViewOpts) {
    let event_loop = EventLoop::new().unwrap();
    let mut wb = WindowBuilder::new()
        .with_title(opts.title.clone())
        .with_inner_size(winit::dpi::LogicalSize::new(1400, 850))
        .with_maximized(opts.edit.is_some() && opts.bench.is_none());
    if opts.bench.is_some() {
        // the bench renders offscreen at its own size; the window is a stub
        wb = wb.with_inner_size(winit::dpi::PhysicalSize::new(480, 270));
        // and stays behind whatever the user has open
        wb = wb.with_active(false).with_window_level(winit::window::WindowLevel::AlwaysOnBottom);
    }
    let window = Arc::new(wb.build(&event_loop).unwrap());
    crate::splash::front();
    // EVOVIEW_WHEEL=1: a force-feedback wheel drives the car (wheel.rs, ffb.rs)
    let mut wheel = if opts.track_drive.is_some() && crate::envc::var_os("EVOVIEW_WHEEL").is_some() {
        use winit::raw_window_handle::{HasWindowHandle, RawWindowHandle};
        let hwnd = match window.window_handle().map(|h| h.as_raw()) {
            Ok(RawWindowHandle::Win32(h)) => h.hwnd.get() as *mut std::ffi::c_void,
            _ => std::ptr::null_mut(),
        };
        match crate::wheel::Wheel::open(hwnd) {
            Ok(w) => {
                println!("wheel: {} (force feedback {}); devices {:?}", w.name,
                         if w.has_ffb() { "on" } else { "unavailable" }, w.devices());
                Some(w)
            }
            Err(e) => {
                println!("wheel: {e}");
                None
            }
        }
    } else {
        None
    };
    // a gamepad (pad.rs): only for a car someone drives - not in a bench or a
    // scripted drive, and a configured wheel keeps the car (EVOVIEW_PAD=0: off)
    let mut pad = if opts.track_drive.is_some() && wheel.is_none() && opts.bench.is_none() && opts.line_driver.is_none() {
        crate::pad::Pad::open()
    } else {
        None
    };
    // the pad has the car (it was touched last; a driving key takes it back)
    let mut pad_drives = false;
    // Escape / Start: the pause menu and the car setup screen (pause.rs)
    let mut pause = crate::pause::Pause::new(opts.mp.is_some(), opts.pits.is_some());
    pause.freeroam = opts.freeroam;
    pause.places = std::mem::take(&mut opts.places);
    // Ctrl+H: the driving HUD off (AC1's hide apps)
    let mut hud_off = false;
    // EVOVIEW_PAUSE_DEMO=menu|setup[:<section>]|graphics[:<row>]: open on the menu (captures)
    if let Ok(v) = crate::envc::var("EVOVIEW_PAUSE_DEMO") {
        pause.toggle();
        if v == "places" {
            for n in [crate::pause::Nav::Down, crate::pause::Nav::Down, crate::pause::Nav::Down, crate::pause::Nav::Ok] {
                pause.nav(n);
            }
        }
        if let Some(rest) = v.strip_prefix("graphics") {
            use crate::pause::Nav;
            let row = rest.trim_start_matches(':').parse::<usize>().unwrap_or(0);
            for n in [Nav::Down, Nav::Down, Nav::Ok].into_iter().chain(std::iter::repeat_n(Nav::Down, row)) {
                pause.nav(n);
            }
        }
        if let Some(rest) = v.strip_prefix("setup") {
            pause_cmd(crate::pause::Cmd::OpenSetup, &mut pause, &mut opts);
            for _ in 0..rest.trim_start_matches(':').parse::<usize>().unwrap_or(0) {
                pause.nav(crate::pause::Nav::NextTab);
            }
        }
    }
    let mut pause_keys: Option<(u32, String)> = crate::envc::var("EVOVIEW_PAUSE_KEYS").ok()
        .and_then(|v| { let (n, k) = v.split_once(':')?; Some((n.parse().ok()?, k.to_string())) });
    let mut pad_t = 0.0f64;
    // the arrow keys steer through the pad's assist (EVOVIEW_KEY_ASSIST=0:
    // the old rate limit and speed-scaled lock)
    let key_assist = crate::envc::var("EVOVIEW_KEY_ASSIST").map_or(true, |v| v != "0");
    let mut ffb = crate::ffb::Ffb::default();
    // the car's placement count the FFB last saw: a new one (a reset, the
    // pits, another car) fades the force back in
    let mut ffb_placed = u32::MAX;
    let mut kb_prev = [false; 3];
    // the last cockpit-aid press, for the HUD pop-up (aids.rs); and the
    // EVOVIEW_AIDS_DEMO=s scripted presses (captures)
    let mut aid_pop: Option<crate::aids::Pop> = None;
    let mut aid_demo = (0.0f32, 0usize);
    let mut ffb_set = crate::ffb::Settings::from_env();
    if wheel.is_some() {
        println!("ffb: gain {:.2}, wheel {:.0} deg, min damper {:.2}, damper gain {:.2}, rate damping {:.4}, trim x{:.2}{} (from {})",
            ffb_set.gain, ffb_set.wheel_range, ffb_set.min_damper, ffb_set.damper_gain, ffb_set.rate_damping, ffb_set.boost,
            if ffb_set.legacy { ", LEGACY chain" } else { "" }, ffb_set.source);
        let e = ffb_set.enh;
        println!("ffb road effects: kerbs {:.2}, bumps {:.2}, slips {:.2}, ABS {:.2}", e.curbs, e.gforce, e.slips, e.abs);
    }
    let t_device = std::time::Instant::now();

    // opened while the scene was read (early.rs), if that one can show on
    // this window
    let early = crate::early::take(opts.bench.is_some(), opts.start_fly)
        .and_then(|g| Some((g.instance.create_surface(window.clone()).ok().filter(|s| g.adapter.is_surface_supported(s))?, g)));
    let (_instance, surface, adapter, device, queue, dlss_device, textures) = match early {
        Some((s, g)) => (g.instance, s, g.adapter, g.device, g.queue, g.dlss, g.textures),
        None => {
            let instance = crate::early::instance();
            let surface = instance.create_surface(window.clone()).unwrap_or_else(|_| panic!("{NO_CARD}"));
            let adapter = instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::HighPerformance,
                    compatible_surface: Some(&surface),
                    force_fallback_adapter: false,
                })
                .await
                .unwrap_or_else(|| panic!("{NO_CARD}"));
            let (device, queue, dlss) = crate::early::device(&adapter, opts.bench.is_some(), opts.start_fly)
                .unwrap_or_else(|e| panic!("the graphics card {} could not be opened. Is it too old, or its driver? ({e})", adapter.get_info().name));
            (instance, surface, adapter, device.into(), queue.into(), dlss, Default::default())
        }
    };
    println!("GPU: {} ({:?})", adapter.get_info().name, adapter.get_info().backend);
    crate::vram::hog(&device, 0);
    // shared with the "mp cars" worker, which uploads a late joiner's meshes,
    // and with the submit thread (submit.rs)
    let mut submitter = if crate::submit::enabled() { crate::submit::Submitter::new(queue.clone()) } else { None };
    crate::perf::add("device init", t_device.elapsed().as_secs_f64());

    let size = window.inner_size();
    let caps = surface.get_capabilities(&adapter);
    let format = caps
        .formats
        .iter()
        .copied()
        .find(|f| f.is_srgb())
        .unwrap_or(caps.formats[0]);
    let mut config = wgpu::SurfaceConfiguration {
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        format,
        width: size.width.max(1),
        height: size.height.max(1),
        // Fifo (vsync) by default - a viewer has no reason to burn a GPU
        // rendering frames nobody sees. EVOVIEW_NOVSYNC=1 uncaps it, which is
        // how you measure real headroom rather than the monitor's refresh.
        present_mode: if opts.bench.is_some() {
            crate::bench::present_mode(&caps)
        } else if crate::envc::var("EVOVIEW_NOVSYNC").is_ok() {
            wgpu::PresentMode::AutoNoVsync
        } else {
            wgpu::PresentMode::Fifo
        },
        alpha_mode: caps.alpha_modes[0],
        view_formats: vec![],
        desired_maximum_frame_latency: 2,
    };
    surface.configure(&device, &config);
    // Bench: render to an offscreen target of the requested size, so 4K can
    // be measured on a smaller monitor and the compositor stays out of the
    // numbers. From here on `config` is the RENDER size; the surface keeps
    // the stub window's size and is never presented to.
    let bench_rt = opts.bench.as_ref().map(|b| {
        config.width = b.width;
        config.height = b.height;
        device.create_texture(&wgpu::TextureDescriptor {
            label: Some("bench target"),
            size: wgpu::Extent3d { width: b.width, height: b.height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        })
    });

    // the free roam map's plants are sown while the scene is made
    let mut sowing = car.track_env.as_ref().and_then(|e| e.collision.as_ref()?.terrain.as_ref()).and_then(|t| {
        let (plan, ground) = (t.plan.clone()?, t.drawn.clone()?);
        let mut p = crate::planting::Planting::new(plan.clone(), ground);
        if let Some(td) = opts.track_drive.as_ref() {
            p.prime(td.pos);
        }
        Some((p, plan))
    });
    // the first scene's uploads keep their staging small (material::stage)
    crate::material::FIRST_LOAD.store(true, std::sync::atomic::Ordering::Relaxed);
    let mut materials = crate::perf::time("materials+tex upload", || {
        Materials::build_reusing(&device, &queue, &car, textures)
    });
    let (mut meshes, mut lo, mut hi, total_tris) = crate::perf::time("scene upload", || {
        if crate::grid::wanted() {
            crate::grid::build(&device, &car, &materials)
        } else {
            crate::cull::GROW_ROWS.store(opts.start_fly && crate::envc::var("EVOVIEW_NO_CULL").is_err() && crate::envc::var_os("EVOVIEW_ROWS_ALL").is_none(), std::sync::atomic::Ordering::Relaxed);
            build_scene_flushing(&device, &queue, &car, Some(&materials))
        }
    });
    // A track often has one sky/prop mesh kilometres out. Framing on the
    // raw AABB starts the camera in space. Use the bulk of the vertices.
    if opts.start_fly && !crate::grid::wanted() {
        if let Some((a, b)) = robust_bounds(&car) {
            lo = a;
            hi = b;
        }
    }
    // The floor is scenery: keep its index so it can be dropped from the draw
    // without disturbing the car meshes.
    let mut ground_mesh = None;
    if opts.ground && !crate::grid::wanted() {
        let mut g = ground_quad(&device, lo, hi);
        g.draws = vec![(0, 6, materials.ground)];
        meshes.push(g);
        ground_mesh = Some(meshes.len() - 1);
    }
    let mut ground_on = opts.ground;
    if meshes.is_empty() {
        eprintln!("nothing renderable in that file");
        return;
    }
    println!("uploaded {} mesh(es), {} triangles; bounds {:?} .. {:?}",
             meshes.len(), total_tris, lo, hi);
    let mut cam = Orbit::framing(lo, hi);
    // EVOVIEW_ORBIT=<distance x>[,<yaw deg>[,<pitch deg>]]: the showroom
    // orbit's start (bench captures of a car up close, A/B look checks)
    if let Ok(v) = crate::envc::var("EVOVIEW_ORBIT") {
        let p: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        if let Some(&k) = p.first() { cam.distance *= k.clamp(0.05, 20.0); }
        if let Some(&y) = p.get(1) { cam.yaw = y.to_radians(); }
        if let Some(&pi) = p.get(2) { cam.pitch = pi.to_radians(); }
    }

    let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("camera"),
        size: std::mem::size_of::<Uniforms>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    // One uniform buffer of bone matrices, rewritten every frame while an
    // animation is playing.
    let identity: [f32; 16] = [
        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    // ...and one more block of MAX_BONES per replay car (shader.wgsl), each
    // car's own rig posed from its recording
    let bone_blocks = 1 + opts.playback.as_ref().map_or(0, |pb| pb.replay.cars.len());
    // ...then the tyre flex block (tyreflex.rs: the player's four corners,
    // off until the drive writes them; each opponent model's four; the flex
    // mask), where shader.wgsl finds it from the buffer's end
    let flex_data = car.tyre_flex.clone();
    let flex_scales = crate::tyreflex::scales(&car);
    let flex_off = (MAX_BONES * bone_blocks * 64) as u64;
    let mut bone_init = vec![identity; MAX_BONES * bone_blocks];
    bone_init.resize(MAX_BONES * bone_blocks + crate::tyreflex::MATS, [0.0; 16]);
    // (the mask is the shared Tyre_Flex_Mask: the player's, else an opponent's)
    if let Some(f) = flex_data.as_ref().or_else(|| opts.ai_slots.iter().find_map(|s| s.flex.as_ref())) {
        let mask: &[[f32; 16]] = bytemuck::cast_slice(&f.mask);
        bone_init[MAX_BONES * bone_blocks + crate::tyreflex::CORNERS..].copy_from_slice(mask);
    }
    // an opponent model's corners (race slot si: entries 4 si ..): fixed;
    // its wheel instances carry each car's V and L
    for (i, s) in opts.ai_slots.iter().enumerate() {
        if let (Some(f), true) = (s.flex.as_ref(), crate::tyreflex::slot_ok(i + 1)) {
            let at = MAX_BONES * bone_blocks + 4 * (i + 1);
            bone_init[at..at + 4].copy_from_slice(&crate::tyreflex::corner_mats(f, [Some((0.0, 0.0)); 4], flex_scales[0]));
        }
    }
    let bone_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("bones"),
        contents: bytemuck::cast_slice(&bone_init),
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC,
    });
    let (samples, scene_format) = frame_setup(&device, opts.start_fly, opts.track_drive.is_some(), dlss_device, format);
    let hdr = HDR.load(std::sync::atomic::Ordering::Relaxed);
    // Cars get the game's hero shadow: a map fitted to the car, redrawn only
    // when the pose changes (shadow_invalid), since the car is static.
    let hero_on = !opts.start_fly && crate::envc::var("EVOVIEW_NO_SHADOW").is_err()
        && crate::envc::var("EVOVIEW_NO_HERO").is_err();
    let shadows_on = (opts.start_fly && crate::envc::var("EVOVIEW_NO_SHADOW").is_err()) || hero_on;
    let mut last_pose: Vec<[f32; 16]> = Vec::new();
    let shadow_dim = if hero_on { hero_dim() } else { SHADOW_DIM };
    let (shadow_view, shadow_samp, shadow_layers, shadow_tex) = shadow_target_tex(&device, shadow_dim);
    // (the track editor's look of the map takes them, too)
    let (shadow_view, shadow_samp) = (Arc::new(shadow_view), Arc::new(shadow_samp));
    // Driving: the near cascade's scenery is drawn once into this cache per
    // grid cell of its centre and copied in each frame; only the car is
    // redrawn on top (the whole cascade every frame cost ~8 ms at 3440x1440).
    // EVOVIEW_SHADOW_CACHE=0 draws it all every frame again.
    // how far the near cascade reaches towards the sun (near_reach)
    let mut reach = SHADOW_SPAN * 2.0;
    let cached = opts.track_drive.is_some() && shadows_on && !hero_on
        && crate::envc::var("EVOVIEW_SHADOW_CACHE").map_or(true, |v| v != "0");
    // With the car in its own hero map the near cascade holds the
    // scenery alone: drawn straight into its layer when the cell changes, no
    // cache texture and no 64 MB copy a frame.
    let dhero = cached && drive_hero() && opts.playback.is_none();
    let hero_shadow = Arc::new(hero_shadow_target(&device, if dhero { hero_dim() } else { 1 }));
    let make_shadow_cache = |device: &wgpu::Device| {
        let t = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow cache"), // (read by shadowpatch.rs)
            size: wgpu::Extent3d { width: shadow_dim, height: shadow_dim, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let v = t.create_view(&Default::default());
        (t, v)
    };
    // ⚠ with the hero map the opponents (race / online) were in NO shadow
    // map: the near layer held the scenery alone and the hero box only the
    // player (plus a square-clipped slice of an opponent beside it). While
    // opponents exist the hero path keeps the cache too (made on first need)
    // and draws them over it each frame, as the plain cached path draws cars.
    let mut shadow_cache = (cached && !dhero).then(|| make_shadow_cache(&device));
    let mut hero_opp_last = false;
    // the live layer's squares with cars drawn in them (shadowpatch.rs);
    // None: it is not the cache with these cars, copy it whole
    let mut patch_last: Option<Vec<crate::shadowpatch::Rect>> = None;
    let mut patch: Option<(crate::shadowpatch::Patch, wgpu::BindGroup)> = None;
    let traffic_reach = |meshes: &[GpuMesh], gi: &[(usize, usize, usize)]| gi.iter().map(|t| meshes[t.2].radius).fold(0.0f32, f32::max) + 0.5;
    let mut shadow_cache_vp: Option<glam::Mat4> = None;
    // far cascade: tracks only (a car is all inside its hero map)
    let far_on = shadows_on && !hero_on && opts.start_fly && cascades();
    let mid_on = far_on && mid_cascade();
    let light_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("light camera"),
        size: std::mem::size_of::<Uniforms>() as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    crate::perf::vram_note("before clouds");
    let clouds = Arc::new(crate::clouds::CloudGpu::new(&device, &queue, &car));
    crate::perf::vram_note("clouds");
    // what the rain drops on the glass refract (rain.rs), single-sample only
    let no_refract = crate::envc::var_os("EVOVIEW_NO_REFRACT").is_some();
    // ⚠ sized for the monitor, not the window: it is bound into the main
    // bind groups, so it cannot follow a resize, and a window grown past it
    // (windowed -> fullscreen) refracted a stale copy on its right and
    // bottom. A frame larger than the copy goes without refraction.
    let scene_copy = (opts.track_drive.is_some() && samples == 1).then(|| {
        let mon = window.current_monitor().map(|m| m.size()).map_or((0, 0), |s| (s.width, s.height));
        crate::rain::SceneCopy::new(&device, scene_format, config.width.max(mon.0), config.height.max(mon.1))
    });
    let copy_fits = |c: &crate::rain::SceneCopy, w: u32, h: u32| w <= c.size.0 && h <= c.size.1;
    // the side windows' streak maps (rain.rs), a 1-texel stand-in without
    let streak_view = crate::rain::streak_view(&device, &queue, car.rain_streaks.as_deref().map(|v| v.as_slice()));
    // the windshield rain maps on the GPU (rain.rs)
    let rain_views: Vec<Option<std::sync::Arc<wgpu::TextureView>>> = car.rain_tex.iter()
        .map(|t| t.and_then(|i| materials.textures.get(&device, &queue, &car, i, false)))
        .collect();
    // The driven car's reflection probe (probe.rs): HDR only, since the
    // track pipelines write tonemapped light otherwise. EVOVIEW_PROBE=0 off.
    let mut probe = (opts.track_drive.is_some() && hdr
        && crate::envc::var("EVOVIEW_PROBE").map_or(true, |v| v != "0"))
        .then(|| crate::probe::Probe::new(&device, &queue, scene_format, samples));
    // the cabin's own (probe.rs; with screen-space reflections the cars'
    // pipelines have targets its pass has not)
    let mut cabin_probe = (probe.is_some() && crate::probe::cabin_wanted() && !crate::ssr::active())
        .then(|| crate::probe::Probe::new(&device, &queue, scene_format, samples));
    let cabin_at = crate::probe::Cabin::of(car.fx.as_deref());
    let mut cabin_turn = false;
    let mirror_tint = crate::envc::var("EVOVIEW_MIRROR_TINT").map_or(false, |v| v == "1");
    crate::perf::vram_note("probe");
    crate::early::rehearsed();
    let mut lamp_maps = crate::lampshadow::Maps::new(&device);
    let pipes = crate::perf::time("pipeline creation", || {
        build_pipeline(
            &device, scene_format, &uniform_buf, samples, &materials.layout, &bone_buf,
            &materials.env_view, &materials.env_samp, &materials.brdf_view, &materials.lut_view,
            &shadow_view, &hero_shadow, &lamp_maps.view, &shadow_samp, &light_buf, &clouds, probe.as_ref().map(|p| &*p.cube), cabin_probe.as_ref().map(|p| &*p.cube),
            [rain_views[0].as_deref(), rain_views[1].as_deref(), rain_views[2].as_deref()],
            scene_copy.as_ref().map(|c| &c.view), &streak_view)
    });
    let (pipeline, blended, bind_group, bone_bg) =
        (&pipes.pipeline, &pipes.blended, &pipes.bind_group, &pipes.bone_bg);
    // Effects (fxstate.rs / fxgpu.rs): lights, LEDs, dash, particles, bloom.
    let mut fxst = crate::fxstate::FxState::from_env();
    let wet_pinned = crate::envc::var_os("EVOVIEW_WET").is_some();
    fxst.blink_phase = crate::envc::var("EVOVIEW_BLINK").ok().map(|v| v.trim() == "1");
    crate::perf::vram_note("scene upload + pipelines");
    let mut fxg = crate::fxgpu::FxGpu::new(&device, &queue, &car, &materials, scene_format, samples, &uniform_buf);
    // the car itself is dropped below (RAM); the effect data stays
    let car_fx: Option<Box<crate::fxdata::CarFx>> = car.fx.clone();
    let pipes_all = &pipes;
    let mut bench = opts.bench.take().map(|b| {
        let mut bench = crate::bench::Bench::new(b, &device, &queue);
        bench.info = vec![
            ("meshes", meshes.len() as f64),
            ("draws", meshes.iter().map(|m| m.draws.len()).sum::<usize>() as f64),
            ("tris", total_tris as f64),
            ("instanced_tris", meshes.iter()
                .map(|m| m.index_count as f64 / 3.0 * m.instance_count as f64).sum::<f64>()),
            ("instances", meshes.iter().map(|m| m.instance_count as f64).sum::<f64>()),
            ("textures", car.textures.len() as f64),
            ("materials", car.materials.len() as f64),
        ];
        // the heaviest meshes, so a slow scene says WHERE the triangles are
        let mut top: Vec<(f64, String)> = meshes
            .iter()
            .map(|m| {
                let name = car.meshes.get(m.src).map_or("(floor)", |x| x.name.as_str());
                (m.index_count as f64 / 3.0 * m.instance_count as f64,
                 format!("{name} x{} ({} tris each)", m.instance_count, m.index_count / 3))
            })
            .collect();
        top.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
        top.truncate(8);
        bench.top = top;
        bench
    });
    // Track geometry gets its own pipeline; None for a car on its own.
    crate::perf::vram_note("car fx");
    let mut track = crate::track::TrackRender::new(
        &device, &queue, &car, scene_format, samples, &shadow_view, &hero_shadow, &lamp_maps.view, &shadow_samp, &materials.lut_view, &materials,
        &clouds, probe.as_ref().map(|p| &*p.cube));

    // (the track editor's look of the map comes and goes after these)
    let scene_own = (meshes.len(), materials.groups.len(), track.as_ref().map_or(0, |t| t.grass_sets()));

    // Manual animation control. Each take has its own open/closed target and
    // its own playhead, so a door, the other door and the hood can all be open
    // together instead of one at a time.
    #[derive(Clone, Copy)]
    struct AnimState {
        open: bool,
        t: f32,
        len: f32,
    }
    let mut anim_state: Vec<AnimState> = animations
        .iter()
        .map(|a| AnimState { open: false, t: 0.0, len: a.frames as f32 / a.fps.max(1.0) })
        .collect();
    let mut selected = 0usize;
    if !animations.is_empty() {
        println!("animations ({}):", animations.len());
        for (i, a) in animations.iter().enumerate() {
            println!("  {}  {}", i + 1, a.name);
        }
        println!("  1-9 toggle open/closed  ·  0 close all  ·  [ ] select  ·  \
, . scrub the selected one  ·  Enter toggles selected");
    }
    // Drive mode (drive.rs + carrig.rs): N cycles off / keyboard / demo.
    let mut drive: Option<crate::drive::Drive> = skeleton
        .as_ref()
        .and_then(|s| s.rig.as_deref())
        .filter(|_| opts.playback.is_none())
        .map(crate::drive::Drive::new);
    // wipers run while it rains (Y still toggles them)
    if let Some(d) = drive.as_mut() {
        d.wipers_on = fxst.rain > 0.0;
    }
    // 4 = following the track drive (trackdrive.rs through Drive::follow)
    let mut drive_mode: u8 = if drive.is_some() && opts.track_drive.is_some() {
        4
    } else if drive.is_some() {
        opts.drive
    } else {
        0
    };
    let mut was_night = false;
    if drive_mode == 1 {
        if let Some(d) = drive.as_mut() { d.cs.gear = 1; }
    }
    let mut demo_t = 0.0f32;
    let mut shadow_tick = 0u32;
    let mut feed = opts.replay_feed.take();
    // replay cars with a rig: each one's Drive + recording state (replayscene
    // Slot::skel), made on first sight
    let mut rep_rigs: std::collections::HashMap<usize, (crate::drive::Drive, crate::drive::ReplayRig)> = Default::default();
    // their bone blocks (1 + car), gathered on the CPU and uploaded in one
    // write a frame (a write per car was ~50 queue calls)
    let mut rep_bones: Vec<[f32; 16]> = Vec::new();
    // replay rigs to pose once the camera is final (car, slot, its centre),
    // and which cars were posed last frame
    let mut pose_jobs: Vec<(usize, usize, Vec3)> = Vec::new();
    let mut posed_last: Vec<bool> = Vec::new();
    let mut slot_reach: Vec<f32> = Vec::new();
    let n_modes: u8 = if feed.is_some() { 4 } else { 3 };
    if drive.is_some() {
        let _ = ();
    }
    if opts.bench.is_none() {
        print!("{KEYS}");
    }
    // EVOVIEW_RENDER_SCALE (taa.rs): tracks draw the scene smaller than the
    // screen and TAA upsamples it
    let mut render_scale = if opts.start_fly { crate::taa::render_scale() } else { 1.0 };
    let (mut rw, mut rh) = crate::taa::scaled(config.width, config.height, render_scale);
    let mut targets = make_targets(&device, rw, rh, config.format, samples);
    // TAA on tracks (taa.rs): the main pass resolves into taa.cur and the
    // resolve pass writes the screen. Backslash toggles it.
    // falling rain after TAA (rainfall.rs), and the camera's last position
    // for its velocity
    crate::perf::vram_note("track render");
    let mut rainfall = opts.start_fly.then(|| crate::rainfall::Rainfall::new(&device, scene_format));
    let mut rain_eye: Option<Vec3> = None;
    let mut taa = opts.start_fly.then(|| crate::taa::Taa::new(&device, scene_format, config.width,
                                                               config.height, rw, rh, samples));
    if render_scale < 1.0 {
        if let Some(t) = taa.as_mut() {
            t.on = true;
        }
    }
    crate::perf::vram_note("taa");
    let mut ssr = crate::ssr::active().then(|| crate::ssr::Ssr::new(&device, scene_format, rw, rh));
    // DLSS (dlss.rs) in TAA's place, when its device opened and NGX starts
    // NGX's start takes ~2.7 s, so it runs on a thread: the first frames are
    // TAA's, upsampling from DLSS's render size, and DLSS takes over the
    // frame it is ready (the render size, motion vectors and targets are
    // DLSS's from the start)
    struct SendDlss(Result<crate::dlss::Dlss, String>);
    // SAFETY: NGX's Init and the textures / pipeline Dlss::new makes touch
    // no queue; the result moves to the render thread once, whole
    unsafe impl Send for SendDlss {}
    let mut dlss: Option<crate::dlss::Dlss> = None;
    let mut dlss_job = match (dlss_device, taa.as_mut()) {
        (true, Some(t)) => {
            t.on = true;
            let (dev, w, h) = (device.clone(), config.width, config.height);
            std::thread::Builder::new().name("dlss init".into())
                .spawn(move || SendDlss(crate::perf::time("init: dlss", || crate::dlss::Dlss::new(&dev, w, h, scene_format))))
                .ok()
        }
        _ => None,
    };
    // the bench measures DLSS frames: it waits for it (EVOVIEW_DLSS_ASYNC_BENCH=1:
    // it does not, to test the hand-over)
    if bench.is_some() && crate::envc::var_os("EVOVIEW_DLSS_ASYNC_BENCH").is_none() {
        if let Some(j) = dlss_job.take() {
            match j.join() {
                Ok(SendDlss(Ok(d))) => dlss = Some(d),
                Ok(SendDlss(Err(e))) => eprintln!("DLSS: {e} - TAA"),
                Err(_) => eprintln!("DLSS: its start stopped - TAA"),
            }
        }
    }
    // AMD FSR (fsr.rs) in TAA's place: any Vulkan GPU, when its dlls load
    let mut fsr = match (crate::fsr::wanted() && dlss.is_none() && dlss_job.is_none(), taa.as_mut()) {
        (true, Some(t)) => match crate::fsr::Fsr::new(&device, config.width, config.height, samples) {
            Ok(f) => {
                t.on = true;
                println!("FSR on: render {rw}x{rh} -> {}x{}", config.width, config.height);
                Some(f)
            }
            Err(e) => {
                eprintln!("FSR: {e} - TAA");
                None
            }
        },
        _ => None,
    };
    // per-pixel motion vectors for TAA (motion.rs); EVOVIEW_MOTION=0 off
    // (DLSS / FSR need them: always on with either, plus their RG16 copy)
    let ext_up = dlss.is_some() || dlss_job.is_some() || fsr.is_some();
    let mut motion = taa.as_ref().filter(|_| crate::motion::wanted() || ext_up)
        .map(|_| crate::motion::Motion::new(&device, rw, rh, samples, ext_up, bone_buf.size()));
    // the driven car's wheel bones and their centres (fast spin, motion.wgsl)
    if let (Some(mo), Some(s)) = (motion.as_ref(), skeleton.as_ref()) {
        let spin: Vec<(usize, glam::Vec3)> = s.rig.as_deref().map_or(Vec::new(), |r| {
            r.corners.iter().flat_map(|c| c.spin.iter().map(|&(b, _)| b))
                .filter_map(|b| s.bind.get(b).map(|m| (b, glam::Vec3::new(m[12], m[13], m[14]))))
                .collect()
        });
        mo.set_spin(&queue, &spin);
    }
    // the game's post effects after TAA (post.rs): veil, vignette, sharpen,
    // motion blur, auto exposure. EVOVIEW_POST=0 off.
    let mut post = taa.as_ref().filter(|_| crate::envc::var("EVOVIEW_POST").map_or(true, |v| v != "0"))
        .map(|_| crate::post::Post::new(&device, scene_format, config.format, config.width, config.height, samples,
                                         &materials.lut_view));
    if hdr {
        // the HDR target has to go through TAA and the post tonemap
        if let Some(t) = taa.as_mut() {
            t.on = true;
        }
        if post.is_none() {
            eprintln!("HDR needs the post chain: EVOVIEW_POST=0 ignored");
            post = Some(crate::post::Post::new(&device, scene_format, config.format, config.width, config.height, samples,
                                               &materials.lut_view));
        }
    }
    // Driving, the camera rides the car: camera motion blur smears all the
    // scenery past the windscreen (the "ghosting" at speed). Off unless
    // EVOVIEW_MOTION_BLUR asks for it; / still toggles it.
    if opts.track_drive.is_some() && crate::envc::var_os("EVOVIEW_MOTION_BLUR").is_none() {
        if let Some(p) = post.as_mut() {
            p.motion_blur = 0.0;
        }
    }
    crate::perf::vram_note("ssr");
    let mut hud = crate::perf::time("init: hud", || crate::hud::Hud::new(&device, config.format));
    // the driving cluster (cluster.rs) and the pedals it shows
    let mut cluster = crate::perf::time("init: cluster", crate::cluster::Cluster::load);
    // the opponent the camera follows instead of our car (online: another
    // player): EVOVIEW_VIEW_AI=k at start, Numpad 4 / 6 cycle, Numpad 5 ours
    let mut view_ai: Option<usize> = crate::envc::var("EVOVIEW_VIEW_AI").ok().and_then(|v| v.parse().ok());
    // online: late joiners' cars, loaded one at a time on a worker thread
    // (replayscene::load_net_car) and appended to the scene when done
    // (with its meshes already uploaded, materials unresolved: build_scene_deferred)
    // and its materials, when built there too
    // (number, model, its generation in mp, the result)
    type NetCar = (u16, String, u32, Result<(crate::asset::Car, crate::replayscene::Slot, Option<Vec<GpuMesh>>, Option<Materials>), String>);
    let (net_job_tx, net_job_rx) = std::sync::mpsc::channel::<(u16, String, Option<Vec<u8>>, u32)>();
    let (net_done_tx, net_done_rx) = std::sync::mpsc::channel::<NetCar>();
    if let (Some(_), Some(pkg)) = (opts.mp.as_ref(), opts.pkg.clone()) {
        // EVOVIEW_JOIN_PACK=0: the joiner's vertices packed and uploaded on
        // the render thread, as before (~25 ms of its join frame)
        let pack = crate::envc::var("EVOVIEW_JOIN_PACK").map_or(true, |v| v != "0");
        // EVOVIEW_JOIN_MATS=0: its materials built on the render thread, as
        // before (~20-35 ms of its join frame). On the worker they share the
        // scene's texture cache (one map, locked) as the render thread's did.
        let mats_on = crate::envc::var("EVOVIEW_JOIN_MATS").map_or(true, |v| v != "0");
        let tex_cache = materials.textures.clone();
        let (device, queue) = (device.clone(), queue.clone());
        std::thread::Builder::new().name("mp cars".into()).spawn(move || {
            for (n, car, fs, gen) in net_job_rx {
                let t = std::time::Instant::now();
                let r = crate::replayscene::load_net_car(&pkg, None, &car, fs.as_deref(), &format!("n{n}"))
                    .map(|(c, slot)| {
                        let mm = mats_on.then(|| {
                            let _t = crate::bench::cpu("join mats (worker)");
                            Materials::build_reusing(&device, &queue, &c, tex_cache.clone())
                        });
                        let g = pack.then(|| build_scene_deferred(&device, &c).0);
                        (c, slot, g, mm)
                    });
                println!("mp: car #{n} ({car}) loaded in {:.1}s", t.elapsed().as_secs_f32());
                if net_done_tx.send((n, car, gen, r)).is_err() {
                    break;
                }
            }
        }).ok();
    }
    // online chat being typed (Shift+Enter or Numpad / opens it)
    let mut chat_input: Option<String> = None;
    let mut pedals = (0.0f32, 0.0f32, None::<f32>, 0.0f32);

    // a scripted AC1 car's graphics script (carfx.rs); the sound it
    // makes is part of the car's (ac1sound.rs)
    let mut car_gfx = opts.track_drive.as_ref().and(car.fx.as_ref()).and_then(|f| f.script.as_ref()).and_then(|s| match crate::carfx::CarFx::new(s) {
        Ok(c) => Some(c),
        Err(e) => {
            println!("car graphics script: {e}");
            None
        }
    });
    // The driven car's sound (carsound.rs): the game's FMOD with every bank
    // the car's events use, fed by the drive model. --no-sound / M mute.
    // FMOD and the car's banks load on a thread (~0.7 s): the first frames
    // draw meanwhile and the sound joins when it is ready (the studio API is
    // thread-safe in its default, asynchronous mode)
    struct SendSnd(Result<crate::carsound::CarSound, String>);
    // SAFETY: FMOD Studio objects may be used from any thread outside
    // FMOD_STUDIO_INIT_SYNCHRONOUS_UPDATE, which only the offline WAV
    // capture sets; the handle moves to the render thread once, whole
    unsafe impl Send for SendSnd {}
    let mut car_snd: Option<crate::carsound::CarSound> = None;
    // the sounds of the map being edited, for when that is in
    let mut edit_zones: Option<Vec<crate::soundzone::Zone>> = None;
    // A replay's sound: the watched car's (carsound.rs, as driving: engine
    // inside / outside, wheels, wind) built on a thread for its model and
    // rebuilt when the watched car is another model, the old one playing
    // meanwhile; the nearest other cars' engines as its AI voices.
    // M mutes; --no-sound / --bench / EVOVIEW_NO_SOUND: none.
    let rep_snd_on = opts.playback.is_some() && opts.pkg.is_some() && crate::envc::var_os("EVOVIEW_NO_SOUND").is_none()
        && !std::env::args().any(|a| a == "--no-sound" || a == "--bench" || a == "--drive-test");
    let mut rep_snd: Option<(String, crate::carsound::CarSound)> = None;
    let mut rep_snd_job: Option<(String, std::thread::JoinHandle<SendSnd>)> = None;
    let mut rep_snd_failed: std::collections::HashSet<String> = Default::default();
    let mut rep_muted = false;
    if rep_snd_on {
        println!("replay sound: the game's FMOD, the watched car and the nearest others (M mutes)");
    }
    let mut car_snd_job = match (opts.track_drive.as_ref(), opts.pkg.as_ref()) {
        (Some(td), Some(pkg)) if crate::envc::var_os("EVOVIEW_NO_SOUND").is_none() => {
            let evs = car.fx.as_ref().map_or(Vec::new(), |f| f.actor.audio_events.clone());
            let bf = car.fx.as_ref().and_then(|f| f.backfire.clone());
            let (pkg, model, track) = (pkg.clone(), td.slot.model.clone(), opts.track_id.clone());
            let script = car_gfx.as_ref().map(|g| g.events.clone());
            // EVOVIEW_SND_WAV=<file>: into that file, unheard, in a bench run too
            let wav = crate::envc::var_os("EVOVIEW_SND_WAV").map(std::path::PathBuf::from);
            std::thread::Builder::new().name("car sound".into()).spawn(move || {
                SendSnd(crate::perf::time("init: car sound", || crate::carsound::CarSound::new(&pkg, &model, &evs, script.as_deref(), wav.as_deref())).map(|mut s| {
                    // the track's sound zones, the backfire's state machine
                    if let Some(t) = track.as_deref() {
                        s.set_track(&pkg, t);
                    }
                    s.set_backfire(bf);
                    s
                }))
            }).ok()
        }
        _ => None,
    };

    let mut jet_light: Option<[[f32; 4]; 2]> = None;
    // an AC1 car's exhaust flames (ac1/flames.rs); EVOVIEW_FLAME_TEST=1: a
    // backfire a second
    let mut car_flames = opts.track_drive.as_ref().and(car.fx.as_ref()).and_then(|f| f.flames.clone()).map(crate::ac1::flames::Burning::new);
    let mut flame_test = crate::envc::var_os("EVOVIEW_FLAME_TEST").map(|_| 0.0f32);

    let mut dragging = false;
    let mut last_pos: Option<(f64, f64)> = None;

    // Free-look mode. The orbit camera stays the default because it frames a
    // car well on load; F swaps to a fly camera for getting inside and under
    // the model, where orbiting a fixed centre stops being useful.
    let mut fly: Option<Fly> = if opts.start_fly {
        let mut f = Fly::from_orbit(&cam);
        // A circuit is kilometres across. Car-scaled fly speed crawls;
        // this is still slow enough to inspect a barrier up close.
        let span = (hi - lo).length();
        f.speed = (span * 0.08).clamp(25.0, 180.0);
        // ⚠ Start ON the track, not where the orbit camera frames it from.
        // Framing a 10x22 km road network that is only 38 m thick puts the
        // eye ~35 km away, where the whole track is a few pixels against a
        // black background - it reads as "the viewer loaded nothing" even
        // with 13 million triangles resident. Drop in just above the surface
        // at the middle of the bulk geometry and look down slightly.
        let mid = (lo + hi) * 0.5;
        let height = ((hi.y - lo.y) * 0.6).clamp(15.0, 120.0);
        f.pos = glam::Vec3::new(mid.x, hi.y + height, mid.z);
        f.pitch = -0.45;
        // A replay opens on the grid instead: 25 m back and 12 m up, which
        // frames a field of cars without being so high they turn into specks.
        if let Some(p) = opts.focus {
            f.pos = p + glam::Vec3::new(0.0, 12.0, 25.0);
            f.pitch = -0.25;
            f.speed = 40.0;
        }
        Some(f)
    } else {
        None
    };
    // Bench on a track: the load-time view looks down into whatever sits at
    // the middle of the map (often a tree). Look out at the horizon instead,
    // so a turn on the spot sweeps across most of the circuit - the
    // demanding view, and the one a frustum cull helps least.
    if let (Some(_), Some(f)) = (bench.as_ref(), fly.as_mut()) {
        f.pitch = -0.12;
    }
    // EVOVIEW_FLY="x,y,z,tx,ty,tz": start the free camera there, looking at
    // the target (debugging live-only effects: TAA, animation)
    if let (Some(f), Ok(s)) = (fly.as_mut(), crate::envc::var("EVOVIEW_FLY")) {
        let mut v: Vec<f32> = s.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        // EVOVIEW_TREE_CHECK=1: every foliage instance against the collision
        // ground under it - floating, buried, or standing on a road surface
        if crate::envc::var_os("EVOVIEW_TREE_CHECK").is_some() {
            if let Some(e) = car.track_env.as_deref() {
                if let Some(c) = e.collision.as_ref() {
                    let g = crate::trackdrive::Ground::new(c, &e.surface_defs);
                    let fol = |n: &str| ["tree", "fir", "spruce", "pine", "beech", "birch", "oak", "bush", "aspen", "conifer", "poplar", "cf", "bb_"]
                        .iter().any(|k| n.to_lowercase().contains(k));
                    let all = crate::envc::var("EVOVIEW_TREE_CHECK").map_or(false, |v| v == "all");
                    let (mut tn, mut tf, mut tb) = (0, 0, 0);
                    for m in car.meshes.iter().filter(|m| !m.xforms.is_empty() && (all || fol(&m.name)) && !m.name.contains("#lod")) {
                        let (mut n, mut hit, mut fl, mut bu, mut road) = (0, 0, 0, 0, 0);
                        let mut up_neg = 0;
                        let mut worst = (0.0f32, glam::Vec3::ZERO);
                        for x in &m.xforms {
                            let mx = glam::Mat4::from_cols_array(x);
                            let p = mx.w_axis.truncate();
                            n += 1;
                            if mx.y_axis.y < 0.0 { up_neg += 1; }
                            let Some(h) = g.probe(p.x, p.z, p.y + 50.0) else { continue };
                            hit += 1;
                            let d = p.y - h.y;
                            if d > 1.0 { fl += 1; }
                            if d < -1.0 { bu += 1; }
                            if e.surface_defs.get(h.surf as usize).map_or(false, |s| s.grip > 0.9) { road += 1; }
                            if d.abs() > worst.0.abs() { worst = (d, p); }
                            if d > 3.0 && d < 30.0 && fl % 400 == 1 { println!("TREEFLOAT {} {:+.1} at {:.1},{:.1},{:.1} ground {:.1} up {:.2?} x {:.2?}", m.name, d, p.x, p.y, p.z, h.y, mx.y_axis.truncate(), mx.x_axis.truncate()); }
                        }
                        tn += hit;
                        tf += fl;
                        tb += bu;
                        println!("TREECHECK {:<40} n {n:6} probed {hit:6} floating {fl:5} buried {bu:5} on-road {road:5} upside-down {up_neg:5} worst {:+.1} m at ({:.0} {:.0} {:.0})",
                                 m.name, worst.0, worst.1.x, worst.1.y, worst.1.z);
                    }
                    println!("TREECHECK TOTAL probed {tn} floating {tf} buried {tb}");
                }
            }
        }
        // EVOVIEW_FLY_GROUND=1: y and ty are heights above the ground there
        if v.len() == 6 && crate::envc::var_os("EVOVIEW_FLY_GROUND").is_some() {
            if let Some((c, defs)) = car.track_env.as_deref().and_then(|e| e.collision.as_ref().map(|c| (c, &e.surface_defs))) {
                let g = crate::trackdrive::Ground::new(c, defs);
                for (x, y, z) in [(0, 1, 2), (3, 4, 5)] {
                    if let Some(h) = g.probe(v[x], v[z], 1.0e4) {
                        v[y] += h.y;
                    }
                }
                println!("fly ground: eye y {:.2}, target y {:.2}", v[1], v[4]);
            }
        }
        if v.len() == 6 {
            let d = (glam::Vec3::new(v[3], v[4], v[5]) - glam::Vec3::new(v[0], v[1], v[2])).normalize_or_zero();
            f.pos = glam::Vec3::new(v[0], v[1], v[2]);
            f.yaw = d.z.atan2(d.x);
            f.pitch = d.y.clamp(-1.0, 1.0).asin();
        }
        // EVOVIEW_FLY_FOV: vertical field of view in degrees (matching a
        // game frame capture's camera; its near plane too, or the glass of a
        // car's window is cut off in front of a camera inside)
        if let Some(fov) = crate::envc::var("EVOVIEW_FLY_FOV").ok().and_then(|v| v.parse::<f32>().ok()) {
            f.fov_y = fov.to_radians();
            f.near = Some(0.1);
        }
        // EVOVIEW_FLY_UP=x,y,z: that camera's up, when it is rolled
        if let Ok(s) = crate::envc::var("EVOVIEW_FLY_UP") {
            let u: Vec<f32> = s.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            if u.len() == 3 {
                f.up = glam::Vec3::new(u[0], u[1], u[2]).try_normalize().unwrap_or(glam::Vec3::Y);
            }
        }
    }
    // the ground under replay cars' wheels, for their grass / dirt effects:
    // per collision surface (Collision.surfaces, matched to the track's
    // SurfaceDefinitionData by id) its (grass, dirt) and "id/kind" for
    // EVOVIEW_FX_LOG. SurfaceType 3 grass, 1 extra turf, 4 sand; gravel /
    // dirt by name (also when the id has no definition).
    // Driving: the car's own ground (built from the same colliders and
    // surface definitions), not a second Ground::new (~4 s of the load on
    // the Nordschleife). EVOVIEW_FX_GROUND_SHARE=0: its own build, as before.
    let share_ground = crate::envc::var("EVOVIEW_FX_GROUND_SHARE").map_or(true, |v| v != "0");
    let drive_ground = opts.track_drive.as_ref().filter(|_| share_ground).map(|td| td.ground.clone());
    let fx_ground: Option<(std::sync::Arc<crate::trackdrive::Ground>, Vec<((f32, f32), String)>)> = car.track_env.as_deref()
        .and_then(|e| e.collision.as_ref().map(|c| {
            let kinds = c.surfaces.iter().map(|s| {
                // ⚠ untagged is NOT grass here: the Karussell's concrete
                // banking is untagged, and kicked up grass on every lap
                if s.is_empty() {
                    return ((0.0, 0.0), "untagged".to_string());
                }
                let d = e.surface_defs.iter().find(|d| d.id.eq_ignore_ascii_case(s));
                let kind = d.map_or(u32::MAX, |d| d.kind);
                let id = s.to_lowercase();
                let gd = if kind == 4 || id.contains("gravel") || id.contains("dirt") || id.contains("sand") {
                    (0.0, 1.0)
                } else if kind == 3 || id.contains("grass") {
                    (1.0, 0.0)
                } else if kind == 1 {
                    (0.6, 0.2)
                } else {
                    (0.0, 0.0)
                };
                (gd, format!("{s}/{}", if kind == u32::MAX { "?".to_string() } else { kind.to_string() }))
            }).collect();
            (drive_ground.unwrap_or_else(|| std::sync::Arc::new(crate::trackdrive::Ground::new(c, &e.surface_defs))), kinds)
        }));
    let surface_named = move |x: f32, z: f32, top: f32| -> ((f32, f32), String) {
        let Some((g, kinds)) = fx_ground.as_ref() else { return ((0.0, 0.0), "-".into()) };
        let Some(h) = g.probe(x, z, top) else { return ((0.0, 0.0), "none".into()) };
        kinds.get(h.surf as usize).cloned().unwrap_or(((0.0, 0.0), "?".into()))
    };
    // every target for the screen's size at the render scale (a resize, the
    // menu's render scale)
    macro_rules! fit_targets {
        () => {{
            (rw, rh) = crate::taa::scaled(config.width, config.height, render_scale);
            targets = make_targets(&device, rw, rh, config.format, samples);
            if let Some(p) = post.as_mut() {
                p.resize(&device, config.width, config.height);
            }
            if let Some(s) = ssr.as_mut() {
                s.resize(&device, rw, rh);
            }
            if let Some(t) = taa.as_mut() {
                t.resize(&device, config.width, config.height, rw, rh);
            }
            if let Some(m) = motion.as_mut() {
                m.resize(&device, rw, rh);
            }
            if let Some(d) = dlss.as_mut() {
                d.resize(&device, config.width, config.height);
            }
            if let Some(f) = fsr.as_mut() {
                f.resize(&device, config.width, config.height);
            }
        }};
    }
    let bench_yaw0 = (cam.yaw, fly.as_ref().map_or(0.0, |f| f.yaw));
    let mut held: HashSet<KeyCode> = HashSet::new();
    let mut looking = false;
    let mut last_frame = std::time::Instant::now();
    // Frame cap: EVOVIEW_MAX_FPS, default 60, 0 = uncapped. The viewer shares
    // the GPU with whatever else the user is doing; nothing it shows needs
    // more than the monitor refresh. Applies to --bench too: benchmarks set
    // EVOVIEW_MAX_FPS=0 explicitly (tools/bench.py does).
    // Driving paces to a whole number of refreshes (164 Hz -> every 3rd =
    // 54.7 fps) and steps the sim by exactly that: every frame on screen for
    // the same time, every move the same size. Uneven 2/3-refresh frames
    // and wall-clock dt read as a double image at speed.
    // EVOVIEW_DRIVE_FPS = the most it may run at (default 60).
    // It adapts: a frame that keeps missing its slot moves to the next
    // whole number of refreshes, one with room to spare moves back.
    // EVOVIEW_DRIVE_FPS = the most it may run at (default the display's).
    // Every mode paces this way (fly, replays and the studio too): a sleep to
    // a flat 60 fps on a 164 Hz screen showed frames for 2 or 3 refreshes in
    // turn, the judder the driving path was built to remove.
    // It starts at the fewest refreshes that keep it at or under ~90 fps
    // (164 Hz: every 2nd = 82 fps; 60 Hz: every one).
    let screen_hz = window.current_monitor().and_then(|m| m.refresh_rate_millihertz()).map_or(0.0, |m| m as f32 / 1000.0);
    pause.gfx.hz = screen_hz;
    // (a cap from the menu, now or saved: EVOVIEW_FPS_CAP)
    let mut cap = match crate::envc::var("EVOVIEW_FPS_CAP").ok().map(|v| v.trim().parse::<f32>()) {
        Some(Ok(f)) if f > 0.0 => crate::gfxset::Cap::Fps(f),
        Some(Ok(_)) => crate::gfxset::Cap::Off,
        _ => crate::gfxset::Cap::Auto,
    };
    let mut cap_given = ["EVOVIEW_MAX_FPS", "EVOVIEW_DRIVE_FPS", "EVOVIEW_NOVSYNC"].iter().any(|k| crate::envc::var_os(k).is_some());
    if cap_given {
        cap = crate::gfxset::Cap::Auto;
    }
    let mut drive_pace: Option<Pace> = Pace::new(screen_hz, cap)
        .filter(|_| crate::envc::var("EVOVIEW_MAX_FPS").is_err() && crate::envc::var("EVOVIEW_NOVSYNC").is_err());
    if let Some(p) = &drive_pace {
        println!("pacing: {:.0} Hz display, starting at every {:.0} refreshes = {:.1} fps (adapts)", p.hz, p.k, p.hz / p.k);
    }
    let mut frame_budget = match crate::envc::var("EVOVIEW_MAX_FPS").ok().and_then(|v| v.parse::<f32>().ok()) {
        Some(f) if f <= 0.0 => None,
        Some(f) => Some(std::time::Duration::from_secs_f32(1.0 / f)),
        // Driving: vsync paces it. A 60 cap on a 164 Hz screen shows frames
        // for 2 or 3 refreshes in turn, and at speed that judder reads as a
        // double image of everything (the "ghosting")
        None if drive_pace.is_some() || cap == crate::gfxset::Cap::Off => None,
        None => Some(std::time::Duration::from_secs_f32(1.0 / 60.0)),
    };
    let mut next_frame = std::time::Instant::now();
    // frames counted for the rear-view screen's outside-the-car cadence
    let mut mirror_tick: u32 = 0;
    // the centre mirror's turns seen from outside (one in 4 is drawn)
    let mut centre_tick: u32 = 0;
    let mut fps_frames: u32 = 0;
    let mut fps_clock = std::time::Instant::now();
    let mut fps_now: f32 = 0.0;
    // Replay playhead, in seconds of captured motion.
    let mut play_t = opts.playback.as_ref().map_or(0.0f32, |pb| pb.start.max(0.0));
    // last frame's playhead, and a replay jump seen this frame (a cut)
    let mut play_last: Option<f32> = None;
    let mut play_cut = false;
    let mut playing = true;
    let mut play_speed = 1.0f32;
    let mut play_rev = false;
    let mut scrub_hold = 0.0f32;
    let mut follow = if (opts.track_drive.is_some() && crate::envc::var_os("EVOVIEW_FLY").is_none())
        || (opts.playback.is_some() && opts.tv.is_some()) {
        crate::camera::Follow::Chase
    } else {
        crate::camera::Follow::Free
    };
    // The driven car's own cameras (actor drivable_cameras, then cameras),
    // the track's TV cameras, the viewer's chase, free: C cycles them.
    let mut car_cams: Vec<crate::fxdata::CarCam> = car.fx.as_ref().map_or(Vec::new(), |f| f.actor.cameras.clone());
    car_cams.sort_by_key(|c| !c.drivable);
    if let (Some(id), true) = (opts.car_id.as_deref(), opts.track_drive.is_some()) {
        crate::headcam::apply_user(&mut car_cams, id);
    }
    // the game's in-car camera motion (headcam.rs)
    let mut headcam = opts.track_drive.as_ref().map(|td| {
        let mut h = crate::headcam::HeadCam::new(opts.pkg.as_deref());
        if td.rig.is_some() {
            h.sprung_body();
        }
        h
    });
    let mut cam_list = crate::envc::var_os("EVOVIEW_CAM_LIST").map(|_| 0u32);
    let mut vlog = opts.track_drive.as_ref().and_then(|_| crate::headcam::ViewLog::from_env());
    let mut tv = opts.tv.take();
    // A replay's camera: the track's TV cameras (where it has them: replays
    // open on them), else `follow`; on Onboard, which of the watched car's
    // own cameras (Slot::cams, the cockpit first).
    // EVOVIEW_REPLAY_CAM=tv|chase|onboard|side|orbit|free: the first one
    // the auto director (director.rs) where there is lap timing to go by
    let has_auto = opts.playback.as_ref().map_or(false, |pb| pb.timing.is_some());
    let mut director = crate::director::Director::new();
    let mut rep_cam = RepCam { auto: has_auto, tv: opts.playback.is_some() && tv.is_some(), car: 0 };
    if let (Some(_), Ok(w)) = (opts.playback.as_ref(), crate::envc::var("EVOVIEW_REPLAY_CAM")) {
        use crate::camera::Follow::*;
        rep_cam.auto = w == "auto" && has_auto;
        rep_cam.tv = w == "tv" && tv.is_some();
        follow = match w.as_str() { "chase" | "tv" | "auto" => Chase, "onboard" => Onboard, "side" => Side, "orbit" => Orbit, _ => Free };
    }
    // the point the TV camera and its depth of field follow
    let mut tv_target: Option<glam::Vec3> = None;
    let mut cam_sel: usize = car_cams.iter().position(|c| c.name.eq_ignore_ascii_case("NearChase"))
        .unwrap_or(car_cams.len() + 1);
    if opts.track_drive.is_none() {
        cam_sel = car_cams.len() + 1;
    }
    // EVOVIEW_CAM=<car camera name>|tv|chase|free: the starting camera
    if let (Ok(want), true) = (crate::envc::var("EVOVIEW_CAM"), opts.track_drive.is_some()) {
        let w = want.to_lowercase();
        cam_sel = match w.as_str() {
            "tv" => car_cams.len(),
            "chase" => car_cams.len() + 1,
            "free" => car_cams.len() + 2,
            _ => car_cams.iter().position(|c| c.name.to_lowercase() == w).unwrap_or(cam_sel),
        };
    }
    let n_car_cams = car_cams.len();
    let mut cam_applied: Option<usize> = None;
    let cam_names: Vec<String> = car_cams.iter().map(|c| c.name.clone()).collect();
    let cam_name = move |i: usize| -> String {
        if i < n_car_cams { cam_names[i].clone() }
        else if i == n_car_cams { "TV cameras".into() }
        else if i == n_car_cams + 1 { "viewer chase".into() }
        else { "free".into() }
    };
    if opts.track_drive.is_some() && !car_cams.is_empty() {
        println!("  C cameras: {} car view(s) ({}), TV, viewer chase, free  ·  Shift+C back",
                 car_cams.len(), car_cams.iter().map(|c| format!("{}{}:{}", if c.drivable { "" } else { "onboard " }, c.name, c.mode))
                     .collect::<Vec<_>>().join(", "));
    }
    // EVOVIEW_FOLLOW=chase|onboard|side|orbit: the starting follow camera
    if let Ok(v) = crate::envc::var("EVOVIEW_FOLLOW") {
        use crate::camera::Follow::*;
        for f in [Free, Chase, Onboard, Side, Orbit] {
            if f.name() == v {
                follow = f;
            }
        }
    }
    let mut watched = 0usize;          // index into `drivers`
    let mut title_at = 0.0f32;         // seconds since the title last changed
    // Every real driver in one flat list, so [ and ] step between cars without
    // landing on an empty session slot.
    let drivers: Vec<(usize, String)> = opts
        .playback
        .as_ref()
        .map(|pb| {
            let mut v: Vec<(usize, String)> = pb
                .slots
                .iter()
                .flat_map(|s| s.cars.iter().map(|&c| (c, s.model.clone())))
                .collect();
            v.sort_by_key(|d| d.0);
            v
        })
        .unwrap_or_default();
    // the replay overlay (replayhud.rs) and its copy of the driving cluster
    crate::perf::vram_note("hud");
    let mut rui = opts.playback.as_ref().map(|pb| crate::replayhud::ReplayUi::new(&pb.replay, &drivers, pb.timing.clone()));
    let mut rcluster = crate::cluster::Cluster::fixed();
    // Slots address meshes by SOURCE index; build_scene drops some meshes, so
    // translate once here rather than searching every frame.
    #[allow(clippy::type_complexity)]
    let mut slot_gpu: Vec<(Vec<usize>, [Vec<usize>; 4])> = Vec::new();
    let mut slot_parts: Vec<(usize, usize, Vec<usize>)> = Vec::new();
    // each slot's contact-shadow quads and the height they are modelled at
    let mut slot_contact: Vec<Vec<(usize, f32)>> = Vec::new();
    // where each opponent's wing clips are (carrig Rig::step_wings)
    let mut ai_wings: Vec<Vec<f32>> = Vec::new();
    // (AI car cabins are drawn only near the camera: EVOVIEW_AI_DETAIL_M)
    // the moving cars' instances, culled to what the camera can see (carcull.rs)
    let mut carcull = crate::carcull::CarCull::default();
    let car_detail_m = crate::envc::var("EVOVIEW_AI_DETAIL_M").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(30.0);
    if let Some(td) = opts.track_drive.as_ref() {
        let mut src_to_gpu = vec![usize::MAX; car.meshes.len()];
        for (gi, m) in meshes.iter().enumerate() {
            if m.src != usize::MAX {
                src_to_gpu[m.src] = gi;
            }
        }
        let map = |v: &Vec<usize>| -> Vec<usize> {
            v.iter().filter_map(|&si| src_to_gpu.get(si).copied()).filter(|&gi| gi != usize::MAX).collect()
        };
        let s = &td.slot;
        // (their moving parts: an index into ai_slots, a bone, its meshes)
        for (i, s) in opts.ai_slots.iter().enumerate() {
            slot_parts.extend(s.parts.iter().enumerate().map(|(k, p)| (i, k, map(&p.1))));
        }
        slot_gpu = vec![(map(&s.meshes), [map(&s.wheels[0]), map(&s.wheels[1]), map(&s.wheels[2]), map(&s.wheels[3])])];
        let map_contact = |s: &crate::replayscene::Slot| -> Vec<(usize, f32)> {
            s.contact.iter().filter_map(|&(si, y)| src_to_gpu.get(si).filter(|&&g| g != usize::MAX).map(|&g| (g, y))).collect()
        };
        slot_contact = vec![map_contact(s)];
        // the opponents' slots after it (race.rs: an AI's `slot` indexes here)
        for s in &opts.ai_slots {
            slot_contact.push(map_contact(s));
            slot_gpu.push((map(&s.meshes), [map(&s.wheels[0]), map(&s.wheels[1]), map(&s.wheels[2]), map(&s.wheels[3])]));
            for &(b, d, l) in &s.lods {
                if let (Some(&gb), Some(&gl)) = (src_to_gpu.get(b), src_to_gpu.get(l)) {
                    if gb != usize::MAX && gl != usize::MAX {
                        carcull.add_lod(&mut meshes, gb, d, gl);
                    }
                }
            }
            // the cockpit, the driver and the small parts: only drawn on an
            // AI car near the camera (an M4 GT3's interior alone is more
            // triangles than its body)
            for &gi in &slot_gpu.last().unwrap().0 {
                let n = car.meshes.get(meshes[gi].src).map_or("", |m| m.name.as_str()).to_lowercase();
                if ["interior", "steer", "_net", "cable", "belt"].iter().any(|k| n.contains(k)) || n.starts_with("driver:") || n.starts_with("part_") {
                    carcull.set_detail(gi, crate::carcull::Detail::Near);
                }
            }
        }
        println!("drive: {} on the track", s.model);
        println!("  arrows drive (Up throttle, Down brake / reverse, Left / Right steer), Ctrl handbrake");
        println!("  Enter: drop the car where the camera is  ·  C camera (chase/onboard/side/orbit/free)");
    }
    // rain on the glass: the wipers the rig animates (rain.rs)
    let mut rain_fx = skeleton.as_ref().and_then(|s| s.rig.as_deref().map(|r| crate::rain::Rain::new(&car, &r.wiper_bones(), &s.bind, &s.bones.iter().map(|b| b.parent).collect::<Vec<_>>(), &s.bones.iter().map(|b| b.name.clone()).collect::<Vec<_>>())));
    // The driven car's mirrors (mirrors.rs): each a camera at its glass,
    // aimed by reflecting the driver's eye (the cockpit camera) off it.
    let mut taa_hist_off = crate::envc::var_os("EVOVIEW_TAA_HIST_OFF").is_some();
    // last frame's eye and view direction (camera-cut detection)
    let mut cut_prev: Option<(Vec3, Vec3)> = None;
    let mut mirrors = match (opts.track_drive.as_ref(), car.fx.as_ref(), slot_gpu.first()) {
        (Some(_), Some(fx), Some((body, _))) if !fx.actor.mirrors.is_empty()
                && crate::envc::var("EVOVIEW_MIRRORS").map_or(true, |v| v != "0") => {
            let eye = car_cams.iter().find(|c| c.mode == 1).or_else(|| car_cams.iter().find(|c| c.mode == 4))
                .map_or(Vec3::new(0.35, 1.1, 0.0), |c| Vec3::from(c.pos));
            crate::mirrors::Mirrors::new(&device, &car, &meshes, body, &fx.actor.mirrors, eye, &bone_buf, scene_format, samples)
        }
        _ => None,
    };
    if let Some(pb) = opts.playback.as_ref() {
        let mut src_to_gpu = vec![usize::MAX; car.meshes.len()];
        for (gi, m) in meshes.iter().enumerate() {
            if m.src != usize::MAX {
                src_to_gpu[m.src] = gi;
            }
        }
        let map = |v: &Vec<usize>| -> Vec<usize> {
            v.iter()
                .filter_map(|&si| src_to_gpu.get(si).copied())
                .filter(|&gi| gi != usize::MAX)
                .collect()
        };
        slot_gpu = pb
            .slots
            .iter()
            .map(|s| {
                let w: [Vec<usize>; 4] =
                    [map(&s.wheels[0]), map(&s.wheels[1]), map(&s.wheels[2]), map(&s.wheels[3])];
                (map(&s.meshes), w)
            })
            .collect();
        for s in &pb.slots {
            for &(b, d, l) in &s.lods {
                if let (Some(&gb), Some(&gl)) = (src_to_gpu.get(b), src_to_gpu.get(l)) {
                    if gb != usize::MAX && gl != usize::MAX {
                        carcull.add_lod(&mut meshes, gb, d, gl);
                    }
                }
            }
        }
        // the cabin, the driver and the small parts of a car too far to show
        // them (seen at a 60-degree view; a zoomed TV camera keeps them)
        for (b, _) in &slot_gpu {
            for &gi in b {
                let n = car.meshes.get(meshes[gi].src).map_or("", |m| m.name.as_str()).to_lowercase();
                if ["interior", "steer", "_net", "cable", "belt"].iter().any(|k| n.contains(k)) || n.starts_with("driver:") || n.starts_with("part_") {
                    carcull.set_detail(gi, crate::carcull::Detail::Seen);
                }
            }
        }
        println!(
            "replay: {:.0}s, {} car(s) on {}",
            pb.replay.captured(),
            pb.slots.iter().map(|s| s.cars.len()).sum::<usize>(),
            pb.replay.track.as_deref().unwrap_or("?"));
        // Not Space - that is fly-camera up, and a replay is flown around.
        println!("  P play/pause  ·  , . scrub  ·  - = speed  ·  R restart");
        println!("  C camera (free/chase/onboard/side/orbit)  ·  [ ] change car");
    }
    // Static scenery is culled per instance (tracks and replays; a lone car
    // is a handful of skinned draws and has nothing to gain).
    // EVOVIEW_NO_CULL=1 turns it off to compare.
    // free-roam traffic (traffic.rs, load.rs traffic_meshes): the meshes
    // `traffic:<vehicle>:<part>`, drawn only from the rows written each frame
    let mut traffic = if opts.track_drive.is_some() { crate::traffic::take() } else { None };
    // each traffic car's body and wheel matrices last frame, by car id: the
    // motion vectors' previous rows (a mesh's rows are packed per frame, so
    // row k need not be the same car twice)
    let mut traffic_prev: std::collections::HashMap<u32, [glam::Mat4; 5]> = std::collections::HashMap::new();
    // the traffic's hour / weekday last logged (once per change)
    let mut traffic_hour_logged: Option<(u32, u32)> = None;
    // seconds of traffic run (its contact log)
    let mut traffic_t = 0.0f32;
    let mut traffic_rammed = false;
    // online: our car against the other players' (mpcollide.rs)
    let mut mp_collide = crate::mpcollide::Collider::new();
    let mut net_race = crate::netrace::NetRace::default();
    let (mut traffic_ram_log, mut traffic_ram_dt) = (0u32, 0.0f32);
    let traffic_gi: Vec<(usize, usize, usize)> = meshes.iter().enumerate().filter_map(|(gi, m)| {
        let n = car.meshes.get(m.src)?.name.strip_prefix("traffic:")?;
        let (a, b) = n.split_once(':')?;
        Some((a.parse().ok()?, b.parse().ok()?, gi))
    }).collect();
    for &(_, _, gi) in &traffic_gi {
        meshes[gi].instance_count = 0;
    }
    // by mesh index: a traffic mesh (it moves, so it casts only into the
    // shadow maps redrawn every frame, never into the cached scenery)
    // the track editor (src/edit) sits on the drive from here on
    if let Some(ed) = opts.edit.as_mut() {
        if ed.c.s.base_track().is_some() {
            ed.scenery = std::sync::Arc::new(crate::edit::scenery::Scenery::measure(&car));
        }
        ed.start(&device, &queue, config.format, car.track_env.as_deref(), opts.track_drive.as_mut());
        ed.look_from(crate::edit::look::Gfx {
            device: device.clone(), queue: queue.clone(), format: scene_format, samples, shadow: shadow_view.clone(), hero: hero_shadow.clone(), lamps: lamp_maps.view.clone(), samp: shadow_samp.clone(),
            lut: Arc::new(materials.lut_tex.create_view(&Default::default())), clouds: clouds.clone(), cube: probe.as_ref().map(|p| p.cube.clone()), pkg: opts.pkg.clone(),
        });
    }
    let mut is_traffic = vec![false; meshes.len()];
    for &(_, _, gi) in &traffic_gi {
        is_traffic[gi] = true;
    }
    if traffic.is_none() && !traffic_gi.is_empty() {
        println!("traffic: meshes loaded but no traffic to drive them");
    }
    let mut culler = (opts.start_fly && crate::envc::var("EVOVIEW_NO_CULL").is_err()).then(|| {
        let skip: Vec<usize> = slot_gpu
            .iter()
            .flat_map(|(b, w)| b.iter().chain(w.iter().flatten()).copied())
            .chain(traffic_gi.iter().map(|t| t.2))
            // the cars' coarse LODs move with them too (carcull.rs)
            .chain(carcull.lod_meshes())
            .collect();
        crate::perf::time("cull setup", || crate::cull::Culler::build(&car, &meshes, &skip))
    });
    // the free roam map's woods and grass (planting.rs)
    let mut planting = culler.as_mut().and_then(|c| {
        let (p, plan) = sowing.take()?;
        c.make_room(&device, &mut meshes, 12_288, &plan);
        Some(p)
    });
    // A lone car (no culler) sorts its opaque draws front to back.
    // EVOVIEW_NO_SORT=1 keeps load order, to compare.
    let mut draw_order = (!opts.start_fly && opts.playback.is_none()
        && crate::envc::var_os("EVOVIEW_NO_SORT").is_none())
        .then(|| crate::cull::DrawOrder::build(&car, &meshes));
    // Everything on the GPU is built; the CPU copy of the scene (its blob is
    // every mesh and texture byte, ~2 GB on a big track) would otherwise sit
    crate::perf::vram_note("setup");
    // in memory for the whole session, because event_loop.run never returns.
    // The seated driver (driver.rs): B hides it by collapsing its instance
    // matrix to zero, which every pass already handles with no branch.
    // `prefix`: the whole driver, or only his head (HEAD_PREFIX), which the
    // in-car cameras sit in and hide
    let find_driver = |car: &Car, meshes: &[GpuMesh], prefix: &str| -> Vec<usize> {
        meshes
            .iter()
            .enumerate()
            .filter(|(_, m)| car.meshes.get(m.src)
                .map_or(false, |c| c.name.starts_with(prefix)))
            .map(|(gi, _)| gi)
            .collect()
    };
    let mut driver_meshes: Vec<usize> = find_driver(&car, &meshes, crate::driver::PREFIX);
    let mut head_meshes: Vec<usize> = find_driver(&car, &meshes, crate::driver::HEAD_PREFIX);
    // the car's dash camera is on: it shows no driver and no steering wheel (all
    // seven of the game's pictures through one, race and road cars)
    let mut dash_cam = false;
    let mut driver_on = true;
    if !driver_meshes.is_empty() {
        println!("B toggles the driver");
    }
    let dbg_tyres: Vec<(String, Vec<f32>, Vec<f32>, Vec<f32>)> = if crate::envc::var_os("EVOVIEW_RENDER_WHEEL_LOG").is_some() {
        car.meshes.iter().filter(|m| m.name.starts_with("tyre_")).map(|m| (m.name.clone(), car.floats(m.positions), car.floats(m.bone_idx), car.floats(m.bone_wgt))).collect()
    } else { Vec::new() };
    crate::material::slot_report(&car, &materials.textures);
    drop(car);
    crate::asset::forget_later();
    materials.textures.drop_waiting();
    crate::material::FIRST_LOAD.store(false, std::sync::atomic::Ordering::Relaxed);
    // light matrix the shadow map was last drawn with
    let mut shadow_drawn: Option<glam::Mat4> = None;
    let mut far_map = crate::farmap::FarMap::default();
    let far_slices = crate::envc::var("EVOVIEW_FAR_SLICE").map_or(true, |v| v != "0");
    // the next far map while it is being drawn (made on first need)
    let mut far_back: Option<(wgpu::Texture, wgpu::TextureView)> = None;
    let mut mid_drawn: Option<glam::Mat4> = None;
    // Set this to force one shadow redraw (e.g. a posed car casting into the
    // map). Cleared once the pass has run.
    let mut shadow_invalid = true;
    // Livery switching: V next, Shift+V previous, or `livery <stem|n|next|prev>`
    // on stdin (ACECM drives a running viewer that way).
    let mut livery = opts.livery.take();
    let livery_rx = livery.as_ref().map(|_| crate::livery::stdin_commands());
    let mut livery_want: Option<usize> = None;
    let livery_base_title = opts.title.clone();
    if let Some(sw) = livery.as_mut() {
        sw.mark_resident(&materials.textures.resident_srcs());
        opts.title = format!("{livery_base_title} · {}", sw.label());
        window.set_title(&opts.title);
        if sw.list.len() > 1 {
            println!("V / Shift+V: next / previous livery ({})", sw.list.len());
        }
    }
    // Tracks start lit. L flips to flat albedo so you can compare.
    let mut lit = opts.start_fly;
    let mut clock_run = false;
    if opts.start_fly {
        println!("L toggles lighting (sun + shade / flat albedo)");
        window.set_title(&format!("{} · lighting on", opts.title));
    }

    event_loop
        .run(move |event, elwt| {
            elwt.set_control_flow(winit::event_loop::ControlFlow::Poll);
            match event {
                // while a map is edited the mouse and the keys are the editor's
                Event::WindowEvent { ref event, .. } if opts.edit.as_mut().map_or(false, |ed| ed.event(event)) => {}
                Event::WindowEvent { event, .. } => match event {
                    WindowEvent::CloseRequested => elwt.exit(),
                    // ⚠ focus lost / window hidden: no force left latched on
                    // the wheel's motor (frames may stop coming to update it);
                    // the next frame's step sends the real force again
                    WindowEvent::Focused(false) | WindowEvent::Occluded(true) => {
                        if let Some(w) = wheel.as_mut() {
                            w.zero_force();
                        }
                        if let Some(p) = pad.as_mut() {
                            p.stop();
                        }
                    }
                    // a bench / capture run takes no input: the window pops up
                    // under whatever the user is typing, and their keys flew
                    // the camera somewhere else
                    WindowEvent::KeyboardInput { .. } | WindowEvent::MouseInput { .. }
                    | WindowEvent::CursorMoved { .. } | WindowEvent::MouseWheel { .. } if bench.is_some() => {}
                    WindowEvent::KeyboardInput { event, .. } => {
                        let pressed = event.state == ElementState::Pressed;
                        // online chat: while the line is open every key types
                        // into it (Enter sends, Esc cancels)
                        if let (Some(line), Some(m)) = (chat_input.as_mut(), opts.mp.as_ref()) {
                            if pressed {
                                match event.physical_key {
                                    PhysicalKey::Code(KeyCode::Enter | KeyCode::NumpadEnter) => {
                                        m.say(line);
                                        chat_input = None;
                                    }
                                    PhysicalKey::Code(KeyCode::Escape) => chat_input = None,
                                    PhysicalKey::Code(KeyCode::Backspace) => {
                                        line.pop();
                                    }
                                    _ => {
                                        if let Some(t) = event.text.as_ref() {
                                            line.extend(t.chars().filter(|c| !c.is_control()));
                                        }
                                    }
                                }
                            }
                            if let PhysicalKey::Code(code) = event.physical_key {
                                held.remove(&code);
                            }
                            return;
                        }
                        let shift = held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight);
                        if pressed && opts.mp.is_some() && matches!(event.physical_key,
                            PhysicalKey::Code(KeyCode::NumpadDivide)) || (pressed && opts.mp.is_some() && shift
                            && matches!(event.physical_key, PhysicalKey::Code(KeyCode::Enter))) {
                            chat_input = Some(String::new());
                            return;
                        }
                        if let PhysicalKey::Code(code) = event.physical_key {
                            if pressed {
                                if let Some(r) = rui.as_mut() {
                                    r.wake();
                                }
                                held.insert(code);
                            } else {
                                held.remove(&code);
                            }
                            // the pause menu (pause.rs): Escape opens / closes it; while
                            // it is up every key is its
                            if opts.track_drive.is_some() && bench.is_none() {
                                if pressed && code == KeyCode::Escape && !event.repeat && !pause.open {
                                    pause.toggle();
                                    return;
                                }
                                if pause.open {
                                    if pressed {
                                        use crate::pause::Nav;
                                        let big = held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight);
                                        let n = match code {
                                            KeyCode::ArrowUp | KeyCode::KeyW => Some(Nav::Up),
                                            KeyCode::ArrowDown | KeyCode::KeyS => Some(Nav::Down),
                                            KeyCode::ArrowLeft | KeyCode::KeyA => Some(Nav::Left(big)),
                                            KeyCode::ArrowRight | KeyCode::KeyD => Some(Nav::Right(big)),
                                            KeyCode::Enter | KeyCode::NumpadEnter | KeyCode::Space => Some(Nav::Ok),
                                            KeyCode::Escape | KeyCode::Backspace => Some(Nav::Back),
                                            KeyCode::KeyQ | KeyCode::PageUp | KeyCode::BracketLeft => Some(Nav::PrevTab),
                                            KeyCode::KeyE | KeyCode::PageDown | KeyCode::BracketRight | KeyCode::Tab => Some(Nav::NextTab),
                                            _ => None,
                                        };
                                        if let Some(cmd) = n.and_then(|n| pause.nav(n)) {
                                            if pause_cmd(cmd, &mut pause, &mut opts) {
                                                elwt.exit();
                                            }
                                        }
                                    }
                                    return;
                                }
                            }
                            // the pit keys (pits.rs): P limiter, Tab menu, Home back to the pits;
                            // with the menu up the arrows, Enter and Backspace are its
                            // (Shift = big steps; held arrows repeat)
                            let mut pit_used = false;
                            if let (true, Some(pt), Some(td)) = (pressed, opts.pits.as_mut(), opts.track_drive.as_mut()) {
                                use crate::pits::Key;
                                let big = held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight);
                                let k = match code {
                                    KeyCode::KeyP => Some(Key::Limiter),
                                    KeyCode::Tab => Some(Key::Menu),
                                    KeyCode::Home => Some(Key::Garage),
                                    KeyCode::ArrowUp if pt.menu => Some(Key::Up),
                                    KeyCode::ArrowDown if pt.menu => Some(Key::Down),
                                    KeyCode::ArrowLeft if pt.menu => Some(Key::Left(big)),
                                    KeyCode::ArrowRight if pt.menu => Some(Key::Right(big)),
                                    KeyCode::Enter | KeyCode::NumpadEnter if pt.menu => Some(Key::Ok),
                                    _ => None,
                                };
                                if let Some(k) = k {
                                    pit_used = true;
                                    if !event.repeat || matches!(k, Key::Left(_) | Key::Right(_) | Key::Up | Key::Down) {
                                        pt.key(k, td);
                                    }
                                }
                            }
                            // ` the driving cluster on / off, Shift+` back to its place
                            if pressed && !event.repeat && code == KeyCode::Backquote && opts.track_drive.is_some() {
                                if held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight) {
                                    cluster.reset();
                                } else {
                                    cluster.toggle();
                                }
                                pit_used = true;
                            }
                            // Backspace: the leaderboard (laps.rs)
                            if pressed && !event.repeat && code == KeyCode::Backspace && opts.track_drive.is_some() {
                                if let Some(l) = opts.laps.as_mut() {
                                    l.toggle_board();
                                }
                                pit_used = true;
                            }
                            // AC1's keyboard while driving (the original Assetto Corsa's
                            // defaults: cfg\controllers\presets\Default.ini and its
                            // fixed keys). Only in a track drive and not while flying;
                            // the viewer's and replays' keys are as before.
                            //   F1 / C  the car's driving cameras (Shift back)   F3 TV
                            //   F5 orbit (pivot)   F6 the car's onboard cameras   F7 free
                            //   F9 leaderboard   L lights   H horn   Space handbrake
                            //   Ctrl+A ABS   Ctrl+T TC   Ctrl+H HUD   Ctrl+O back to the pits
                            //   Ctrl + / - field of view   Ctrl+Num 1 / 2 / 3 cars
                            //   Ctrl+F2..F12 the effects (F-keys outside a drive)
                            let ctrl = held.contains(&KeyCode::ControlLeft) || held.contains(&KeyCode::ControlRight);
                            let code = match (ctrl && opts.track_drive.is_some(), code) {
                                (true, KeyCode::Numpad1) => KeyCode::Numpad4,
                                (true, KeyCode::Numpad2) => KeyCode::Numpad5,
                                (true, KeyCode::Numpad3) => KeyCode::Numpad6,
                                (_, c) => c,
                            };
                            if pressed && !event.repeat && !pit_used && opts.track_drive.is_some() {
                                // in the free camera WASD / Q / E / Ctrl fly it: only the
                                // camera keys are AC1's there
                                let free = follow == crate::camera::Follow::Free;
                                let shift = held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight);
                                let nc = car_cams.len();
                                let set_cam = |cam_sel: &mut usize, sel: usize, follow: &mut crate::camera::Follow, title_at: &mut f32| {
                                    *cam_sel = sel;
                                    *follow = if sel == nc + 2 { crate::camera::Follow::Free } else { crate::camera::Follow::Chase };
                                    println!("camera: {}", cam_name(sel));
                                    *title_at = 1e9;
                                };
                                let mut used = true;
                                match (ctrl, code) {
                                    (false, KeyCode::F1 | KeyCode::KeyC) | (false, KeyCode::F6) => {
                                        // F1 / C: the cameras you drive from; F6 the car's onboard ones
                                        let want_drivable = code != KeyCode::F6;
                                        let list: Vec<usize> = (0..nc).filter(|&i| car_cams[i].drivable == want_drivable).collect();
                                        if list.is_empty() {
                                            println!("camera: this car has no {} cameras", if want_drivable { "driving" } else { "onboard" });
                                        } else {
                                            let at = list.iter().position(|&i| i == cam_sel);
                                            let k = match at {
                                                Some(a) if shift => (a + list.len() - 1) % list.len(),
                                                Some(a) => (a + 1) % list.len(),
                                                None => 0,
                                            };
                                            set_cam(&mut cam_sel, list[k], &mut follow, &mut title_at);
                                        }
                                    }
                                    (false, KeyCode::F2 | KeyCode::F3) => set_cam(&mut cam_sel, nc, &mut follow, &mut title_at),
                                    (false, KeyCode::F5) => set_cam(&mut cam_sel, nc + 1, &mut follow, &mut title_at),
                                    (false, KeyCode::F7) => {
                                        if fly.is_none() {
                                            let mut f = Fly::from_orbit(&cam);
                                            f.speed = (hi - lo).length() * 0.45;
                                            fly = Some(f);
                                        }
                                        looking = false;
                                        set_cam(&mut cam_sel, nc + 2, &mut follow, &mut title_at);
                                        println!("camera: free - WASD, Q / E, right mouse to look; F1 back to the car");
                                    }
                                    _ if free => used = false,
                                    (false, KeyCode::F9) => {
                                        if let Some(l) = opts.laps.as_mut() {
                                            l.toggle_board();
                                        }
                                    }
                                    (false, KeyCode::KeyL) => {
                                        let n = crate::lights::STATE_NAMES.len() as u32;
                                        fxst.next_lights(n);
                                        materials.light_state = fxst.lights;
                                        let name = crate::lights::STATE_NAMES[fxst.lights as usize];
                                        println!("car lights: {name}");
                                        window.set_title(&format!("{} · lights {name}", opts.title));
                                    }
                                    (true, KeyCode::KeyA) => {
                                        if let Some((rc, _)) = opts.track_drive.as_mut().and_then(|td| td.rig.as_mut()) {
                                            rc.abs_on = !rc.abs_on;
                                            println!("drive: ABS {}{}", if rc.abs_on { "on" } else { "off" },
                                                if rc.abs.is_none() { " (this car has none)" } else { "" });
                                        }
                                    }
                                    (true, KeyCode::KeyT) => {
                                        if let Some(td) = opts.track_drive.as_mut() {
                                            if let Some((rc, _)) = td.rig.as_mut() {
                                                rc.tc_on = !rc.tc_on;
                                                td.tc = rc.tc_on;
                                                println!("drive: traction control {}{}", if rc.tc_on { "on" } else { "off" },
                                                    if rc.tc.is_none() { " (this car has none)" } else { "" });
                                            } else {
                                                td.tc = !td.tc;
                                                println!("drive: traction control {}", if td.tc { "on" } else { "off" });
                                            }
                                        }
                                    }
                                    (true, KeyCode::KeyH) => {
                                        hud_off = !hud_off;
                                        println!("HUD {}", if hud_off { "hidden" } else { "shown" });
                                    }
                                    (true, KeyCode::KeyO) => {
                                        if let (Some(pt), Some(td)) = (opts.pits.as_mut(), opts.track_drive.as_mut()) {
                                            pt.key(crate::pits::Key::Garage, td);
                                        }
                                    }
                                    (true, KeyCode::Equal | KeyCode::Minus) => {
                                        // the field of view of the camera you are in
                                        if let Some(c) = car_cams.get_mut(cam_sel) {
                                            let d = if code == KeyCode::Equal { 1.0 } else { -1.0 };
                                            c.fov = (c.fov + d).clamp(10.0, 120.0);
                                            cam_applied = None;
                                            println!("camera: {} field of view {:.0} deg", c.name, c.fov);
                                        }
                                    }
                                    // AC1's plain keys that evoview used for other things:
                                    // nothing now (A / T were ABS / TC, H the lights, F free
                                    // look, the F-keys the effects)
                                    (false, KeyCode::KeyT) => {
                                        if let Some((rc, _)) = opts.track_drive.as_mut().and_then(|td| td.rig.as_mut()) {
                                            // (a scripted car's T is held: its afterburner)
                                            if rc.script.is_none() {
                                                rc.drs_key();
                                            }
                                        }
                                    }
                                    (false, KeyCode::KeyA | KeyCode::KeyH | KeyCode::KeyF
                                        | KeyCode::F4 | KeyCode::F8 | KeyCode::F10 | KeyCode::F11 | KeyCode::F12) => {}
                                    _ => used = false,
                                }
                                if used {
                                    pit_used = true;
                                }
                            }
                            if pressed && !event.repeat && !pit_used {
                                // drive-mode keys first; they shadow the viewer's
                                // own bindings only while driving
                                let driving = (1..=3).contains(&drive_mode) && drive.is_some();
                                // the track drive has the rig too: doors and wipers
                                let rigged = drive_mode > 0 && drive.is_some();
                                let rig = skeleton.as_ref().and_then(|s| s.rig.as_deref());
                                let mut used = true;
                                match code {
                                    KeyCode::KeyN if drive.is_some() && opts.track_drive.is_none() => {
                                        drive_mode = (drive_mode + 1) % n_modes;
                                        if let (Some(d), Some(r)) = (drive.as_mut(), rig) {
                                            *d = crate::drive::Drive::new(r);
                                            if drive_mode == 1 { d.cs.gear = 1; }
                                        }
                                        demo_t = 0.0;
                                        println!("drive mode: {}", ["off", "keyboard", "demo", "replay"][drive_mode as usize]);
                                    }
                                    KeyCode::KeyX if driving => { drive.as_mut().unwrap().shift_up(); }
                                    KeyCode::KeyZ if driving => { drive.as_mut().unwrap().shift_down(); }
                                    KeyCode::KeyY if rigged => {
                                        let d = drive.as_mut().unwrap();
                                        d.wipers_on = !d.wipers_on;
                                    }
                                    KeyCode::KeyT if driving => {
                                        let d = drive.as_mut().unwrap();
                                        d.drs = !d.drs;
                                    }
                                    KeyCode::Digit1 | KeyCode::Digit2 | KeyCode::Digit3 | KeyCode::Digit4
                                    | KeyCode::Digit5 | KeyCode::Digit6 | KeyCode::Digit7 | KeyCode::Digit8
                                    | KeyCode::Digit9 if rigged && rig.is_some() => {
                                        let r = rig.unwrap();
                                        let n = match code {
                                            KeyCode::Digit1 => 0, KeyCode::Digit2 => 1, KeyCode::Digit3 => 2,
                                            KeyCode::Digit4 => 3, KeyCode::Digit5 => 4, KeyCode::Digit6 => 5,
                                            KeyCode::Digit7 => 6, KeyCode::Digit8 => 7, _ => 8,
                                        };
                                        let toggles = r.toggle_slots();
                                        if let Some(&si) = toggles.get(n) {
                                            drive.as_mut().unwrap().toggle(si);
                                            println!("{}", r.slots[si].kind.label());
                                        }
                                    }
                                    KeyCode::KeyI | KeyCode::KeyJ | KeyCode::KeyK | KeyCode::KeyL
                                    | KeyCode::ArrowUp | KeyCode::ArrowDown | KeyCode::ArrowLeft
                                    | KeyCode::ArrowRight | KeyCode::Space if driving => {}
                                    _ => used = false,
                                }
                                if !used { match code {
                                    KeyCode::KeyG => ground_on = !ground_on,
                                    KeyCode::KeyB if !driver_meshes.is_empty() => {
                                        driver_on = !driver_on;
                                        let m = if driver_on {
                                            pack_instances(&[], 0)
                                        } else {
                                            vec![0.0f32; 20]
                                        };
                                        for &gi in &driver_meshes {
                                            queue.write_buffer(&meshes[gi].instances, 0,
                                                bytemuck::cast_slice(&m));
                                        }
                                        shadow_invalid = true;
                                        cam_applied = None;
                                        println!("driver {}", if driver_on { "on" } else { "off" });
                                    }
                                    KeyCode::KeyV if livery.is_some() => {
                                        let sw = livery.as_ref().unwrap();
                                        let back = held.contains(&KeyCode::ShiftLeft)
                                            || held.contains(&KeyCode::ShiftRight);
                                        let n = sw.list.len().max(1) as isize;
                                        let i = sw.cur as isize + if back { -1 } else { 1 };
                                        livery_want = Some(i.rem_euclid(n) as usize);
                                    }
                                    KeyCode::KeyP if opts.playback.is_some() => {
                                        playing = !playing;
                                    }
                                    KeyCode::Backspace if opts.playback.is_some() => {
                                        play_rev = !play_rev;
                                        playing = true;
                                        println!("playing {}", if play_rev { "backwards" } else { "forwards" });
                                    }
                                    KeyCode::Comma | KeyCode::Period if opts.playback.is_some() && !playing => {
                                        // to the watched car's previous / next recorded frame
                                        let pb = opts.playback.as_ref().unwrap();
                                        let span = pb.replay.captured();
                                        let to = drivers.get(watched).and_then(|&(ci, _)| {
                                            let (i, f) = pb.replay.frame_at(ci, play_t)?;
                                            Some(if code == KeyCode::Comma {
                                                pb.replay.frame_time(ci, if f > 0.01 { i } else { i.saturating_sub(1) })
                                            } else {
                                                pb.replay.frame_time(ci, i + 1)
                                            })
                                        }).unwrap_or(play_t + if code == KeyCode::Comma { -0.06 } else { 0.06 });
                                        play_t = to.clamp(0.0, (span - 0.01).max(0.0));
                                    }
                                    KeyCode::Space if opts.playback.is_some() && fly.is_none() => {
                                        playing = !playing;
                                    }
                                    // Ctrl: to the watched car's previous / next lap
                                    KeyCode::ArrowLeft | KeyCode::ArrowRight if opts.playback.is_some()
                                        && (held.contains(&KeyCode::ControlLeft) || held.contains(&KeyCode::ControlRight)) => {
                                        let pb = opts.playback.as_ref().unwrap();
                                        if let (Some(tm), Some(&(ci, _))) = (pb.timing.as_ref(), drivers.get(watched)) {
                                            let ends = tm.lap_ends(ci);
                                            let to = if code == KeyCode::ArrowLeft {
                                                // (a second into a lap, back to its start; else the one before)
                                                ends.iter().rev().map(|e| e.0).find(|&e| e < play_t - 1.0)
                                            } else {
                                                ends.iter().map(|e| e.0).find(|&e| e > play_t + 0.05)
                                            };
                                            if let Some(t) = to {
                                                play_t = t;
                                            }
                                        }
                                    }
                                    KeyCode::ArrowLeft | KeyCode::ArrowRight if opts.playback.is_some() => {
                                        let span = opts.playback.as_ref().map_or(0.0, |pb| pb.replay.captured());
                                        let step = if held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight) { 30.0 } else { 5.0 };
                                        let d = if code == KeyCode::ArrowLeft { -step } else { step };
                                        play_t = (play_t + d).clamp(0.0, (span - 0.01).max(0.0));
                                    }
                                    KeyCode::ArrowUp if opts.playback.is_some() => {
                                        play_speed = (play_speed * 2.0).min(16.0);
                                    }
                                    KeyCode::ArrowDown if opts.playback.is_some() => {
                                        play_speed = (play_speed * 0.5).max(0.125);
                                    }
                                    KeyCode::Tab if rui.is_some() => {
                                        if let Some(r) = rui.as_mut() {
                                            r.list = !r.list;
                                        }
                                    }
                                    KeyCode::Backquote if rui.is_some() => {
                                        if let Some(r) = rui.as_mut() {
                                            r.show = !r.show;
                                        }
                                    }
                                    KeyCode::KeyR if opts.playback.is_some() => {
                                        play_t = 0.0;
                                    }
                                    KeyCode::Minus if opts.playback.is_some() => {
                                        play_speed = (play_speed * 0.5).max(0.125);
                                        println!("speed {play_speed}x");
                                    }
                                    KeyCode::Equal if opts.playback.is_some() => {
                                        play_speed = (play_speed * 2.0).min(16.0);
                                        println!("speed {play_speed}x");
                                    }
                                    // FFB strength on top of the game's chain,
                                    // kept in %APPDATA%/evoview/ffb.cfg
                                    KeyCode::NumpadAdd | KeyCode::NumpadSubtract if wheel.is_some() => {
                                        let up = matches!(code, KeyCode::NumpadAdd);
                                        ffb_set.boost = (ffb_set.boost * if up { 1.25 } else { 0.8 }).clamp(0.2, 20.0);
                                        crate::ffb::save_boost(ffb_set.boost);
                                        println!("ffb strength x{:.2}", ffb_set.boost);
                                    }
                                    KeyCode::KeyM if car_snd.is_some() => {
                                        if let Some(s) = car_snd.as_mut() {
                                            s.muted = !s.muted;
                                            println!("sound {}", if s.muted { "muted" } else { "on" });
                                        }
                                    }
                                    KeyCode::KeyM if opts.playback.is_some() => {
                                        rep_muted = !rep_muted;
                                        if let Some((_, s)) = rep_snd.as_mut() {
                                            s.muted = rep_muted;
                                        }
                                        println!("sound {}", if rep_muted { "muted" } else { "on" });
                                    }
                                    KeyCode::Enter if opts.track_drive.is_some() => {
                                        // drop the car where the camera is, facing its way
                                        if let (Some(td), Some(f)) = (opts.track_drive.as_mut(), fly.as_ref()) {
                                            let d = f.forward();
                                            let at = f.pos + glam::Vec3::new(d.x, 0.0, d.z).normalize_or_zero() * 8.0;
                                            if td.place(at, d.x.atan2(d.z)) {
                                                follow = crate::camera::Follow::Chase;
                                                println!("drive: car placed at ({:.0}, {:.0}, {:.0})", td.pos.x, td.pos.y, td.pos.z);
                                            } else {
                                                println!("drive: no drivable surface under the camera");
                                            }
                                        }
                                    }
                                    KeyCode::Numpad4 | KeyCode::Numpad6 | KeyCode::Numpad5 if opts.race.is_some() => {
                                        // the cars actually on track (online: parked spares are not)
                                        let live: Vec<usize> = opts.race.as_ref().map_or(Vec::new(), |r| r.ai.iter().enumerate()
                                            .filter(|(_, a)| a.td.pos.y > -1000.0).map(|(k, _)| k).collect());
                                        view_ai = if code == KeyCode::Numpad5 || live.is_empty() {
                                            None
                                        } else {
                                            let at = view_ai.and_then(|v| live.iter().position(|&k| k == v));
                                            let n = live.len();
                                            Some(live[match (at, code == KeyCode::Numpad6) {
                                                (None, true) => 0,
                                                (None, false) => n - 1,
                                                (Some(i), true) => (i + 1) % n,
                                                (Some(i), false) => (i + n - 1) % n,
                                            }])
                                        };
                                        if follow == crate::camera::Follow::Free {
                                            follow = crate::camera::Follow::Chase;
                                        }
                                    }
                                    KeyCode::KeyR if opts.race.is_some() => {
                                        if let Some(r) = opts.race.as_mut() {
                                            r.radar_key();
                                        }
                                    }
                                    KeyCode::KeyT if opts.track_drive.is_some() => {
                                        if let Some(td) = opts.track_drive.as_mut() {
                                            // the rig car's own TC (the flag
                                            // alone only drove the old model)
                                            if let Some((rc, _)) = td.rig.as_mut() {
                                                rc.tc_on = !rc.tc_on;
                                                td.tc = rc.tc_on;
                                                println!("drive: traction control {}{}", if rc.tc_on { "on" } else { "off" },
                                                    if rc.tc.is_none() { " (this car has none)" } else { "" });
                                            } else {
                                                td.tc = !td.tc;
                                                println!("drive: traction control {}", if td.tc { "on" } else { "off" });
                                            }
                                        }
                                    }
                                    // cockpit aids, as the game's wheel buttons step them
                                    KeyCode::Numpad7 | KeyCode::Numpad1 | KeyCode::Numpad8 | KeyCode::Numpad2
                                    | KeyCode::Numpad9 | KeyCode::Numpad3
                                        if opts.track_drive.as_ref().map_or(false, |td| td.rig.is_some()) => {
                                        use crate::aids::Knob;
                                        let (k, dir) = match code {
                                            KeyCode::Numpad7 => (Knob::Tc, 1), KeyCode::Numpad1 => (Knob::Tc, -1),
                                            KeyCode::Numpad8 => (Knob::Abs, 1), KeyCode::Numpad2 => (Knob::Abs, -1),
                                            KeyCode::Numpad9 => (Knob::Bias, 1), _ => (Knob::Bias, -1),
                                        };
                                        if let Some((rc, _)) = opts.track_drive.as_mut().and_then(|td| td.rig.as_mut()) {
                                            aid_pop = crate::aids::press(rc, k, dir, true).or(aid_pop);
                                        }
                                    }
                                    KeyCode::KeyA if opts.track_drive.is_some() && follow != crate::camera::Follow::Free => {
                                        if let Some((rc, _)) = opts.track_drive.as_mut().and_then(|td| td.rig.as_mut()) {
                                            rc.abs_on = !rc.abs_on;
                                            println!("drive: ABS {}{}", if rc.abs_on { "on" } else { "off" },
                                                if rc.abs.is_none() { " (this car has none)" } else { "" });
                                        }
                                    }
                                    // the driven car: its own cameras, then the track's
                                        // TV cameras, then the viewer's chase, then free
                                    KeyCode::KeyC if opts.track_drive.is_some() => {
                                        let n = car_cams.len() + 3;
                                        cam_sel = (cam_sel + if held.contains(&KeyCode::ShiftLeft) || held.contains(&KeyCode::ShiftRight) { n - 1 } else { 1 }) % n;
                                        follow = if cam_sel == car_cams.len() + 2 {
                                            crate::camera::Follow::Free
                                        } else {
                                            crate::camera::Follow::Chase
                                        };
                                        let name = cam_name(cam_sel);
                                        println!("camera: {name}");
                                        title_at = 1e9;
                                    }
                                    KeyCode::KeyC if opts.playback.is_some() => {
                                        let n = opts.playback.as_ref().zip(drivers.get(watched))
                                            .and_then(|(pb, &(ci, _))| pb.slots.iter().find(|s| s.cars.contains(&ci)))
                                            .map_or(0, |s| s.cams.len());
                                        follow = rep_cam.next(follow, tv.is_some(), n, has_auto);
                                        // Leaving a follow camera hands control
                                        // back to free-look from where it was,
                                        // rather than teleporting the view.
                                        title_at = 1e9;
                                    }
                                    KeyCode::BracketLeft if !drivers.is_empty() => {
                                        rep_cam.auto = false;
                                        watched = (watched + drivers.len() - 1) % drivers.len();
                                        title_at = 1e9;
                                    }
                                    KeyCode::BracketRight if !drivers.is_empty() => {
                                        rep_cam.auto = false;
                                        watched = (watched + 1) % drivers.len();
                                        title_at = 1e9;
                                    }
                                    // Time of day (sky.rs): O later, U earlier,
                                    // 15 min a press (Shift: 1 h); ; runs the
                                    // clock (1 game hour per 10 s)
                                    KeyCode::KeyO | KeyCode::KeyU => {
                                        let big = held.contains(&KeyCode::ShiftLeft)
                                            || held.contains(&KeyCode::ShiftRight);
                                        let m = if big { 60.0 } else { 15.0 };
                                        crate::sky::activate();
                                        crate::sky::step(if code == KeyCode::KeyO { m } else { -m });
                                        let s = crate::sky::now();
                                        println!("time of day: {}", s.describe());
                                        window.set_title(&format!("{} · {}", opts.title, s.clock.hhmm()));
                                    }
                                    KeyCode::Backslash if hdr => {
                                        println!("TAA stays on with the HDR pipeline (EVOVIEW_HDR=0 to compare)");
                                    }
                                    KeyCode::Backslash if render_scale < 1.0 => {
                                        println!("TAA stays on while it upsamples (EVOVIEW_RENDER_SCALE)");
                                    }
                                    KeyCode::Backslash => {
                                        if let Some(t) = taa.as_mut() {
                                            t.on = !t.on;
                                            t.reset();
                                            println!("TAA {}", if t.on { "on" } else { "off" });
                                        }
                                    }
                                    // ' : TAA history off (each frame stands alone) and
                                    // / : motion blur off - to tell which one ghosts
                                    KeyCode::Quote => {
                                        taa_hist_off = !taa_hist_off;
                                        println!("TAA history {}", if taa_hist_off { "off" } else { "on" });
                                    }
                                    KeyCode::Slash => {
                                        if let Some(p) = post.as_mut() {
                                            p.motion_blur = if p.motion_blur > 0.0 { 0.0 } else { 0.25 };
                                            println!("motion blur {}", if p.motion_blur > 0.0 { "on" } else { "off" });
                                        }
                                    }
                                    KeyCode::Semicolon => {
                                        crate::sky::activate();
                                        clock_run = !clock_run;
                                        println!("time of day: clock {}", if clock_run { "running" } else { "stopped" });
                                    }
                                    KeyCode::KeyL => {
                                        lit = !lit;
                                        println!(
                                            "lighting {}",
                                            if lit { "on (sun + shade)" } else { "off (flat albedo)" }
                                        );
                                        window.set_title(&format!(
                                            "{} · lighting {}",
                                            opts.title,
                                            if lit { "on" } else { "off" }
                                        ));
                                    }
                                    KeyCode::KeyH => {
                                        // the light switch: off / stage 1..3
                                        // of the car's .carlightingsystem
                                        let n = crate::lights::STATE_NAMES.len() as u32;
                                        fxst.next_lights(n);
                                        materials.light_state = fxst.lights;
                                        let name = crate::lights::STATE_NAMES[fxst.lights as usize];
                                        println!("car lights: {name}");
                                        window.set_title(&format!("{} · lights {name}", opts.title));
                                    }
                                    // ---- effects (fxstate.rs): F-keys + the nav block ----
                                    // No letter keys: drive mode owns arrows / IJKL / X Z Y T
                                    // / Space / N, fly owns WASDQE. See KEYS.
                                    KeyCode::F1 => print!("{KEYS}"),
                                    KeyCode::F2 | KeyCode::F3 | KeyCode::F4 | KeyCode::F5 | KeyCode::F6
                                    | KeyCode::F7 | KeyCode::F8 | KeyCode::F9 | KeyCode::F10 | KeyCode::F11
                                    | KeyCode::F12 | KeyCode::PageUp | KeyCode::PageDown | KeyCode::Home
                                    | KeyCode::End | KeyCode::Insert | KeyCode::Delete => {
                                        let shift = held.contains(&KeyCode::ShiftLeft)
                                            || held.contains(&KeyCode::ShiftRight);
                                        let manual = matches!(code, KeyCode::PageUp | KeyCode::PageDown
                                            | KeyCode::Home | KeyCode::End | KeyCode::Insert | KeyCode::Delete);
                                        if manual && driving {
                                            println!("fx: driving - the car state sets brake / rpm / gear / speed (N leaves drive mode)");
                                        } else {
                                            match code {
                                                KeyCode::F2 => fxst.night = !fxst.night,
                                                KeyCode::F3 => fxst.bloom = if fxst.bloom > 0.0 { 0.0 } else { 1.0 },
                                                KeyCode::F4 => fxst.dirt = if fxst.dirt >= 1.0 { 0.0 } else { fxst.dirt + 0.5 },
                                                // F5: dry -> light rain -> heavy rain -> dry
                                                KeyCode::F5 => {
                                                    fxst.rain = if fxst.rain <= 0.0 { 0.45 } else if fxst.rain < 0.9 { 1.0 } else { 0.0 };
                                                    fxst.wet = if fxst.rain > 0.0 { 1.0 } else { 0.0 };
                                                    println!("rain {:.2}", fxst.rain);
                                                    if let Some(d) = drive.as_mut() {
                                                        d.wipers_on = fxst.rain > 0.0;
                                                    }
                                                }
                                                KeyCode::F6 => {
                                                    const T: [f32; 5] = [20.0, 600.0, 750.0, 900.0, 1100.0];
                                                    let i = T.iter().position(|&t| t >= fxst.disc_temp_c - 1.0).unwrap_or(0);
                                                    fxst.disc_temp_c = T[(i + 1) % T.len()];
                                                }
                                                KeyCode::F7 => fxst.backfire_age = 0.0,
                                                KeyCode::F8 => fxst.smoke = if fxst.smoke > 0.0 { 0.0 } else { 1.0 },
                                                KeyCode::F9 => fxst.dust = if fxst.dust > 0.0 { 0.0 } else { 1.0 },
                                                KeyCode::F10 => fxst.next_indicator(),
                                                KeyCode::F11 => fxst.fog = !fxst.fog,
                                                KeyCode::F12 => fxst.exhaust_heat = if fxst.exhaust_heat > 0.0 { 0.0 } else { 1.0 },
                                                KeyCode::PageUp if shift => fxst.gear = (fxst.gear + 1).min(8),
                                                KeyCode::PageDown if shift => fxst.gear = (fxst.gear - 1).max(-1),
                                                KeyCode::PageUp => fxst.rpm = (fxst.rpm + 500.0).min(12000.0),
                                                KeyCode::PageDown => fxst.rpm = (fxst.rpm - 500.0).max(0.0),
                                                KeyCode::Home => fxst.speed_mps = (fxst.speed_mps + 10.0 / 3.6).min(100.0),
                                                KeyCode::End => fxst.speed_mps = (fxst.speed_mps - 10.0 / 3.6).max(0.0),
                                                KeyCode::Insert => fxst.brake = if fxst.brake > 0.0 { 0.0 } else { 1.0 },
                                                KeyCode::Delete => fxst.gear = if fxst.gear < 0 { 0 } else { -1 },
                                                _ => {}
                                            }
                                            let s = fxst.summary();
                                            println!("fx: {s}");
                                            window.set_title(&format!("{} · {s}", opts.title));
                                        }
                                    }
                                    KeyCode::KeyF => {
                                        // toggling back re-frames the car
                                        // rather than leaving the user
                                        // wherever they had flown to
                                        fly = match fly {
                                            Some(_) => None,
                                            None => {
                                                let mut f = Fly::from_orbit(&cam);
                                                // scale to the model so it
                                                // feels the same on a kart or
                                                // a truck
                                                f.speed = (hi - lo).length() * 0.45;
                                                Some(f)
                                            }
                                        };
                                        looking = false;
                                    }
                                    // 1-9 toggle one animation each
                                    KeyCode::Digit1
                                    | KeyCode::Digit2
                                    | KeyCode::Digit3
                                    | KeyCode::Digit4
                                    | KeyCode::Digit5
                                    | KeyCode::Digit6
                                    | KeyCode::Digit7
                                    | KeyCode::Digit8
                                    | KeyCode::Digit9 => {
                                        let n = match code {
                                            KeyCode::Digit1 => 0,
                                            KeyCode::Digit2 => 1,
                                            KeyCode::Digit3 => 2,
                                            KeyCode::Digit4 => 3,
                                            KeyCode::Digit5 => 4,
                                            KeyCode::Digit6 => 5,
                                            KeyCode::Digit7 => 6,
                                            KeyCode::Digit8 => 7,
                                            _ => 8,
                                        };
                                        if let Some(st) = anim_state.get_mut(n) {
                                            st.open = !st.open;
                                            selected = n;
                                            println!(
                                                "{} {}",
                                                animations[n].name,
                                                if st.open { "opening" } else { "closing" }
                                            );
                                        }
                                    }
                                    KeyCode::Digit0 => {
                                        for st in anim_state.iter_mut() {
                                            st.open = false;
                                        }
                                        println!("closing all");
                                    }
                                    KeyCode::BracketRight | KeyCode::BracketLeft
                                        if !animations.is_empty() =>
                                    {
                                        let n = animations.len();
                                        selected = if code == KeyCode::BracketRight {
                                            (selected + 1) % n
                                        } else {
                                            (selected + n - 1) % n
                                        };
                                        println!("selected: {}", animations[selected].name);
                                    }
                                    KeyCode::Enter if !animations.is_empty() => {
                                        if let Some(st) = anim_state.get_mut(selected) {
                                            st.open = !st.open;
                                        }
                                    }
                                    KeyCode::Escape => elwt.exit(),
                                    _ => {}
                                } }
                            }
                        }
                    }
                    WindowEvent::Resized(_) if bench_rt.is_some() => {}
                    WindowEvent::Resized(new) => {
                        config.width = new.width.max(1);
                        config.height = new.height.max(1);
                        surface.configure(&device, &config);
                        fit_targets!();
                    }
                    WindowEvent::MouseInput { state, button, .. } => {
                        let down = state == ElementState::Pressed;
                        // A press on the overlay is a button press, not the
                        // start of a camera drag - test the HUD first and
                        // swallow the event if it lands on a control.
                        // the driving cluster is dragged with the left button
                        if button == MouseButton::Left && opts.track_drive.is_some() {
                            let grab = down && last_pos.map_or(false, |p| {
                                cluster.press((p.0 as f32) / config.width as f32, (p.1 as f32) / config.height as f32)
                            });
                            if grab || (!down && cluster.release()) {
                                return;
                            }
                        }
                        if down && button == MouseButton::Left {
                            let hit = last_pos.and_then(|p| {
                                hud.hit((p.0 as f32) / config.width as f32,
                                        (p.1 as f32) / config.height as f32)
                            });
                            if let Some(a) = hit {
                                use crate::hud::Action::*;
                                let span = opts.playback.as_ref().map_or(0.0, |pb| pb.replay.captured());
                                let end = (span - 0.01).max(0.0);
                                match a {
                                    Pause(id) => {
                                        if let Some(cmd) = pause.click(id) {
                                            if pause_cmd(cmd, &mut pause, &mut opts) {
                                                elwt.exit();
                                            }
                                        }
                                    }
                                    PlayPause => playing = !playing,
                                    Slower => play_speed = (play_speed * 0.5).max(0.125),
                                    Faster => play_speed = (play_speed * 2.0).min(16.0),
                                    Back => play_t = (play_t - 5.0).clamp(0.0, end),
                                    Fwd => play_t = (play_t + 5.0).clamp(0.0, end),
                                    Camera => {
                                        let n = opts.playback.as_ref().zip(drivers.get(watched))
                                            .and_then(|(pb, &(ci, _))| pb.slots.iter().find(|s| s.cars.contains(&ci)))
                                            .map_or(0, |s| s.cams.len());
                                        follow = rep_cam.next(follow, tv.is_some(), n, has_auto);
                                        title_at = 1e9;
                                    }
                                    PrevCar if !drivers.is_empty() => {
                                        rep_cam.auto = false;
                                        watched = (watched + drivers.len() - 1) % drivers.len();
                                    }
                                    NextCar if !drivers.is_empty() => {
                                        rep_cam.auto = false;
                                        watched = (watched + 1) % drivers.len();
                                    }
                                    Watch(i) if i < drivers.len() => {
                                        rep_cam.auto = false;
                                        watched = i;
                                    }
                                    ToggleList => {
                                        if let Some(r) = rui.as_mut() {
                                            r.list = !r.list;
                                        }
                                    }
                                    // a press on the timeline jumps there and
                                    // keeps following the cursor until release
                                    Seek(f) => {
                                        play_t = (f * span).clamp(0.0, end);
                                        if let Some(r) = rui.as_mut() {
                                            r.scrub = true;
                                        }
                                    }
                                    _ => {}
                                }
                                return;
                            }
                        }
                        if !down && button == MouseButton::Left {
                            if let Some(r) = rui.as_mut().filter(|r| r.scrub) {
                                r.scrub = false;
                                return;
                            }
                        }
                        match button {
                            MouseButton::Left => {
                                if fly.is_some() {
                                    looking = down;
                                } else {
                                    dragging = down;
                                }
                            }
                            MouseButton::Right => {
                                looking = down && fly.is_some();
                            }
                            _ => {}
                        }
                        if !down {
                            last_pos = None;
                        }
                    }
                    WindowEvent::CursorMoved { position, .. } => {
                        let p = (position.x, position.y);
                        if let Some(r) = rui.as_mut() {
                            r.wake();
                            if r.scrub {
                                if let Some(pb) = opts.playback.as_ref() {
                                    let span = pb.replay.captured();
                                    play_t = (r.seek_at(p.0 as f32 / config.width as f32) * span).clamp(0.0, (span - 0.01).max(0.0));
                                }
                                last_pos = Some(p);
                                return;
                            }
                        }
                        if cluster.moved((p.0 as f32) / config.width as f32, (p.1 as f32) / config.height as f32) {
                            last_pos = Some(p);
                            return;
                        }
                        if let Some(l) = last_pos {
                            let dx = (p.0 - l.0) as f32;
                            let dy = (p.1 - l.1) as f32;
                            match fly.as_mut() {
                                Some(f) if looking => f.look(dx, dy),
                                None if dragging => cam.orbit(dx, dy),
                                _ => {}
                            }
                        }
                        last_pos = Some(p);
                    }
                    WindowEvent::MouseWheel { delta, .. } => {
                        let y = match delta {
                            MouseScrollDelta::LineDelta(_, y) => y,
                            MouseScrollDelta::PixelDelta(p) => p.y as f32 / 60.0,
                        };
                        // over the replay's car list the wheel scrolls it
                        let cur = last_pos.map(|p| ((p.0 as f32) / config.width as f32, (p.1 as f32) / config.height as f32));
                        if rui.as_mut().map_or(false, |r| r.wheel(cur, y, drivers.len())) {
                            return;
                        }
                        // in free-look the wheel sets how fast you fly
                        match fly.as_mut() {
                            Some(f) => {
                                f.speed = (f.speed * (1.0 + y * 0.15)).clamp(0.02, 500.0);
                            }
                            None => cam.zoom(y),
                        }
                    }
                    // nothing moves on the map: the picture stays as it is
                    WindowEvent::RedrawRequested if opts.edit.as_ref().map_or(false, |ed| ed.idle()) => {
                        std::thread::sleep(std::time::Duration::from_millis(12));
                    }
                    WindowEvent::RedrawRequested => {
                        let _frame_t = crate::bench::cpu("redraw total");
                        // the redraw up to the bench's frame mark, in parts (hitch log)
                        let mut seg = Some(crate::bench::cpu("h1 input"));
                        if let (Some(rx), Some(sw)) = (livery_rx.as_ref(), livery.as_ref()) {
                            while let Ok(cmd) = rx.try_recv() {
                                let mut it = cmd.splitn(2, ' ');
                                match (it.next().unwrap_or(""), it.next().map(str::trim)) {
                                    ("livery", Some("next")) => {
                                        livery_want = Some((sw.cur + 1) % sw.list.len().max(1));
                                    }
                                    ("livery", Some("prev")) => {
                                        let n = sw.list.len().max(1);
                                        livery_want = Some((sw.cur + n - 1) % n);
                                    }
                                    ("livery", Some(w)) => match sw.find(w) {
                                        Some(i) => livery_want = Some(i),
                                        None => println!("livery {w}: no such livery"),
                                    },
                                    ("quit", _) => elwt.exit(),
                                    _ => println!("unknown command: {cmd}"),
                                }
                            }
                        }
                        if let (Some(i), Some(sw)) = (livery_want.take(), livery.as_mut()) {
                            let t0 = std::time::Instant::now();
                            match sw.select(i as isize) {
                                Ok(l) => {
                                    let t_load = t0.elapsed().as_secs_f32();
                                    let prev = std::mem::take(&mut materials.textures);
                                    let state = materials.light_state;
                                    let mut nm = Materials::build_reusing(&device, &queue, &l.car, prev);
                                    nm.set_light_state(&queue, state);
                                    let (mut nmeshes, nlo, nhi, _) = build_scene(&device, &l.car, Some(&nm));
                                    if ground_mesh.is_some() {
                                        if let Some(mut g) = meshes.pop() {
                                            g.draws = vec![(0, 6, nm.ground)];
                                            nmeshes.push(g);
                                            ground_mesh = Some(nmeshes.len() - 1);
                                        }
                                    }
                                    if draw_order.is_some() {
                                        draw_order = Some(crate::cull::DrawOrder::build(&l.car, &nmeshes));
                                    }
                                    sw.mark_resident(&nm.textures.resident_srcs());
                                    driver_meshes = find_driver(&l.car, &nmeshes, crate::driver::PREFIX);
                                    head_meshes = find_driver(&l.car, &nmeshes, crate::driver::HEAD_PREFIX);
                                    // (the in-car view hides the new head)
                                    cam_applied = None;
                                    if !driver_on {
                                        let z = vec![0.0f32; 20];
                                        for &gi in &driver_meshes {
                                            queue.write_buffer(&nmeshes[gi].instances, 0,
                                                bytemuck::cast_slice(&z));
                                        }
                                    }
                                    fxg = crate::fxgpu::FxGpu::new(&device, &queue, &l.car, &nm, scene_format, samples, &uniform_buf);
                                    meshes = nmeshes;
                                    if let Some(m) = motion.as_mut() {
                                        m.reset();
                                    }
                                    materials = nm;
                                    lo = nlo;
                                    hi = nhi;
                                    shadow_invalid = true;
                                    drop(l);
                                    crate::asset::forget_later();
                                    opts.title = format!("{livery_base_title} · {}", sw.label());
                                    window.set_title(&opts.title);
                                    println!("{} - switched in {:.0} ms (load {:.0} ms)",
                                             sw.label(), t0.elapsed().as_secs_f32() * 1000.0,
                                             t_load * 1000.0);
                                }
                                Err(e) => eprintln!("livery switch failed: {e}"),
                            }
                        }
                        let aspect = config.width as f32 / config.height as f32;
                        // EVOVIEW_FIXED_DT=s: every frame advances exactly s (evenly
                        // spaced captures for a GIF, whatever the render speed)
                        let dt = crate::envc::var("EVOVIEW_FIXED_DT").ok().and_then(|v| v.parse::<f32>().ok())
                            .unwrap_or_else(|| {
                                let m = last_frame.elapsed().as_secs_f32().min(0.1);
                                // on cadence: the exact period, not the jittery clock
                                match drive_pace.as_mut() {
                                    Some(pc) => pc.frame(m),
                                    None => m,
                                }
                            });
                        last_frame = std::time::Instant::now();
                        // the pause menu's picks made while the car was borrowed
                        let mut pause_pending: Vec<crate::pause::Cmd> = Vec::new();
                        pause.tick(dt);
                        // EVOVIEW_PAUSE_KEYS=<frame>:<udlrob..>: up, down, left,
                        // right, ok, back pressed on that frame (tests of the menu
                        // in a --bench)
                        if let Some((at, keys)) = pause_keys.as_mut() {
                            if *at == 0 {
                                for k in std::mem::take(keys).chars() {
                                    use crate::pause::Nav;
                                    pause.nav(match k { 'u' => Nav::Up, 'd' => Nav::Down, 'l' => Nav::Left(false), 'r' => Nav::Right(false), 'o' => Nav::Ok, _ => Nav::Back });
                                }
                            }
                            *at = at.wrapping_sub(1);
                        }
                        // the graphics page: a change goes on at once (gfxset.rs)
                        // and is kept
                        if let Some(g) = pause.take_graphics() {
                            use crate::gfxset as gs;
                            for i in [gs::SCALE, gs::DETAIL, gs::SHARPEN, gs::BLUR, gs::BRIGHT].into_iter().filter(|&i| g.ours(i)) {
                                g.publish(i);
                            }
                            let sc = crate::taa::render_scale();
                            if g.ours(gs::SCALE) && opts.start_fly && sc != render_scale {
                                render_scale = sc;
                                if let Some(t) = taa.as_mut().filter(|_| sc < 1.0) {
                                    t.on = true;
                                }
                                fit_targets!();
                            }
                            if let Some(p) = post.as_mut() {
                                for (i, v, one) in [(gs::SHARPEN, &mut p.sharpen, 100.0), (gs::BLUR, &mut p.motion_blur, 200.0), (gs::BRIGHT, &mut p.brightness, 100.0)] {
                                    if g.ours(i) {
                                        *v = g.get(i) as f32 / one;
                                    }
                                }
                            }
                            if g.ours(gs::CAP) && (g.cap() != cap || cap_given) {
                                cap = g.cap();
                                cap_given = false;
                                drive_pace = Pace::new(screen_hz, cap);
                                frame_budget = match cap {
                                    gs::Cap::Fps(f) if drive_pace.is_none() => Some(std::time::Duration::from_secs_f32(1.0 / f)),
                                    gs::Cap::Auto if drive_pace.is_none() => Some(std::time::Duration::from_secs_f32(1.0 / 60.0)),
                                    _ => None,
                                };
                                next_frame = std::time::Instant::now();
                            }
                            if let Err(e) = g.save() {
                                pause.say(format!("could not save the graphics settings: {e}"));
                            }
                        }
                        if !crate::bench::held() {
                            fxst.time += dt;
                            crate::clouds::advance(dt);
                        }
                        if clock_run {
                            // 1 game hour per 10 s
                            crate::sky::step(dt as f64 * 6.0);
                        }
                        if fxst.backfire_age >= 0.0 {
                            fxst.backfire_age += dt;
                            if fxst.backfire_age > 3.0 {
                                fxst.backfire_age = -1.0;
                            }
                        }

                        // Rolling FPS in the title. "Is it fast?" should be a
                        // number you can read, not a feeling.
                        fps_frames += 1;
                        if fps_clock.elapsed().as_secs_f32() >= 0.5 {
                            let f = fps_frames as f32 / fps_clock.elapsed().as_secs_f32();
                            fps_now = f;
                            fps_frames = 0;
                            fps_clock = std::time::Instant::now();
                            // (a drive writes its own, with speed and gear)
                            if opts.track_drive.is_none() {
                                window.set_title(&format!("{} · {:.0} fps ({:.2} ms)", opts.title, f, 1000.0 / f.max(1.0)));
                            }
                        }
                        let _ = fps_now;

                        // Movement is per-second, not per-frame, so it feels
                        // identical whether the viewer runs at 60 or 4000 fps.
                        if let Some(f) = fly.as_mut() {
                            let mut dir = Vec3::ZERO;
                            let fwd = f.forward();
                            let right = f.right();
                            if held.contains(&KeyCode::KeyW) { dir += fwd; }
                            if held.contains(&KeyCode::KeyS) { dir -= fwd; }
                            if held.contains(&KeyCode::KeyD) { dir += right; }
                            if held.contains(&KeyCode::KeyA) { dir -= right; }
                            if held.contains(&KeyCode::KeyE)
                                || held.contains(&KeyCode::Space) { dir += Vec3::Y; }
                            if held.contains(&KeyCode::KeyQ)
                                || held.contains(&KeyCode::ControlLeft) { dir -= Vec3::Y; }
                            if dir != Vec3::ZERO {
                                let boost = if held.contains(&KeyCode::ShiftLeft) {
                                    4.0
                                } else if held.contains(&KeyCode::AltLeft) {
                                    0.2
                                } else {
                                    1.0
                                };
                                f.pos += dir.normalize() * f.speed * boost * dt;
                            }
                        }

                        // Advance the replay and rewrite every car's instance
                        // matrix. One write per mesh per model, not per car:
                        // all of a model's drivers live in one instance
                        // buffer, so a 24-car grid of 6 models is 6 uploads.
                        if let Some(pb) = opts.playback.as_ref() {
                            let span = pb.replay.captured();
                            let scrub = if held.contains(&KeyCode::Comma) {
                                -1.0
                            } else if held.contains(&KeyCode::Period) {
                                1.0
                            } else {
                                0.0
                            };
                            // how far the recording moved this frame (the rigs'
                            // springs and wheel spin advance by it)
                            let mut play_dt = 0.0f32;
                            let mut step = 0.0f32;
                            // paused, a tap of , / . steps one frame (on the
                            // key press); held past 0.35 s it scrubs
                            scrub_hold = if scrub != 0.0 { scrub_hold + dt } else { 0.0 };
                            if scrub != 0.0 && (playing || scrub_hold > 0.35) {
                                step = scrub * dt * 10.0 * play_speed;
                                play_t += step;
                                play_dt = dt * 10.0 * play_speed;
                            } else if playing {
                                // Backspace: backwards
                                step = dt * play_speed * if play_rev { -1.0 } else { 1.0 };
                                play_t += step;
                                play_dt = dt * play_speed;
                            }
                            // Loop, so a replay left running keeps showing
                            // something rather than freezing on the last frame.
                            if span > 0.0 {
                                play_t = play_t.rem_euclid(span);
                            }
                            // ⚠ a seek, a restart or the loop's wrap moves every
                            // car at once while the camera may not move: a cut
                            // all the same (the camera test alone missed it, and
                            // each car got a motion vector as long as its jump)
                            if play_last.map_or(false, |l: f32| (play_t - (l + step)).abs() > 0.05 + 2.0 * step.abs()) {
                                play_cut = true;
                                carcull.cut();
                            }
                            play_last = Some(play_t);
                            // the automatic direction picks the car and the shot before
                            // the cars are put down: which head is hidden hangs on them (it
                            // was last frame's shot: each cut to the cockpit began with a
                            // picture from inside the driver's face)
                            if let Some(tm) = pb.timing.as_ref().filter(|_| rep_cam.auto) {
                                let cars: Vec<usize> = drivers.iter().map(|d| d.0).collect();
                                let rows = tm.rows(&cars, play_t);
                                if let Some(ci) = director.car(&rows, &pb.replay, play_t, drivers.get(watched).map(|d| d.0), tm.race) {
                                    if let Some(k) = drivers.iter().position(|d| d.0 == ci) {
                                        watched = k;
                                    }
                                }
                                use crate::director::Shot;
                                let shot = director.shot(play_t, tv.is_some());
                                rep_cam.tv = shot == Shot::Tv;
                                rep_cam.car = 0;
                                follow = match shot {
                                    Shot::Tv | Shot::Chase => crate::camera::Follow::Chase,
                                    Shot::Onboard => crate::camera::Follow::Onboard,
                                    Shot::Side => crate::camera::Follow::Side,
                                };
                            }
                            // Body and the four wheels are separate instance
                            // streams: the wheels steer, spin and follow their
                            // own suspension travel, so they cannot share the
                            // body's matrix.
                            let mut body: Vec<f32> = Vec::new();
                            // the driver meshes' copy: the watched car's driver
                            // (`body_head`: his head, hidden while the onboard camera sits in it)
                            let (mut body_drv, mut body_head): (Vec<f32>, Vec<f32>) = Default::default();
                            let hide_drv = drivers.get(watched).map(|&(ci, _)| ci).filter(|&ci| {
                                follow == crate::camera::Follow::Onboard
                                    && pb.slots.iter().any(|s| s.cars.contains(&ci) && s.cockpit.is_some())
                            });
                            let mut wheel: [Vec<f32>; 4] = Default::default();
                            let mut smokers: Vec<crate::particles::CarIn> = Vec::new();
                            let _rc = crate::bench::cpu("replay cars");
                            pose_jobs.clear();
                            for (si, slot) in pb.slots.iter().enumerate() {
                                body.clear();
                                body_drv.clear();
                                body_head.clear();
                                for w in wheel.iter_mut() {
                                    w.clear();
                                }
                                for &ci in &slot.cars {
                                    // A driver whose stream has ended collapses
                                    // to a zero matrix - every vertex lands on
                                    // one point, so the car simply is not
                                    // there, with no branch in the shader.
                                    let (b, mut wm) = crate::replayscene::car_pose(
                                        &pb.replay, &pb.wheels, slot, ci, play_t)
                                        .unwrap_or((glam::Mat4::ZERO, [glam::Mat4::ZERO; 4]));
                                    // EVOVIEW_REPLAY_MAX_CARS=n: only the first n cars (measuring)
                                    let b = if crate::envc::var("EVOVIEW_REPLAY_MAX_CARS").ok().and_then(|v| v.parse::<usize>().ok()).map_or(false, |n| ci >= n) { glam::Mat4::ZERO } else { b };
                                    // the car's own rig, posed from its recording:
                                    // everything rides the body, the bones turn,
                                    // spin and spring the wheels, lean the hull,
                                    // steer the wheel and the driver's arms
                                    let mut tail = [0.0f32; 4];
                                    let _rr = crate::bench::cpu("replay rig");
                                    if let (Some(rig), true) = (slot.skel.as_ref().and_then(|k| k.rig.as_deref()), b != glam::Mat4::ZERO) {
                                        let (d, st) = rep_rigs.entry(ci).or_insert_with(|| {
                                            (crate::drive::Drive::new(rig), crate::drive::ReplayRig::new(&pb.replay, ci, false))
                                        });
                                        // every car's rig state moves on; only the
                                        // ones on screen are posed (below, once
                                        // the camera is final)
                                        st.apply(&pb.replay, d, rig, play_t, play_dt);
                                        pose_jobs.push((ci, si, b.w_axis.truncate()));
                                        wm = [b; 4];
                                        tail[0] = -((1 + ci) as f32);
                                    }
                                    drop(_rr);
                                    let _rf = crate::bench::cpu("replay fx");
                                    // brake lights: drawn as an AI car's (shader fn_i)
                                    tail[2] = 1.0 + pb.replay.telemetry(ci, play_t).map_or(0.0, |t| t.brake).clamp(0.0, 1.0);
                                    // tyre smoke from the slide: nose off the
                                    // direction of travel, at speed
                                    if let (Some(p0), Some(p1)) = (pb.replay.sample(ci, (play_t - 0.06).max(0.0)), pb.replay.sample(ci, play_t)) {
                                        let v = (p1.pos - p0.pos) / (play_t - (play_t - 0.06).max(0.0)).max(1e-3);
                                        let flat = glam::Vec3::new(v.x, 0.0, v.z);
                                        let f = glam::Vec3::new(p1.forward.x, 0.0, p1.forward.z).normalize_or_zero();
                                        let slip = f.cross(flat.normalize_or_zero()).length();
                                        let s = smoothstep(0.2, 0.55, slip) * smoothstep(2.0, 6.0, flat.length());
                                        if b != glam::Mat4::ZERO {
                                            // every effect's inputs: the slide, the
                                            // surface under each wheel, a scrape,
                                            // the throttle (backfires on a lift)
                                            let inv = b.inverse();
                                            let mut cin = crate::particles::CarIn::at(b, s);
                                            cin.vel = v;
                                            cin.wet = crate::rain::wetness();
                                            for (k, w) in p1.wheels.iter().enumerate() {
                                                let (gr, di) = surface_named(w.x, w.z, w.y + 1.0).0;
                                                cin.wheels[k] = (inv.transform_point3(*w).into(), gr, di);
                                            }
                                            if let Some(t) = pb.replay.telemetry(ci, play_t) {
                                                cin.throttle = t.throttle;
                                                cin.rpm = t.rpm;
                                                if t.scrape > 0.01 {
                                                    let mid = (p1.wheels[0] + p1.wheels[1] + p1.wheels[2] + p1.wheels[3]) * 0.25
                                                        - p1.up * 0.34;
                                                    let at = mid + p1.forward * t.scrape_at[0] + p1.right * t.scrape_at[1];
                                                    cin.scrape = t.scrape;
                                                    cin.scrape_at = inv.transform_point3(at).into();
                                                }
                                            }
                                            if crate::envc::var_os("EVOVIEW_FX_LOG").is_some() {
                                                let ids: Vec<String> = p1.wheels.iter().map(|w| surface_named(w.x, w.z, w.y + 1.0).1).collect();
                                                eprintln!("FXLOG t {play_t:.2} car {ci} v {:.1} smoke {:.2} scrape {:.2} thr {:.2} wheels {:?}",
                                                          v.length(), s, cin.scrape, cin.throttle, ids);
                                            }
                                            smokers.push(cin);
                                        }
                                    }
                                    body.extend_from_slice(&b.to_cols_array());
                                    body.extend_from_slice(&tail);
                                    // B (driver off) too: carcull rewrites these
                                    // rows every frame, so the toggle's one write
                                    // to the driver meshes did nothing in replays
                                    // In the onboard view only the head goes.
                                    for (rows, hide) in [(&mut body_drv, !driver_on), (&mut body_head, !driver_on || hide_drv == Some(ci))] {
                                        if hide {
                                            rows.extend_from_slice(&[0.0f32; 20]);
                                        } else {
                                            rows.extend_from_slice(&b.to_cols_array());
                                            rows.extend_from_slice(&tail);
                                        }
                                    }
                                    for k in 0..4 {
                                        wheel[k].extend_from_slice(&wm[k].to_cols_array());
                                        wheel[k].extend_from_slice(&tail);
                                    }
                                }
                                for &gi in &slot_gpu[si].0 {
                                    let rows = if head_meshes.contains(&gi) { &body_head } else if driver_meshes.contains(&gi) { &body_drv } else { &body };
                                    carcull.put(gi, rows);
                                }
                                for k in 0..4 {
                                    for &gi in &slot_gpu[si].1[k] {
                                        carcull.put(gi, &wheel[k]);
                                    }
                                }
                            }
                            // world-space emitters; an empty list would mean
                            // "one car at the origin", so park one with no smoke
                            if smokers.is_empty() {
                                smokers.push(crate::particles::CarIn::at(glam::Mat4::IDENTITY, 0.0));
                            }
                            fxg.sim.cars = smokers;
                        }

                        // The driven car (trackdrive.rs): step the physics on
                        // the arrows, then write its body and wheel instances
                        // the same way a replay does.
                        if let Some(td) = opts.track_drive.as_mut() {
                            // the pit menu has the arrows while it is up
                            let menu_keys = opts.pits.as_ref().map_or(false, |p| p.menu_takes_arrows());
                            let k = |c: KeyCode| held.contains(&c)
                                && !(menu_keys && matches!(c, KeyCode::ArrowUp | KeyCode::ArrowDown | KeyCode::ArrowLeft | KeyCode::ArrowRight));
                            let wi = wheel.as_mut().and_then(|w| w.read());
                            let mut c = crate::trackdrive::Controls {
                                // EVOVIEW_AUTO_THROTTLE: flat out (capturing a launch)
                                throttle: if k(KeyCode::ArrowUp) || crate::envc::var_os("EVOVIEW_AUTO_THROTTLE").is_some() { 1.0 } else { 0.0 },
                                brake: if k(KeyCode::ArrowDown) { 1.0 } else { 0.0 },
                                steer: (k(KeyCode::ArrowLeft) as i32 - k(KeyCode::ArrowRight) as i32) as f32,
                                handbrake: k(KeyCode::Space),
                                analog: false,
                                ..Default::default()
                            };
                            // keyboard box: PageUp / PageDown shift, End starts
                            // (and AC1's X / Z)
                            let keys = [k(KeyCode::PageUp) || k(KeyCode::KeyX), k(KeyCode::PageDown) || k(KeyCode::KeyZ), k(KeyCode::End)];
                            c.shift_up = keys[0] && !kb_prev[0];
                            c.shift_down = keys[1] && !kb_prev[1];
                            // the starter is held, as the game's: its request
                            // repeats while the button is down and each keeps
                            // the starter in for 0.3 s (rigcar.rs `starter`) -
                            // a 15 N m starter needs ~0.8 s to catch
                            c.starter = keys[2];
                            kb_prev = keys;
                            // the track editor's test drive: the up arrow goes out of
                            // neutral by itself (its automatic does, see below)
                            if let Some(ed) = opts.edit.as_mut() {
                                ed.by_hand |= pad_drives || wi.as_ref().is_some_and(|w| w.throttle > 0.05 || w.brake > 0.05);
                                if let (true, Some((rc, _))) = (c.throttle > 0.0, td.rig.as_ref()) {
                                    c.shift_up |= rc.gear == 0 && rc.shift.is_none() && (rc.manual || !rc.assists.gear);
                                }
                            }
                            // a car with its own physics script (carscript.rs): T held
                            // is the afterburner, J the jump jacks: all four, with the
                            // left / right arrow that way, and - a wheel or a pad
                            // driving - with up / down the front or the rear
                            if td.rig.as_ref().is_some_and(|(rc, _)| rc.script.is_some()) {
                                c.script = crate::carscript::env_keys();
                                c.script.burner |= held.contains(&KeyCode::KeyT);
                                if held.contains(&KeyCode::KeyJ) {
                                    let free = wi.is_some() || pad_drives;
                                    let s = &mut c.script;
                                    (s.jack_left, s.jack_right) = (k(KeyCode::ArrowLeft), k(KeyCode::ArrowRight));
                                    (s.jack_front, s.jack_rear) = (free && k(KeyCode::ArrowUp), free && k(KeyCode::ArrowDown));
                                    s.jacks = !(s.jack_left || s.jack_right || s.jack_front || s.jack_rear);
                                }
                            }
                            if let Some(w) = wi {
                                c.steer = w.steer;
                                c.throttle = c.throttle.max(w.throttle);
                                c.brake = c.brake.max(w.brake);
                                c.analog = true;
                                c.clutch = w.clutch;
                                c.shift_up |= w.shift_up;
                                c.shift_down |= w.shift_down;
                                c.h_gear = w.h_gear;
                                c.starter |= w.starter;
                                c.wheel_deg = Some(w.steer * ffb_set.wheel_range * 0.5);
                                c.handbrake |= w.handbrake.map_or(false, |h| h > 0.5);
                                c.handbrake_v = w.handbrake.map(|h| if c.handbrake && h <= 0.5 { 1.0 } else { h });
                            }
                            // the ERS boost button (ERSData hasButtonOverride), held: N
                            if let Some(e) = td.rig.as_mut().and_then(|(rc, _)| rc.ers.as_mut()) {
                                e.button = held.contains(&KeyCode::KeyN);
                            }
                            // the gamepad (pad.rs): touched, it has the car until a
                            // driving key is pressed; its buttons work either way
                            let pit_menu = opts.pits.as_ref().map_or(false, |p| p.menu);
                            let mut pi = pad.as_mut().and_then(|p| p.read(dt, pit_menu || pause.open));
                            // Start: the pause menu; with it up the d-pad moves, A picks,
                            // B goes back (pad.rs puts them on its pit roles)
                            if let Some(g) = pi.as_mut() {
                                use crate::pause::Nav;
                                let mut navs = Vec::new();
                                if g.pit[1] {
                                    if pause.open { navs.push(Nav::Back) } else { pause.toggle() }
                                    g.pit[1] = false;
                                }
                                if pause.open {
                                    for (i, n) in [(2, Nav::Up), (3, Nav::Down), (4, Nav::Left(false)), (5, Nav::Right(false)), (6, Nav::Ok), (0, Nav::Back)] {
                                        if g.pit[i] {
                                            navs.push(n);
                                        }
                                    }
                                    if g.shift_up { navs.push(Nav::NextTab) }
                                    if g.shift_down { navs.push(Nav::PrevTab) }
                                    *g = crate::pad::PadInput::default();
                                }
                                for n in navs {
                                    if let Some(cmd) = pause.nav(n) {
                                        pause_pending.push(cmd);
                                    }
                                }
                            }
                            // the wheel's pit buttons move it as the d-pad does
                            if let Some(w) = wi.as_ref().filter(|_| pause.open) {
                                use crate::pause::Nav;
                                for (i, n) in [(2, Nav::Up), (3, Nav::Down), (4, Nav::Left(false)), (5, Nav::Right(false)), (6, Nav::Ok), (1, Nav::Back)] {
                                    if let Some(cmd) = w.pit[i].then(|| pause.nav(n)).flatten() {
                                        pause_pending.push(cmd);
                                    }
                                }
                            }
                            match pi.as_ref() {
                                Some(p) if p.touched => pad_drives = true,
                                Some(_) if c.throttle > 0.0 || c.brake > 0.0 || c.steer != 0.0 || c.handbrake => pad_drives = false,
                                Some(_) => {}
                                None => pad_drives = false,
                            }
                            if let Some(p) = pi.as_ref() {
                                if pad_drives {
                                    c.steer = p.steer;
                                    c.throttle = c.throttle.max(p.throttle);
                                    c.brake = c.brake.max(p.brake);
                                    c.analog = true;
                                    c.pad = true;
                                    c.handbrake |= p.handbrake;
                                }
                                c.shift_up |= p.shift_up;
                                c.shift_down |= p.shift_down;
                                c.starter |= p.starter;
                                if let Some((rc, _)) = td.rig.as_mut() {
                                    for (i, k) in crate::aids::Knob::ALL.iter().enumerate() {
                                        if p.aids[i] != 0 {
                                            aid_pop = crate::aids::press(rc, *k, p.aids[i], true).or(aid_pop);
                                        }
                                    }
                                }
                                // Y: the next camera (the C key)
                                if p.camera {
                                    let n = car_cams.len() + 3;
                                    cam_sel = (cam_sel + 1) % n;
                                    follow = if cam_sel == car_cams.len() + 2 {
                                        crate::camera::Follow::Free
                                    } else {
                                        crate::camera::Follow::Chase
                                    };
                                    println!("camera: {}", cam_name(cam_sel));
                                    title_at = 1e9;
                                }
                                // X: the light switch (the H key)
                                if p.lights {
                                    let n = crate::lights::STATE_NAMES.len() as u32;
                                    fxst.next_lights(n);
                                    materials.light_state = fxst.lights;
                                    println!("car lights: {}", crate::lights::STATE_NAMES[fxst.lights as usize]);
                                }
                                // Back: the leaderboard (Backspace)
                                if p.board {
                                    if let Some(l) = opts.laps.as_mut() {
                                        l.toggle_board();
                                    }
                                }
                            }
                            // The arrow keys through the same assist (padassist.rs):
                            // a key is a full stick, so the grip limit, the self-steer
                            // and the rear guard matter even more - on the scripted
                            // traces the old path spun 16 times out of 40, this none
                            // but the GT3's slide past its lock. The pedals keep
                            // their key ramps. Rigid-body car only.
                            if key_assist && !c.analog && td.rig.is_some() {
                                c.pad = true;
                            }
                            // cockpit aids from the wheel's buttons; the pit menu
                            // borrows the TC / ABS buttons while it is up (the
                            // game's own binds, wheel.rs GAME_ROLES)
                            if let (Some(w), Some((rc, _))) = (wi.as_ref(), td.rig.as_mut()) {
                                for (i, k) in crate::aids::Knob::ALL.iter().enumerate() {
                                    if menu_keys && matches!(k, crate::aids::Knob::Tc | crate::aids::Knob::Abs) {
                                        continue;
                                    }
                                    if w.aids[i] != 0 {
                                        aid_pop = crate::aids::press(rc, *k, w.aids[i], true).or(aid_pop);
                                    }
                                }
                            }
                            if let (Some(every), Some((rc, _))) = (crate::envc::var("EVOVIEW_AIDS_DEMO").ok().and_then(|v| v.parse::<f32>().ok()), td.rig.as_mut()) {
                                aid_demo.0 += dt;
                                if aid_demo.0 >= every {
                                    aid_demo.0 = 0.0;
                                    let k = crate::aids::Knob::ALL[aid_demo.1 % 3];
                                    aid_demo.1 += 1;
                                    aid_pop = crate::aids::press(rc, k, 1, false).or(aid_pop);
                                }
                            }
                            if let Some(p) = aid_pop.as_mut() {
                                p.age += dt;
                            }
                            if let Some(d) = opts.line_driver.as_mut() {
                                if opts.race.as_ref().map_or(false, |r| r.held()) {
                                    d.rest();
                                }
                                c = d.controls(td, dt);
                                c.script = crate::carscript::env_keys();
                            }
                            // EVOVIEW_HOLD=1: parked where it was put, on the
                            // handbrake (=2: on the foot brake, its lamps on;
                            // =0: on nothing), in
                            // neutral - a picture of a car standing at a known place
                            if let Ok(h) = crate::envc::var("EVOVIEW_HOLD") {
                                c = crate::trackdrive::Controls { handbrake: h == "1", brake: if h == "2" { 1.0 } else { 0.0 }, ..Default::default() };
                            }
                            // held on the grid until the lights go out
                            if let Some(r) = opts.race.as_ref() {
                                r.filter_player(&mut c, td.speed_kmh());
                            }
                            pedals = (c.throttle, c.brake, c.clutch, c.handbrake_v.unwrap_or(if c.handbrake { 1.0 } else { 0.0 }));
                            // the pit buttons, the crew's hold and the limiter
                            if let Some(p) = opts.pits.as_mut() {
                                if let Some(w) = wi.as_ref().filter(|_| !pause.open) {
                                    p.wheel(w.pit, td);
                                }
                                if let Some(g) = pi.as_ref() {
                                    p.wheel(g.pit, td);
                                }
                                p.filter(&mut c, td);
                            }
                            // the menu up: offline the world waits; online the car
                            // is held on its brakes
                            if pause.open {
                                c.throttle = 0.0;
                                c.brake = 1.0;
                                c.steer = 0.0;
                                c.handbrake = true;
                            }
                            drop(seg.replace(crate::bench::cpu("h2 sim")));
                            let _t = crate::bench::cpu("car physics");
                            // (the traffic round it too)
                            td.ground.ahead(td.pos, 9);
                            if !pause.freezes() {
                                td.step(&c, dt);
                            }
                            // the pad's motors: tyre slip, kerbs, bumps, ABS (pad.rs)
                            if let Some(p) = pad.as_mut() {
                                pad_t += dt as f64;
                                let (lo, hi) = match td.rig.as_ref() {
                                    Some((rc, _)) if pad_drives => crate::pad::rumble(&rc.fx_in, p.rumble, pad_t),
                                    _ => (0.0, 0.0),
                                };
                                // and a knock from another player's car (last frame's)
                                let j = mp_collide.jolt;
                                p.vibrate(lo.max(j), hi.max(j * 0.6));
                            }
                            if let (Some(p), false) = (opts.pits.as_mut(), pause.freezes()) {
                                p.update(td, dt);
                            }
                            if let (Some(l), false) = (opts.laps.as_mut(), pause.freezes()) {
                                let in_pit = opts.pits.as_ref().map_or(false, |p| p.in_lane);
                                let lap0 = l.timer.lap_no();
                                l.step(td, in_pit, dt);
                                // the ERS's per-lap energy limits start again
                                if l.timer.lap_no() != lap0 {
                                    if let Some(e) = td.rig.as_mut().and_then(|(rc, _)| rc.ers.as_mut()) {
                                        e.new_lap();
                                    }
                                }
                            }
                            // free-roam traffic: its step, then each vehicle part's rows
                            if let Some(tr) = traffic.as_mut() {
                                let _t = crate::bench::cpu("traffic");
                                if !pause.freezes() {
                                    // the hour and weekday of the drive's clock pick
                                    // how many cars and which (the day / week curves)
                                    let ck = crate::sky::clock();
                                    tr.hour = (ck.minutes / 60.0).rem_euclid(24.0) as f32;
                                    tr.weekday = ck.weekday_mon0();
                                    tr.night = if crate::sky::active() { crate::sky::now().night } else { 0.0 };
                                    if traffic_hour_logged != Some((tr.hour as u32, tr.weekday)) {
                                        traffic_hour_logged = Some((tr.hour as u32, tr.weekday));
                                        println!("traffic: {:.1} h, weekday {} (0 = Monday): density {:.2}", tr.hour, tr.weekday, tr.density());
                                    }
                                    // EVOVIEW_TRAFFIC_RAM="secs,behind_m,closing_kmh":
                                    // once, put the player behind the nearest moving
                                    // traffic car, rolling into it (a scripted crash)
                                    if let (false, Ok(v)) = (traffic_rammed, crate::envc::var("EVOVIEW_TRAFFIC_RAM")) {
                                        let n: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                                        if traffic_t >= n.first().copied().unwrap_or(1.0) {
                                            traffic_rammed = true;
                                            let behind = n.get(1).copied().unwrap_or(25.0);
                                            if let Some((p, d, id, v)) = tr.ram_spot(td.pos, behind) {
                                                if td.place_from(p, d.x.atan2(d.z), 1.0) {
                                                    let vp = v + n.get(2).copied().unwrap_or(30.0) / 3.6;
                                                    td.roll(vp);
                                                    println!("TRAFFIC RAM t {traffic_t:.2}: player {behind:.0} m behind car {id} ({:.0} km/h) at {:.0} km/h", v * 3.6, vp * 3.6);
                                                }
                                            }
                                        }
                                    }
                                    let pl = traffic_player(td);
                                    tr.step(dt, td.pos, Some(&pl), Some(&td.ground));
                                    // the player's car against the traffic (traffic.rs
                                    // collide): pushed out, speed traded, a yaw kick
                                    // (none while we are a ghost after a reset:
                                    // carreset::ResetGhost)
                                    if td.reset_ghost.on() {
                                        if tr.player_depth(&pl) > 0.0 {
                                            td.reset_ghost.overlapping();
                                        }
                                    } else if let Some(pu) = tr.collide(&pl, traffic_t) {
                                        td.nudge(pu.dp, pu.dv, pu.dr);
                                        // a traffic car is a prop: the speed change ~ 1.1 x closing
                                        td.impact(td.pos + pu.dp.normalize_or_zero() * -1.0, pu.dv, pu.dv.length() * 3.6 / 1.1);
                                    }
                                    // after a scripted ram: the player's speed and
                                    // any overlap left, every 0.25 s for 4 s
                                    if traffic_rammed && traffic_ram_log < 16 && crate::envc::var_os("EVOVIEW_TRAFFIC_LOG").is_some() {
                                        traffic_ram_dt += dt;
                                        if traffic_ram_dt >= 0.25 {
                                            traffic_ram_dt = 0.0;
                                            traffic_ram_log += 1;
                                            println!("TRAFFIC RAMLOG t {traffic_t:.2}: player {:.1} km/h yaw rate {:+.2} rad/s, overlap {:.3} m",
                                                     td.vel().length() * 3.6, td.yaw_rate(), tr.player_depth(&traffic_player(td)));
                                        }
                                    }
                                    traffic_t += dt;
                                }
                                // (and the same cars' rows last frame for the motion
                                // vectors: a car new this frame stands still)
                                for &(vt, part, gi) in &traffic_gi {
                                    let cap = (meshes[gi].instances.size() / 80) as usize;
                                    let mut rows: Vec<f32> = Vec::new();
                                    let mut prev: Vec<f32> = Vec::new();
                                    for c in tr.cars.iter().filter(|c| c.vt == vt).take(cap) {
                                        let m = if part == 0 { c.body } else { c.wheels[part - 1] };
                                        rows.extend_from_slice(&m.to_cols_array());
                                        // the body colour (track.wgsl vs_main): z 1 + r,
                                        // w g and b in 12 bits each
                                        let tint = c.color.map_or([0.0; 2], |[r, g, b]| {
                                            let q = |x: f32| (x.clamp(0.0, 1.0) * 4095.0).round();
                                            [1.0 + r.clamp(0.0, 1.0), q(g) * 4096.0 + q(b)]
                                        });
                                        // x: minus the lamps lit (traffic.rs LAMP_*;
                                        // negative, so never a facing card's code)
                                        rows.extend_from_slice(&[-(c.lights as f32), 0.0, tint[0], tint[1]]);
                                        let pm = traffic_prev.get(&c.id).map_or(m, |p| p[part]);
                                        prev.extend_from_slice(&pm.to_cols_array());
                                        prev.extend_from_slice(&[0.0; 4]);
                                    }
                                    if !rows.is_empty() {
                                        queue.write_buffer(&meshes[gi].instances, 0, bytemuck::cast_slice(&rows));
                                        if let Some(mo) = motion.as_mut() {
                                            mo.set_prev(&device, &queue, &meshes, gi, &prev);
                                        }
                                    }
                                    meshes[gi].instance_count = (rows.len() / 20) as u32;
                                }
                                // its headlight beams on the road (track.wgsl
                                // beam_light), EVOVIEW_TRAFFIC_BEAM = strength
                                {
                                    let k = crate::envc::var("EVOVIEW_TRAFFIC_BEAM").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0f32);
                                    let mut b = crate::track::BEAMS.lock().unwrap();
                                    tr.beams(td.pos, k, &mut b[crate::track::PLAYER_BEAMS..]);
                                }
                                traffic_prev.clear();
                                traffic_prev.extend(tr.cars.iter().map(|c| (c.id, [c.body, c.wheels[0], c.wheels[1], c.wheels[2], c.wheels[3]])));
                            }
                            // the AI cars' tyre smoke / spray / backfires (particles.rs),
                            // after the player's in the emitter list
                            let mut ai_smokers: Vec<crate::particles::CarIn> = Vec::new();
                            // the opponents drive, then every car's contacts
                            // (the player's car can be pushed here)
                            if let Some(r) = opts.race.as_mut() {
                                // online: send ours, place the others (unused slots
                                // parked far below the track)
                                if let Some(m) = opts.mp.as_ref() {
                                    // late joiners: queue their cars, and put each
                                    // one that has loaded into the scene (its own
                                    // materials and meshes appended, a new slot)
                                    for job in m.new_cars() {
                                        net_job_tx.send(job).ok();
                                    }
                                    // one joiner a frame: each append is tens of ms
                                    // (EVOVIEW_JOIN_ONE=0: every one that is ready)
                                    let join_n = if crate::envc::var("EVOVIEW_JOIN_ONE").map_or(true, |v| v != "0") { 1 } else { usize::MAX };
                                    for (n, model, gen, res) in std::iter::from_fn(|| net_done_rx.try_recv().ok()).take(join_n) {
                                        // the number's car changed while this one loaded: not
                                        // its car any more (the current one is asked for anew)
                                        if !m.is_current(n, gen) {
                                            println!("mp: car #{n} ({model}) is stale (its car changed while loading), dropped");
                                            continue;
                                        }
                                        let (mini, slot, packed, built) = match res {
                                            Ok(x) => x,
                                            Err(e) => {
                                                eprintln!("mp: car #{n}: {e}");
                                                m.load_failed(n, gen);
                                                continue;
                                            }
                                        };
                                        let t0 = std::time::Instant::now();
                                        let t_mats = crate::bench::cpu("join mats");
                                        let on_worker = built.is_some();
                                        let mut mm = match built {
                                            Some(m) => m,
                                            None => {
                                                let prev = std::mem::take(&mut materials.textures);
                                                Materials::build_reusing(&device, &queue, &mini, prev)
                                            }
                                        };
                                        mm.set_light_state(&queue, materials.light_state);
                                        drop(t_mats);
                                        let t_scene = crate::bench::cpu("join scene");
                                        let mut nmeshes = match packed {
                                            Some(mut g) => {
                                                resolve_materials(&mini, &mut g, &mm);
                                                g
                                            }
                                            None => build_scene(&device, &mini, Some(&mm)).0,
                                        };
                                        drop(t_scene);
                                        // (built on the worker: its cache is the scene's own map)
                                        if !on_worker {
                                            materials.textures = std::mem::take(&mut mm.textures);
                                        }
                                        let off = materials.append(mm);
                                        let base = meshes.len();
                                        let mut to_gpu = vec![usize::MAX; mini.meshes.len()];
                                        for (k, g) in nmeshes.iter_mut().enumerate() {
                                            if let Some(t) = to_gpu.get_mut(g.src) {
                                                *t = base + k;
                                            }
                                            g.src = usize::MAX;
                                            for d in g.draws.iter_mut() {
                                                d.2 += off;
                                            }
                                        }
                                        let map = |v: &Vec<usize>| -> Vec<usize> {
                                            v.iter().filter_map(|&si| to_gpu.get(si).copied()).filter(|&gi| gi != usize::MAX).collect()
                                        };
                                        let body = map(&slot.meshes);
                                        slot_contact.push(slot.contact.iter()
                                            .filter_map(|&(si, y)| to_gpu.get(si).filter(|&&g| g != usize::MAX).map(|&g| (g, y))).collect());
                                        for &si in &slot.meshes {
                                            let name = mini.meshes.get(si).map_or(String::new(), |m| m.name.to_lowercase());
                                            if let Some(&gi) = to_gpu.get(si).filter(|&&g| g != usize::MAX) {
                                                if ["interior", "steer", "_net", "cable", "belt"].iter().any(|k| name.contains(k))
                                                    || name.starts_with("driver:") || name.starts_with("part_") {
                                                    carcull.set_detail(gi, crate::carcull::Detail::Near);
                                                }
                                            }
                                        }
                                        slot_gpu.push((body, [map(&slot.wheels[0]), map(&slot.wheels[1]), map(&slot.wheels[2]), map(&slot.wheels[3])]));
                                        meshes.extend(nmeshes);
                                        for &(b, d, l) in &slot.lods {
                                            if let (Some(&gb), Some(&gl)) = (to_gpu.get(b), to_gpu.get(l)) {
                                                if gb != usize::MAX && gl != usize::MAX {
                                                    carcull.add_lod(&mut meshes, gb, d, gl);
                                                }
                                            }
                                        }
                                        opts.ai_slots.push(slot.clone());
                                        let si = opts.ai_slots.len();
                                        let car_td = crate::trackdrive::TrackDrive::with_model(td.ground.clone(), slot, None, false, false);
                                        r.add_net(car_td, si, 0);
                                        m.add_ai(&model, n, gen);
                                        shadow_invalid = true;
                                        println!("mp: car #{n} ({model}) joined the scene in {:.0} ms", t0.elapsed().as_secs_f32() * 1000.0);
                                    }
                                    m.set_me(td.net_state());
                                    // the aids in use, as the game reports its own (mp.rs
                                    // assists_bytes): the rig car's box and clutch help,
                                    // the pad's steering assist; the simple drive model
                                    // is an automatic
                                    {
                                        let rc = td.rig.as_ref().map(|(rc, _)| rc);
                                        let steer = if pad.is_some() && crate::envc::var("EVOVIEW_PAD_ASSIST").map_or(true, |v| v != "0") { 1.0 } else { 0.0 };
                                        m.set_assists(crate::mp::Assists {
                                            auto_gear: rc.map_or(true, |rc| (rc.auto_box || rc.assists.gear) && !rc.manual),
                                            auto_blip: rc.map_or(true, |rc| rc.assists.blip),
                                            auto_clutch: rc.map_or(true, |rc| rc.assists.clutch_changes),
                                            auto_clutch_on_start: rc.map_or(true, |rc| rc.assists.clutch_start),
                                            auto_steer: steer,
                                        });
                                    }
                                    let placed = m.placed();
                                    if crate::envc::var_os("EVOVIEW_MP_LOG").is_some() {
                                        static LAST: std::sync::Mutex<Option<std::time::Instant>> = std::sync::Mutex::new(None);
                                        let mut l = LAST.lock().unwrap();
                                        if l.map_or(true, |t| t.elapsed().as_secs_f32() > 5.0) {
                                            *l = Some(std::time::Instant::now());
                                            let on: Vec<String> = placed.iter().enumerate().filter_map(|(k, x)| x.map(|x| {
                                                format!("{k}:{:?}@{:.0},{:.0}", m.who(k).map(|w| w.0), x.state.pos.x, x.state.pos.z)
                                            })).collect();
                                            println!("mp placed ({} of {}): {}", on.len(), placed.len(), on.join(" "));
                                        }
                                    }
                                    // EVOVIEW_MP_TRACE=1: the first other car as drawn, every frame
                                    if crate::envc::var_os("EVOVIEW_MP_TRACE").is_some() {
                                        if let Some(x) = placed.iter().flatten().next() {
                                            println!("MPTRACE {:.4} {:.3} {:.3} {:.3}", crate::render::trace_clock(), x.state.pos.x, x.state.pos.z, x.at.elapsed().as_secs_f32());
                                        }
                                    }
                                    for (k, a) in r.ai.iter_mut().enumerate() {
                                        match placed.get(k).copied().flatten() {
                                            Some(x) => a.td.set_net(&x.state, x.at.elapsed().as_secs_f32(), dt),
                                            None => a.td.pos = glam::Vec3::new(0.0, -5000.0, 0.0),
                                        }
                                    }
                                    // our car against the others where they are now
                                    {
                                        let others: Vec<&crate::trackdrive::TrackDrive> = r.ai.iter().map(|a| &a.td).collect();
                                        let lane = opts.pits.as_ref().and_then(|p| p.lane.as_ref());
                                        mp_collide.frame(m, td, &others, lane, dt);
                                    }
                                    // the session's time of day (its start + elapsed x its
                                    // multiplier), whenever it has moved a minute
                                    if let Some((mins, (y, mo, d))) = m.game_time() {
                                        let mut c = crate::sky::clock();
                                        if (c.minutes - mins).abs() > 1.0 || (c.year, c.month, c.day) != (y, mo, d) {
                                            c.minutes = mins;
                                            (c.year, c.month, c.day) = (y, mo, d);
                                            crate::sky::set(c);
                                            crate::sky::activate();
                                        }
                                    }
                                    // an evonet server's sessions: the grid, the lights,
                                    // the race's laps and results (netrace.rs)
                                    {
                                        let grid: &[crate::pits::Spot] = opts.pits.as_ref().and_then(|p| p.lane.as_ref()).map_or(&[], |l| l.grid.as_slice());
                                        net_race.frame(m, r, td, opts.laps.as_mut(), grid);
                                    }
                                }
                                // their wakes thin our air (the game's slipstream,
                                // FUN_1423f9390): AI and online cars alike
                                td.set_wakes(r.ai.iter().filter(|a| a.td.pos.y > -1000.0).map(|a| a.td.wake()).collect());
                                if !pause.freezes() {
                                    r.step(td, dt);
                                }
                                let _ai_rows = crate::bench::cpu("ai laps + rows");
                                // their laps, and the board in race order
                                if let Some(l) = opts.laps.as_mut() {
                                    l.step_ai(&r.ai.iter().map(|a| &a.td).collect::<Vec<_>>(), dt);
                                    // a standing start: lap 1 runs from the lights
                                    if r.just_started() && r.start == crate::race::Start::Standing {
                                        l.race_start();
                                    }
                                    l.others = l.race_rows(&r.race_order(), |k| r.name(k).to_string(), |k| r.done(k));
                                    // over a stage's finish: the results stay up
                                    // (the leaderboard's key takes them away)
                                    if r.done(0).is_some() && !std::mem::replace(&mut l.result, true) {
                                        l.board_on = true;
                                    }
                                }
                                // each AI slot's instances: body, then wheels
                                let mut rows: Vec<(Vec<f32>, [Vec<f32>; 4])> = opts.ai_slots.iter()
                                    .map(|s| (vec![0.0; s.cars.len() * 20], std::array::from_fn(|_| vec![0.0; s.cars.len() * 20])))
                                    .collect();
                                let put = |v: &mut Vec<f32>, i: usize, m: glam::Mat4| {
                                    if let Some(o) = v.get_mut(i * 20..i * 20 + 16) {
                                        o.copy_from_slice(&m.to_cols_array());
                                    }
                                };
                                // (their contact shadows on the road under them)
                                let mut road: Vec<Vec<f32>> = rows.iter().map(|(b, _)| vec![0.0; b.len()]).collect();
                                for a in &r.ai {
                                    let Some((b, w)) = rows.get_mut(a.slot - 1) else { continue };
                                    let (bm, wm) = a.td.matrices();
                                    put(b, a.inst, bm);
                                    put(&mut road[a.slot - 1], a.inst, a.td.on_road());
                                    // facing.z: an AI car and its brake pedal (its brake lamps)
                                    if let Some(f) = b.get_mut(a.inst * 20 + 18) {
                                        *f = 1.0 + a.brake().clamp(0.0, 1.0);
                                    }
                                    // EVOVIEW_AI_FX_LOG=1: each AI's effect inputs a frame
                                    if crate::envc::var_os("EVOVIEW_AI_FX_LOG").is_some() {
                                        println!("AIFX t {:6.2} {:13} brk {:.2} smoke {:.2} {:5.0} km/h {:5.1} m", r.t, a.name, a.brake(), a.smoke,
                                                 a.td.speed_kmh(), a.td.pos.distance(cut_prev.map_or(td.pos, |c| c.0)));
                                    }
                                    for k in 0..4 {
                                        put(&mut w[k], a.inst, wm[k]);
                                    }
                                    // its tyres flexed from its rig (tyreflex.rs): each
                                    // wheel instance's facing z / w = -1 - its corner's V,
                                    // and L (negative z: still no AI lamp state for the
                                    // rim and disc meshes on the same instance)
                                    if a.td.flex_drawn() {
                                        let vl = crate::tyreflex::corner_values(&a.td, flex_scales);
                                        for k in 0..4 {
                                            let (v, l) = vl[crate::wheeldraw::RIG_OF[k]].unwrap_or((0.0, 0.0));
                                            if let Some(o) = w[k].get_mut(a.inst * 20 + 18..a.inst * 20 + 20) {
                                                o.copy_from_slice(&[-1.0 - v, l]);
                                            }
                                        }
                                    }
                                }
                                // the near cars' rows, packed first, for the detail meshes
                                let near_eye = cut_prev.map_or(td.pos, |c| c.0);
                                // emitters: every AI keeps its place in the list (the
                                // sim's per-car carry and backfire state), but only those
                                // within EVOVIEW_AI_SMOKE_M of the camera emit (0 = none)
                                // and at most EVOVIEW_AI_SMOKE_N of them, the nearest (4)
                                let smoke_m = crate::envc::var("EVOVIEW_AI_SMOKE_M").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(150.0);
                                let smoke_n = crate::envc::var("EVOVIEW_AI_SMOKE_N").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(4);
                                let mut near: Vec<(f32, usize)> = r.ai.iter().enumerate()
                                    .map(|(k, a)| (a.td.pos.distance(near_eye), k)).filter(|d| d.0 < smoke_m).collect();
                                near.sort_by(|a, b| a.0.total_cmp(&b.0));
                                near.truncate(smoke_n);
                                for (k, a) in r.ai.iter().enumerate() {
                                    let (bm, wm) = a.td.matrices();
                                    let mut c = crate::particles::CarIn::at(bm, 0.0);
                                    if near.iter().any(|n| n.1 == k) {
                                        let f = a.td.sound_feed(false);
                                        c.smoke = a.smoke;
                                        c.throttle = f.throttle;
                                        c.rpm = f.rpm;
                                        c.wet = fxst.wet;
                                        c.vel = a.td.vel();
                                        (c.dist, c.other) = (a.td.pos.distance(near_eye), true);
                                        let inv = bm.inverse();
                                        for (k, m) in wm.iter().enumerate() {
                                            c.wheels[k].0 = inv.transform_point3(m.w_axis.truncate()).into();
                                        }
                                    }
                                    ai_smokers.push(c);
                                }
                                // EVOVIEW_AI_DRAW=0: the AI drive but are not drawn (their GPU cost, A/B)
                                if crate::envc::var("EVOVIEW_AI_DRAW").map_or(false, |v| v == "0") {
                                    for (b, w) in slot_gpu.iter().skip(1) {
                                        for &gi in b.iter().chain(w.iter().flatten()) {
                                            meshes[gi].instance_count = 0;
                                        }
                                    }
                                    rows.clear();
                                }
                                // a look none of whose cars is on track within
                                // EVOVIEW_AI_DRAW_M (1500 m) of the camera is not drawn at
                                // all (online: 30 looks, most players km away round the
                                // Nordschleife, the spares parked - 58 ms of draw calls)
                                let draw_m = crate::envc::var("EVOVIEW_AI_DRAW_M").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1500.0);
                                let mut active = vec![false; rows.len()];
                                for a in &r.ai {
                                    if a.td.pos.y > -1000.0 && a.td.pos.distance(near_eye) < draw_m {
                                        if let Some(x) = active.get_mut(a.slot - 1) {
                                            *x = true;
                                        }
                                    }
                                }
                                for (si, (b, w)) in rows.iter().enumerate() {
                                    let Some((gb, gw)) = slot_gpu.get(si + 1) else { continue };
                                    if !active[si] {
                                        for &gi in gb.iter().chain(gw.iter().flatten()) {
                                            meshes[gi].instance_count = 0;
                                        }
                                        continue;
                                    }
                                    // (the cabin meshes only near the camera: carcull.rs)
                                    for &gi in gb {
                                        carcull.put(gi, b);
                                    }
                                    for &(gi, y) in slot_contact.get(si + 1).into_iter().flatten() {
                                        carcull.put(gi, &on_road_rows(&road[si], y));
                                    }
                                    for k in 0..4 {
                                        for &gi in &gw[k] {
                                            carcull.put(gi, &w[k]);
                                        }
                                    }
                                }
                                // the parts their wings move, each on its body's
                                // rows turned by its own bone (AC1 cars: the flap
                                // of an open DRS, a rear wing up as an air brake)
                                if !slot_parts.is_empty() {
                                    ai_wings.resize(r.ai.len(), Vec::new());
                                    let mut part_rows: Vec<Option<Vec<f32>>> = slot_parts.iter()
                                        .map(|&(s, _, _)| (active[s] && !rows[s].0.is_empty()).then(|| rows[s].0.clone())).collect();
                                    for (a, open) in r.ai.iter().zip(ai_wings.iter_mut()) {
                                        let Some(slot) = opts.ai_slots.get(a.slot - 1).filter(|_| active[a.slot - 1]) else { continue };
                                        let Some(rig) = slot.part_rig.as_ref().and_then(|s| s.rig.as_deref()) else { continue };
                                        rig.step_wings(open, &a.td.wings_now().1, dt);
                                        let bones: Vec<usize> = slot.parts.iter().map(|p| p.0).collect();
                                        let pose = rig.wing_pose(open, &bones);
                                        let bm = a.td.matrices().0;
                                        for (&(s, k, _), v) in slot_parts.iter().zip(part_rows.iter_mut()) {
                                            if let Some(v) = v.as_mut().filter(|_| s + 1 == a.slot) {
                                                put(v, a.inst, bm * pose[k]);
                                            }
                                        }
                                    }
                                    for ((_, _, gis), v) in slot_parts.iter().zip(&part_rows) {
                                        if let Some(v) = v {
                                            gis.iter().for_each(|&gi| carcull.put(gi, v));
                                        }
                                    }
                                }
                            }
                            if let Some(w) = wheel.as_mut() {
                                ffb.fx = td.rig.as_ref().map_or(0.0, |(rc, _)| rc.ffb_fx.offset(&ffb_set));
                                if td.placed != ffb_placed {
                                    ffb_placed = td.placed;
                                    ffb.start_fade_in(&ffb_set);
                                }
                                let mut o = ffb.step(&ffb_set, &td.ffb_in(), dt);
                                // the rack's stop: the car's lock in wheel degrees
                                if let (Some((rc, _)), Some(wd)) = (td.rig.as_ref(), c.wheel_deg) {
                                    let stop = rc.max_steer.to_degrees() * rc.steer_ratio;
                                    let x = wd / stop.max(1.0);
                                    let rate = (x - ffb.lock_prev) / dt.max(1e-4);
                                    ffb.lock_prev = x;
                                    // the game adds the stop to the car's force before
                                    // InputManager::setFF's ffb_gain (updateFFB 0x14246f6f0)
                                    // (and fades in with it after a reset)
                                    o.force = crate::ffb::with_stop(&ffb_set, &o, crate::ffb::soft_lock(wd, stop, rate), ffb.fade_k);
                                }
                                w.send(o.force, o.damper);
                            }
                            let (mut b, mut wm) = td.matrices();
                            if drive_mode == 4 {
                                // the rig leans the hull and turns / spins the
                                // wheel bones; everything rides the flat body
                                b = td.body_flat();
                                wm = [b; 4];
                            }
                            // the tyre smoke comes off this car, in the world
                            let mut cin = crate::particles::CarIn::at(b, fxst.smoke);
                            for w in cin.wheels.iter_mut() {
                                w.2 = fxst.dust;
                            }
                            cin.throttle = fxst.throttle;
                            cin.rpm = fxst.rpm;
                            cin.wet = fxst.wet;
                            // ⚠ without these the speed-gated effects (tyre and
                            // body spray, the dust kick) read a car at rest
                            cin.vel = b.transform_vector3(Vec3::Z).normalize_or_zero() * (td.speed_kmh() / 3.6);
                            let inv = b.inverse();
                            for (k, m) in wm.iter().enumerate() {
                                cin.wheels[k].0 = inv.transform_point3(m.w_axis.truncate()).into();
                            }
                            // a scripted car's jet: its graphics script says what of
                            // it is seen and heard this frame (carfx.rs)
                            // (paused, it stands as it was)
                            if !pause.freezes() {
                                fxg.sim.jets.clear();
                                jet_light = None;
                            }
                            if let (Some(g), Some((rc, _)), false) = (car_gfx.as_mut(), td.rig.as_ref(), pause.freezes()) {
                                let _t = crate::bench::cpu("car fx script");
                                let (off, steers, inputs) = rc.script.as_ref().map_or(([0.0; 3], false, [0.0; 24]), |s| (s.offset(), s.steers(), s.push.inputs));
                                let st = rc.csp_state(off, steers, None);
                                match g.step(&st, &inputs, &rc.script_keys, fxst.lights > 1, dt) {
                                    Ok(()) => {
                                        fxg.sim.jets = g.jets(b, st.v_local);
                                        jet_light = crate::particles::jets_light(&fxg.sim.jets);
                                        let m = b * g.turn();
                                        fxg.sim.script_smoke = g.frame.smokes.iter().map(|s| (s.def,
                                            m.transform_point3(Vec3::from(s.pos) - Vec3::from(st.v_local) * 0.01),
                                            m.transform_vector3(s.vel.into()).clamp_length_max(30.0), s.amount)).collect();
                                    }
                                    Err(e) => {
                                        println!("car graphics script stopped: {e} - the car goes on without it");
                                        car_gfx = None;
                                    }
                                }
                            }
                            if let (Some(b2), Some((rc, _)), false) = (car_flames.as_mut(), td.rig.as_ref(), pause.freezes()) {
                                let lim = rc.limiter_rpm();
                                if let Some(t) = flame_test.as_mut() {
                                    *t += dt;
                                    if *t > 1.0 {
                                        *t = 0.0;
                                        b2.full();
                                    }
                                }
                                b2.step(&crate::ac1::flames::Drive { gas: rc.thr, rpm: rc.rpm, gear: rc.gear, limiter: lim > 0.0 && rc.rpm >= lim - 1.0, boost: rc.turbo_boost }, dt);
                                fxg.sim.sprites = b2.sprites(b);
                                if jet_light.is_none() || car_gfx.is_none() {
                                    jet_light = crate::particles::sprites_light(&fxg.sim.sprites);
                                }
                            }
                            fxg.sim.cars = vec![cin];
                            fxg.sim.cars.extend(ai_smokers);
                            let row = |m: glam::Mat4| -> Vec<f32> {
                                let mut v = m.to_cols_array().to_vec();
                                v.extend_from_slice(&[0.0f32; 4]);
                                v
                            };
                            if let Some((body, wheels)) = slot_gpu.first() {
                                let br = row(b);
                                // the driver's head stays hidden in the cockpit views
                                // ⚠ not while watching another player (Numpad
                                // 4/6): the view is a chase on them, and our
                                // car, when in sight, needs its driver
                                let watching = view_ai.and_then(|k| opts.race.as_ref().and_then(|r| r.ai.get(k)))
                                    .map_or(false, |a| a.td.pos.y > -1000.0);
                                let free = follow == crate::camera::Follow::Free;
                                let through = if free {
                                    fly.as_ref().and_then(|f| crate::probe::flies_as(&car_cams, td.matrices().0, f.pos))
                                } else {
                                    car_cams.get(cam_sel).filter(|_| !watching)
                                };
                                dash_cam = through.is_some_and(|c| c.mode == 4);
                                // ⚠ not from a free camera in the car: the game's
                                // photos from the back seats have the head in them,
                                // even from 10 cm away
                                let inside = through.is_some_and(|c| c.mode == 1 || c.mode == 4);
                                let zero = vec![0.0f32; 20];
                                for &gi in body {
                                    let hide = ((!driver_on || dash_cam) && driver_meshes.contains(&gi)) || (inside && head_meshes.contains(&gi));
                                    queue.write_buffer(&meshes[gi].instances, 0,
                                        bytemuck::cast_slice(if hide { &zero } else { &br }));
                                }
                                let road = row(td.on_road());
                                for &(gi, y) in slot_contact.first().into_iter().flatten() {
                                    queue.write_buffer(&meshes[gi].instances, 0, bytemuck::cast_slice(&on_road_rows(&road, y)));
                                }
                                for k in 0..4 {
                                    let wr = row(wm[k]);
                                    for &gi in &wheels[k] {
                                        queue.write_buffer(&meshes[gi].instances, 0, bytemuck::cast_slice(&wr));
                                    }
                                }
                            }
                            title_at += dt;
                            if title_at > 0.2 {
                                title_at = 0.0;
                                let g = match td.gear { 0 => "N".to_string(), g if g < 0 => "R".to_string(), g => g.to_string() };
                                let warn = td.rig.as_ref().map_or(String::new(), |(rc, _)| {
                                    if !rc.running { " · STALLED (End / starter)".into() } else if rc.missed { " · gear not in - clutch!".into() } else { String::new() }
                                });
                                window.set_title(&format!("{} · {:.0} km/h · gear {g} · {:.0} rpm · {}{warn}",
                                    opts.title, td.speed_kmh(), td.rpm, follow.name()));
                            }
                        }

                        // Drive each animation toward open or closed, and let
                        // , and . scrub the selected one by hand.
                        if let Some(skel) = skeleton.as_ref() {
                            let scrub = if held.contains(&KeyCode::Comma) {
                                -1.0
                            } else if held.contains(&KeyCode::Period) {
                                1.0
                            } else {
                                0.0
                            };
                            for (i, st) in anim_state.iter_mut().enumerate() {
                                if scrub != 0.0 && i == selected {
                                    st.t = (st.t + scrub * dt).clamp(0.0, st.len);
                                    st.open = st.t > st.len * 0.5;
                                    continue;
                                }
                                let target = if st.open { st.len } else { 0.0 };
                                let step = dt.min(0.05);
                                if st.t < target {
                                    st.t = (st.t + step).min(target);
                                } else if st.t > target {
                                    st.t = (st.t - step).max(target);
                                }
                            }
                            let playing: Vec<(&crate::load::Animation, f32)> = anim_state
                                .iter()
                                .enumerate()
                                .filter(|(_, st)| st.t > 0.0001)
                                .map(|(i, st)| (&animations[i], st.t))
                                .collect();
                            let driven = match (drive.as_mut(), skel.rig.as_deref()) {
                                (Some(d), Some(rig)) if drive_mode == 4 => {
                                    if let Some(td) = opts.track_drive.as_ref() {
                                        // headlights come on at dusk and go off
                                        // at dawn; H still overrides in between
                                        let night = crate::sky::now().night > 0.5;
                                        if night != was_night {
                                            was_night = night;
                                            if crate::envc::var_os("EVOVIEW_LIGHTS").is_none() {
                                                fxst.lights = if night { 2 } else { 0 };
                                            }
                                            materials.light_state = fxst.lights;
                                        }
                                        fxst.night = night;
                                        d.cs.lights = fxst.lights.min(3) as u8;
                                        // ⚠ the indicators were not handed on:
                                        // none ever blinked while driving
                                        d.cs.indicator = fxst.indicator_code();
                                        let hb = held.contains(&KeyCode::ControlLeft) || held.contains(&KeyCode::ControlRight);
                                        d.follow(rig, &td.rig_feed(), hb, dt);
                                        let (drs, wings) = td.wings_now();
                                        d.drs = drs;
                                        rig.step_wings(&mut d.open, &wings, dt);
                                        if crate::envc::var_os("EVOVIEW_ATTITUDE_LOG").is_some() {
                                            let (p, r) = d.attitude_deg();
                                            eprintln!("attitude pitch {p:6.2} roll {r:6.2} a_long {:6.2} kmh {:5.1}", td.rig_feed().a_long, td.speed_kmh());
                                        }
                                    }
                                    let mut inp = d.inputs(rig);
                                    inp.no_wheel = dash_cam;
                                    // the wheels where the physics has them
                                    // (wheeldraw.rs; EVOVIEW_WHEEL_DRAW_COSMETIC=1:
                                    // the cosmetic travel / steer model)
                                    if let Some(td) = opts.track_drive.as_ref() {
                                        crate::wheeldraw::apply(&mut inp, rig, td, td.body_flat());
                                        // EVOVIEW_RENDER_WHEEL_LOG=1 (diagnostic): each tyre's lowest
                                        // vertex as the GPU skins it (this frame's bones) over the
                                        // road under it - the skeleton's own check; wheeldraw's
                                        // WHEELGROUND checks the rig's frames, not the bone tree
                                        // (the 312T's rear wheels hung beside their hubs)
                                        if crate::envc::var_os("EVOVIEW_RENDER_WHEEL_LOG").is_some() {
                                            let b = td.body_flat();
                                            let sk = rig.pose(&inp);
                                            for (name, pos, bi, bw) in dbg_tyres.iter() {
                                                let mut lo = (f32::MAX, glam::Vec3::ZERO);
                                                for i in 0..pos.len() / 3 {
                                                    let v = glam::Vec3::new(pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]);
                                                    let mut w = glam::Vec3::ZERO;
                                                    let mut tot = 0.0;
                                                    for j in 0..4 {
                                                        let (ix, wt) = (bi.get(i * 4 + j).copied().unwrap_or(0.0) as usize, bw.get(i * 4 + j).copied().unwrap_or(0.0));
                                                        if wt > 0.0 { w += glam::Mat4::from_cols_array(&sk[ix]).transform_point3(v) * wt; tot += wt; }
                                                    }
                                                    let w = b.transform_point3(if tot > 0.0 { w / tot } else { v });
                                                    if w.y < lo.0 { lo = (w.y, w); }
                                                }
                                                let road = td.ground.probe(lo.1.x, lo.1.z, lo.1.y + 1.0).map_or(f32::NAN, |h| h.y);
                                                eprintln!("RENDERTYRE {} bottom {:.3} road {:.4} gap {:+.1} mm", name, lo.1, road, (lo.0 - road) * 1000.0);
                                            }
                                        }
                                    }
                                    Some(rig.pose(&inp))
                                }
                                (Some(d), Some(rig)) if drive_mode > 0 => {
                                    if drive_mode == 3 && feed.is_some() {
                                        let f = feed.as_mut().unwrap();
                                        let span = f.length().max(1.0);
                                        demo_t = (demo_t + dt) % span;
                                        f.apply(d, rig, demo_t, dt);
                                    } else if drive_mode == 2 {
                                        crate::drive::demo_run(d, rig, demo_t, demo_t + dt);
                                        demo_t += dt;
                                    } else {
                                        d.cs.lights = fxst.lights.min(3) as u8;
                                        d.cs.indicator = fxst.indicator_code();
                                        let c = crate::drive::Controls {
                                            throttle: held.contains(&KeyCode::ArrowUp) || held.contains(&KeyCode::KeyI),
                                            brake: held.contains(&KeyCode::ArrowDown) || held.contains(&KeyCode::KeyK),
                                            left: held.contains(&KeyCode::ArrowLeft) || held.contains(&KeyCode::KeyJ),
                                            right: held.contains(&KeyCode::ArrowRight) || held.contains(&KeyCode::KeyL),
                                            handbrake: held.contains(&KeyCode::Space),
                                            ..crate::drive::Controls::none()
                                        };
                                        d.step(rig, &c, dt);
                                    }
                                    title_at += dt;
                                    if title_at > 0.25 {
                                        title_at = 0.0;
                                        window.set_title(&format!(
                                            "{} · {:.0} km/h · gear {} · {:.0} rpm{}",
                                            opts.title, d.cs.speed_mps * 3.6,
                                            match d.cs.gear { -1 => "R".to_string(), 0 => "N".to_string(), g => g.to_string() },
                                            d.cs.rpm, match drive_mode { 2 => " · demo", 3 => " · replay", _ => "" }));
                                    }
                                    let inp = d.inputs(rig);
                                    Some(rig.pose(&inp))
                                }
                                _ => None,
                            };
                            let mut pose = driven.unwrap_or_else(|| skel.pose_many(&playing));
                            pose.resize(MAX_BONES, identity);
                            crate::bench::det("bones", bytemuck::cast_slice(&pose));
                            queue.write_buffer(&bone_buf, 0, bytemuck::cast_slice(&pose));
                            // the tyres' flex from the physics (tyreflex.rs),
                            // the player's rig only
                            if let Some(f) = flex_data.as_ref() {
                                let vl = opts.track_drive.as_ref()
                                    .filter(|td| drive_mode == 4 && td.slot.tyre_flex)
                                    .map_or([None; 4], |td| crate::tyreflex::corner_values(td, flex_scales));
                                let mats = crate::tyreflex::corner_mats(f, vl, flex_scales[0]);
                                queue.write_buffer(&bone_buf, flex_off, bytemuck::cast_slice(&mats));
                            }
                            if let Some(mr) = mirrors.as_mut() {
                                mr.set_pose(&pose);
                            }
                            if let Some(r) = rain_fx.as_mut() {
                                r.update(&pose, dt, opts.track_drive.as_ref().map_or(0.0, |td| td.speed_kmh()));
                            }
                            // a door opening moves its shadow too. Driving changes
                            // the pose EVERY frame (spinning wheels, needles); the
                            // hero map is then redrawn every 4th frame only - a
                            // shadow 3 frames late is invisible, a full shadow
                            // pass per frame is most of drive mode's GPU cost.
                            shadow_tick = shadow_tick.wrapping_add(1);
                            if pose != last_pose && (drive_mode == 0 || shadow_tick % 4 == 0) {
                                shadow_invalid = true;
                                last_pose = pose;
                            }
                        }

                        // Bench: a fixed orbit (cars) or a turn on the spot
                        // (tracks), the same every run.
                        if let Some(b) = bench.as_ref().filter(|_| crate::envc::var_os("EVOVIEW_BENCH_STILL").is_none()) {
                            cam.yaw = b.yaw(bench_yaw0.0);
                            if let Some(f) = fly.as_mut() {
                                f.yaw = b.yaw(bench_yaw0.1);
                            }
                        }
                        // EVOVIEW_FLY_MOVE=m: a bench free camera dollies m metres
                        // a frame along its view (LOD transition captures)
                        if let (Some(_), Some(f), Some(m)) = (bench.as_ref(), fly.as_mut(),
                            crate::envc::var("EVOVIEW_FLY_MOVE").ok().and_then(|v| v.parse::<f32>().ok())) {
                            f.pos += f.forward() * m;
                        }
                        let (mut view_proj, mut eye) = match fly.as_ref() {
                            Some(f) => (f.view_proj(aspect), f.pos),
                            None => (cam.view_proj(aspect), cam.eye()),
                        };
                        // ⚠ false unless this frame's camera logic says
                        // otherwise: only stored on the follow / onboard paths,
                        // it stuck true onto the free camera (+0.75 EV)
                        INTERIOR.store(false, std::sync::atomic::Ordering::Relaxed);
                        // the cockpit views hide the driver's head (whichever way
                        // the camera got there: C, EVOVIEW_CAM, the start)
                        if opts.track_drive.is_some() && Some(cam_sel) != cam_applied {
                            cam_applied = Some(cam_sel);
                            let mode = car_cams.get(cam_sel).map_or(0, |c| c.mode);
                            for &gi in &driver_meshes {
                                let show = driver_on && mode != 4 && !(mode == 1 && head_meshes.contains(&gi));
                                let m = if show { pack_instances(&[], 0) } else { vec![0.0f32; 20] };
                                queue.write_buffer(&meshes[gi].instances, 0, bytemuck::cast_slice(&m));
                            }
                        }
                        if let Some(td) = opts.track_drive.as_ref() {
                            // the in-car camera's head and body filter step with
                            // the physics (once a frame, on the body as drawn)
                            let drawn = match (drive_mode, drive.as_ref()) {
                                (4, Some(d)) => td.body_flat() * d.body(),
                                _ => td.matrices().0,
                            };
                            if let Some(h) = headcam.as_mut() {
                                let m = car_cams.get(cam_sel).map_or(Default::default(), |c| h.s.mode(c.mode, c.drivable));
                                h.road_up = td.road_up();
                                h.step(dt, drawn, td.ffb_inputs().1.to_degrees(), m);
                            }
                            DASH_HIDDEN.store(false, std::sync::atomic::Ordering::Relaxed);
                            DASH_LIVE.store(follow != crate::camera::Follow::Free
                                && car_cams.get(cam_sel).map_or(false, |c| c.mode == 1 || c.mode == 4),
                                std::sync::atomic::Ordering::Relaxed);
                            if follow != crate::camera::Follow::Free {
                                let p = td.pose();
                                INTERIOR.store(car_cams.get(cam_sel).map_or(false, |c| {
                                    let n = c.name.to_ascii_lowercase();
                                    n == "cockpit" || n == "dash"
                                }), std::sync::atomic::Ordering::Relaxed);
                                // a chase view on the viewed opponent (online: another
                                // player) instead
                                let other = view_ai.and_then(|k| opts.race.as_ref().and_then(|r| r.ai.get(k)).filter(|a| a.td.pos.y > -1000.0).map(|a| a.td.pose()));
                                if let Some(p) = other {
                                    // our own cabin is not on screen: no cockpit
                                    // exposure, and our dash is not refreshed
                                    INTERIOR.store(false, std::sync::atomic::Ordering::Relaxed);
                                    DASH_LIVE.store(false, std::sync::atomic::Ordering::Relaxed);
                                    DASH_HIDDEN.store(true, std::sync::atomic::Ordering::Relaxed);
                                    let (vp, e) = follow.view_proj(
                                        aspect, p.pos + p.up * 0.45, p.forward, p.up, p.right,
                                        last_frame.elapsed().as_secs_f32());
                                    view_proj = vp;
                                    eye = e;
                                } else if cam_sel < car_cams.len() {
                                    // the car's own camera: rigid on the level body
                                    // (EVOVIEW_CAM_HEAD=0), else the game's head
                                    // movement and horizon lock (headcam.rs)
                                    let (vp, e) = match headcam.as_mut().filter(|h| h.s.on) {
                                        Some(h) => h.view(&car_cams[cam_sel], drawn, td.body_flat(), aspect, td.speed_kmh()),
                                        None => crate::cams::car_view(&car_cams[cam_sel], td.body_flat(), aspect),
                                    };
                                    view_proj = vp;
                                    eye = e;
                                } else if let (true, Some(d)) = (cam_sel == car_cams.len(), tv.as_mut()) {
                                    if let Some((vp, e)) = d.view(p.pos + p.up * 0.6, aspect, dt) {
                                        view_proj = vp;
                                        eye = e;
                                    }
                                } else {
                                    // the replay cameras expect the centre of mass
                                    let (vp, e) = follow.view_proj(
                                        aspect, p.pos + p.up * 0.45, p.forward, p.up, p.right,
                                        last_frame.elapsed().as_secs_f32());
                                    view_proj = vp;
                                    eye = e;
                                }
                            }
                            // EVOVIEW_LOOK_BACK=1: a chase camera turned round (the
                            // pack behind, AI headlights in captures)
                            if crate::envc::var_os("EVOVIEW_LOOK_BACK").is_some() {
                                let p = td.pose();
                                let (vp, e) = crate::camera::Follow::Chase.view_proj(
                                    aspect, p.pos + p.up * 0.45, -p.forward, p.up, -p.right, 0.0);
                                view_proj = vp;
                                eye = e;
                            }
                            // EVOVIEW_CAM_LIST=1: where each of the car's own
                            // cameras is just now, and its fields in the car
                            // (to put a car where a picture's camera says it was)
                            if cam_list.is_some_and(|n| n % 60 == 59) {
                                println!("CARPOSE {:?} forward {:?} model offset {:?} ground {:?} wheels {:?}", td.pos.to_array(), td.forward().to_array(),
                                         td.slot.offset.to_array(), td.ground.probe(td.pos.x, td.pos.z, td.pos.y + 1.0).map(|h| h.y),
                                         td.pose().wheels.map(|w| drawn.inverse().transform_point3(w).to_array()));
                                for c in &car_cams {
                                    let (vp, e) = crate::cams::car_view(c, drawn, aspect);
                                    let f = vp.row(3).truncate();
                                    println!("CARCAM {} mode {} drivable {} fov {} pos {:?} rot {:?} eye {:?} dir {:?}",
                                             c.name, c.mode, c.drivable, c.fov, c.pos, c.rot, e.to_array(), f.to_array());
                                }
                            }
                            cam_list = cam_list.map(|n| n + 1);
                            if let Some(l) = vlog.as_mut() {
                                l.log(dt, &cam_name(cam_sel), td.speed_kmh(), drawn, view_proj, eye);
                            }
                        }
                        // the track editor: its camera, or the car it has just let go
                        if let Some(ed) = opts.edit.as_mut() {
                            let f = ed.frame(&device, dt, (config.width, config.height), opts.track_drive.as_mut());
                            if let Some((vp, e)) = f.view {
                                (view_proj, eye) = (vp, e);
                                INTERIOR.store(false, std::sync::atomic::Ordering::Relaxed);
                                DASH_LIVE.store(false, std::sync::atomic::Ordering::Relaxed);
                                hud_off = true;
                            }
                            if f.drive {
                                (follow, hud_off) = (crate::camera::Follow::Chase, false);
                                opts.line_driver = f.line.map(crate::trackdrive::LineDriver::new);
                                // on the keys alone the car changes gear by itself, until
                                // one is changed by hand
                                if let Some((rc, _)) = opts.track_drive.as_mut().and_then(|td| td.rig.as_mut()).filter(|_| wheel.is_none() && !pad_drives) {
                                    (rc.assists.gear, rc.assists.clutch_start, rc.assists.clutch_changes, rc.manual) = (true, true, true, false);
                                }
                            }
                            // the traffic of the map as it is now, none in the editor
                            if let (Some(tr), Some((net, k))) = (traffic.as_mut(), f.traffic) {
                                tr.restart(net, k);
                                // (gone at once, or their shadows stay)
                                for &(_, _, gi) in &traffic_gi {
                                    meshes[gi].instance_count = 0;
                                }
                            }
                            if f.shadows {
                                (shadow_drawn, mid_drawn, shadow_cache_vp) = (None, None, None);
                                far_map.redraw();
                            }
                            if let Some(r) = f.rain {
                                (fxst.rain, fxst.wet) = (r, if r > 0.0 { 1.0 } else { 0.0 });
                                crate::rain::start_over(r);
                                if let Some(d) = drive.as_mut() {
                                    d.wipers_on = r > 0.0;
                                }
                            }
                            if let (Some(x), Some(c)) = (&f.scenery, culler.as_mut()) {
                                c.rearrange(x);
                            }
                            // the map as the game shows it (src/edit/look.rs): the new
                            // one in the old one's place, after the car's meshes
                            let mut look_new = false;
                            if f.look_off && meshes.len() > scene_own.0 {
                                // (its renderer stays for the sky and the light: nothing it
                                // has is drawn any more)
                                meshes.truncate(scene_own.0);
                                if scene_own.1 > 0 && opts.edit.as_ref().is_some_and(|ed| ed.based()) {
                                    culler.as_mut().map(|c| c.part(scene_own.0));
                                    track.as_mut().map(|t| t.part(scene_own.1, scene_own.2));
                                } else {
                                    culler = None;
                                    track.as_mut().map(|t| t.bare());
                                }
                                far_map.redraw();
                                (shadow_drawn, mid_drawn, shadow_cache_vp) = (None, None, None);
                                shadow_invalid = true;
                            }
                            if let Some(l) = f.look {
                                const SRCS: usize = 1 << 24;
                                let mut l = *l;
                                meshes.truncate(scene_own.0);
                                materials.truncate(scene_own.1);
                                l.materials.set_light_state(&queue, materials.light_state);
                                l.materials.by_name.clear();
                                l.materials.by_path.clear();
                                let off = materials.append(l.materials);
                                for g in l.meshes.iter_mut() {
                                    g.src += SRCS;
                                    g.draws.iter_mut().for_each(|d| d.2 += off);
                                }
                                meshes.extend(l.meshes);
                                l.track.shift(off, SRCS);
                                match (l.adds, track.as_mut(), culler.as_mut()) {
                                    // (what the map adds to the track it is based on)
                                    (true, Some(t), Some(c)) => {
                                        t.part(scene_own.1, scene_own.2);
                                        t.join(l.track, off);
                                        c.part(scene_own.0);
                                        c.join(l.culler, scene_own.0, meshes.len());
                                        crate::edit::gpu::scene(|s| s.look_lamps(l.lights));
                                    }
                                    _ => {
                                        l.culler.shift(scene_own.0, meshes.len());
                                        if let Some(b) = l.track.edit_lamps.take() {
                                            crate::edit::gpu::scene(|s| { let [a, c, i] = b; s.lamp_bufs(a, c, i, l.lights) });
                                        }
                                        (track, culler) = (Some(l.track), Some(l.culler));
                                    }
                                }
                                look_new = true;
                                far_map.redraw();
                                (shadow_drawn, mid_drawn, shadow_cache_vp) = (None, None, None);
                                shadow_invalid = true;
                            }
                            if let (Some(l), Some(c)) = (&f.stand, culler.as_mut()) {
                                c.stand_in(l, scene_own.0);
                            }
                            if look_new || f.look_mask {
                                let m = crate::edit::look::mask();
                                if let Some(c) = culler.as_mut() {
                                    c.leave_out(m.as_deref(), scene_own.0);
                                }
                                if let Some(t) = track.as_ref() {
                                    t.resow();
                                }
                            }
                            edit_zones = f.sounds.or(edit_zones.take());
                            if f.lower {
                                window.set_minimized(true);
                            }
                            if f.quit {
                                elwt.exit();
                            }
                        }
                        // the driven car's sound, from this frame's physics and camera
                        if car_snd_job.as_ref().map_or(false, |j| j.is_finished()) {
                            match car_snd_job.take().map(|j| j.join()) {
                                Some(Ok(SendSnd(Ok(mut s)))) => {
                                    s.muted = crate::envc::var_os("EVOVIEW_SND_WAV").is_none()
                                        && std::env::args().any(|a| a == "--no-sound" || a == "--bench" || a == "--drive-test");
                                    // a quarter of full scale by default (EVOVIEW_VOLUME 0..1)
                                    s.volume = crate::envc::var("EVOVIEW_VOLUME").ok().and_then(|v| v.parse().ok()).unwrap_or(0.25);
                                    car_snd = Some(s);
                                }
                                Some(Ok(SendSnd(Err(e)))) => eprintln!("no car sound: {e}"),
                                _ => eprintln!("no car sound: its loader stopped"),
                            }
                        }
                        // free-roam traffic spawns out of this camera's sight
                        if let Some(tr) = traffic.as_mut() {
                            tr.look = Some((eye, view_forward(view_proj)));
                        }
                        if let (Some(s), Some(td)) = (car_snd.as_mut(), opts.track_drive.as_ref()) {
                            let hb = held.contains(&KeyCode::Space);
                            let mut f = td.sound_feed(hb);
                            let p = td.pose();
                            // from the matrix rows (view_forward): clip y is
                            // the up row, less any lens shift along forward
                            let cam_fwd = view_forward(view_proj);
                            let up_row = view_proj.row(1).truncate();
                            let cam_up = (up_row - cam_fwd * up_row.dot(cam_fwd)).normalize_or_zero();
                            f.car_pos = (p.pos + p.up * 0.5).to_array();
                            f.car_vel = (p.forward * td.vx).to_array();
                            f.car_fwd = p.forward.to_array();
                            f.car_up = p.up.to_array();
                            f.cam_pos = eye.to_array();
                            f.cam_fwd = cam_fwd.to_array();
                            f.cam_up = if cam_up == glam::Vec3::ZERO { [0.0, 1.0, 0.0] } else { cam_up.to_array() };
                            f.horn = held.contains(&KeyCode::KeyH) || held.contains(&KeyCode::KeyK);
                            f.onboard = follow == crate::camera::Follow::Onboard
                                || car_cams.get(cam_sel).map_or(false, |c| c.mode == 1 || c.mode == 4);
                            // the opponents' engines, the nearest few
                            if let Some(r) = opts.race.as_ref() {
                                let _t = crate::bench::cpu("ai sound");
                                s.update_ai(&r.sound_cars(), f.cam_pos, dt);
                            }
                            let _t = crate::bench::cpu("car sound");
                            // (still while its map is edited)
                            if let Some(ed) = opts.edit.as_ref() {
                                let quiet = std::env::args().any(|a| a == "--no-sound" || a == "--bench" || a == "--edit-script") && crate::envc::var_os("EVOVIEW_SND_WAV").is_none();
                                (s.muted, s.zones_heard) = (!ed.driving || quiet, ed.listen && !quiet);
                                if let Some(z) = edit_zones.take() {
                                    s.set_zones(z, "the map");
                                }
                            }
                            s.contacts_from(td);
                            s.reflections_from(td);
                            let g = car_gfx.as_ref();
                            s.script(g, g.map_or(glam::Mat4::IDENTITY, |g| td.matrices().0 * g.turn()), td.vel().to_array(), f.onboard);
                            s.update(&f, dt);
                        }
                        // A follow camera overrides the fly camera rather than
                        // replacing it, so C can hand control back without the
                        // free view having moved in the meantime.
                        if let Some(pb) = opts.playback.as_ref() {
                            DASH_LIVE.store(follow == crate::camera::Follow::Onboard, std::sync::atomic::Ordering::Relaxed);
                            if follow != crate::camera::Follow::Free {
                                if let Some(&(ci, _)) = drivers.get(watched) {
                                    if let Some(p) = pb.replay.sample(ci, play_t) {
                                        // onboard: the car's own cockpit camera, where
                                        // the model has one (the wheel, the hands,
                                        // the dash), else the generic eye point
                                        let slot = pb.slots.iter().find(|s| s.cars.contains(&ci));
                                        let own = slot.and_then(|s| s.cams.get(rep_cam.car.min(s.cams.len().saturating_sub(1))).map(|c| (c, s.offset)))
                                            .filter(|_| follow == crate::camera::Follow::Onboard && !rep_cam.tv);
                                        INTERIOR.store(own.map_or(false, |(c, _)| c.mode == 1 || c.mode == 4), std::sync::atomic::Ordering::Relaxed);
                                        tv_target = rep_cam.tv.then_some(p.pos + p.up * 0.6);
                                        let tv_view = tv_target.zip(tv.as_mut()).and_then(|(t, d)| d.view(t, aspect, dt));
                                        let (vp, e) = match (tv_view, own) {
                                            (Some(v), _) => v,
                                            (None, Some((c, off))) => crate::cams::car_view(c, crate::replayscene::car_matrix(&p, off), aspect),
                                            (None, None) => follow.view_proj(
                                                aspect, p.pos, p.forward, p.up, p.right,
                                                last_frame.elapsed().as_secs_f32() + play_t),
                                        };
                                        view_proj = vp;
                                        eye = e;
                                    }
                                }
                            }
                            // Cheap HUD: evoview has no text renderer, so the
                            // playhead, car and camera go in the window title.
                            // Throttled - retitling every frame is wasted work.
                            title_at += dt;
                            if title_at > 0.2 {
                                title_at = 0.0;
                                let who = drivers.get(watched)
                                    .map(|d| format!("car {} {}", d.0, d.1))
                                    .unwrap_or_else(|| "no car".into());
                                window.set_title(&format!(
                                    "{} · {:.1}/{:.0}s · {} · {} · {}x{}",
                                    opts.title, play_t, pb.replay.captured(), who,
                                    follow.name(), play_speed,
                                    if playing { "" } else { " · paused" }));
                            }
                        }
                        if let Some(c) = culler.as_mut() {
                            if let Some(p) = planting.as_mut() {
                                c.plant(p.update(eye));
                            }
                            c.update(&device, &queue, &mut meshes, view_proj, eye, rh);
                            if let Some(t) = track.as_ref() {
                                // EVOVIEW_CUT_ONCE=px: cutouts of a smaller mean radius in one pass
                                let px = crate::envc::var("EVOVIEW_CUT_ONCE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(25.0);
                                // (not the trees that grow: their cards stand many deep)
                                let mut trees = vec![false; meshes.len()];
                                c.rings.iter().filter(|r| r.3).for_each(|r| trees[r.0 as usize] = true);
                                // (nor a field of plants, thousands of them behind one
                                // another: every leaf was shaded, 0.5 ms on a mod track)
                                let area = config.width as f32 * rh as f32;
                                t.set_once((0..meshes.len()).map(|gi| c.mean_px(gi) < px && c.layers(gi, area) < 0.25 && !trees[gi]));
                                t.set_rings(&c.rings);
                                // (squares left out of the editor's look are cut out by the pixel)
                                let cut = crate::edit::on() && crate::edit::look::mask().is_some_and(|m| m.any);
                                t.set_order(&meshes, !cut && crate::envc::var("EVOVIEW_OPAQUE_WHOLE").map_or(true, |v| v != "0"), &|gi| c.near(gi), &|gi| c.fades(gi), &|gi| c.upright(gi));
                            }
                        }
                        // (fxgpu.rs's glow pass draws the emissive batches from
                        // their meshes' own instance buffers)
                        carcull.flush(&device, &queue, &mut meshes, motion.as_mut(),
                                      &|mi| materials.light_srcs.get(mi).and_then(|s| s.as_ref())
                                          .map_or(false, |s| s.class != crate::lights::Class::None),
                                      view_proj, eye, crate::sky::key_dir(), car_detail_m);
                        // EVOVIEW_VIEW_LOG=1: the watched car as drawn, once a second
                        if let (Some(k), Some(r)) = (view_ai, opts.race.as_ref()) {
                            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
                            if crate::envc::var_os("EVOVIEW_VIEW_LOG").is_some()
                                && N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) % 60 == 0 {
                                if let Some(a) = r.ai.get(k) {
                                    let counts: Vec<u32> = slot_gpu.get(a.slot).map_or(Vec::new(), |(b, _)| b.iter().take(6).map(|&g| meshes[g].instance_count).collect());
                                    println!("view: ai {k} slot {} inst {} at {:.0},{:.0},{:.0} eye {:.1} m, body instances {:?}",
                                             a.slot, a.inst, a.td.pos.x, a.td.pos.y, a.td.pos.z, a.td.pos.distance(eye), counts);
                                }
                            }
                        }
                        drop(seg.replace(crate::bench::cpu("h3 scene")));
                        // the replay rigs of the cars that can show, posed into
                        // their bone blocks and uploaded in one write
                        if let (Some(pb), false) = (opts.playback.as_ref(), pose_jobs.is_empty()) {
                            let _t = crate::bench::cpu("replay pose");
                            let (mut lo, mut hi) = (usize::MAX, 0usize);
                            let mut posed = vec![false; posed_last.len().max(pb.replay.cars.len())];
                            // each slot's reach: at least carcull's own radius for
                            // any of its meshes, so a drawn car is always posed
                            if slot_reach.len() != slot_gpu.len() {
                                slot_reach = slot_gpu.iter().map(|(b, w)| {
                                    b.iter().chain(w.iter().flatten())
                                        .map(|&gi| meshes.get(gi).map_or(0.0, |m| m.radius))
                                        .fold(0.0f32, f32::max) + crate::carcull::REACH_MARGIN
                                }).map(|r| r.max(crate::carcull::MIN_REACH)).collect();
                            }
                            for &(ci, si, c) in &pose_jobs {
                                if !carcull.visible(c, slot_reach.get(si).copied().unwrap_or(f32::MAX)) {
                                    continue;
                                }
                                let Some(rig) = pb.slots.get(si).and_then(|s| s.skel.as_ref()).and_then(|k| k.rig.as_deref()) else { continue };
                                let Some((d, _)) = rep_rigs.get(&ci) else { continue };
                                let mut pose = rig.pose(&d.inputs(rig));
                                pose.resize(MAX_BONES, identity);
                                let blk = 1 + ci;
                                if rep_bones.len() < (blk + 1) * MAX_BONES {
                                    rep_bones.resize((blk + 1) * MAX_BONES, identity);
                                }
                                rep_bones[blk * MAX_BONES..(blk + 1) * MAX_BONES].copy_from_slice(&pose);
                                lo = lo.min(blk);
                                hi = hi.max(blk);
                                if let Some(p) = posed.get_mut(ci) {
                                    *p = true;
                                }
                                // first frame posed again: no history
                                if !posed_last.get(ci).copied().unwrap_or(false) {
                                    if let Some(mo) = motion.as_ref() {
                                        mo.set_prev_bones(&queue, blk, &pose);
                                    }
                                }
                            }
                            posed_last = posed;
                            // blocks between two posed ones keep what they held
                            let fits = (bone_buf.size() as usize / 64).min(rep_bones.len());
                            if lo <= hi {
                                let (a, b) = (lo * MAX_BONES, ((hi + 1) * MAX_BONES).min(fits));
                                if a < b {
                                    queue.write_buffer(&bone_buf, (a * 64) as u64, bytemuck::cast_slice(&rep_bones[a..b]));
                                }
                            }
                        }
                        // the drawn projection carries TAA's sub-pixel jitter;
                        // culling and the resolve use the clean one
                        let taa_on = taa.as_ref().map_or(false, |t| t.on);
                        // no history = no jitter either (each frame stands alone;
                        // supersampled captures of replays, whose cars TAA cannot follow)
                        let vp_draw = taa.as_ref().filter(|_| !taa_hist_off).map_or(view_proj, |t| t.jittered(view_proj));
                        // EVOVIEW_DET_LOG=1: one DET line a frame with the bits of the
                        // sim and camera state (the player's car, the opponents, its
                        // bones, the view, TAA's jitter), hashed: two runs' lines
                        // diffed show where they part (DETERMINISM.md)
                        if crate::bench::det_on() {
                            static N: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
                            let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            let h = |v: &[f32]| crate::bench::det_bytes(bytemuck::cast_slice(v));
                            let (p, bm) = opts.track_drive.as_ref().map_or((Vec3::ZERO, 0), |td| (td.pos, h(&td.body_flat().to_cols_array())));
                            let ai: Vec<f32> = opts.race.as_ref().map_or(Vec::new(), |r| r.ai.iter().flat_map(|a| a.td.body_flat().to_cols_array()).collect());
                            let j = taa.as_ref().map_or((0.0, 0.0), |t| t.jitter());
                            println!("DET {n}{} dt {:08x} pos {:08x} {:08x} {:08x} body {bm:016x} ai {:016x} vp {:016x} eye {:016x} jit {:08x} {:08x} vpd {:016x}",
                                crate::bench::det_take(), dt.to_bits(), p.x.to_bits(), p.y.to_bits(), p.z.to_bits(), h(&ai),
                                h(&view_proj.to_cols_array()), h(&eye.to_array()), j.0.to_bits(), j.1.to_bits(), h(&vp_draw.to_cols_array()));
                        }
                        // A camera cut (C, a TV camera switching, a teleport,
                        // a replay seek): the eye jumps or the view turns
                        // further than any real frame does. Every history
                        // restarts (TAA, motion vectors, SSR, DLSS/FSR, motion
                        // blur); kept, the old view ghosted ~20 frames.
                        let fwd = view_forward(view_proj);
                        let cut = std::mem::take(&mut play_cut) || cut_prev.map_or(false, |(pe, pf): (Vec3, Vec3)| {
                            pe.distance(eye) > 12.0 || pf.dot(fwd) < 0.9
                        });
                        cut_prev = Some((eye, fwd));
                        if cut {
                            if let Some(p) = post.as_mut() {
                                p.cut();
                            }
                        }
                        let hist_reset = taa_hist_off || cut;
                        // the track's animated props still to pose this frame, and the clock to pose them at
                        let mut anim_time: Option<f32> = None;
                        // The shadow map follows the camera target, so both
                        // buffers are rewritten every frame. On a track that
                        // is the view itself (view_focus), not the orbit
                        // camera nobody is using.
                        let mut focus = if opts.start_fly { view_focus(view_proj, eye) } else { cam.target };
                        // driving (the cached cascade): only 60 m out, so turning
                        // moves it a little and the map still reaches ~260 m ahead
                        if cached {
                            focus = eye + (focus - eye) * 0.5;
                        }
                        let focus_mid = if opts.start_fly { view_focus_mid(view_proj, eye) } else { cam.target };
                        reach = if opts.start_fly { near_reach(focus - eye, reach) } else { SHADOW_SPAN * 2.0 };
                        let mut cam_u = if hero_on {
                            uniforms_car_shadowed(
                                uniforms_lit(vp_draw, eye, lo, hi, opts.start_fly, lit), lo, hi)
                        } else if shadows_on {
                            uniforms_shadowed(vp_draw, eye, lo, hi,
                                              opts.start_fly, lit, focus)
                        } else {
                            uniforms_lit(vp_draw, eye, lo, hi, opts.start_fly, lit)
                        };
                        // ⚠ the cached cascade is DRAWN on the cell's matrix: sampled
                        // through the unsnapped one every shadow sat up to 4 m off
                        if shadows_on && !hero_on {
                            cam_u.light_vp = if cached { light_matrix_cell(focus, reach) } else { light_matrix(focus, reach) }.to_cols_array_2d();
                        }
                        if shadows_on && !hero_on {
                            cam_u = uniforms_shadowed_mid(cam_u, focus_mid);
                        }
                        // The far cascade is snapped to a coarse grid, so it
                        // redraws only when the target has moved far (or the
                        // sun has: its matrix carries the direction). Driving,
                        // it is scenery only (the car is always inside the near
                        // one): the car changing is not a redraw. farmap.rs:
                        // a big one is drawn over several frames.
                        let far_state0 = far_map;
                        let far_step = if far_on {
                            let every = crate::envc::var_os("EVOVIEW_SHADOW_EVERY_FRAME").is_some();
                            if (shadow_invalid && !cached) || every {
                                far_map.redraw();
                            }
                            far_map.step(light_matrix_far(focus), focus, crate::sky::key_dir(), !cached || !far_slices || every)
                        } else {
                            crate::farmap::Step::None
                        };
                        if let Some(m) = far_map.shown().filter(|_| far_on) {
                            cam_u.light_vp_far = m.to_cols_array_2d();
                        }
                        // the driven car's hero map round the body as drawn
                        // (the same box the TAA object test uses)
                        let hero_vp = opts.track_drive.as_ref().filter(|_| dhero).map(|td| {
                            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
                            for v in td.slot.centres {
                                lo = lo.min(v);
                                hi = hi.max(v);
                            }
                            let r = td.slot.radius.max(0.2);
                            let lo = Vec3::new(lo.x - 0.3, lo.y - r, lo.z - 1.1);
                            let hi = Vec3::new(hi.x + 0.3, hi.y - r + 1.5, hi.z + 1.1);
                            let b = match (drive_mode, drive.as_ref()) {
                                (4, Some(d)) => td.body_flat() * d.body(),
                                _ => td.matrices().0,
                            };
                            let c = b.transform_point3((lo + hi) * 0.5);
                            let (m, texel) = hero_light_matrix(c, (hi - lo).length() * 0.5);
                            cam_u.light_vp_hero = m.to_cols_array_2d();
                            // y: ~1 cm of depth bias in its ~70 m box
                            cam_u.shadow_hero = [1.0, 0.00015, texel,
                                                 2.0 * texel];
                            m
                        });
                        if crate::envc::var_os("EVOVIEW_FX_SUNCHECK").is_some() {
                            let m = cam_u.light_vp;
                            let l = -Vec3::new(m[0][2], m[1][2], m[2][2]).normalize_or_zero();
                            eprintln!("SUNCHECK fx sun {l:?} . sky key {:?} = {:.3}", crate::sky::key_dir(), l.dot(crate::sky::key_dir()));
                        }
                        let smoke_was = fxst.smoke;
                        if let (Some(d), true) = (drive.as_ref(), drive_mode > 0) {
                            fxst.follow_car(&d.cs, dt);
                        }
                        // the rig car's driver aids and tyres on the dash
                        if let Some((rc, _)) = opts.track_drive.as_ref().and_then(|td| td.rig.as_ref()) {
                            fxst.tc_level = Some(match rc.tc.as_ref() { Some(t) if rc.tc_on => t.level as f32, _ => 0.0 });
                            fxst.abs_level = Some(match rc.abs.as_ref() { Some(a) if rc.abs_on => a.level as f32, _ => 0.0 });
                            fxst.brake_bias = Some(rc.brake_bias());
                            fxst.tell = Some(rc.tell());
                            fxst.tyre_bar = rc.tyre_psi().map(|p| p.map(|x| x / 14.5038));
                        }
                        fxst.pit_limiter = opts.pits.as_ref().map_or(false, |p| p.limiter);
                        fxst.lap = opts.laps.as_ref().map(|l| l.dash());
                        // the rig knows its tyres: rear smoke from how fast the
                        // rear contact patches really slide (spin and drift
                        // angle), at any speed, not the launch / handbrake guess
                        if let Some((rc, _)) = opts.track_drive.as_ref().and_then(|td| td.rig.as_ref()) {
                            let v = rc.v.length();
                            let slide = rc.c[2..].iter().filter(|c| c.on_ground)
                                .map(|c| v * (c.sr * c.sr + c.alpha.tan().powi(2)).sqrt())
                                .fold(0.0f32, f32::max);
                            let want = ((slide - 2.0) / 5.0).clamp(0.0, 1.0);
                            // (EVOVIEW_SMOKE=0..1 forces it, for shots)
                            fxst.smoke = match crate::envc::var("EVOVIEW_SMOKE").ok().and_then(|v| v.parse::<f32>().ok()) {
                                Some(v) => v.clamp(0.0, 1.0),
                                None => smoke_was + (want - smoke_was) * (dt * 6.0).min(1.0),
                            };
                        }
                        cam_u.fx = crate::lights::fx_block(car_fx.as_deref(), &fxst, opts.start_fly);
                        // the lamps that light the driven car
                        let mut on_car: Vec<usize> = Vec::new();
                        if let Some(g) = car_gfx.as_ref() {
                            crate::lights::script_glow(&mut cam_u.fx, &g.frame.glow);
                        }
                        crate::grade::follow_sky(&queue, &materials.lut_tex, &mut materials.lut_grade);
                        if let (Some(t), Some(td)) = (track.as_ref(), opts.track_drive.as_ref()) {
                            // the track's lamps on the car, the car's headlights on the track
                            let m = td.matrices().0;
                            let night = if crate::sky::active() { crate::sky::now().night } else { 0.0 };
                            let put = crate::edit::on().then(|| crate::edit::gpu::scene(|s| s.lamp_list.clone())).flatten();
                            on_car = crate::lights::track_spots(&mut cam_u.fx, put.as_ref().unwrap_or(&t.lamp_list), m.transform_point3(Vec3::Y * 0.6), night, crate::track::lamp_k());
                            crate::lights::cabin_lamp(&mut cam_u.fx, car_fx.as_deref(), &fxst, m);
                            let mut b = crate::track::BEAMS.lock().unwrap();
                            crate::lights::head_beams(car_fx.as_deref(), &fxst, m, &mut b[..crate::track::PLAYER_BEAMS]);
                            // the jet lights the road behind it (the last beam:
                            // free roam's farthest traffic car goes without)
                            if car_gfx.is_some() || car_flames.is_some() {
                                let n = b.len();
                                if jet_light.is_some() || b[n - 1][3][1] > 0.5 {
                                    let [p, c] = jet_light.unwrap_or_default();
                                    b[n - 1] = [[p[0], p[1], p[2], 300.0], [0.0; 4], [c[0], c[1], c[2], 0.0], [0.0, c[3], 0.0, 0.0]];
                                }
                            }
                        }
                        if opts.race.is_some() || opts.playback.is_some() {
                            // the AI's (and replay cars') lamps: lit at night and in the rain (the
                            // rain light too), EVOVIEW_AI_LIGHTS=0..3 forces a stage
                            let night = fxst.night || crate::sky::now().night > 0.5;
                            let wet = fxst.rain > 0.0;
                            let st = crate::fxstate::FxState {
                                lights: crate::envc::var("EVOVIEW_AI_LIGHTS").ok().and_then(|v| v.parse::<u32>().ok())
                                    .unwrap_or(if night || wet { 2 } else { 0 }).min(3),
                                fog: wet,
                                night,
                                ..fxst
                            };
                            cam_u.ai_fx = crate::lights::ai_fx_block(car_fx.as_deref(), &st);
                            // the two nearest opponents' lamps on the road (by
                            // the player's car's, as their strength is)
                            if let (Some(r), Some(td), true) = (opts.race.as_ref(), opts.track_drive.as_ref(), st.lights > 0) {
                                let mut near: Vec<(f32, usize)> = r.ai.iter().enumerate().map(|(i, a)| (a.td.pos.distance_squared(td.pos), i)).collect();
                                near.sort_by(|a, b| a.0.total_cmp(&b.0));
                                let mut b = crate::track::BEAMS.lock().unwrap();
                                for (o, &(_, i)) in b[crate::track::PLAYER_BEAMS..crate::track::BEAM_N - 1].chunks_mut(4).zip(&near) {
                                    let a = &r.ai[i];
                                    let st = crate::fxstate::FxState { brake: a.brake(), ..st };
                                    crate::lights::head_beams(car_fx.as_deref(), &st, a.td.matrices().0, o);
                                }
                            }
                        }
                        // which lamps cast shadows this frame, and from which maps
                        let lamp_jobs = match track.as_ref().filter(|_| shadows_on) {
                            Some(t) => {
                                let car = opts.track_drive.as_ref().map(|td| td.matrices().0.w_axis.truncate());
                                let night = crate::sky::active() && crate::sky::now().night > 0.0;
                                let beams = *crate::track::BEAMS.lock().unwrap();
                                lamp_maps.choose(eye, car, &t.lamp_list, &beams, night, |i, m| t.lamp_map(&queue, i, m))
                            }
                            None => Vec::new(),
                        };
                        for (n, &i) in on_car.iter().enumerate() {
                            if let Some((k, vp)) = lamp_maps.of(i) {
                                cam_u.lamp_map[n] = k as f32;
                                cam_u.lamp_vp[n] = vp;
                            }
                        }
                        if opts.start_fly {
                            // smoke outdoors: lit by sun + sky, in the scene's units
                            let b = crate::sky::fair_block();
                            let k = crate::envc::var("EVOVIEW_SMOKE_LIGHT").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(1.0);
                            // (under a dull sky a translucent cloud of spray or smoke
                            // is lit by the bright overcast all round)
                            let sun = b[0][3].max(0.0);
                            cam_u.fx[63][2] = (sun.min(1.0) * 0.6 + 0.4) * 9.0 * k / crate::sky::exposure().max(1e-3);
                            if let Some(t) = track.as_ref().filter(|_| crate::grade::track_uses_game_grade()) {
                                let c = t.puff_light();
                                let l = c.dot(Vec3::new(0.2127, 0.7152, 0.0722)).max(1e-6);
                                cam_u.fx[63][2] = l * k / crate::fxgpu::SMOKE_LIGHT;
                                let [sun, up] = t.smoke_light();
                                for i in 0..3 {
                                    cam_u.fx[21 + i][3] = c[i] / l;
                                    cam_u.fx[24 + i][3] = up[i] * k;
                                    cam_u.fx[27 + i][3] = sun[i] * k;
                                }
                            }
                            // the car's lamps, like the track's (strict SKY3):
                            // divided back by most of the night exposure, or the
                            // tail lights bloom into a red blob the size of the car
                            if crate::sky::active() {
                                let a = crate::envc::var("EVOVIEW_EMISSIVE_ADAPT").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(0.8);
                                cam_u.fx[63][3] = crate::sky::exposure().max(1e-3).powf(-a);
                                let k = cam_u.fx[63][3];
                                crate::lights::outdoor_lamps(&mut cam_u.fx, car_fx.as_deref(), crate::sky::now().zenith, crate::weather::now().dull(), k);
                            }
                        }
                        // the weather everything reads this frame (rain.rs); the
                        // track's water builds and dries over time, and the
                        // shading follows it unless EVOVIEW_WET pins it
                        crate::rain::set_weather(fxst.rain, fxst.wet);
                        crate::rain::step_water(dt);
                        if !wet_pinned {
                            fxst.wet = crate::rain::shown_wetness();
                            crate::rain::set_weather(fxst.rain, fxst.wet);
                        }
                        // rain on the glass: the wipers' sweep and the drop phase
                        if let Some(r) = rain_fx.as_ref() {
                            let kmh = opts.track_drive.as_ref().map_or(0.0, |td| td.speed_kmh());
                            let fwd = opts.track_drive.as_ref().map_or(Vec3::Z, |td| td.matrices().0.transform_vector3(Vec3::Z).normalize_or_zero());
                            // refraction needs the scene in a texture: the TAA target
                            let copy = match (scene_copy.as_ref().filter(|c| !no_refract && copy_fits(c, rw, rh)), taa.as_ref().map_or(false, |t| t.on)) {
                                (Some(c), true) => [1.0 / c.size.0 as f32, 1.0 / c.size.1 as f32],
                                _ => [0.0, 0.0],
                            };
                            cam_u.rain = r.block(fxst.rain, kmh, fwd, copy);
                        }
                        if opts.start_fly {
                            if let Some(g) = &clouds.game {
                                g.set(eye);
                            }
                            // (light only adds up in the HDR scene: without one the
                            // track's shader lays the air before it tonemaps)
                            crate::skyfog::set_in_resolve(taa_on && hdr);
                            cam_u.clouds = clouds.block();
                            // the probe's last mip, once all six faces exist
                            if let Some(p) = probe.as_ref().filter(|p| p.ready()) {
                                cam_u.clouds[5][2] = (p.mips - 1) as f32;
                                if let Some(td) = opts.track_drive.as_ref() {
                                    let body = td.matrices().0;
                                    cam_u.probe_box = crate::probe::look_up_box(body);
                                    if let Some(c) = cabin_probe.as_ref().filter(|c| c.ready() && crate::probe::in_car(body, eye)) {
                                        cam_u.cabin[0] = c.mips as f32 - 1.0;
                                        cam_u.cabin_box = cabin_at.look_up(body);
                                    }
                                    crate::probe::set_car_view(view_ai.is_none() && if follow == crate::camera::Follow::Free {
                                        crate::probe::flies_as(&car_cams, body, eye).is_some()
                                    } else {
                                        // (the viewer's own chase camera comes after the TV ones)
                                        cam_sel < car_cams.len() || cam_sel == car_cams.len() + 1
                                    });
                                }
                                if let Some(r) = track.as_ref().and_then(|t| t.sky_rows()) {
                                    cam_u.sky_sh = r;
                                }
                            }
                            // the hills between the car and the sun (hills.rs)
                            if let Some(h) = track.as_ref().and_then(|t| t.hills.as_ref()).filter(|_| cam_u.clouds[5][1] > 0.5) {
                                let at = opts.track_drive.as_ref().map_or(eye, |td| td.matrices().0.transform_point3(Vec3::Y));
                                cam_u.clouds[5][1] = 2.0 - h.light(at);
                            }
                        }
                        // w: frame number mod 16, the car cutouts' dither shift
                        // (shader.wgsl cutout_drop; ditherTemporalOffset)
                        {
                            static N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
                            cam_u.clouds[5][3] = (N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) % 16) as f32;
                        }
                        let fx_ambient = cam_u.fx[0][0];
                        queue.write_buffer(&uniform_buf, 0, bytemuck::bytes_of(&cam_u));
                        // the particles drawn after TAA: no jitter (cam_u's
                        // view_proj is the drawn, jittered one)
                        {
                            let mut lu = cam_u;
                            lu.view_proj = view_proj.to_cols_array_2d();
                            fxg.set_late_camera(&queue, bytemuck::bytes_of(&lu));
                        }
                        drop(seg.replace(crate::bench::cpu("h4 track")));
                        if let Some(t) = track.as_ref() {
                            {
                                let _t = crate::bench::cpu("track update");
                                t.update(&queue, vp_draw, eye, lit, &cam_u);
                            }
                            // the animated props are posed while the passes are
                            // recorded, on a thread of their own, when those are
                            // (`par` below): the pose only has to be written
                            // before the frame is submitted
                            if par_enc_workers() > 0 {
                                anim_time = Some(crate::clouds::time());
                            } else {
                                let _t = crate::bench::cpu("track anim");
                                t.animate(&queue, crate::clouds::time());
                            }
                        }
                        // The sun and the scenery are static, so the shadow map
                        // only needs redrawing when its box moves - or every
                        // frame during a replay, where the cars cast.
                        // put back if the frame is abandoned (surface error)
                        // before any shadow pass is encoded
                        let shadow_state0 = (shadow_drawn, mid_drawn, shadow_invalid, shadow_cache_vp);
                        let light_vp = if hero_on {
                            car_light_matrix(lo, hi).0
                        } else if cached {
                            // the cache is redrawn when this cell changes
                            light_matrix_cell(focus, reach)
                        } else {
                            light_matrix(focus, reach)
                        };
                        // the moving cars' rows go up now that the near cascade's
                        // box is known: the cars inside it first (carcull.rs)
                        carcull.upload(&device, &queue, &meshes, Some(light_vp));
                        // ⚠ not on shadow_invalid: that is the CAR changing (its
                        // pose every 4th frame while driving, the driver, a
                        // livery), and the car is drawn over the cache every
                        // frame anyway - it redrew the scenery (~3 ms) every
                        // 4th frame. The matrix carries the cell and the sun.
                        // hero map + opponents: the near layer is the cache
                        // copy with the opponents on top, every frame. A
                        // change either way redraws the cache / the layer
                        // (no opponent shadows left baked in it)
                        // (free-roam traffic: moving casters, as opponents)
                        let hero_opp = dhero && (slot_gpu.len() > 1 || traffic.is_some());
                        if hero_opp != hero_opp_last {
                            hero_opp_last = hero_opp;
                            shadow_cache_vp = None;
                            if hero_opp && shadow_cache.is_none() {
                                shadow_cache = Some(make_shadow_cache(&device));
                            }
                        }
                        let cache_dirty = cached && shadow_cache_vp != Some(light_vp);
                        // where the moving cars are in the near map: only there
                        // it is not the cache's scenery (shadowpatch.rs)
                        let mut patch_now: Option<Vec<crate::shadowpatch::Rect>> = None;
                        if hero_opp && crate::shadowpatch::wanted() {
                            if patch.is_none() {
                                patch = shadow_cache.as_ref().map(|c| {
                                    let p = crate::shadowpatch::Patch::new(&device);
                                    let b = p.bind(&device, &c.1);
                                    (p, b)
                                });
                            }
                            let r = traffic_reach(&meshes, &traffic_gi);
                            patch_now = carcull.near_cars().map(|near| {
                                let mut at: Vec<(Vec3, f32)> = near.to_vec();
                                at.extend(traffic.iter().flat_map(|t| t.cars.iter()).map(|c| (c.body.w_axis.truncate(), r)));
                                crate::shadowpatch::rects(&at, &light_vp, shadow_dim)
                            });
                        }
                        let patch_old = patch_last.take().filter(|_| !cache_dirty && patch.is_some());
                        patch_last = patch_now;
                        // with the hero map the near layer IS the cache: only
                        // a new cell redraws it, the car changing does not
                        let every = crate::envc::var_os("EVOVIEW_SHADOW_EVERY_FRAME").is_some();
                        let shadow_dirty = shadows_on && if dhero { cache_dirty || every || hero_opp } else {
                            shadow_invalid || shadow_drawn != Some(light_vp) || shadow_cache.is_some()
                                || opts.playback.is_some() || every || traffic.is_some()
                        };
                        let (far_vp, far_focus) = far_map.drawing().unwrap_or((light_matrix_far(focus), focus));
                        let far_dirty = far_step != crate::farmap::Step::None;
                        if shadow_dirty {
                            let mut lu = cam_u;
                            lu.view_proj = light_vp.to_cols_array_2d();
                            queue.write_buffer(&light_buf, 0, bytemuck::bytes_of(&lu));
                            // with the cache only its redraw needs the culled
                            // set; the car on top is drawn whole
                            if let Some(c) = culler.as_mut().filter(|_| cache_dirty || !cached) {
                                // a caster under ~2 px on screen (EVOVIEW_SHADOW_PX)
                                // casts nothing visible
                                let px = crate::envc::var("EVOVIEW_SHADOW_PX").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(2.0);
                                let focal = view_proj.row(1).truncate().length() * rh as f32 * 0.5;
                                let tiny = (px > 0.0 && focal > 0.0).then(|| (eye, px / focal));
                                c.update_shadow(&device, &queue, 0, light_vp, focus, 0.0, tiny);
                            }
                            shadow_drawn = Some(light_vp);
                        }
                        if far_dirty {
                            let mut lu = cam_u;
                            lu.view_proj = far_vp.to_cols_array_2d();
                            queue.write_buffer(&pipes_all.light_buf_far, 0, bytemuck::bytes_of(&lu));
                            if let Some(t) = track.as_ref() {
                                t.update_far(&queue, far_vp);
                            }
                            if let Some(c) = culler.as_mut() {
                                if let crate::farmap::Step::Slice { k, n } = far_step {
                                    c.set_far_slice(k, n);
                                    far_back.get_or_insert_with(|| make_shadow_cache(&device));
                                } else {
                                    c.set_far_slice(0, 1);
                                }
                                // a far texel is ~1 m: casters under ~1.5 m
                                // across cannot show and are most of the count
                                c.update_shadow(&device, &queue, 1, far_vp, far_focus, 0.75, None);
                                far_map.count(far_step, c.casters(1));
                                crate::bench::note(|| format!("far shadow {far_step:?} {} rows", c.casters(1)));
                            }
                        }
                        // the middle cascade: snapped like the far one, scenery
                        // only while driving
                        let mid_vp = light_matrix_mid(focus_mid);
                        let mid_dirty = mid_on
                            && ((shadow_invalid && !cached) || mid_drawn != Some(mid_vp) || every);
                        if mid_dirty {
                            let mut lu = cam_u;
                            lu.view_proj = mid_vp.to_cols_array_2d();
                            queue.write_buffer(&pipes_all.light_x[0].0, 0, bytemuck::bytes_of(&lu));
                            if let Some(c) = culler.as_mut() {
                                // a mid texel is ~0.3 m, and its casters are far:
                                // drop those under EVOVIEW_SHADOW_MID_PX on screen
                                // (each redraw is a frame's spike)
                                let px = crate::envc::var("EVOVIEW_SHADOW_MID_PX").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(4.0);
                                let focal = view_proj.row(1).truncate().length() * rh as f32 * 0.5;
                                let tiny = (px > 0.0 && focal > 0.0).then(|| (eye, px / focal));
                                c.update_shadow(&device, &queue, 5, mid_vp, focus_mid, 0.3, tiny);
                            }
                            mid_drawn = Some(mid_vp);
                        }
                        // the lamps' maps (lampshadow.rs)
                        for (k, j) in lamp_jobs.iter().enumerate() {
                            let mut lu = cam_u;
                            lu.view_proj = j.vp.to_cols_array_2d();
                            queue.write_buffer(&pipes_all.light_x[2 + k].0, 0, bytemuck::bytes_of(&lu));
                            if let Some(t) = track.as_ref() {
                                t.update_lamp(&queue, k, j.vp);
                            }
                            if let Some(c) = culler.as_mut() {
                                // (what covers less than two texels casts nothing seen,
                                // and in a head light's beam less than six)
                                let focal = j.vp.row(1).truncate().length() * crate::lampshadow::dim() as f32 * 0.5;
                                c.update_shadow(&device, &queue, 6 + k, j.vp, j.at, 0.0, Some((j.at, if j.what == 5 { 3.0 } else { 1.0 } / focal)));
                            }
                        }
                        // the car's hero map: every frame, it is the car alone
                        if let Some(m) = hero_vp {
                            let mut lu = cam_u;
                            lu.view_proj = m.to_cols_array_2d();
                            queue.write_buffer(&pipes_all.light_x[1].0, 0, bytemuck::bytes_of(&lu));
                        }
                        if shadow_dirty || far_dirty || mid_dirty {
                            shadow_invalid = false;
                        }
                        // Build the overlay before the encoder exists, so the
                        // vertex upload is finished before the pass borrows it.
                        hud.begin(config.width, config.height);
                        // EVOVIEW_TRAFFIC_LANES=1: the traffic's lanes and cars'
                        // states over the frame (=n: within n m, default 120)
                        if let (Some(tr), Ok(v)) = (traffic.as_ref(), crate::envc::var("EVOVIEW_TRAFFIC_LANES")) {
                            let r = v.parse::<f32>().ok().filter(|r| *r > 1.0).unwrap_or(120.0);
                            tr.overlay(&mut hud, view_proj, eye, r);
                        }
                        // EVOVIEW_NO_HUD=1: clean frames (captures, GIFs)
                        if let Some(pb) = opts.playback.as_ref().filter(|_| crate::envc::var_os("EVOVIEW_NO_HUD").is_none()) {
                            let cur = last_pos.map(|p| {
                                ((p.0 as f32) / config.width as f32,
                                 (p.1 as f32) / config.height as f32)
                            });
                            // EVOVIEW_HUD_CURSOR=x,y (0..1): a pretend cursor, to
                            // capture hover states in bench shots
                            let cur = cur.or_else(|| crate::envc::var("EVOVIEW_HUD_CURSOR").ok().and_then(|v| {
                                let (x, y) = v.split_once(',')?;
                                Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
                            }));
                            if let Some(r) = rui.as_mut() {
                                let cam = rep_cam.name(follow, pb, drivers.get(watched).map(|d| d.0));
                                r.draw(&mut hud, &mut rcluster, &pb.replay, &drivers, watched, play_t, playing,
                                       if play_rev { -play_speed } else { play_speed }, &cam, cur, aspect, dt);
                            }
                            if let (Some((ci, model)), Some(pkg), true) = (drivers.get(watched).cloned(), opts.pkg.as_ref(), rep_snd_on) {
                                let want = model.to_ascii_lowercase();
                                if rep_snd_job.as_ref().map_or(false, |j| j.1.is_finished()) {
                                    let (m, h) = rep_snd_job.take().unwrap();
                                    match h.join() {
                                        Ok(SendSnd(Ok(mut s))) => {
                                            s.muted = rep_muted;
                                            s.volume = crate::envc::var("EVOVIEW_VOLUME").ok().and_then(|v| v.parse().ok()).unwrap_or(0.25);
                                            rep_snd = Some((m, s)); // (the old one released here)
                                        }
                                        Ok(SendSnd(Err(e))) => {
                                            eprintln!("replay sound {m}: {e}");
                                            rep_snd_failed.insert(m);
                                        }
                                        Err(_) => { rep_snd_failed.insert(m); }
                                    }
                                }
                                if rep_snd_job.is_none() && rep_snd.as_ref().map_or(true, |s| s.0 != want) && !rep_snd_failed.contains(&want) {
                                    let evs = pb.slots.iter().find(|s| s.cars.contains(&ci)).map_or(Vec::new(), |s| s.audio.clone());
                                    let (pkg, m) = (pkg.clone(), want.clone());
                                    if let Ok(h) = std::thread::Builder::new().name("replay sound".into())
                                        .spawn(move || SendSnd(crate::carsound::CarSound::new(&pkg, &m, &evs, None, None))) {
                                        rep_snd_job = Some((want.clone(), h));
                                    }
                                }
                                if let Some((m, s)) = rep_snd.as_mut() {
                                    let cam_fwd = view_forward(view_proj);
                                    let up_row = view_proj.row(1).truncate();
                                    let cam_up = (up_row - cam_fwd * up_row.dot(cam_fwd)).normalize_or_zero();
                                    // the watched car (while its model's sound is
                                    // the one loaded; silent while paused)
                                    let mine = *m == want && playing;
                                    let mut f = crate::carsound::replay_feed(&pb.replay, ci, play_t)
                                        .filter(|_| mine).unwrap_or_default();
                                    f.cam_pos = eye.to_array();
                                    f.cam_fwd = cam_fwd.to_array();
                                    f.cam_up = if cam_up == glam::Vec3::ZERO { [0.0, 1.0, 0.0] } else { cam_up.to_array() };
                                    f.onboard = INTERIOR.load(std::sync::atomic::Ordering::Relaxed);
                                    if !mine {
                                        f.car_pos = [0.0, -1.0e6, 0.0]; // (out of earshot)
                                    }
                                    // every other car as a voice, in a fixed order
                                    // (the watched one, and any not on track, far off)
                                    let feeds: Vec<Option<crate::carsound::Feed>> = drivers.iter().enumerate()
                                        .map(|(k, d)| if k == watched || !playing { None } else { crate::carsound::replay_feed(&pb.replay, d.0, play_t) })
                                        .collect();
                                    let cars: Vec<crate::carsound::AiCar> = drivers.iter().zip(feeds.iter()).map(|(d, fd)| crate::carsound::AiCar {
                                        name: "", model: &d.1,
                                        pos: fd.map_or([0.0, -1.0e6, 0.0], |x| x.car_pos),
                                        src: crate::carsound::AiSrc::Feed(fd.unwrap_or_default()),
                                    }).collect();
                                    s.update_ai(&cars, f.cam_pos, dt);
                                    s.update(&f, dt);
                                }
                            }
                        }
                        if let Some(td) = opts.track_drive.as_ref().filter(|_| !hud_off && crate::envc::var_os("EVOVIEW_NO_HUD").is_none()) {
                            let rig = td.rig.as_ref().map(|(rc, _)| rc);
                            // watching another car: its own speed, rpm, gear and pedals
                            let viewed = view_ai.and_then(|k| opts.race.as_ref().and_then(|r| r.ai.get(k))).filter(|a| a.td.pos.y > -1000.0);
                            let r = if let Some(a) = viewed {
                                let f = a.td.rig_feed();
                                crate::cluster::Reading {
                                    kmh: a.td.speed_kmh(),
                                    rpm: a.td.rpm,
                                    limiter: a.td.rpm_limit(),
                                    gear: a.td.gear,
                                    throttle: f.throttle,
                                    brake: f.brake,
                                    clutch: 0.0,
                                    handbrake: 0.0,
                                    stalled: false,
                                    on_limiter: false,
                                    engine: true,
                                    aux: false,
                                }
                            } else { crate::cluster::Reading {
                                kmh: td.speed_kmh(),
                                rpm: rig.map_or(td.rpm, |rc| rc.rpm),
                                limiter: td.rpm_limit(),
                                gear: rig.map_or(td.gear, |rc| rc.gear),
                                throttle: pedals.0,
                                brake: pedals.1,
                                clutch: pedals.2.unwrap_or_else(|| rig.map_or(0.0, |rc| 1.0 - rc.clutch_e)),
                                handbrake: rig.map_or(pedals.3, |rc| rc.hb.max(pedals.3)),
                                stalled: rig.map_or(false, |rc| !rc.running),
                                on_limiter: rig.map_or(false, |rc| rc.limiter_hit),
                                engine: true,
                                aux: true,
                            } };
                            cluster.draw(&mut hud, &r, aspect);
                            // online: the server's chat, bottom left - each line for 20 s,
                            // all of them while typing
                            if let Some(m) = opts.mp.as_ref() {
                                use crate::hud::{theme as t, Weight};
                                let typing = chat_input.is_some();
                                let lines: Vec<_> = m.chat().into_iter().filter(|c| typing || c.0 < 20.0).collect();
                                let sz = 0.022;
                                let lh = sz * 1.45;
                                // wrapped short of the radar (race.rs: its left edge is
                                // 0.5 - u(0.1) - u(0.42)); a long line ran under it
                                let right = (0.5 - (0.1 + 0.42) / aspect - 0.015).max(0.25);
                                // (sender, its colour, text, alpha, a continuation) per screen row
                                let mut rows: Vec<(String, [f32; 4], String, f32, bool)> = Vec::new();
                                for (age, who, msg, kind) in &lines {
                                    let a = if typing { 1.0 } else { (20.0 - age).clamp(0.0, 1.0) };
                                    let (pre, c) = if !who.is_empty() {
                                        (format!("{who}: "), if *kind == 3 || *kind == 4 { t::gold(a) } else { t::accent(a) })
                                    } else if *kind == 4 {
                                        ("server: ".to_string(), t::gold(a))
                                    } else {
                                        (String::new(), t::fg(a))
                                    };
                                    let mut avail = right - 0.02 - hud.label_w(&pre, sz, Weight::Semibold);
                                    let mut pre = Some(pre);
                                    let mut cur = String::new();
                                    for word in msg.split(' ') {
                                        let next = if cur.is_empty() { word.to_string() } else { format!("{cur} {word}") };
                                        if !cur.is_empty() && hud.label_w(&next, sz, Weight::Regular) > avail {
                                            let cont = pre.is_none();
                                            rows.push((pre.take().unwrap_or_default(), c, std::mem::replace(&mut cur, word.to_string()), a, cont));
                                            avail = right - 0.035;
                                        } else {
                                            cur = next;
                                        }
                                    }
                                    let cont = pre.is_none();
                                    rows.push((pre.take().unwrap_or_default(), c, cur, a, cont));
                                }
                                let mut y = 0.80 - lh * rows.len() as f32;
                                for (pre, c, text, a, cont) in &rows {
                                    let mut x = if *cont { 0.035 } else { 0.02 };
                                    if !pre.is_empty() {
                                        x += hud.label(pre, x, y, sz, Weight::Semibold, *c);
                                    }
                                    hud.label(text, x, y, sz, Weight::Regular, t::fg(*a));
                                    y += lh;
                                }
                                if let Some(line) = chat_input.as_ref() {
                                    let s = format!("say: {line}_");
                                    let w = hud.label_w(&s, sz, Weight::Regular).max(0.25);
                                    hud.panel(0.012, 0.805, w + 0.016, lh + 0.008, 6.0, t::panel(0.7), t::line(0.6));
                                    hud.label(&s, 0.02, 0.81, sz, Weight::Regular, t::fg(1.0));
                                }
                            }
                            // online and the connection is gone: say so, plainly -
                            // evoview drives on, and that looked like single player
                            if let Some(why) = opts.mp.as_ref().and_then(|m| m.lost()) {
                                use crate::hud::{theme as t, Weight};
                                let s = format!("Disconnected from the server ({why}) - driving offline");
                                let sz = 0.024;
                                let w = hud.label_w(&s, sz, Weight::Semibold);
                                hud.panel(0.5 - w * 0.5 - 0.014, 0.095, w + 0.028, sz * 2.0, 8.0, t::red(0.85), t::line(0.6));
                                hud.label(&s, 0.5 - w * 0.5, 0.095 + sz * 0.5, sz, Weight::Semibold, t::fg(1.0));
                            }
                            // online: whose car the camera follows
                            if let (Some(k), Some(m), true) = (view_ai, opts.mp.as_ref(), viewed.is_some()) {
                                if let Some((n, car, name)) = m.who(k) {
                                    use crate::hud::{theme as t, Weight};
                                    let s = [format!("#{n}"), name, car].into_iter().filter(|x| !x.is_empty())
                                        .collect::<Vec<_>>().join("  ·  ");
                                    let sz = 0.026;
                                    let w = hud.label_w(&s, sz, Weight::Semibold);
                                    hud.panel(0.5 - w * 0.5 - 0.012, 0.035, w + 0.024, sz * 1.9, 8.0, t::panel(0.6), t::line(0.5));
                                    hud.label(&s, 0.5 - w * 0.5, 0.035 + sz * 0.45, sz, Weight::Semibold, t::fg(1.0));
                                }
                            }
                            // the start lights and the radar (race.rs)
                            if let Some(rc) = opts.race.as_ref() {
                                rc.draw_hud(&mut hud, td, view_ai.filter(|_| viewed.is_some()), aspect);
                            }
                            // brake bias / TC / ABS beside it, in the same style
                            if let Some(rc) = rig {
                                crate::aids::draw(&mut hud, rc, aid_pop, aspect, cluster.rect(aspect));
                            }
                        }
                        // sitting left of the middle, the mirror is at the top
                        // right, where the lap panel would cover it
                        let mirror_right = follow != crate::camera::Follow::Free
                            && car_cams.get(cam_sel).map_or(false, |c| (c.mode == 1 || c.mode == 4) && c.pos[0] > 0.1);
                        if let Some(l) = opts.laps.as_mut() {
                            l.left = mirror_right;
                        }
                        if let (Some(l), true) = (opts.laps.as_ref(), opts.track_drive.is_some() && !hud_off && crate::envc::var_os("EVOVIEW_NO_HUD").is_none()) {
                            l.draw(&mut hud, aspect);
                            if let Some(p) = opts.pits.as_mut() {
                                p.sign_right = if mirror_right { 1.0 - 0.02 / aspect } else { crate::laps::panel_rect(aspect).0 - 0.012 / aspect };
                            }
                        }
                        if let (Some(p), Some(td)) = (opts.pits.as_ref(), opts.track_drive.as_ref()) {
                            if !hud_off && crate::envc::var_os("EVOVIEW_NO_HUD").is_none() {
                                p.draw(&mut hud, td, view_proj, aspect);
                            }
                        }
                        for cmd in pause_pending.drain(..) {
                            if pause_cmd(cmd, &mut pause, &mut opts) {
                                elwt.exit();
                            }
                        }
                        if opts.track_drive.is_some() {
                            pause.draw(&mut hud, aspect);
                        }
                        let hud_n = hud.upload(&device, &queue);
                        // (a map's picture for its page: into a texture of its own)
                        let unseen = opts.edit.as_mut().and_then(|ed| ed.picture_target(&device, config.width, config.height, config.format));
                        let unseen = unseen.as_deref();
                        let frame = match unseen.or(bench_rt.as_ref()) {
                            Some(_) => None,
                            None => match surface.get_current_texture() {
                                Ok(f) => Some(f),
                                Err(_) => {
                                    // ⚠ nothing was drawn: the cascades must
                                    // not count as redrawn on their new matrices
                                    (shadow_drawn, mid_drawn, shadow_invalid, shadow_cache_vp) = shadow_state0;
                                    patch_last = None;
                                    far_map = far_state0;
                                    surface.configure(&device, &config);
                                    return;
                                }
                            },
                        };
                        let target = match (frame.as_ref(), unseen.or(bench_rt.as_ref())) {
                            (Some(f), _) => &f.texture,
                            (None, Some(t)) => t,
                            (None, None) => unreachable!(),
                        };
                        drop(seg.replace(crate::bench::cpu("h5 encoder")));
                        let view = target.create_view(&Default::default());
                        let mut enc = device.create_command_encoder(&Default::default());
                        // command buffers finished before `enc`'s, in submit order
                        let mut cmd_bufs: Vec<wgpu::CommandBuffer> = Vec::new();
                        let mut motion_recorded: Option<(Option<wgpu::CommandBuffer>, Vec<(usize, &'static str)>)> = None;
                        // the frame's way to the submit thread while its passes are
                        // recorded on workers (submit.rs), and the place in the
                        // frame's order of this thread's next command buffer
                        let mut sub_tx: Option<crate::submit::FrameTx> = None;
                        let mut sub_seq;
                        // records the motion vectors (set up with the passes below)
                        let rec_motion;
                        let encode_t = crate::bench::cpu("encode");
                        drop(seg.take());
                        if let Some(b) = bench.as_mut() {
                            b.begin(&mut enc);
                            crate::vram::touch_hog(&device, &mut enc, b.frame());
                        }
                        // (the effects and the dash screens: on a worker beside the
                        // passes when those are recorded on threads - see `par`)
                        let fx_par = track.is_some() && par_job(0);
                        // (a map being edited: the car is parked out of sight, its
                        // screens and lamps with it)
                        let parked = crate::edit::editing();
                        if !fx_par && !parked {
                            fxg.update(&device, &queue, &mut enc, car_fx.as_deref(), &fxst, dt, [eye.x, eye.y, eye.z]);
                            if let Some(b) = bench.as_mut() { b.mark(&mut enc, "fx"); }
                        }
                        if let Some(t) = track.as_ref() {
                            t.cloud_map_pass(&mut enc);
                            crate::bench::mark(&mut enc, "cloudmap");
                            t.sky_pano_pass(&queue, &mut enc);
                            crate::bench::mark(&mut enc, "skypano");
                        }
                        {
                            let clear = if opts.start_fly {
                                wgpu::Color { r: 0.55, g: 0.68, b: 0.88, a: 1.0 }
                            } else {
                                { let c = crate::grade::studio_clear_scaled(fx_ambient); wgpu::Color { r: c[0], g: c[1], b: c[2], a: 1.0 } }
                            };
                            let main_out = match taa.as_ref() {
                                Some(t) if taa_on => &t.cur,
                                _ => &view,
                            };
                            let color = if samples > 1 {
                                wgpu::RenderPassColorAttachment {
                                    view: &targets.msaa,
                                    resolve_target: Some(main_out),
                                    ops: wgpu::Operations {
                                        load: wgpu::LoadOp::Clear(clear),
                                        store: wgpu::StoreOp::Store,
                                    },
                                }
                            } else {
                                wgpu::RenderPassColorAttachment {
                                    view: main_out,
                                    resolve_target: None,
                                    ops: wgpu::Operations {
                                        load: wgpu::LoadOp::Clear(clear),
                                        store: wgpu::StoreOp::Store,
                                    },
                                }
                            };
                            // jobs: (layer, target, clear, what) - what 0 all,
                            // 1 the scenery only (the cache), 2 the cars only,
                            // 3 the opponents only (carcull's meshes), 4 the
                            // player's car only (the hero map), 5 all but it
                            let mut jobs: Vec<(usize, &wgpu::TextureView, bool, u8)> = Vec::new();
                            if shadow_dirty {
                                match shadow_cache.as_ref().filter(|_| !dhero || hero_opp) {
                                    Some((_, cv)) => {
                                        if cache_dirty {
                                            jobs.push((0, cv, true, 1));
                                        }
                                        jobs.push((0, &shadow_layers[0], false, if dhero { 3 } else { 2 }));
                                    }
                                    None => jobs.push((0, &shadow_layers[0], true, if dhero { 1 } else { 0 })),
                                }
                            }
                            // ⚠ replays too draw them scenery only: they are
                            // redrawn only when their snap cell moves, so cars
                            // baked in stayed as shadows where the grid stood
                            // (the near cascade, redrawn every frame, has them)
                            let far_what = if cached || opts.playback.is_some() { 1 } else { 0 };
                            let far_done = matches!(far_step, crate::farmap::Step::Slice { k, n } if k + 1 == n);
                            match (far_step, far_back.as_ref()) {
                                (crate::farmap::Step::Slice { k, .. }, Some((_, v))) => jobs.push((1, v, k == 0, far_what)),
                                (crate::farmap::Step::None, _) => {}
                                _ => jobs.push((1, &shadow_layers[1], true, far_what)),
                            }
                            if mid_dirty {
                                jobs.push((LAYER_MID as usize, &shadow_layers[LAYER_MID as usize], true, far_what));
                            }
                            if hero_vp.is_some() {
                                jobs.push((LAYER_HERO as usize, &hero_shadow, true, 4));
                            }
                            for (k, j) in lamp_jobs.iter().enumerate() {
                                jobs.push((LAYER_HERO as usize + 1 + k, &lamp_maps.layers[j.map], true, j.what));
                            }
                            if cache_dirty && shadow_dirty {
                                shadow_cache_vp = Some(light_vp);
                            }
                            // The frame's passes are recorded by several threads, each
                            // into its own command encoder, and submitted in the order
                            // they were recorded one after the other before: the same
                            // commands in the same order, in a fraction of the wall
                            // time (the recording was 7.6 ms of a 23-car lobby's frame
                            // and 12 ms with 69 different cars, all on this thread).
                            // What a pass changes (culled views, uniforms, the mirrors'
                            // and the probe's turn) is done here first; the recording
                            // itself only reads. EVOVIEW_PAR_ENC=0: one thread, one
                            // encoder, as before; =N: at most N worker threads.
                            let par_workers = par_enc_workers();
                            let par = track.is_some() && par_workers > 0;
                            // the main camera's focal length in pixels (mirror / probe LODs)
                            let main_focal = view_proj.row(1).truncate().length() * rh as f32 * 0.5;
                            // one glass mirror a frame in turn, and the rear-view
                            // camera screen every frame: the track behind, through
                            // the track pipelines with each one's camera (its own
                            // track view and cull set, as both draw this frame)
                            let mut mirror_jobs: Vec<(usize, usize, usize)> = Vec::new();
                            if let (Some(mr), Some(t), Some(td)) = (mirrors.as_mut(), track.as_ref(), opts.track_drive.as_ref()) {
                                let _t = crate::bench::cpu("enc mirror");
                                let body = if drive_mode == 4 { td.body_flat() } else { td.matrices().0 };
                                // Only what the main camera can see: a mirror facing away
                                // or off screen is skipped (each one's camera, its cull and
                                // the whole track again: ~1 ms each at 3440x1440). Seen
                                // from outside the car, the centre mirror and the rear-view
                                // screen sit behind the roof and tinted glass: every 4th
                                // frame. EVOVIEW_MIRROR_SEEN=0: always drawn.
                                // (watching another player: outside our car)
                                let watching = view_ai.and_then(|k| opts.race.as_ref().and_then(|r| r.ai.get(k)))
                                    .map_or(false, |a| a.td.pos.y > -1000.0);
                                let inside = follow != crate::camera::Follow::Free && !watching
                                    && car_cams.get(cam_sel).map_or(false, |c| c.mode == 1 || c.mode == 4);
                                let all = crate::envc::var("EVOVIEW_MIRROR_SEEN").map_or(false, |v| v == "0");
                                // the chase and TV cameras, and a free one that is
                                // not in the driver's seat: no picture in the mirrors
                                // (EVOVIEW_MIRROR_SEEN=1: as from inside)
                                let outside = (watching || if follow == crate::camera::Follow::Free { !mr.in_cabin(body, eye) }
                                        else { car_cams.get(cam_sel).map_or(true, |c| c.drivable && c.mode == 2) })
                                    && crate::envc::var_os("EVOVIEW_MIRROR_SEEN").is_none();
                                let outside = mr.set_outside(outside);
                                let seen = |mr: &crate::mirrors::Mirrors, i: usize| all || mr.seen(i, body, vp_draw, eye);
                                // ⚠ the centre mirror's outside cadence counts its
                                // OWN turns: on the global frame tick, with 2 or 4
                                // glass mirrors the two counters never lined up
                                // and it was never refreshed from outside
                                let glass = mr.due().filter(|&i| (!outside || mr.is_shared(i)) && seen(mr, i)
                                    && (all || inside || !matches!(mr.list[i].def.kind, 0 | 5) || {
                                        centre_tick = centre_tick.wrapping_add(1);
                                        // (of the shared one's turns: every 8th frame; every
                                        // 16th from the chase and TV cameras, when a small
                                        // screen in the cabin alone shows it)
                                        centre_tick % if outside { 8 } else { 4 } == 1
                                    }));
                                let cam = mr.camera().filter(|&i| seen(mr, i) && (all || inside || mirror_tick % 4 == 0));
                                mirror_tick = mirror_tick.wrapping_add(1);
                                let due = [glass.map(|i| (i, 2usize, 1usize)), cam.map(|i| (i, 4, 3))];
                                for (i, slot, view) in due.into_iter().flatten() {
                                    // sized to the glass on screen; off screen, not drawn
                                    if !mr.fit(&device, i, body, view_proj, config.height) {
                                        continue;
                                    }
                                    let (mvp, meye) = mr.view(&queue, i, body);
                                    if let Some(c) = culler.as_mut() {
                                        // a mirror is ~200 px tall: whatever covers under
                                        // ~1.5 of its pixels is only draw calls
                                        let focal = mvp.row(1).truncate().length() * mr.list[i].height as f32 * 0.5;
                                        let tiny = (focal > 0.0).then(|| (meye, 1.5 / focal));
                                        let fov = 2.0 * (1.0 / mvp.row(1).truncate().length()).atan();
                                        c.update_view(&device, &queue, slot, mvp, meye, 0.0, tiny, view_lod_scale(main_focal, focal),
                                            game_lods().then(|| crate::cull::Side::mirror(fov)));
                                    }
                                    t.update_mirror(&queue, mvp, meye, view == 3);
                                    // the other cars in it (with screen-space
                                    // reflections on their pipelines have targets
                                    // a mirror has not)
                                    if !crate::ssr::active() {
                                        let k = (view == 3) as usize;
                                        let fov = 2.0 * (1.0 / mvp.row(1).truncate().length()).atan();
                                        carcull.side(&device, &queue, &meshes, k, mvp, meye, crate::cull::Side::mirror(fov).lod(), crate::carcull::MIRROR_FAR);
                                        if carcull.side_draws(k).is_some() {
                                            // (eye.w 2: shader.wgsl's plain variant)
                                            let mut u = Uniforms { view_proj: mvp.to_cols_array_2d(), eye: [meye.x, meye.y, meye.z, 2.0], ..cam_u };
                                            // (no copy of the picture: what drops and frosted
                                            // glass bend is the main view's)
                                            u.rain[17][2] = 0.0;
                                            queue.write_buffer(&pipes_all.side[k].0, 0, bytemuck::bytes_of(&u));
                                        }
                                    }
                                    mirror_jobs.push((i, slot, view));
                                }
                            }
                            // one reflection-probe face a frame, from the middle
                            // of the car, through the track pipelines again
                            let mut probe_job: Option<usize> = None;
                            // (from the driver's seat every second one is the cabin's)
                            let mut cabin_job: Option<usize> = None;
                            if let (Some(cp), Some(t), Some(td)) = (cabin_probe.as_mut(), track.as_ref(), opts.track_drive.as_ref()) {
                                let body = if drive_mode == 4 { td.body_flat() } else { td.matrices().0 };
                                cabin_turn = !cabin_turn && probe.as_ref().is_some_and(|p| p.ready()) && crate::probe::in_car(body, eye);
                                if cabin_turn {
                                    let face = cp.due();
                                    let (cvp, ceye) = crate::probe::Probe::cabin_view(face, body, &cabin_at);
                                    t.update_probe(&queue, cvp, ceye);
                                    // (eye.w 3: shader.wgsl's cube pass; the light as it
                                    // is, unexposed, like the outer cube)
                                    let mut u = Uniforms { view_proj: cvp.to_cols_array_2d(), eye: [ceye.x, ceye.y, ceye.z, 3.0], ..cam_u };
                                    u.grade[0] = 1.0;
                                    u.rain[17][2] = 0.0;
                                    u.cabin = [0.0; 4];
                                    queue.write_buffer(&pipes_all.cabin_cam.0, 0, bytemuck::bytes_of(&u));
                                    cabin_job = Some(face);
                                }
                            }
                            let probe_face = probe.as_mut().filter(|_| cabin_job.is_none()).and_then(|p| p.due_paced());
                            if let (Some(pr), Some(t), Some(td), Some(face)) = (probe.as_ref(), track.as_ref(), opts.track_drive.as_ref(), probe_face) {
                                let _t = crate::bench::cpu("enc probe");
                                let body = if drive_mode == 4 { td.body_flat() } else { td.matrices().0 };
                                let pos = crate::probe::centre(body);
                                let (pvp, peye) = crate::probe::Probe::view(face, pos);
                                if let Some(c) = culler.as_mut() {
                                    // whatever covers under ~2 face pixels is only draw calls
                                    let focal = pr.size as f32 * 0.5;
                                    c.update_view(&device, &queue, 3, pvp, peye, 0.0, Some((peye, 2.0 / focal)), view_lod_scale(main_focal, focal),
                                        game_lods().then_some(crate::cull::Side::Cube));
                                    t.set_half_lost(c.half_lost());
                                }
                                t.update_probe(&queue, pvp, peye);
                                probe_job = Some(face);
                            }
                            // (plain views of what the recording reads: the texture
                            // cache inside `materials` is the render thread's alone)
                            let mat_groups: &[wgpu::BindGroup] = &materials.groups;
                            let mat_blend: &[Blend] = &materials.blend;
                            let no_shadow: Vec<bool> = if jobs.is_empty() { Vec::new() }
                                else { (0..mat_groups.len()).map(|mi| materials.casts_no_shadow(mi)).collect() };
                            let (meshes_r, carcull_r, culler_r, track_r, mirrors_r, probe_r, ssr_r) =
                                (&meshes[..], &carcull, culler.as_ref(), track.as_ref(), mirrors.as_ref(), probe.as_ref(), ssr.as_ref());
                            let cabin_r = cabin_probe.as_ref();
                            static SHADOW_MERGE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
                            let shadow_merge = *SHADOW_MERGE.get_or_init(|| crate::envc::var("EVOVIEW_SHADOW_MERGE").map_or(true, |v| v != "0"));
                            let rec_shadow = |enc: &mut wgpu::CommandEncoder| {
                            let _t = crate::bench::cpu("enc shadow");
                            let (meshes, carcull, culler, track) = (meshes_r, carcull_r, culler_r, track_r);
                            for &(layer, target, clear_it, what) in &jobs {
                                if layer == 0 && (what == 2 || what == 3 && patch_old.is_none()) {
                                    // the cached scenery into the live cascade
                                    if let Some((ct, _)) = shadow_cache.as_ref() {
                                        enc.copy_texture_to_texture(
                                            ct.as_image_copy(),
                                            wgpu::ImageCopyTexture { texture: &shadow_tex, mip_level: 0,
                                                origin: wgpu::Origin3d { x: 0, y: 0, z: 0 }, aspect: wgpu::TextureAspect::All },
                                            wgpu::Extent3d { width: shadow_dim, height: shadow_dim, depth_or_array_layers: 1 });
                                    }
                                }
                                let mut sp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                    label: Some(["shadow", "shadow (far)", "shadow (mid)", "shadow (hero)", "shadow (lamp)"][layer.min(4)]),
                                    color_attachments: &[],
                                    depth_stencil_attachment: Some(
                                        wgpu::RenderPassDepthStencilAttachment {
                                            view: target,
                                            depth_ops: Some(wgpu::Operations {
                                                load: if clear_it { wgpu::LoadOp::Clear(1.0) } else { wgpu::LoadOp::Load },
                                                store: wgpu::StoreOp::Store,
                                            }),
                                            stencil_ops: None,
                                        },
                                    ),
                                    ..Default::default()
                                });
                                if let (Some((p, b)), Some(at), 3) = (patch.as_ref(), patch_old.as_ref(), what) {
                                    p.draw(&mut sp, b, at, shadow_dim);
                                }
                                sp.set_pipeline(&pipes_all.shadow);
                                sp.set_bind_group(0, match layer {
                                    0 => &pipes_all.light_bind_group,
                                    1 => &pipes_all.light_bind_group_far,
                                    l => &pipes_all.light_x[l - 2].1,
                                }, &[]);
                                // the culler's slot for this cascade (5: the middle one)
                                let cslot = if layer == LAYER_MID as usize { 5 } else if layer > LAYER_HERO as usize { layer + 2 } else { layer };
                                // this map's light box: a moving car's mesh whose
                                // cars all lie outside it casts nothing here
                                let layer_vp = match layer {
                                    0 => Some(light_vp),
                                    1 => Some(far_vp),
                                    l if l == LAYER_MID as usize => Some(mid_vp),
                                    l if l > LAYER_HERO as usize => Some(lamp_jobs[l - LAYER_HERO as usize - 1].vp),
                                    _ => hero_vp,
                                };
                                sp.set_bind_group(2, bone_bg, &[]);
                                let (mut n_mesh, mut n_draw) = (0u64, 0u64);
                                let mut group_set = false;
                                let mut pipe_track: Option<u8> = Some(1);
                                let mut geo_bound: *const wgpu::Buffer = std::ptr::null();
                                let mut inst_bound: *const wgpu::Buffer = std::ptr::null();
                                for (mi_mesh, m) in meshes.iter().enumerate() {
                                    if Some(mi_mesh) == ground_mesh {
                                        continue;
                                    }
                                    // free-roam traffic moves: it casts with the cars
                                    // (2) and the opponents (3) over the cached
                                    // scenery, never into the scenery itself (1),
                                    // the far / mid maps (redrawn per cell) or the
                                    // player's hero map (4)
                                    let traf = is_traffic.get(mi_mesh).copied().unwrap_or(false);
                                    if traf && (what == 1 || what == 4 || layer == 1 || layer == LAYER_MID as usize) {
                                        continue;
                                    }
                                    // track geometry carries its extra stream, the car not
                                    if (what == 1 && m.extra.is_none()) || ((2..5).contains(&what) && m.extra.is_some() && !traf) {
                                        continue;
                                    }
                                    // opponents (carcull's) vs the player's car
                                    if (what == 3 && !carcull.manages(mi_mesh) && !traf) || (what == 4 && carcull.manages(mi_mesh))
                                        || (what == 5 && m.extra.is_none() && !carcull.manages(mi_mesh)) {
                                        continue;
                                    }
                                    if m.extra.is_none() && m.instance_count > 0
                                        && layer_vp.map_or(false, |lv| !carcull.casts_into(mi_mesh, lv)) {
                                        continue;
                                    }
                                    // culled to the light's box; casters
                                    // off camera still cast
                                    let (inst_buf, n, first) = match culler.filter(|_| layer != LAYER_HERO as usize)
                                        .and_then(|c| c.shadow(cslot, mi_mesh)) {
                                        Some((b, n)) => (b.unwrap_or(&m.instances), n, 0),
                                        // (a moving car's mesh: its rows may be in
                                        // carcull's one buffer)
                                        // (and into the near map, only its cars
                                        // inside that map's box cast)
                                        None => match carcull.rows(mi_mesh) {
                                            Some((b, _, first)) => (b, carcull.near_count(mi_mesh).filter(|_| layer == 0)
                                                .unwrap_or(m.instance_count), first),
                                            None => (&m.instances, m.instance_count, 0),
                                        },
                                    };
                                    if n == 0 {
                                        continue;
                                    }
                                    // track geometry carries its extra stream; cars do not
                                    // (2: with its bones as a stream of their own)
                                    let kind = if m.split.is_some() { 2u8 } else { m.extra.is_some() as u8 };
                                    if pipe_track != Some(kind) {
                                        sp.set_pipeline([&pipes_all.shadow_car, &pipes_all.shadow, &pipes_all.shadow_split][kind as usize]);
                                        pipe_track = Some(kind);
                                        geo_bound = std::ptr::null();
                                    }
                                    // (track meshes share their buffers with their
                                    // neighbours, and the moving cars their rows)
                                    let geo = m.split.as_ref().map_or(&m.vertices, |s| &s.0);
                                    if !std::ptr::eq(geo_bound, std::sync::Arc::as_ptr(geo)) {
                                        sp.set_vertex_buffer(0, geo.slice(..));
                                        if let Some((_, bones)) = m.split.as_ref() {
                                            sp.set_vertex_buffer(2, bones.slice(..));
                                        }
                                        sp.set_index_buffer(m.indices.slice(..),
                                                            wgpu::IndexFormat::Uint32);
                                        geo_bound = std::sync::Arc::as_ptr(geo);
                                    }
                                    if !std::ptr::eq(inst_bound, inst_buf) {
                                        sp.set_vertex_buffer(1, inst_buf.slice(..));
                                        inst_bound = inst_buf;
                                    }
                                    n_mesh += 1;
                                    // These pipelines are depth only and read nothing
                                    // of the material (no fragment stage; vs_main takes
                                    // the camera, the bones and the instance): one
                                    // material group stays bound because the layout
                                    // has one, and a mesh's casting batches that follow
                                    // each other in the index buffer are one draw (a
                                    // car mesh is ~7 batches: 7 binds + 7 draws before).
                                    // EVOVIEW_SHADOW_MERGE=0: a draw per batch.
                                    let mut run: Option<(u32, u32)> = None;
                                    for &(start, count, mi) in &m.draws {
                                        if mat_blend.get(mi).copied()
                                            .unwrap_or(Blend::Opaque).transparent()
                                            || no_shadow.get(mi).copied().unwrap_or(false)
                                            // track cutouts: alpha-tested below
                                            || track.map_or(false, |t| t.casts_cutout(mi)) {
                                            continue;
                                        }
                                        if !shadow_merge {
                                            sp.set_bind_group(1, &mat_groups[mi], &[]);
                                            sp.draw_indexed(start..start + count, 0, first..first + n);
                                            n_draw += 1;
                                            continue;
                                        }
                                        if !group_set {
                                            sp.set_bind_group(1, &mat_groups[mi], &[]);
                                            group_set = true;
                                        }
                                        run = match run {
                                            Some((a, b)) if b == start => Some((a, start + count)),
                                            Some((a, b)) => {
                                                sp.draw_indexed(a..b, 0, first..first + n);
                                                n_draw += 1;
                                                Some((start, start + count))
                                            }
                                            None => Some((start, start + count)),
                                        };
                                    }
                                    if let Some((a, b)) = run {
                                        sp.draw_indexed(a..b, 0, first..first + n);
                                        n_draw += 1;
                                    }
                                }
                                crate::bench::count("shadow meshes", n_mesh);
                                crate::bench::count("shadow draws", n_draw);
                                if let Some(t) = track.filter(|_| what < 2 || what == 5) {
                                    t.draw_shadow_cutouts(&mut sp, layer, meshes, &|gi| {
                                        let m = &meshes[gi];
                                        // (traffic: not into cached maps, as above)
                                        if is_traffic.get(gi).copied().unwrap_or(false) && (what == 1 || layer != 0) {
                                            return (&m.instances, 0);
                                        }
                                        match culler.and_then(|c| c.shadow(cslot, gi)) {
                                            Some((b, n)) => (b.unwrap_or(&m.instances), n),
                                            None => (&m.instances, m.instance_count),
                                        }
                                    });
                                }
                                drop(sp);
                                // the finished far map takes the old one's place
                                if let Some((ft, _)) = far_back.as_ref().filter(|_| layer == 1 && far_done) {
                                    enc.copy_texture_to_texture(
                                        ft.as_image_copy(),
                                        wgpu::ImageCopyTexture { texture: &shadow_tex, mip_level: 0,
                                            origin: wgpu::Origin3d { x: 0, y: 0, z: 1 }, aspect: wgpu::TextureAspect::All },
                                        wgpu::Extent3d { width: shadow_dim, height: shadow_dim, depth_or_array_layers: 1 });
                                }
                                crate::bench::mark(enc, ["shadow near", "shadow far", "shadow mid", "shadow hero", "shadow lamps"][layer.min(4)]);
                            }
                            crate::bench::mark(enc, "shadow");
                            };
                            // the cars in a mirror: their solid parts, then
                            // their windows over what is behind them
                            let side_cars = |mp: &mut wgpu::RenderPass<'_>, k: usize, glass: bool| {
                                let Some((rows, draws)) = carcull_r.side_draws(k).filter(|_| !crate::ssr::active()) else { return };
                                mp.set_bind_group(0, &pipes_all.side[k].1, &[]);
                                mp.set_bind_group(2, bone_bg, &[]);
                                mp.set_vertex_buffer(1, rows.slice(..));
                                // (over the road, under the windows: the shadows
                                // on the ground and the decals)
                                let phases: &[Blend] = if glass { &[Blend::Alpha, Blend::Glass] } else { &[Blend::Opaque, Blend::Cutout] };
                                for &want in phases {
                                    mp.set_pipeline(if want == Blend::Alpha { blended } else { pipeline });
                                    for &(gi, first, n) in draws {
                                        let m = &meshes_r[gi];
                                        let mut bound = false;
                                        for &(start, count, mi) in &m.draws {
                                            if mat_blend.get(mi).copied().unwrap_or(Blend::Opaque) != want {
                                                continue;
                                            }
                                            if !bound {
                                                mp.set_vertex_buffer(0, m.vertices.slice(..));
                                                mp.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                                                bound = true;
                                            }
                                            mp.set_bind_group(1, &mat_groups[mi], &[]);
                                            if want == Blend::Glass {
                                                mp.set_pipeline(&pipes_all.glass_tint);
                                                mp.draw_indexed(start..start + count, 0, first..first + n);
                                                mp.set_pipeline(&pipes_all.glass_add);
                                            }
                                            mp.draw_indexed(start..start + count, 0, first..first + n);
                                        }
                                    }
                                }
                            };
                            let rec_mirror = |enc: &mut wgpu::CommandEncoder| {
                                let _t = crate::bench::cpu("enc mirror");
                                if let (Some(mr), Some(t)) = (mirrors_r, track_r) {
                                    for &(i, slot, view) in &mirror_jobs {
                                        let m = &mr.list[i];
                                        let mut mp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                            label: Some("mirror"),
                                            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                                                view: if mr.samples() > 1 { &m.msaa } else { &m.resolve },
                                                resolve_target: (mr.samples() > 1).then_some(&m.resolve),
                                                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(clear), store: wgpu::StoreOp::Store },
                                            })],
                                            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                                view: &m.depth,
                                                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                                                stencil_ops: None,
                                            }),
                                            ..Default::default()
                                        });
                                        let cul = culler_r;
                                        for phase in [Blend::Opaque, Blend::Cutout, Blend::Alpha] {
                                            if phase == Blend::Alpha {
                                                t.draw_sky_view(&mut mp, view);
                                            }
                                            t.draw_phase_view(&mut mp, meshes_r, phase,
                                                &|gi, n| cul.and_then(|c| c.shadow(slot, gi)).map_or(n, |s| s.1),
                                                &|gi| cul.and_then(|c| c.shadow(slot, gi)).and_then(|s| s.0),
                                                view);
                                            if phase != Blend::Cutout {
                                                side_cars(&mut mp, (view == 3) as usize, phase == Blend::Alpha);
                                            }
                                        }
                                        drop(mp);
                                        mr.mips(enc, i);
                                        crate::bench::mark(enc, if view == 3 { "mirror cam" } else { "mirror glass" });
                                    }
                                }
                                crate::bench::mark(enc, "mirror");
                            };
                            let one_cabin: Vec<bool> = if cabin_job.is_some() { materials.uniforms.iter().map(one_sided).collect() } else { Vec::new() };
                            let (one_cabin, driver_r) = (&one_cabin[..], &driver_meshes);
                            let own_r = slot_gpu.first().map_or(&[][..], |(b, _)| &b[..]);
                            let rec_probe = |enc: &mut wgpu::CommandEncoder| {
                                let _t = crate::bench::cpu("enc probe");
                                // the cabin's: the sky and the car's own body round the
                                // seats, without who sits in it
                                if let (Some(pr), Some(t), Some(face)) = (cabin_r, track_r, cabin_job) {
                                    {
                                        let mut pp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                            label: Some("cabin cube"),
                                            color_attachments: &[Some(pr.attachment(face, clear))],
                                            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                                view: pr.depth(),
                                                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                                                stencil_ops: None,
                                            }),
                                            ..Default::default()
                                        });
                                        pp.set_bind_group(0, &pipes_all.cabin_cam.1, &[]);
                                        pp.set_bind_group(2, bone_bg, &[]);
                                        let mut side = 2usize;
                                        for &gi in own_r.iter().filter(|gi| !driver_r.contains(gi)) {
                                            let m = &meshes_r[gi];
                                            let n = culler_r.map_or(m.instance_count, |c| c.count(gi, m.instance_count));
                                            if n == 0 || m.extra.is_some() {
                                                continue;
                                            }
                                            let (inst, first) = carcull_r.rows(gi).map_or((&m.instances, 0), |(b, _, f)| (b, f));
                                            pp.set_vertex_buffer(0, m.vertices.slice(..));
                                            pp.set_vertex_buffer(1, inst.slice(..));
                                            pp.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                                            for &(start, count, mi) in &m.draws {
                                                if !matches!(mat_blend.get(mi).copied().unwrap_or(Blend::Opaque), Blend::Opaque | Blend::Cutout) {
                                                    continue;
                                                }
                                                let one = one_cabin.get(mi).copied().unwrap_or(false) as usize;
                                                if one != side {
                                                    pp.set_pipeline(if one == 1 { &pipes_all.one_side[0] } else { pipeline });
                                                    side = one;
                                                }
                                                pp.set_bind_group(1, &mat_groups[mi], &[]);
                                                pp.draw_indexed(start..start + count, 0, first..first + n);
                                            }
                                        }
                                        t.draw_sky_view(&mut pp, 2);
                                    }
                                    pr.filter(enc, face);
                                    crate::bench::mark(enc, "probe");
                                }
                                if let (Some(pr), Some(t), Some(face)) = (probe_r, track_r, probe_job) {
                                    {
                                        let mut pp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                            label: Some("reflection probe"),
                                            color_attachments: &[Some(pr.attachment(face, clear))],
                                            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                                view: pr.depth(),
                                                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                                                stencil_ops: None,
                                            }),
                                            ..Default::default()
                                        });
                                        let cul = culler_r;
                                        for phase in [Blend::Opaque, Blend::Cutout, Blend::Alpha] {
                                            if phase == Blend::Alpha {
                                                t.draw_sky_view(&mut pp, 2);
                                            }
                                            t.draw_phase_view(&mut pp, meshes_r, phase,
                                                &|gi, n| cul.and_then(|c| c.shadow(3, gi)).map_or(n, |s| s.1),
                                                &|gi| cul.and_then(|c| c.shadow(3, gi)).and_then(|s| s.0),
                                                2);
                                        }
                                    }
                                    pr.filter(enc, face);
                                    crate::bench::mark(enc, "probe");
                                }
                            };
                            // EVOVIEW_BENCH_SPLIT=1 (--bench, no MSAA): the main pass
                            // broken at each phase so each gets its own GPU time
                            let split = bench.is_some() && samples == 1 && crate::envc::var_os("EVOVIEW_BENCH_SPLIT").is_some();
                            let car_first_on = crate::envc::var("EVOVIEW_CAR_FIRST").map_or(true, |v| v != "0");
                            let par_cars = par && par_job(4) && samples == 1 && car_first_on && draw_order.is_none();
                            // the driven car's opaque meshes that get a depth
                            // prepass (car_prepass): from its cockpit; none with
                            // a batch the shader dithers away (the blurred rims)
                            let mut pre_mesh = vec![false; if par_cars && car_prepass() != 0 { meshes_r.len() } else { 0 }];
                            if !pre_mesh.is_empty() {
                                let watching = view_ai.and_then(|k| opts.race.as_ref().and_then(|r| r.ai.get(k)))
                                    .map_or(false, |a| a.td.pos.y > -1000.0);
                                let inside = follow != crate::camera::Follow::Free && !watching
                                    && car_cams.get(cam_sel).map_or(false, |c| c.mode == 1 || c.mode == 4);
                                if inside || car_prepass() == 2 {
                                    for &gi in slot_gpu.first().map_or(&[][..], |(b, _)| &b[..]) {
                                        let m = &meshes_r[gi];
                                        pre_mesh[gi] = m.extra.is_none() && m.draws.iter().all(|&(_, _, mi)|
                                            materials.uniforms.get(mi).map_or(false, |u| u.fx_m[2] < 0.5));
                                    }
                                }
                            }
                            let pre_mesh = &pre_mesh[..];
                            // EVOVIEW_CAR_WHOLE=0: every opaque part through the one
                            // pipeline that can drop pixels
                            let whole_on = crate::envc::var("EVOVIEW_CAR_WHOLE").map_or(true, |v| v != "0");
                            let whole_mat: Vec<bool> = materials.uniforms.iter().map(|u| whole_on && car_whole(u)).collect();
                            let whole_mat = &whole_mat[..];
                            let one_mat: Vec<bool> = materials.uniforms.iter().map(one_sided).collect();
                            let one_mat = &one_mat[..];
                            // every non-track mesh in load order (the cars on a track)
                            // (not each phase through the scenery's thousands)
                            let others: Vec<u32> = track_r.map_or_else(|| (0..meshes_r.len() as u32).collect(), |t| t.others(meshes_r));
                            macro_rules! generic_draws {
                                ($pass:ident, $phase:expr) => {{
                                let (mut n_mesh, mut n_draw) = (0u64, 0u64);
                                // (the moving cars' rows are in carcull's one
                                // buffer: bound once for all their meshes)
                                let mut inst_bound: *const wgpu::Buffer = std::ptr::null();
                                let mut pipe_cur = 0;
                                for (mi_mesh, m) in others.iter().map(|&gi| (gi as usize, &meshes_r[gi as usize])) {
                                    if Some(mi_mesh) == ground_mesh && !ground_on {
                                        continue;
                                    }
                                    let instances = culler_r.map_or(m.instance_count, |c| c.count(mi_mesh, m.instance_count));
                                    if instances == 0 {
                                        continue;
                                    }
                                    if track_r.map_or(false, |t| t.owns_mesh(m)) {
                                        continue;
                                    }
                                    let (inst_buf, first) = match carcull_r.rows(mi_mesh) {
                                        Some((b, _, first)) => (b, first),
                                        None => (&m.instances, 0),
                                    };
                                    let inst = first..first + instances;
                                    // (prepassed meshes: shaded where they are
                                    // the depth already there)
                                    let eq = pre_mesh.get(mi_mesh).copied().unwrap_or(false);
                                    $pass.set_vertex_buffer(0, m.vertices.slice(..));
                                    if !std::ptr::eq(inst_bound, inst_buf) {
                                        $pass.set_vertex_buffer(1, inst_buf.slice(..));
                                        inst_bound = inst_buf;
                                    }
                                    $pass.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                                    n_mesh += 1;
                                    for &(start, count, mi) in &m.draws {
                                        if m.extra.is_some() && track_r.map_or(false, |t| t.owns(mi)) {
                                            continue;
                                        }
                                        if mat_blend.get(mi).copied().unwrap_or(Blend::Opaque) != $phase {
                                            continue;
                                        }
                                        if mirrors_r.map_or(false, |mr| mr.is_glass(mi_mesh, start)) {
                                            continue;
                                        }
                                        if $phase == Blend::Opaque {
                                            let one = one_mat.get(mi).copied().unwrap_or(false);
                                            let want = (if eq { 1 } else if whole_mat.get(mi).copied().unwrap_or(false) { 2 } else { 0 }) + (if one { 3 } else { 0 });
                                            if want != pipe_cur {
                                                let [a, b, c] = &pipes_all.one_side;
                                                $pass.set_pipeline([pipeline, &pipes_all.opaque_eq, &pipes_all.opaque_whole, a, b, c][want]);
                                                pipe_cur = want;
                                            }
                                        }
                                        $pass.set_bind_group(1, &mat_groups[mi], &[]);
                                        if $phase == Blend::Glass {
                                            $pass.set_pipeline(&pipes_all.glass_tint);
                                            $pass.draw_indexed(start..start + count, 0, inst.clone());
                                            $pass.set_pipeline(&pipes_all.glass_add);
                                        }
                                        $pass.draw_indexed(start..start + count, 0, inst.clone());
                                        n_draw += 1;
                                    }
                                }
                                if $phase == Blend::Opaque {
                                    crate::bench::count("car meshes opaque", n_mesh);
                                    crate::bench::count("car draws opaque", n_draw);
                                }
                                }};
                            }
                            // The cars' opaque parts open the main pass (see CAR_FIRST
                            // below); recorded beside the track's, they are a render
                            // pass of their own that the track's then loads.
                            let rec_cars = |enc: &mut wgpu::CommandEncoder| {
                                let _t = crate::bench::cpu("enc cars");
                                let mut atts = vec![Some(color.clone())];
                                if let Some(s) = ssr_r {
                                    atts.extend(s.attachments(true));
                                }
                                {
                                    let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                        label: Some("main (cars)"),
                                        color_attachments: &atts,
                                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                            view: &targets.depth,
                                            depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                                            stencil_ops: None,
                                        }),
                                        ..Default::default()
                                    });
                                    pass.set_bind_group(0, bind_group, &[]);
                                    pass.set_bind_group(2, bone_bg, &[]);
                                    if pre_mesh.iter().any(|&p| p) {
                                        // (the same batches generic_draws! shades)
                                        pass.set_pipeline(&pipes_all.depth_pre[0]);
                                        let mut side = false;
                                        pass.set_bind_group(1, &mat_groups[0], &[]);
                                        for (gi, m) in meshes_r.iter().enumerate().filter(|&(gi, _)| pre_mesh[gi]) {
                                            let instances = culler_r.map_or(m.instance_count, |c| c.count(gi, m.instance_count));
                                            if instances == 0 {
                                                continue;
                                            }
                                            let (inst_buf, first) = match carcull_r.rows(gi) {
                                                Some((b, _, first)) => (b, first),
                                                None => (&m.instances, 0),
                                            };
                                            pass.set_vertex_buffer(0, m.vertices.slice(..));
                                            pass.set_vertex_buffer(1, inst_buf.slice(..));
                                            pass.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                                            for &(start, count, mi) in &m.draws {
                                                if mat_blend.get(mi).copied().unwrap_or(Blend::Opaque) != Blend::Opaque
                                                    || mirrors_r.map_or(false, |mr| mr.is_glass(gi, start)) {
                                                    continue;
                                                }
                                                let one = one_mat.get(mi).copied().unwrap_or(false);
                                                if one != side {
                                                    pass.set_pipeline(&pipes_all.depth_pre[one as usize]);
                                                    side = one;
                                                }
                                                pass.draw_indexed(start..start + count, 0, first..first + instances);
                                            }
                                        }
                                    }
                                    pass.set_pipeline(pipeline);
                                    generic_draws!(pass, Blend::Opaque);
                                }
                                if split {
                                    crate::bench::mark(enc, "car opaque");
                                }
                            };
                            // motion vectors: the scenery through the camera,
                            // the cars (everything not track geometry) drawn again
                            let taa_live = taa.as_ref().map_or(false, |t| t.on);
                            let (slot_gpu_r, bone_buf_r, device_r, queue_r, depth_r) = (&slot_gpu, &bone_buf, &device, &queue, &targets.depth);
                            let traffic_gi_r = &traffic_gi;
                            rec_motion = move |mo: &mut crate::motion::Motion, enc: &mut wgpu::CommandEncoder| {
                                let _t = crate::bench::cpu("enc motion");
                                if hist_reset {
                                    mo.reset();
                                }
                                // the cars: the driven one's / each replay slot's
                                // body and wheel meshes
                                let mut dyn_mesh = vec![false; meshes_r.len()];
                                for gi in carcull_r.lod_meshes() {
                                    if let Some(d) = dyn_mesh.get_mut(gi) {
                                        *d = true;
                                    }
                                }
                                for (b, w) in slot_gpu_r {
                                    for &gi in b.iter().chain(w.iter().flatten()) {
                                        if let Some(d) = dyn_mesh.get_mut(gi) {
                                            *d = true;
                                        }
                                    }
                                }
                                // free-roam traffic (its last-frame rows: set_prev;
                                // EVOVIEW_TRAFFIC_MV=0: none, to compare)
                                for &(_, _, gi) in traffic_gi_r.iter().filter(|_| traffic_mv()) {
                                    if let Some(d) = dyn_mesh.get_mut(gi) {
                                        *d = true;
                                    }
                                }
                                // (the camera it reprojects through, before run moves it on)
                                let pvp = mo.prev_vp().unwrap_or(view_proj);
                                mo.run(device_r, queue_r, enc, depth_r, bone_buf_r, meshes_r,
                                       &|i| dyn_mesh[i],
                                       &|mi| !mat_blend.get(mi).copied().unwrap_or(Blend::Opaque).transparent(),
                                       &|i| carcull_r.rows(i),
                                       vp_draw, view_proj, eye);
                                // the track's animated props and swaying vegetation
                                if let Some(tr) = track_r {
                                    tr.draw_motion(device_r, queue_r, enc, (&mo.view, mo.rg.as_ref().map(|r| &r.1)),
                                                   depth_r, mo.size(), view_proj, pvp, hist_reset, meshes_r,
                                                   &|i, n| culler_r.map_or(n, |c| c.count(i, n)));
                                }
                                crate::bench::mark(enc, "motion");
                            };
                            // The track's opaque batches follow the cars' as one more
                            // pass of the main view, recorded beside the rest of it
                            // (cutouts, sky, alpha, glass: this thread).
                            // EVOVIEW_PAR_TRACK=0: with the rest, on this thread.
                            static PAR_TRACK: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
                            let par_track = par_cars && par_job(5) && *PAR_TRACK.get_or_init(|| crate::envc::var("EVOVIEW_PAR_TRACK").map_or(true, |v| v != "0"));
                            // Thousands of draws (the free roam map) are cut into
                            // two runs, a job each, and what follows them, from
                            // the cutouts to the track's alpha batches, leaves this
                            // thread too; the draws' order stays.
                            // EVOVIEW_PAR_RUNS=0: one job, the rest here.
                            static PAR_RUNS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
                            let runs_on = par_track && !split && par_workers > 3 && *PAR_RUNS.get_or_init(|| crate::envc::var("EVOVIEW_PAR_RUNS").map_or(true, |v| v != "0"));
                            let draws = |k: usize| track_r.filter(|_| runs_on).map_or(0, |t| t.main_draws(k));
                            let track_runs = track_r.map_or(Vec::new(), |t| t.cuts(if draws(0) >= MANY_DRAWS { 2 } else { 1 }));
                            let par_late = draws(1) + draws(2) >= MANY_DRAWS / 2;
                            // (`run` None: what follows the opaque batches)
                            let rec_track = |enc: &mut wgpu::CommandEncoder, run: Option<(u64, u64)>| {
                                let _t = crate::bench::cpu(if run.is_some() { "enc track" } else { "enc late" });
                                let Some(t) = track_r else { return };
                                let mut atts = vec![Some(wgpu::RenderPassColorAttachment {
                                    view: main_out,
                                    resolve_target: None,
                                    ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                                })];
                                if let Some(s) = ssr_r {
                                    atts.extend(s.attachments(false));
                                }
                                {
                                    let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                        label: Some("main (track opaque)"),
                                        color_attachments: &atts,
                                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                            view: &targets.depth,
                                            depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store }),
                                            stencil_ops: None,
                                        }),
                                        ..Default::default()
                                    });
                                    pass.set_bind_group(0, bind_group, &[]);
                                    pass.set_bind_group(2, bone_bg, &[]);
                                    let count = |i: usize, n: u32| culler_r.map_or(n, |c| c.count(i, n));
                                    match run {
                                        Some(run) => t.draw_run(&mut pass, meshes_r, &count, run),
                                        None => {
                                            t.draw_phase(&mut pass, meshes_r, Blend::Cutout, &count);
                                            pass.set_bind_group(0, bind_group, &[]);
                                            pass.set_bind_group(2, bone_bg, &[]);
                                            pass.set_pipeline(pipeline);
                                            generic_draws!(pass, Blend::Cutout);
                                            t.draw_sky(&mut pass);
                                            t.draw_phase(&mut pass, meshes_r, Blend::Alpha, &count);
                                        }
                                    }
                                }
                                if split {
                                    crate::bench::mark(enc, "track opaque");
                                }
                            };
                            // a worker's command buffers in submit order (0 effects
                            // and dash, 1 shadows, 2 mirrors, 3 probe, 4 cars, 5 and
                            // 6 the track's opaque batches, 7 what follows them,
                            // MOTION_JOB the motion vectors), each with the bench marks written into it
                            type Recorded = (usize, Option<wgpu::CommandBuffer>, Vec<(usize, &'static str)>);
                            type Job<'j> = (usize, Box<dyn FnOnce(&mut wgpu::CommandEncoder) + Send + 'j>);
                            let rec_motion_r = &rec_motion;
                            let mut jobs_par: Vec<Job> = Vec::new();
                            if par {
                                if fx_par && !parked {
                                    let (fxg, car_fx, fxst, eye3) = (&mut fxg, car_fx.as_deref(), &fxst, [eye.x, eye.y, eye.z]);
                                    jobs_par.push((0, Box::new(move |e| {
                                        fxg.update(device_r, queue_r, e, car_fx, fxst, dt, eye3);
                                        crate::bench::mark(e, "fx");
                                    })));
                                }
                                // (a pass kept on this thread is recorded now, ahead
                                // of the workers' in the frame as it has to be)
                                if par_job(1) {
                                    jobs_par.push((1, Box::new(|e| rec_shadow(e))));
                                } else {
                                    rec_shadow(&mut enc);
                                }
                                if par_job(2) {
                                    jobs_par.push((2, Box::new(|e| rec_mirror(e))));
                                } else {
                                    rec_mirror(&mut enc);
                                }
                                if par_job(3) {
                                    jobs_par.push((3, Box::new(|e| rec_probe(e))));
                                } else {
                                    rec_probe(&mut enc);
                                }
                                if par_cars {
                                    jobs_par.push((4, Box::new(|e| rec_cars(e))));
                                }
                                if par_track {
                                    let rec_track = &rec_track;
                                    for (k, &r) in track_runs.iter().enumerate() {
                                        jobs_par.push((5 + k, Box::new(move |e| rec_track(e, Some(r)))));
                                    }
                                    if par_late {
                                        jobs_par.push((7, Box::new(move |e| rec_track(e, None))));
                                    }
                                }
                                if let Some(mo) = motion.as_mut().filter(|_| taa_live && par_job(6)) {
                                    jobs_par.push((MOTION_JOB, Box::new(move |e| rec_motion_r(mo, e))));
                                }
                                // what this thread recorded so far goes first
                                crate::bench::marks_flush();
                                let pre = std::mem::replace(&mut enc, device.create_command_encoder(&Default::default()));
                                sub_tx = submitter.as_mut().map(|s| s.begin());
                                match sub_tx.as_ref() {
                                    Some(tx) => tx.cmd(0, pre.finish()),
                                    None => cmd_bufs.push(pre.finish()),
                                }
                            }
                            // each job's place in the frame's order: after `pre`, by
                            // slot; this thread's main pass follows the last of
                            // the track's, the motion vectors follow that
                            let mut seq_of = [0u32; MOTION_JOB + 1];
                            {
                                let mut slots: Vec<usize> = jobs_par.iter().map(|j| j.0).collect();
                                slots.sort();
                                let mut k = 1u32;
                                for sl in slots {
                                    if sl == MOTION_JOB {
                                        k += 1;
                                    }
                                    seq_of[sl] = k;
                                    k += 1;
                                }
                                sub_seq = jobs_par.iter().filter(|j| j.0 < MOTION_JOB).count() as u32 + 1;
                            }
                            let sub_tx_r = sub_tx.as_ref();
                            let mut recorded: Vec<Recorded> = Vec::new();
                            std::thread::scope(|s| {
                            let mut workers = Vec::new();
                            let anim_worker = anim_time.take().and_then(|tm| track_r.map(|t| s.spawn(move || {
                                let _t = crate::bench::cpu("track anim");
                                t.animate(queue_r, tm);
                                // (its writes are queued: the passes may go out)
                                if let Some(tx) = sub_tx_r {
                                    tx.open();
                                }
                            })));
                            if let (None, Some(tx)) = (anim_worker.as_ref(), sub_tx_r) {
                                tx.open();
                            }
                            if par {
                                // shared out by their usual cost (ms of recording,
                                // roughly), the biggest first, each to the worker
                                // with the least so far
                                let mut cost = [1.5, 1.0, 1.7, 1.6, 3.0, 2.5, 2.5, 2.5, 1.2f32];
                                if par_late || track_runs.len() > 1 {
                                    // (a draw: 1.5 us)
                                    cost[5..7].fill(draws(0) as f32 * 1.5e-3 / track_runs.len().max(1) as f32);
                                    cost[7] = (draws(1) + draws(2)) as f32 * 1.5e-3;
                                }
                                jobs_par.sort_by(|a, b| cost[b.0].total_cmp(&cost[a.0]));
                                let n = par_workers.min(jobs_par.len()).max(1);
                                let mut groups: Vec<(f32, Vec<Job>)> = (0..n).map(|_| (0.0, Vec::new())).collect();
                                for j in jobs_par.drain(..) {
                                    let g = groups.iter_mut().min_by(|a, b| a.0.total_cmp(&b.0)).expect("a worker");
                                    g.0 += cost[j.0];
                                    g.1.push(j);
                                }
                                for (_, g) in groups {
                                    workers.push(s.spawn(move || g.into_iter().map(|(slot, f)| {
                                        let mut e = device_r.create_command_encoder(&Default::default());
                                        f(&mut e);
                                        let cb = match sub_tx_r {
                                            Some(tx) => {
                                                tx.cmd(seq_of[slot], e.finish());
                                                None
                                            }
                                            None => Some(e.finish()),
                                        };
                                        (slot, cb, crate::bench::marks_take())
                                    }).collect::<Vec<Recorded>>()));
                                }
                            } else {
                                rec_shadow(&mut enc);
                                rec_mirror(&mut enc);
                                rec_probe(&mut enc);
                            }
                            let _enc_main = crate::bench::cpu("enc main");
                            // + the SSR targets (ssr.rs), cleared: nothing reflects
                            // (loaded, like the depth, after the cars' own pass)
                            let mut atts = vec![Some(if par_cars {
                                wgpu::RenderPassColorAttachment {
                                    view: main_out,
                                    resolve_target: None,
                                    ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                                }
                            } else {
                                color.clone()
                            })];
                            if let Some(s) = ssr.as_ref() {
                                atts.extend(s.attachments(!par_cars));
                            }
                            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                label: Some("main"),
                                color_attachments: &atts,
                                depth_stencil_attachment: Some(
                                    wgpu::RenderPassDepthStencilAttachment {
                                        view: &targets.depth,
                                        depth_ops: Some(wgpu::Operations {
                                            load: if par_cars { wgpu::LoadOp::Load } else { wgpu::LoadOp::Clear(1.0) },
                                            store: wgpu::StoreOp::Store,
                                        }),
                                        stencil_ops: None,
                                    },
                                ),
                                ..Default::default()
                            });
                            pass.set_bind_group(0, bind_group, &[]);
                            pass.set_bind_group(2, bone_bg, &[]);
                    // Opaque first, then everything transparent. Within the transparent
                    // pass depth writes are off, so glass never hides the lamp internals
                    // or the interior behind it.
                    // rain: the glass refracts what is behind it, so the scene so
                    // far is copied out first (rain.rs SceneCopy)
                    // (and frosted lamp glass blurs it, rain or not)
                    let refract = (fxst.rain > 0.0 || crate::material::FROSTED.load(std::sync::atomic::Ordering::Relaxed)) && samples == 1 && scene_copy.as_ref().map_or(false, |c| copy_fits(c, rw, rh)) && !no_refract
                        && taa.as_ref().map_or(false, |t| t.on && taa_on);
                    macro_rules! resume_main {
                        ($label:expr) => {{
                            drop(pass);
                            crate::bench::mark(&mut enc, $label);
                            let mut atts = vec![Some(wgpu::RenderPassColorAttachment {
                                view: main_out,
                                resolve_target: None,
                                ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                            })];
                            if let Some(s) = ssr.as_ref() {
                                atts.extend(s.attachments(false));
                            }
                            pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                label: Some("main (split)"),
                                color_attachments: &atts,
                                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                    view: &targets.depth,
                                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store }),
                                    stencil_ops: None,
                                }),
                                ..Default::default()
                            });
                            pass.set_bind_group(0, bind_group, &[]);
                            pass.set_bind_group(2, bone_bg, &[]);
                        }};
                    }
                    macro_rules! cars_ordered {
                        ($order:expr, $phase:expr) => {{
                            let mut bound = usize::MAX;
                            for (mi_mesh, k) in $order.sorted(eye) {
                                if Some(mi_mesh) == ground_mesh && !ground_on {
                                    continue;
                                }
                                let m = &meshes[mi_mesh];
                                let (start, count, mi) = m.draws[k];
                                if materials.blend.get(mi).copied().unwrap_or(Blend::Opaque) != $phase {
                                    continue;
                                }
                                if mirrors.as_ref().map_or(false, |mr| mr.is_glass(mi_mesh, start)) {
                                    continue;
                                }
                                if bound != mi_mesh {
                                    bound = mi_mesh;
                                    pass.set_vertex_buffer(0, m.vertices.slice(..));
                                    pass.set_vertex_buffer(1, m.instances.slice(..));
                                    pass.set_index_buffer(m.indices.slice(..), wgpu::IndexFormat::Uint32);
                                }
                                pass.set_bind_group(1, &materials.groups[mi], &[]);
                                pass.draw_indexed(start..start + count, 0, 0..m.instance_count);
                            }
                        }};
                    }
                    for (idx, phase) in [Blend::Opaque, Blend::Cutout, Blend::Alpha, Blend::Glass].iter().enumerate() {
                        // (workers recorded the opaque phase: the cars' pass, then the track's)
                        if par_track && *phase == Blend::Opaque || par_late && *phase == Blend::Cutout {
                            continue;
                        }
                        if split && idx > 0 {
                            resume_main!(["main opaque", "main cutout", "main alpha"][idx - 1]);
                        }
                        // the mirrors' pictures before the windows: a door
                        // mirror is behind the tinted side window
                        if let Some(mr) = mirrors.as_ref().filter(|_| *phase == Blend::Glass) {
                            mr.draw_glass(&queue, &mut pass, &meshes, vp_draw);
                            pass.set_bind_group(0, bind_group, &[]);
                            pass.set_bind_group(2, bone_bg, &[]);
                        }
                        if *phase == Blend::Glass && refract {
                            drop(pass);
                            if let Some(c) = scene_copy.as_ref() {
                                c.copy(&device, &mut enc, main_out, rw, rh);
                            }
                            let mut atts = vec![Some(wgpu::RenderPassColorAttachment {
                                view: main_out,
                                resolve_target: None,
                                ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                            })];
                            if let Some(s) = ssr.as_ref() {
                                atts.extend(s.attachments(false));
                            }
                            pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                label: Some("main (glass)"),
                                color_attachments: &atts,
                                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                                    view: &targets.depth,
                                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store }),
                                    stencil_ops: None,
                                }),
                                ..Default::default()
                            });
                            pass.set_bind_group(0, bind_group, &[]);
                            pass.set_bind_group(2, bone_bg, &[]);
                        }
                        // The cars' opaque parts BEFORE the track's: in the cockpit
                        // the car covers half the screen, and drawn second it
                        // shaded the track behind the dash only to cover it
                        // (2-3 ms at 3440x1440). Depth-tested opaque draws: the
                        // same picture. EVOVIEW_CAR_FIRST=0: the old order.
                        let car_first = *phase == Blend::Opaque && track.is_some() && car_first_on;
                        // (par_cars: a worker recorded them, in the pass before this one)
                        if car_first && !par_cars {
                            pass.set_pipeline(pipeline);
                            match draw_order.as_mut() {
                                Some(order) => cars_ordered!(order, *phase),
                                None => generic_draws!(pass, *phase),
                            }
                            if split {
                                resume_main!("car opaque");
                            }
                        }
                        // Track geometry, through its own pipeline; the
                        // sky fills what is left once everything opaque is in.
                        if let Some(t) = track.as_ref().filter(|_| !par_late || *phase == Blend::Glass) {
                            if *phase == Blend::Alpha {
                                t.draw_sky(&mut pass);
                                if split {
                                    resume_main!("sky");
                                }
                            }
                            let count = |i: usize, n: u32| culler.as_ref().map_or(n, |c| c.count(i, n));
                            if split && *phase == Blend::Cutout {
                                for (k, l) in ["cut depth", "cut shade", "grass depth", "grass shade"].into_iter().enumerate() {
                                    t.draw_cutout_part(&mut pass, &meshes, &count, k);
                                    resume_main!(l);
                                }
                            } else {
                                t.draw_phase(&mut pass, &meshes, *phase, &count);
                            }
                            pass.set_bind_group(0, bind_group, &[]);
                            pass.set_bind_group(2, bone_bg, &[]);
                        }
                        if split && *phase == Blend::Opaque {
                            resume_main!(if car_first { "track opaque" } else { "track opaque (first)" });
                        }
                        pass.set_pipeline(if *phase == Blend::Alpha { blended } else { pipeline });
                        let _ = idx;
                        // Cars: opaque + cutout front to back (see DrawOrder).
                        if let (Some(order), Blend::Opaque | Blend::Cutout) =
                            (draw_order.as_mut(), *phase)
                        {
                            if !car_first {
                                cars_ordered!(order, *phase);
                            }
                            continue;
                        }
                        if !car_first {
                            generic_draws!(pass, *phase);
                        }
                    }
                            // ⚠ And once more over the windows: the game's door
                            // mirrors do not take the side window's tint. In the
                            // photos of five cars they are as bright as the mirror
                            // in the middle, which shows the same picture; behind
                            // the window ours were at 0.6 of that.
                            // (EVOVIEW_MIRROR_TINT=1: tinted)
                            if let Some(mr) = mirrors.as_ref().filter(|_| !mirror_tint) {
                                mr.draw_glass(&queue, &mut pass, &meshes, vp_draw);
                            }
                            drop(pass);
                            drop(_enc_main);
                            {
                                let _t = crate::bench::cpu("enc join");
                                for w in workers {
                                    recorded.extend(w.join().expect("pass recording thread"));
                                }
                                if let Some(w) = anim_worker {
                                    w.join().expect("track animation thread");
                                }
                            }
                            });
                            drop(jobs_par);
                            // the workers' passes come before this thread's main pass
                            // (the motion vectors after it: see `enc post`)
                            recorded.sort_by_key(|r| r.0);
                            for (slot, cb, marks) in recorded {
                                if slot == MOTION_JOB {
                                    motion_recorded = Some((cb, marks));
                                } else {
                                    cmd_bufs.extend(cb);
                                    crate::bench::marks_append(marks);
                                }
                            }
                            // particles after the main pass, soft against its depth
                            // (after TAA when it can: smoke has no motion vectors
                            // and its history turned it into trailing blocks)
                            let late_parts = samples == 1 && post.is_some() && taa.as_ref().map_or(false, |t| t.on);
                            if fxg.has_particles() && !late_parts {
                                let pdepth = fxg.depth_group(&device, &targets.depth, None);
                                let mut pp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                    label: Some("particles"),
                                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                                        view: if samples > 1 { &targets.msaa } else { main_out },
                                        resolve_target: (samples > 1).then_some(main_out),
                                        ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                                    })],
                                    ..Default::default()
                                });
                                fxg.draw_particles_soft(&mut pp, &pdepth, false);
                            }
                        }
                        if let Some(b) = bench.as_mut() { b.mark(&mut enc, "main"); }
                        if let Some(t) = taa.as_mut().filter(|t| t.on) {
                            if hist_reset {
                                t.reset();
                            }
                            // the driven car moves through a static scene
                            // a box from the wheel layout: track + 0.3 m a side,
                            // wheelbase + 1.1 m overhang each end, 8 cm to 1.5 m
                            if let Some(td) = opts.track_drive.as_ref() {
                                let c = td.slot.centres;
                                let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
                                for v in c {
                                    lo = lo.min(v);
                                    hi = hi.max(v);
                                }
                                let r = td.slot.radius.max(0.2);
                                // ⚠ the bottom stops 8 cm ABOVE the road: a box down
                                // into the ground dragged the road under the car
                                // along with it (TAA and motion blur ghosting)
                                let lo = Vec3::new(lo.x - 0.3, lo.y - r + 0.08, lo.z - 1.1);
                                let hi = Vec3::new(hi.x + 0.3, hi.y - r + 1.5, hi.z + 1.1);
                                // ⚠ the body as DRAWN: with the rig the hull's pitch /
                                // roll / heave rides the bones on top of the flat
                                // body - a box on matrices() missed it and the car's
                                // history slid a pixel as it bounced (the car ghost)
                                let b = match (drive_mode, drive.as_ref()) {
                                    (4, Some(d)) => td.body_flat() * d.body(),
                                    _ => td.matrices().0,
                                };
                                let m = b * glam::Mat4::from_translation((lo + hi) * 0.5);
                                t.set_object(Some(m), (hi - lo) * 0.5);
                                if let Some(s) = ssr.as_mut() {
                                    s.set_object(Some(m));
                                }
                                t.set_wheels(td.rig.as_ref().map(|(rc, _)| ([0, 1, 2, 3].map(|k| rc.hub(k)), r + 0.05)));
                                if let Some(p) = post.as_mut() {
                                    p.set_object(Some(m), (hi - lo) * 0.5);
                                    // (a free camera counts as inside where it is in the car)
                                    let free = follow == crate::camera::Follow::Free;
                                    let at = if free { crate::probe::flies_as(&car_cams, b, eye) } else { car_cams.get(cam_sel) };
                                    p.skip_car = view_ai.is_none() && at.map_or(free, crate::post::exposure_skips_car);
                                    p.skip_in_car = free && at.is_none();
                                    p.driver_at = car_cams.iter().find(|c| c.mode == 1).or_else(|| car_cams.iter().find(|c| c.mode == 4))
                                        .filter(|_| driver_on).map(|c| Vec3::from(c.pos) - (lo + hi) * 0.5);
                                }
                            } else {
                                t.set_object(None, Vec3::ZERO);
                                if let Some(s) = ssr.as_mut() {
                                    s.set_object(None);
                                }
                                t.set_wheels(None);
                                if let Some(p) = post.as_mut() {
                                    p.set_object(None, Vec3::ZERO);
                                }
                            }
                            t.set_eye(eye);
                            // reflections off what is on screen, before TAA resolves it
                            if let Some(s) = ssr.as_mut() {
                                if hist_reset {
                                    s.reset();
                                }
                                s.run(&device, &queue, &mut enc, &targets.depth, &t.cur, vp_draw, eye);
                                if let Some(b) = bench.as_mut() { b.mark(&mut enc, "ssr"); }
                            }
                            t.air(&device, &queue, &mut enc, &targets.depth, vp_draw);
                            if let Some(b) = bench.as_mut() { b.mark(&mut enc, "air"); }
                            let _enc_post = crate::bench::cpu("enc post");
                            // the motion vectors (rec_motion): a worker's command
                            // buffer goes between what this thread recorded before
                            // and after it, or they are recorded here
                            let mv_on = match (motion_recorded.take(), motion.as_mut()) {
                                (Some((cb, marks)), _) => {
                                    crate::bench::marks_flush();
                                    let before = std::mem::replace(&mut enc, device.create_command_encoder(&Default::default()));
                                    match sub_tx.as_ref() {
                                        // (the motion vectors' went from their worker)
                                        Some(tx) => {
                                            tx.cmd(sub_seq, before.finish());
                                            sub_seq += 2;
                                        }
                                        None => cmd_bufs.push(before.finish()),
                                    }
                                    cmd_bufs.extend(cb);
                                    crate::bench::marks_append(marks);
                                    true
                                }
                                (None, Some(mo)) => {
                                    rec_motion(mo, &mut enc);
                                    true
                                }
                                (None, None) => false,
                            };
                            let mv = motion.as_ref().filter(|_| mv_on).map(|m| &m.view);
                            // DLSS: the jittered scene + depth + motion vectors ->
                            // its output, which the resolve then only finishes
                            // (occlusion, fog); a failure drops back to TAA
                            let mut ext_ok = false;
                            if dlss_job.as_ref().map_or(false, |j| j.is_finished()) {
                                match dlss_job.take().map(|j| j.join()) {
                                    Some(Ok(SendDlss(Ok(mut d)))) => {
                                        d.resize(&device, config.width, config.height);
                                        println!("DLSS on: render {rw}x{rh} -> {}x{}", config.width, config.height);
                                        t.reset();
                                        dlss = Some(d);
                                    }
                                    Some(Ok(SendDlss(Err(e)))) => eprintln!("DLSS: {e} - TAA"),
                                    _ => eprintln!("DLSS: its start stopped - TAA"),
                                }
                            }
                            if let (Some(d), Some(mo)) = (dlss.as_mut(), motion.as_ref()) {
                                if hist_reset {
                                    d.reset();
                                }
                                let (jx, jy) = t.jitter();
                                let r = match mo.rg.as_ref() {
                                    Some((rt, rv)) => d.run(&device, &mut enc, (&t.cur_tex, &t.cur),
                                                            (&targets.depth_tex, &targets.depth), (rt, rv), (jx, -jy)),
                                    None => Err("no RG16 motion vectors".into()),
                                };
                                match r {
                                    Ok(()) => ext_ok = true,
                                    Err(e) => eprintln!("DLSS: {e} - back to TAA"),
                                }
                                if let Some(b) = bench.as_mut() { b.mark(&mut enc, "dlss"); }
                            }
                            if !ext_ok && dlss.is_some() {
                                // never shut NGX down here: this frame's
                                // encoder still holds its recorded calls, and
                                // Shutdown under them crashed in _nvngx.dll.
                                // Kept alive (unused) until exit instead.
                                std::mem::forget(dlss.take());
                                t.reset();
                            }
                            // FSR, the same way
                            let mut fsr_ok = false;
                            if let (Some(f), Some(mo)) = (fsr.as_mut(), motion.as_ref()) {
                                if hist_reset {
                                    f.reset();
                                }
                                let (jx, jy) = t.jitter();
                                let r = match mo.rg.as_ref() {
                                    Some((rt, rv)) => f.run(&device, &mut enc, (&t.cur_tex, &t.cur), &targets.depth,
                                                            (rt, rv), (jx, -jy), view_proj, dt),
                                    None => Err("no RG16 motion vectors".into()),
                                };
                                match r {
                                    Ok(()) => fsr_ok = true,
                                    Err(e) => eprintln!("FSR: {e} - back to TAA"),
                                }
                                if let Some(b) = bench.as_mut() { b.mark(&mut enc, "fsr"); }
                            }
                            if !fsr_ok && fsr.is_some() {
                                if let Some(f) = fsr.take() {
                                    f.shutdown(&device);
                                }
                                t.reset();
                            }
                            let ext = dlss.as_ref().filter(|_| ext_ok).map(|d| &d.out)
                                .or(fsr.as_ref().filter(|_| fsr_ok).map(|f| &f.out));
                            // volumetric fog / sun shafts (taa.wgsl vol_fog) on tracks
                            t.set_volumetrics((opts.start_fly && shadows_on && !hero_on).then(|| {
                                let b = crate::sky::block();
                                crate::taa::Volumetrics {
                                    lvp_near: light_vp,
                                    lvp_far: far_vp,
                                    far: far_on,
                                    lvp_mid: (cam_u.shadow_mid[0] > 0.5)
                                        .then(|| glam::Mat4::from_cols_array_2d(&cam_u.light_vp_mid)),
                                    bias: [cam_u.shadow[1], cam_u.shadow_far[1], cam_u.shadow_mid[1]],
                                    nofs: [cam_u.shadow[3], cam_u.shadow_far[3], cam_u.shadow_mid[3]],
                                    sun_dir: crate::sky::key_dir(),
                                    sun_strength: b[0][3],
                                    sun_col: [b[1][0], b[1][1], b[1][2]],
                                    amb: [b[2][0], b[2][1], b[2][2]],
                                }
                            }));
                            // the post chain (post.rs) after TAA, when there is one
                            match post.as_mut() {
                                Some(p) => {
                                    p.set_eye(eye);
                                    // depth of field: only the TV cameras' overrides set one
                                    p.dof = ((opts.track_drive.is_some() && cam_sel == n_car_cams
                                             && follow != crate::camera::Follow::Free) || tv_target.is_some())
                                        .then(|| tv.as_ref().and_then(|d| d.dof())).flatten();
                                    // auto focus on the car (the game's path without an
                                    // explicit distance: the depth at the focus point, here
                                    // the car on screen). Our director picks cameras by
                                    // coverage, not the game's zones, so a camera's fixed
                                    // focus (141 m on Imola's pcot set) can land on a car
                                    // 60 m away. EVOVIEW_DOF_FOCUS=game keeps the file's.
                                    let focus = opts.track_drive.as_ref().map(|td| td.pose().pos + td.pose().up * 0.6).or(tv_target);
                                    if let (Some(d), Some(f)) = (p.dof.as_mut(), focus) {
                                        let pc = view_proj * f.extend(1.0);
                                        if pc.w > 0.0 && crate::envc::var("EVOVIEW_DOF_FOCUS").map_or(true, |v| v != "game") {
                                            d.focus = None;
                                            d.center = Some([(pc.x / pc.w * 0.5 + 0.5).clamp(0.0, 1.0),
                                                             (0.5 - pc.y / pc.w * 0.5).clamp(0.0, 1.0)]);
                                        }
                                    }
                                    t.run(&device, &queue, &mut enc, &targets.depth, &p.input, view_proj, (&shadow_view, &shadow_samp), mv, ext);
                                    if let Some(b) = bench.as_mut() { b.mark(&mut enc, "taa"); }
                                    // half resolution (EVOVIEW_PARTICLES_FULL=1: full)
                                    if samples == 1 && fxg.has_particles() && crate::envc::var_os("EVOVIEW_PARTICLES_FULL").is_none() {
                                        let pdepth = fxg.depth_group(&device, &targets.depth, Some(&p.input));
                                        // half the DEPTH's size: the shader reads its 2x2
                                        fxg.draw_particles_half(&device, &mut enc, &pdepth, &targets.depth, &p.input, rw, rh);
                                    } else if samples == 1 && fxg.has_particles() {
                                        let pdepth = fxg.depth_group(&device, &targets.depth, None);
                                        let mut pp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                                            label: Some("particles after taa"),
                                            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                                                view: &p.input,
                                                resolve_target: None,
                                                ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                                            })],
                                            ..Default::default()
                                        });
                                        fxg.draw_particles_soft(&mut pp, &pdepth, true);
                                    }
                                    if let Some(b) = bench.as_mut() { b.mark(&mut enc, "particles"); }
                                    // falling rain, over everything but the post chain
                                    let cam_vel = rain_eye.map_or(Vec3::ZERO, |p| (eye - p) / dt.max(1e-3));
                                    rain_eye = Some(eye);
                                    if let (Some(rf), true) = (rainfall.as_mut(), samples == 1 && fxst.rain > 0.0) {
                                        rf.draw(&device, &queue, &mut enc, &p.input, (config.width, config.height),
                                                &targets.depth, (rw, rh), view_proj, eye, cam_vel, fxst.rain, cam_u.grade[0], dt,
                                                track.as_ref().filter(|_| crate::grade::track_uses_game_grade()).map(|t| t.smoke_light()));
                                        if let Some(b) = bench.as_mut() { b.mark(&mut enc, "rain"); }
                                    }
                                    p.run(&device, &queue, &mut enc, &targets.depth, &view, view_proj, &materials.lut_view, mv);
                                    if let Some(b) = bench.as_mut() { b.mark(&mut enc, "post"); }
                                }
                                None => t.run(&device, &queue, &mut enc, &targets.depth, &view, view_proj, (&shadow_view, &shadow_samp), mv, ext),
                            }
                        }
                        if fxst.bloom > 0.0 && !hdr {
                            // the glow pass tests against the scene's depth: its size
                            fxg.bloom(&device, &queue, &mut enc, fxst.bloom, &meshes, &materials, pipes_all,
                                      &targets.depth, &view, rw, rh);
                        }
                        // the replay HUD over the finished frame: drawn in the
                        // main pass it was jittered, fogged and sharpened
                        hud.overlay(&mut enc, &view, hud_n);
                        if let Some(ed) = opts.edit.as_mut() {
                            ed.draw(&device, &queue, &mut enc, &view, (samples == 1).then_some(&targets.depth));
                        }
                        if let Some(b) = bench.as_mut() {
                            b.end(&mut enc, &device, target);
                        }
                        drop(encode_t);
                        let submitted = {
                            let _t = crate::bench::cpu("submit");
                            match (sub_tx.take(), submitter.as_ref()) {
                                // the rest went as it was finished: wait for the
                                // submit thread to have put the whole frame on the queue
                                (Some(_), Some(s)) => s.end(sub_seq, enc.finish()).expect("submit thread"),
                                _ => {
                                    cmd_bufs.push(enc.finish());
                                    queue.submit(cmd_bufs)
                                }
                            }
                        };
                        if let Some(ed) = opts.edit.as_mut() {
                            ed.after(&device, &queue, target);
                        }
                        if let Some(p) = post.as_ref() {
                            p.after_submit();
                            // (exact: the exposure's readback a fixed number of
                            // frames later, not when the driver gets to it)
                            device.poll(if crate::bench::exact() { wgpu::Maintain::Wait } else { wgpu::Maintain::Poll });
                        }
                        static CODE: std::sync::Once = std::sync::Once::new();
                        CODE.call_once(crate::warm::libraries);
                        if let Some(f) = frame {
                            f.present();
                            if crate::splash::has_keys() {
                                window.focus_window();
                            }
                            crate::splash::close();
                        }
                        if let Some(b) = bench.as_mut() {
                            b.after_present(&device);
                            // EVOVIEW_DASH_DUMP=<dir> while driving: the dash screens
                            // as drawn at EVOVIEW_BENCH_SHOT_FRAME (the --shot path
                            // only sees a still state)
                            static DASH_FRAME: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
                            let n = DASH_FRAME.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            // EVOVIEW_HDR_DUMP=<file>: that frame's scene light before
                            // the post chain (post.rs), for comparing with the game's
                            if let (Ok(f), Some(p)) = (crate::envc::var("EVOVIEW_HDR_DUMP"), post.as_ref()) {
                                let at = crate::envc::var("EVOVIEW_BENCH_SHOT_FRAME").ok().and_then(|v| v.parse().ok()).unwrap_or(0u64);
                                if n == at {
                                    p.dump(&device, &queue, &f);
                                }
                            }
                            if let (Ok(f), Some(p)) = (crate::envc::var("EVOVIEW_PROBE_DUMP"), probe.as_ref()) {
                                let at = crate::envc::var("EVOVIEW_BENCH_SHOT_FRAME").ok().and_then(|v| v.parse().ok()).unwrap_or(0u64);
                                if n == at {
                                    p.dump(&device, &queue, &f);
                                    // (shader.wgsl sky_diffuse, up / sideways x4 / down)
                                    let sh = cam_u.sky_sh;
                                    let sky = |n: Vec3| [0, 1, 2].map(|c| ((sh[0][c] * 0.886227 + (sh[1][c] * -n.y + sh[2][c] * n.z + sh[3][c] * -n.x) * 1.0233) / (1.75 * std::f32::consts::PI)).max(0.0));
                                    println!("sky diffuse: {:?}", [Vec3::Y, Vec3::X, Vec3::NEG_X, Vec3::Z, Vec3::NEG_Z, Vec3::NEG_Y].map(sky));
                                    if let Some(c) = cabin_probe.as_ref() {
                                        c.dump(&device, &queue, &format!("{f}.cabin"));
                                    }
                                }
                            }
                            if let Ok(dir) = crate::envc::var("EVOVIEW_DASH_DUMP") {
                                let at = crate::envc::var("EVOVIEW_BENCH_SHOT_FRAME").ok().and_then(|v| v.parse().ok()).unwrap_or(0u64);
                                if n == at {
                                    for (k, (pi, t)) in materials.dash_targets.iter().enumerate() {
                                        let (w, h, px) = crate::fxgpu::read_rgba(&device, &queue, t);
                                        let p = std::path::Path::new(&dir).join(format!("drive_dash_{k}_page{pi}.png"));
                                        crate::shot::write_png(&p, w, h, &px);
                                        println!("dash dump: {}", p.display());
                                    }
                                }
                            }
                            if b.after_submit(&device, submitted) {
                                b.report();
                                crate::bench::release();
                                crate::material::release();
                                elwt.exit();
                                return;
                            }
                        }
                    }
                    _ => {}
                },
                // NGX's feature goes before the device it was made on
                Event::LoopExiting => {
                    crate::material::release();
                    if let Some(d) = dlss.take() {
                        d.shutdown(&device);
                    }
                    if let Some(f) = fsr.take() {
                        f.shutdown(&device);
                    }
                }
                Event::AboutToWait => {
                    let budget = frame_budget.or_else(|| drive_pace.as_ref().map(|p| std::time::Duration::from_secs_f32(p.period() * 0.97)));
                    // paused, or down in the task bar: a picture that stands
                    // still, or none, needs no 82 a second (online the others
                    // see us move)
                    let rest = if opts.mp.is_some() || (bench.is_some() && crate::envc::var_os("EVOVIEW_BENCH_REST").is_none()) {
                        None
                    } else if window.is_minimized() == Some(true) {
                        Some(std::time::Duration::from_millis(66))
                    } else {
                        pause.open.then(|| std::time::Duration::from_millis(33))
                    };
                    if let Some(budget) = budget.max(rest) {
                        let slept_from = std::time::Instant::now();
                        // A plain sleep, not ControlFlow::WaitUntil: winit's
                        // wait rounds to the 15.6 ms Windows timer tick and a
                        // 60 fps cap came out near 20 fps. std's sleep uses a
                        // high-resolution timer. Scheduled from the ideal
                        // time so the average rate is the cap; resyncs after
                        // a stall.
                        let now = std::time::Instant::now();
                        if now < next_frame {
                            std::thread::sleep(next_frame - now);
                        }
                        next_frame = (next_frame + budget).max(std::time::Instant::now());
                        if let Some(p) = drive_pace.as_mut() {
                            p.slept = slept_from.elapsed().as_secs_f32();
                        }
                    }
                    window.request_redraw();
                }
                _ => {}
            }
        })
        .unwrap();
}

struct Targets {
    depth: wgpu::TextureView,
    depth_tex: wgpu::Texture,
    msaa: wgpu::TextureView,
}

/// How wgpu's Vulkan allocator takes device memory: in blocks of 8 MB
/// growing to 64, anything of 8 MB or more in a block of its own
/// (MemoryUsage). wgpu's default (Performance) starts at 128 MB blocks
/// growing to 512 and left 150-300 MB more allocated than was in use;
/// EVOVIEW_MEM_HINTS=perf brings it back for A/B runs. See also
/// vendor/gpu-alloc/PATCH.md: the bigger part of the same saving.
pub fn memory_hints() -> wgpu::MemoryHints {
    match crate::envc::var("EVOVIEW_MEM_HINTS").ok().as_deref() {
        Some("perf") => wgpu::MemoryHints::Performance,
        _ => wgpu::MemoryHints::MemoryUsage,
    }
}

fn make_targets(device: &wgpu::Device, w: u32, h: u32, format: wgpu::TextureFormat, samples: u32) -> Targets {
    let scene = if HDR.load(std::sync::atomic::Ordering::Relaxed) { HDR_FORMAT } else { format };
    let size = wgpu::Extent3d {
        width: w,
        height: h,
        depth_or_array_layers: 1,
    };
    let tex = |fmt| {
        device
            .create_texture(&wgpu::TextureDescriptor {
                label: None,
                size,
                mip_level_count: 1,
                sample_count: samples,
                dimension: wgpu::TextureDimension::D2,
                format: fmt,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            })
    };
    // sampled by the TAA resolve (taa.rs) as well as drawn into, and read
    // by DLSS through its texture
    let depth_tex = tex(wgpu::TextureFormat::Depth32Float);
    // the multisampled colour target; without MSAA nothing draws into it
    // (the main pass goes straight to the TAA / post target), so a 1x1
    // stand-in: a full-size RGBA16F one was 28 MB at 2560x1440
    let msaa = if samples > 1 {
        tex(scene)
    } else {
        device.create_texture(&wgpu::TextureDescriptor {
            label: Some("msaa colour (unused)"),
            size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: scene,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        })
    };
    Targets {
        depth: depth_tex.create_view(&Default::default()),
        depth_tex,
        msaa: msaa.create_view(&Default::default()),
    }
}

/// Device limits: wgpu's defaults, but with as many sampled textures per
/// stage as the adapter offers (up to 32). The car shader binds 18, one more
/// than the default 16 allows on a strict adapter.
/// Worker threads for recording the frame's passes (see `par` in `run`):
/// 4 by default, 0 (all on the render thread) with fewer than 4 cores.
/// EVOVIEW_PAR_ENC=N: at most N; 0: none.
fn par_enc_workers() -> usize {
    static PAR_ENC: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *PAR_ENC.get_or_init(|| {
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        let want = crate::envc::var("EVOVIEW_PAR_ENC").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(crate::simpool::quarter(4, 6));
        // (never more than half the cores: the simulation has threads too)
        let want = want.min(cores / 2);
        if cores >= 4 { want.min(cores - 1) } else { 0 }
    })
}

/// Instance rows (20 floats a car, its matrix first) of a contact-shadow
/// quad modelled at height `y`, to lie just over the road the rows stand on.
fn on_road_rows(rows: &[f32], y: f32) -> Vec<f32> {
    let mut v = rows.to_vec();
    for r in v.chunks_exact_mut(20) {
        for i in 0..3 {
            r[12 + i] += r[4 + i] * (0.012 - y);
        }
    }
    v
}

/// Whether pass `slot` (0 effects and dash, 1 shadows, 2 mirrors, 3 probe,
/// 4 cars, 5 the track's opaque batches, 6 motion vectors) is recorded on a
/// worker when there are any. Each one is a command buffer of its own, and
/// a command buffer costs the submit a walk over everything it uses.
/// EVOVIEW_PAR_JOBS=<bit mask>: which ones (the rest on the render thread).
fn par_job(slot: usize) -> bool {
    static JOBS: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    par_enc_workers() > 0 && *JOBS.get_or_init(|| {
        crate::envc::var("EVOVIEW_PAR_JOBS").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(PAR_JOBS)
    }) & (1 << slot) != 0
}

/// The motion vectors' place among the recorded jobs: the last.
const MOTION_JOB: usize = 8;
/// So many draws of the track's opaque scenery are recorded by two threads,
/// and half as many of the rest leave the render thread (each more command
/// buffer costs the submit a walk).
const MANY_DRAWS: u64 = 1500;

/// The passes recorded on workers by default (see `par_job`).
const PAR_JOBS: u32 = 0b111_1111;

fn smoothstep(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn limits(adapter: &wgpu::Adapter) -> wgpu::Limits {
    let have = adapter.limits().max_sampled_textures_per_shader_stage;
    if have < 22 {
        eprintln!("warning: this GPU allows {have} textures per shader stage; the car shader needs 22 (19 + the effects' FunctionMask2, Dirt_Map)");
    }
    wgpu::Limits {
        max_sampled_textures_per_shader_stage: have.min(32).max(16),
        // (the default stops a buffer at 256 MiB: a mesh with more than
        // 3.36 M instance rows - ten Nordschleife-sized tiles - panicked)
        // At most 2 GiB: Vulkan on Windows reports u64::MAX, which left
        // cull.rs's row clamp and wgpu's own size check doing nothing, and a
        // buffer past what the driver allocates is a device error (panic).
        // EVOVIEW_MAX_BUFFER_MB: another cap.
        max_buffer_size: adapter.limits().max_buffer_size.min(
            crate::envc::var("EVOVIEW_MAX_BUFFER_MB").ok().and_then(|v| v.parse::<u64>().ok()).map_or(1 << 31, |mb| mb << 20)),
        ..wgpu::Limits::default()
    }
}

/// Mirrors and the reflection probe show what the game's show (cull.rs
/// Side); EVOVIEW_VIEW_LOD=own: by size on screen.
fn game_lods() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_VIEW_LOD").map_or(true, |v| v != "0" && v != "own"))
}

/// LOD distance scale for a small view of focal length `focal` px next to
/// the main camera's `main` (cull.rs update_view); EVOVIEW_VIEW_LOD=0: off.
fn view_lod_scale(main: f32, focal: f32) -> f32 {
    static OFF: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *OFF.get_or_init(|| crate::envc::var("EVOVIEW_VIEW_LOD").map_or(false, |v| v == "0")) || focal <= 0.0 {
        return 1.0;
    }
    (main / focal).max(1.0)
}

/// Driving's frame pacing: every frame on screen for k whole refreshes.
struct Pace {
    hz: f32,
    k: f32,
    k_min: f32,
    miss: u32,
    fast: u32,
    n: u32,
    /// the pacing sleep inside the last frame (not work)
    slept: f32,
    /// measured time not yet stepped: snapping each frame to the period
    /// alone drifts the sim off real time when the real rate is not the
    /// assumed one (VRR, a monitor change)
    err: f32,
}

impl Pace {
    /// `cap` the menu's: at most so many, each frame for a whole number of
    /// refreshes. None: no pacing (no cap, or the screen's rate is not known).
    fn new(hz: f32, cap: crate::gfxset::Cap) -> Option<Pace> {
        use crate::gfxset::Cap;
        if !hz.is_finite() || hz < 20.0 || cap == Cap::Off {
            return None;
        }
        let most = crate::envc::var("EVOVIEW_DRIVE_FPS").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(hz);
        let (k, k_min) = match cap {
            Cap::Fps(f) => (crate::gfxset::refreshes(hz, f), crate::gfxset::refreshes(hz, f)),
            _ => {
                let k_min = (hz / most.max(1.0)).ceil().max(1.0);
                ((hz / 90.0).ceil().max(1.0).max(k_min), k_min)
            }
        };
        Some(Pace { hz, k, k_min, miss: 0, fast: 0, n: 0, slept: 0.0, err: 0.0 })
    }

    fn period(&self) -> f32 {
        self.k / self.hz
    }

    /// Take the measured frame time; give the dt to step by. Misses (a frame
    /// that ran a refresh long) push k up, a long run with room to spare
    /// for k - 1 brings it down.
    fn frame(&mut self, m: f32) -> f32 {
        let p = self.period();
        self.n += 1;
        // the work: the frame minus the pacing sleep (vsync's own wait is
        // still in it, so "fast" is judged against k - 1 refreshes)
        let work = m - self.slept;
        if work > p * 1.02 {
            self.miss += 1;
        }
        if work < (self.k - 1.0) / self.hz * 0.8 {
            self.fast += 1;
        }
        if self.n >= 90 {
            // (a cap in the menu may start it past 3)
            if self.miss > 20 && self.k < self.k_min.max(3.0) {
                self.k += 1.0;
                println!("drive pacing: every {:.0} refreshes = {:.1} fps", self.k, self.hz / self.k);
            } else if crate::envc::var_os("EVOVIEW_PACE_DOWN").is_some() && self.fast > 85 && self.k > self.k_min {
                self.k -= 1.0;
                println!("drive pacing: every {:.0} refreshes = {:.1} fps", self.k, self.hz / self.k);
            }
            self.n = 0;
            self.miss = 0;
            self.fast = 0;
        }
        if (m - p).abs() < 0.3 * p {
            // the period, nudged by a tenth of the time owed, so the steps
            // add up to the real time while each one stays even
            let out = (p + 0.1 * self.err).clamp(0.7 * p, 1.3 * p);
            self.err = (self.err + m - out).clamp(-p, p);
            out
        } else {
            self.err = 0.0;
            m
        }
    }
}

/// One pick from the pause menu (pause.rs); true = quit.
fn pause_cmd(cmd: crate::pause::Cmd, pause: &mut crate::pause::Pause, opts: &mut ViewOpts) -> bool {
    use crate::pause::Cmd;
    let track = opts.track_id.clone().unwrap_or_else(|| "track".into());
    // the sheet for the car as it runs, or `over` (bytes, name) instead
    let sheet = |opts: &mut ViewOpts, over: Option<(&[u8], String)>| -> Result<crate::setup::Sheet, String> {
        let pt = opts.pits.as_mut().ok_or("no car data here")?;
        let names: Vec<String> = pt.car.compounds.iter().map(|c| c.name.clone()).collect();
        let (vfs, p) = pt.car.aero_src.as_mut().ok_or("the car's data is not open")?;
        crate::setup::sheet_for(vfs, p, &names, over)
    };
    match cmd {
        Cmd::OpenSetup => match sheet(opts, None) {
            Ok(s) => pause.show_setup(s),
            Err(e) => pause.say(e),
        },
        Cmd::PitMenu => {
            if let (Some(pt), Some(td)) = (opts.pits.as_mut(), opts.track_drive.as_mut()) {
                if !pt.menu {
                    pt.key(crate::pits::Key::Menu, td);
                }
            }
        }
        Cmd::Pits => {
            if let (Some(pt), Some(td)) = (opts.pits.as_mut(), opts.track_drive.as_mut()) {
                pt.key(crate::pits::Key::Garage, td);
            }
        }
        Cmd::Apply(bytes) => match (opts.pits.as_mut(), opts.track_drive.as_mut()) {
            (Some(pt), Some(td)) => match crate::setup::apply_live(td, pt, &bytes, &track) {
                Ok(m) => {
                    if let Some(s) = pause.sheet.as_mut() {
                        s.commit();
                    }
                    pause.say(m);
                    pause.open = false;
                }
                Err(e) => pause.say(e),
            },
            _ => pause.say("no car to put it on"),
        },
        Cmd::SaveCopy(bytes) => {
            let screen = pause.sheet.as_ref().map_or("car".to_string(), |s| s.car_screen.clone());
            match crate::setup::save(&bytes, &screen, &track, &crate::setup::copy_name()) {
                Ok(p) => pause.say(format!("saved {}", p.display())),
                Err(e) => pause.say(format!("could not save: {e}")),
            }
        }
        Cmd::Load(path) => match std::fs::read(&path) {
            Ok(d) => {
                let name = path.file_stem().map_or("setup".into(), |s| s.to_string_lossy().to_string());
                match sheet(opts, Some((&d, name.clone()))) {
                    Ok(s) => {
                        pause.show_setup(s);
                        pause.say(format!("{name} loaded: Apply in the pits to drive it"));
                    }
                    Err(e) => pause.say(e),
                }
            }
            Err(e) => pause.say(format!("{}: {e}", path.display())),
        },
        Cmd::Teleport(i) => {
            if let (Some((name, pos, yaw)), Some(td)) = (pause.places.get(i).cloned(), opts.track_drive.as_mut()) {
                if td.place_from(pos, yaw, 1.5) {
                    // out of the garage / the box: the crew lets go
                    if let Some(pt) = opts.pits.as_mut() {
                        pt.stage = crate::pits::Stage::Driving;
                        pt.menu = false;
                    }
                    pause.say(format!("{} - drive on", name.trim_start_matches("★ ")));
                } else {
                    pause.say(format!("{name}: no ground to stand on there"));
                }
            }
        }
        Cmd::SaveSpot => {
            if let Some(td) = opts.track_drive.as_ref() {
                match crate::freeroam::save(&track, td.pos, td.yaw) {
                    Ok(n) => {
                        pause.places.insert(0, (format!("★ {n}"), td.pos, td.yaw));
                        pause.say(format!("saved as {n} (Places)"));
                    }
                    Err(e) => pause.say(format!("could not save the spot: {e}")),
                }
            }
        }
        Cmd::Quit => return true,
    }
    false
}

#[cfg(test)]
mod shadow_tests {
    use super::*;

    /// Under a low sun the near shadow map has what stands within some 90 m of
    /// the first 51 m of the view, whichever way that looks.
    #[test]
    fn a_low_sun_shines_past_far_trees() {
        let low = Vec3::new(0.95, 0.04, 0.3).normalize();
        for (ahead, want) in [(low, 116.0), (-low, 64.0), (low.cross(Vec3::Y).normalize(), 90.0)] {
            let from_eye = near_reach_to(ahead * 60.0, low, 0.0) + ahead.dot(low) * 60.0;
            assert!((from_eye - want).abs() <= 8.0, "{from_eye} for {want}");
        }
        assert_eq!(near_reach_to(low * 60.0, Vec3::new(0.0, 0.8, 0.6), 0.0), 800.0);
        // at the border of two steps it stays what it was (every other one draws
        // the map again)
        let side = low.cross(Vec3::Y).normalize();
        let at = |x: f32, was| near_reach_to(side * 60.0 - low * (x - 90.0), low, was);
        let (a, b) = (at(86.0, 0.0), at(87.0, 0.0));
        assert!((a, b) == (80.0, 96.0) && at(87.0, a) == a && at(86.0, b) == b && at(100.0, a) == b);
        // and a caster beyond it is not in the map
        let m = light_matrix_reach(Vec3::ZERO, SHADOW_SPAN, 100.0);
        let sun = crate::sky::key_dir();
        assert!(m.project_point3(sun * 90.0).z > 0.0 && m.project_point3(sun * 110.0).z < 0.0);
    }
}

#[cfg(test)]
mod shader_tests {
    /// The car shader as the renderer builds it parses and validates (naga,
    /// as wgpu does at pipeline creation) - its tyre flex included.
    #[test]
    fn car_shader_validates() {
        use wgpu::naga;
        let src = super::prepass_invariant(&super::car_wgsl(include_str!("shader.wgsl")));
        let module = naga::front::wgsl::parse_str(&src).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        naga::valid::Validator::new(naga::valid::ValidationFlags::all(), naga::valid::Capabilities::all())
            .validate(&module)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
    }
}
