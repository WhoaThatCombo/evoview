//! Post-processing after TAA on tracks (post.wgsl): the game's veil (bloom),
//! eye-focus vignette, sharpening, motion blur and auto exposure.
//!
//! What the game has and where its numbers come from:
//!   veil        EnvironmentShadingGlobalSetting.soft_veil_params_sun_
//!               elevation (common_assets/curves/veil_curves/soft.curve4):
//!               x intensity 0.35 by day / 0.33 at night, to the 4th power,
//!               y threshold 0.3 / 0.005 of the light before the exposure;
//!               the passes are 051d7ce0, 051d6900 and 051d9570
//!   vignette    PostProcessingSettings.eyeParameters (natural / tv presets:
//!               eyeFocusVignette, pow 0.65, intensity 1)
//!   sharpen     VideoSettings.sharpening (AMD CAS in the exe)
//!   motion blur VideoSettings.motionBlur strength
//!   exposure    PostProcessingSettings.exposure: auto exposure on in every
//!               natural / tv preset, speedUp / speedDown per second
//!   dof         the TV cameras' .graphicsoverride depthOfField (cams.rs Dof),
//!               the game's Low/Medium path (exe shaders 047806d0 CoC and
//!               0477f350 composite): a blurred mip chain, two mips mixed in
//!               by a foreground and a background circle of confusion
//! ⚠ The input is the TAA output, already tonemapped and graded, so the veil
//! threshold is mapped into display range and auto exposure is a feedback
//! loop on the displayed luminance (an exposure multiplier the scene shaders
//! pick up next frame through grade_uniform), not the game's histogram of
//! linear light. Strengths not stored in content are guesses (strict PP1).

use glam::{Mat4, Vec3};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;

const MIP_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const LUM_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::R16Float;
const LUM_W: u32 = 64;
const LUM_H: u32 = 36;
const LEVELS: usize = 6;
/// uniform slots kept for the depth of field's mip chain
const DOF_SLOTS: usize = 16;
/// The blur-chain level clarity takes its local mean from (1/32 size) and
/// the one the sun shafts gather (1/8 size).
const CLARITY_MIP: usize = 4;
const SHAFT_MIP: usize = 2;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct U {
    inv_vp: [[f32; 4]; 4],
    prev_vp: [[f32; 4]; 4],
    obj_inv: [[f32; 4]; 4],
    obj_prev: [[f32; 4]; 4],
    obj_half: [f32; 4],
    veil: [f32; 4],
    fx: [f32; 4],
    dst: [f32; 4],
    src: [f32; 4],
    eye: [f32; 4],
    // x 1 = HDR input (tonemap here through the LUT), y LUT z (1 outdoor)
    hdr: [f32; 4],
    // last frame's view-projection seen from this frame's orientation: the
    // camera's travel without its rotation
    prev_vp_t: [[f32; 4]; 4],
    // x share of the camera rotation's blur
    blur: [f32; 4],
    // depth of field: x focus distance (<= 0 auto focus), y CoC range
    // (20 - aperture * 0.9375), z foreground distance, w background distance
    dof: [f32; 4],
    // x auto-focus samples, y their radius (pixels), zw focus point (uv)
    dof2: [f32; 4],
    // xyz camera forward, w 1 = depth of field on
    fwd: [f32; 4],
    // sun shafts: xy the sun on screen (uv), z intensity, w 1 = on
    shaft: [f32; 4],
    // x clarity (local contrast) strength, y its midtone width; zw unused
    look: [f32; 4],
}

/// The auto-exposure multiplier (log2, as f32 bits) the scene shaders use.
static AE_LOG2: AtomicU32 = AtomicU32::new(0);

/// Exposure multiplier from auto exposure (1 when off).
pub fn ae_mult() -> f32 {
    f32::from_bits(AE_LOG2.load(Ordering::Relaxed)).exp2()
}

// ------------------------------------------------- the game's auto exposure --
// (exe compute shaders 0x51d36f0 histogram / 0x51d4c70 average, 2026-12-11
// build; numbers from the Imola 13:00 pit-lane capture.) Per frame: a
// 256-bin histogram of log2 Rec.709 luminance over the HDR scene at 1/8
// size (bin 0 below 0.005, else 1 + saturate((log2 L - minLog) / range) x
// 254); the average of the bins between the lowPercent and highPercent
// pixel counts, each bin worth 2^(i / 256 x range + minLog); clamped to
// [minAvg, maxAvg]; eased toward at speedUp / speedDown; the tonemap then
// multiplies the scene by key / adapted. Here the 64 x 36 readback stands
// in for the 1/8 image, and GAME_UNITS turns our radiance into the game's.

/// The total multiplier on the scene in game-AE mode (f32 bits; 0 = unset).
static GAME_EXP: AtomicU32 = AtomicU32::new(0);

/// Game-AE mode: the multiplier the scene shaders apply outdoors, replacing
/// the calibrated exposure chain. None when off or not adapted yet.
pub fn game_exposure() -> Option<f32> {
    if !game_ae_on() {
        return None;
    }
    // EVOVIEW_GAME_EXPOSURE: a fixed multiplier (a capture's exposureOutput,
    // for like-for-like comparisons)
    static FIXED: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
    if let Some(f) = *FIXED.get_or_init(|| crate::envc::var("EVOVIEW_GAME_EXPOSURE").ok().and_then(|v| v.parse().ok())) {
        return Some(f);
    }
    let v = f32::from_bits(GAME_EXP.load(Ordering::Relaxed));
    // before the first readback: a mid-range average
    Some(if v > 0.0 { v } else { game_units() * game_ae_now().key / 0.15 })
}

pub struct GameAe {
    pub min_log: f32,
    pub range: f32,
    pub low: f32,
    pub high: f32,
    pub min_avg: f32,
    pub max_avg: f32,
    /// key ("exposure" in the shader's cbuffer)
    pub key: f32,
    /// per-second rates; the shader's per-frame factors are 1 - exp(-rate dt)
    pub up: f32,
    pub down: f32,
}

pub const GAME_AE_NOON: GameAe = GameAe {
    min_log: -4.5, range: 9.5, low: 0.7, high: 0.97, min_avg: 0.036, max_avg: 0.27, key: 0.3275,
    // the capture's factors 0.0952 / 0.1219 are 1 - exp(-0.1) / 1 - exp(-0.13)
    // per frame; at the 60 fps the game ran at here: 6 / 7.8 per second
    up: 6.0, down: 7.8,
};

/// The game's auto exposure at this time of day: its natural1 preset's
/// curves over the sun angle (sky::curves N1_*). key = 2^comp / 1.2, the
/// clamp = 0.18 x [min, max] brightness. Without a chosen time of day, the
/// captured noon.
pub fn game_ae_now() -> GameAe {
    if crate::sky::active() { game_ae_at(crate::sky::now().angle, crate::rain::gloominess()) } else { GAME_AE_NOON }
}

pub fn game_ae_at(angle: f32, gloom: f32) -> GameAe {
    use crate::sky::curves::{N1_COMP, N1_COMP_GLOOM, N1_MIN};
    // (a gloomy day is exposed up by 0.8 EV: at noon the sun's curve has -1.35)
    let comp = N1_COMP.at(angle).max(N1_COMP_GLOOM.at(gloom));
    let max_avg = 0.18 * 1.5;
    // at dusk the minimum passes the maximum; the shader's clamp then
    // returns the maximum
    GameAe { min_avg: (0.18 * N1_MIN.at(angle)).min(max_avg), max_avg, key: comp.exp2() / 1.2, ..GAME_AE_NOON }
}

/// The game's percentile average of a set of luminances (game units),
/// before the [minAvg, maxAvg] clamp.
pub fn game_ae_average(ae: &GameAe, lums: &[f32]) -> f32 {
    let mut hist = [0u32; 256];
    for &l in lums {
        let bin = if !(l >= 0.005) {
            0
        } else {
            (((l.log2() - ae.min_log) / ae.range).clamp(0.0, 1.0) * 254.0 + 1.0) as usize
        };
        hist[bin.min(255)] += 1;
    }
    let n = lums.len().max(1) as f32;
    let (mut low, mut high) = (ae.low * n, ae.high * n);
    let (mut sum, mut weight) = (0.0f32, 0.0f32);
    for (i, &c) in hist.iter().enumerate() {
        let c = c as f32;
        let skip = low.min(c);
        low -= skip;
        high -= skip;
        let take = high.min(c - skip);
        high -= take;
        sum += (i as f32 / 256.0 * ae.range + ae.min_log).exp2() * take;
        weight += take;
    }
    sum / weight.max(0.005)
}

/// EVOVIEW_GAME_UNITS: our scene radiance x this = the game's (measured on
/// matched Imola frames; see docs/LOOK_PARITY.md).
pub fn game_units() -> f32 {
    static K: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *K.get_or_init(|| crate::envc::f32_or("EVOVIEW_GAME_UNITS", 1.0))
}

/// The game's auto exposure drives the outdoor exposure (with the game's
/// grade: EVOVIEW_GRADE_TRACK=game; EVOVIEW_GAME_AE=0 keeps ours).
pub fn game_ae_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::grade::track_uses_game_grade()
        && crate::envc::var("EVOVIEW_GAME_AE").map_or(true, |v| v != "0"))
}

/// Whether the exposure of this camera's picture leaves the driven car out of
/// account: from the driver's seat, the dash and the car's other cameras
/// (autoExposureSkipTheFocusedCar: DrivableInternal and Onboard). From the
/// bonnet, the T-cam and the bumper it does not: in the game's own pictures
/// there the brightest third is at the key with the car in it (Suzuka in
/// dull weather, a white bonnet: 1.02 of it, without the bonnet 0.64).
pub fn exposure_skips_car(c: &crate::fxdata::CarCam) -> bool {
    !c.drivable || c.mode == 1 || c.mode == 4
}

struct Target {
    view: wgpu::TextureView,
    w: u32,
    h: u32,
}

pub struct Post {
    pipe_mip: wgpu::RenderPipeline,
    pipe_up: wgpu::RenderPipeline,
    pipe_out: wgpu::RenderPipeline,
    pipe_lum: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
    samp: wgpu::Sampler,
    ubufs: Vec<wgpu::Buffer>,
    /// TAA writes here; the composite reads it
    pub input: wgpu::TextureView,
    input_tex: wgpu::Texture,
    mips: Vec<Target>,
    /// the depth of field's blurred chain: [0] half size .. 1x1
    dof_mips: Vec<Target>,
    lum: wgpu::Texture,
    lum_view: wgpu::TextureView,
    readback: wgpu::Buffer,
    pending: Arc<AtomicBool>,
    mapped: Arc<AtomicBool>,
    format: wgpu::TextureFormat,
    size: (u32, u32),
    prev_vp: Option<Mat4>,
    obj: Option<(Mat4, Vec3)>,
    obj_prev: Option<Mat4>,
    eye: Vec3,
    prev_eye: Option<Vec3>,
    dt: f32,
    pub blur_rot: f32,
    black: wgpu::TextureView,
    /// strengths (EVOVIEW_VEIL, _VIGNETTE, _SHARPEN, _MOTION_BLUR, _AE)
    pub veil: f32,
    pub vignette: f32,
    pub sharpen: f32,
    /// the menu's brightness (EVOVIEW_BRIGHTNESS, 1 = as graded): a gamma on
    /// the finished picture, so black and white stay
    pub brightness: f32,
    pub motion_blur: f32,
    /// moving cars blur by their motion vectors (EVOVIEW_MOTION_BLUR_MV=0:
    /// the depth reprojection only, every car but the driven one static)
    mv_blur: bool,
    pub ae: bool,
    /// the current camera's depth of field (TV cameras), EVOVIEW_DOF=0 off
    pub dof: Option<crate::cams::Dof>,
    pub dof_on: bool,
    /// local contrast (EVOVIEW_CLARITY, 0 off) and sun shafts
    /// (EVOVIEW_SHAFTS, 0 off)
    pub clarity: f32,
    pub shafts: f32,
    ae_log2: f32,
    /// game-AE mode: adapted average (game units) and the multiplier the
    /// luminance image in flight was exposed with
    game_adapted: f32,
    game_mult_copied: f32,
    /// this camera looks out of the driven car: its pixels do not count for
    /// the exposure (`exposure_skips_car`). A cabin is most of the picture and
    /// near black: with it the view outside came out three times too bright.
    pub skip_car: bool,
    /// ... only where the camera is in the car (a free one)
    pub skip_in_car: bool,
    /// the driver's eyes in the car's box (`set_object`), for the exposure
    pub driver_at: Option<Vec3>,
    /// the game's [min, max] brightness clamp on the adapted average
    ae_clamp: bool,
    /// time since the last luminance readback arrived (auto exposure steps
    /// once per readback, every 2-3 frames)
    ae_dt: f32,
    last: std::time::Instant,
}

impl Post {
    /// `format` is what TAA writes (HDR_FORMAT in the HDR pipeline), `out`
    /// the screen's; `lut` the game's grading LUT (grade.rs) the HDR
    /// composite tonemaps through.
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat, out: wgpu::TextureFormat, w: u32, h: u32,
               samples: u32, _lut: &wgpu::TextureView) -> Post {
        // the output dither is for an 8-bit swapchain only
        let dither = matches!(out, wgpu::TextureFormat::Bgra8UnormSrgb | wgpu::TextureFormat::Rgba8UnormSrgb)
            && crate::envc::var("EVOVIEW_DITHER").map_or(true, |v| v != "0");
        let src = include_str!("post.wgsl")
            .replace("DEPTH_TEXTURE", if samples > 1 { "texture_depth_multisampled_2d" } else { "texture_depth_2d" })
            .replace("DITHER_ON", if dither { "true" } else { "false" });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("post"),
            source: wgpu::ShaderSource::Wgsl(src.into()),
        });
        let tex = |b: u32, st: wgpu::TextureSampleType, ms: bool| wgpu::BindGroupLayoutEntry {
            binding: b,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture { sample_type: st, view_dimension: wgpu::TextureViewDimension::D2, multisampled: ms },
            count: None,
        };
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("post bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                tex(1, wgpu::TextureSampleType::Float { filterable: true }, false),
                tex(2, wgpu::TextureSampleType::Float { filterable: true }, false),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                tex(4, wgpu::TextureSampleType::Depth, samples > 1),
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true },
                                                     view_dimension: wgpu::TextureViewDimension::D3, multisampled: false },
                    count: None,
                },
                // depth of field: the foreground and background blur mips
                tex(6, wgpu::TextureSampleType::Float { filterable: true }, false),
                tex(7, wgpu::TextureSampleType::Float { filterable: true }, false),
                // motion vectors (motion.rs), for the motion blur
                tex(8, wgpu::TextureSampleType::Float { filterable: true }, false),
                // the input's blur chain for clarity (local mean) and the sun
                // shafts' source
                tex(9, wgpu::TextureSampleType::Float { filterable: true }, false),
                tex(10, wgpu::TextureSampleType::Float { filterable: true }, false),
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("post layout"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let mk = |label: &str, fmt: wgpu::TextureFormat, blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout),
                vertex: wgpu::VertexState { module: &shader, entry_point: "vs_main", compilation_options: Default::default(), buffers: &[] },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: "fs_main",
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format: fmt, blend, write_mask: wgpu::ColorWrites::ALL })],
                }),
                primitive: Default::default(),
                depth_stencil: None,
                multisample: Default::default(),
                multiview: None,
                cache: None,
            })
        };
        let add = wgpu::BlendState {
            color: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add },
            alpha: wgpu::BlendComponent::REPLACE,
        };
        let pipe_mip = mk("post mip", MIP_FORMAT, None);
        let pipe_up = mk("post up", MIP_FORMAT, Some(add));
        let pipe_out = mk("post out", out, None);
        let pipe_lum = mk("post lum", LUM_FORMAT, None);
        let samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("post"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            ..Default::default()
        });
        let ubufs = (0..(LEVELS * 2 + 3 + DOF_SLOTS)).map(|_| device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("post u"),
            size: std::mem::size_of::<U>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })).collect();
        let (input_tex, mips, dof_mips) = Self::targets(device, format, w, h);
        let input = input_tex.create_view(&Default::default());
        let lum = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("post lum"),
            size: wgpu::Extent3d { width: LUM_W, height: LUM_H, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: LUM_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let lum_view = lum.create_view(&Default::default());
        let readback = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("post lum readback"),
            size: 256 * LUM_H as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let black = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("post black"),
            size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: MIP_FORMAT,
            usage: wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        }).create_view(&Default::default());
        let ae = crate::envc::var("EVOVIEW_AE").map_or(true, |v| v != "0");
        if !ae {
            AE_LOG2.store(0f32.to_bits(), Ordering::Relaxed);
        }
        Post {
            pipe_mip, pipe_up, pipe_out, pipe_lum, bgl, samp, ubufs, input, input_tex, mips, dof_mips, lum, lum_view, readback,
            pending: Arc::new(AtomicBool::new(false)),
            mapped: Arc::new(AtomicBool::new(false)),
            format, size: (w, h), prev_vp: None, obj: None, obj_prev: None, eye: Vec3::ZERO, prev_eye: None, dt: 1.0 / 60.0, black,

            veil: crate::envc::f32_or("EVOVIEW_VEIL", 1.0),
            // off: Natural 7 (Josh's preset) has no eyeParameters, so the
            // game draws no eye-focus vignette. EVOVIEW_VIGNETTE=1 brings it back.
            vignette: crate::envc::f32_or("EVOVIEW_VIGNETTE", 0.0),
            // 0.5. ⚠ Was 1.0, tuned on edge sharpness alone: against a 4x
            // supersampled no-TAA reference of the same moving frame it put
            // 1.25x the reference's fine-detail energy on screen and the
            // surplus was TAA's jitter residue made into grain - textures
            // read low-quality / compressed. 0.5 lands on the reference's
            // detail (1.01x) with the best match to it (correlation 0.794
            // vs 0.762; road 0.889 vs 0.856). gfx/score.py measures it.
            sharpen: crate::envc::f32_or("EVOVIEW_SHARPEN", 0.5),
            brightness: crate::envc::f32_or("EVOVIEW_BRIGHTNESS", 1.0),
            // the shutter as a share of a 60 Hz frame (4 ms), whatever the
            // frame rate: it was a share of the frame itself, so the smear
            // grew as fps fell. Camera rotation blurs at 35 %: turning in a
            // corner smeared the whole screen.
            motion_blur: crate::envc::f32_or("EVOVIEW_MOTION_BLUR", 0.25),
            blur_rot: crate::envc::f32_or("EVOVIEW_BLUR_ROT", 0.35),
            mv_blur: crate::envc::var("EVOVIEW_MOTION_BLUR_MV").map_or(true, |v| v != "0"),
            ae,
            dof: None,
            dof_on: crate::envc::var("EVOVIEW_DOF").map_or(true, |v| v != "0"),
            // off by default: next to the game they crushed the shade and
            // read as a filter (user, 2026-11-03: 'a lot different from the
            // real game in a worse way, kinda depressing')
            clarity: crate::envc::f32_or("EVOVIEW_CLARITY", 0.0),
            shafts: crate::envc::f32_or("EVOVIEW_SHAFTS", 0.0),
            ae_log2: 0.0,
            game_adapted: 0.0,
            game_mult_copied: 0.0,
            skip_car: false,
            skip_in_car: false,
            driver_at: None,
            ae_clamp: crate::envc::var("EVOVIEW_AE_CLAMP").map_or(true, |v| v != "0"),
            ae_dt: 0.0,
            last: std::time::Instant::now(),
        }
    }

    fn targets(device: &wgpu::Device, format: wgpu::TextureFormat, w: u32, h: u32) -> (wgpu::Texture, Vec<Target>, Vec<Target>) {
        let mk_tex = |label: &str, fmt, w: u32, h: u32, usage| device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d { width: w.max(1), height: h.max(1), depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: fmt,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | usage,
            view_formats: &[],
        });
        let mk = |label: &str, fmt, w, h| mk_tex(label, fmt, w, h, wgpu::TextureUsages::empty()).create_view(&Default::default());
        let copy = if crate::envc::var_os("EVOVIEW_HDR_DUMP").is_some() { wgpu::TextureUsages::COPY_SRC } else { wgpu::TextureUsages::empty() };
        let input = mk_tex("post input", format, w, h, copy);
        let mut mips = Vec::new();
        let (mut mw, mut mh) = (w, h);
        for _ in 0..LEVELS {
            mw = (mw / 2).max(1);
            mh = (mh / 2).max(1);
            mips.push(Target { view: mk("post mip", MIP_FORMAT, mw, mh), w: mw, h: mh });
        }
        // after the veil's levels: the sun shafts (the 1/4-size one's size)
        let (sw, sh) = (mips[1].w, mips[1].h);
        mips.push(Target { view: mk("post shafts", MIP_FORMAT, sw, sh), w: sw, h: sh });
        let mut dof_mips = Vec::new();
        let (mut mw, mut mh) = (w, h);
        while (mw > 1 || mh > 1) && dof_mips.len() < DOF_SLOTS {
            mw = (mw / 2).max(1);
            mh = (mh / 2).max(1);
            dof_mips.push(Target { view: mk("post dof mip", MIP_FORMAT, mw, mh), w: mw, h: mh });
        }
        (input, mips, dof_mips)
    }

    pub fn resize(&mut self, device: &wgpu::Device, w: u32, h: u32) {
        if (w, h) == self.size {
            return;
        }
        let (input, mips, dof_mips) = Self::targets(device, self.format, w, h);
        self.input = input.create_view(&Default::default());
        self.input_tex = input;
        self.mips = mips;
        self.dof_mips = dof_mips;
        self.size = (w, h);
        self.prev_vp = None;
    }

    pub fn set_eye(&mut self, e: Vec3) {
        self.eye = e;
    }

    /// The driven car, as for TAA (taa.rs set_object).
    pub fn set_object(&mut self, m: Option<Mat4>, half: Vec3) {
        if m.is_none() {
            self.obj_prev = None;
        }
        self.obj = m.map(|m| (m, half));
    }

    /// A camera cut: no motion blur across it.
    pub fn cut(&mut self) {
        self.prev_vp = None;
        self.obj_prev = None;
    }

    /// The veil's (intensity, threshold) for the current sun, keyed by sun
    /// zenith (0 overhead .. 180): the curve of the game's Veil video setting
    /// (common_assets/curves/veil_curves/<name>.curve4, x intensity, y
    /// threshold). EVOVIEW_VEIL_CURVE=soft|natural|cinematic; the default is
    /// Soft, the game's (enum 0; both frame captures have its numbers).
    pub fn veil_params() -> (f32, f32) {
        let zen = if crate::sky::active() { crate::sky::now().zenith } else { 40.0 };
        static CURVE: std::sync::OnceLock<String> = std::sync::OnceLock::new();
        let lerp = |keys: &[(f32, f32, f32)]| {
            let i = keys.iter().position(|k| zen <= k.0).unwrap_or(keys.len() - 1);
            if i == 0 {
                return (keys[0].1, keys[0].2);
            }
            let (a, b) = (keys[i - 1], keys[i]);
            let t = ((zen - a.0) / (b.0 - a.0).max(1e-3)).clamp(0.0, 1.0);
            (a.1 + (b.1 - a.1) * t, a.2 + (b.2 - a.2) * t)
        };
        match CURVE.get_or_init(|| crate::envc::var("EVOVIEW_VEIL_CURVE").unwrap_or_default().to_lowercase()).as_str() {
            "natural" => lerp(&[(0.0, 0.5, 2.0), (80.0, 0.5, 2.0), (90.0, 0.42, 0.02), (180.0, 0.42, 0.02)]),
            "cinematic" => lerp(&[(0.0, 1.3, 1.5), (50.0, 1.3, 1.5), (80.0, 1.0, 1.1), (90.0, 0.9, 0.05),
                                  (100.0, 0.9, 0.01), (180.0, 0.9, 0.01)]),
            _ => lerp(&[(0.0, 0.35, 0.3), (80.0, 0.35, 0.3), (90.0, 0.33, 0.005), (180.0, 0.33, 0.005)]),
        }
    }

    /// Read back last frames' luminance and move the exposure toward the
    /// target, at the preset's speeds (log2 units a second).
    fn adapt(&mut self) {
        let now = std::time::Instant::now();
        let dt = now.duration_since(self.last).as_secs_f32().min(0.25);
        self.last = now;
        // EVOVIEW_FIXED_DT (captures, A/B shots): the blur follows the
        // simulated frame, not how fast this machine drew it
        static FIXED: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
        self.dt = FIXED.get_or_init(|| crate::envc::var("EVOVIEW_FIXED_DT").ok().and_then(|v| v.parse::<f32>().ok()))
            .unwrap_or(dt).max(1e-4);
        // (the exposure with it: it took the drawing's own time)
        let dt = if crate::bench::exact() { self.dt } else { dt };
        // ⚠ the readback lands every 2-3 frames: stepped by one frame's dt
        // each time, the exposure adapted at 1/2-1/3 of its speed
        self.ae_dt = (self.ae_dt + dt).min(0.25);
        if !self.ae || !self.mapped.load(Ordering::Acquire) {
            return;
        }
        let dt = std::mem::take(&mut self.ae_dt);
        let mut sum = 0.0f32;
        let mut n = 0u32;
        let mut skipped = 0u32;
        let mut driver: Vec<f32> = Vec::new();
        let mut samples: Vec<f32> = Vec::with_capacity((LUM_W * LUM_H) as usize);
        {
            let data = self.readback.slice(..).get_mapped_range();
            for y in 0..LUM_H as usize {
                for x in 0..LUM_W as usize {
                    let o = y * 256 + x * 2;
                    let v = f16_to_f32(u16::from_le_bytes([data[o], data[o + 1]]));
                    if v < -500.0 {
                        skipped += 1;
                        continue; // the driven car (post.wgsl LUM_SKIP)
                    }
                    if v > 24.0 {
                        skipped += 1;
                        driver.push(v - 40.0); // (post.wgsl LUM_DRIVER)
                        continue;
                    }
                    // the centre counts double (what the eye looks at)
                    let dx = x as f32 / LUM_W as f32 - 0.5;
                    let dy = y as f32 / LUM_H as f32 - 0.5;
                    let w = if dx * dx + dy * dy < 0.08 { 2 } else { 1 };
                    if v.is_finite() {
                        sum += v * w as f32;
                        n += w;
                        samples.push(v);
                    }
                }
            }
        }
        self.readback.unmap();
        self.mapped.store(false, Ordering::Release);
        REQUESTED.store(false, Ordering::Release);
        self.pending.store(false, Ordering::Release);
        // (nothing but the driven car in view: the game goes by its driver, who
        // is no part of it, and without him by nothing: the average of no
        // pixels is 0, its least one after the clamp, and the picture opens
        // up, 051f5c10. ⚠ Left as it was, a view into the car was four times too
        // dark)
        if n == 0 && !(skipped > 0 && game_ae_on()) {
            return;
        }
        if n == 0 {
            samples = driver;
        }
        if game_ae_on() {
            // the samples are log2 of the exposed scene: back to game units
            let m = if self.game_mult_copied > 0.0 { self.game_mult_copied } else { 1.0 };
            let k = game_units();
            let lums: Vec<f32> = samples.iter().map(|l| l.exp2() / m * k).collect();
            let ae = &game_ae_now();
            let raw = game_ae_average(ae, &lums);
            let avg = raw.clamp(ae.min_avg, ae.max_avg);
            if self.game_adapted <= 0.0 {
                self.game_adapted = avg;
            } else {
                let rate = if avg > self.game_adapted { ae.up } else { ae.down };
                self.game_adapted += (avg - self.game_adapted) * (1.0 - (-rate * dt).exp());
            }
            let mult = k * ae.key / self.game_adapted.max(0.005);
            GAME_EXP.store(mult.to_bits(), Ordering::Relaxed);
            // EVOVIEW_GAME_EXPOSURE_LOG=1: the adapted multiplier, to fix
            // one with EVOVIEW_GAME_EXPOSURE for like-for-like comparisons
            if crate::envc::var_os("EVOVIEW_GAME_EXPOSURE_LOG").is_some() {
                println!("game exposure {mult:.4} (adapted {:.4})", self.game_adapted);
            }
            if crate::envc::var_os("EVOVIEW_AE_LOG").is_some() {
                eprintln!("game auto exposure: average {raw:.4} -> {avg:.4} (game units, x{k} ours), adapted {:.4}, scene x{mult:.4}",
                          self.game_adapted);
            }
            return;
        }
        let avg = sum / n as f32;
        // the displayed average log2 luminance of a well exposed daylight
        // frame (measured on the calibrated sunny Monza view: -3.1 at x1)
        // HDR measures linear light: the same calibrated frame is -2.84
        let hdr = crate::render::HDR.load(Ordering::Relaxed);
        let target = crate::envc::f32_or("EVOVIEW_AE_TARGET", if hdr { -2.85 } else { -3.0 });
        let mut err = (target - avg).clamp(-2.0, 2.0);
        // ⚠ The game divides by the adapted average CLAMPED to the preset's
        // [minBrightness, maxBrightness] (natural7 by day: 0.05..10). A day
        // scene in the game's units sits far above 10, so its exposure is
        // pinned: a cockpit or a shaded pit lane does not open up. Without
        // the clamp this loop raised the cockpit x2.7, pushed the outside
        // through the path-to-white shoulder and washed it out (windscreen
        // HSV saturation 0.137 vs 0.164 pinned). Model it: this frame's
        // average in game units = the sky model's average x how far the
        // frame sits from a normal one; the exposure the clamp allows,
        // relative to the sky model's, is the target. EVOVIEW_AE_CLAMP=0 off.
        if self.ae_clamp {
            let (l_model, lo, hi) = crate::sky::ae_clamp();
            let sky_exp = crate::sky::exposure().max(1e-6).log2();
            // how far the scene itself (exposure removed) sits from a normal frame
            let dev = avg - self.ae_log2 - sky_exp - target;
            let l_now = l_model * dev.exp2();
            let want = (l_model.clamp(lo, hi) / l_now.clamp(lo, hi)).log2();
            // Only where the model has the game pinned at the max clamp (day):
            // the night average leaves out the lamps (it would pin a lit
            // night at minBrightness, 1.5 stops darker than before), so
            // dusk and night keep the free loop. Blended over +-1 stop.
            let day = ((l_model / hi).log2() * 0.5 + 0.5).clamp(0.0, 1.0);
            err = err + ((want - self.ae_log2).clamp(-2.0, 2.0) - err) * day;
        }
        let (up, down) = (2.0f32, 1.0f32);
        let rate = if err > 0.0 { up } else { down };
        self.ae_log2 = (self.ae_log2 + err * rate * 0.35 * dt).clamp(-1.0, 1.6);
        AE_LOG2.store(self.ae_log2.to_bits(), Ordering::Relaxed);
        if crate::envc::var_os("EVOVIEW_AE_LOG").is_some() {
            eprintln!("auto exposure: avg log2 lum {avg:.2}, target {target:.2}, exposure x{:.2} (step over {:.1} ms)",
                      self.ae_log2.exp2(), dt * 1e3);
        }
    }

    fn pass(&self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, i: usize, u: U,
            pipe: &wgpu::RenderPipeline, a: &wgpu::TextureView, b: &wgpu::TextureView, depth: &wgpu::TextureView,
            out: &wgpu::TextureView, load: bool, w: u32, h: u32, lut: &wgpu::TextureView) {
        self.pass_dof(device, queue, enc, i, u, pipe, a, b, depth, out, load, w, h, lut, (b, b), &self.black, (b, b));
    }

    fn pass_dof(&self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, i: usize, mut u: U,
            pipe: &wgpu::RenderPipeline, a: &wgpu::TextureView, b: &wgpu::TextureView, depth: &wgpu::TextureView,
            out: &wgpu::TextureView, load: bool, w: u32, h: u32, lut: &wgpu::TextureView,
            dof: (&wgpu::TextureView, &wgpu::TextureView), mv: &wgpu::TextureView,
            look: (&wgpu::TextureView, &wgpu::TextureView)) {
        u.dst = [w as f32, h as f32, 1.0 / w.max(1) as f32, 1.0 / h.max(1) as f32];
        queue.write_buffer(&self.ubufs[i], 0, bytemuck::bytes_of(&u));
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("post bg"),
            layout: &self.bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.ubufs[i].as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(a) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(b) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::Sampler(&self.samp) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(depth) },
                wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::TextureView(lut) },
                wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(dof.0) },
                wgpu::BindGroupEntry { binding: 7, resource: wgpu::BindingResource::TextureView(dof.1) },
                wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::TextureView(mv) },
                wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(look.0) },
                wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::TextureView(look.1) },
            ],
        });
        let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("post"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: out,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: if load { wgpu::LoadOp::Load } else { wgpu::LoadOp::Clear(wgpu::Color::BLACK) },
                    store: wgpu::StoreOp::Store,
                },
            })],
            ..Default::default()
        });
        p.set_pipeline(pipe);
        p.set_bind_group(0, &bg, &[]);
        p.draw(0..3, 0..1);
    }

    /// Everything after TAA: `self.input` -> `out`. `vp` is the unjittered
    /// view-projection of this frame; `mv` this frame's motion vectors
    /// (motion.rs), when there are any.
    #[allow(clippy::too_many_arguments)]
    pub fn run(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder,
               depth: &wgpu::TextureView, out: &wgpu::TextureView, vp: Mat4, lut: &wgpu::TextureView,
               mv: Option<&wgpu::TextureView>) {
        self.adapt();
        let (w, h) = self.size;
        let (vi, vt) = Self::veil_params();
        let hdr = crate::render::HDR.load(Ordering::Relaxed);
        // The game's threshold is in the scene's light before the exposure
        // (the veil is made first, the tonemap exposes both); our picture is
        // exposed already. ⚠ It was held against the exposed picture, and at
        // night (0.02 there) everything glowed.
        let exposed = game_exposure().unwrap_or_else(|| crate::sky::exposure());
        let thr = if hdr { vt * exposed } else { vt / (1.0 + vt) };
        let base = U {
            inv_vp: vp.inverse().to_cols_array_2d(),
            prev_vp: self.prev_vp.unwrap_or(vp).to_cols_array_2d(),
            obj_inv: self.obj.map_or(Mat4::IDENTITY, |o| o.0.inverse()).to_cols_array_2d(),
            obj_prev: self.obj.map_or(Mat4::IDENTITY, |o| self.obj_prev.unwrap_or(o.0)).to_cols_array_2d(),
            obj_half: self.obj.map_or([0.0; 4], |o| [o.1.x, o.1.y, o.1.z, 1.0]),
            // veilIntensity = the curve's value to the 4th power (0.35 gives
            // the captures' 0.015006). It was x 0.14 by eye: 5 times that
            veil: [thr, if hdr { vi.powi(4) } else { vi * 0.35 } * self.veil, 0.5, 0.0],
            fx: [self.vignette, 0.65, self.sharpen,
                 if self.prev_vp.is_some() { self.motion_blur * (1.0 / 60.0) / self.dt.max(1.0 / 1000.0) } else { 0.0 }],
            dst: [0.0; 4],
            src: [1.0 / w.max(1) as f32, 1.0 / h.max(1) as f32, 0.0, 0.0],
            eye: [self.eye.x, self.eye.y, self.eye.z, 1.0],
            hdr: [if crate::render::HDR.load(Ordering::Relaxed) { 1.0 } else { 0.0 }, 1.0, 0.0, 0.0],
            prev_vp_t: (vp * Mat4::from_translation(self.eye - self.prev_eye.unwrap_or(self.eye))).to_cols_array_2d(),
            // y 1: the cars' pixels move by the motion vectors
            blur: [self.blur_rot, if mv.is_some() && self.mv_blur { 1.0 } else { 0.0 }, 0.0, 0.0],
            dof: [0.0; 4],
            dof2: [0.0; 4],
            fwd: [0.0; 4],
            shaft: [0.0; 4],
            look: [0.0; 4],
        };
        let mut slot = 0;
        if self.veil > 0.0 {
            // down: input -> mip0 (threshold), mip i-1 -> mip i
            for i in 0..LEVELS {
                let mut u = base;
                let (src_view, sw, sh) = if i == 0 { (&self.input, w, h) } else { (&self.mips[i - 1].view, self.mips[i - 1].w, self.mips[i - 1].h) };
                u.src = [1.0 / sw.max(1) as f32, 1.0 / sh.max(1) as f32, if i == 0 && hdr { exposed.max(1e-4) } else { 0.0 }, 0.0];
                u.veil[3] = if i == 0 { 0.0 } else { 1.0 };
                let t = &self.mips[i];
                self.pass(device, queue, enc, slot, u, &self.pipe_mip, src_view, &self.black, depth, &t.view, false, t.w, t.h, lut);
                slot += 1;
            }
            // up: mip i+1 added into mip i
            for i in (0..LEVELS - 1).rev() {
                let mut u = base;
                let s = &self.mips[i + 1];
                let t = &self.mips[i];
                u.src = [1.0 / t.w.max(1) as f32, 1.0 / t.h.max(1) as f32, 1.0 / s.w.max(1) as f32, 1.0 / s.h.max(1) as f32];
                u.veil[3] = 2.0;
                self.pass(device, queue, enc, slot, u, &self.pipe_up, &s.view, &self.black, depth, &t.view, true, t.w, t.h, lut);
                slot += 1;
            }
        }
        crate::bench::mark(enc, "bloom");
        // depth of field (TV cameras): the input's blurred mip chain, the
        // game's gaussianBlurredColorTexture
        let mut u = base;
        let mut dof_views = (&self.black, &self.black);
        let dof = self.dof.filter(|_| self.dof_on && !self.dof_mips.is_empty());
        // the input's blur chain: all of it for depth of field, to the
        // clarity mip otherwise
        let look_on = self.clarity > 0.0 || self.shafts > 0.0;
        let chain = if dof.is_some() { self.dof_mips.len().min(DOF_SLOTS) }
                    else if look_on { (CLARITY_MIP + 1).min(self.dof_mips.len()) } else { 0 };
        for i in 0..chain {
            let mut du = base;
            let (src_view, sw, sh) = if i == 0 { (&self.input, w, h) } else { (&self.dof_mips[i - 1].view, self.dof_mips[i - 1].w, self.dof_mips[i - 1].h) };
            du.src = [1.0 / sw.max(1) as f32, 1.0 / sh.max(1) as f32, 0.0, 0.0];
            du.veil[3] = 1.0;
            let t = &self.dof_mips[i];
            self.pass(device, queue, enc, LEVELS * 2 + 2 + i, du, &self.pipe_mip, src_view, &self.black, depth, &t.view, false, t.w, t.h, lut);
        }
        let look_views = if look_on && chain > CLARITY_MIP {
            (&self.dof_mips[CLARITY_MIP].view, &self.mips[LEVELS].view)
        } else {
            (&self.black, &self.black)
        };
        if let Some(d) = dof {
            let n = self.dof_mips.len().min(DOF_SLOTS);
            // GUESS: the blur settings (0.15 .. 1, some 150 / 700) pick an
            // integer mip. The exe's mapping is not decoded. As a share of
            // the whole chain, 1.0 picked the 1x1 mip: out-of-focus cars
            // became flat smears of colour ("censored"). A lens blurs a few
            // pixels: 1.0 = mip 3 (1/8 size), EVOVIEW_DOF_MAX_MIP to tune.
            let levels = n + 1;
            let top = crate::envc::var("EVOVIEW_DOF_MAX_MIP").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(3).min(levels - 1);
            let mip = |b: f32| ((b.clamp(0.0, 1.0) * top as f32).round() as usize).min(top);
            let view = |m: usize| if m == 0 { &self.input } else { &self.dof_mips[m - 1].view };
            dof_views = (view(mip(d.fg_blur)), view(mip(d.bg_blur)));
            let range = 20.0 - d.aperture * 0.9375;
            let range = if range.abs() < 1e-3 { 1e-3 } else { range };
            // the view's forward from its w row (render.rs view_forward)
            let fwd = crate::render::view_forward(vp);
            let c = d.center.unwrap_or([0.5, 0.5]);
            u.dof = [d.focus.unwrap_or(0.0), range, d.fg_dist, d.bg_dist];
            u.dof2 = [d.coc_samples.clamp(1, 32) as f32, d.coc_depth_radius, c[0], c[1]];
            // EVOVIEW_DOF=debug: red the foreground CoC, green the background
            let dbg = crate::envc::var("EVOVIEW_DOF").map_or(false, |v| v == "debug");
            u.fwd = [fwd.x, fwd.y, fwd.z, if dbg { 2.0 } else { 1.0 }];
            if crate::envc::var_os("EVOVIEW_DOF_LOG").is_some() {
                eprintln!("dof {d:?} mips fg {} bg {} of {levels}, range {range:.2}", mip(d.fg_blur), mip(d.bg_blur));
            }
        }
        // composite; hdr.w 1: the game's B-spline veil read
        // (EVOVIEW_VEIL_BSPLINE=0 the old bilinear one)
        if crate::envc::var("EVOVIEW_VEIL_BSPLINE").map_or(true, |v| v != "0") {
            u.hdr[3] = 1.0;
        }
        u.veil[3] = 3.0;
        if self.veil <= 0.0 {
            u.veil[1] = 0.0;
        }
        if look_on && chain > CLARITY_MIP {
            u.look = [self.clarity, crate::envc::f32_or("EVOVIEW_CLARITY_MID", 0.5), 0.0, 0.0];
            // the sun as a point at infinity: on screen when in front
            let sd = crate::sky::key_dir();
            if crate::envc::var_os("EVOVIEW_SHAFT_LOG").is_some() {
                eprintln!("sun dir {sd:?}");
            }
            let c = vp * glam::Vec4::new(sd.x, sd.y, sd.z, 0.0);
            if self.shafts > 0.0 && c.w > 1e-4 && sd.y > -0.05 {
                let suv = [c.x / c.w * 0.5 + 0.5, 0.5 - c.y / c.w * 0.5];
                // fade the sun out from 0.5 screens past the edge, and as it sets
                let off = (suv[0] - 0.5).abs().max((suv[1] - 0.5).abs());
                let k = (1.0 - (off - 1.0) / 0.5).clamp(0.0, 1.0) * (sd.y / 0.1).clamp(0.0, 1.0);
                if k > 0.0 {
                    u.shaft = [suv[0], suv[1], self.shafts * k, 1.0];
                    // the rays, gathered at 1/4 size from the 1/8-size blur
                    let mut su = base;
                    su.shaft = u.shaft;
                    let src = &self.dof_mips[SHAFT_MIP];
                    su.src = [1.0 / src.w as f32, 1.0 / src.h as f32, 0.0, 0.0];
                    su.veil[3] = 5.0;
                    let t = &self.mips[LEVELS];
                    self.pass(device, queue, enc, LEVELS * 2 + 2 + DOF_SLOTS, su, &self.pipe_mip, &src.view, &self.black, depth, &t.view, false, t.w, t.h, lut);
                }
            }
        }
        // (a gamma that moves mid grey about 0.7 stop at 50 and 150 %)
        u.look[2] = (1.0 - self.brightness.clamp(0.25, 2.0)).exp2();
        let bloom = if self.veil > 0.0 { &self.mips[0].view } else { &self.black };
        self.pass_dof(device, queue, enc, slot, u, &self.pipe_out, &self.input, bloom, depth, out, false, w, h, lut, dof_views,
                      mv.unwrap_or(&self.black), look_views);
        slot += 1;
        // auto exposure: a 64 x 36 log-luminance image, read back later
        if self.ae && !self.pending.load(Ordering::Acquire) {
            let mut u = base;
            u.veil[3] = 4.0;
            let inside = || self.obj.map_or(false, |(m, h)| m.inverse().transform_point3(self.eye).abs().cmplt(h + 0.3).all());
            u.src[3] = if self.skip_car && (!self.skip_in_car || inside()) { 1.0 } else { 0.0 };
            u.dof = self.driver_at.map_or([0.0; 4], |d| [d.x, d.y, d.z, 1.0]);
            self.pass(device, queue, enc, slot, u, &self.pipe_lum, &self.input, &self.black, depth, &self.lum_view, false, LUM_W, LUM_H, lut);
            enc.copy_texture_to_buffer(
                self.lum.as_image_copy(),
                wgpu::ImageCopyBuffer {
                    buffer: &self.readback,
                    layout: wgpu::ImageDataLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: Some(LUM_H) },
                },
                wgpu::Extent3d { width: LUM_W, height: LUM_H, depth_or_array_layers: 1 },
            );
            self.pending.store(true, Ordering::Release);
            self.game_mult_copied = game_exposure().unwrap_or(0.0);  // what this frame was exposed with
        }
        self.prev_vp = Some(vp);
        self.prev_eye = Some(self.eye);
        self.obj_prev = self.obj.map(|o| o.0);
    }

    /// EVOVIEW_HDR_DUMP: the scene's light as the post chain read it (after
    /// TAA, AO and fog, before depth of field and the tonemap) to `path`:
    /// width, height (u32), the exposure in it (f32), 0, then rgba f16 rows.
    pub fn dump(&self, device: &wgpu::Device, queue: &wgpu::Queue, path: &str) {
        if self.format != wgpu::TextureFormat::Rgba16Float {
            eprintln!("EVOVIEW_HDR_DUMP: no HDR scene (EVOVIEW_HDR=0)");
            return;
        }
        let (w, h) = self.size;
        let row = (w * 8 + 255) / 256 * 256;
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("hdr dump"),
            size: (row * h) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut enc = device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            wgpu::ImageCopyTexture { texture: &self.input_tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::ImageCopyBuffer { buffer: &buf, layout: wgpu::ImageDataLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) } },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        queue.submit([enc.finish()]);
        buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
        device.poll(wgpu::Maintain::Wait);
        let data = buf.slice(..).get_mapped_range();
        let mut out: Vec<u8> = [w.to_le_bytes(), h.to_le_bytes(), game_exposure().unwrap_or(1.0).to_le_bytes(), [0; 4]].concat();
        for y in 0..h as usize {
            out.extend_from_slice(&data[y * row as usize..][..w as usize * 8]);
        }
        match std::fs::write(path, out) {
            Ok(()) => println!("hdr dump: {path}"),
            Err(e) => eprintln!("hdr dump {path}: {e}"),
        }
    }

    /// After the frame's submit: ask for the luminance readback.
    pub fn after_submit(&self) {
        if self.ae && self.pending.load(Ordering::Acquire) && !self.mapped.load(Ordering::Acquire) {
            let mapped = self.mapped.clone();
            let pending = self.pending.clone();
            // map_async may be requested only once per pending copy
            if !REQUESTED.load(Ordering::Acquire) {
                self.readback.slice(..).map_async(wgpu::MapMode::Read, move |r| {
                    if r.is_ok() {
                        mapped.store(true, Ordering::Release);
                    } else {
                        // ⚠ a failed map: start over with a new copy. Left
                        // pending + requested, exposure froze for good.
                        REQUESTED.store(false, Ordering::Release);
                        pending.store(false, Ordering::Release);
                    }
                });
                REQUESTED.store(true, Ordering::Release);
            }
        }
    }
}

static REQUESTED: AtomicBool = AtomicBool::new(false);

fn f16_to_f32(h: u16) -> f32 {
    let s = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
    let e = ((h >> 10) & 0x1f) as i32;
    let m = (h & 0x3ff) as f32;
    match e {
        0 => s * m * (2f32).powi(-24),
        31 => if m == 0.0 { s * f32::INFINITY } else { f32::NAN },
        _ => s * (1.0 + m / 1024.0) * (2f32).powi(e - 15),
    }
}

#[cfg(test)]
mod game_ae_tests {
    use super::*;

    #[test]
    fn the_bonnet_counts_and_the_cabin_does_not() {
        let cam = |mode, drivable| crate::fxdata::CarCam { mode, drivable, ..Default::default() };
        // cockpit, chase, bumper, dash, bonnet and T-cam, then an onboard one
        let got = [cam(1, true), cam(2, true), cam(3, true), cam(4, true), cam(5, true), cam(0, false)].map(|c| exposure_skips_car(&c));
        assert_eq!(got, [true, false, false, true, false, true]);
    }

    /// A flat frame averages to its own luminance (to the bin width), and
    /// the percentile window drops the darkest 70 % and the top 3 %.
    #[test]
    fn game_ae_average_percentile_window() {
        let ae = &GAME_AE_NOON;
        let bin = ae.range / 254.0; // log2 width of one bin
        for l in [0.05f32, 0.2, 1.0] {
            let a = game_ae_average(ae, &vec![l; 1000]);
            assert!((a.log2() - l.log2()).abs() < bin * 2.0, "{l} -> {a}");
        }
        // 70 % black, 27 % at 0.3, 3 % blinding: the window sees only 0.3
        let mut v = vec![0.0f32; 700];
        v.extend(std::iter::repeat(0.3).take(270));
        v.extend(std::iter::repeat(500.0).take(30));
        let a = game_ae_average(ae, &v);
        assert!((a.log2() - 0.3f32.log2()).abs() < bin * 2.0, "{a}");
        // the driven car all over the picture: nothing to go by
        assert_eq!(game_ae_average(ae, &[]), 0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The game's own cbuffer in two frame captures, and a moonless night.
    #[test]
    fn game_ae_matches_captures() {
        for (angle, key) in [(41.04, 0.3275), (35.5, 0.320)] {
            let a = game_ae_at(angle, 0.0);
            assert!((a.key - key).abs() < 0.003, "{angle}: {}", a.key);
            assert!((a.min_avg - 0.036).abs() < 1e-4 && (a.max_avg - 0.27).abs() < 1e-4);
        }
        let n = game_ae_at(180.0, 0.7);
        assert!((n.key - 53.33).abs() < 0.1 && n.min_avg <= n.max_avg);
    }
}
