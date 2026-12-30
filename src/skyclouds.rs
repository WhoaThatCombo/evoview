//! The game's clouds on the graphics card (skyclouds.wgsl): the noises and
//! the weather map made once, then the sky's round cloud map a sixteenth a
//! frame, the clouds' shadow on the ground, and what they do to the light of
//! the sky.
//!
//! The passes, in the client exe of 20261211 (offsets of the shaders in the
//! file) and what each does:
//!
//!   051a3720, 051a69a0  shape noise 128^3 (perlin and worley), fine noise 32^3
//!   051a8370            weather map 1024^2: how much cloud, which kind
//!   051a9860            the clouds, seen from the camera, on a round
//!                       (paraboloid) map of the sky, 1024^2 at the game's
//!                       medium quality; 64 steps, 12 looks toward the sun
//!                       each, the cirrus layer behind them. In 16 parts
//!   051adbd0            that map smoothed
//!   051af410            the clouds' shadow, 16 x 16 km around the camera
//!   051982e0, 05199eb0  sunlight by height; the air (skyamb.rs, track.wgsl)
//!   042c87b0            the sky as drawn: air, stars, the sun's disc, and
//!                       the last two cloud maps faded into each other
//!                       (track.wgsl fs_sky)
//!
//! Its "pretty" clouds (051b1650, marched on the screen) are a setting that
//! is off unless the player asks for it, and are not ported.
//!
//! The constants of the cloud pass: a frame capture's, and for the weathers
//! with clouds the exe's own tables (0x146722000, blended by coverage in
//! 0x1421e61b0) and its frame update (0x1421f4090). Checked by drawing the
//! clouds of the game's own pictures: at Spa, Monza and Suzuka they stand
//! where the game has them.

use crate::skyamb::Air;
use crate::weather::Preset;
use glam::Vec3;
use std::sync::{Arc, Mutex};

/// Texels across the round map, and in how many parts it is drawn.
const MAP: u32 = 1024;
/// The map's sizes: 1024 down to 8.
const HALVES: u32 = 8;
const PARTS: u32 = 16;
/// The ground shadow's map: texels, metres.
const SHADOW: u32 = 512;
const SHADOW_SPAN: f32 = 16000.0;
/// How high the point is that a texel of it stands for.
pub const SHADOW_ALT: f32 = 10000.0;

#[repr(C)]
#[derive(Clone, Copy, PartialEq, Debug, bytemuck::Pod, bytemuck::Zeroable)]
struct Uniform {
    cam: [f32; 4],
    sun: [f32; 4],
    stratus: [f32; 4],
    stratocumulus: [f32; 4],
    cumulus: [f32; 4],
    noise: [f32; 4],
    look: [f32; 4],
    light: [f32; 4],
    cirrus: [f32; 4],
    shell: [f32; 4],
    wind: [f32; 4],
    sky: [f32; 4],
    shadow: [f32; 4],
    tile: [f32; 4],
    lux: [[f32; 4]; 16],
}

/// One row of the exe's table: the look of a sky with this much cloud.
#[derive(Clone, Copy)]
struct Look {
    cirrus: [f32; 4],
    noise: [f32; 3],
    stratus: [f32; 4],
    stratocumulus: [f32; 4],
    cumulus: [f32; 4],
    absorption: f32,
    under: f32,
    spread: f32,
    powder: f32,
}

const THIN: Look = Look {
    cirrus: [1.0, 1.5, 0.0, 0.0],
    noise: [30.0, 45.0, 3.0],
    stratus: [0.039, 0.063, 0.187, 0.283],
    stratocumulus: [0.102, 0.108, 0.27, 0.271],
    cumulus: [0.0; 4],
    absorption: 0.006,
    under: 0.018,
    spread: 0.1,
    powder: 0.35,
};
const SOME: Look = Look { cirrus: [1.0, 1.5, 1.0, 0.0], ..THIN };
const MANY: Look = Look {
    cirrus: [1.0, 1.5, 1.0, 0.0],
    noise: [48.0, 48.0, 0.2],
    stratus: [0.0, 0.1, 0.0, 0.316],
    stratocumulus: [0.02, 0.259, 0.519, 0.907],
    cumulus: [0.004, 0.035, 0.504, 1.082],
    absorption: 0.00363,
    under: 0.05,
    spread: 0.129,
    powder: 0.5,
};

fn look_at(cover: f32) -> Look {
    let (a, b, t) = if cover < 0.25 {
        (THIN, SOME, cover / 0.25)
    } else {
        (SOME, MANY, ((cover - 0.25) / 0.3).min(1.0))
    };
    let m = |x: f32, y: f32| x + (y - x) * t;
    let m4 = |x: [f32; 4], y: [f32; 4]| std::array::from_fn(|i| m(x[i], y[i]));
    Look {
        cirrus: m4(a.cirrus, b.cirrus),
        noise: std::array::from_fn(|i| m(a.noise[i], b.noise[i])),
        stratus: m4(a.stratus, b.stratus),
        stratocumulus: m4(a.stratocumulus, b.stratocumulus),
        cumulus: m4(a.cumulus, b.cumulus),
        absorption: m(a.absorption, b.absorption),
        under: m(a.under, b.under),
        spread: m(a.spread, b.spread),
        powder: m(a.powder, b.powder),
    }
}

/// common_assets/curves/volumetrics/directional_scattering_by_sun_angle:
/// how much of the sun the clouds send on, over the sun's curve angle.
const SUN_ON_CLOUDS: crate::sky::Curve = crate::sky::Curve(&[
    (0.0, 1.0), (80.0, 1.0), (90.0, 0.3), (93.0, 0.2), (96.0, 0.3), (98.5, 0.0), (105.0, 1.0), (255.0, 1.0),
    (261.5, 0.0), (264.0, 0.3), (267.0, 0.2), (270.0, 0.3), (280.0, 1.0), (360.0, 1.0),
]);

/// What the cloud pass is given. `sun` toward the light, `angle` its curve
/// angle, `lift` the track's own (clouds_raymarch_sphere_offset), `wind` how
/// far the clouds have drifted.
fn uniform(eye: Vec3, sun: Vec3, angle: f32, air: &Air, w: &Preset, lift: f32, wind: Vec3, has_cirrus: bool) -> Uniform {
    let cover = crate::envc::f32_or("EVOVIEW_CLOUDS", -1.0);
    let cover = if cover >= 0.0 { (1.2 * cover).min(2.2) } else { w.cover() };
    let (l, dull) = (look_at(cover), w.dull());
    let m = |x: f32, y: f32| x + (y - x) * dull;
    let on = SUN_ON_CLOUDS.at(angle);
    let sky = crate::skyamb::deck_ambient(sun, air);
    // (the pass turns the map's densities down to a tenth)
    let cirrus = l.cirrus.map(|c| c * 0.1 * crate::envc::f32_or("EVOVIEW_CIRRUS", 1.0));
    // (the exe's tenth, 0x1421f3c10: with the sun under 6 degrees the map lies
    // short of where the ground looks, and nothing is shaded)
    let low = sun.y.max(0.1);
    let c = eye + sun * ((SHADOW_ALT - eye.y) / low);
    // (whole texels, or the shadow's edges would crawl)
    let snap = |v: f32| (v / (SHADOW_SPAN / SHADOW as f32)).round() * (SHADOW_SPAN / SHADOW as f32);
    Uniform {
        cam: [eye.x * 15.0, eye.y.min(9000.0), eye.z * 15.0, 10000.0 + lift],
        sun: [sun.x, sun.y, sun.z, cover],
        stratus: l.stratus,
        stratocumulus: l.stratocumulus,
        cumulus: l.cumulus,
        noise: [l.noise[0], l.noise[1], l.noise[2], m(l.absorption, 0.0003)],
        // (the silver lining goes with the sun: 0.15 in a clear frame, 0 in an
        // OVERCAST one, where the dullness alone would leave 0.0375; what lies
        // between the two is not known)
        look: [l.under, m(0.15, 0.0) * w.sun(), m(l.spread, 0.0), l.powder],
        light: [m(1.0, 0.5), m(on, 0.06).min(on), 0.002, 3e-5],
        cirrus,
        shell: [17000.0 + lift, 750.0, 0.0, 0.0],
        wind: [wind.x, wind.y, wind.z, if has_cirrus { 1.0 } else { 0.0 }],
        sky: [sky.x, sky.y, sky.z, 0.0],
        shadow: [snap(c.x), snap(c.z), SHADOW_SPAN, 1.0 / low],
        tile: [0.0, 0.0, 1.0, MAP as f32],
        lux: std::array::from_fn(|i| {
            let v = crate::skyamb::light_at(sun, (i as f32 * 2000.0).max(290.0), air);
            [v.x, v.y, v.z, 0.0]
        }),
    }
}

/// Where the round map stands.
struct State {
    /// what the part-drawn map is drawn with, and what the finished one was
    now: Option<Uniform>,
    done: Option<Uniform>,
    part: u32,
    /// parts of the way from the last map to this one
    faded: u32,
    shadow: Option<Uniform>,
    /// what the shadow's map was drawn from
    cast: Option<[[f32; 4]; 4]>,
    /// the light's way back: 0 none, 1 copied (map it next frame), 2 asked
    back: u32,
    /// maps finished since the last sudden change (the light follows softly)
    maps: u32,
    sh: Option<[Vec3; 9]>,
    /// the clear sky was drawn again since the light was measured
    stale: bool,
    shade: f32,
}

struct Pass {
    pipe: wgpu::ComputePipeline,
    group: wgpu::BindGroup,
}

pub struct SkyClouds {
    /// the map in use: rgb light, a how much sky is hidden (`HALVES` smaller
    /// ones under it, for blurred reflections)
    pub shown: wgpu::TextureView,
    /// the clouds' shadow (x: 1 none), and where it lies: `shadow_row`
    pub shadow: wgpu::TextureView,
    cur: wgpu::Texture,
    cur_view: wgpu::TextureView,
    prev: wgpu::Texture,
    samp: wgpu::Sampler,
    march: Pass,
    smooth: Pass,
    fade: Pass,
    half: (wgpu::ComputePipeline, Vec<wgpu::BindGroup>),
    cast: Pass,
    light: wgpu::ComputePipeline,
    march_buf: wgpu::Buffer,
    fade_buf: wgpu::Buffer,
    cast_buf: wgpu::Buffer,
    sh_buf: wgpu::Buffer,
    sh_read: Arc<wgpu::Buffer>,
    /// (the read-back's answer, from the driver's callback)
    ready: Arc<std::sync::atomic::AtomicBool>,
    lift: f32,
    has_cirrus: bool,
    state: Mutex<State>,
}

/// The bind group that lets the light pass see a track's clear sky.
pub struct ClearSky(wgpu::BindGroup);

fn tex(device: &wgpu::Device, label: &str, size: [u32; 3], dim: wgpu::TextureDimension, more: wgpu::TextureUsages) -> wgpu::Texture {
    tex_mips(device, label, size, 1, dim, more)
}

fn tex_mips(device: &wgpu::Device, label: &str, size: [u32; 3], mips: u32, dim: wgpu::TextureDimension, more: wgpu::TextureUsages) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some(label),
        size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: size[2] },
        mip_level_count: mips,
        sample_count: 1,
        dimension: dim,
        format: wgpu::TextureFormat::Rgba16Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | more,
        view_formats: &[],
    })
}

fn view(t: &wgpu::Texture) -> wgpu::TextureView {
    t.create_view(&Default::default())
}

fn group(device: &wgpu::Device, pipe: &wgpu::ComputePipeline, entries: &[(u32, wgpu::BindingResource)]) -> wgpu::BindGroup {
    let entries: Vec<_> = entries.iter().map(|(b, r)| wgpu::BindGroupEntry { binding: *b, resource: r.clone() }).collect();
    device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("sky clouds"), layout: &pipe.get_bind_group_layout(0), entries: &entries })
}

impl SkyClouds {
    /// `cirrus`: the game's map of thin high cloud, where there is one.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, cirrus: Option<&wgpu::TextureView>, lift: f32) -> SkyClouds {
        use wgpu::BindingResource::{Sampler, TextureView};
        use wgpu::TextureDimension::{D2, D3};
        let t0 = std::time::Instant::now();
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("sky clouds"),
            source: wgpu::ShaderSource::Wgsl(include_str!("skyclouds.wgsl").into()),
        });
        let pipe = |entry: &str| device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some(entry),
            layout: None,
            module: &module,
            entry_point: entry,
            compilation_options: Default::default(),
            cache: None,
        });
        let entries = ["cs_shape", "cs_fine", "cs_map", "cs_clouds", "cs_smooth", "cs_fade", "cs_shadow", "cs_light", "cs_half"];
        let mut pipes: Vec<wgpu::ComputePipeline> = std::thread::scope(|s| {
            let h: Vec<_> = entries.iter().map(|e| s.spawn(|| pipe(e))).collect();
            h.into_iter().map(|h| h.join().expect("cloud pipeline")).collect()
        });
        let store = wgpu::TextureUsages::STORAGE_BINDING;
        let (shape, fine, map) = (tex(device, "cloud shape", [64; 3], D3, store), tex(device, "cloud detail", [16; 3], D3, store),
                                  tex(device, "cloud map", [1024, 1024, 1], D2, store));
        let views = [&shape, &fine, &map].map(view);
        let mut enc = device.create_command_encoder(&Default::default());
        for (k, n) in [[16u32; 3], [4; 3], [128, 128, 1]].into_iter().enumerate() {
            let pipe = pipes.remove(0);
            Pass { group: group(device, &pipe, &[(k as u32, TextureView(&views[k]))]), pipe }.run(&mut enc, n, "cloud noise");
        }
        queue.submit([enc.finish()]);
        let samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("sky clouds"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let sky = |label: &str, more| tex(device, label, [MAP, MAP, 1], D2, more);
        let (work, cur) = (sky("clouds being drawn", store), sky("clouds now", store | wgpu::TextureUsages::COPY_SRC));
        let (prev, shown) = (sky("clouds before", wgpu::TextureUsages::COPY_DST), tex_mips(device, "clouds shown", [MAP, MAP, 1], HALVES, D2, store));
        let sizes: Vec<_> = (0..HALVES).map(|m| shown.create_view(&wgpu::TextureViewDescriptor { base_mip_level: m, mip_level_count: Some(1), ..Default::default() })).collect();
        let shadow = view(&tex(device, "cloud shadow", [SHADOW, SHADOW, 1], D2, store));
        let [work, cur_view, prev_view, shown] = [&work, &cur, &prev, &shown].map(view);
        let buf = |label: &str| device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: std::mem::size_of::<Uniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let (march_buf, fade_buf, cast_buf) = (buf("clouds"), buf("clouds fade"), buf("clouds shadow"));
        let sh = |usage| device.create_buffer(&wgpu::BufferDescriptor { label: Some("clouds light"), size: 144, usage, mapped_at_creation: false });
        let sh_buf = sh(wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC);
        let sh_read = Arc::new(sh(wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST));
        let none = crate::material::solid(device, queue, [0, 0, 0, 255]);
        let mut p = pipes.into_iter();
        let mut pass = |e: &[(u32, wgpu::BindingResource)]| {
            let pipe = p.next().expect("cloud pipeline");
            Pass { group: group(device, &pipe, e), pipe }
        };
        let march = pass(&[(3, march_buf.as_entire_binding()), (4, TextureView(&views[0])), (5, TextureView(&views[1])),
                           (6, TextureView(&views[2])), (7, TextureView(cirrus.unwrap_or(&none))), (8, Sampler(&samp)), (9, TextureView(&work))]);
        let smooth = pass(&[(10, TextureView(&work)), (9, TextureView(&cur_view))]);
        let fade = pass(&[(3, fade_buf.as_entire_binding()), (10, TextureView(&prev_view)), (11, TextureView(&cur_view)), (9, TextureView(&sizes[0]))]);
        let cast = pass(&[(3, cast_buf.as_entire_binding()), (4, TextureView(&views[0])), (6, TextureView(&views[2])), (8, Sampler(&samp)),
                          (9, TextureView(&shadow))]);
        let light = p.next().expect("cloud pipeline");
        let half = p.next().expect("cloud pipeline");
        let half_groups = sizes.windows(2).map(|w| group(device, &half, &[(10, TextureView(&w[0])), (9, TextureView(&w[1]))])).collect();
        println!("clouds: the game's, made in {:.0} ms", t0.elapsed().as_secs_f32() * 1e3);
        SkyClouds {
            shown, shadow, cur, cur_view, prev, samp, march, smooth, fade, half: (half, half_groups), cast, light,
            march_buf, fade_buf, cast_buf, sh_buf, sh_read,
            ready: Default::default(),
            lift,
            has_cirrus: cirrus.is_some(),
            state: Mutex::new(State { now: None, done: None, part: 0, faded: PARTS, shadow: None, cast: None, back: 0, maps: 0, sh: None, stale: false, shade: 1.0 }),
        }
    }

    /// `clear`: the track's panorama of the clear sky.
    pub fn clear_sky(&self, device: &wgpu::Device, clear: &wgpu::TextureView) -> ClearSky {
        use wgpu::BindingResource::{Sampler, TextureView};
        ClearSky(group(device, &self.light, &[(8, Sampler(&self.samp)), (10, TextureView(&self.cur_view)), (11, TextureView(&self.shadow)), (12, TextureView(clear)),
                                              (13, self.sh_buf.as_entire_binding())]))
    }

    /// The shadow map's place for the shaders: 2 (`cloud_shadow` tells the
    /// maps apart by it), x z of its centre, 1 / metres across.
    pub fn shadow_row(&self) -> [f32; 4] {
        match self.state.lock().unwrap().shadow {
            Some(u) => [2.0, u.shadow[0], u.shadow[1], 1.0 / u.shadow[2]],
            None => [2.0, 0.0, 0.0, 0.0],
        }
    }

    /// How much of the sun the clouds let through round the camera, 0..1.
    pub fn shade(&self) -> f32 {
        self.state.lock().unwrap().shade
    }

    /// Set up this frame's shadow (before anything takes its `shadow_row`).
    pub fn set(&self, eye: Vec3) {
        let mut s = self.state.lock().unwrap();
        s.shadow = Some(self.wanted(eye));
    }

    fn wanted(&self, eye: Vec3) -> Uniform {
        let (sun, light) = crate::sky::light_above();
        let w = crate::weather::now();
        let angle = if crate::sky::active() { crate::sky::now().angle } else { 41.0 };
        // ⚠ The game's wind moves its trees; its clouds stay where they are
        // in every picture and both captures (their drift is 0).
        uniform(eye, sun, angle, &Air::of(w.dull(), light), &w, self.lift, Vec3::ZERO, self.has_cirrus)
    }

    /// This frame's share of the work. The clear sky must be drawn; `again`: it
    /// was this frame.
    pub fn frame(&self, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, eye: Vec3, clear: &ClearSky, again: bool) {
        let mut s = self.state.lock().unwrap();
        s.stale |= again;
        self.read_light(&mut s);
        let want = s.shadow.unwrap_or_else(|| self.wanted(eye));
        let differs = |a: &Uniform, b: &Uniform| {
            let far = |x: &[f32], y: &[f32], e: f32| x.iter().zip(y).any(|(a, b)| (a - b).abs() > e);
            far(&a.cam, &b.cam, 450.0) || far(&a.sun, &b.sun, 0.02) || far(&a.light, &b.light, 0.05)
        };
        // a cut to another camera, another hour or weather: all of it at once
        let fresh = s.done.is_none() || s.now.as_ref().is_some_and(|n| differs(n, &want));
        let whole = MAP / 8;
        if fresh {
            queue.write_buffer(&self.march_buf, 0, bytemuck::bytes_of(&want));
            self.march.run(enc, [whole, whole, 1], "clouds");
            self.smooth.run(enc, [whole, whole, 1], "clouds");
            self.keep(enc);
            self.shade_map(&mut s, queue, enc, &want);
            (s.now, s.done, s.part, s.faded, s.maps) = (Some(want), Some(want), 0, 0, 0);
            self.measure(&mut s, enc, clear);
        } else {
            if s.part == 0 {
                // (nothing has moved: the map stands)
                if s.done.as_ref() == Some(&want) && s.faded >= PARTS {
                    // (but the air is lit by the whole sky, so its light goes round
                    // a few times until it settles)
                    if s.stale {
                        self.measure(&mut s, enc, clear);
                    }
                    self.shade_map(&mut s, queue, enc, &want);
                    return;
                }
                if s.done.as_ref() != Some(&want) {
                    s.now = Some(want);
                }
            }
            if s.done != s.now {
                let mut u = s.now.unwrap_or(want);
                let n = MAP / 4;
                u.tile = [(s.part % 4 * n) as f32, (s.part / 4 * n) as f32, 1.0, MAP as f32];
                queue.write_buffer(&self.march_buf, 0, bytemuck::bytes_of(&u));
                self.march.run(enc, [n / 8, n / 8, 1], "clouds");
                s.part += 1;
            }
        }
        // the last map's way out, over as many frames as the next one takes
        s.faded = (s.faded + 1).min(PARTS);
        let mut u = want;
        u.tile[2] = if fresh { 1.0 } else { s.faded as f32 / PARTS as f32 };
        queue.write_buffer(&self.fade_buf, 0, bytemuck::bytes_of(&u));
        self.fade.run(enc, [whole, whole, 1], "clouds fade");
        if fresh || s.part == PARTS {
            self.halve(enc);
        }
        if s.part == PARTS {
            // (what is shown is now wholly the newest: it becomes the last)
            self.keep(enc);
            self.smooth.run(enc, [whole, whole, 1], "clouds");
            (s.done, s.part, s.faded) = (s.now, 0, 0);
            s.maps += 1;
            self.measure(&mut s, enc, clear);
        }
        self.shade_map(&mut s, queue, enc, &want);
    }

    /// The ground's shadow, when its map has moved a texel or the light.
    fn shade_map(&self, s: &mut State, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, u: &Uniform) {
        let from = [u.shadow, u.sun, u.wind, u.cumulus];
        if s.cast.replace(from) == Some(from) {
            return;
        }
        queue.write_buffer(&self.cast_buf, 0, bytemuck::bytes_of(u));
        self.cast.run(enc, [SHADOW / 8, SHADOW / 8, 1], "clouds shadow");
    }

    /// The smaller sizes of the map in use.
    fn halve(&self, enc: &mut wgpu::CommandEncoder) {
        let mut p = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("clouds halved"), timestamp_writes: None });
        p.set_pipeline(&self.half.0);
        for (k, g) in self.half.1.iter().enumerate() {
            p.set_bind_group(0, g, &[]);
            let n = (MAP >> (k + 1)).div_ceil(8);
            p.dispatch_workgroups(n, n, 1);
        }
    }

    fn keep(&self, enc: &mut wgpu::CommandEncoder) {
        enc.copy_texture_to_texture(self.cur.as_image_copy(), self.prev.as_image_copy(),
                                    wgpu::Extent3d { width: MAP, height: MAP, depth_or_array_layers: 1 });
    }

    /// The sky's light, clouds and all, on its way to the processor.
    fn measure(&self, s: &mut State, enc: &mut wgpu::CommandEncoder, clear: &ClearSky) {
        if s.back != 0 {
            return;
        }
        {
            let mut p = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("clouds light"), timestamp_writes: None });
            p.set_pipeline(&self.light);
            p.set_bind_group(0, &clear.0, &[]);
            p.dispatch_workgroups(1, 1, 1);
        }
        enc.copy_buffer_to_buffer(&self.sh_buf, 0, &self.sh_read, 0, 144);
        (s.back, s.stale) = (1, false);
    }

    fn read_light(&self, s: &mut State) {
        use std::sync::atomic::Ordering::{Acquire, Release};
        if s.back == 1 {
            let ready = self.ready.clone();
            ready.store(false, Release);
            self.sh_read.slice(..).map_async(wgpu::MapMode::Read, move |r| if r.is_ok() { ready.store(true, Release) });
            s.back = 2;
        } else if s.back == 2 && self.ready.swap(false, Acquire) {
            let v: Vec<[f32; 4]> = bytemuck::cast_slice(&self.sh_read.slice(..).get_mapped_range()).to_vec();
            self.sh_read.unmap();
            s.back = 0;
            // the volumes' signs: 1, -y, z, -x (skyamb.rs); the second order's as they are
            let c: [Vec3; 9] = std::array::from_fn(|k| Vec3::new(v[k][0], v[k][1], v[k][2]) * if k == 1 || k == 3 { -1.0 } else { 1.0 });
            // (what of it is not the bare air's by skyamb.rs: the clouds, and the air
            // that they light. ⚠ The clouds alone left the light under Spa's rain a
            // seventh short)
            let sky = c[0].max_element();
            let c = crate::skyamb::over_clear(c);
            if c.iter().all(|c| c.is_finite()) {
                let c = match s.sh {
                    Some(l) if s.maps > 1 => std::array::from_fn(|k| l[k].lerp(c[k], 0.5)),
                    _ => c,
                };
                s.shade = v[0][3].clamp(0.0, 1.0);
                // (what no eye sees draws no new sky)
                let near = |l: [Vec3; 9]| (0..9).all(|k| (l[k] - c[k]).abs().max_element() < 0.002 * sky);
                if s.sh.map_or(true, |l| !near(l)) {
                    s.sh = Some(c);
                    crate::skyamb::set_clouds(Some(c));
                }
            }
        }
    }
}

impl Pass {
    fn run(&self, enc: &mut wgpu::CommandEncoder, n: [u32; 3], label: &str) {
        let mut p = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some(label), timestamp_writes: None });
        p.set_pipeline(&self.pipe);
        p.set_bind_group(0, &self.group, &[]);
        p.dispatch_workgroups(n[0], n[1], n[2]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::weather::Weather;

    /// A captured clear frame's cloud settings (CLEAR, 13:00).
    #[test]
    fn a_clear_day_is_the_capture() {
        let eye = Vec3::new(-64.66732, 1.7716925, 183.04123);
        let sun = Vec3::new(-0.3204539, 0.8138532, 0.4847188);
        let u = uniform(eye, sun, 35.5, &Air::CLEAR, &Weather::Clear.preset(), 0.0, Vec3::ZERO, true);
        let near = |a: &[f32], b: &[f32]| assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-3 * b.abs().max(0.1)), "{a:?} for {b:?}");
        near(&u.cam, &[-970.0099, 1.7716925, 2745.6184, 10000.0]);
        near(&u.noise, &[30.0, 45.0, 3.0, 0.006]);
        near(&u.cirrus, &[0.1, 0.15, 0.0, 0.0]);
        near(&u.light, &[1.0, 1.0, 0.002, 3e-5]);
        near(&u.look, &[0.018, 0.15, 0.1, 0.35]);
        near(&u.shadow, &[-4000.0, 6125.0, 16000.0, 1.2287228]);
        assert_eq!(u.sun[3], 0.0);
    }

    #[test]
    fn dull_weather_dims_the_clouds() {
        let of = |w: Weather| {
            let p = w.preset();
            let sun = Vec3::new(0.3, 0.8, 0.5).normalize();
            uniform(Vec3::ZERO, sun, 37.0, &Air::of(p.dull(), Air::CLEAR.sun), &p, 0.0, Vec3::ZERO, true)
        };
        let (b, o, r) = (of(Weather::BrokenClouds), of(Weather::Overcast), of(Weather::Rain));
        assert!((b.sun[3] - 0.6).abs() < 1e-5 && b.light[1] == 1.0 && b.light[0] == 1.0);
        assert!(o.light[1] < 0.35 && (r.light[1] - 0.06).abs() < 1e-6 && r.look[1] == 0.0);
        assert!((r.noise[3] - 0.0003).abs() < 1e-8);
    }
}
