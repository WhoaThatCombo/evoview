//! The air near the ground as the game has it (its volumetric fog, compute
//! 0519ed00 and 0519db00 of the client exe of 20261211, godrays and the fog
//! volumes aside): a haze that begins a few hundred metres off and thins out
//! with height, a fog on the ground that comes with the weather, and a trace
//! of air in between. All of it is lit by the open sky alone.
//!
//! The game marches it through a box of 128 x 72 x 96 cells; what it has here
//! (no volumes, no lamps) has a closed form, skyfog.wgsl.
//!
//! One hundredth of a density is what a metre of it takes. The haze's 0.1,
//! 400 m and 300 m are the game's own where a track says nothing (a frame
//! capture's cbuffer); SceneGraphicsSettings says what a track has instead.

use glam::Vec3;

/// A track's own air (SceneGraphicsSettings).
#[derive(Clone, Copy, Debug)]
pub struct Place {
    /// haze: density, where it begins, its height above which it thins
    /// (or above the camera, offset by it)
    pub haze: f32,
    pub start: f32,
    pub haze_y: f32,
    pub haze_follows: bool,
    /// the ground fog's height, likewise
    pub fog_y: f32,
    pub fog_follows: bool,
    /// how far the track is drawn: the open air between begins at 1/86 of it
    /// (its first of 32 slices, each 1.149 times as far as the last)
    pub far: f32,
    /// how much of the haze stands before a clear sky, in metres (a dull
    /// sky has all of it: `sky_haze`)
    pub sky: f32,
    /// the trace near the camera, by the sun's angle; None = the game's 0.005
    pub near: Option<Near>,
}

impl Default for Place {
    fn default() -> Self {
        Place { haze: 0.1, start: 400.0, haze_y: 0.0, haze_follows: false, fog_y: 0.0, fog_follows: false, far: 15000.0, sky: 15000.0, near: None }
    }
}

/// common_assets/curves/omni_haze_density_by_sun_elevation, _1 and _eifel.
const NEAR: [crate::sky::Curve; 3] = [
    crate::sky::Curve(&[(0.0, 0.002), (85.0, 0.002), (95.0, 0.01), (180.0, 0.01)]),
    crate::sky::Curve(&[(0.0, 0.002), (85.0, 0.002), (95.0, 0.025), (180.0, 0.025)]),
    crate::sky::Curve(&[(0.0, 0.002), (85.0, 0.002), (90.0, 0.1), (100.0, 0.1), (180.0, 0.005)]),
];

/// The trace of air near the camera: a number, or one of the game's curves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Near {
    Fixed(f32),
    Curve(usize),
}

impl Near {
    fn at(self, zenith: f32) -> f32 {
        match self {
            Near::Fixed(v) => v,
            Near::Curve(i) => NEAR[i].at(zenith),
        }
    }
}

/// The curve a scene names.
pub fn near_curve(path: &str) -> Near {
    let p = path.to_lowercase();
    Near::Curve(if p.contains("eifel") { 2 } else if p.contains("elevation_1.") { 1 } else { 0 })
}

pub const ROWS: usize = 13;

/// How deep the two layers are, in metres.
const HAZE_DEEP: f32 = 300.0;
const FOG_DEEP: f32 = 50.0; // (skyfog.wgsl has it too)

/// common_assets/curves/volumetrics/ambient_scale_by_sun_angle, which the
/// game cuts off at 40: how strongly the sky lights the fog.
fn sky_scale(zenith: f32) -> f32 {
    crate::sky::Curve(&[(0.0, 100.0), (50.0, 35.0), (97.0, 10.0), (160.0, 10.0)]).at(zenith).min(40.0)
}

/// How many metres of haze lie over the sky under weather this `dull`. An AC1
/// track's is spared on a clear day alone: in the rain its hills stood out
/// paler than the sky behind them.
pub fn sky_haze(place: &Place, dull: f32) -> f32 {
    place.sky + (Place::default().sky - place.sky).max(0.0) * dull
}

static LAST: std::sync::Mutex<Option<([[f32; 4]; ROWS], f32)>> = std::sync::Mutex::new(None);

/// This frame's air for `AirPass`, which lays it over the scene, cars and all:
/// its rows and `sky_haze`. None when each shader has to see to it itself.
pub fn resolve() -> Option<([[f32; 4]; ROWS], f32)> {
    *LAST.lock().unwrap()
}

pub fn set_resolve(r: Option<([[f32; 4]; ROWS], f32)>) {
    *LAST.lock().unwrap() = r;
}

static IN_RESOLVE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Whether this frame has that pass (render.rs says).
pub fn in_resolve() -> bool {
    IN_RESOLVE.load(std::sync::atomic::Ordering::Relaxed)
}

pub fn set_in_resolve(on: bool) {
    IN_RESOLVE.store(on, std::sync::atomic::Ordering::Relaxed);
}

/// The shader's rows: haze (per metre, start, top, depth), fog (per metre,
/// top, where the open air begins, the trace per metre), then the sky's harmonics as they light
/// it, the sun's light the open air scatters + its haze, that air's own
/// scattering + `gain`: what the picture is exposed by, in all light here;
/// last the harmonics' second order as light on a surface.
/// `sh` as skyamb::rows has them, `quad` as skyamb::quad, `sun` toward the light, `shade` 0..1 how
/// much of the sun the clouds let through here, `fog` the weather's.
pub fn rows(place: &Place, eye: Vec3, sh: &[[f32; 4]; 4], quad: &[Vec3; 5], sun: Vec3, air: &crate::skyamb::Air, shade: f32, fog: f32, gain: f32) -> [[f32; 4]; ROWS] {
    let k = crate::envc::f32_or("EVOVIEW_FOG_K", 1.0) * 0.01;
    let zenith = sun.y.clamp(-1.0, 1.0).acos().to_degrees();
    let y = |h: f32, follows: bool| if follows { eye.y + h } else { h };
    let l = gain / crate::skyamb::SKY_INTENSITY;
    let c = |i: usize, w: f32| [sh[i][0] * l, sh[i][1] * l, sh[i][2] * l, w];
    let q = |i: usize| (quad[i] * (gain * [1.092548, 1.092548, 0.315392, 1.092548, 0.546274][i])).extend(0.0).to_array();
    let near = place.near.map_or(0.005, |c| c.at(zenith));
    // (the open air as thin as it is where the eye is)
    let (thin, clear) = crate::skyamb::thin();
    let s = crate::skyamb::light_here(sun, air) * (air.sun_share * gain / (4.0 * std::f32::consts::PI));
    [
        [place.haze * k, place.start, y(place.haze_y, place.haze_follows) + HAZE_DEEP, HAZE_DEEP],
        [fog * k, y(place.fog_y, place.fog_follows) + FOG_DEEP, place.far / 86.2, near * k],
        c(0, sky_scale(zenith) * (shade + 0.5).min(1.0)),
        c(1, sun.x),
        c(2, sun.y),
        c(3, sun.z),
        [s.x, s.y, s.z, air.haze * clear],
        [air.ray.x * thin, air.ray.y * thin, air.ray.z * thin, gain],
        q(0),
        q(1),
        q(2),
        q(3),
        q(4),
    ]
}

/// skyfog.wgsl with a shader's array for the rows, which begin at `first`.
pub fn wgsl(rows: &str, first: usize) -> String {
    let mut s = include_str!("skyfog.wgsl").to_string();
    for i in (0..ROWS).rev() {
        s = s.replace(&format!("SKF{i}"), &format!("{rows}[{}]", first + i));
    }
    s
}

const AIR: &str = r#"
struct U {
    inv_vp: mat4x4<f32>,
    // w metres of haze over the sky
    eye: vec4<f32>,
    // 1 / the scene's size
    px: vec4<f32>,
    air: array<vec4<f32>, 13>,
};
@group(0) @binding(0) var<uniform> u: U;
@group(0) @binding(1) var t_depth: DEPTH_TEXTURE;

@vertex
fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return vec4<f32>(f32((i << 1u) & 2u) * 2.0 - 1.0, 1.0 - f32(i & 2u) * 2.0, 0.0, 1.0);
}

fn air_at(uv: vec2<f32>, z: f32) -> vec4<f32> {
    let w = u.inv_vp * vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, min(z, 0.9999999), 1.0);
    let v = w.xyz / w.w - u.eye.xyz;
    let l = max(length(v), 1e-4);
    let sky = z >= 0.9999999;
    return game_fog(u.eye.xyz, v / l, select(l, SKY_FAR, sky), select(l, u.eye.w, sky), sky);
}

fn over(pos: vec4<f32>) -> vec4<f32> {
    let q = vec2<i32>(pos.xy);
    let uv = pos.xy * u.px.xy;
    var f = air_at(uv, textureLoad(t_depth, q, 0));
    // (the colour is the samples' mean: an outline takes the thickest air of
    // them, or what stands in the fog keeps a dark edge)
    for (var i = 1; i < SAMPLES; i = i + 1) {
        let g = air_at(uv, textureLoad(t_depth, q, i));
        f = select(f, g, g.a < f.a);
    }
    return f;
}

// The scene's alpha is how much of the pixel comes through the panes and nets
// in front of what the depth says (1: there are none). They have the air
// before them in their own colour; without this the sky's 15 km of it lay
// over every window with the sky behind, and it was white. Two draws, as one
// cannot weigh both parts by it: first alpha x (how much the air takes), then
// that much of the picture for the air's light.
@fragment
fn fs_share(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    // (never 0: the sign says something, mirror.wgsl)
    return vec4<f32>(0.0, 0.0, 0.0, max(1.0 - over(pos).a, 1e-6));
}

@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let f = over(pos);
    return vec4<f32>(f.rgb / max(1.0 - f.a, 1e-5), 1.0);
}
"#;

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct AirU {
    inv_vp: [[f32; 4]; 4],
    eye: [f32; 4],
    px: [f32; 4],
    air: [[f32; 4]; ROWS],
}

/// Lays the air over the finished scene, each pixel by its own depth and before
/// anything mixes pixels (TAA, an upscaler). It used to go on after them, at half
/// the size: the outline of a hill in the fog against a clear sky, half hill
/// and half sky, took half of each one's air and stood there as a dark line.
pub struct AirPass {
    pipes: [wgpu::RenderPipeline; 2],
    bgl: wgpu::BindGroupLayout,
    buf: wgpu::Buffer,
}

fn air_wgsl(samples: u32) -> String {
    (AIR.to_string() + &wgsl("u.air", 0))
        .replace("DEPTH_TEXTURE", if samples > 1 { "texture_depth_multisampled_2d" } else { "texture_depth_2d" })
        .replace("SAMPLES", &samples.to_string())
}

impl AirPass {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat, samples: u32) -> AirPass {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("air"),
            source: wgpu::ShaderSource::Wgsl(air_wgsl(samples).into()),
        });
        let entry = |binding: u32, ty: wgpu::BindingType| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::FRAGMENT, ty, count: None };
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("air"),
            entries: &[
                entry(0, wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None }),
                entry(1, wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Depth, view_dimension: wgpu::TextureViewDimension::D2, multisampled: samples > 1 }),
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("air"), bind_group_layouts: &[&bgl], push_constant_ranges: &[] });
        use wgpu::BlendFactor::{DstAlpha, One, OneMinusDstAlpha, SrcAlpha, Zero};
        let by = |src_factor, dst_factor| wgpu::BlendComponent { src_factor, dst_factor, operation: wgpu::BlendOperation::Add };
        let pipe = |entry_point: &str, color, alpha, write_mask| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("air"),
            layout: Some(&layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: "vs", compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point,
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format, blend: Some(wgpu::BlendState { color, alpha }), write_mask })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let pipes = [pipe("fs_share", by(Zero, One), by(Zero, SrcAlpha), wgpu::ColorWrites::ALPHA),
                     pipe("fs", by(DstAlpha, OneMinusDstAlpha), by(Zero, One), wgpu::ColorWrites::ALL)];
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("air"),
            size: std::mem::size_of::<AirU>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        AirPass { pipes, bgl, buf }
    }

    /// Over `scene` (`size` pixels, drawn with `vp` from `eye`), if this frame's
    /// air is this pass's to lay.
    #[allow(clippy::too_many_arguments)]
    pub fn draw(&self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, scene: &wgpu::TextureView,
                depth: &wgpu::TextureView, size: (u32, u32), vp: glam::Mat4, eye: Vec3) {
        let Some((air, haze)) = resolve() else { return };
        let u = AirU {
            inv_vp: vp.inverse().to_cols_array_2d(),
            eye: [eye.x, eye.y, eye.z, haze],
            px: [1.0 / size.0.max(1) as f32, 1.0 / size.1.max(1) as f32, 0.0, 0.0],
            air,
        };
        queue.write_buffer(&self.buf, 0, bytemuck::bytes_of(&u));
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("air"),
            layout: &self.bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(depth) },
            ],
        });
        let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("air"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: scene,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
            })],
            ..Default::default()
        });
        p.set_bind_group(0, &bg, &[]);
        for pipe in &self.pipes {
            p.set_pipeline(pipe);
            p.draw(0..3, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pass's shader, with one depth a pixel and with four.
    #[test]
    fn the_air_shader_is_valid() {
        use wgpu::naga;
        for n in [1, 4] {
            let src = air_wgsl(n);
            let m = naga::front::wgsl::parse_str(&src).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
            naga::valid::Validator::new(naga::valid::ValidationFlags::all(), naga::valid::Capabilities::all())
                .validate(&m).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        }
    }

    /// In the rain nothing far off is paler than the sky beside it: the same
    /// haze lies over both.
    #[test]
    fn a_dull_sky_has_all_the_haze() {
        let ac1 = Place { sky: 500.0, ..Default::default() };
        assert_eq!((sky_haze(&ac1, 0.0), sky_haze(&ac1, 1.0)), (500.0, 15000.0));
        assert_eq!(sky_haze(&Place::default(), 0.3), 15000.0);
    }

    /// skyfog.wgsl's closed form against the game's own way: the density at
    /// each point, summed along the ray.
    #[test]
    fn the_closed_form_is_the_march() {
        let under = |y: f32, top: f32, deep: f32| {
            let t = (top - y).clamp(0.0, deep);
            (y - (top - deep)).min(0.0) + 0.5 * deep - 0.5 * t * t / deep
        };
        for (a, b) in [(20.0f32, 900.0f32), (150.0, 260.0), (400.0, 10.0), (320.0, 700.0), (-50.0, 30.0)] {
            let (top, deep) = (300.0, 200.0);
            let n = 20000;
            let sum: f32 = (0..n).map(|i| ((top - (a + (b - a) * (i as f32 + 0.5) / n as f32)) / deep).clamp(0.0, 1.0)).sum::<f32>() / n as f32;
            let got = (under(b, top, deep) - under(a, top, deep)) / (b - a);
            assert!((got - sum).abs() < 2e-3, "{a} {b}: {got} for {sum}");
        }
    }

    #[test]
    fn rows_follow_the_place() {
        let sh = [[1.75, 1.75, 1.75, 0.0]; 4];
        let place = Place { fog_follows: true, haze_y: -100.0, ..Default::default() };
        let r = rows(&place, Vec3::new(0.0, 120.0, 0.0), &sh, &[Vec3::ZERO; 5], Vec3::Y, &crate::skyamb::Air::CLEAR, 1.0, 0.1, 1.0);
        assert!((r[0][0] - 0.001).abs() < 1e-7 && r[0][2] == 200.0 && r[1][1] == 170.0 && r[2][3] == 40.0);
        assert!((r[1][0] - 0.001).abs() < 1e-7 && (r[1][3] - 0.00005).abs() < 1e-8);
        assert_eq!(near_curve("x\\omni_haze_density_by_sun_elevation_1.curve").at(120.0), 0.025);
    }
}
