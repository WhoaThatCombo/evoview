//! The driven car's reflection probe: a cube of the track around the car.
//!
//! On a track the car's paint used to reflect `env_sky`, a blue-to-grey
//! gradient - no circuit, no clouds, no grandstands. A clear coat with
//! nothing in it to reflect is what made the paint read flat and grey next
//! to the game, whose cars sit in their surroundings.
//!
//! One face a frame is drawn through the track pipelines (like the mirrors,
//! the track only - the car does not reflect itself), from the middle of
//! the car, and that face's mips are then blurred down from the level above
//! so a rough surface sees a wider cone (cube_lod in shader.wgsl). All six
//! faces are fresh every 6 frames.
//!
//! Faces are stored the way the game samples its cubes, with z negated
//! (shader.wgsl cube_dir): seen that way every face is an ordinary
//! right-handed camera, no mirrored image and no flipped winding.
//!
//! The game's own cube (a frame capture's passes): 128 px faces, 5 levels
//! (128 .. 8), nothing past 60 m but the sky, each level blurred from the one
//! above over 0 / 2 / 3 / 5 rings of ten taps a destination texel apart, the
//! blurred samples held under 1 (a white wall in the sun, not the sun). The
//! surface looks it up through a box of 8 x 8 x 12 m turned with the car
//! (shader.wgsl probe_parallax), so what is near stays where it is.
//!
//! The track mirrors this cube too, 100 m to either side of the car and 400
//! before and behind it (track.wgsl car_cube, `scenery_box`): a wet road shows
//! the dark pit building beside it, not the sky behind that. For this the
//! cube's alpha is how far off its picture is (the game has a second cube with
//! the place and the depth, compute 05177b80).

//!
//! A second cube is the cabin's (a night frame's `cockpit_cubemap`): drawn from
//! inside the car, turned with it, nothing past 5 m but the sky. In it are the
//! car's own dash, doors and roof, so what lies deep in the cabin is lit by
//! what little gets there. With the outer cube in its place a cabin beside a
//! lit garage at night was more than twice too bright. The two take turns
//! while the camera is in the car. EVOVIEW_CABIN_CUBE=0: the outer one alone.

use glam::{Mat4, Vec3};

/// face size in pixels (EVOVIEW_PROBE_RES)
fn size() -> u32 {
    crate::envc::var("EVOVIEW_PROBE_RES").ok().and_then(|v| v.parse().ok()).unwrap_or(128u32).clamp(16, 1024)
}

/// The levels of the game's cube.
pub const MIPS: u32 = 5;
/// How far it sees (vehicleCubemapFarPlane; EVOVIEW_PROBE_FAR).
fn far() -> f32 {
    crate::envc::f32_or("EVOVIEW_PROBE_FAR", 60.0).max(1.0)
}
const NEAR: f32 = 0.15;
/// Half the look-up box, in the car's axes: across, up, along.
pub const BOX: Vec3 = Vec3::new(4.0, 4.0, 6.0);

/// Where the cube is drawn from, the car's body at `body`: a metre over its
/// origin, as the game's (a frame capture's M4 GT3 in its pit box). It was
/// put above the roof while the look-up had no box: from 0.7 m a kerb under
/// the car filled the whole lower face and the windows flashed over it.
pub fn centre(body: Mat4) -> Vec3 {
    body.w_axis.truncate() + Vec3::Y * crate::envc::f32_or("EVOVIEW_PROBE_Y", 1.0)
}

/// Where the cabin's cube is drawn from and half the box it is looked up in,
/// in the car's axes: each car's own (ActorFx::cabin_cube). ⚠ With one place
/// for all, an R8's cube looked up at its roof, not out of the windscreen, and
/// its cabin was half as bright as the game's in the rain.
#[derive(Clone, Copy, Debug)]
pub struct Cabin {
    pub at: Vec3,
    pub half: Vec3,
}

impl Cabin {
    pub fn of(fx: Option<&crate::fxdata::CarFx>) -> Cabin {
        let (at, half) = fx.and_then(|f| f.actor.cabin_cube).unwrap_or(([0.0, 1.0, 0.4], [2.0, 1.0, 2.2]));
        Cabin { at: at.into(), half: half.into() }
    }

    /// Uniforms::cabin_box for a car at `body`: its axes over the half sides,
    /// then where the cube stands.
    pub fn look_up(&self, body: Mat4) -> [[f32; 4]; 4] {
        let (_, q, p) = body.to_scale_rotation_translation();
        let ax = |v: Vec3, h: f32| (q * v / h).extend(h).to_array();
        [ax(Vec3::X, self.half.x), ax(Vec3::Y, self.half.y), ax(Vec3::Z, self.half.z), (p + q * self.at).extend(1.0).to_array()]
    }
}

/// How near and far it sees (two frames' constants).
const CABIN_DEPTH: (f32, f32) = (0.01, 5.0);

pub fn cabin_wanted() -> bool {
    crate::envc::var("EVOVIEW_CABIN_CUBE").map_or(true, |v| v != "0")
}

/// Is `eye` in the car at `body` (a box round the seats)?
pub fn in_car(body: Mat4, eye: Vec3) -> bool {
    let p = body.inverse().transform_point3(eye);
    p.x.abs() < 0.9 && (0.3..1.6).contains(&p.y) && (-1.3..0.9).contains(&p.z)
}

/// Uniforms::probe_box for a car at `body` (EVOVIEW_PROBE_BOX=0: no box);
/// the first w is the probe's height over the car's origin.
pub fn look_up_box(body: Mat4) -> [[f32; 4]; 4] {
    let on = crate::envc::var("EVOVIEW_PROBE_BOX").map_or(true, |v| v != "0");
    let p = centre(body);
    let up = body.transform_vector3(Vec3::Y).normalize_or_zero().dot(p - body.w_axis.truncate());
    let ax = |v: Vec3, h: f32, w: f32| {
        let d = body.transform_vector3(v).normalize_or_zero() / h;
        [d.x, d.y, d.z, w]
    };
    [ax(Vec3::X, BOX.x, up), ax(Vec3::Y, BOX.y, 0.0), ax(Vec3::Z, BOX.z, 0.0), [p.x, p.y, p.z, if on { 1.0 } else { 0.0 }]]
}

static CAR_VIEW: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Whether this frame is seen by one of the driven car's cameras, the chasing
/// ones and the onboard ones too. In its TV, free and other cameras the game
/// has the cube off for the track (disableDynamicSpecularGI, in the frames of
/// 14 scenes: 0 after F1 and F6, 1 after F2 and F7): a wet road there shows the
/// sky alone.
pub fn set_car_view(on: bool) {
    CAR_VIEW.store(on, std::sync::atomic::Ordering::Relaxed);
}

pub fn car_view() -> bool {
    CAR_VIEW.load(std::sync::atomic::Ordering::Relaxed)
}

/// The car's camera a free one stands for: the comparisons with the game's
/// pictures fly to where that was and say so with EVOVIEW_FLY_AS=car. A free
/// camera of the user's is never one, however near it comes.
pub fn flies_as(cams: &[crate::fxdata::CarCam], body: Mat4, eye: Vec3) -> Option<&crate::fxdata::CarCam> {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    ON.get_or_init(|| crate::envc::var("EVOVIEW_FLY_AS").map_or(false, |v| v == "car")).then(|| nearest(cams, body, eye)).flatten()
}

fn nearest(cams: &[crate::fxdata::CarCam], body: Mat4, eye: Vec3) -> Option<&crate::fxdata::CarCam> {
    let far = |c: &crate::fxdata::CarCam| body.transform_point3(c.pos.into()).distance_squared(eye);
    cams.iter().min_by(|a, b| far(a).total_cmp(&far(b)))
}

/// Half the box around the car in which the track mirrors its cube, in the
/// car's axes: across, up, along (a frame capture's trackProbeInverseWorld).
const SCENERY: Vec3 = Vec3::new(100.0, 100.0, 400.0);

/// track.rs FrameUniform::cube for `look_up_box`'s rows: the world to that
/// box's -1..1, then the cube's middle and in w what mirrors it: 0 nothing, 1
/// the roads alone, 2 all the track. By night the scenery does not
/// (disableEnviromentDynamicSpecularGI: 0 in the game's frames with the sun 2
/// degrees up and more, 1 with it 18 and 24 degrees down. ⚠ The change is put
/// at the horizon), and nothing does in a view that is not one of the car's own
/// (`set_car_view`). EVOVIEW_TRACK_CUBE=0: never.
pub fn scenery_box(near: &[[f32; 4]; 4], sun_y: f32, car_view: bool) -> [[f32; 4]; 4] {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let on = *ON.get_or_init(|| crate::envc::var("EVOVIEW_TRACK_CUBE").map_or(true, |v| v != "0"));
    let c = Vec3::from_slice(&near[3][..3]);
    let row = |i: usize| {
        let d = Vec3::from_slice(&near[i][..3]).normalize_or_zero() / SCENERY[i];
        d.extend(-d.dot(c)).to_array()
    };
    let what = if !on || !car_view || near[0][..3] == [0.0; 3] { 0.0 } else if sun_y < 0.0 { 1.0 } else { 2.0 };
    [row(0), row(1), row(2), [c.x, c.y, c.z, what]]
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    /// x face, y a destination texel across the face (-1..1), z destination
    /// size, w rings of taps
    p: [f32; 4],
}

pub struct Probe {
    pub cube: std::sync::Arc<wgpu::TextureView>,
    tex: wgpu::Texture,
    /// render target per (mip, face): mip * 6 + face
    faces: Vec<wgpu::TextureView>,
    msaa: Option<wgpu::TextureView>,
    depth: wgpu::TextureView,
    /// the depth into the alpha of level 0
    far: (wgpu::RenderPipeline, wgpu::BindGroup),
    blur: Blur,
    pub mips: u32,
    pub size: u32,
    next: usize,
    /// frames seen by `due_paced`
    tick: usize,
}

const FAR: &str = r#"
@group(0) @binding(0) var depth: DEPTH_TEXTURE;

@vertex
fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return vec4<f32>(f32(i32(i & 1u) * 4 - 1), f32(i32(i >> 1u) * 4 - 1), 0.0, 1.0);
}

// how far off, along the face's axis; the sky as far as the cube sees
@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let d = textureLoad(depth, vec2<i32>(pos.xy), 0);
    return vec4<f32>(0.0, 0.0, 0.0, NEAR * FAR / (FAR - d * (FAR - NEAR)));
}
"#;

fn far_wgsl(samples: u32) -> String {
    let ty = if samples > 1 { "texture_depth_multisampled_2d" } else { "texture_depth_2d" };
    format!("const NEAR: f32 = {NEAR:?};\nconst FAR: f32 = {:?};\n{}", far(), FAR.replace("DEPTH_TEXTURE", ty))
}

const BLUR: &str = r#"
struct P { p: vec4<f32> };
@group(0) @binding(0) var src: texture_cube<f32>;
@group(0) @binding(1) var samp: sampler;
@group(0) @binding(2) var<uniform> u: P;

@vertex
fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let x = f32(i32(i & 1u) * 4 - 1);
    let y = f32(i32(i >> 1u) * 4 - 1);
    return vec4<f32>(x, y, 0.0, 1.0);
}

/// texture-space direction of face texel uv (the cube map convention)
fn face_dir(face: i32, uv: vec2<f32>) -> vec3<f32> {
    let sc = uv.x * 2.0 - 1.0;
    let tc = uv.y * 2.0 - 1.0;
    switch face {
        case 0: { return vec3<f32>(1.0, -tc, -sc); }
        case 1: { return vec3<f32>(-1.0, -tc, sc); }
        case 2: { return vec3<f32>(sc, 1.0, tc); }
        case 3: { return vec3<f32>(sc, -1.0, -tc); }
        case 4: { return vec3<f32>(sc, -tc, 1.0); }
        default: { return vec3<f32>(-sc, -tc, -1.0); }
    }
}

@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let d = normalize(face_dir(i32(u.p.x), pos.xy / u.p.z));
    let t = normalize(cross(select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(d.y) > 0.9), d));
    let b = cross(d, t);
    // the game's convolution (compute 05151230): the middle, and rings of
    // ten taps going round by 0.55 a tap, all of one weight
    var c = textureSampleLevel(src, samp, d, 0.0);
    var w = 1.0;
    var a = 0.0;
    for (var ring = 1; ring <= i32(u.p.w); ring = ring + 1) {
        let r = f32(ring) * u.p.y;
        for (var k = 0; k < 10; k = k + 1) {
            let s = textureSampleLevel(src, samp, normalize(d + (t * cos(a) + b * sin(a)) * r), 0.0);
            c += vec4<f32>(min(s.rgb, vec3<f32>(1.0)), s.a);
            w += 1.0;
            a += 0.55;
        }
    }
    return c / w;
}
"#;

/// The views of a cube's (mip, face): mip * 6 + face.
pub fn faces(tex: &wgpu::Texture) -> Vec<wgpu::TextureView> {
    (0..tex.mip_level_count()).flat_map(|mip| (0..6).map(move |face| (mip, face))).map(|(mip, face)| {
        tex.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::D2),
            base_mip_level: mip,
            mip_level_count: Some(1),
            base_array_layer: face,
            array_layer_count: Some(1),
            ..Default::default()
        })
    }).collect()
}

/// The game's way from a cube's level 0 to its blurred ones, each from the one
/// above (compute 05151230), by the rings a frame capture has: 0, 2, 3, 5 of
/// them round the car's, a fifth level of 4 in the sky's.
pub struct Blur {
    pipe: wgpu::RenderPipeline,
    /// of (mip >= 1, face): (mip - 1) * 6 + face
    groups: Vec<wgpu::BindGroup>,
    faces: Vec<wgpu::TextureView>,
}

impl Blur {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, tex: &wgpu::Texture, format: wgpu::TextureFormat) -> Blur {
        let samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("probe blur"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("probe blur"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::Cube,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("probe blur"),
            source: wgpu::ShaderSource::Wgsl(BLUR.into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("probe blur"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("probe blur"),
            layout: Some(&layout),
            vertex: wgpu::VertexState { module: &module, entry_point: "vs", buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: "fs",
                targets: &[Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let (size, mips) = (tex.width(), tex.mip_level_count());
        let faces = faces(tex);
        let mut groups = Vec::new();
        for mip in 1..mips {
            let src = tex.create_view(&wgpu::TextureViewDescriptor {
                dimension: Some(wgpu::TextureViewDimension::Cube),
                base_mip_level: mip - 1,
                mip_level_count: Some(1),
                ..Default::default()
            });
            let dst = (size >> mip) as f32;
            for face in 0..6 {
                let buf = device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("probe blur"),
                    size: 16,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                let rings = [0.0, 0.0, 2.0, 3.0, 5.0, 4.0][(mip as usize).min(5)];
                queue.write_buffer(&buf, 0, bytemuck::bytes_of(&Params { p: [face as f32, 2.0 / dst, dst, rings] }));
                groups.push(device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("probe blur"),
                    layout: &bgl,
                    entries: &[
                        wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&src) },
                        wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&samp) },
                        wgpu::BindGroupEntry { binding: 2, resource: buf.as_entire_binding() },
                    ],
                }));
            }
        }
        Blur { pipe, groups, faces }
    }

    /// `face`'s levels from its level 0.
    pub fn run(&self, enc: &mut wgpu::CommandEncoder, face: usize) {
        for mip in 1..self.faces.len() / 6 {
            let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("probe blur"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.faces[mip * 6 + face],
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                })],
                ..Default::default()
            });
            p.set_pipeline(&self.pipe);
            p.set_bind_group(0, &self.groups[(mip - 1) * 6 + face], &[]);
            p.draw(0..3, 0..1);
        }
    }
}

/// Forward and up of each face, cube_dir's z negation included.
fn facing(face: usize) -> (Vec3, Vec3) {
    match face {
        0 => (Vec3::X, Vec3::Y),
        1 => (Vec3::NEG_X, Vec3::Y),
        2 => (Vec3::Y, Vec3::Z),
        3 => (Vec3::NEG_Y, Vec3::NEG_Z),
        4 => (Vec3::NEG_Z, Vec3::Y),
        _ => (Vec3::Z, Vec3::Y),
    }
}

impl Probe {
    /// EVOVIEW_PROBE_DUMP=<file>: every level (six faces each) as rgba half floats, to
    /// put beside a captured cube of the game's.
    pub fn dump(&self, device: &wgpu::Device, queue: &wgpu::Queue, path: &str) {
        let mut out = Vec::new();
        for mip in 0..self.mips {
            let w = (self.size >> mip).max(1);
            let row = (w * 8 + 255) / 256 * 256;
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("probe dump"),
                size: (row * w * 6) as u64,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            let mut enc = device.create_command_encoder(&Default::default());
            enc.copy_texture_to_buffer(
                wgpu::ImageCopyTexture { texture: &self.tex, mip_level: mip, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                wgpu::ImageCopyBuffer { buffer: &buf, layout: wgpu::ImageDataLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(w) } },
                wgpu::Extent3d { width: w, height: w, depth_or_array_layers: 6 },
            );
            queue.submit([enc.finish()]);
            buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
            device.poll(wgpu::Maintain::Wait);
            let data = buf.slice(..).get_mapped_range();
            for y in 0..(w * 6) as usize {
                out.extend_from_slice(&data[y * row as usize..][..w as usize * 8]);
            }
        }
        match std::fs::write(path, out) {
            Ok(()) => println!("probe dump: {path} ({} px, {:?})", self.size, self.tex.format()),
            Err(e) => eprintln!("probe dump {path}: {e}"),
        }
    }

    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, format: wgpu::TextureFormat, samples: u32) -> Probe {
        let size = size();
        let mips = MIPS.min(size.ilog2());
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("reflection probe"),
            size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 6 },
            mip_level_count: mips,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let cube = tex.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(wgpu::TextureViewDimension::Cube),
            ..Default::default()
        });
        let faces = faces(&tex);
        let att = |fmt, s| device.create_texture(&wgpu::TextureDescriptor {
            label: Some("reflection probe target"),
            size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: s,
            dimension: wgpu::TextureDimension::D2,
            format: fmt,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        }).create_view(&Default::default());
        let msaa = (samples > 1).then(|| att(format, samples));
        let depth = att(wgpu::TextureFormat::Depth32Float, samples);

        let far = {
            let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("probe depth"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: samples > 1,
                    },
                    count: None,
                }],
            });
            let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("probe depth"),
                source: wgpu::ShaderSource::Wgsl(far_wgsl(samples).into()),
            });
            let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("probe depth"),
                bind_group_layouts: &[&bgl],
                push_constant_ranges: &[],
            });
            let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("probe depth"),
                layout: Some(&layout),
                vertex: wgpu::VertexState { module: &module, entry_point: "vs", buffers: &[], compilation_options: Default::default() },
                fragment: Some(wgpu::FragmentState {
                    module: &module,
                    entry_point: "fs",
                    targets: &[Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALPHA })],
                    compilation_options: Default::default(),
                }),
                primitive: Default::default(),
                depth_stencil: None,
                multisample: Default::default(),
                multiview: None,
                cache: None,
            });
            let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("probe depth"),
                layout: &bgl,
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&depth) }],
            });
            (pipe, group)
        };

        let blur = Blur::new(device, queue, &tex, format);
        Probe { cube: cube.into(), tex, faces, msaa, depth, far, blur, mips, size, next: 0, tick: 0 }
    }

    /// The face to draw this frame.
    pub fn due(&mut self) -> usize {
        let f = self.next % 6;
        self.next += 1;
        f
    }

    /// `due`, or None on the frames EVOVIEW_PROBE_EVERY=<n> skips (a face
    /// every n-th frame once the cube is whole; default 1, every frame).
    pub fn due_paced(&mut self) -> Option<usize> {
        static EVERY: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
        let n = *EVERY.get_or_init(|| crate::envc::var("EVOVIEW_PROBE_EVERY").ok().and_then(|v| v.parse().ok()).unwrap_or(1usize).max(1));
        self.tick = self.tick.wrapping_add(1);
        (n == 1 || !self.ready() || self.tick % n == 0).then(|| self.due())
    }

    /// Every face has been drawn at least once.
    pub fn ready(&self) -> bool {
        self.next >= 6
    }

    /// (view_proj, eye) of `face` from `pos` (world).
    pub fn view(face: usize, pos: Vec3) -> (Mat4, Vec3) {
        let (f, up) = facing(face);
        let proj = Mat4::perspective_rh(std::f32::consts::FRAC_PI_2, 1.0, NEAR, far());
        (proj * Mat4::look_at_rh(pos, pos + f, up), pos)
    }

    /// (view_proj, eye) of `face` of the cabin's cube, turned with the car.
    pub fn cabin_view(face: usize, body: Mat4, cabin: &Cabin) -> (Mat4, Vec3) {
        let (_, q, p) = body.to_scale_rotation_translation();
        let at = p + q * cabin.at;
        let (f, up) = facing(face);
        let proj = Mat4::perspective_rh(std::f32::consts::FRAC_PI_2, 1.0, CABIN_DEPTH.0, CABIN_DEPTH.1);
        (proj * Mat4::look_at_rh(at, at + q * f, q * up), at)
    }

    /// The pass's colour attachment for `face` (mip 0).
    pub fn attachment(&self, face: usize, clear: wgpu::Color) -> wgpu::RenderPassColorAttachment<'_> {
        wgpu::RenderPassColorAttachment {
            view: self.msaa.as_ref().unwrap_or(&self.faces[face]),
            resolve_target: self.msaa.is_some().then(|| &self.faces[face]),
            ops: wgpu::Operations { load: wgpu::LoadOp::Clear(clear), store: wgpu::StoreOp::Store },
        }
    }

    pub fn depth(&self) -> &wgpu::TextureView {
        &self.depth
    }

    /// Blur `face`'s mip chain down from the freshly drawn level 0, how far
    /// off things are with it.
    pub fn filter(&self, enc: &mut wgpu::CommandEncoder, face: usize) {
        {
            let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("probe depth"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.faces[face],
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                })],
                ..Default::default()
            });
            p.set_pipeline(&self.far.0);
            p.set_bind_group(0, &self.far.1, &[]);
            p.draw(0..3, 0..1);
        }
        self.blur.run(enc, face);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The box in which the track mirrors the car's cube, against the matrix in
    /// a frame of the game (Imola's pit lane: 100 m across and up, 400 along).
    #[test]
    fn the_track_mirrors_the_cube_round_the_car() {
        let body = Mat4::from_translation(Vec3::new(163.0, 16.0, -405.0)) * Mat4::from_rotation_y(-1.4);
        let near = look_up_box(body);
        let b = scenery_box(&near, 0.8, true);
        let at = |p: Vec3| Vec3::from_array(std::array::from_fn(|i| Vec3::from_slice(&b[i][..3]).dot(p) + b[i][3]));
        let c = centre(body);
        assert!(at(c).length() < 1e-4 && b[3] == [c.x, c.y, c.z, 2.0]);
        let ax = |v: Vec3| body.transform_vector3(v);
        for (p, want) in [(ax(Vec3::X) * 50.0, Vec3::X * 0.5), (ax(Vec3::Y) * 100.0, Vec3::Y), (ax(Vec3::Z) * -200.0, Vec3::Z * -0.5)] {
            assert!((at(c + p) - want).length() < 1e-4, "{:?} for {want:?}", at(c + p));
        }
        // by night the roads alone; without a car nothing
        let w = |near: &[[f32; 4]; 4], sun, view| scenery_box(near, sun, view)[3][3];
        assert_eq!((w(&near, -0.3, true), w(&[[0.0; 4]; 4], 0.8, true), w(&near, 0.8, false)), (1.0, 0.0, 0.0));
        // a comparison's camera at the bonnet's is that; the user's own is none
        let cam = |mode, pos| crate::fxdata::CarCam { mode, pos, drivable: true, ..Default::default() };
        let cams = [cam(1, [0.4, 1.0, 0.0]), cam(5, [0.0, 1.2, 1.0])];
        let at = |p: [f32; 3]| nearest(&cams, body, body.transform_point3(p.into())).map(|c| c.mode);
        assert_eq!((at([0.0, 1.2, 0.9]), at([0.3, 1.0, 0.1])), (Some(5), Some(1)));
        assert!(flies_as(&cams, body, body.transform_point3(cams[1].pos.into())).is_none());
    }

    #[test]
    fn the_cabins_cube_turns_with_the_car() {
        // the capture's car: where its cube stood, to 5 mm
        let f = Vec3::new(-0.999007, -0.006705, 0.044036);
        let l = Vec3::Y.cross(f).normalize();
        let body = Mat4::from_cols(l.extend(0.0), f.cross(l).extend(0.0), f.extend(0.0), Vec3::new(163.088196, 16.183609, -405.295258).extend(1.0));
        let cabin = Cabin { at: Vec3::new(0.0, 1.0, 0.4), half: Vec3::new(2.0, 1.0, 2.5) };
        let (vp, at) = Probe::cabin_view(5, body, &cabin);
        let b = cabin.look_up(body);
        let on = |i: usize, p: Vec3| Vec3::from_slice(&b[i][..3]).dot(p - Vec3::from_slice(&b[3][..3]));
        assert!((on(2, at + f * 2.5) - 1.0).abs() < 1e-3 && (on(1, at + body.y_axis.truncate()) - 1.0).abs() < 1e-3);
        assert!((at - Vec3::new(162.688599, 17.180927, -405.277649)).length() < 0.01, "{at}");
        let p = vp.project_point3(at + f);
        assert!(p.x.abs() < 1e-4 && p.y.abs() < 1e-4 && p.z > 0.0 && p.z < 1.0);
        assert!(in_car(body, at) && !in_car(body, at - f * 6.0));
    }

    #[test]
    fn the_shaders_are_valid() {
        use wgpu::naga;
        for src in [far_wgsl(1), far_wgsl(4), BLUR.to_string()] {
            let m = naga::front::wgsl::parse_str(&src).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
            naga::valid::Validator::new(naga::valid::ValidationFlags::all(), naga::valid::Capabilities::all())
                .validate(&m).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        }
    }
}
