//! The driven car's mirrors (actor f23): centre, left and right.
//!
//! The game's setting `mirror_mode` is Mirror_Single unless changed: one
//! picture, 4:1, of the camera at the car's back (actor f24: its place, yaw,
//! pitch and field of view; the client's 0x141de3780 of 20260907), and every
//! glass shows the part of it its uvs cut out, as they are: the left mirror
//! the half on the left, the right one the other, the centre most of it. A
//! glass's own size does not count. Mirror_Multi, EVOVIEW_MIRROR_OWN=1 here,
//! is what the rest of this text is about; so are cars without that camera
//! and those of AC1.
//!
//! Each mirror is a camera at its glass, rendering the track into a small
//! texture which the glass batch (MIRROR_n) then shows. The aim is the
//! game's: straight back, turned by the actor's yaw / pitch (0 / 0 on the
//! door mirrors, pitch -1 on the centre), with its vertical field of view.
//! Reflecting the driver's eye off the glass instead put the centre mirror
//! on the sky - its modelled angle does not suit the seat.
//!
//! The glass's own uv layout decides the image orientation: the u and v
//! directions are recovered from its triangles, and flipped where a mirror
//! has to (a camera looking back has the car's right on its left).
//!
//! Image quality: the mirrors were a fixed 200-240 px tall, single-sampled,
//! read without mips and drawn with TAA's -1 texture bias (no TAA here), so
//! they shimmered. Now each is sized to its glass's height on screen times
//! EVOVIEW_MIRROR_SS (1.5, the shared picture 1: the game's is 512x128 on
//! Medium, ours still two or three times that; 2 is cleaner for +0.6 ms at 3440x1440), drawn at mip bias 0 (track.rs
//! update_mirror), and mipped after every redraw so the glass reads it
//! trilinearly: the extra samples average down instead of aliasing. A
//! mirror whose glass is off screen is not drawn at all, nor is any while the
//! car is seen from outside (`set_outside`).
//! EVOVIEW_MIRROR_RES=<px> pins the old fixed height (no fitting).

use glam::{Mat4, Vec2, Vec3};

use crate::fxdata::MirrorDef;
use crate::render::GpuMesh;

/// EVOVIEW_VIRTUAL_MIRROR=1: the game's virtual mirror, what the camera at the
/// car's back sees (4:1), at the top of the picture. To compare with the game
/// what a mirror shows: its pictures have it whatever the view.
pub fn virtual_on() -> bool {
    crate::envc::var("EVOVIEW_VIRTUAL_MIRROR").is_ok_and(|v| v != "0")
}

/// EVOVIEW_MIRROR_OWN=1: a view of its own for every mirror, the game's
/// setting Multi, in place of the one picture they all share.
pub fn own() -> bool {
    crate::envc::var("EVOVIEW_MIRROR_OWN").is_ok_and(|v| v != "0")
}

/// How tall the shared picture has to be for a glass `px` pixels tall that
/// shows `v` of its height: a glass that is cut small out of it needs more.
fn shared_height(px: f32, v: f32) -> f32 {
    px / v.clamp(0.25, 1.0)
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    /// uv min (xy), 1 / uv range (zw)
    uv: [f32; 4],
    /// flip u, flip v, brightness
    flags: [f32; 4],
}

pub struct Mirror {
    pub def: MirrorDef,
    /// (gpu mesh, batch start) of the glass
    glass: Vec<(usize, u32, u32)>,
    /// mesh space: glass centre, normal (towards the driver), u / v directions
    centre: Vec3,
    normal: Vec3,
    du: Vec3,
    dv: Vec3,
    aspect: f32,
    /// the bone carrying most of the glass (the door mirrors ride the doors,
    /// everything rides the rig's hull lean)
    bone: Option<usize>,
    pub msaa: wgpu::TextureView,
    pub depth: wgpu::TextureView,
    /// mip 0, rendered into
    pub resolve: wgpu::TextureView,
    /// per mip level past 0: its view and a bind group reading the level above
    mips: Vec<(wgpu::TextureView, wgpu::BindGroup)>,
    params: wgpu::Buffer,
    bg: wgpu::BindGroup,
    uv: [f32; 4],
    /// the render target's height, pixels
    pub height: u32,
    /// mesh space: half the glass along its v (image height) direction
    half_v: Vec3,
}

pub struct Mirrors {
    pub list: Vec<Mirror>,
    /// the one of `list` whose picture every glass shows (kind 5)
    shared: Option<usize>,
    pipe: wgpu::RenderPipeline,
    /// the virtual mirror's: a rectangle on the picture
    flat: Option<wgpu::RenderPipeline>,
    tex_bgl: wgpu::BindGroupLayout,
    samp: wgpu::Sampler,
    mip_pipe: wgpu::RenderPipeline,
    mip_bgl: wgpu::BindGroupLayout,
    format: wgpu::TextureFormat,
    /// EVOVIEW_MIRROR_RES: a fixed height, no fitting to the screen
    fixed: Option<u32>,
    /// render pixels per glass pixel on screen, per axis (EVOVIEW_MIRROR_SS)
    ss: f32,
    cam: wgpu::Buffer,
    cam_bg: wgpu::BindGroup,
    bone_bg: wgpu::BindGroup,
    /// this frame's skinning matrices (what the car shader gets)
    pose: Vec<Mat4>,
    /// mesh space: the driver's eye
    eye: Vec3,
    /// seen from outside: no picture (`set_outside`)
    off: bool,
    next: usize,
    /// Which turn of the shared picture it is, and at which it is redrawn.
    turn: usize,
    every: usize,
    samples: u32,
}

impl Mirrors {
    /// `car_meshes`: the driven car's gpu meshes; `eye`: the driver's eye in
    /// mesh space (the cockpit camera).
    pub fn new(
        device: &wgpu::Device,
        car: &crate::asset::Car,
        meshes: &[GpuMesh],
        car_meshes: &[usize],
        defs: &[MirrorDef],
        eye: Vec3,
        bone_buf: &wgpu::Buffer,
        format: wgpu::TextureFormat,
        samples: u32,
    ) -> Option<Mirrors> {
        let samp = device.create_sampler(&wgpu::SamplerDescriptor {
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::FilterMode::Linear,
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            ..Default::default()
        });
        let tex_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("mirror tex"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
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
        // the mip chain: each level the bilinear average of the one above
        let mip_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("mirror mip"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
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
            ],
        });
        let mip_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("mirror mip"),
            source: wgpu::ShaderSource::Wgsl(MIP_WGSL.into()),
        });
        let mip_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("mirror mip"),
            bind_group_layouts: &[&mip_bgl],
            push_constant_ranges: &[],
        });
        let mip_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mirror mip"),
            layout: Some(&mip_layout),
            vertex: wgpu::VertexState { module: &mip_shader, entry_point: "vs", compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: &mip_shader,
                entry_point: "fs",
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        let mut list = Vec::new();
        // (a car without glass needs no picture, an AC1 car has no such camera)
        let shared_def = defs.iter().any(|d| d.kind == 5) && defs.iter().any(|d| !d.batch.is_empty());
        for d in defs {
            if d.kind == 5 && !shared_def {
                continue;
            }
            if d.kind >= 4 {
                // (the virtual mirror's own size; the shared one is fitted)
                let (w, h) = if d.kind == 4 { (1616u32, 404u32) } else { (512, 128) };
                let params = device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("mirror params"),
                    size: std::mem::size_of::<Params>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                let t = Targets::new(device, &tex_bgl, &samp, &mip_bgl, &params, format, samples, w, h);
                list.push(Mirror { def: d.clone(), glass: Vec::new(), centre: Vec3::ZERO, normal: -Vec3::Z, du: Vec3::NEG_X, dv: Vec3::NEG_Y, aspect: 4.0, bone: None,
                                   msaa: t.msaa, depth: t.depth, resolve: t.resolve, mips: t.mips, params, bg: t.bg, uv: [0.0, 0.0, 1.0, 1.0], height: h, half_v: Vec3::ZERO });
                continue;
            }
            if d.batch.is_empty() {
                continue;
            }
            let mut glass = Vec::new();
            let (mut c, mut nsum, mut tsum, mut bsum, mut wsum) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 0.0f32);
            let (mut uvlo, mut uvhi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
            let mut nv = 0u32;
            let mut bone_w: std::collections::HashMap<usize, f32> = Default::default();
            for &gi in car_meshes {
                let m = &meshes[gi];
                let Some(src) = car.meshes.get(m.src) else { continue };
                for b in src.batches.iter().filter(|b| b.name.eq_ignore_ascii_case(&d.batch) && b.count > 0) {
                    let pos: Vec<f32> = car.floats(src.positions);
                    let nrm: Vec<f32> = car.floats(src.normals);
                    let uvs: Vec<f32> = car.floats(src.uvs);
                    let idx: Vec<u32> = car.u32s(src.indices);
                    let bidx: Vec<f32> = car.floats(src.bone_idx);
                    let bwgt: Vec<f32> = car.floats(src.bone_wgt);
                    let p = |i: u32| Vec3::new(pos[i as usize * 3], pos[i as usize * 3 + 1], pos[i as usize * 3 + 2]);
                    let t = |i: u32| if uvs.len() > i as usize * 2 + 1 { Vec2::new(uvs[i as usize * 2], uvs[i as usize * 2 + 1]) } else { Vec2::ZERO };
                    // widened and clamped (a mod mesh's bad batch / index panicked)
                    let st = (b.start as usize).min(idx.len());
                    let end = (b.start as usize).saturating_add(b.count as usize).min(idx.len());
                    for tri in idx[st..end.max(st)].chunks_exact(3) {
                        if tri.iter().any(|&i| i as usize * 3 + 2 >= pos.len()) {
                            continue;
                        }
                        let (p0, p1, p2) = (p(tri[0]), p(tri[1]), p(tri[2]));
                        let (t0, t1, t2) = (t(tri[0]), t(tri[1]), t(tri[2]));
                        let (e1, e2) = (p1 - p0, p2 - p0);
                        let (d1, d2) = (t1 - t0, t2 - t0);
                        let area = e1.cross(e2).length();
                        let det = d1.x * d2.y - d2.x * d1.y;
                        if area < 1e-9 || det.abs() < 1e-12 {
                            continue;
                        }
                        // dP/du, dP/dv
                        let r = 1.0 / det;
                        tsum += (e1 * d2.y - e2 * d1.y) * r * area;
                        bsum += (e2 * d1.x - e1 * d2.x) * r * area;
                        c += (p0 + p1 + p2) / 3.0 * area;
                        wsum += area;
                        for &i in tri {
                            if nrm.len() > i as usize * 3 + 2 {
                                nsum += Vec3::new(nrm[i as usize * 3], nrm[i as usize * 3 + 1], nrm[i as usize * 3 + 2]);
                            }
                            for k in 0..4 {
                                let j = i as usize * 4 + k;
                                if j < bidx.len() && j < bwgt.len() && bwgt[j] > 0.0 {
                                    *bone_w.entry(bidx[j].max(0.0) as usize).or_default() += bwgt[j];
                                }
                            }
                            uvlo = uvlo.min(t(i));
                            uvhi = uvhi.max(t(i));
                            nv += 1;
                        }
                    }
                    glass.push((gi, b.start, b.count));
                }
            }
            if glass.is_empty() || wsum <= 0.0 || nv == 0 {
                eprintln!("mirror {}: batch {} not found on the car", d.kind, d.batch);
                continue;
            }
            let centre = c / wsum;
            let bone = bone_w.into_iter().max_by(|a, b| a.1.total_cmp(&b.1)).map(|b| b.0)
                .filter(|&b| b < 128);
            let mut normal = nsum.normalize_or_zero();
            // the glass faces the driver
            if normal.dot(eye - centre) < 0.0 {
                normal = -normal;
            }
            let range = (uvhi - uvlo).max(Vec2::splat(1e-4));
            let (du, dv) = (tsum / wsum, bsum / wsum);
            let aspect = ((du.length() * range.x) / (dv.length() * range.y).max(1e-4)).clamp(0.5, 6.0);
            let fixed: Option<u32> = crate::envc::var("EVOVIEW_MIRROR_RES").ok().and_then(|v| v.parse().ok());
            // until fitted to the screen (`fit`): the old fixed size
            let h: u32 = fixed.unwrap_or(if d.kind == 0 { 200 } else { 240 });
            let w = ((h as f32 * aspect).round() as u32).clamp(64, 1024);
            let uv = [uvlo.x, uvlo.y, 1.0 / range.x, 1.0 / range.y];
            let params = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("mirror params"),
                size: std::mem::size_of::<Params>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let half_v = dv * range.y * 0.5;
            let t = Targets::new(device, &tex_bgl, &samp, &mip_bgl, &params, format, samples, w, h);
            println!("mirror {} ({}): {} batch(es), {}x{}, fov {:.0}", d.kind, d.batch, glass.len(), w, h, d.fov);
            list.push(Mirror { def: d.clone(), glass, centre, normal, du, dv, aspect, bone, msaa: t.msaa, depth: t.depth,
                               resolve: t.resolve, mips: t.mips, params, bg: t.bg, uv, height: h, half_v });
        }
        if list.is_empty() {
            return None;
        }
        let shared = list.iter().position(|m| m.def.kind == 5);
        if let Some(m) = shared.map(|i| &list[i]) {
            println!("mirrors: one picture, fov {:.0}", m.def.fov);
        }
        let cam = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("mirror glass camera"),
            size: 64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bone_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("mirror bones"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let bone_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mirror bones"),
            layout: &bone_bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: bone_buf, offset: 0, size: std::num::NonZeroU64::new(128 * 64) }) }],
        });
        let cam_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("mirror glass camera"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let cam_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mirror glass camera"),
            layout: &cam_bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: cam.as_entire_binding() }],
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("mirror"),
            source: wgpu::ShaderSource::Wgsl(include_str!("mirror.wgsl").into()),
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("mirror"),
            bind_group_layouts: &[&cam_bgl, &tex_bgl, &bone_bgl],
            push_constant_ranges: &[],
        });
        let flat = list.iter().any(|m| m.def.kind == 4).then(|| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("virtual mirror"),
            layout: Some(&layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: "vs_flat", compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_main",
                compilation_options: Default::default(),
                targets: &{
                    let mut t = vec![Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })];
                    t.extend(crate::ssr::extra_targets(false));
                    t
                },
            }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
            multiview: None,
            cache: None,
        }));
        let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mirror glass"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_main",
                compilation_options: Default::default(),
                buffers: &[
                    wgpu::VertexBufferLayout {
                        array_stride: (crate::render::FLOATS_PER_VERTEX * 4) as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x2, 3 => Float32x4,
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
                module: &shader,
                entry_point: "fs_main",
                compilation_options: Default::default(),
                // drawn in the main pass: its SSR targets too, untouched
                targets: &{
                    let mut t = vec![Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })];
                    t.extend(crate::ssr::extra_targets(false));
                    t
                },
            }),
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
            multiview: None,
            cache: None,
        });
        Some(Mirrors {
            list, shared, pipe, flat, tex_bgl, samp, mip_pipe, mip_bgl, format,
            fixed: crate::envc::var("EVOVIEW_MIRROR_RES").ok().and_then(|v| v.parse().ok()),
            ss: crate::envc::var("EVOVIEW_MIRROR_SS").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(if shared.is_some() { 1.0 } else { 1.5 }).clamp(0.5, 4.0),
            cam, cam_bg, bone_bg, pose: Vec::new(), eye, off: false, next: 0, samples, turn: 0,
            every: crate::envc::var("EVOVIEW_MIRROR_EVERY").ok().and_then(|v| v.parse().ok()).unwrap_or(2).max(1),
        })
    }

    /// The skinning matrices uploaded this frame (row-major engine floats
    /// read column-major, as the shader does).
    pub fn set_pose(&mut self, pose: &[[f32; 16]]) {
        self.pose.clear();
        self.pose.extend(pose.iter().map(Mat4::from_cols_array));
    }

    /// Seen from outside the car the game's mirrors show no picture: their
    /// glass is then any other part of the car, in its own material
    /// (mirror.material, a rough dark metal), lit as the rest is. A rear-view
    /// camera's screen keeps its picture, and so do an AC1 car's mirrors,
    /// whose material is only a stand-in. Whether the glass went dark.
    pub fn set_outside(&mut self, outside: bool) -> bool {
        self.off = outside && !self.list.iter().any(|m| m.def.batch.starts_with("AC1_"));
        self.off
    }

    /// Whether a camera is where the driver sits (within a metre of his
    /// eyes): a free camera put there sees the mirrors work.
    pub fn in_cabin(&self, body: Mat4, eye: Vec3) -> bool {
        body.transform_point3(self.eye).distance(eye) < 1.0
    }

    /// Whether this car batch is mirror glass (drawn by `draw_glass` instead).
    pub fn is_glass(&self, mesh: usize, start: u32) -> bool {
        self.list.iter().any(|m| (!self.off || m.def.camera) && m.glass.iter().any(|g| g.0 == mesh && g.1 == start))
    }

    /// The mirror to redraw this frame, one in turn: they share one camera
    /// uniform and one cull slot, both written before the frame is submitted.
    /// The glass mirror to redraw this frame (one a frame, in turn), or None
    /// when the car only has a rear-view camera.
    /// The shared picture is redrawn every other frame: a cabin with one glass
    /// paid 0.4 ms more for each. EVOVIEW_MIRROR_EVERY=1: every frame.
    pub fn due(&mut self) -> Option<usize> {
        if self.shared.is_some() {
            self.turn = self.turn.wrapping_add(1);
            return self.shared.filter(|_| self.turn % self.every == 1 % self.every);
        }
        // (no Vec a call: counted, then the nth)
        let n = self.list.iter().filter(|m| !m.def.camera).count();
        if n == 0 {
            return None;
        }
        let i = (0..self.list.len()).filter(|&i| !self.list[i].def.camera).nth(self.next % n)?;
        self.next = self.next.wrapping_add(1);
        Some(i)
    }

    /// Whether `i` is the picture all the mirrors show.
    pub fn is_shared(&self, i: usize) -> bool {
        Some(i) == self.shared
    }

    /// The rear-view camera screen, redrawn EVERY frame: a digital mirror is
    /// a live video feed, and at one mirror a frame in turn it ran at a
    /// quarter of the frame rate. (In turn with the virtual mirror.)
    pub fn camera(&self) -> Option<usize> {
        let of = |k: u32| (0..self.list.len()).find(|&i| self.list[i].def.camera && self.list[i].def.kind == k);
        match (of(3).filter(|_| self.shared.is_none()), of(4)) {
            // (by fours: from outside this is asked every fourth frame)
            (Some(a), Some(b)) => Some(if self.next / 4 % 2 == 0 { a } else { b }),
            (a, b) => a.or(b),
        }
    }

    /// (view_proj, eye) of mirror `i` with the car body at `body`; writes
    /// its glass parameters too.
    pub fn view(&self, queue: &wgpu::Queue, i: usize, body: Mat4) -> (Mat4, Vec3) {
        let m = &self.list[i];
        // the glass where its bone has it this frame
        let body = match m.bone.and_then(|b| self.pose.get(b)) {
            Some(bm) => body * *bm,
            None => body,
        };
        // a rear-view camera sits where the actor puts it (on the roof or
        // the rear deck); a mirror at its glass
        let pos = if m.def.camera {
            body.transform_point3(Vec3::from(m.def.offset))
        } else {
            body.transform_point3(m.centre + m.normal * 0.01 + Vec3::from(m.def.offset))
        };
        // straight back (the car faces +Z), turned by the actor's yaw / pitch
        let local = glam::Quat::from_rotation_y(m.def.yaw.to_radians())
            * glam::Quat::from_rotation_x(-m.def.pitch.to_radians()) * -Vec3::Z;
        let dir = body.transform_vector3(local).normalize_or_zero();
        let up = body.transform_vector3(Vec3::Y).normalize_or_zero();
        let right = dir.cross(up).normalize_or_zero();
        let fov = m.def.fov.clamp(5.0, 90.0).to_radians();
        let proj = Mat4::perspective_infinite_rh(fov, m.aspect, 0.15);
        let vp = proj * Mat4::look_at_rh(pos, pos + dir, up);
        // orientation: the camera's right / up against the glass's u / v
        let du = body.transform_vector3(m.du);
        let dv = body.transform_vector3(m.dv);
        let flip_u = if du.dot(right) < 0.0 { 1.0 } else { 0.0 };
        let flip_v = if dv.dot(up) > 0.0 { 1.0 } else { 0.0 };
        // The glass shows its picture as it is. The virtual mirror is drawn
        // over the finished frame with an exposure of its own: the key of the
        // automatic one, without the adaptation, and 1.5 (the client's
        // 0x141de5980 of 20260907, 0x141f90847 of 20261209; shader 036b4df0)
        let shared = Some(i) == self.shared;
        let gain = match (m.def.kind, crate::post::game_exposure()) {
            (4, Some(e)) => (crate::post::game_ae_now().key + 1.5) * crate::post::game_units() / e.max(1e-6),
            _ => crate::envc::f32_or("EVOVIEW_MIRROR_GAIN", 1.0),
        };
        // (the uvs were laid out for the shared picture: as they are)
        let flip = if shared { [0.0; 2] } else { [flip_u, flip_v] };
        let p = Params { uv: m.uv, flags: [flip[0], flip[1], gain, 0.0] };
        queue.write_buffer(&m.params, 0, bytemuck::bytes_of(&p));
        (vp, pos)
    }

    /// Whether mirror `i`'s glass can show on the main camera's screen: its
    /// centre in front of the camera and inside the frame (with a margin
    /// for the glass's own size), its face turned towards the eye.
    pub fn seen(&self, i: usize, body: Mat4, vp: Mat4, eye: Vec3) -> bool {
        if Some(i) == self.shared {
            return self.shown().any(|k| self.seen(k, body, vp, eye));
        }
        let m = &self.list[i];
        if m.def.kind == 4 {
            return true;
        }
        let body = match m.bone.and_then(|b| self.pose.get(b)) {
            Some(bm) => body * *bm,
            None => body,
        };
        let c = body.transform_point3(m.centre);
        let n = body.transform_vector3(m.normal);
        if n.dot(eye - c) <= 0.0 {
            return false;
        }
        let p = vp * c.extend(1.0);
        p.w > 0.0 && p.x.abs() < p.w * 1.3 && p.y.abs() < p.w * 1.3
    }

    /// Size mirror `i`'s image to its glass on screen (`vp` the main
    /// camera, `screen_h` its height in pixels) times the supersampling.
    /// Recreated only when the size is off by more than a fifth, in 16 px
    /// steps. False: the glass is off screen (nothing to draw).
    pub fn fit(&mut self, device: &wgpu::Device, i: usize, body: Mat4, vp: Mat4, screen_h: u32) -> bool {
        if self.list[i].def.kind == 4 {
            return true;
        }
        let px = if Some(i) == self.shared {
            self.shown().filter_map(|k| Some(shared_height(self.tall(k, body, vp, screen_h)?, 1.0 / self.list[k].uv[3]))).reduce(f32::max)
        } else {
            self.tall(i, body, vp, screen_h)
        };
        let Some(px) = px else { return false };
        if self.fixed.is_some() {
            return true;
        }
        let want = ((px * self.ss / 16.0).ceil() as u32 * 16).clamp(64, 768);
        let h = self.list[i].height;
        if (want as f32 - h as f32).abs() > 0.2 * h as f32 {
            let m = &self.list[i];
            let w = ((want as f32 * m.aspect).round() as u32).clamp(64, 2048);
            let t = Targets::new(device, &self.tex_bgl, &self.samp, &self.mip_bgl, &m.params, self.format, self.samples, w, want);
            let m = &mut self.list[i];
            (m.msaa, m.depth, m.resolve, m.mips, m.bg, m.height) = (t.msaa, t.depth, t.resolve, t.mips, t.bg, want);
            if crate::envc::var_os("EVOVIEW_MIRROR_LOG").is_some() {
                println!("mirror {}: {w}x{want} ({px:.0} px tall on screen)", m.def.kind);
            }
        }
        true
    }

    /// The mirrors whose glass shows the shared picture now.
    fn shown(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.list.len()).filter(|&k| !self.list[k].glass.is_empty() && (!self.off || self.list[k].def.camera))
    }

    /// How many pixels tall glass `i` is on the screen; None: off it.
    fn tall(&self, i: usize, body: Mat4, vp: Mat4, screen_h: u32) -> Option<f32> {
        let m = &self.list[i];
        let body = match m.bone.and_then(|b| self.pose.get(b)) {
            Some(bm) => body * *bm,
            None => body,
        };
        let c = body.transform_point3(m.centre);
        let hv = body.transform_vector3(m.half_v);
        let ndc = |p: Vec3| {
            let q = vp * p.extend(1.0);
            (q.w > 0.05).then(|| Vec3::new(q.x / q.w, q.y / q.w, q.w))
        };
        let (a, b, o) = (ndc(c - hv)?, ndc(c + hv)?, ndc(c)?);
        // its centre well off screen: not drawn (a door mirror out of view)
        (o.x.abs() <= 1.6 && o.y.abs() <= 1.6).then(|| (b.truncate() - a.truncate()).length() * 0.5 * screen_h as f32)
    }

    /// Mirror `i`'s mip chain, after its pass.
    pub fn mips(&self, enc: &mut wgpu::CommandEncoder, i: usize) {
        for (view, src) in &self.list[i].mips {
            let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("mirror mip"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                })],
                ..Default::default()
            });
            p.set_pipeline(&self.mip_pipe);
            p.set_bind_group(0, src, &[]);
            p.draw(0..3, 0..1);
        }
    }

    pub fn samples(&self) -> u32 {
        self.samples
    }

    /// Every mirror's glass with what it sees; the main camera's view_proj.
    pub fn draw_glass<'a>(&'a self, queue: &wgpu::Queue, pass: &mut wgpu::RenderPass<'a>, meshes: &'a [GpuMesh], vp: Mat4) {
        queue.write_buffer(&self.cam, 0, bytemuck::bytes_of(&vp.to_cols_array_2d()));
        pass.set_pipeline(&self.pipe);
        pass.set_bind_group(0, &self.cam_bg, &[]);
        pass.set_bind_group(2, &self.bone_bg, &[]);
        for m in self.list.iter().filter(|m| !self.off || m.def.camera) {
            pass.set_bind_group(1, self.shared.filter(|_| m.def.kind < 4).map_or(&m.bg, |s| &self.list[s].bg), &[]);
            for &(gi, start, count) in &m.glass {
                let g = &meshes[gi];
                pass.set_vertex_buffer(0, g.vertices.slice(..));
                pass.set_vertex_buffer(1, g.instances.slice(..));
                pass.set_index_buffer(g.indices.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(start..start + count, 0, 0..g.instance_count.max(1));
            }
            if let Some(flat) = self.flat.as_ref().filter(|_| m.def.kind == 4) {
                pass.set_pipeline(flat);
                pass.draw(0..6, 0..1);
                pass.set_pipeline(&self.pipe);
            }
        }
    }
}

const MIP_WGSL: &str = r#"
@group(0) @binding(0) var src: texture_2d<f32>;
@group(0) @binding(1) var s: sampler;
struct V { @builtin(position) p: vec4<f32>, @location(0) uv: vec2<f32> };
@vertex
fn vs(@builtin(vertex_index) i: u32) -> V {
    var o: V;
    let x = f32((i << 1u) & 2u);
    let y = f32(i & 2u);
    o.p = vec4<f32>(x * 2.0 - 1.0, 1.0 - y * 2.0, 0.0, 1.0);
    o.uv = vec2<f32>(x, y);
    return o;
}
@fragment
fn fs(v: V) -> @location(0) vec4<f32> {
    return textureSampleLevel(src, s, v.uv, 0.0);
}
"#;

/// A mirror's render targets at one size.
struct Targets {
    msaa: wgpu::TextureView,
    depth: wgpu::TextureView,
    resolve: wgpu::TextureView,
    mips: Vec<(wgpu::TextureView, wgpu::BindGroup)>,
    bg: wgpu::BindGroup,
}

impl Targets {
    #[allow(clippy::too_many_arguments)]
    fn new(device: &wgpu::Device, tex_bgl: &wgpu::BindGroupLayout, samp: &wgpu::Sampler, mip_bgl: &wgpu::BindGroupLayout,
           params: &wgpu::Buffer, format: wgpu::TextureFormat, samples: u32, w: u32, h: u32) -> Targets {
        let size = wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 };
        let tex = |fmt, s: u32, mips: u32, usage| device.create_texture(&wgpu::TextureDescriptor {
            label: Some("mirror"),
            size,
            mip_level_count: mips,
            sample_count: s,
            dimension: wgpu::TextureDimension::D2,
            format: fmt,
            usage,
            view_formats: &[],
        });
        let ra = wgpu::TextureUsages::RENDER_ATTACHMENT;
        let msaa = tex(format, samples, 1, ra).create_view(&Default::default());
        let depth = tex(wgpu::TextureFormat::Depth32Float, samples, 1, ra).create_view(&Default::default());
        let levels = 32 - w.max(h).leading_zeros();
        let image = tex(format, 1, levels, ra | wgpu::TextureUsages::TEXTURE_BINDING);
        let level = |l: u32| image.create_view(&wgpu::TextureViewDescriptor {
            base_mip_level: l,
            mip_level_count: Some(1),
            ..Default::default()
        });
        let mips = (1..levels).map(|l| {
            let src = level(l - 1);
            let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("mirror mip"),
                layout: mip_bgl,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&src) },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(samp) },
                ],
            });
            (level(l), bg)
        }).collect();
        let all = image.create_view(&Default::default());
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("mirror"),
            layout: tex_bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&all) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(samp) },
                wgpu::BindGroupEntry { binding: 2, resource: params.as_entire_binding() },
            ],
        });
        Targets { msaa, depth, resolve: level(0), mips, bg }
    }
}

#[cfg(test)]
mod tests {
    /// The picture in a glass is marked by an alpha below 0 (mirror.wgsl) for
    /// the occlusion pass (taa.wgsl), and still is behind a window: its
    /// highlights blend over (one, one minus theirs), its tint keeps the
    /// alpha, and the air goes over the colour alone.
    #[test]
    fn a_small_cut_needs_a_taller_picture() {
        // the M4 GT3's centre mirror shows 0.8 of the height, its doors all of it
        assert_eq!(super::shared_height(80.0, 0.8), 100.0);
        assert_eq!(super::shared_height(80.0, 1.0), 80.0);
        // (uvs of a tile, or of a speck: no picture without end)
        assert_eq!(super::shared_height(80.0, 3.0), 80.0);
        assert_eq!(super::shared_height(80.0, 0.01), 320.0);
    }

    #[test]
    fn a_mirrors_picture_stays_marked_behind_a_window() {
        let sh = include_str!("mirror.wgsl");
        let mark: f32 = sh.split("vec4<f32>(c, ").nth(1).and_then(|s| s.split(')').next()).and_then(|s| s.parse().ok()).expect("the mark");
        for window in [0.0, 0.3, 0.75] {
            assert!(window + mark * (1.0 - window) < 0.0, "{mark} behind {window}");
        }
        assert!(include_str!("taa.wgsl").contains("textureLoad(t_cur, q, 0).a < 0.0"));
    }
}
