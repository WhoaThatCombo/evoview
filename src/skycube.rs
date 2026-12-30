//! The sky as the track's surfaces mirror it: the game's sky_cubemap.
//!
//! 256 px faces and five levels under them, each blurred from the one above by
//! the game's own way (probe.rs Blur); a surface of roughness r asks level
//! 6 r (2 - r) (track.wgsl sky_mirror). Black below the horizon, and without the
//! sun's disc, as in a frame of the game. One face every third frame (⚠ the game:
//! every frame, for 0.03 ms more; the clouds drift slowly).
//!
//! ⚠ Before, each pixel mixed the sharp sky with its harmonics, by a fit made at
//! noon, and those were 1.75 times too bright (SKY_INTENSITY is for the diffuse
//! light alone). A rough road that looks into the sunset mirrored up to four
//! times what it should, and too red: the blur holds every sample under 1.

const SIZE: u32 = 256;
const LEVELS: u32 = 6;
const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;

pub struct SkyCube {
    faces: Vec<wgpu::TextureView>,
    blur: crate::probe::Blur,
    pipe: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    /// faces drawn so far
    n: std::sync::atomic::AtomicU32,
    /// frames seen
    tick: std::sync::atomic::AtomicU32,
}

/// The cube itself, which the track's groups name before there is a shader.
pub fn texture(device: &wgpu::Device) -> (wgpu::Texture, wgpu::TextureView) {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("sky cube"),
        size: wgpu::Extent3d { width: SIZE, height: SIZE, depth_or_array_layers: 6 },
        mip_level_count: LEVELS,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    });
    let view = tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::Cube), ..Default::default() });
    (tex, view)
}

impl SkyCube {
    /// `shader` is track.wgsl; the samplers, the clear sky's panorama and the
    /// clouds' round map are those of its groups.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, tex: &wgpu::Texture, shader: &wgpu::ShaderModule, frame: &wgpu::Buffer,
               samplers: [&wgpu::Sampler; 2], sky: &wgpu::TextureView, clouds: &wgpu::TextureView) -> SkyCube {
        let entry = |binding, ty| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::VERTEX_FRAGMENT, ty, count: None };
        let map = wgpu::BindingType::Texture {
            sample_type: wgpu::TextureSampleType::Float { filterable: true },
            view_dimension: wgpu::TextureViewDimension::D2,
            multisampled: false,
        };
        let sampler = wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering);
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("sky cube"),
            entries: &[
                entry(0, wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None }),
                entry(2, sampler),
                entry(11, sampler),
                entry(17, map),
                entry(18, map),
            ],
        });
        let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sky cube"),
            layout: &bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: frame.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(samplers[0]) },
                wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::Sampler(samplers[1]) },
                wgpu::BindGroupEntry { binding: 17, resource: wgpu::BindingResource::TextureView(sky) },
                wgpu::BindGroupEntry { binding: 18, resource: wgpu::BindingResource::TextureView(clouds) },
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("sky cube"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky cube"),
            layout: Some(&layout),
            vertex: wgpu::VertexState { module: shader, entry_point: "vs_sky_cube", compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState {
                module: shader,
                entry_point: "fs_sky_cube",
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format: FORMAT, blend: None, write_mask: wgpu::ColorWrites::ALL })],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        SkyCube {
            faces: crate::probe::faces(tex),
            blur: crate::probe::Blur::new(device, queue, tex, FORMAT),
            pipe,
            group,
            n: Default::default(),
            tick: Default::default(),
        }
    }

    /// The next face when it is due, all of them the first time; every frame, after
    /// the sky and its clouds.
    pub fn draw(&self, enc: &mut wgpu::CommandEncoder) {
        use std::sync::atomic::Ordering::Relaxed;
        let n = self.n.load(Relaxed);
        if self.tick.fetch_add(1, Relaxed) % 3 != 0 && n >= 6 {
            return;
        }
        let count = if n < 6 { 6 } else { 1 };
        for face in (n..n + count).map(|k| k % 6) {
            {
                let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("sky cube"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &self.faces[face as usize],
                        resolve_target: None,
                        ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                    })],
                    ..Default::default()
                });
                p.set_pipeline(&self.pipe);
                p.set_bind_group(0, &self.group, &[]);
                p.draw(0..3, face..face + 1);
            }
            self.blur.run(enc, face as usize);
        }
        self.n.store((n + count) % 6 + 6, Relaxed);
    }
}
