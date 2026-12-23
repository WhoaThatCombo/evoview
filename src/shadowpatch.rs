//! The near shadow map under moving cars, without copying it every frame.
//!
//! Its scenery is kept in a cache and the cars drawn over it in the live
//! layer, so each frame that layer has to be the bare scenery again. Copying
//! the cache in did that: 150 MB of depth, 0.3 ms over open ground and 4 ms
//! under a wood, whose depth the graphics card cannot compress. Only where
//! cars stood last frame is anything different: those squares alone are
//! drawn back. EVOVIEW_SHADOW_PATCH=0: the whole copy, as before.

use glam::{Mat4, Vec3};

/// x, y, width, height, in the map's texels
pub type Rect = [u32; 4];

pub struct Patch {
    pipe: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
}

pub fn wanted() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var("EVOVIEW_SHADOW_PATCH").map_or(true, |v| v != "0"))
}

/// The squares of a `dim` map with the light matrix `vp` (orthographic) that
/// cars (centre, radius) lie in, those that overlap made one.
pub fn rects(cars: &[(Vec3, f32)], vp: &Mat4, dim: u32) -> Vec<Rect> {
    let d = dim as f32;
    let per_m = vp.row(0).truncate().length().max(vp.row(1).truncate().length()) * 0.5 * d;
    let mut out: Vec<[f32; 4]> = Vec::new();
    for &(c, r) in cars {
        let p = vp.project_point3(c);
        let (x, y, r) = ((p.x * 0.5 + 0.5) * d, (0.5 - p.y * 0.5) * d, r * per_m + 2.0);
        let mut b = [(x - r).max(0.0), (y - r).max(0.0), (x + r).min(d), (y + r).min(d)];
        if !(b[0] < b[2] && b[1] < b[3]) {
            continue;
        }
        // (what it meets joins it, and may then meet others)
        while let Some(i) = out.iter().position(|o| o[0] < b[2] && b[0] < o[2] && o[1] < b[3] && b[1] < o[3]) {
            let o = out.swap_remove(i);
            b = [b[0].min(o[0]), b[1].min(o[1]), b[2].max(o[2]), b[3].max(o[3])];
        }
        out.push(b);
    }
    out.iter().map(|b| {
        let (x, y) = (b[0] as u32, b[1] as u32);
        [x, y, (b[2].ceil() as u32).min(dim) - x, (b[3].ceil() as u32).min(dim) - y]
    }).collect()
}

impl Patch {
    pub fn new(device: &wgpu::Device) -> Patch {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shadow patch"),
            source: wgpu::ShaderSource::Wgsl(r#"
@group(0) @binding(0) var cache: texture_depth_2d;
@vertex
fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return vec4<f32>(f32(i & 1u) * 4.0 - 1.0, f32(i >> 1u) * 4.0 - 1.0, 0.0, 1.0);
}
@fragment
fn fs(@builtin(position) p: vec4<f32>) -> @builtin(frag_depth) f32 {
    return textureLoad(cache, vec2<i32>(p.xy), 0);
}
"#.into()),
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("shadow patch"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            }],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow patch"), bind_group_layouts: &[&bgl], push_constant_ranges: &[] });
        let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow patch"),
            layout: Some(&layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: "vs", compilation_options: Default::default(), buffers: &[] },
            fragment: Some(wgpu::FragmentState { module: &shader, entry_point: "fs", compilation_options: Default::default(), targets: &[] }),
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Always,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
            cache: None,
        });
        Patch { pipe, bgl }
    }

    pub fn bind(&self, device: &wgpu::Device, cache: &wgpu::TextureView) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow patch"),
            layout: &self.bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(cache) }],
        })
    }

    /// Put the scenery back in these squares of the pass's map.
    pub fn draw<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>, cache: &'a wgpu::BindGroup, at: &[Rect], dim: u32) {
        pass.set_pipeline(&self.pipe);
        pass.set_bind_group(0, cache, &[]);
        for r in at {
            pass.set_scissor_rect(r[0], r[1], r[2], r[3]);
            pass.draw(0..3, 0..1);
        }
        pass.set_scissor_rect(0, 0, dim, dim);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every point of a car is in a square, squares that overlap are one,
    /// and a car outside the map has none.
    #[test]
    fn squares_cover_the_cars() {
        let vp = crate::render::light_matrix_span(Vec3::ZERO, 400.0);
        let cars = [(Vec3::new(10.0, 0.0, 5.0), 3.0), (Vec3::new(12.0, 0.5, 5.0), 3.0), (Vec3::new(-90.0, 0.0, 40.0), 8.0), (Vec3::new(900.0, 0.0, 0.0), 3.0)];
        let r = rects(&cars, &vp, 4096);
        assert_eq!(r.len(), 2);
        for (c, rad) in &cars[..3] {
            for d in [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z] {
                let p = vp.project_point3(*c + d * *rad);
                let (x, y) = ((p.x * 0.5 + 0.5) * 4096.0, (0.5 - p.y * 0.5) * 4096.0);
                assert!(r.iter().any(|r| x >= r[0] as f32 && y >= r[1] as f32 && x <= (r[0] + r[2]) as f32 && y <= (r[1] + r[3]) as f32));
            }
        }
    }
}
