//! Draws the dash pages (dash.rs) into their screens' textures.
//!
//! Every box is a convex polygon in page space, cut on the CPU by the clips
//! around it; pictures, gradients, masks and filters are the shader's
//! (dash.wgsl). Colours blend as the page's sRGB values, like in a browser,
//! so half-transparent parts and the edges of letters come out as authored.

use crate::dash::{Draw, Image, Live, Page};
use crate::dashlay::{at, cut, GradOut, Look, Poly, ID, M};
use crate::fxstate::FxState;
use ab_glyph::Font;
use std::collections::HashMap;
use wgpu::util::DeviceExt;

pub const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const PLAIN: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

/// A dash screen's render target (bound as the display material's t_emis),
/// with mips: seen from outside or across the cabin it is minified, and at
/// one level its numbers and lines shimmered.
pub fn target(device: &wgpu::Device, w: u32, h: u32) -> wgpu::Texture {
    device.create_texture(&wgpu::TextureDescriptor {
        label: Some("dash"),
        size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        mip_level_count: if crate::envc::var("EVOVIEW_DASH_MIPS").map_or(true, |v| v != "0") { 32 - w.max(h).leading_zeros() } else { 1 },
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: FORMAT,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[PLAIN],
    })
}

#[derive(Clone, Copy)]
struct Slot {
    /// uv in the atlas
    uv: [f32; 4],
    /// from the pen (y down from the baseline) and size, in raster px
    off: [f32; 2],
    size: [f32; 2],
}

const ATLAS: u32 = 2048;

struct Atlas {
    tex: wgpu::Texture,
    x: u32,
    y: u32,
    row: u32,
    /// (face, twice the raster size, character)
    slots: HashMap<(usize, u32, char), Slot>,
}

pub struct Screen {
    /// index into CarFx::dash
    pub page: usize,
    live: Option<Live>,
    plain: wgpu::TextureView,
    light: wgpu::TextureView,
    w: f32,
    h: f32,
    images: Vec<Option<wgpu::BindGroup>>,
    atlas: Atlas,
    atlas_bg: wgpu::BindGroup,
    /// per mip level past 0: (its render view, a bind group reading the level above)
    mips: Vec<(wgpu::TextureView, wgpu::BindGroup)>,
}

pub struct DashGpu {
    img_bgl: wgpu::BindGroupLayout,
    look_bgl: wgpu::BindGroupLayout,
    samp: wgpu::Sampler,
    white: wgpu::BindGroup,
    /// over, multiply, screen
    pipes: [wgpu::RenderPipeline; 3],
    light: wgpu::RenderPipeline,
    mip: wgpu::RenderPipeline,
}

type Look16 = [[f32; 4]; 27];

fn grad_words(g: Option<&GradOut>, o: &mut [[f32; 4]]) {
    let Some(g) = g else { return };
    let n = g.stops.len().min(8);
    o[0] = [g.m[0], g.m[2], g.m[4], g.kind as f32];
    o[1] = [g.m[1], g.m[3], g.m[5], n as f32];
    for (i, (p, c)) in g.stops.iter().take(8).enumerate() {
        o[2 + i / 4][i % 4] = *p;
        o[4 + i] = *c;
    }
}

fn look_words(l: &Look, fill: Option<&GradOut>) -> Look16 {
    let mut o = [[0.0; 4]; 27];
    o[0] = [l.filter.0, l.filter.1, l.filter.2.to_radians(), 0.0];
    if let Some(m) = &l.mask {
        o[1] = [m.m[0], m.m[2], m.m[4], if m.repeat { 2.0 } else { 1.0 }];
        o[2] = [m.m[1], m.m[3], m.m[5], 0.0];
    }
    grad_words(fill, &mut o[3..15]);
    grad_words(l.gmask.as_deref(), &mut o[15..27]);
    o
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Vert {
    pos: [f32; 2],
    page: [f32; 2],
    uv: [f32; 2],
    color: [f32; 4],
    ix: [u32; 2],
}

/// picture, mask, blend
#[derive(Clone, Copy, PartialEq)]
struct Key {
    /// None white, Some(usize::MAX) the glyphs
    img: Option<usize>,
    mask: Option<usize>,
    blend: u8,
}

struct Build<'a> {
    screen: &'a Screen,
    /// page px -> target px
    k: (f32, f32),
    batches: Vec<(Key, Vec<Vert>)>,
    looks: Vec<Look16>,
}

impl Build<'_> {
    /// one convex piece: page-space points, their uv through `uv`
    #[allow(clippy::too_many_arguments)]
    fn piece(&mut self, p: &Poly, uv: &dyn Fn(f32, f32) -> [f32; 2], color: [f32; 4], img: Option<usize>, kind: u32, look: &Look, fill: Option<&GradOut>) {
        if p.len() < 3 || color[3] <= 0.0 {
            return;
        }
        let words = look_words(look, fill);
        if self.looks.last() != Some(&words) {
            self.looks.push(words);
        }
        let li = self.looks.len() as u32 - 1;
        let key = Key { img, mask: look.mask.as_ref().map(|m| m.img), blend: look.blend };
        if self.batches.last().map_or(true, |b| b.0 != key) {
            self.batches.push((key, Vec::new()));
        }
        let (w, h) = (self.screen.w, self.screen.h);
        let v = |q: (f32, f32)| Vert {
            pos: [q.0 * self.k.0 / w * 2.0 - 1.0, 1.0 - q.1 * self.k.1 / h * 2.0],
            page: [q.0, q.1], uv: uv(q.0, q.1), color, ix: [li, kind],
        };
        let vs: Vec<Vert> = p.iter().map(|q| v(*q)).collect();
        let out = &mut self.batches.last_mut().unwrap().1;
        for i in 1..vs.len() - 1 {
            out.extend([vs[0], vs[i], vs[i + 1]]);
        }
    }

    /// a convex local polygon under `m`, inside the look's clip
    #[allow(clippy::too_many_arguments)]
    fn shape(&mut self, m: &M, pts: &Poly, uv: Option<(f32, f32, f32, f32)>, color: [f32; 4], img: Option<usize>, kind: u32, look: &Look, fill: Option<&GradOut>) {
        let d = m[0] * m[3] - m[1] * m[2];
        if d.abs() < 1e-9 {
            return;
        }
        let page: Poly = pts.iter().map(|q| at(m, q.0, q.1)).collect();
        let m = *m;
        // back from the page to the box, then to the picture
        let f = move |x: f32, y: f32| -> [f32; 2] {
            let Some((ox, oy, sx, sy)) = uv else { return [0.0; 2] };
            let (x, y) = (x - m[4], y - m[5]);
            let (lx, ly) = ((m[3] * x - m[2] * y) / d, (m[0] * y - m[1] * x) / d);
            [(lx - ox) * sx, (ly - oy) * sy]
        };
        match &look.clip {
            None => self.piece(&page, &f, color, img, kind, look, fill),
            Some(c) => for c in c.iter() {
                let p = cut(&page, c);
                self.piece(&p, &f, color, img, kind, look, fill);
            },
        }
    }
}

impl Atlas {
    /// `px`: twice the raster size; None: no room left
    fn glyph(&mut self, queue: &wgpu::Queue, font: &ab_glyph::FontVec, face: usize, q: u32, c: char) -> Option<Slot> {
        if let Some(s) = self.slots.get(&(face, q, c)) {
            return Some(*s);
        }
        // the font size counts ems, ab_glyph's scale ascent to descent
        let px = q as f32 * 0.5 * font.height_unscaled() / font.units_per_em().unwrap_or(1000.0);
        let id = font.glyph_id(c);
        let none = Slot { uv: [0.0; 4], off: [0.0; 2], size: [0.0; 2] };
        let Some(outline) = font.outline_glyph(id.with_scale_and_position(px, ab_glyph::point(0.0, 0.0))) else {
            self.slots.insert((face, q, c), none);
            return Some(none);
        };
        let b = outline.px_bounds();
        let (gw, gh) = (b.width().ceil() as u32 + 2, b.height().ceil() as u32 + 2);
        if gw + 2 > ATLAS || gh + 2 > ATLAS {
            self.slots.insert((face, q, c), none);
            return Some(none);
        }
        if self.x + gw >= ATLAS {
            self.x = 1;
            self.y += self.row + 1;
            self.row = 0;
        }
        if self.y + gh >= ATLAS {
            return None;
        }
        let mut data = vec![0u8; (gw * gh) as usize];
        outline.draw(|x, y, cov| {
            if let Some(d) = data.get_mut(((y + 1) * gw + x + 1) as usize) {
                *d = (cov.clamp(0.0, 1.0) * 255.0) as u8;
            }
        });
        queue.write_texture(
            wgpu::ImageCopyTexture { texture: &self.tex, mip_level: 0, origin: wgpu::Origin3d { x: self.x, y: self.y, z: 0 }, aspect: wgpu::TextureAspect::All },
            &data,
            wgpu::ImageDataLayout { offset: 0, bytes_per_row: Some(gw), rows_per_image: Some(gh) },
            wgpu::Extent3d { width: gw, height: gh, depth_or_array_layers: 1 },
        );
        let d = ATLAS as f32;
        let s = Slot {
            uv: [self.x as f32 / d, self.y as f32 / d, (self.x + gw) as f32 / d, (self.y + gh) as f32 / d],
            off: [b.min.x - 1.0, b.min.y - 1.0],
            size: [gw as f32, gh as f32],
        };
        self.x += gw + 1;
        self.row = self.row.max(gh);
        self.slots.insert((face, q, c), s);
        Some(s)
    }
}

impl DashGpu {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue) -> DashGpu {
        let sm = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("dash"), source: wgpu::ShaderSource::Wgsl(include_str!("dash.wgsl").into()) });
        let img_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("dash picture"),
            entries: &[
                wgpu::BindGroupLayoutEntry { binding: 0, visibility: wgpu::ShaderStages::FRAGMENT, count: None, ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false } },
                wgpu::BindGroupLayoutEntry { binding: 1, visibility: wgpu::ShaderStages::FRAGMENT, count: None, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering) },
            ],
        });
        let look_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("dash looks"),
            entries: &[wgpu::BindGroupLayoutEntry { binding: 0, visibility: wgpu::ShaderStages::FRAGMENT, count: None, ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: true }, has_dynamic_offset: false, min_binding_size: None } }],
        });
        let layout = |g: &[&wgpu::BindGroupLayout]| device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("dash"), bind_group_layouts: g, push_constant_ranges: &[] });
        let (full, short) = (layout(&[&img_bgl, &img_bgl, &look_bgl]), layout(&[&img_bgl]));
        let pipe = |layout: &wgpu::PipelineLayout, vs: &str, fs: &str, format: wgpu::TextureFormat, blend: Option<wgpu::BlendState>, buffers: &[wgpu::VertexBufferLayout]| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("dash"), layout: Some(layout),
                vertex: wgpu::VertexState { module: &sm, entry_point: vs, compilation_options: Default::default(), buffers },
                fragment: Some(wgpu::FragmentState { module: &sm, entry_point: fs, compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })] }),
                primitive: Default::default(), depth_stencil: None, multisample: Default::default(), multiview: None, cache: None,
            })
        };
        let attrs = wgpu::vertex_attr_array![0 => Float32x2, 1 => Float32x2, 2 => Float32x2, 3 => Float32x4, 4 => Uint32x2];
        let vb = [wgpu::VertexBufferLayout { array_stride: std::mem::size_of::<Vert>() as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &attrs }];
        use wgpu::{BlendComponent, BlendFactor::*, BlendOperation::Add, BlendState};
        let keep = BlendComponent { src_factor: Zero, dst_factor: One, operation: Add };
        let own = |s, d| Some(BlendState { color: BlendComponent { src_factor: s, dst_factor: d, operation: Add }, alpha: keep });
        let pipes = [
            pipe(&full, "vs", "fs", PLAIN, Some(BlendState::ALPHA_BLENDING), &vb),
            pipe(&full, "vs", "fs_multiply", PLAIN, own(Dst, Zero), &vb),
            pipe(&full, "vs", "fs_screen", PLAIN, own(One, OneMinusSrc), &vb),
        ];
        let light = pipe(&full, "vs", "fs_light", FORMAT, Some(BlendState::ALPHA_BLENDING), &vb);
        let mip = pipe(&short, "vs_mip", "fs_mip", FORMAT, None, &[]);
        let samp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("dash"), mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, mipmap_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let t = device.create_texture_with_data(queue, &wgpu::TextureDescriptor {
            label: Some("dash white"), size: wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: wgpu::TextureDimension::D2, format: PLAIN, usage: wgpu::TextureUsages::TEXTURE_BINDING, view_formats: &[],
        }, Default::default(), &[255; 4]);
        let mut g = DashGpu { white: Self::group(device, &img_bgl, &samp, &t.create_view(&Default::default())), img_bgl, look_bgl, samp, pipes, light, mip };
        let _ = &mut g;
        g
    }

    fn group(device: &wgpu::Device, l: &wgpu::BindGroupLayout, s: &wgpu::Sampler, v: &wgpu::TextureView) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("dash picture"), layout: l,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(v) },
                       wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(s) }],
        })
    }

    /// A screen showing page `ix` in `t` (from `target`); `view` gives each
    /// picture's texture.
    pub fn screen(&self, device: &wgpu::Device, ix: usize, page: &Page, t: &wgpu::Texture, view: &mut dyn FnMut(&Image) -> Option<wgpu::TextureView>) -> Screen {
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("dash glyphs"), size: wgpu::Extent3d { width: ATLAS, height: ATLAS, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: wgpu::TextureDimension::D2, format: wgpu::TextureFormat::R8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST, view_formats: &[],
        });
        let bg = |v: &wgpu::TextureView| Self::group(device, &self.img_bgl, &self.samp, v);
        let level = |l: u32, f: wgpu::TextureFormat| t.create_view(&wgpu::TextureViewDescriptor { base_mip_level: l, mip_level_count: Some(1), format: Some(f), ..Default::default() });
        Screen {
            page: ix, live: None, plain: level(0, PLAIN), light: level(0, FORMAT), w: t.width() as f32, h: t.height() as f32,
            images: page.images.iter().map(|i| view(i).map(|v| bg(&v))).collect(),
            atlas_bg: bg(&tex.create_view(&Default::default())),
            atlas: Atlas { tex, x: 1, y: 1, row: 0, slots: HashMap::new() },
            mips: (1..t.mip_level_count()).map(|l| (level(l, FORMAT), bg(&level(l - 1, FORMAT)))).collect(),
        }
    }

    /// Run the page for this state and, if it looks different now, draw it.
    #[allow(clippy::too_many_arguments)]
    pub fn draw(&self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, s: &mut Screen, page: &Page, st: &FxState,
                shift_rpm: f32, limiter_rpm: f32, force: bool) {
        let mut live = s.live.take().unwrap_or_else(|| Live::new(page));
        live.step(page, st, shift_rpm, limiter_rpm);
        let new = live.draw(page, st);
        if new || force {
            let (batches, looks) = match self.build(queue, s, page, live.list()) {
                Some(b) => b,
                // the glyphs ran out of room: start them over, once
                None => {
                    s.atlas.slots.clear();
                    (s.atlas.x, s.atlas.y, s.atlas.row) = (1, 1, 0);
                    self.build(queue, s, page, live.list()).unwrap_or_default()
                }
            };
            self.pass(device, enc, s, &batches, &looks, live.background(page), page.ac1.is_some());
        }
        s.live = Some(live);
    }

    /// The running page behind a screen (tests).
    #[cfg(test)]
    pub fn live(s: &mut Screen) -> Option<&mut Live> {
        s.live.as_mut()
    }

    #[allow(clippy::type_complexity)]
    fn build(&self, queue: &wgpu::Queue, s: &mut Screen, page: &Page, list: &[Draw]) -> Option<(Vec<(Key, Vec<Vert>)>, Vec<Look16>)> {
        let k = (s.w / page.width as f32, s.h / page.height as f32);
        // glyphs first: they write to the atlas
        let mut slots: Vec<Vec<(Option<Slot>, f32)>> = Vec::new();
        for d in list {
            let Draw::Run(r) = d else { continue };
            let zoom = (r.m[0] * r.m[3] - r.m[1] * r.m[2]).abs().sqrt() * k.0.max(k.1);
            let q = (r.size * zoom * 2.0).round().clamp(2.0, 2400.0) as u32;
            let mut v = Vec::new();
            for c in r.text.chars() {
                let k = page.face_for(r.font, c);
                let Some(f) = page.faces.get(k) else { continue };
                v.push((Some(s.atlas.glyph(queue, &f.font, k, q, if c == '\u{a0}' { ' ' } else { c })?), q as f32 * 0.5));
            }
            slots.push(v);
        }
        let mut b = Build { screen: s, k, batches: Vec::new(), looks: Vec::new() };
        let plain = Look { filter: (1.0, 1.0, 0.0), ..Default::default() };
        let mut runs = slots.into_iter();
        let quad = |x: f32, y: f32, w: f32, h: f32| vec![(x, y), (x + w, y), (x + w, y + h), (x, y + h)];
        for d in list {
            match d {
                Draw::Rect { x, y, w, h, color } => b.shape(&ID, &quad(*x, *y, *w, *h), None, *color, None, 0, &plain, None),
                Draw::Tinted { x, y, w, h, img, uv, color } => {
                    let (du, dv) = ((uv[2] - uv[0]) / w.max(1e-6), (uv[3] - uv[1]) / h.max(1e-6));
                    // (lx - ox) * sx = uv0 + (lx - x) * du
                    let (sx, sy) = (if du == 0.0 { 1e-9 } else { du }, if dv == 0.0 { 1e-9 } else { dv });
                    b.shape(&ID, &quad(*x, *y, *w, *h), Some((x - uv[0] / sx, y - uv[1] / sy, sx, sy)), *color, Some(*img), 1, &plain, None);
                }
                Draw::Shape(s) => b.shape(&s.m, &s.pts, s.img.map(|_| s.uv), s.color, s.img, match (s.img, s.repeat) { (None, _) => 0, (_, false) => 1, _ => 2 }, &s.look, s.grad.as_deref()),
                Draw::Run(r) => {
                    let mut pen = r.x;
                    for (c, (g, px)) in r.text.chars().zip(runs.next().unwrap_or_default()) {
                        // raster px -> page units at this font size
                        let u = r.size / px;
                        if let Some(g) = g.filter(|g| g.size[0] > 0.0) {
                            let (x, y, w, h) = (g.off[0] * u, g.off[1] * u, g.size[0] * u, g.size[1] * u);
                            let (sx, sy) = ((g.uv[2] - g.uv[0]) / w, (g.uv[3] - g.uv[1]) / h);
                            // from the pen on the baseline; an oblique leans about it
                            let l = if r.lean { -0.21 } else { 0.0 };
                            let m = crate::dashlay::mul(&r.m, &[1.0, 0.0, l, 1.0, pen, r.y]);
                            b.shape(&m, &quad(x, y, w, h), Some((x - g.uv[0] / sx, y - g.uv[1] / sy, sx, sy)), r.color, Some(usize::MAX), 3, &r.look, None);
                        }
                        pen += page.advance(r.font, c) * r.size + r.spacing;
                    }
                }
            }
        }
        Some((b.batches, b.looks))
    }

    #[allow(clippy::too_many_arguments)]
    fn pass(&self, device: &wgpu::Device, enc: &mut wgpu::CommandEncoder, s: &Screen, batches: &[(Key, Vec<Vert>)], looks: &[Look16], bg: [f32; 4], ac1: bool) {
        let verts: Vec<Vert> = batches.iter().flat_map(|b| b.1.iter().copied()).collect();
        let bufs = if verts.is_empty() { None } else {
            let vb = device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("dash verts"), contents: bytemuck::cast_slice(&verts), usage: wgpu::BufferUsages::VERTEX });
            let lb = device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("dash looks"), contents: bytemuck::cast_slice(looks), usage: wgpu::BufferUsages::STORAGE });
            let lg = device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("dash looks"), layout: &self.look_bgl, entries: &[wgpu::BindGroupEntry { binding: 0, resource: lb.as_entire_binding() }] });
            Some((vb, lg))
        };
        {
            let clear = wgpu::Color { r: bg[0] as f64, g: bg[1] as f64, b: bg[2] as f64, a: if ac1 { 0.0 } else { 1.0 } };
            let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("dash"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: if ac1 { &s.light } else { &s.plain }, resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(clear), store: wgpu::StoreOp::Store },
                })],
                ..Default::default()
            });
            if let Some((vb, lg)) = &bufs {
                p.set_vertex_buffer(0, vb.slice(..));
                p.set_bind_group(2, lg, &[]);
                let mut first = 0u32;
                for (k, v) in batches {
                    let n = v.len() as u32;
                    let img = |i: usize| s.images.get(i).and_then(|b| b.as_ref());
                    let pic = match k.img { None => Some(&self.white), Some(usize::MAX) => Some(&s.atlas_bg), Some(i) => img(i) };
                    let mask = match k.mask { None => Some(&self.white), Some(i) => img(i) };
                    // (a picture that failed to upload draws nothing)
                    if let (Some(a), Some(b)) = (pic, mask) {
                        p.set_pipeline(if ac1 { &self.light } else { &self.pipes[k.blend as usize] });
                        p.set_bind_group(0, a, &[]);
                        p.set_bind_group(1, b, &[]);
                        p.draw(first..first + n, 0..1);
                    }
                    first += n;
                }
            }
        }
        for (view, src) in &s.mips {
            let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("dash mip"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment { view, resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store } })],
                ..Default::default()
            });
            p.set_pipeline(&self.mip);
            p.set_bind_group(0, src, &[]);
            p.draw(0..3, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::asset::{Car, TextureEntry};

    /// The state every survey picture shows: 120 km/h in third on part
    /// throttle, everything warm.
    fn cruise() -> FxState {
        let tell = crate::fxstate::Tell {
            engine_live: true, has_abs: true, has_tc: true, fuel_l: 38.0, fuel_start: 42.0, fuel_max: 65.0, rpm_limit: 7500.0, torque: 260.0, torque_max: 480.0,
            bhp_max: 420.0, gears: 6, g: [0.45, 1.0, 0.2], boost: 0.6, boost_max: 1.1, steer: 0.1, steer_deg: 20.0, km: 3.4, ers_charge: 0.7, ers_power: 0.4,
            perf_mode: std::env::var("EVOVIEW_PERF_MODE").ok().and_then(|v| v.parse().ok()).unwrap_or(0), ..Default::default()
        };
        let lap = crate::fxstate::LapDash { current_ms: 47_312.0, last_ms: 108_420.0, best_ms: 107_655.0, delta_ms: -312.0, predicted_ms: 107_343.0, laps: 2 };
        FxState { rpm: 5200.0, speed_mps: 120.4 / 3.6, gear: 3, throttle: 0.6, tell: Some(tell), lap: Some(lap), tyre_bar: Some([1.92, 1.94, 1.88, 1.9]), blink_phase: Some(true), ..Default::default() }
    }

    /// With EVOVIEW_DASH_SURVEY set: which dash lamps a healthy car shows at
    /// 90 km/h, per car, and by which of its LED groups (leds.txt).
    #[test]
    #[ignore = "writes leds.txt: EVOVIEW_DASH_SURVEY=<folder> EVOVIEW_PACKAGE=<content.kspkg>"]
    fn dash_survey_lamps() {
        let dir = std::env::var("EVOVIEW_DASH_SURVEY").expect("EVOVIEW_DASH_SURVEY=<folder>");
        let pkg = std::path::PathBuf::from(std::env::var("EVOVIEW_PACKAGE").unwrap());
        let c = cruise();
        let st = FxState { rpm: 2600.0, speed_mps: 25.0, throttle: 0.2, tell: Some(crate::fxstate::Tell { slip: [0.01; 4], ..c.tell.unwrap() }), ..c };
        let mut log = String::new();
        for car in crate::pkg::Package::open(&pkg).unwrap().cars() {
            let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
            let Some(ak) = vfs.list("", "actor").into_iter().next() else { continue };
            let actor = crate::fxdata::read_actor(&vfs.read(&ak));
            let Some(k) = vfs.find(&actor.led_script, None) else { continue };
            let sys = crate::fxdata::read_led_system(&vfs.read(&k));
            let fx = crate::fxdata::CarFx { led_sys: Some(sys.clone()), ..Default::default() };
            for (i, v) in crate::lights::led_values(Some(&fx), &st).iter().enumerate().filter(|(_, v)| v.0 > 0.0) {
                let by: Vec<String> = sys.groups.iter().flat_map(|(g, s)| s.iter().enumerate().flat_map(move |(n, l)| l.iter().filter(move |l| l.led as usize == i)
                    .map(move |l| format!("{g}.{n}{}", if l.value_off > 0.0 { format!(" off {:.2}", l.value_off) } else { String::new() })))).collect();
                log.push_str(&format!("{car}\tled {i}\t{:.2} {:?}\t{}\n", v.0, v.1, by.join(", ")));
            }
        }
        std::fs::write(std::path::Path::new(&dir).join("leds.txt"), log).unwrap();
    }

    /// EVOVIEW_DASH_SURVEY=<dir> cargo test dash_survey: every page of every
    /// car (EVOVIEW_DASH_CARS=a,b: only those) as a PNG, with what its script
    /// failed on in survey.txt. EVOVIEW_PACKAGE: the content.kspkg.
    #[test]
    #[ignore = "writes a picture of every dash page: EVOVIEW_DASH_SURVEY=<folder> EVOVIEW_PACKAGE=<content.kspkg>"]
    fn dash_survey() {
        let dir = std::env::var("EVOVIEW_DASH_SURVEY").expect("EVOVIEW_DASH_SURVEY=<folder>");
        let dir = std::path::PathBuf::from(dir);
        std::fs::create_dir_all(&dir).unwrap();
        let pkg = std::path::PathBuf::from(std::env::var("EVOVIEW_PACKAGE").unwrap());
        let only = std::env::var("EVOVIEW_DASH_CARS").unwrap_or_default();
        let inst = wgpu::Instance::default();
        let ad = pollster::block_on(inst.request_adapter(&wgpu::RequestAdapterOptions { power_preference: wgpu::PowerPreference::HighPerformance, ..Default::default() })).unwrap();
        let (device, queue) = pollster::block_on(ad.request_device(&wgpu::DeviceDescriptor {
            label: None, required_features: ad.features() & wgpu::Features::TEXTURE_COMPRESSION_BC, required_limits: wgpu::Limits::default(), memory_hints: Default::default(),
        }, None)).unwrap();
        let gpu = DashGpu::new(&device, &queue);
        let mut st = cruise();
        let shot = std::env::var("EVOVIEW_DASH_STATE").unwrap_or_default();
        if shot == "night" {
            st.lights = 2;
            st.indicator = crate::fxstate::Indicator::Left;
            st.rpm = 7450.0;
            st.brake = 0.7;
            st.throttle = 0.0;
        }
        let mut log = String::new();
        let mut cars = crate::pkg::Package::open(&pkg).unwrap().cars();
        cars.sort();
        for car in cars {
            if !only.is_empty() && !only.split(',').any(|c| c == car) {
                continue;
            }
            let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
            let Some(ak) = vfs.list("", "actor").into_iter().next() else { continue };
            let actor = crate::fxdata::read_actor(&vfs.read(&ak));
            let (mut blob, mut textures, mut ix, mut problems): (Vec<u8>, Vec<TextureEntry>, _, _) = (Vec::new(), Vec::new(), HashMap::new(), Vec::new());
            let pages = crate::dash::load(&mut vfs, &actor.displays, &mut blob, &mut textures, &mut ix, &mut problems);
            let c = Car::from_parts(Vec::new(), textures, Vec::new(), blob);
            let cache = crate::material::TexCache::default();
            let mut seen: Vec<String> = Vec::new();
            for (k, p) in pages.iter().enumerate() {
                if seen.contains(&p.html_path) {
                    continue;
                }
                seen.push(p.html_path.clone());
                let t = target(&device, p.width.clamp(16, 2048), p.height.clamp(16, 2048));
                let mut s = gpu.screen(&device, k, p, &t, &mut |im| match im {
                    Image::Tex(i, _, _) => cache.texture(&device, &queue, &c, *i, true).map(|t| t.create_view(&Default::default())),
                    Image::Rgba(w, h, px) => Some(device.create_texture_with_data(&queue, &wgpu::TextureDescriptor {
                        label: None, size: wgpu::Extent3d { width: *w, height: *h, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
                        dimension: wgpu::TextureDimension::D2, format: FORMAT, usage: wgpu::TextureUsages::TEXTURE_BINDING, view_formats: &[],
                    }, Default::default(), px).create_view(&Default::default())),
                });
                let t0 = std::time::Instant::now();
                let mut enc = device.create_command_encoder(&Default::default());
                gpu.draw(&device, &queue, &mut enc, &mut s, p, &st, 7000.0, 7500.0, true);
                queue.submit([enc.finish()]);
                let first = t0.elapsed().as_secs_f64() * 1e3;
                // what a frame costs: revs and speed moving
                let t1 = std::time::Instant::now();
                for i in 1..=60 {
                    let s2 = FxState { rpm: st.rpm + i as f32 * 7.0, speed_mps: st.speed_mps + i as f32 * 0.05, time: i as f32 / 60.0, ..st };
                    let mut enc = device.create_command_encoder(&Default::default());
                    gpu.draw(&device, &queue, &mut enc, &mut s, p, &s2, 7000.0, 7500.0, false);
                    queue.submit([enc.finish()]);
                }
                let each = t1.elapsed().as_secs_f64() * 1e3 / 60.0;
                let (mut tj, mut tl) = (0.0, 0.0);
                for i in 1..=60 {
                    let s2 = FxState { rpm: st.rpm + i as f32 * 7.0, speed_mps: st.speed_mps + i as f32 * 0.05, time: 1.0 + i as f32 / 60.0, ..st };
                    let l = s.live.as_mut().unwrap();
                    let a = std::time::Instant::now();
                    l.step(p, &s2, 7000.0, 7500.0);
                    let b = std::time::Instant::now();
                    l.draw(p, &s2);
                    tj += (b - a).as_secs_f64() * 1e3 / 60.0;
                    tl += b.elapsed().as_secs_f64() * 1e3 / 60.0;
                }
                log.push_str(&format!("\tscript {tj:.3} ms, layout {tl:.3} ms\t"));
                let mut enc = device.create_command_encoder(&Default::default());
                gpu.draw(&device, &queue, &mut enc, &mut s, p, &FxState { time: 2.5, ..st }, 7000.0, 7500.0, true);
                queue.submit([enc.finish()]);
                let (w, h, px) = crate::fxgpu::read_rgba(&device, &queue, &t);
                let base = p.html_path.replace('\\', "/").rsplit('/').next().unwrap().replace(".html", "");
                crate::shot::write_png(&dir.join(format!("{car}__{base}.png")), w, h, &px);
                let l = DashGpu::live(&mut s).unwrap();
                log.push_str(&format!("{car}\t{base}\t{w}x{h}\t{:?}\tfirst {first:.1} ms\teach {each:.2} ms\t{} draws\t{} missing\t{:?}\n", l.open(), l.list().len(), p.missing.len(), l.errors));
            }
        }
        std::fs::write(dir.join("survey.txt"), log).unwrap();
        std::fs::write(dir.join("model.json"), crate::dash::model_json(&st, 7000.0, 7500.0)).unwrap();
    }
}
