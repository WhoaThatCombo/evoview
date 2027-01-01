//! What the editor draws: the ground, the roads and the things of the map
//! in the track's own pass and shadow maps (`Scene`, called by track.rs),
//! and the lines and handles over the finished picture (`Overlay`).

use super::mesh::{mat, rgb, Mesh, V, V_ATTRS};
use super::terrain::{Terrain, TILE};
use super::things::Body;
use crate::track::TrackLight;
use glam::{Mat4, Vec2, Vec3};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use wgpu::util::DeviceExt;

/// Added to the track's shader while a map is edited.
const WGSL: &str = include_str!("edit.wgsl");

/// The track's shader for a map being edited: with the editor's own shapes,
/// and without what lies by itself in the look (the ground, the roads:
/// cull.rs `shift` marks them) where the map is another one than the look shown (look.rs).
pub fn shader(track: &str) -> String {
    let own = WGSL.replace("ED_WORDS", &super::look::WORDS.to_string()).replace("ED_SIDE", &super::look::SIDE.to_string());
    let track = track.replace("\r\n", "\n").replace(LIES.0, &format!("{}{}", LIES.1, LIES.0)).replace(CUTS.0, &format!("{}{}", CUTS.0, CUTS.1));
    format!("{track}\n{own}")
}

const LIES: (&str, &str) = ("    if (mat.gi.w > 0.5) {\n        out.inst.w = mesh_height(in);", "    if (in.inst2.w > 0.5) { out.inst.w = -9.0; }\n");
const CUTS: (&str, &str) = ("fn shade(in: VsOut, front: bool) -> vec4<f32> {\n", "    if (!NO_DISCARD && in.inst.w < -8.0 && ed_look_on() && ed_fresh(in.world.xz)) { discard; }\n");

/// The scene of the map being edited (one a run).
static SCENE: Mutex<Option<Scene>> = Mutex::new(None);

pub fn scene<R>(f: impl FnOnce(&mut Scene) -> R) -> Option<R> {
    SCENE.lock().unwrap().as_mut().map(f)
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Inst {
    r: [[f32; 4]; 3],
    tint: [f32; 4],
}

impl Inst {
    fn of(m: &Mat4, tint: [f32; 4]) -> Inst {
        let t = m.transpose();
        Inst { r: [t.x_axis.to_array(), t.y_axis.to_array(), t.z_axis.to_array()], tint }
    }
}

const INST_ATTRS: [wgpu::VertexAttribute; 4] = wgpu::vertex_attr_array![5 => Float32x4, 6 => Float32x4, 7 => Float32x4, 8 => Float32x4];

struct Chunk {
    /// the part it was made from (Arc address): another one, another chunk
    from: usize,
    v: wgpu::Buffer,
    /// None: the shared ground indices
    i: Option<(wgpu::Buffer, u32)>,
    lo: Vec3,
    hi: Vec3,
}

/// Steps between the ground points drawn, near to far.
const LODS: [usize; 4] = [1, 2, 4, 8];

/// The most shapes drawn in one view.
const MAX_INST: usize = 65_536;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Key {
    Tile(usize),
    Road(usize),
    Junction(usize),
    /// a road's bridges and tunnels
    Span(usize),
    Sea,
    /// one of the map's lakes, rivers and streams
    Water(usize),
    /// the land beyond the map's edge
    Beyond,
}

struct BodyMesh {
    /// as it is, and with less in it for farther away
    lods: Vec<(wgpu::Buffer, wgpu::Buffer, u32)>,
    radius: f32,
}

/// From which share of half the picture's height down a shape is drawn with
/// less in it.
const FAR: [f32; 2] = [0.13, 0.035];

pub struct Scene {
    pipes: [wgpu::RenderPipeline; 2],
    /// what is picked, over the look of the map
    hot_pipe: wgpu::RenderPipeline,
    shadow: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
    one: wgpu::Buffer,
    /// per view (main, three shadow layers, mirrors and probe): the shapes seen
    inst: [wgpu::Buffer; 8],
    queue: Option<Arc<wgpu::Queue>>,
    lod_ix: Vec<(wgpu::Buffer, u32)>,
    chunks: HashMap<Key, Chunk>,
    /// per tile: itself and the points beside it, as it was last made
    rims: HashMap<usize, (usize, u64)>,
    far: Option<Far>,
    /// tiles made but not yet sent: what they are made of, the mesh
    late: HashMap<usize, (usize, Mesh)>,
    /// what the chunks were made of, kept: they are told apart by where they
    /// lie in memory, and that must not be given to something new meanwhile
    held: (Option<Arc<Vec<Arc<super::terrain::Tile>>>>, Vec<Arc<Mesh>>, Vec<Arc<Mesh>>),
    bodies: HashMap<Body, BodyMesh>,
    /// everything standing on the map: where, how large, its colour
    pub items: Vec<(Body, Mat4, [f32; 4])>,
    /// how many of the last of them are only in the hand yet
    pub loose: usize,
    /// what is picked or under the mouse (look.rs: over the built map)
    pub hot: Vec<(Body, Mat4, [f32; 4])>,
    /// where the built map is another one by now; None: it is not shown
    mask: Option<Arc<super::look::Mask>>,
    vp: Mat4,
    eye: Vec3,
    pub drawn: (u32, u64),
    lamp_bufs: Option<[wgpu::Buffer; 3]>,
    /// the lamps of the track the map is based on
    own_lamps: Vec<TrackLight>,
    look_lamps: Vec<TrackLight>,
    put_lamps: Vec<TrackLight>,
    /// all lamps as the track's shader has them, and their grid
    pub lamp_list: Vec<[f32; 16]>,
    pub lamp_head: ([f32; 4], [f32; 2]),
}

/// How many lamps, squares and places in their lists there is room for.
const LAMPS: (usize, usize, usize) = (8192, 1024 * 1024, 512 * 1024);

/// Room for the lamps of a map: they change while it is edited.
pub fn lamp_room(device: &wgpu::Device) -> (wgpu::Buffer, wgpu::Buffer, wgpu::Buffer) {
    let b = |label, size: usize| device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label), size: size as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
    (b("edit lamps", LAMPS.0 * 64), b("edit lamp cells", LAMPS.1 * 8), b("edit lamp index", (LAMPS.2 + super::look::WORDS) * 4))
}

/// The ground kinds' colours (linear) and how grassy each is; the builder
/// paints with the same ones.
pub fn ground_colour(k: u8) -> ([f32; 3], f32) {
    const C: [(u32, f32); 9] = [(0x5d6a37, 1.0), (0x8a8150, 0.8), (0x7c6a54, 0.15), (0x8f887c, 0.0), (0xab976c, 0.0), (0x7b766c, 0.1), (0x505154, 0.0), (0x8f8c84, 0.0), (0x524f33, 0.6)];
    let (c, g) = C[(k as usize).min(8)];
    (rgb(c), g)
}

/// ... and as the editor draws them: measured beside the builder's pictures
/// of them, whose patterns and wear make them another colour on the whole.
pub fn drawn_colour(k: u8) -> ([f32; 3], f32) {
    const F: [[f32; 3]; 9] = [[1.0; 3], [0.64, 0.81, 0.69], [1.05, 1.03, 1.05], [1.27, 1.17, 1.07], [1.25, 1.27, 1.32], [1.22, 1.13, 1.05], [1.65, 1.53, 1.52], [1.18, 1.06, 0.98], [1.12, 1.1, 1.3]];
    let k = k.min(8);
    let (c, _) = ground_colour(k);
    (std::array::from_fn(|i| (c[i] * F[k as usize][i]).min(1.0)), match k { 0 | 1 => 1.0, _ => 0.0 })
}

fn buf(device: &wgpu::Device, label: &str, b: &[u8], usage: wgpu::BufferUsages) -> wgpu::Buffer {
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: b, usage })
}

impl Scene {
    /// The pipelines, from the track's shader with WGSL in it. `layout`: its
    /// frame's; `mat`: a track material's uniform with nothing special in it.
    pub fn make(device: &wgpu::Device, frame: &wgpu::BindGroupLayout, shader: &wgpu::ShaderModule, wrap: &wgpu::Sampler, mat: &wgpu::Buffer,
                format: wgpu::TextureFormat, samples: u32) {
        use wgpu::*;
        let bgl = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
            label: Some("edit"),
            entries: &[
                BindGroupLayoutEntry { binding: 0, visibility: ShaderStages::VERTEX_FRAGMENT, count: None,
                    ty: BindingType::Buffer { ty: BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None } },
                BindGroupLayoutEntry { binding: 1, visibility: ShaderStages::FRAGMENT, count: None, ty: BindingType::Sampler(SamplerBindingType::Filtering) },
            ],
        });
        let group = device.create_bind_group(&BindGroupDescriptor {
            label: Some("edit"), layout: &bgl,
            entries: &[BindGroupEntry { binding: 0, resource: mat.as_entire_binding() }, BindGroupEntry { binding: 1, resource: BindingResource::Sampler(wrap) }],
        });
        let pl = device.create_pipeline_layout(&PipelineLayoutDescriptor { label: Some("edit"), bind_group_layouts: &[frame, &bgl], push_constant_ranges: &[] });
        let vb = [
            VertexBufferLayout { array_stride: std::mem::size_of::<V>() as u64, step_mode: VertexStepMode::Vertex, attributes: &V_ATTRS },
            VertexBufferLayout { array_stride: std::mem::size_of::<Inst>() as u64, step_mode: VertexStepMode::Instance, attributes: &INST_ATTRS },
        ];
        let pipe = |ssr: bool| {
            let mut targets = vec![Some(ColorTargetState { format, blend: None, write_mask: ColorWrites::ALL })];
            if ssr {
                targets.extend(crate::ssr::extra_targets(true));
            }
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some("edit"), layout: Some(&pl),
                vertex: VertexState { module: shader, entry_point: "vs_edit", compilation_options: Default::default(), buffers: &vb },
                fragment: Some(FragmentState { module: shader, entry_point: if ssr { "fs_edit_ssr" } else { "fs_edit" }, compilation_options: Default::default(), targets: &targets }),
                primitive: PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: Some(DepthStencilState { format: TextureFormat::Depth32Float, depth_write_enabled: true, depth_compare: CompareFunction::Less,
                    stencil: Default::default(), bias: Default::default() }),
                multisample: MultisampleState { count: samples, ..Default::default() },
                multiview: None, cache: None,
            })
        };
        let hot_pipe = {
            let mut targets = vec![Some(ColorTargetState { format, blend: Some(BlendState::ALPHA_BLENDING), write_mask: ColorWrites::COLOR })];
            if crate::ssr::active() {
                targets.extend(crate::ssr::extra_targets(false));
            }
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some("edit picked"), layout: Some(&pl),
                vertex: VertexState { module: shader, entry_point: "vs_edit", compilation_options: Default::default(), buffers: &vb },
                fragment: Some(FragmentState { module: shader, entry_point: "fs_edit_hot", compilation_options: Default::default(), targets: &targets }),
                primitive: PrimitiveState { cull_mode: None, ..Default::default() },
                // (a little before the thing it lies on)
                depth_stencil: Some(DepthStencilState { format: TextureFormat::Depth32Float, depth_write_enabled: false, depth_compare: CompareFunction::LessEqual,
                    stencil: Default::default(), bias: DepthBiasState { constant: -16, slope_scale: -1.0, clamp: 0.0 } }),
                multisample: MultisampleState { count: samples, ..Default::default() },
                multiview: None, cache: None,
            })
        };
        let shadow = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("edit shadow"), layout: Some(&pl),
            vertex: VertexState { module: shader, entry_point: "vs_edit", compilation_options: Default::default(), buffers: &vb },
            fragment: Some(FragmentState { module: shader, entry_point: "fs_edit_shadow", compilation_options: Default::default(), targets: &[] }),
            primitive: PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: Some(DepthStencilState { format: TextureFormat::Depth32Float, depth_write_enabled: true, depth_compare: CompareFunction::Less,
                stencil: Default::default(), bias: DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 } }),
            multisample: Default::default(), multiview: None, cache: None,
        });
        let inst = std::array::from_fn(|_| device.create_buffer(&BufferDescriptor {
            label: Some("edit shapes"), size: (MAX_INST * std::mem::size_of::<Inst>()) as u64, usage: BufferUsages::VERTEX | BufferUsages::COPY_DST, mapped_at_creation: false }));
        let lod_ix = LODS.iter().map(|s| {
            let ix = tile_indices(*s);
            (buf(device, "edit ground indices", bytemuck::cast_slice(&ix), BufferUsages::INDEX), ix.len() as u32)
        }).collect();
        let s = Scene {
            pipes: [pipe(crate::ssr::active()), pipe(false)], hot_pipe, shadow, group,
            one: buf(device, "edit one", bytemuck::bytes_of(&Inst::of(&Mat4::IDENTITY, [-1.0, 0.0, 0.0, 0.0])), BufferUsages::VERTEX),
            inst, queue: None, lod_ix, chunks: HashMap::new(), rims: HashMap::new(), far: None, late: HashMap::new(), held: Default::default(), bodies: HashMap::new(), items: Vec::new(), loose: 0, hot: Vec::new(), mask: None, vp: Mat4::IDENTITY, eye: Vec3::ZERO, drawn: (0, 0),
            lamp_bufs: None, own_lamps: Vec::new(), look_lamps: Vec::new(), put_lamps: Vec::new(), lamp_list: Vec::new(), lamp_head: Default::default(),
        };
        *SCENE.lock().unwrap() = Some(s);
    }

    /// Set once by the editor: the shapes seen go up while passes are recorded.
    pub fn set_queue(&mut self, q: Arc<wgpu::Queue>) {
        self.queue = Some(q);
    }

    pub fn lamp_bufs(&mut self, lamps: wgpu::Buffer, cells: wgpu::Buffer, index: wgpu::Buffer, own: Vec<TrackLight>) {
        self.lamp_bufs = Some([lamps, cells, index]);
        self.own_lamps = own;
        self.tell_mask();
        // (into the new buffers with those put down)
        self.set_lamps(self.put_lamps.clone());
    }

    /// The lamps of the look of what a map adds, beside its base's own.
    pub fn look_lamps(&mut self, l: Vec<TrackLight>) {
        self.look_lamps = l;
        self.set_lamps(self.put_lamps.clone());
    }

    /// The built map is shown but for the squares of `m`; None: it is not.
    pub fn set_mask(&mut self, m: Option<Arc<super::look::Mask>>) {
        self.mask = m;
        self.tell_mask();
    }

    fn tell_mask(&self) {
        if let (Some([_, _, index]), Some(q)) = (&self.lamp_bufs, &self.queue) {
            let w = self.mask.as_ref().map_or(vec![0u32; 4], |m| m.words());
            q.write_buffer(index, LAMPS.2 as u64 * 4, bytemuck::cast_slice(&w));
        }
    }

    /// The lamps put down, with the track's own.
    pub fn set_lamps(&mut self, put: Vec<TrackLight>) {
        self.put_lamps = put.clone();
        let (Some([lamps, cells, index]), Some(q)) = (&self.lamp_bufs, &self.queue) else { return };
        // (of the built map those that are as they were, of the editor's the others)
        let m = self.mask.clone();
        let fresh = |l: &TrackLight| m.as_ref().map(|m| m.has(l.pos[0], l.pos[2]));
        // (a track a map is based on has its own, always)
        let none: &[TrackLight] = &[];
        let (base, built) = if super::look::adds() { (&self.own_lamps[..], &self.look_lamps[..]) } else { (none, &self.own_lamps[..]) };
        let all: Vec<TrackLight> = base.iter().copied().chain(built.iter().copied().filter(|l| fresh(l) != Some(true))).chain(put.into_iter().filter(|l| fresh(l) != Some(false))).take(LAMPS.0).collect();
        let Some(mut g) = crate::track::lamp_grid(&all) else {
            (self.lamp_list, self.lamp_head) = Default::default();
            return;
        };
        g.index.truncate(LAMPS.2);
        for c in &mut g.cells {
            c[1] = c[1].min((g.index.len() as u32).saturating_sub(c[0]));
        }
        q.write_buffer(lamps, 0, bytemuck::cast_slice(&g.lamps));
        q.write_buffer(cells, 0, bytemuck::cast_slice(&g.cells));
        q.write_buffer(index, 0, bytemuck::cast_slice(&g.index));
        self.lamp_head = (g.rect, [g.nz as f32, g.lamps.len() as f32]);
        self.lamp_list = g.lamps;
    }

    pub fn body(&mut self, device: &wgpu::Device, b: Body, m: &Mesh) {
        let (lo, hi) = m.bounds();
        let up = |m: &Mesh| (buf(device, "edit body", bytemuck::cast_slice(&m.v), wgpu::BufferUsages::VERTEX), buf(device, "edit body", bytemuck::cast_slice(&m.i), wgpu::BufferUsages::INDEX), m.i.len() as u32);
        let mut lods = vec![up(m)];
        for cells in [9.0, 5.0] {
            let c = m.coarse(cells);
            let last = lods[lods.len() - 1].2;
            if m.i.len() > 300 && !c.i.is_empty() && (c.i.len() as u32) < last * 3 / 4 {
                lods.push(up(&c));
            }
        }
        self.bodies.insert(b, BodyMesh { lods, radius: lo.abs().max(hi.abs()).length() });
    }

    fn mesh_chunk(&mut self, device: &wgpu::Device, k: Key, from: usize, m: &Mesh) -> bool {
        if self.chunks.get(&k).is_some_and(|c| c.from == from) {
            return false;
        }
        if m.i.is_empty() {
            return self.chunks.remove(&k).is_some();
        }
        let (lo, hi) = m.bounds();
        self.chunks.insert(k, Chunk {
            from, v: buf(device, "edit road", bytemuck::cast_slice(&m.v), wgpu::BufferUsages::VERTEX),
            i: Some((buf(device, "edit road", bytemuck::cast_slice(&m.i), wgpu::BufferUsages::INDEX), m.i.len() as u32)), lo, hi,
        });
        true
    }

    /// The map's roads and ground as they are now; true when any changed.
    /// `ahead`: tiles of this very ground made on another thread.
    pub fn sync(&mut self, device: &wgpu::Device, w: &super::world::World, sea: Option<f32>, mut ahead: Tiles) -> bool {
        let mut any = false;
        for (i, m) in w.meshes.iter().enumerate() {
            any |= self.mesh_chunk(device, Key::Road(i), Arc::as_ptr(m) as usize, m);
        }
        for (i, m) in w.junction_meshes.iter().enumerate() {
            any |= self.mesh_chunk(device, Key::Junction(i), Arc::as_ptr(m) as usize, m);
        }
        for (i, m) in w.span_meshes.iter().enumerate() {
            any |= self.mesh_chunk(device, Key::Span(i), Arc::as_ptr(m) as usize, m);
        }
        for (i, m) in w.water_meshes.iter().enumerate() {
            any |= self.mesh_chunk(device, Key::Water(i), Arc::as_ptr(m) as usize, m);
        }
        let nw = w.water_meshes.len();
        let (nr, nj, ns) = (w.meshes.len(), w.junction_meshes.len(), w.span_meshes.len());
        let tiles = w.ground.as_ref().map_or(0, |g| g.tiles.len());
        let n0 = self.chunks.len();
        self.chunks.retain(|k, _| match k {
            Key::Road(i) => *i < nr,
            Key::Junction(i) => *i < nj,
            Key::Span(i) => *i < ns,
            Key::Tile(i) => *i < tiles,
            Key::Water(i) => *i < nw,
            Key::Sea => sea.is_some(),
            Key::Beyond => tiles > 0,
        });
        any |= self.chunks.len() != n0;
        if let (Some(y), Some(g)) = (sea, &w.ground) {
            let from = y.to_bits() as usize + 1;
            if self.chunks.get(&Key::Sea).map_or(true, |c| c.from != from) {
                let mut m = Mesh::default();
                let r = g.size().max_element() * 4.0;
                m.face([Vec3::new(-r, y, -r), Vec3::new(-r, y, r), Vec3::new(r, y, r), Vec3::new(r, y, -r)], rgb(0x2a5a6e), mat::GLASS);
                any |= self.mesh_chunk(device, Key::Sea, from, &m);
            }
        }
        if let Some(g) = &w.ground {
            // (its own ground's edge: a drag in the middle leaves it alone)
            let edge = |t: usize| t % g.tx == 0 || t % g.tx + 1 >= g.tx - 1 || t / g.tx == 0 || t / g.tx + 1 >= g.tz - 1;
            let from = g.tiles.iter().enumerate().filter(|(i, _)| edge(*i)).fold(sea.map_or(1, |s| s.to_bits() as usize), |a, (_, t)| a.rotate_left(9).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ Arc::as_ptr(t) as usize) ^ w.water.as_ref().map_or(0, |w| Arc::as_ptr(w) as usize);
            if self.chunks.get(&Key::Beyond).map_or(true, |c| c.from != from) {
                let far = self.far.take().filter(|f| f.grid == (g.nx, g.nz, g.cell, g.x0, g.z0)).unwrap_or_else(|| Far::new(g));
                any |= self.mesh_chunk(device, Key::Beyond, from, &far.mesh(g, sea, w.water.as_deref()));
                self.far = Some(far);
            }
            // what was put off last time, if it still is what is wanted
            let mut late = std::mem::take(&mut self.late);
            let calm = !ahead.is_empty() || !late.is_empty();
            let mut todo: Vec<(usize, usize, usize)> = Vec::new();
            for tz in 0..g.tz {
                for tx in 0..g.tx {
                    if tx * TILE + 1 >= g.nx || tz * TILE + 1 >= g.nz {
                        continue;
                    }
                    let open = open_in(w, tx, tz);
                    let from = tile_from(g, tx, tz) ^ open.iter().fold(0usize, |a, h| a.rotate_left(5).wrapping_mul(0x100_0193) ^ (h.0 as usize * 131 + h.1 as usize + 7));
                    let k = Key::Tile(tz * g.tx + tx);
                    if self.chunks.get(&k).is_some_and(|c| c.from == from) {
                        continue;
                    }
                    // (a brush next door changes it only if it came to the edge)
                    let now = (Arc::as_ptr(&g.tiles[tz * g.tx + tx]) as usize, rim(g, tx, tz));
                    let as_it_was = self.rims.insert(tz * g.tx + tx, now) == Some(now);
                    // (nor with an opening in it, now or before)
                    if as_it_was && open.is_empty() {
                        if let Some(c) = self.chunks.get_mut(&k).filter(|c| c.i.is_none()) {
                            c.from = from;
                            continue;
                        }
                    }
                    todo.push((tx, tz, from));
                }
            }
            for (tx, tz, from) in &todo {
                let i = tz * g.tx + tx;
                if let Some((_, m)) = late.remove(&i).filter(|l| l.0 == *from && !ahead.contains_key(&i)) {
                    ahead.insert(i, m);
                }
            }
            // (several at once: a wide brush changes a dozen a frame)
            let want: Vec<(usize, usize)> = todo.iter().filter(|t| !ahead.contains_key(&(t.1 * g.tx + t.0))).map(|t| (t.0, t.1)).collect();
            if want.len() > 2 {
                let parts = want.len().div_ceil(4);
                let made: Vec<(usize, Mesh)> = std::thread::scope(|s| {
                    let jobs: Vec<_> = want.chunks(parts).map(|w| s.spawn(move || w.iter().map(|t| (t.1 * g.tx + t.0, tile_mesh(g, t.0, t.1))).collect::<Vec<_>>())).collect();
                    jobs.into_iter().filter_map(|j| j.join().ok()).flatten().collect()
                });
                ahead.extend(made);
            }
            {
                for (n, (tx, tz, from)) in todo.into_iter().enumerate() {
                    let k = Key::Tile(tz * g.tx + tx);
                    let m = ahead.remove(&(tz * g.tx + tx)).unwrap_or_else(|| tile_mesh(g, tx, tz));
                    if calm && n >= 14 && self.chunks.contains_key(&k) {
                        // enough to send for one frame: the rest in the next
                        self.rims.remove(&(tz * g.tx + tx));
                        self.late.insert(tz * g.tx + tx, (from, m));
                        any = true;
                        continue;
                    }
                    let (lo, hi) = m.bounds();
                    let open = open_in(w, tx, tz);
                    if !open.is_empty() {
                        // (a mouth in it: triangles of its own)
                        let i = tile_indices_but(&open);
                        self.chunks.insert(k, Chunk { from, v: buf(device, "edit ground", bytemuck::cast_slice(&m.v), wgpu::BufferUsages::VERTEX), i: Some((buf(device, "edit ground", bytemuck::cast_slice(&i), wgpu::BufferUsages::INDEX), i.len() as u32)), lo, hi });
                        any = true;
                        continue;
                    }
                    // (a tile is always as long: a brush writes into the one there)
                    if let (Some(c), Some(q)) = (self.chunks.get_mut(&k).filter(|c| c.i.is_none()), self.queue.as_ref()) {
                        q.write_buffer(&c.v, 0, bytemuck::cast_slice(&m.v));
                        (c.from, c.lo, c.hi) = (from, lo, hi);
                    } else {
                        self.chunks.insert(k, Chunk { from, v: buf(device, "edit ground", bytemuck::cast_slice(&m.v), wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST), i: None, lo, hi });
                    }
                    any = true;
                }
            }
        }
        if any {
            self.held = (w.ground.as_ref().map(|g| g.tiles.clone()), w.meshes.iter().chain(&w.span_meshes).chain(&w.water_meshes).cloned().collect(), w.junction_meshes.clone());
        }
        any
    }

    /// The view of this frame (track.rs update).
    pub fn view(&mut self, vp: Mat4, eye: Vec3) {
        (self.vp, self.eye) = (vp, eye);
    }

    fn seen(vp: &Mat4, lo: Vec3, hi: Vec3) -> bool {
        // outside one side of the view with every corner: not seen
        let mut out = [0u8; 5];
        for i in 0..8 {
            let p = Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
            let c = *vp * p.extend(1.0);
            for (k, o) in [c.x < -c.w, c.x > c.w, c.y < -c.w, c.y > c.w, c.w < 0.0].into_iter().enumerate() {
                out[k] += o as u8;
            }
        }
        out.iter().all(|n| *n < 8)
    }

    /// `view`: 0 the picture, 1-3 the near, far and middle shadow map, 4-6
    /// mirrors and probe; all but the picture draw what is within `reach`.
    fn draw_in(&mut self, pass: &mut wgpu::RenderPass, view: usize, reach: f32) {
        let Some(queue) = self.queue.clone() else { return };
        pass.set_bind_group(1, &self.group, &[]);
        let (mut draws, mut tris) = (0u32, 0u64);
        // the shapes, one kind after the other
        let mut by: std::collections::BTreeMap<(Body, usize), Vec<Inst>> = Default::default();
        let focal = self.vp.row(1).truncate().length();
        let mut n = 0;
        let mut seen: Vec<(f32, u32)> = Vec::new();
        let loose = self.items.len() - self.loose.min(self.items.len());
        for (i, (b, m, _)) in self.items.iter().enumerate() {
            let Some(mesh) = self.bodies.get(b) else { continue };
            let p = m.w_axis.truncate();
            // (the built map has it)
            if i < loose && self.mask.as_ref().is_some_and(|k| !k.has(p.x, p.z)) && super::look::solid(b) {
                continue;
            }
            let r = mesh.radius * m.x_axis.truncate().length();
            let d = p.distance(self.eye);
            // smaller than about a pixel, or out of sight
            if n >= MAX_INST || (view == 0 && (r * focal < d * 0.0016 || !sphere_seen(&self.vp, p, r))) || (view > 0 && (d - r > reach || r < reach * 0.0015)) {
                continue;
            }
            seen.push((d, i as u32));
            n += 1;
        }
        seen.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        for (d, i) in seen {
            let (b, m, t) = &self.items[i as usize];
            let mesh = &self.bodies[b];
            let share = mesh.radius * m.x_axis.truncate().length() * focal / d.max(0.1);
            let l = FAR.iter().filter(|f| share < **f).count() + (view > 1) as usize;
            by.entry((*b, l.min(mesh.lods.len() - 1))).or_default().push(Inst::of(m, *t));
        }
        let mut all: Vec<Inst> = Vec::with_capacity(n);
        let mut runs = Vec::new();
        for (b, v) in by {
            runs.push((b, all.len() as u32, v.len() as u32));
            all.extend(v);
        }
        if !all.is_empty() {
            queue.write_buffer(&self.inst[view], 0, bytemuck::cast_slice(&all));
            pass.set_vertex_buffer(1, self.inst[view].slice(..));
        }
        for (b, at, n) in runs {
            let (v, i, len) = &self.bodies[&b.0].lods[b.1];
            pass.set_vertex_buffer(0, v.slice(..));
            pass.set_index_buffer(i.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..*len, 0, at..at + n);
            draws += 1;
            tris += *len as u64 / 3 * n as u64;
        }
        // then roads and ground, the near ones first: what lies behind
        // something is not lit for nothing
        pass.set_vertex_buffer(1, self.one.slice(..));
        let mut order: Vec<(f32, &Key, &Chunk)> = self.chunks.iter().map(|(k, c)| (self.eye.clamp(c.lo, c.hi).distance(self.eye) + match k { Key::Road(_) | Key::Junction(_) | Key::Span(_) => 0.0, Key::Sea | Key::Beyond => 1.0e6, _ => 40.0 }, k, c)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, k, c) in order {
            if self.mask.as_ref().is_some_and(|m| !m.touches(c.lo, c.hi)) {
                continue;
            }
            let near = self.eye.clamp(c.lo, c.hi).distance(self.eye);
            if if view == 0 { !Self::seen(&self.vp, c.lo, c.hi) } else { near > reach || (matches!(k, Key::Sea | Key::Water(_) | Key::Beyond) && view < 4) } {
                continue;
            }
            pass.set_vertex_buffer(0, c.v.slice(..));
            let (ix, n) = match &c.i {
                Some((b, n)) => (b, *n),
                None => {
                    let size = (c.hi.x - c.lo.x).max(c.hi.z - c.lo.z).max(1.0);
                    let l = (near / (size * 3.0)).max(1.0).log2() as usize + if view > 1 { 1 } else { 0 };
                    let (b, n) = &self.lod_ix[l.min(LODS.len() - 1)];
                    (b, *n)
                }
            };
            pass.set_index_buffer(ix.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..n, 0, 0..1);
            draws += 1;
            tris += n as u64 / 3;
        }
        if view == 0 {
            self.drawn = (draws, tris);
        }
    }

    /// What is picked, lit up over the thing as it was built.
    fn draw_hot(&self, pass: &mut wgpu::RenderPass) {
        let (Some(_), Some(q)) = (&self.mask, &self.queue) else { return };
        let mut by: std::collections::BTreeMap<Body, Vec<Inst>> = Default::default();
        for (b, at, t) in self.hot.iter().filter(|h| super::look::solid(&h.0)).take(MAX_INST) {
            by.entry(*b).or_default().push(Inst::of(at, *t));
        }
        if by.is_empty() {
            return;
        }
        let all: Vec<Inst> = by.values().flatten().copied().collect();
        q.write_buffer(&self.inst[7], 0, bytemuck::cast_slice(&all));
        pass.set_pipeline(&self.hot_pipe);
        pass.set_bind_group(1, &self.group, &[]);
        pass.set_vertex_buffer(1, self.inst[7].slice(..));
        let mut at = 0;
        for (b, l) in &by {
            let n = l.len() as u32;
            if let Some(mesh) = self.bodies.get(b) {
                let (v, i, len) = &mesh.lods[0];
                pass.set_vertex_buffer(0, v.slice(..));
                pass.set_index_buffer(i.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..*len, 0, at..at + n);
            }
            at += n;
        }
    }

    /// Into the track's own passes (track.rs draw_phase): `view` 0 the main
    /// one, else a mirror's or the reflection probe's.
    pub fn draw(&mut self, pass: &mut wgpu::RenderPass, frame: &wgpu::BindGroup, view: usize) {
        pass.set_pipeline(&self.pipes[(view != 0) as usize]);
        pass.set_bind_group(0, frame, &[]);
        self.draw_in(pass, if view == 0 { 0 } else { 3 + view.min(3) }, 600.0);
        if view == 0 {
            self.draw_hot(pass);
        }
    }

    /// Into a shadow map (track.rs draw_shadow_cutouts): 0 near, 1 far, 2 middle.
    pub fn draw_shadow(&mut self, pass: &mut wgpu::RenderPass, frame: &wgpu::BindGroup, layer: usize) {
        pass.set_pipeline(&self.shadow);
        pass.set_bind_group(0, frame, &[]);
        self.draw_in(pass, layer.min(2) + 1, [420.0, 3000.0, 1100.0][layer.min(2)]);
    }
}

fn sphere_seen(vp: &Mat4, p: Vec3, r: f32) -> bool {
    let (x, y, w) = (vp.row(0), vp.row(1), vp.row(3));
    [w + x, w - x, w + y, w - y, w].iter().all(|pl| pl.dot(p.extend(1.0)) > -r * pl.truncate().length())
}

/// The land past the map's edge, 5 km on: so no map ends in the sky. Where
/// its points are and the hills there, made once for a size of map.
struct Far {
    grid: (usize, usize, f32, f32, f32),
    rim: Vec<(usize, usize)>,
    rings: Vec<f32>,
    /// ring by ring: where, the hills there, and how far it is fields
    at: Vec<(Vec2, f32, f32)>,
}

impl Far {
    fn new(g: &Terrain) -> Far {
        let step = (((g.nx.max(g.nz) - 1) as f32 / 160.0).ceil() as usize).max(1);
        let mut rim: Vec<(usize, usize)> = Vec::new();
        let (a, b) = (g.nx - 1, g.nz - 1);
        rim.extend((0..a).step_by(step).map(|i| (i, 0)));
        rim.extend((0..b).step_by(step).map(|j| (a, j)));
        rim.extend((0..a).step_by(step).map(|i| (a - i, b)));
        rim.extend((0..b).step_by(step).map(|j| (0, b - j)));
        // close together near the map, never so far apart that a hill falls
        // between two (the horizon stood in steps)
        let mut rings = vec![0.0f32];
        while rings[rings.len() - 1] < 5000.0 {
            let r = rings[rings.len() - 1];
            rings.push(r + (r * 0.16).clamp(14.0, 170.0));
        }
        let mid = g.world(0, 0) + g.size() * 0.5;
        let smooth = |a: f32, b: f32, x: f32| { let t = ((x - a) / (b - a)).clamp(0.0, 1.0); t * t * (3.0 - 2.0 * t) };
        let mut at = Vec::with_capacity(rings.len() * rim.len());
        for r in &rings {
            for (x, z) in &rim {
                let p = g.world(*x, *z);
                let q = p + (p - mid).normalize_or_zero() * *r;
                let near = super::terrain::hills(q.x, q.y, 900.0, if *r < 1500.0 { 4 } else { 2 }, 77) * 30.0;
                let wide = super::terrain::hills(q.x, q.y, 3100.0, 2, 78) * 75.0 * smooth(300.0, 3000.0, *r);
                at.push((q, near + wide + r * 0.006, smooth(0.0, 0.25, super::terrain::hills(q.x, q.y, 420.0, 3, 79))));
            }
        }
        Far { grid: (g.nx, g.nz, g.cell, g.x0, g.z0), rim, rings, at }
    }

    fn mesh(&self, g: &Terrain, sea: Option<f32>, water: Option<&super::water::Water>) -> Mesh {
        let n = self.rim.len();
        let edge: Vec<f32> = self.rim.iter().map(|(i, j)| g.h(*i, *j)).collect();
        let mean = edge.iter().sum::<f32>() / n as f32;
        let mut m = Mesh { v: Vec::with_capacity(self.at.len() + self.rings.len()), i: Vec::with_capacity(self.at.len() * 6) };
        let height = |k: usize, i: usize| {
            // (a river runs on between its banks)
            let run = water.filter(|_| sea.is_none()).and_then(|w| { let p = g.world(self.rim[i].0, self.rim[i].1); w.open(p.x, p.y) });
            if let Some(l) = run.filter(|_| k > 0) {
                let h = super::water::hills_beyond(self.rings[k]);
                return edge[i].min(l - 1.0) * (1.0 - h) + (mean + self.at[k * n + i].1).max(l + 2.0) * h;
            }
            let t = (self.rings[k] / 700.0).min(1.0);
            let far = match sea { Some(s) => mean.min(s - 6.0), None => mean + self.at[k * n + i].1 };
            edge[i] + (far - edge[i]) * t * t * (3.0 - 2.0 * t)
        };
        let at = |k: usize, i: usize| { let i = i % n; let q = self.at[k * n + i].0; Vec3::new(q.x, height(k, i), q.y) };
        let field = [drawn_colour(0), drawn_colour(1)];
        for k in 0..self.rings.len() {
            // the edge's own ground goes over into meadows and fields
            let own = 1.0 - (self.rings[k] / 160.0).min(1.0);
            for i in 0..=n {
                let p = at(k, i);
                let e = at(k, i + 1) - at(k, i + n - 1);
                let o = at((k + 1).min(self.rings.len() - 1), i) - at(k.saturating_sub(1), i);
                let nn = e.cross(o).normalize_or(Vec3::Y);
                let (x, z) = self.rim[i % n];
                let (c, grass) = if sea.is_some() { drawn_colour(4) } else {
                    let (a, f) = (drawn_colour(g.kind(x, z)), self.at[k * n + i % n].2);
                    let far = std::array::from_fn::<f32, 3, _>(|q| field[0].0[q] + (field[1].0[q] - field[0].0[q]) * f);
                    (std::array::from_fn(|q| far[q] + (a.0[q] - far[q]) * own), field[0].1 + (a.1 - field[0].1) * own)
                };
                m.push(p, if nn.y < 0.0 { -nn } else { nn }, c, mat::GROUND, [grass, 0.0], [0.0; 2]);
                if k > 0 && i > 0 {
                    let q = ((k * (n + 1)) + i) as u32;
                    m.quad(q - 1, q - (n as u32 + 2), q - (n as u32 + 1), q);
                }
            }
        }
        m
    }
}

/// Meshes of the ground's tiles by their number.
pub type Tiles = HashMap<usize, Mesh>;

/// What a tile is made of: itself and the points along its neighbours.
fn tile_from(g: &Terrain, tx: usize, tz: usize) -> usize {
    let ptr = |x: i64, z: i64| if x < 0 || z < 0 || x >= g.tx as i64 || z >= g.tz as i64 { 0 } else { Arc::as_ptr(&g.tiles[z as usize * g.tx + x as usize]) as usize };
    let mut from = 0usize;
    for dz in -1..=1i64 {
        for dx in -1..=1i64 {
            from = from.rotate_left(7).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ ptr(tx as i64 + dx, tz as i64 + dz);
        }
    }
    from
}

/// The tiles of `g` that are others than in `was`, made beside the window.
pub fn tiles_ahead(was: Option<&Terrain>, g: &Terrain) -> Tiles {
    let was = was.filter(|w| (w.tx, w.tz, w.nx, w.nz) == (g.tx, g.tz, g.nx, g.nz));
    let mut out = Tiles::new();
    let Some(was) = was else { return out };
    for tz in 0..g.tz {
        for tx in 0..g.tx {
            let i = tz * g.tx + tx;
            if tx * TILE + 1 >= g.nx || tz * TILE + 1 >= g.nz || tile_from(was, tx, tz) == tile_from(g, tx, tz) {
                continue;
            }
            if !Arc::ptr_eq(&was.tiles[i], &g.tiles[i]) || rim(was, tx, tz) != rim(g, tx, tz) {
                out.insert(i, tile_mesh(g, tx, tz));
            }
        }
    }
    out
}

/// The points round a tile that are not its own but shape its edge.
fn rim(g: &Terrain, tx: usize, tz: usize) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let mut put = |i: usize, j: usize| {
        let (i, j) = (i.min(g.nx - 1), j.min(g.nz - 1));
        (g.h(i, j).to_bits(), g.kind(i, j)).hash(&mut h);
    };
    let (i0, j0) = (tx * TILE, tz * TILE);
    for k in 0..TILE + 3 {
        let (i, j) = ((i0 + k).saturating_sub(1), (j0 + k).saturating_sub(1));
        put(i, j0.saturating_sub(1));
        put(i0.saturating_sub(1), j);
        for o in 0..2 {
            put(i, j0 + TILE + o);
            put(i0 + TILE + o, j);
        }
    }
    h.finish()
}

/// One tile's points: 65 x 65, and a skirt round it that hides the cracks
/// between two steps of detail.
fn tile_mesh(g: &Terrain, tx: usize, tz: usize) -> Mesh {
    let mut m = Mesh { v: Vec::with_capacity((TILE + 1) * (TILE + 5)), i: Vec::new() };
    let (i0, j0) = (tx * TILE, tz * TILE);
    // the heights with one more all round, for the normals
    const W: usize = TILE + 3;
    let mut hs = vec![0.0f32; W * W];
    for b in 0..W {
        let j = (j0 + b).saturating_sub(1).min(g.nz - 1);
        for a in 0..W {
            hs[b * W + a] = g.h((i0 + a).saturating_sub(1).min(g.nx - 1), j);
        }
    }
    let colours: [([f32; 3], f32); 9] = std::array::from_fn(|k| drawn_colour(k as u8));
    let (ni, nj) = ((g.nx - 1 - i0).min(TILE), (g.nz - 1 - j0).min(TILE));
    let mut point = |i: usize, j: usize, down: f32| {
        let (i, j) = (i.min(ni), j.min(nj));
        let k = (j + 1) * W + i + 1;
        let n = Vec3::new(hs[k - 1] - hs[k + 1], 2.0 * g.cell, hs[k - W] - hs[k + W]).normalize();
        let (c, grass) = colours[(g.kind(i0 + i, j0 + j) as usize).min(8)];
        let p = g.world(i0 + i, j0 + j);
        m.push(Vec3::new(p.x, hs[k] - down, p.y), n, c, mat::GROUND, [grass, 0.0], [0.0; 2]);
    };
    for j in 0..=TILE {
        for i in 0..=TILE {
            point(i, j, 0.0);
        }
    }
    let down = g.cell * 1.5;
    for k in 0..=TILE {
        point(k, 0, down);
    }
    for k in 0..=TILE {
        point(k, TILE, down);
    }
    for k in 0..=TILE {
        point(0, k, down);
    }
    for k in 0..=TILE {
        point(TILE, k, down);
    }
    m
}

/// The open squares of a tile and of the squares round it, counted from its
/// corner.
fn open_in(w: &super::world::World, tx: usize, tz: usize) -> Vec<(i32, i32)> {
    if w.holes.is_empty() {
        return Vec::new();
    }
    let (i0, j0) = ((tx * TILE) as i32, (tz * TILE) as i32);
    let near = -1..TILE as i32 + 1;
    let mut v: Vec<(i32, i32)> = w.holes.iter().map(|h| (h.0 as i32 - i0, h.1 as i32 - j0)).filter(|h| near.contains(&h.0) && near.contains(&h.1)).collect();
    v.sort_unstable();
    v
}

/// The triangles of a tile without some of its squares.
fn tile_indices_but(open: &[(i32, i32)]) -> Vec<u32> {
    let all = tile_indices(1);
    let squares = TILE * TILE * 6;
    let mut v = Vec::with_capacity(all.len());
    for (k, t) in all[..squares].chunks_exact(6).enumerate() {
        if open.binary_search(&((k % TILE) as i32, (k / TILE) as i32)).is_err() {
            v.extend(t);
        }
    }
    // (nor the skirt beside one, on whichever side of the edge it is)
    let is = |i: i32, j: i32| open.binary_search(&(i, j)).is_ok();
    for (n, t) in all[squares..].chunks_exact(6).enumerate() {
        let (edge, k, along) = (if n < 2 * TILE { 0 } else { TILE as i32 }, (n / 2 % TILE) as i32, n % 2 == 0);
        let hidden = if along { is(k, edge) || is(k, edge - 1) } else { is(edge, k) || is(edge - 1, k) };
        if !hidden {
            v.extend(t);
        }
    }
    v
}

/// The triangles of a tile taking every `s`-th point.
fn tile_indices(s: usize) -> Vec<u32> {
    let n = TILE + 1;
    let at = |i: usize, j: usize| (j * n + i) as u32;
    let mut v = Vec::new();
    for j in (0..TILE).step_by(s) {
        for i in (0..TILE).step_by(s) {
            // (the diagonal Terrain::sample goes by)
            v.extend([at(i, j), at(i + s, j + s), at(i + s, j), at(i, j), at(i, j + s), at(i + s, j + s)]);
        }
    }
    let skirt = (n * n) as u32;
    for (side, edge) in [(0u32, 0usize), (1, TILE)] {
        for k in (0..TILE).step_by(s) {
            let (a, b) = (at(k, edge), at(k + s, edge));
            let q = skirt + side * n as u32 + k as u32;
            v.extend([a, b, q, b, q + s as u32, q]);
            let (a, b) = (at(edge, k), at(edge, k + s));
            let q = skirt + (2 + side) * n as u32 + k as u32;
            v.extend([a, b, q, b, q + s as u32, q]);
        }
    }
    v
}

// ---------------------------------------------------------------- overlay --

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Line {
    a: [f32; 3],
    b: [f32; 3],
    c: [f32; 4],
    k: [f32; 2],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Fill {
    a: [f32; 3],
    c: [f32; 4],
    k: [f32; 2],
}

/// Lines and areas in the world, gathered anew each frame.
#[derive(Default)]
pub struct Draw3 {
    lines: Vec<Line>,
    fills: Vec<Fill>,
    /// how much shows through what stands before it (0..1)
    pub through: f32,
}

impl Draw3 {
    pub fn clear(&mut self) {
        self.lines.clear();
        self.fills.clear();
        self.through = 0.25;
    }

    /// `w`: pixels.
    pub fn line(&mut self, a: Vec3, b: Vec3, w: f32, c: [f32; 4]) {
        self.lines.push(Line { a: a.to_array(), b: b.to_array(), c, k: [w, self.through] });
    }

    pub fn path(&mut self, p: &[Vec3], closed: bool, w: f32, c: [f32; 4]) {
        p.windows(2).for_each(|x| self.line(x[0], x[1], w, c));
        if closed && p.len() > 2 {
            self.line(p[p.len() - 1], p[0], w, c);
        }
    }

    pub fn tri(&mut self, p: [Vec3; 3], c: [f32; 4]) {
        for a in p {
            self.fills.push(Fill { a: a.to_array(), c, k: [0.0, self.through] });
        }
    }

    pub fn quad(&mut self, p: [Vec3; 4], c: [f32; 4]) {
        self.tri([p[0], p[1], p[2]], c);
        self.tri([p[0], p[2], p[3]], c);
    }

    /// An outline filled (any shape that does not cross itself).
    pub fn area(&mut self, p: &[Vec3], c: [f32; 4]) {
        for t in triangles(p) {
            self.tri(t.map(|i| p[i]), c);
        }
    }

    pub fn ring(&mut self, at: Vec3, x: Vec3, y: Vec3, r: f32, w: f32, c: [f32; 4]) {
        let p: Vec<Vec3> = (0..48).map(|i| { let (s, k) = (i as f32 / 48.0 * std::f32::consts::TAU).sin_cos(); at + (x * k + y * s) * r }).collect();
        self.path(&p, true, w, c);
    }

    /// A round head on an arrow, standing in the world.
    pub fn cone(&mut self, at: Vec3, dir: Vec3, r: f32, len: f32, c: [f32; 4]) {
        let u = dir.any_orthonormal_vector();
        let v = dir.cross(u);
        let q = |i: i32| { let (s, k) = (i as f32 / 12.0 * std::f32::consts::TAU).sin_cos(); at + (u * k + v * s) * r };
        for i in 0..12 {
            self.tri([q(i), q(i + 1), at + dir * len], c);
            self.tri([q(i + 1), q(i), at], [c[0] * 0.7, c[1] * 0.7, c[2] * 0.7, c[3]]);
        }
    }
}

/// An outline cut into triangles (ears, seen from above).
pub fn triangles(p: &[Vec3]) -> Vec<[usize; 3]> {
    let cross = |a: Vec3, b: Vec3, c: Vec3| (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
    let turn: f32 = (0..p.len()).map(|i| { let (a, b) = (p[i], p[(i + 1) % p.len()]); a.x * b.z - b.x * a.z }).sum();
    let s = turn.signum();
    let mut ix: Vec<usize> = (0..p.len()).collect();
    let mut out = Vec::new();
    while ix.len() > 3 {
        let n = ix.len();
        let ear = (0..n).find(|&i| {
            let (a, b, c) = (p[ix[(i + n - 1) % n]], p[ix[i]], p[ix[(i + 1) % n]]);
            cross(a, b, c) * s > 1e-6 && !ix.iter().any(|&k| {
                let q = p[k];
                q != a && q != b && q != c && cross(a, b, q) * s >= 0.0 && cross(b, c, q) * s >= 0.0 && cross(c, a, q) * s >= 0.0
            })
        });
        // (an outline crossing itself: whatever is left)
        let i = ear.unwrap_or(0);
        out.push([ix[(i + n - 1) % n], ix[i], ix[(i + 1) % n]]);
        ix.remove(i);
    }
    if ix.len() == 3 {
        out.push([ix[0], ix[1], ix[2]]);
    }
    out
}

pub struct Overlay {
    line: wgpu::RenderPipeline,
    fill: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
    u: wgpu::Buffer,
    lines: wgpu::Buffer,
    fills: wgpu::Buffer,
    /// stands in where there is no depth to test
    none: wgpu::TextureView,
}

impl Overlay {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Overlay {
        use wgpu::*;
        let shader = device.create_shader_module(ShaderModuleDescriptor { label: Some("edit overlay"), source: ShaderSource::Wgsl(include_str!("overlay.wgsl").into()) });
        let bgl = device.create_bind_group_layout(&BindGroupLayoutDescriptor {
            label: Some("edit overlay"),
            entries: &[
                BindGroupLayoutEntry { binding: 0, visibility: ShaderStages::VERTEX_FRAGMENT, count: None,
                    ty: BindingType::Buffer { ty: BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None } },
                BindGroupLayoutEntry { binding: 1, visibility: ShaderStages::FRAGMENT, count: None,
                    ty: BindingType::Texture { sample_type: TextureSampleType::Depth, view_dimension: TextureViewDimension::D2, multisampled: false } },
            ],
        });
        let pl = device.create_pipeline_layout(&PipelineLayoutDescriptor { label: Some("edit overlay"), bind_group_layouts: &[&bgl], push_constant_ranges: &[] });
        let pipe = |vs: &str, stride: usize, step: VertexStepMode, attrs: &[VertexAttribute]| device.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some("edit overlay"), layout: Some(&pl),
            vertex: VertexState { module: &shader, entry_point: vs, compilation_options: Default::default(),
                buffers: &[VertexBufferLayout { array_stride: stride as u64, step_mode: step, attributes: attrs }] },
            fragment: Some(FragmentState { module: &shader, entry_point: "fs", compilation_options: Default::default(),
                targets: &[Some(ColorTargetState { format, blend: Some(BlendState::ALPHA_BLENDING), write_mask: ColorWrites::ALL })] }),
            primitive: PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: None, multisample: Default::default(), multiview: None, cache: None,
        });
        let line = pipe("vs_line", std::mem::size_of::<Line>(), VertexStepMode::Instance, &vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x4, 3 => Float32x2]);
        let fill = pipe("vs_fill", std::mem::size_of::<Fill>(), VertexStepMode::Vertex, &vertex_attr_array![0 => Float32x3, 1 => Float32x4, 2 => Float32x2]);
        let b = |size: usize, usage: BufferUsages| device.create_buffer(&BufferDescriptor { label: Some("edit overlay"), size: size as u64, usage: usage | BufferUsages::COPY_DST, mapped_at_creation: false });
        let none = device.create_texture(&TextureDescriptor {
            label: Some("edit no depth"), size: Extent3d { width: 1, height: 1, depth_or_array_layers: 1 }, mip_level_count: 1, sample_count: 1,
            dimension: TextureDimension::D2, format: TextureFormat::Depth32Float, usage: TextureUsages::TEXTURE_BINDING | TextureUsages::RENDER_ATTACHMENT, view_formats: &[],
        }).create_view(&Default::default());
        Overlay { line, fill, bgl, u: b(80, BufferUsages::UNIFORM), lines: b(1 << 16, BufferUsages::VERTEX), fills: b(1 << 16, BufferUsages::VERTEX), none }
    }

    /// Over `view` (`size` pixels). `depth`: the scene's, single-sampled.
    #[allow(clippy::too_many_arguments)]
    pub fn draw(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, view: &wgpu::TextureView,
                depth: Option<&wgpu::TextureView>, vp: Mat4, near: f32, size: (u32, u32), d: &Draw3) {
        if d.lines.is_empty() && d.fills.is_empty() {
            return;
        }
        let mut u = vp.to_cols_array().to_vec();
        u.extend([size.0 as f32, size.1 as f32, near, if depth.is_some() { 1.0 } else { 0.0 }]);
        queue.write_buffer(&self.u, 0, bytemuck::cast_slice(&u));
        for (b, data) in [(&mut self.lines, bytemuck::cast_slice::<_, u8>(&d.lines)), (&mut self.fills, bytemuck::cast_slice(&d.fills))] {
            if data.len() as u64 > b.size() {
                *b = buf(device, "edit overlay", &vec![0u8; data.len().next_power_of_two()], wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST);
            }
            if !data.is_empty() {
                queue.write_buffer(b, 0, data);
            }
        }
        let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("edit overlay"), layout: &self.bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: self.u.as_entire_binding() },
                       wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(depth.unwrap_or(&self.none)) }],
        });
        let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("edit overlay"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment { view, resolve_target: None, ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store } })],
            ..Default::default()
        });
        pass.set_bind_group(0, &bg, &[]);
        if !d.fills.is_empty() {
            pass.set_pipeline(&self.fill);
            pass.set_vertex_buffer(0, self.fills.slice(..));
            pass.draw(0..d.fills.len() as u32, 0..1);
        }
        if !d.lines.is_empty() {
            pass.set_pipeline(&self.line);
            pass.set_vertex_buffer(0, self.lines.slice(..));
            pass.draw(0..6, 0..d.lines.len() as u32);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(src: &str) {
        let m = wgpu::naga::front::wgsl::parse_str(src).unwrap_or_else(|e| panic!("{}", e.emit_to_string(src)));
        wgpu::naga::valid::Validator::new(wgpu::naga::valid::ValidationFlags::all(), wgpu::naga::valid::Capabilities::all())
            .validate(&m).unwrap_or_else(|e| panic!("{}", e.emit_to_string(src)));
    }

    #[test]
    fn the_shaders_are_valid() {
        check(include_str!("overlay.wgsl"));
        let t = include_str!("../track.wgsl").replace("\r\n", "\n");
        // (its two places in the track's shader are still there)
        assert!(t.matches(LIES.0).count() == 1 && t.matches(CUTS.0).count() == 1);
        let t = shader(&t).replace("MV_DEPTH", "texture_depth_2d");
        check(&crate::taa::with_mip_bias_expr(&crate::clouds::track_source(&t), "lod_bias()"));
    }

    #[test]
    fn outlines_are_filled_whole() {
        let p: Vec<Vec3> = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (6.0, 10.0), (6.0, 4.0), (4.0, 4.0), (4.0, 10.0), (0.0, 10.0)].iter().map(|q| Vec3::new(q.0, 0.0, q.1)).collect();
        for q in [p.clone(), p.iter().rev().copied().collect::<Vec<_>>()] {
            let t = triangles(&q);
            assert_eq!(t.len(), 6);
            let a: f32 = t.iter().map(|t| (q[t[1]] - q[t[0]]).cross(q[t[2]] - q[t[0]]).length() * 0.5).sum();
            assert!((a - super::super::things::area(&q)).abs() < 1e-3, "{a}");
        }
    }

    #[test]
    fn a_tile_has_no_holes() {
        for s in LODS {
            let ix = tile_indices(s);
            assert!(ix.iter().all(|i| (*i as usize) < (TILE + 1) * (TILE + 5)));
            assert_eq!(ix.len(), (TILE / s) * (TILE / s) * 6 + TILE / s * 24);
        }
    }
}
