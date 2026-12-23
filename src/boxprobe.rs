//! The track's local reflection probes: a box (a pit garage, a tunnel, the
//! space under a grandstand) with a cubemap of what it looks like inside.
//! Inside the box the cubemap is a surface's whole ambient light, diffuse
//! and reflection, in place of the irradiance volume's and the sky's: a
//! garage is dark and lit by its lamps, not blue.
//!
//! In the scene: `Reflection Probe` entities, ReflectionProbeActorData (actor
//! f118) = { f1 texture, f2.f1 { f1 importance, f2 intensity, f3 edgeBlend,
//! f5 is_not_box } }; the entity's transform takes a [-1, 1] cube to the box.
//! The cubemaps are shipped (reflection_captures/rc_*, one per track for most:
//! all 15 of Imola's garages share theirs), nothing is baked at load: the
//! file's bytes are what a frame capture binds.
//!
//! The shader (0392e150, track.wgsl `box_probe`), per probe in order:
//!   l = the point in the probe's box; outside [-1, 1]: skip
//!   w = saturate(importance - max|l| ^ edgeBlend)
//!   reflection: cube(point where the ray leaves the box - centre), level
//!               6 r (2 - r); diffuse: cube(normal), level 5
//!   both x intensity x box_reflection_probe_intensity_by_sun_elevation
//!   (1 by day, about a hundredth and warm at night), blended over the last
//!   by w
//! ⚠ Not read: probes that are not boxes; the game gives them a weight of
//! 0.001, which shows only where there is no irradiance volume.

use crate::load::{euler_rot, Cube};

/// The size all cubemaps are kept at, and its levels (down to 8 px).
const SIZE: u32 = 256;
const LEVELS: u32 = 6;
/// Different cubemaps per track (the most any track has is 7).
const MAX_CUBES: usize = 8;

#[derive(Clone, Debug)]
pub struct BoxProbe {
    pub pos: [f32; 3],
    /// scene euler, degrees
    pub rot: [f32; 3],
    /// half the box's size
    pub half: [f32; 3],
    pub importance: f32,
    pub intensity: f32,
    pub edge: f32,
    /// index into BoxProbes::cubes
    pub cube: usize,
}

#[derive(Default)]
pub struct BoxProbes {
    pub probes: Vec<BoxProbe>,
    pub cubes: Vec<Cube>,
}

/// A probe as the shader reads it (track.wgsl BoxProbe).
#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Gpu {
    /// world to box: xyz row, w offset
    pub rows: [[f32; 4]; 3],
    /// xyz centre, w intensity
    pub centre: [f32; 4],
    /// x cube layer, y levels dropped from the file's, z edgeBlend, w importance
    pub k: [f32; 4],
}

impl BoxProbe {
    pub fn gpu(&self, size: u32) -> Gpu {
        let e = euler_rot(self.rot);
        let rows = std::array::from_fn(|i| {
            let r: [f32; 3] = std::array::from_fn(|j| e[i][j] / self.half[i].max(1e-3));
            [r[0], r[1], r[2], -(r[0] * self.pos[0] + r[1] * self.pos[1] + r[2] * self.pos[2])]
        });
        Gpu {
            rows,
            centre: [self.pos[0], self.pos[1], self.pos[2], self.intensity],
            k: [self.cube as f32, (size as f32 / SIZE as f32).log2(), self.edge, self.importance],
        }
    }

    /// The box's corners' bounds in the world.
    fn bounds(&self) -> ([f32; 3], [f32; 3]) {
        let e = euler_rot(self.rot);
        let r: [f32; 3] = std::array::from_fn(|j| (0..3).map(|i| (e[i][j] * self.half[i]).abs()).sum());
        (std::array::from_fn(|j| self.pos[j] - r[j]), std::array::from_fn(|j| self.pos[j] + r[j]))
    }
}

/// How far to lift a track's light data given how far the road is above it at
/// many points: the median, rounded to the 100 m Spa is off by; 0 when it is
/// about right.
pub fn datum(mut off: Vec<f32>) -> f32 {
    if off.is_empty() {
        return 0.0;
    }
    off.sort_by(f32::total_cmp);
    (off[off.len() / 2] / 100.0).round() * 100.0
}

/// Bounds of all boxes (lo > hi: none).
pub fn bounds(p: &[BoxProbe]) -> ([f32; 3], [f32; 3]) {
    p.iter().map(BoxProbe::bounds).fold(([1.0; 3], [-1.0; 3]), |a, b| {
        if a.0[0] > a.1[0] {
            return b;
        }
        (std::array::from_fn(|j| a.0[j].min(b.0[j])), std::array::from_fn(|j| a.1[j].max(b.1[j])))
    })
}

/// One half-float RGBA texel as R11G11B10F (its channels' exponents are the
/// half float's, the mantissas cut to 6, 6 and 5 bits).
fn rg11b10(c: [u16; 3]) -> u32 {
    let u = |h: u16, drop: u32, max: u32| {
        if h & 0x8000 != 0 { 0 } else { (((h as u32) + (1 << (drop - 1))) >> drop).min(max) }
    };
    u(c[0], 4, 0x7bf) | u(c[1], 4, 0x7bf) << 11 | u(c[2], 5, 0x3df) << 22
}

/// The six faces' levels from SIZE down, faces outer, as R11G11B10F.
/// A smaller file's top level is repeated.
fn layer(c: &Cube) -> Option<Vec<u32>> {
    let face: usize = c.levels.iter().map(|l| l.1).sum();
    let mut out = Vec::new();
    for f in 0..6 {
        for m in 0..LEVELS {
            let size = SIZE >> m;
            let i = c.levels.iter().position(|l| l.0 == size).unwrap_or(0);
            let (from, bytes) = c.levels[i];
            let at = f * face + c.levels[..i].iter().map(|l| l.1).sum::<usize>();
            let d = c.data.get(at..at + bytes)?;
            let px: Vec<u32> = match bytes / (from * from) as usize {
                4 => d.chunks_exact(4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).collect(),
                8 => d.chunks_exact(8).map(|b| rg11b10(std::array::from_fn(|k| u16::from_le_bytes([b[k * 2], b[k * 2 + 1]])))).collect(),
                _ => return None,
            };
            for y in 0..size {
                for x in 0..size {
                    out.push(px[((y * from / size) * from + x * from / size) as usize]);
                }
            }
        }
    }
    Some(out)
}

impl BoxProbes {
    /// One entity's probe; `load` reads a cubemap by its path without the
    /// extension.
    pub fn add(&mut self, mut p: BoxProbe, stem: &str, names: &mut Vec<String>, load: &mut dyn FnMut(&str) -> Option<Cube>) {
        p.cube = match names.iter().position(|n| n == stem) {
            Some(i) => i,
            None => {
                if self.cubes.len() >= MAX_CUBES {
                    return;
                }
                let Some(c) = load(stem) else { return };
                names.push(stem.into());
                self.cubes.push(c);
                self.cubes.len() - 1
            }
        };
        self.probes.push(p);
    }

    /// The cube array and the probes' buffer (stand-ins without any).
    pub fn upload(this: Option<&BoxProbes>, device: &wgpu::Device, queue: &wgpu::Queue) -> (wgpu::TextureView, wgpu::Buffer, Vec<BoxProbe>) {
        use wgpu::util::DeviceExt;
        let layers: Vec<Vec<u32>> = this.map(|b| b.cubes.iter().map(|c| layer(c).unwrap_or_default()).collect()).unwrap_or_default();
        let probes: Vec<BoxProbe> = this.map(|b| b.probes.iter().filter(|p| !layers[p.cube].is_empty()).cloned().collect()).unwrap_or_default();
        let empty = probes.is_empty();
        let full: usize = (0..LEVELS).map(|m| ((SIZE >> m) * (SIZE >> m)) as usize).sum::<usize>() * 6;
        let (size, mips, n) = if empty { (1, 1, 1) } else { (SIZE, LEVELS, layers.len() as u32) };
        let texels: Vec<u32> = if empty { vec![0; 6] } else {
            layers.into_iter().flat_map(|l| if l.is_empty() { vec![0; full] } else { l }).collect()
        };
        let tex = device.create_texture_with_data(
            queue,
            &wgpu::TextureDescriptor {
                label: Some("local reflection probes"),
                size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 6 * n },
                mip_level_count: mips,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rg11b10Float,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                view_formats: &[],
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            bytemuck::cast_slice(&texels),
        );
        let view = tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::CubeArray), ..Default::default() });
        let mut rows: Vec<Gpu> = probes.iter().map(|p| p.gpu(this.unwrap().cubes[p.cube].size)).collect();
        if rows.is_empty() {
            rows.push(bytemuck::Zeroable::zeroed());
        }
        let buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("local reflection probe boxes"),
            contents: bytemuck::cast_slice(&rows),
            usage: wgpu::BufferUsages::STORAGE,
        });
        (view, buf, probes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn garage() -> BoxProbe {
        BoxProbe { pos: [165.996, 17.712, -418.407], rot: [0.0, 1.35, 0.0], half: [7.09, 1.7, 8.05], importance: 1.0, intensity: 1.0, edge: 50.0, cube: 0 }
    }

    /// Two points of Imola's garage in a frame capture: their place in the
    /// box, traced in the game's shader.
    #[test]
    fn a_point_in_its_box() {
        let g = garage().gpu(512);
        let cam = [166.39125f32, 17.68981, -402.42];
        for (p, want) in [([-4.582f32, 0.2468, -19.2], [-0.5797f32, 0.1323, -0.4113]), ([-2.925, -1.411, -12.57], [-0.3681, -0.8432, 0.4175])] {
            for i in 0..3 {
                let r = g.rows[i];
                let l = (0..3).map(|j| r[j] as f64 * (p[j] + cam[j]) as f64).sum::<f64>() as f32 + r[3];
                assert!((l - want[i]).abs() < 2e-3, "{l} for {}", want[i]);
            }
        }
        assert_eq!(g.k, [0.0, 1.0, 50.0, 1.0]);
        let (lo, hi) = bounds(&[garage()]);
        assert!(lo[0] < 158.9 && hi[2] > -410.4 && hi[1] - lo[1] < 3.41, "{lo:?} {hi:?}");
        assert!(bounds(&[]).0[0] > bounds(&[]).1[0]);
    }

    #[test]
    fn light_data_far_below_the_road_is_lifted() {
        assert_eq!(datum(vec![98.1, 101.0, 96.4]), 100.0);
        assert_eq!(datum(vec![-3.0, 4.0, 22.0]), 0.0);
        assert_eq!(datum(vec![]), 0.0);
    }

    #[test]
    fn half_floats_to_eleven_bits() {
        // 1.0, 0.5, 2.0; negative goes to 0
        assert_eq!(rg11b10([0x3c00, 0x3800, 0x4000]), 0x3c0 | 0x380 << 11 | 0x200 << 22);
        assert_eq!(rg11b10([0xbc00, 0, 0]), 0);
    }
}
