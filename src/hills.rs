//! The free roam map's hills in the way of a low sun.
//!
//! The shadow maps are boxes round the camera: the near one ends 800 m
//! towards the sun, and drawing the terrain into all of them for a hill two
//! kilometres off would cost more than the woods on it. The ground is a
//! heightfield and the sun hardly moves, so instead a thread works out, for
//! every 32 m of the 8 km round the camera, the height from which the sun is
//! clear of the hills. A pixel compares its own height with that: one look,
//! the same near and far, and soft at the edge.
//! EVOVIEW_HILLS=0: without.

use glam::Vec3;
use std::sync::{mpsc, Arc, Mutex};

/// Cells a side, and their size, m.
const N: i32 = 256;
const CELL: f32 = 32.0;
/// Cells looked at towards the sun: 6 km.
const REACH: i32 = 192;
/// The heights' level: 0.5 m x 2^6.
const LEVEL: usize = 6;

/// (first cell's x and z, `N` x `N` heights)
type Grid = ([i32; 2], Vec<f32>);

/// The height from which the sun (its direction `sun`) is clear, for each
/// cell. `h`: ground heights, `w` a row, from `REACH` cells before the first.
fn clear_from(h: &[f32], w: i32, sun: Vec3) -> Vec<f32> {
    let flat = Vec3::new(sun.x, 0.0, sun.z);
    let rise = sun.y / flat.length().max(1e-6);
    let dir = flat.normalize_or_zero();
    let top = h.iter().copied().fold(f32::MIN, f32::max);
    let at = |x: f32, z: f32| {
        let (i, j) = (x as i32, z as i32);
        let (fx, fz) = (x - i as f32, z - j as f32);
        let g = |i: i32, j: i32| h[(j * w + i) as usize];
        (g(i, j) * (1.0 - fx) + g(i + 1, j) * fx) * (1.0 - fz) + (g(i, j + 1) * (1.0 - fx) + g(i + 1, j + 1) * fx) * fz
    };
    (0..N * N).map(|c| {
        let (x, z) = ((c % N + REACH) as f32, (c / N + REACH) as f32);
        // (from two cells on: nearer than that the shadow maps see it)
        let (mut t, mut from) = (2.0f32, f32::MIN);
        while t < (REACH - 2) as f32 && top - t * CELL * rise > from {
            from = from.max(at(x + dir.x * t, z + dir.z * t) - t * CELL * rise);
            t += 1.0;
        }
        from
    }).collect()
}

struct State {
    ask: mpsc::Sender<([i32; 2], Vec3)>,
    got: mpsc::Receiver<Grid>,
    asked: Option<([i32; 2], Vec3)>,
    held: Option<Grid>,
}

pub struct Hills {
    state: Mutex<State>,
}

/// The shader's buffer: x and z of the first cell, 1 / cell, cells a side (0:
/// no hills), then the heights.
pub fn buffer(device: &wgpu::Device, there: bool) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("hills"),
        // (the shader wants a value of the array there, in 16 byte steps)
        size: 16 + if there { (N * N) as u64 * 4 } else { 16 },
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

impl Hills {
    pub fn new(src: Arc<crate::terrain::Source>) -> Option<Hills> {
        if crate::envc::var("EVOVIEW_HILLS").is_ok_and(|v| v == "0") {
            return None;
        }
        let (ask, asked) = mpsc::channel::<([i32; 2], Vec3)>();
        let (tell, got) = mpsc::channel();
        std::thread::Builder::new().name("hills".into()).spawn(move || {
            while let Ok(mut want) = asked.recv() {
                while let Ok(w) = asked.try_recv() {
                    want = w;
                }
                let (at, sun) = want;
                let w = N + 2 * REACH;
                let h: Vec<f32> = src.texels(LEVEL, at[0] - REACH, at[1] - REACH, w, w).into_iter()
                    .map(|t| if t >> 31 != 0 { 0.0 } else { (t & 0xffff) as f32 / 64.0 }).collect();
                if tell.send((at, clear_from(&h, w, sun))).is_err() {
                    break;
                }
            }
        }).ok()?;
        Some(Hills { state: Mutex::new(State { ask, got, asked: None, held: None }) })
    }

    /// The camera at `eye`, the sun at `sun`: a new grid when either has
    /// moved enough. The first is waited for.
    pub fn update(&self, queue: &wgpu::Queue, buf: &wgpu::Buffer, eye: Vec3, sun: Vec3) {
        let Ok(mut s) = self.state.lock() else { return };
        // the grid moves in steps of 1 km
        let at = [eye.x, eye.z].map(|v| ((v / 1024.0).round() * 1024.0 / CELL) as i32 - N / 2);
        let same = s.asked.is_some_and(|(a, d)| a == at && d.dot(sun) > 0.999995);
        if !same && sun.is_finite() && eye.is_finite() {
            s.asked = Some((at, sun));
            let _ = s.ask.send((at, sun));
        }
        let mut new = if s.held.is_none() { crate::perf::time("first hills (wait)", || s.got.recv().ok()) } else { None };
        while let Ok(g) = s.got.try_recv() {
            new = Some(g);
        }
        if let Some(g) = new {
            crate::bench::note(|| "hills".into());
            // (night's key light too: the moon sets behind them as well)
            let head = [g.0[0] as f32 * CELL, g.0[1] as f32 * CELL, 1.0 / CELL, N as f32];
            queue.write_buffer(buf, 0, bytemuck::cast_slice(&head));
            queue.write_buffer(buf, 16, bytemuck::cast_slice(&g.1));
            s.held = Some(g);
        }
    }

    /// How much of the sun is clear at `p`, as the shader has it (the cars).
    pub fn light(&self, p: Vec3) -> f32 {
        let Ok(s) = self.state.lock() else { return 1.0 };
        let Some((at, g)) = s.held.as_ref() else { return 1.0 };
        let (x, z) = (p.x / CELL - at[0] as f32, p.z / CELL - at[1] as f32);
        if !(x >= 0.0 && z >= 0.0 && x < (N - 1) as f32 && z < (N - 1) as f32) {
            return 1.0;
        }
        let (i, j) = (x as usize, z as usize);
        let (fx, fz) = (x - i as f32, z - j as f32);
        let v = |i: usize, j: usize| g[j * N as usize + i];
        let c = (v(i, j) * (1.0 - fx) + v(i + 1, j) * fx) * (1.0 - fz) + (v(i, j + 1) * (1.0 - fx) + v(i + 1, j + 1) * fx) * fz;
        let t = ((p.y - c + 1.5) / 3.5).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall 100 m high towards the sun, which stands 1 in 10: its shadow
    /// is 1 km long and falls 3.2 m a cell.
    #[test]
    fn a_ridge_shades_the_valley_behind_it() {
        let w = N + 2 * REACH;
        let wall = REACH + 100;
        let h: Vec<f32> = (0..w * w).map(|c| if c % w == wall { 100.0 } else { 0.0 }).collect();
        let c = clear_from(&h, w, Vec3::new(1.0, 0.1, 0.0).normalize());
        let at = |cells_before: i32| c[(40 * N + 100 - cells_before) as usize];
        assert!((at(10) - 68.0).abs() < 0.5, "{}", at(10));
        assert!((at(20) - 36.0).abs() < 0.5);
        // out of its reach, and on its sunny side: clear at the ground
        assert!(at(35) < -1.0 && at(-10) < -1.0);
    }
}
