//! How much of the outside the driver's head sees, direction by direction.
//!
//! The game lights a cabin partly by a small cube drawn from inside it
//! (cockpitReflectionProbe): roof, doors and dash are dark in it, the
//! windows bright. Here that cube is the car's reflection probe (probe.rs)
//! times this table: rays from the driver's eye against the car's own
//! triangles, once, at load. Glass, nets and the driver do not count.

use glam::{Vec2, Vec3};

/// Texels across the table's octahedral map (up is the middle).
pub const DIM: usize = 8;
/// vec4 rows in the uniform: the table for reflections, then the one for
/// diffuse light.
pub const ROWS: usize = 2 * DIM * DIM / 4;
pub type Table = [[f32; 4]; ROWS];

/// Directions across a cube face.
const N: usize = 32;

fn face(f: usize, u: f32, v: f32) -> Vec3 {
    match f {
        0 => Vec3::new(1.0, u, v),
        1 => Vec3::new(-1.0, u, v),
        2 => Vec3::new(u, 1.0, v),
        3 => Vec3::new(u, -1.0, v),
        4 => Vec3::new(u, v, 1.0),
        _ => Vec3::new(u, v, -1.0),
    }
}

/// (depth, u, v) of `p` before face `f`, u and v not divided yet.
fn on_face(f: usize, p: Vec3) -> (f32, f32, f32) {
    match f {
        0 => (p.x, p.y, p.z),
        1 => (-p.x, p.y, p.z),
        2 => (p.y, p.x, p.z),
        3 => (-p.y, p.x, p.z),
        4 => (p.z, p.x, p.y),
        _ => (-p.z, p.x, p.y),
    }
}

/// Which directions the triangles (corners from the eye) cover.
struct Sight(Vec<bool>);

impl Sight {
    fn new() -> Sight {
        Sight(vec![false; 6 * N * N])
    }

    fn cover(&mut self, a: Vec3, b: Vec3, c: Vec3) {
        let e = [b.cross(c), c.cross(a), a.cross(b)];
        let s = a.dot(e[0]);
        if s == 0.0 || !s.is_finite() {
            return;
        }
        let s = s.signum();
        for f in 0..6 {
            let q = [on_face(f, a), on_face(f, b), on_face(f, c)];
            let front = q.iter().filter(|q| q.0 > 1e-4).count();
            if front == 0 {
                continue;
            }
            // (a triangle that reaches behind the face: all of the face)
            let (mut lo, mut hi) = (Vec2::splat(-1.0), Vec2::splat(1.0));
            if front == 3 {
                let p = q.map(|q| Vec2::new(q.1, q.2) / q.0);
                lo = p[0].min(p[1]).min(p[2]).max(lo);
                hi = p[0].max(p[1]).max(p[2]).min(hi);
                if lo.x > hi.x || lo.y > hi.y {
                    continue;
                }
            }
            let cell = |x: f32| (((x + 1.0) * 0.5 * N as f32) as usize).min(N - 1);
            for j in cell(lo.y)..=cell(hi.y) {
                for i in cell(lo.x)..=cell(hi.x) {
                    let t = f * N * N + j * N + i;
                    if self.0[t] {
                        continue;
                    }
                    let at = |k: usize| (k as f32 + 0.5) / N as f32 * 2.0 - 1.0;
                    let d = face(f, at(i), at(j));
                    self.0[t] = e.iter().all(|e| e.dot(d) * s >= 0.0);
                }
            }
        }
    }

    /// The open share of a lobe cos^k round each texel's direction.
    fn table(&self, k: i32) -> Vec<f32> {
        let mut dirs = Vec::with_capacity(self.0.len());
        for f in 0..6 {
            for j in 0..N {
                for i in 0..N {
                    let at = |k: usize| (k as f32 + 0.5) / N as f32 * 2.0 - 1.0;
                    let d = face(f, at(i), at(j));
                    // (a texel in the corner of a face is a smaller share of the sphere)
                    dirs.push((d.normalize(), d.length_squared().powf(-1.5)));
                }
            }
        }
        (0..DIM * DIM).map(|t| {
            let n = octa(Vec2::new((t % DIM) as f32 + 0.5, (t / DIM) as f32 + 0.5) / DIM as f32 * 2.0 - 1.0);
            let (mut open, mut all) = (0.0f32, 0.0f32);
            for ((d, w), shut) in dirs.iter().zip(&self.0) {
                let c = d.dot(n);
                if c > 0.0 {
                    let w = w * c.powi(k);
                    all += w;
                    open += if *shut { 0.0 } else { w };
                }
            }
            open / all.max(1e-6)
        }).collect()
    }
}

/// The direction at `p` (-1..1) of the octahedral map (shader.wgsl cabin_open).
fn octa(p: Vec2) -> Vec3 {
    let y = 1.0 - p.x.abs() - p.y.abs();
    let q = if y < 0.0 {
        Vec2::new((1.0 - p.y.abs()) * p.x.signum(), (1.0 - p.x.abs()) * p.y.signum())
    } else {
        p
    };
    Vec3::new(q.x, y, q.y).normalize()
}

/// Can one see through this material?
fn see_through(m: &crate::asset::MaterialEntry) -> bool {
    let sh = m.shader.as_deref().unwrap_or("").to_lowercase();
    sh.contains("glass") || sh.contains("window") || m.param(&["blendMode"], 0.0) > 0.5
        || m.file.to_lowercase().contains("net")
}

/// The table for the driven car: `meshes` its parts (Car::meshes), `eye` the
/// driver's in their space.
pub fn table<'a>(car: &crate::asset::Car, meshes: impl Iterator<Item = &'a usize>, eye: Vec3) -> Table {
    let mut s = Sight::new();
    // (⚠ a mesh spells its materials in capitals, their files do not)
    let mats: std::collections::HashMap<String, bool> = car.materials.iter().map(|m| (m.file.to_lowercase(), see_through(m))).collect();
    for m in meshes.filter_map(|&i| car.meshes.get(i)).filter(|m| !m.name.starts_with("driver")) {
        let (pos, idx) = (car.floats(m.positions), car.u32s(m.indices));
        let at = |i: u32| pos.get(i as usize * 3..i as usize * 3 + 3).map(|p| Vec3::new(p[0], p[1], p[2]) - eye);
        for b in m.batches.iter().filter(|b| !mats.get(&b.material.to_lowercase()).copied().unwrap_or(false)) {
            let st = (b.start as usize).min(idx.len());
            let end = st.saturating_add(b.count as usize).min(idx.len());
            for t in idx[st..end].chunks_exact(3) {
                if let (Some(a), Some(b), Some(c)) = (at(t[0]), at(t[1]), at(t[2])) {
                    // (the head and what sits on it: nothing within 15 cm)
                    if a.min(b).min(c).length_squared() < 16.0 && a.length_squared() > 0.0225 {
                        s.cover(a, b, c);
                    }
                }
            }
        }
    }
    let v: Vec<f32> = s.table(24).into_iter().chain(s.table(1)).collect();
    std::array::from_fn(|r| std::array::from_fn(|k| v[r * 4 + k]))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A roof over the head: shut above, open to the side.
    #[test]
    fn a_roof_shuts_what_is_over_it() {
        let mut s = Sight::new();
        let p = |x: f32, z: f32| Vec3::new(x, 0.5, z);
        s.cover(p(-1.0, -1.0), p(1.0, -1.0), p(1.0, 1.0));
        s.cover(p(-1.0, -1.0), p(1.0, 1.0), p(-1.0, 1.0));
        let t = s.table(24);
        let look = |d: Vec3| {
            let k = (0..DIM * DIM).max_by(|a, b| {
                let f = |t: usize| octa(Vec2::new((t % DIM) as f32 + 0.5, (t / DIM) as f32 + 0.5) / DIM as f32 * 2.0 - 1.0).dot(d);
                f(*a).total_cmp(&f(*b))
            }).unwrap();
            t[k]
        };
        assert!(look(Vec3::Y) < 0.05, "{}", look(Vec3::Y));
        assert!(look(Vec3::X) > 0.8 && look(-Vec3::Y) > 0.99, "{} {}", look(Vec3::X), look(-Vec3::Y));
        assert!(s.table(1).iter().all(|v| (0.0..=1.0).contains(v)));
    }
}
