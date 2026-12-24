//! Shapes the editor draws: triangles with a colour and a kind of material,
//! shaded by edit.wgsl under the track's own light.

use glam::{Mat4, Vec3};

/// What a surface is made of (edit.wgsl draws each). 0-8 are the ground
/// kinds of the paint file.
pub mod mat {
    pub const GRASS: u8 = 0;
    pub const DIRT: u8 = 2;
    pub const GRAVEL: u8 = 3;
    pub const SAND: u8 = 4;
    pub const ASPHALT: u8 = 6;
    pub const CONCRETE: u8 = 7;
    /// a plain colour
    pub const PLAIN: u8 = 16;
    pub const METAL: u8 = 17;
    pub const KERB: u8 = 18;
    pub const PAVING: u8 = 19;
    pub const COBBLES: u8 = 20;
    /// leaves: soft, both sides lit
    pub const LEAF: u8 = 21;
    /// gives light
    pub const GLOW: u8 = 22;
    pub const GLASS: u8 = 23;
    /// the ground: four kinds blended (terrain tiles)
    pub const GROUND: u8 = 32;
}

#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
pub struct V {
    pub p: [f32; 3],
    /// snorm; w unused
    pub n: [i8; 4],
    /// linear albedo, a the material's number
    pub c: [u8; 4],
    /// roads: metres right of the middle, metres along
    pub uv: [f32; 2],
    /// roads: half width; markings number + lanes / 100
    pub prm: [f32; 2],
}

pub const V_ATTRS: [wgpu::VertexAttribute; 5] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Snorm8x4, 2 => Unorm8x4, 3 => Float32x2, 4 => Float32x2];

#[derive(Clone, Default, Debug)]
pub struct Mesh {
    pub v: Vec<V>,
    pub i: Vec<u32>,
}

impl Mesh {
    pub fn push(&mut self, p: Vec3, n: Vec3, c: [f32; 3], m: u8, uv: [f32; 2], prm: [f32; 2]) -> u32 {
        let s = |v: f32| (v.clamp(-1.0, 1.0) * 127.0).round() as i8;
        let u = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        self.v.push(V { p: p.to_array(), n: [s(n.x), s(n.y), s(n.z), 0], c: [u(c[0]), u(c[1]), u(c[2]), m], uv, prm });
        self.v.len() as u32 - 1
    }

    pub fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.i.extend([a, b, c, a, c, d]);
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.v.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(v.p.into()), b.max(v.p.into())))
    }

    pub fn face(&mut self, p: [Vec3; 4], c: [f32; 3], m: u8) {
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
        let q = p.map(|p| self.push(p, n, c, m, [0.0; 2], [0.0; 2]));
        self.quad(q[0], q[1], q[2], q[3]);
    }

    /// The same shape with less in it, for far away: points that lie in one
    /// of `cells` cubes along its longest side become one.
    pub fn coarse(&self, cells: f32) -> Mesh {
        let (lo, hi) = self.bounds();
        let size = ((hi - lo).max_element() / cells).max(0.05);
        let cube = |v: &V| ((Vec3::from(v.p) - lo) / size).to_array().map(|x| x as u16);
        // where the points of a cube are, on average
        let mut mid: std::collections::HashMap<[u16; 3], (Vec3, f32)> = Default::default();
        for v in &self.v {
            let e = mid.entry(cube(v)).or_default();
            e.0 += Vec3::from(v.p);
            e.1 += 1.0;
        }
        let mut out = Mesh::default();
        // (sides that look different ways and different colours stay apart)
        let mut made: std::collections::HashMap<([u16; 3], [i8; 3], [u8; 4]), u32> = Default::default();
        let mut one = |v: &V| {
            let c = cube(v);
            let k = (c, [0, 1, 2].map(|k| (v.n[k] as f32 / 64.0).round() as i8), [v.c[0] >> 5, v.c[1] >> 5, v.c[2] >> 5, v.c[3]]);
            *made.entry(k).or_insert_with(|| {
                let (s, n) = mid[&c];
                out.v.push(V { p: (s / n).to_array(), ..*v });
                out.v.len() as u32 - 1
            })
        };
        let mut idx = Vec::new();
        for t in self.i.chunks_exact(3) {
            let q = [0, 1, 2].map(|k| &self.v[t[k] as usize]);
            let c = q.map(cube);
            if c[0] != c[1] && c[1] != c[2] && c[0] != c[2] {
                idx.extend(q.map(&mut one));
            }
        }
        out.i = idx;
        out
    }

    /// A box round `c`, its half sizes along right, up and forward.
    pub fn cuboid(&mut self, c: Vec3, right: Vec3, fwd: Vec3, half: Vec3, col: [f32; 3], m: u8) {
        let up = right.cross(fwd).normalize_or_zero();
        let up = if up.y < 0.0 { -up } else { up };
        self.boxed(c, [right * half.x, up * half.y, fwd * half.z], col, m);
    }

    fn boxed(&mut self, c: Vec3, a: [Vec3; 3], col: [f32; 3], m: u8) {
        for k in 0..3 {
            let (n, u, v) = (a[k], a[(k + 1) % 3], a[(k + 2) % 3]);
            for s in [1.0, -1.0] {
                let f = c + n * s;
                let mut p = [f - u - v, f + u - v, f + u + v, f - u + v];
                if (p[1] - p[0]).cross(p[2] - p[0]).dot(n * s) < 0.0 {
                    p.reverse();
                }
                self.face(p, col, m);
            }
        }
    }

    /// An upright box standing on y = `at.y`: width x, height y, length z.
    pub fn block(&mut self, at: Vec3, size: Vec3, col: [f32; 3], m: u8) {
        self.cuboid(at + Vec3::Y * size.y * 0.5, Vec3::X, Vec3::Z, size * 0.5, col, m);
    }

    /// A round, `n`-sided body from `a` (radius `ra`) to `b` (`rb`), closed.
    pub fn tube(&mut self, a: Vec3, b: Vec3, ra: f32, rb: f32, n: u32, col: [f32; 3], m: u8) {
        let ax = (b - a).normalize_or_zero();
        let u = ax.any_orthonormal_vector();
        let w = ax.cross(u);
        let slope = (ra - rb) / a.distance(b).max(1e-4);
        let base = self.v.len() as u32;
        for i in 0..=n {
            let (s, c) = (i as f32 / n as f32 * std::f32::consts::TAU).sin_cos();
            let d = u * c + w * s;
            let nn = (d + ax * slope).normalize();
            self.push(a + d * ra, nn, col, m, [0.0; 2], [0.0; 2]);
            self.push(b + d * rb, nn, col, m, [0.0; 2], [0.0; 2]);
        }
        for i in 0..n {
            let q = base + i * 2;
            self.quad(q, q + 2, q + 3, q + 1);
        }
        for (c, r, nn) in [(a, ra, -ax), (b, rb, ax)] {
            if r < 0.01 {
                continue;
            }
            let mid = self.push(c, nn, col, m, [0.0; 2], [0.0; 2]);
            let first = mid + 1;
            for i in 0..=n {
                let (s, k) = (i as f32 / n as f32 * std::f32::consts::TAU).sin_cos();
                self.push(c + (u * k + w * s) * r, nn, col, m, [0.0; 2], [0.0; 2]);
            }
            for i in 0..n {
                if nn.dot(ax) > 0.0 { self.i.extend([mid, first + i, first + i + 1]) } else { self.i.extend([mid, first + i + 1, first + i]) }
            }
        }
    }

    /// A lumpy ball (bushes, tree tops, rocks).
    pub fn ball(&mut self, c: Vec3, r: Vec3, seed: u32, rough: f32, col: [f32; 3], m: u8) {
        let (nu, nv) = (9u32, 6u32);
        let base = self.v.len() as u32;
        for j in 0..=nv {
            for i in 0..=nu {
                let (a, b) = ((i % nu) as f32 / nu as f32 * std::f32::consts::TAU, j as f32 / nv as f32 * std::f32::consts::PI);
                let d = Vec3::new(a.cos() * b.sin(), b.cos(), a.sin() * b.sin());
                let k = 1.0 + rough * super::terrain::noise(d.x * 2.1 + d.y * 1.3 + seed as f32 * 7.3, d.z * 2.1 - d.y * 1.7, seed);
                let shade = 0.82 + 0.18 * d.y;
                self.push(c + d * r * k, d, col.map(|c| c * shade), m, [0.0; 2], [0.0; 2]);
            }
        }
        for j in 0..nv {
            for i in 0..nu {
                let q = base + j * (nu + 1) + i;
                self.quad(q, q + 1, q + nu + 2, q + nu + 1);
            }
        }
    }

    pub fn append(&mut self, o: &Mesh, x: Mat4) {
        let base = self.v.len() as u32;
        self.v.extend(o.v.iter().map(|v| {
            let n = x.transform_vector3(Vec3::new(v.n[0] as f32, v.n[1] as f32, v.n[2] as f32)).normalize_or_zero();
            let s = |v: f32| (v * 127.0).round() as i8;
            V { p: x.transform_point3(v.p.into()).to_array(), n: [s(n.x), s(n.y), s(n.z), 0], ..*v }
        }));
        self.i.extend(o.i.iter().map(|i| i + base));
    }
}

/// A colour as people write it (sRGB), for `Mesh`.
pub fn rgb(h: u32) -> [f32; 3] {
    let c = crate::hud::theme::hex(h, 1.0);
    [c[0], c[1], c[2]]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bodies_face_out() {
        for (name, m, c) in [
            ("box", { let mut m = Mesh::default(); m.block(Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0), [1.0; 3], 0); m }, Vec3::Y),
            ("tube", { let mut m = Mesh::default(); m.tube(Vec3::ZERO, Vec3::Y * 2.0, 1.0, 0.5, 8, [1.0; 3], 0); m }, Vec3::Y),
            ("ball", { let mut m = Mesh::default(); m.ball(Vec3::Y, Vec3::ONE, 1, 0.1, [1.0; 3], 0); m }, Vec3::Y),
        ] {
            for t in m.i.chunks_exact(3) {
                let p = |i: usize| Vec3::from(m.v[t[i] as usize].p);
                let f = (p(1) - p(0)).cross(p(2) - p(0));
                if f.length() > 1e-4 {
                    assert!(f.dot((p(0) + p(1) + p(2)) / 3.0 - c) > 0.0, "{name}: a face looks in");
                }
            }
        }
    }
}
