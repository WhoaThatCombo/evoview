//! The tracks' colour decals: tyre marks in the pit boxes, stains, dust,
//! painted signs (ColorDecalData, actor f128; 11 to 700 a track).
//!
//! What the game does (lift 03ad1530): a decal is a box, its half sides the
//! actor's scale, that paints whatever lies in it along its own Y. A road or
//! Uber pixel mixes its colour, before any light, toward the picture at
//! (0.5 + x / 2, 0.5 + z / 2) by its alpha x (1 - |y|^edgeFactor); the
//! `color` field is not read.
//!
//! Here: one storage buffer (a grid over the ground, each cell's list, the
//! decals) and one texture array, every picture brought to its size.
//! ⚠ The game's fade towards `lodOut` is not known: the last tenth here.

use glam::{Mat4, Vec4};

#[derive(Clone, Debug)]
pub struct Decal {
    /// world to the box's [-1, 1]
    pub inv: Mat4,
    pub layer: usize,
    pub edge: f32,
    pub lod_out: f32,
    order: i64,
}

#[derive(Default)]
pub struct Decals {
    pub list: Vec<Decal>,
    /// BC3 with mips, `size` a side
    pub size: u32,
    pub layers: Vec<Vec<u8>>,
}

/// Every placed scene's decals. `placed`: where the containers stand.
pub fn load(vfs: &mut crate::load::Vfs) -> Option<Decals> {
    use crate::proto::{fields, Val};
    let text = |d: &[u8], (a, b): (usize, usize)| String::from_utf8_lossy(&d[a..b]).into_owned();
    let norm = |p: &str| p.to_lowercase().replace('\\', "/");
    let keys = vfs.own_keys("scene");
    // (path, decal) in the scenes' order; containers only where one is placed
    // with its place and the scene that places it
    let mut placed: std::collections::HashMap<String, (Mat4, String)> = Default::default();
    let mut found: Vec<(String, Mat4, Decal, String)> = Vec::new();
    for key in &keys {
        let d = vfs.read(key);
        fields(&d, 0, d.len(), |f, v| {
            let (2, Some((s, e))) = (f, v.range()) else { return };
            let (mut xf, mut cont, mut decal) = (None, None, None);
            fields(&d, s, e, |g, x| match (g, x.range()) {
                (4, Some((a, b))) => xf = Some(crate::load::parse_transform(&d, a, b)),
                (50, Some((a, b))) => fields(&d, a, b, |h, y| match (h, y.range()) {
                    (121, Some((i, j))) => fields(&d, i, j, |m, z| if let (1, Some(r)) = (m, z.range()) { cont = Some(text(&d, r)) }),
                    (128, Some((i, j))) => {
                        let (mut tex, mut edge, mut lod, mut order) = (String::new(), 0.0f32, 0.0f32, 0i64);
                        fields(&d, i, j, |m, z| match (m, z) {
                            (2, Val::Bytes(p, q)) => tex = text(&d, (p, q)),
                            (3, z) => edge = z.f32(),
                            (4, Val::Varint(n)) => order = n as i64,
                            (5, z) => lod = z.f32(),
                            _ => {}
                        });
                        decal = Some((tex, edge, lod, order));
                    }
                    _ => {}
                }),
                _ => {}
            });
            let Some((p, r, sc)) = xf else { return };
            if let Some(c) = cont {
                placed.insert(norm(&c), (crate::load::trs(p, r, sc), norm(key)));
            }
            if let Some((tex, edge, lod_out, order)) = decal {
                // (an edge factor of 0 fades all of it out, in the game too)
                if edge > 0.0 && !tex.is_empty() && sc.iter().all(|v| v.abs() > 1e-4) {
                    found.push((norm(key), crate::load::trs(p, r, sc), Decal { inv: Mat4::IDENTITY, layer: 0, edge, lod_out, order }, norm(&tex)));
                }
            }
        });
    }
    let mut out = Decals::default();
    let mut paths: Vec<String> = Vec::new();
    for (key, m, mut d, tex) in found {
        if key.contains("/containers/") && !placed.contains_key(&key) {
            continue;
        }
        let at = standing(&placed, &key);
        d.inv = (at * m).inverse();
        d.layer = paths.iter().position(|p| *p == tex).unwrap_or_else(|| {
            paths.push(tex);
            paths.len() - 1
        });
        out.list.push(d);
    }
    if out.list.is_empty() {
        return None;
    }
    out.list.sort_by_key(|d| d.order);
    out.size = if paths.len() <= 16 { 1024 } else { 512 };
    // read one after another, decoded side by side
    let raw: Vec<Option<(Vec<u8>, Vec<u8>)>> = paths.iter().map(|p| {
        let k = vfs.find(p, None)?;
        Some((vfs.read(&k), vfs.read(&crate::load::mips_key(&k))))
    }).collect();
    let size = out.size as usize;
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(vec![Vec::new(); raw.len()]);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(r) = raw.get(i) else { break };
                let l = r.as_ref().and_then(|(h, m)| picture(h, m, size)).unwrap_or_else(|| encode_mips(vec![[0; 4]; size * size], size));
                done.lock().unwrap()[i] = l;
            });
        }
    });
    out.layers = done.into_inner().unwrap();
    println!("track env: {} decal(s), {} picture(s) at {size} px", out.list.len(), out.layers.len());
    Some(out)
}

/// Where a scene stands: in the one that places it, wherever that stands.
/// ⚠ A scene outside containers/ can be placed too: spa.scene, 100 m up, so
/// none of the tyre marks in Spa's pit lane was on the ground.
fn standing(placed: &std::collections::HashMap<String, (Mat4, String)>, key: &str) -> Mat4 {
    let (mut at, mut key) = (Mat4::IDENTITY, key);
    for _ in 0..8 {
        let Some((m, by)) = placed.get(key) else { break };
        at = *m * at;
        key = by;
    }
    at
}

/// A texture at size x size as BC3 with mips.
fn picture(hdr: &[u8], mips: &[u8], size: usize) -> Option<Vec<u8>> {
    let t = crate::load::read_texture_pub(hdr, mips)?;
    // the smallest level at least as big as the array's in both directions
    let mut off = 0usize;
    let mut pick = None;
    for l in &t.levels {
        if pick.is_none() || l.width as usize >= size && l.height as usize >= size {
            pick = Some((l.width as usize, l.height as usize, off, l.bytes as usize));
        }
        off += l.bytes as usize;
    }
    let (w, h, at, n) = pick?;
    let d = t.data.get(at..at + n)?;
    let mut px = vec![0u32; w * h];
    let opaque = match t.format.as_str() {
        "bc1" => texture2ddecoder::decode_bc1a(d, w, h, &mut px).map(|_| false).ok()?,
        "bc3" => texture2ddecoder::decode_bc3(d, w, h, &mut px).map(|_| false).ok()?,
        "bc7" => texture2ddecoder::decode_bc7(d, w, h, &mut px).map(|_| false).ok()?,
        _ => return None,
    };
    let _ = opaque;
    // area average per axis, or the nearest texel when it grows
    let span = |i: usize, n: usize| -> (usize, usize) {
        let a = i * n / size;
        (a, ((i + 1) * n / size).max(a + 1).min(n))
    };
    let mut out = Vec::with_capacity(size * size);
    for y in 0..size {
        let (y0, y1) = span(y, h);
        for x in 0..size {
            let (x0, x1) = span(x, w);
            let (mut c, mut a, mut n) = ([0u32; 3], 0u32, 0u32);
            for yy in y0..y1 {
                for p in &px[yy * w + x0..yy * w + x1] {
                    let al = p >> 24;
                    c[0] += (p >> 16 & 255) * (al + 1);
                    c[1] += (p >> 8 & 255) * (al + 1);
                    c[2] += (p & 255) * (al + 1);
                    a += al;
                    n += 1;
                }
            }
            out.push([(c[0] / (a + n)) as u8, (c[1] / (a + n)) as u8, (c[2] / (a + n)) as u8, (a / n) as u8]);
        }
    }
    Some(encode_mips(out, size))
}

fn encode_mips(mut px: Vec<[u8; 4]>, mut size: usize) -> Vec<u8> {
    let mut out = Vec::new();
    loop {
        for by in 0..size.div_ceil(4) {
            for bx in 0..size.div_ceil(4) {
                let b: [[u8; 4]; 16] = std::array::from_fn(|i| px[(by * 4 + i / 4).min(size - 1) * size + (bx * 4 + i % 4).min(size - 1)]);
                out.extend(bc3(&b));
            }
        }
        if size <= 4 {
            return out;
        }
        let half = size / 2;
        px = (0..half * half).map(|i| {
            let (x, y) = (i % half * 2, i / half * 2);
            let q = [px[y * size + x], px[y * size + x + 1], px[(y + 1) * size + x], px[(y + 1) * size + x + 1]];
            // (the colour of what is there, not of the clear texels beside it)
            let w: u32 = q.iter().map(|p| p[3] as u32 + 1).sum();
            let c = |k: usize| (q.iter().map(|p| p[k] as u32 * (p[3] as u32 + 1)).sum::<u32>() / w) as u8;
            [c(0), c(1), c(2), (q.iter().map(|p| p[3] as u32).sum::<u32>() / 4) as u8]
        }).collect();
        size = half;
    }
}

/// One BC3 block: the ends of the colours' range along its longest axis.
fn bc3(b: &[[u8; 4]; 16]) -> [u8; 16] {
    let mut out = [0u8; 16];
    let (a0, a1) = (b.iter().map(|p| p[3]).max().unwrap(), b.iter().map(|p| p[3]).min().unwrap());
    (out[0], out[1]) = (a0, a1);
    if a0 > a1 {
        let mut bits = 0u64;
        for (i, p) in b.iter().enumerate() {
            // 0 = a0, 1 = a1, 2.. between them from a0 down
            let k = ((a0 - p[3]) as u32 * 14 + (a0 - a1) as u32) / (2 * (a0 - a1) as u32);
            bits |= [0u64, 2, 3, 4, 5, 6, 7, 1][k as usize] << (3 * i);
        }
        out[2..8].copy_from_slice(&bits.to_le_bytes()[..6]);
    }
    let lum = |p: &[u8; 4]| p[0] as u32 * 3 + p[1] as u32 * 6 + p[2] as u32;
    let (hi, lo) = (b.iter().max_by_key(|p| lum(p)).unwrap(), b.iter().min_by_key(|p| lum(p)).unwrap());
    let pack = |p: &[u8; 4]| (p[0] as u16 >> 3) << 11 | (p[1] as u16 >> 2) << 5 | p[2] as u16 >> 3;
    let (c0, c1) = (pack(hi), pack(lo));
    let (c0, c1) = (c0.max(c1), c0.min(c1));
    let full = |c: u16| [(c >> 11 & 31) as i32 * 255 / 31, (c >> 5 & 63) as i32 * 255 / 63, (c & 31) as i32 * 255 / 31];
    let (e0, e1) = (full(c0), full(c1));
    let pal: [[i32; 3]; 4] = [e0, e1, std::array::from_fn(|k| (2 * e0[k] + e1[k]) / 3), std::array::from_fn(|k| (e0[k] + 2 * e1[k]) / 3)];
    out[8..10].copy_from_slice(&c0.to_le_bytes());
    out[10..12].copy_from_slice(&c1.to_le_bytes());
    let mut bits = 0u32;
    for (i, p) in b.iter().enumerate() {
        let near = (0..4).min_by_key(|&k| (0..3).map(|c| (pal[k][c] - p[c] as i32).pow(2)).sum::<i32>()).unwrap();
        bits |= (near as u32) << (2 * i);
    }
    out[12..16].copy_from_slice(&bits.to_le_bytes());
    out
}

/// The buffer track.wgsl `decal_paint` reads: [x0, z0, 1 / cell, cells
/// across], [cells deep, first cell row, first list row, decals], then the
/// decals (4 rows each), the cells (start, count; two a row) and the lists
/// (four a row).
pub fn pack(d: Option<&Decals>) -> Vec<[f32; 4]> {
    let Some(d) = d.filter(|d| !d.list.is_empty()) else { return vec![[0.0; 4]; 2] };
    let boxes: Vec<[f32; 4]> = d.list.iter().map(|d| {
        let m = d.inv.inverse();
        let (c, e) = (m.w_axis, (0..3).map(|k| m.col(k).abs()).fold(Vec4::ZERO, |a, b| a + b));
        [c.x - e.x, c.z - e.z, c.x + e.x, c.z + e.z]
    }).collect();
    let lo = |k: usize| boxes.iter().map(|b| b[k]).fold(f32::MAX, f32::min);
    let hi = |k: usize| boxes.iter().map(|b| b[k]).fold(f32::MIN, f32::max);
    let (x0, z0, x1, z1) = (lo(0), lo(1), hi(2), hi(3));
    // 8 m cells, or as many as make 256 x 1024
    let cell = 8.0f32.max(((x1 - x0) * (z1 - z0) / 262_144.0).sqrt());
    let (nx, nz) = (((x1 - x0) / cell) as usize + 1, ((z1 - z0) / cell) as usize + 1);
    let mut cells: Vec<Vec<u32>> = vec![Vec::new(); nx * nz];
    for (i, b) in boxes.iter().enumerate() {
        let at = |v: f32, o: f32, n: usize| (((v - o) / cell) as usize).min(n - 1);
        for z in at(b[1], z0, nz)..=at(b[3], z0, nz) {
            for x in at(b[0], x0, nx)..=at(b[2], x0, nx) {
                cells[z * nx + x].push(i as u32);
            }
        }
    }
    let first_cell = 2 + d.list.len() * 4;
    let first_list = first_cell + cells.len().div_ceil(2);
    let mut out = vec![[x0, z0, 1.0 / cell, nx as f32], [nz as f32, first_cell as f32, first_list as f32, d.list.len() as f32]];
    for q in &d.list {
        // rows of world -> box
        let t = q.inv.transpose();
        out.extend([t.x_axis.to_array(), t.y_axis.to_array(), t.z_axis.to_array(), [q.layer as f32, q.edge, q.lod_out, 0.0]]);
    }
    let bits = |v: Vec<u32>| -> Vec<[f32; 4]> {
        v.chunks(4).map(|c| std::array::from_fn(|i| f32::from_bits(c.get(i).copied().unwrap_or(0)))).collect()
    };
    let (mut heads, mut lists) = (Vec::new(), Vec::new());
    for c in &cells {
        heads.extend([lists.len() as u32, c.len() as u32]);
        lists.extend(c);
    }
    out.extend(bits(heads));
    out.extend(bits(lists));
    out
}

/// The texture array and the buffer (both stand in for a track without any).
pub fn upload(d: Option<&Decals>, device: &wgpu::Device, queue: &wgpu::Queue) -> (wgpu::TextureView, wgpu::Buffer) {
    use wgpu::util::DeviceExt;
    let blank = Decals { size: 4, layers: vec![encode_mips(vec![[0; 4]; 16], 4)], ..Default::default() };
    let t = d.filter(|d| !d.layers.is_empty()).unwrap_or(&blank);
    let mips = t.size.trailing_zeros() - 1;
    // (two layers at least: a view of one is not an array everywhere)
    let n = t.layers.len().max(2);
    let mut data = Vec::new();
    for i in 0..n {
        data.extend_from_slice(&t.layers[i.min(t.layers.len() - 1)]);
    }
    let tex = device.create_texture_with_data(queue, &wgpu::TextureDescriptor {
        label: Some("track decals"),
        size: wgpu::Extent3d { width: t.size, height: t.size, depth_or_array_layers: n as u32 },
        mip_level_count: mips, sample_count: 1, dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Bc3RgbaUnormSrgb, usage: wgpu::TextureUsages::TEXTURE_BINDING, view_formats: &[],
    }, wgpu::util::TextureDataOrder::LayerMajor, &data);
    let view = tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::D2Array), ..Default::default() });
    let buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("track decals"), contents: bytemuck::cast_slice(&pack(d)), usage: wgpu::BufferUsages::STORAGE });
    (view, buf)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    /// A container in a scene that is itself placed 100 m up.
    #[test]
    fn a_scene_stands_where_its_own_scene_stands() {
        let up = Mat4::from_translation(Vec3::Y * 100.0);
        let placed = [("t/spa.scene", (up, "t/root.scene")), ("t/containers/a.scene", (Mat4::from_translation(Vec3::X), "t/spa.scene"))]
            .map(|(k, (m, by))| (k.to_string(), (m, by.to_string()))).into();
        assert_eq!(standing(&placed, "t/containers/a.scene").w_axis.truncate(), Vec3::new(1.0, 100.0, 0.0));
        assert_eq!(standing(&placed, "t/spa.scene").w_axis.truncate(), Vec3::Y * 100.0);
        assert_eq!(standing(&placed, "t/root.scene"), Mat4::IDENTITY);
    }

    /// Imola's tyre marks under the captured pit car: (u, v, depth) of a
    /// point as the game's shader had them.
    #[test]
    fn a_decal_lands_where_the_game_puts_it() {
        let m = crate::load::trs([172.734, 16.285, -406.93], [-100.1, -89.2, -80.75], [4.584, 0.5, 23.397]);
        let inv = m.inverse().transpose();
        // the game's own rows (relative to its camera: the turning part)
        for (r, want) in [(inv.x_axis, [0.0004905, 0.2181]), (inv.z_axis, [0.04274, -0.0001048]), (inv.y_axis, [-0.02959, -0.02754])] {
            assert!((r.x - want[0]).abs() < 2e-4 && (r.z - want[1]).abs() < 2e-4, "{r:?} {want:?}");
        }
    }

    #[test]
    fn every_decal_is_in_the_cells_it_covers() {
        let at = |x: f32, z: f32, s: Vec3| Decal { inv: Mat4::from_scale_rotation_translation(s, glam::Quat::from_rotation_y(0.7), Vec3::new(x, 5.0, z)).inverse(),
                                                    layer: 1, edge: 5.0, lod_out: 250.0, order: 0 };
        let d = Decals { list: vec![at(0.0, 0.0, Vec3::new(4.0, 0.5, 20.0)), at(300.0, -90.0, Vec3::ONE)], size: 4, layers: vec![] };
        let b = pack(Some(&d));
        let u = |row: usize, k: usize| b[row][k].to_bits() as usize;
        let find = |p: Vec3| -> Vec<usize> {
            let c = (((p.z - b[0][1]) * b[0][2]) as usize) * b[0][3] as usize + ((p.x - b[0][0]) * b[0][2]) as usize;
            let (r, k) = (b[1][1] as usize + c / 2, c % 2 * 2);
            (u(r, k)..u(r, k) + u(r, k + 1)).map(|i| u(b[1][2] as usize + i / 4, i % 4)).collect()
        };
        for (i, q) in d.list.iter().enumerate() {
            let m = q.inv.inverse();
            for c in [[-0.99, -0.99], [0.99, -0.99], [0.0, 0.0], [0.99, 0.99], [-0.99, 0.99]] {
                assert!(find(m.transform_point3(Vec3::new(c[0], 0.0, c[1]))).contains(&i));
            }
        }
        assert_eq!(pack(None)[1][3], 0.0);
    }

    #[test]
    fn blocks_keep_their_alpha_and_colour() {
        let b: [[u8; 4]; 16] = std::array::from_fn(|i| [20 + i as u8 * 10, 20 + i as u8 * 10, 18 + i as u8 * 10, 255 - i as u8 * 17]);
        let c = bc3(&b);
        let mut px = [0u32; 16];
        texture2ddecoder::decode_bc3(&c, 4, 4, &mut px).unwrap();
        for (p, q) in px.iter().zip(&b) {
            assert!(((p >> 24) as i32 - q[3] as i32).abs() <= 19 && ((p >> 16 & 255) as i32 - q[0] as i32).abs() <= 30, "{p:x} {q:?}");
        }
        assert_eq!(encode_mips(vec![[0; 4]; 64 * 64], 64).len(), 16 * (256 + 64 + 16 + 4 + 1));
    }
}
