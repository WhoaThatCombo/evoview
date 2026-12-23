// SPDX-License-Identifier: GPL-3.0-or-later
// The dds reading (header fields, channel masks, the box-filtered mip chain) is adapted
// from rustyAC, crates/rustyac-render/src/texture_fallback.rs (GPL-3.0-or-later).

//! AC1 texture files (what a kn5 embeds, or a skin folder holds) as evoview
//! textures, in memory.
//!
//! - DXT1 / DXT5 / ATI1 and the DX10 BC1 / BC3 / BC4 / BC7 formats: the
//!   blocks as they are (`bc1`, `bc3`, `bc4`, `bc7`).
//! - DXT2 / DXT3 (BC2): evoview's renderer has no BC2 format, so every block
//!   is rewritten as a BC3 block: the colour half is the same bytes (both are
//!   always 4-colour blocks), the explicit 4-bit alpha becomes BC3's
//!   interpolated alpha (endpoints = the block's min and max: fully clear and
//!   fully opaque texels stay exact). No decode to RGBA, so a 4K track
//!   texture stays 16 MB, not 64.
//! - ATI2 / BC5 (two-channel normal maps): decoded, z rebuilt, `rgba8`.
//! - Uncompressed dds (8 / 16 / 24 / 32 bit, any masks) and png: `rgba8`
//!   with a box-filtered mip chain.
//!
//! - jpg (No Hesi's bark and shop fronts): jpeg.rs, then as png.

use crate::asset::Level;
use crate::load::Tex;

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Decode one texture file. `max_dim`: mip levels larger than this are
/// dropped (track VRAM); 0 = keep all.
pub fn decode(bytes: &[u8], max_dim: u32) -> Option<Tex> {
    let t = if bytes.starts_with(b"DDS ") {
        dds(bytes)
    } else if bytes.starts_with(b"\x89PNG") {
        png(bytes)
    } else if bytes.starts_with(&[0xff, 0xd8]) {
        super::jpeg::decode(bytes).map(|(w, h, px)| rgba_with_mips(w, h, px))
    } else {
        None
    }?;
    // (a texture past the graphics limit stopped the program: a Civic's
    // 10978 px banner)
    let most = if max_dim == 0 { DEVICE_MAX } else { max_dim.min(DEVICE_MAX) };
    let t = cap(t, most);
    (t.width.max(t.height) <= DEVICE_MAX).then_some(t)
}

/// The largest texture side every device of ours takes (render::limits).
const DEVICE_MAX: u32 = 8192;

/// Drop leading levels bigger than `max_dim` (at least one level stays).
fn cap(mut t: Tex, max_dim: u32) -> Tex {
    if max_dim == 0 {
        return t;
    }
    let mut skip = 0usize;
    let mut off = 0usize;
    while skip + 1 < t.levels.len() && t.levels[skip].width.max(t.levels[skip].height) > max_dim {
        off += t.levels[skip].bytes as usize;
        skip += 1;
    }
    if skip > 0 {
        t.levels.drain(..skip);
        t.data.drain(..off);
        t.width = t.levels[0].width;
        t.height = t.levels[0].height;
    }
    t
}

fn block_levels(w: u32, h: u32, count: u32, block_bytes: u32, avail: usize) -> Vec<Level> {
    let mut levels = Vec::new();
    let (mut w, mut h) = (w.max(1), h.max(1));
    let mut used = 0usize;
    for _ in 0..count.max(1) {
        let bytes = (w.div_ceil(4).max(1) * h.div_ceil(4).max(1) * block_bytes) as usize;
        if used + bytes > avail {
            break;
        }
        used += bytes;
        levels.push(Level { width: w, height: h, bytes: bytes as u64 });
        if w == 1 && h == 1 {
            break;
        }
        w = (w / 2).max(1);
        h = (h / 2).max(1);
    }
    levels
}

enum Kind {
    /// blocks kept as they are, in this evoview format
    Blocks(&'static str, u32),
    /// BC2 rewritten as BC3
    Bc2,
    Bc5,
    Rgba8Raw,
}

fn dds(b: &[u8]) -> Option<Tex> {
    if b.len() < 128 {
        return None;
    }
    let height = u32_at(b, 12);
    let width = u32_at(b, 16);
    if width == 0 || height == 0 || width > 16384 || height > 16384 {
        return None;
    }
    let mips = u32_at(b, 28).max(1);
    let pf_flags = u32_at(b, 80);
    let four_cc = &b[84..88];
    let bit_count = u32_at(b, 88);
    let masks = [u32_at(b, 92), u32_at(b, 96), u32_at(b, 100), u32_at(b, 104)];
    let caps2 = u32_at(b, 112);
    if caps2 & 0x0020_0200 != 0 {
        // cube maps / volumes: not a material texture
        return None;
    }
    let mut data = 128usize;
    const FOURCC: u32 = 0x4;
    let kind = if pf_flags & FOURCC != 0 {
        match four_cc {
            b"DXT1" => Kind::Blocks("bc1", 8),
            b"DXT2" | b"DXT3" => Kind::Bc2,
            b"DXT4" | b"DXT5" => Kind::Blocks("bc3", 16),
            b"ATI1" | b"BC4U" => Kind::Blocks("bc4", 8),
            b"ATI2" | b"BC5U" => Kind::Bc5,
            b"DX10" => {
                if b.len() < 148 {
                    return None;
                }
                data = 148;
                match u32_at(b, 128) {
                    70..=72 => Kind::Blocks("bc1", 8),
                    73..=75 => Kind::Bc2,
                    76..=78 => Kind::Blocks("bc3", 16),
                    79..=81 => Kind::Blocks("bc4", 8),
                    82..=84 => Kind::Bc5,
                    97..=99 => Kind::Blocks("bc7", 16),
                    27..=29 => Kind::Rgba8Raw,
                    _ => return None,
                }
            }
            _ => return None,
        }
    } else {
        Kind::Rgba8Raw
    };
    let body = &b[data..];
    match kind {
        Kind::Blocks(format, bb) => {
            let levels = block_levels(width, height, mips, bb, body.len());
            if levels.is_empty() {
                return None;
            }
            let n: u64 = levels.iter().map(|l| l.bytes).sum();
            Some(Tex { format: format.into(), width, height, levels, srgb: None, data: body[..n as usize].to_vec() })
        }
        Kind::Bc2 => {
            let levels = block_levels(width, height, mips, 16, body.len());
            if levels.is_empty() {
                return None;
            }
            let n: u64 = levels.iter().map(|l| l.bytes).sum();
            let mut out = body[..n as usize].to_vec();
            for blk in out.chunks_exact_mut(16) {
                let a = bc2_alpha_to_bc3(blk[..8].try_into().unwrap());
                blk[..8].copy_from_slice(&a);
            }
            Some(Tex { format: "bc3".into(), width, height, levels, srgb: None, data: out })
        }
        Kind::Bc5 => {
            let levels = block_levels(width, height, 1, 16, body.len());
            let l = levels.first()?;
            let (w, h) = (width as usize, height as usize);
            let mut px = vec![0u32; w * h];
            texture2ddecoder::decode_bc5(&body[..l.bytes as usize], w, h, &mut px).ok()?;
            let rgba: Vec<u8> = px.iter().flat_map(|p| {
                // texture2ddecoder packs B G R A; BC5 puts x in r, y in g
                let [_, g, r, _] = p.to_le_bytes();
                let (x, y) = (r as f32 / 127.5 - 1.0, g as f32 / 127.5 - 1.0);
                let z = (1.0 - x * x - y * y).max(0.0).sqrt();
                [r, g, ((z * 0.5 + 0.5) * 255.0 + 0.5) as u8, 255]
            }).collect();
            Some(rgba_with_mips(width, height, rgba))
        }
        Kind::Rgba8Raw => {
            let fourcc_raw = pf_flags & FOURCC != 0;
            let bpp = if fourcc_raw { 4 } else { (bit_count / 8) as usize };
            if !(1..=4).contains(&bpp) {
                return None;
            }
            let masks = if fourcc_raw { [0xff, 0xff00, 0xff_0000, 0xff00_0000] } else { masks };
            let size = width as usize * height as usize * bpp;
            if body.len() < size {
                return None;
            }
            let luminance = pf_flags & 0x2_0000 != 0;
            let has_alpha = pf_flags & 0x3 != 0;
            let channel = |pixel: u32, mask: u32| -> u8 {
                if mask == 0 {
                    return 0;
                }
                let shift = mask.trailing_zeros();
                let max = mask >> shift;
                (((pixel & mask) >> shift) as f32 / max as f32 * 255.0 + 0.5) as u8
            };
            let mut rgba = Vec::with_capacity(width as usize * height as usize * 4);
            for p in body[..size].chunks_exact(bpp) {
                let mut pixel = 0u32;
                for (i, v) in p.iter().enumerate() {
                    pixel |= (*v as u32) << (8 * i);
                }
                let r = channel(pixel, masks[0]);
                let (g, bl) = if luminance { (r, r) } else { (channel(pixel, masks[1]), channel(pixel, masks[2])) };
                let a = if has_alpha && masks[3] != 0 { channel(pixel, masks[3]) } else { 255 };
                rgba.extend([r, g, bl, a]);
            }
            Some(rgba_with_mips(width, height, rgba))
        }
    }
}

fn png(b: &[u8]) -> Option<Tex> {
    let mut decoder = ::png::Decoder::new(b);
    decoder.set_transformations(::png::Transformations::EXPAND | ::png::Transformations::STRIP_16);
    let mut reader = decoder.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).ok()?;
    let (w, h) = (info.width, info.height);
    let n = (w * h) as usize;
    let rgba = match info.color_type {
        ::png::ColorType::Rgba => buf[..n * 4].to_vec(),
        ::png::ColorType::Rgb => buf[..n * 3].chunks_exact(3).flat_map(|p| [p[0], p[1], p[2], 255]).collect(),
        ::png::ColorType::GrayscaleAlpha => buf[..n * 2].chunks_exact(2).flat_map(|p| [p[0], p[0], p[0], p[1]]).collect(),
        _ => buf[..n].iter().flat_map(|&g| [g, g, g, 255]).collect(),
    };
    Some(rgba_with_mips(w, h, rgba))
}

/// RGBA8 level 0 plus a 2x2 box-filtered chain down to 1x1.
pub fn rgba_with_mips(width: u32, height: u32, rgba: Vec<u8>) -> Tex {
    let mut levels = vec![Level { width, height, bytes: rgba.len() as u64 }];
    let mut data = rgba;
    let (mut w, mut h) = (width, height);
    let mut at = 0usize;
    while w > 1 || h > 1 {
        let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
        let mut next = vec![0u8; (nw * nh * 4) as usize];
        {
            let above = &data[at..at + (w * h * 4) as usize];
            for y in 0..nh {
                for x in 0..nw {
                    let (x0, y0) = ((x * 2).min(w - 1), (y * 2).min(h - 1));
                    let (x1, y1) = ((x * 2 + 1).min(w - 1), (y * 2 + 1).min(h - 1));
                    for c in 0..4 {
                        let s = |px: u32, py: u32| above[((py * w + px) * 4 + c) as usize] as u32;
                        next[((y * nw + x) * 4 + c) as usize] = ((s(x0, y0) + s(x1, y0) + s(x0, y1) + s(x1, y1) + 2) / 4) as u8;
                    }
                }
            }
        }
        at = data.len();
        levels.push(Level { width: nw, height: nh, bytes: next.len() as u64 });
        data.extend_from_slice(&next);
        w = nw;
        h = nh;
    }
    Tex { format: "rgba8".into(), width, height, levels, srgb: None, data }
}

/// One or two channels with a box-filtered mip chain: BC4, or BC3 with the
/// first as its red (5 bits, all rgb) and the second as its alpha - an eighth
/// or a quarter of rgba8.
pub fn packed(width: u32, height: u32, px: Vec<u8>, alpha: Option<Vec<u8>>) -> Tex {
    let Some(a) = alpha else { return chain("bc4", width, height, px, &|v, out| out.extend_from_slice(&bc4_block(v))) };
    let mut red = chain("", width, height, px, &|v, out| out.extend_from_slice(&grey_bc1_block(v)));
    let a = chain("bc3", width, height, a, &|v, out| out.extend_from_slice(&bc4_block(v)));
    // BC3: alpha block, colour block
    let mut data = Vec::with_capacity(a.data.len() * 2);
    for (a, c) in a.data.chunks_exact(8).zip(red.data.chunks_exact(8)) {
        data.extend_from_slice(a);
        data.extend_from_slice(c);
    }
    red.levels.iter_mut().for_each(|l| l.bytes *= 2);
    Tex { format: a.format, width, height, levels: red.levels, srgb: None, data }
}

/// 16 values as a grey BC1 colour block (4 colour mode).
fn grey_bc1_block(vals: [u8; 16]) -> [u8; 8] {
    let five = |v: u8| (v as u32 * 31 + 127) / 255;
    let (lo, hi) = (five(*vals.iter().min().unwrap()), five(*vals.iter().max().unwrap()));
    let rgb = |v: u32| (v << 11 | (v * 63 + 15) / 31 << 5 | v) as u16;
    let mut idx = 0u32;
    if hi > lo {
        // the palette: hi, lo, 2/3 hi + 1/3 lo, 1/3 hi + 2/3 lo
        for (i, v) in vals.iter().enumerate() {
            let t = (*v as f32 / 255.0 * 31.0 - lo as f32) / (hi - lo) as f32;
            let k = match (t.clamp(0.0, 1.0) * 3.0 + 0.5) as u32 { 0 => 1, 1 => 3, 2 => 2, _ => 0 };
            idx |= k << (2 * i);
        }
    }
    let mut out = [0u8; 8];
    out[..2].copy_from_slice(&rgb(hi).to_le_bytes());
    out[2..4].copy_from_slice(&rgb(lo).to_le_bytes());
    out[4..].copy_from_slice(&idx.to_le_bytes());
    out
}

fn chain(format: &str, width: u32, height: u32, px: Vec<u8>, block: &impl Fn([u8; 16], &mut Vec<u8>)) -> Tex {
    let (mut w, mut h, mut px) = (width as usize, height as usize, px);
    let (mut levels, mut data) = (Vec::new(), Vec::new());
    loop {
        let at = data.len();
        for by in 0..h.div_ceil(4) {
            for bx in 0..w.div_ceil(4) {
                let v = std::array::from_fn(|i| px[(by * 4 + i / 4).min(h - 1) * w + (bx * 4 + i % 4).min(w - 1)]);
                block(v, &mut data);
            }
        }
        levels.push(Level { width: w as u32, height: h as u32, bytes: (data.len() - at) as u64 });
        if w == 1 && h == 1 {
            break;
        }
        let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
        let s = |x: usize, y: usize| px[y.min(h - 1) * w + x.min(w - 1)] as u32;
        let next = (0..nw * nh).map(|i| {
            let (x, y) = (i % nw * 2, i / nw * 2);
            ((s(x, y) + s(x + 1, y) + s(x, y + 1) + s(x + 1, y + 1) + 2) / 4) as u8
        }).collect();
        (w, h, px) = (nw, nh, next);
    }
    Tex { format: format.into(), width, height, levels, srgb: None, data }
}

/// A BC2 block's explicit alpha (16 texels x 4 bits) as a BC3 alpha block.
pub fn bc2_alpha_to_bc3(a: [u8; 8]) -> [u8; 8] {
    let bits = u64::from_le_bytes(a);
    bc4_block(std::array::from_fn(|i| (((bits >> (4 * i)) & 0xf) as u8) * 17))
}

/// 16 values as a BC4 / BC3 alpha block.
fn bc4_block(vals: [u8; 16]) -> [u8; 8] {
    let lo = *vals.iter().min().unwrap();
    let hi = *vals.iter().max().unwrap();
    let mut out = [0u8; 8];
    if lo == hi {
        out[0] = hi;
        out[1] = lo;
        return out;
    }
    // 8-value mode (a0 > a1): a0, a1, then six steps from a0 to a1
    let (a0, a1) = (hi as u32, lo as u32);
    let pal: [u32; 8] = [a0, a1, (6 * a0 + a1) / 7, (5 * a0 + 2 * a1) / 7, (4 * a0 + 3 * a1) / 7,
                         (3 * a0 + 4 * a1) / 7, (2 * a0 + 5 * a1) / 7, (a0 + 6 * a1) / 7];
    let mut idx = 0u64;
    for (i, &v) in vals.iter().enumerate() {
        let k = (0..8).min_by_key(|&k| (pal[k] as i32 - v as i32).unsigned_abs()).unwrap() as u64;
        idx |= k << (3 * i);
    }
    out[0] = hi;
    out[1] = lo;
    out[2..8].copy_from_slice(&idx.to_le_bytes()[..6]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// BC3's alpha palette, as the GPU decodes it
    fn bc3_alpha(b: [u8; 8]) -> [u8; 16] {
        let (a0, a1) = (b[0] as u32, b[1] as u32);
        let pal: Vec<u32> = if a0 > a1 {
            vec![a0, a1, (6 * a0 + a1) / 7, (5 * a0 + 2 * a1) / 7, (4 * a0 + 3 * a1) / 7, (3 * a0 + 4 * a1) / 7, (2 * a0 + 5 * a1) / 7, (a0 + 6 * a1) / 7]
        } else {
            vec![a0, a1, (4 * a0 + a1) / 5, (3 * a0 + 2 * a1) / 5, (2 * a0 + 3 * a1) / 5, (a0 + 4 * a1) / 5, 0, 255]
        };
        let mut idx = [0u8; 8];
        idx[..6].copy_from_slice(&b[2..8]);
        let bits = u64::from_le_bytes(idx);
        std::array::from_fn(|i| pal[((bits >> (3 * i)) & 7) as usize] as u8)
    }

    #[test]
    fn bc2_alpha_keeps_clear_and_opaque_exact() {
        // a cutout block: half 0, half 15 (255)
        let mut bits = 0u64;
        for i in 0..16 {
            if i % 2 == 1 {
                bits |= 0xf << (4 * i);
            }
        }
        let got = bc3_alpha(bc2_alpha_to_bc3(bits.to_le_bytes()));
        for (i, v) in got.iter().enumerate() {
            assert_eq!(*v, if i % 2 == 1 { 255 } else { 0 });
        }
    }

    #[test]
    fn bc2_alpha_ramp_is_close() {
        let mut bits = 0u64;
        for i in 0..16u64 {
            bits |= i << (4 * i);
        }
        let got = bc3_alpha(bc2_alpha_to_bc3(bits.to_le_bytes()));
        for (i, v) in got.iter().enumerate() {
            let want = i as i32 * 17;
            assert!((*v as i32 - want).abs() <= 19, "texel {i}: {v} vs {want}");
        }
        // a flat block
        let flat = bc3_alpha(bc2_alpha_to_bc3(0x7777_7777_7777_7777u64.to_le_bytes()));
        assert!(flat.iter().all(|&v| v == 7 * 17));
    }

    #[test]
    fn packed_channels_come_back() {
        // red a ramp along x, alpha a hard mask along y
        let red: Vec<u8> = (0..256).map(|i| (i % 16 * 17) as u8).collect();
        let mask: Vec<u8> = (0..256).map(|i| if i / 16 < 7 { 255 } else { 0 }).collect();
        let t = packed(16, 16, red.clone(), Some(mask.clone()));
        assert_eq!((t.format.as_str(), t.levels.len(), t.data.len() as u64), ("bc3", 5, t.levels.iter().map(|l| l.bytes).sum()));
        let mut px = vec![0u32; 256];
        texture2ddecoder::decode_bc3(&t.data[..256], 16, 16, &mut px).unwrap();
        for (i, p) in px.iter().enumerate() {
            let [_, _, r, a] = p.to_le_bytes();
            assert_eq!(a, mask[i]);
            assert!((r as i32 - red[i] as i32).abs() <= 6, "{i}: {r} {}", red[i]);
        }
        let g = packed(16, 16, red.clone(), None);
        assert_eq!((g.format.as_str(), g.levels[0].bytes), ("bc4", 128));
        texture2ddecoder::decode_bc4(&g.data[..128], 16, 16, &mut px).unwrap();
        assert!(px.iter().zip(&red).all(|(p, r)| (p.to_le_bytes()[2] as i32 - *r as i32).abs() <= 4));
    }

    #[test]
    fn mip_chain_sizes() {
        let t = rgba_with_mips(5, 3, vec![255u8; 5 * 3 * 4]);
        let dims: Vec<(u32, u32)> = t.levels.iter().map(|l| (l.width, l.height)).collect();
        assert_eq!(dims, vec![(5, 3), (2, 1), (1, 1)]);
        assert_eq!(t.data.len() as u64, t.levels.iter().map(|l| l.bytes).sum::<u64>());
        assert!(t.data.iter().all(|&b| b == 255));
        let c = cap(t, 2);
        assert_eq!((c.width, c.height, c.levels.len()), (2, 1, 2));
    }

    #[test]
    fn dds_dxt1_header() {
        // 8x8 DXT1, 4 levels (8, 4, 2, 1)
        let mut b = vec![0u8; 128];
        b[..4].copy_from_slice(b"DDS ");
        b[12..16].copy_from_slice(&8u32.to_le_bytes());
        b[16..20].copy_from_slice(&8u32.to_le_bytes());
        b[28..32].copy_from_slice(&4u32.to_le_bytes());
        b[80..84].copy_from_slice(&4u32.to_le_bytes());
        b[84..88].copy_from_slice(b"DXT1");
        b.extend(vec![0u8; 32 + 8 + 8 + 8]);
        let t = decode(&b, 0).unwrap();
        assert_eq!(t.format, "bc1");
        assert_eq!(t.levels.len(), 4);
        assert_eq!(t.data.len(), 56);
    }
}
