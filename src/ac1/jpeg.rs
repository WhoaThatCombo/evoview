// SPDX-License-Identifier: GPL-3.0-or-later

//! Baseline JPEG to RGBA (ITU T.81 sequential, 8 bit, Huffman; grey or
//! YCbCr, any subsampling, restart markers): No Hesi's tree bark and shop
//! fronts and Ahvenisto's barriers are jpg files inside the kn5. Progressive
//! ones are refused (none seen).

/// Zigzag order: coefficient k's place in the 8x8 block.
const ZIG: [u8; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

#[derive(Clone, Default)]
struct Huff {
    /// the next 16 bits -> (code length << 8 | value); 0 = no code
    look: Vec<u16>,
}

impl Huff {
    fn new(counts: &[u8], vals: &[u8]) -> Option<Huff> {
        let mut look = vec![0u16; 65536];
        let (mut code, mut k) = (0u32, 0usize);
        for len in 1..=16u32 {
            for _ in 0..counts[len as usize - 1] {
                let v = *vals.get(k)?;
                let at = (code << (16 - len)) as usize;
                look.get_mut(at..at + (1 << (16 - len)))?.fill((len as u16) << 8 | v as u16);
                code += 1;
                k += 1;
            }
            code <<= 1;
        }
        Some(Huff { look })
    }
}

struct Bits<'a> {
    b: &'a [u8],
    at: usize,
    acc: u64,
    n: u32,
}

impl Bits<'_> {
    fn fill(&mut self) {
        while self.n <= 48 {
            // past a marker or the end: zeros
            let v = match self.b.get(self.at) {
                Some(0xff) if self.b.get(self.at + 1) == Some(&0) => {
                    self.at += 2;
                    0xff
                }
                Some(0xff) | None => 0,
                Some(v) => {
                    self.at += 1;
                    *v
                }
            };
            self.acc = self.acc << 8 | v as u64;
            self.n += 8;
        }
    }

    fn sym(&mut self, h: &Huff) -> Option<u8> {
        if self.n < 32 {
            self.fill();
        }
        let e = *h.look.get((self.acc >> (self.n - 16)) as usize & 0xffff)?;
        self.n -= (e >> 8) as u32;
        (e != 0).then_some(e as u8)
    }

    /// `s` more bits as a signed difference.
    fn value(&mut self, s: u32) -> i32 {
        if s == 0 {
            return 0;
        }
        if self.n < 32 {
            self.fill();
        }
        self.n -= s;
        let v = (self.acc >> self.n) as i32 & ((1 << s) - 1);
        if v < 1 << (s - 1) { v - (1 << s) + 1 } else { v }
    }

    /// On to the data after the next restart marker.
    fn restart(&mut self) {
        (self.acc, self.n) = (0, 0);
        while let Some(w) = self.b.get(self.at..self.at + 2) {
            if w[0] == 0xff && (0xd0..=0xd7).contains(&w[1]) {
                self.at += 2;
                return;
            }
            self.at += 1;
        }
    }
}

struct Comp {
    id: u8,
    h: usize,
    v: usize,
    q: usize,
    dc: usize,
    ac: usize,
    pred: i32,
    /// samples a line, its plane
    stride: usize,
    px: Vec<u8>,
}

/// (width, height, rgba)
pub fn decode(b: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    let mut qt = [[0f32; 64]; 4];
    let mut dc: [Huff; 4] = Default::default();
    let mut ac: [Huff; 4] = Default::default();
    let mut comps: Vec<Comp> = Vec::new();
    let (mut w, mut h, mut every) = (0usize, 0usize, 0usize);
    let (mut hm, mut vm) = (1, 1);
    let mut adobe_rgb = false;
    let mut at = 2usize;
    if !b.starts_with(&[0xff, 0xd8]) {
        return None;
    }
    loop {
        if *b.get(at)? != 0xff {
            return None;
        }
        let m = *b.get(at + 1)?;
        if m == 0xff {
            at += 1;
            continue;
        }
        let len = u16::from_be_bytes([*b.get(at + 2)?, *b.get(at + 3)?]) as usize;
        let s = b.get(at + 4..at + 2 + len.max(2))?;
        at += 2 + len;
        match m {
            0xdb => {
                let mut s = s;
                while let Some((&t, r)) = s.split_first() {
                    let wide = (t >> 4 != 0) as usize;
                    let v = r.get(..64 << wide)?;
                    for k in 0..64 {
                        let q = if wide == 1 { u16::from_be_bytes([v[k * 2], v[k * 2 + 1]]) } else { v[k] as u16 };
                        qt.get_mut(t as usize & 15)?[ZIG[k] as usize] = q as f32;
                    }
                    s = &r[64 << wide..];
                }
            }
            0xc4 => {
                let mut s = s;
                while !s.is_empty() {
                    let (t, counts) = (s[0], s.get(1..17)?);
                    let n: usize = counts.iter().map(|c| *c as usize).sum();
                    let set = if t >> 4 == 0 { &mut dc } else { &mut ac };
                    *set.get_mut(t as usize & 15)? = Huff::new(counts, s.get(17..17 + n)?)?;
                    s = &s[17 + n..];
                }
            }
            0xdd => every = u16::from_be_bytes([*s.first()?, *s.get(1)?]) as usize,
            0xee => adobe_rgb = s.starts_with(b"Adobe") && s.get(11) == Some(&0),
            0xc0 | 0xc1 => {
                if *s.first()? != 8 {
                    return None;
                }
                h = u16::from_be_bytes([*s.get(1)?, *s.get(2)?]) as usize;
                w = u16::from_be_bytes([*s.get(3)?, *s.get(4)?]) as usize;
                let n = *s.get(5)? as usize;
                if w == 0 || h == 0 || w > 16384 || h > 16384 || !(n == 1 || n == 3) || !comps.is_empty() {
                    return None;
                }
                for c in s.get(6..6 + n * 3)?.chunks_exact(3) {
                    let (ch, cv) = ((c[1] >> 4) as usize, (c[1] & 15) as usize);
                    if !(1..=4).contains(&ch) || !(1..=4).contains(&cv) || c[2] > 3 {
                        return None;
                    }
                    comps.push(Comp { id: c[0], h: ch, v: cv, q: c[2] as usize, dc: 0, ac: 0, pred: 0, stride: 0, px: Vec::new() });
                }
                if n == 1 {
                    (comps[0].h, comps[0].v) = (1, 1);
                }
                hm = comps.iter().map(|c| c.h).max()?;
                vm = comps.iter().map(|c| c.v).max()?;
            }
            // progressive, lossless, arithmetic
            0xc2 | 0xc3 | 0xc5..=0xc7 | 0xc9..=0xcb | 0xcd..=0xcf => return None,
            0xda => {
                // one scan with everything in it, as baseline files have
                if comps.is_empty() || *s.first()? as usize != comps.len() {
                    return None;
                }
                for p in s.get(1..1 + comps.len() * 2)?.chunks_exact(2) {
                    let c = comps.iter_mut().find(|c| c.id == p[0])?;
                    (c.dc, c.ac) = ((p[1] >> 4) as usize & 3, p[1] as usize & 3);
                }
                break;
            }
            _ => {}
        }
    }
    let (mw, mh) = (w.div_ceil(8 * hm), h.div_ceil(8 * vm));
    for c in &mut comps {
        c.stride = mw * c.h * 8;
        c.px = vec![0; c.stride * mh * c.v * 8];
    }
    let mut bits = Bits { b, at, acc: 0, n: 0 };
    let cosines = cosines();
    for mcu in 0..mw * mh {
        if every > 0 && mcu > 0 && mcu % every == 0 {
            bits.restart();
            comps.iter_mut().for_each(|c| c.pred = 0);
        }
        for c in &mut comps {
            for by in 0..c.v {
                for bx in 0..c.h {
                    let mut f = [0f32; 64];
                    let n = bits.sym(&dc[c.dc])? as u32;
                    c.pred += bits.value(n.min(15));
                    f[0] = c.pred as f32 * qt[c.q][0];
                    let mut k = 1;
                    while k < 64 {
                        let rs = bits.sym(&ac[c.ac])?;
                        let (r, s) = ((rs >> 4) as usize, (rs & 15) as u32);
                        if s == 0 {
                            if r != 15 {
                                break;
                            }
                            k += 16;
                            continue;
                        }
                        k += r;
                        let z = *ZIG.get(k)? as usize;
                        f[z] = bits.value(s) as f32 * qt[c.q][z];
                        k += 1;
                    }
                    let x0 = (mcu % mw * c.h + bx) * 8;
                    let y0 = (mcu / mw * c.v + by) * 8;
                    idct(&f, &cosines, &mut c.px[y0 * c.stride + x0..], c.stride);
                }
            }
        }
    }
    let mut out = Vec::with_capacity(w * h * 4);
    for y in 0..h {
        for x in 0..w {
            let at = |c: &Comp| c.px[y * c.v / vm * c.stride + x * c.h / hm] as f32;
            let l = at(&comps[0]);
            if comps.len() == 1 {
                out.extend([l as u8, l as u8, l as u8, 255]);
                continue;
            }
            let (cb, cr) = (at(&comps[1]), at(&comps[2]));
            let rgb = if adobe_rgb { [l, cb, cr] } else {
                let (cb, cr) = (cb - 128.0, cr - 128.0);
                [l + 1.402 * cr, l - 0.344136 * cb - 0.714136 * cr, l + 1.772 * cb]
            };
            // (float to u8 saturates)
            out.extend([(rgb[0] + 0.5) as u8, (rgb[1] + 0.5) as u8, (rgb[2] + 0.5) as u8, 255]);
        }
    }
    Some((w as u32, h as u32, out))
}

/// [x][u]: C(u) / 2 x cos((2x + 1) u pi / 16)
fn cosines() -> [[f32; 8]; 8] {
    std::array::from_fn(|x| std::array::from_fn(|u| {
        let c = if u == 0 { std::f32::consts::FRAC_1_SQRT_2 } else { 1.0 };
        0.5 * c * ((2 * x + 1) as f32 * u as f32 * std::f32::consts::PI / 16.0).cos()
    }))
}

fn idct(f: &[f32; 64], cs: &[[f32; 8]; 8], out: &mut [u8], stride: usize) {
    if f[1..].iter().all(|v| *v == 0.0) {
        let v = (f[0] / 8.0 + 128.5) as u8;
        for y in 0..8 {
            out[y * stride..y * stride + 8].fill(v);
        }
        return;
    }
    let mut t = [0f32; 64];
    for v in 0..8 {
        let row = &f[v * 8..v * 8 + 8];
        if row.iter().all(|c| *c == 0.0) {
            continue;
        }
        for x in 0..8 {
            t[v * 8 + x] = (0..8).map(|u| row[u] * cs[x][u]).sum();
        }
    }
    for y in 0..8 {
        for x in 0..8 {
            let s: f32 = (0..8).map(|v| t[v * 8 + x] * cs[y][v]).sum();
            out[y * stride + x] = (s + 128.5) as u8;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_small_colour_picture() {
        // 20 x 18, 4:2:0, a restart marker after every block row: red grows
        // to the right, green downward, blue left of the middle
        const J: &str = "ffd8ffdb0043000d090a0b0a080d0b0a0b0e0e0d0f13201513121213271c1e17202e2931302e292d2c333a4a3e333646372c2d405741464c4e525352323e5a615a50604a51524fffdb0043010e0e0e131113261515264f352d354f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4f4fffc00011080012001403012200021101031101ffc40017000100030000000000000000000000000000040506ffc4001e10000202020301010000000000000000000001022104310322231213ffc40017010003010000000000000000000000000003040605ffc4001e1100010402030100000000000000000000000104053102212371c133ffdd00040001ffda000c03010002110311003f00cb7060ea8951c1f4745e7060ea8931c1f4743b30ef853bf141c63edd9fffd0ac860f5d034b0c1eba0612bb29f17dab3fffd1b6e04aa9126297e8e9002d31f14efc527e32cfffd2d5c12f9d200118a378d1ffd9";
        let b: Vec<u8> = (0..J.len() / 2).map(|i| u8::from_str_radix(&J[i * 2..i * 2 + 2], 16).unwrap()).collect();
        let (w, h, px) = decode(&b).unwrap();
        assert_eq!((w, h, px.len()), (20, 18, 20 * 18 * 4));
        // what libjpeg makes of it (its chroma is smoothed, ours is not)
        for (x, y, want) in [(1, 1, [15, 10, 190]), (5, 14, [53, 183, 205]), (17, 2, [208, 24, 36]), (18, 16, [211, 206, 40])] {
            let got = &px[(y * 20 + x) * 4..][..3];
            assert!(got.iter().zip(want).all(|(a, b): (&u8, i32)| (*a as i32 - b).abs() <= 14), "{x},{y}: {got:?} {want:?}");
        }
        // cut short: refused or grey, no panic
        for n in 0..b.len() {
            let _ = decode(&b[..n]);
        }
    }
}
