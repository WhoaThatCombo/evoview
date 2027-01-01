//! Real land from a file: height maps (.png, .tif, .asc, .hgt, .r16, .raw)
//! read into metres, with where on earth they are when the file says so.
//! Nothing here uses the network, and a file can come from anybody: every
//! length is checked.

use super::terrain::Terrain;
use std::path::Path;

/// A place on earth: degrees north and east.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

/// How a file's rows and columns lie on the earth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Sys {
    /// x, y are degrees east and north
    Degrees,
    /// metres of a UTM zone, south of the equator or not
    Utm(u32, bool),
    /// web map metres
    Mercator,
    /// metres, nobody knows where
    Metres,
}

/// From a column and a row to x and y of a system.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grid {
    pub sys: Sys,
    /// x, y of the middle of the first sample
    pub x0: f64,
    pub y0: f64,
    /// a step to the right and down the file (down is usually negative)
    pub dx: f64,
    pub dy: f64,
}

/// A height map as read. Holes are NaN.
#[derive(Clone, Debug)]
pub struct Heights {
    pub w: usize,
    pub h: usize,
    pub z: Vec<f32>,
    pub grid: Option<Grid>,
    /// the values are metres; else they are grey, 0..1
    pub metres: bool,
}

const MOST: usize = 120_000_000;

impl Heights {
    /// The lowest and the highest value.
    pub fn range(&self) -> (f32, f32) {
        self.z.iter().filter(|v| v.is_finite()).fold((f32::MAX, f32::MIN), |(a, b), v| (a.min(*v), b.max(*v)))
    }

    /// The value between the samples; None outside and in holes.
    pub fn at(&self, x: f64, y: f64) -> Option<f32> {
        if !(x >= -0.5 && y >= -0.5 && x <= self.w as f64 - 0.5 && y <= self.h as f64 - 0.5) {
            return None;
        }
        let (x, y) = (x.clamp(0.0, (self.w - 1) as f64), y.clamp(0.0, (self.h - 1) as f64));
        let (i, j) = ((x as usize).min(self.w - 1), (y as usize).min(self.h - 1));
        let (i1, j1) = ((i + 1).min(self.w - 1), (j + 1).min(self.h - 1));
        let (u, v) = ((x - i as f64) as f32, (y - j as f64) as f32);
        let g = |i: usize, j: usize| self.z[j * self.w + i];
        let q = [(g(i, j), (1.0 - u) * (1.0 - v)), (g(i1, j), u * (1.0 - v)), (g(i, j1), (1.0 - u) * v), (g(i1, j1), u * v)];
        let (s, n) = q.iter().filter(|q| q.0.is_finite()).fold((0.0, 0.0), |(s, n), q| (s + q.0 * q.1, n + q.1));
        (n > 0.01).then(|| s / n)
    }

    /// Seams between the pictures a height map was put together from can hold
    /// heights of thousands of metres under the land beside them (Japan's
    /// have: -6900 m in Lake Ashi): those are holes.
    fn tears(&mut self) {
        let Some(s) = self.size().filter(|_| self.metres && self.w > 4 && self.h > 4) else { return };
        let deep = 150.0 + 10.0 * (s.0 / (self.w - 1) as f64) as f32;
        let (w, h) = (self.w as i64, self.h as i64);
        let at = |i: i64, j: i64| self.z[(j.clamp(0, h - 1) * w + i.clamp(0, w - 1)) as usize];
        let bad: Vec<usize> = (0..self.z.len()).filter(|k| {
            let (i, j, v) = (*k as i64 % w, *k as i64 / w, self.z[*k]);
            if ![(2, 0), (-2, 0), (0, 2), (0, -2)].iter().any(|d| at(i + d.0, j + d.1) > v + deep) {
                return false;
            }
            let mut l: Vec<f32> = (0..25).map(|q| at(i + q % 5 - 2, j + q / 5 - 2)).filter(|v| v.is_finite()).collect();
            l.sort_by(f32::total_cmp);
            l[l.len() / 2] > v + deep
        }).collect();
        bad.into_iter().for_each(|k| self.z[k] = f32::NAN);
    }

    /// Fills the holes from what is round them.
    pub fn fill_holes(&mut self) {
        let (w, h) = (self.w, self.h);
        if self.z.iter().all(|v| v.is_finite()) {
            return;
        }
        // from ever coarser means of what is there
        let mut levels = vec![(w, h, self.z.clone())];
        while levels.last().is_some_and(|l| l.0 > 1 || l.1 > 1) {
            let (w, h, z) = levels.last().unwrap();
            let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
            let mut c = vec![f32::NAN; cw * ch];
            for j in 0..ch {
                for i in 0..cw {
                    let (mut s, mut n) = (0.0, 0.0);
                    for (a, b) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let (x, y) = (i * 2 + a, j * 2 + b);
                        if x < *w && y < *h && z[y * w + x].is_finite() {
                            s += z[y * w + x];
                            n += 1.0;
                        }
                    }
                    if n > 0.0 {
                        c[j * cw + i] = s / n;
                    }
                }
            }
            levels.push((cw, ch, c));
        }
        for k in (0..levels.len() - 1).rev() {
            let (cw, _, c) = (levels[k + 1].0, 0, levels[k + 1].2.clone());
            let (w, _, z) = (levels[k].0, 0, &mut levels[k].2);
            for (i, v) in z.iter_mut().enumerate().filter(|(_, v)| !v.is_finite()) {
                *v = c[(i / w / 2) * cw + (i % w) / 2];
            }
        }
        self.z = std::mem::take(&mut levels[0].2);
        self.z.iter_mut().filter(|v| !v.is_finite()).for_each(|v| *v = 0.0);
    }

    /// The middle of the file on earth.
    pub fn centre(&self) -> Option<LatLon> {
        let g = self.grid?;
        g.earth(self.w as f64 * 0.5 - 0.5, self.h as f64 * 0.5 - 0.5)
    }

    /// Metres from one height to the next (0: the file does not say).
    pub fn step(&self) -> f32 {
        self.size().map_or(0.0, |s| (s.0 / (self.w.max(2) - 1) as f64) as f32)
    }

    /// Its width and height in metres, when the file says so.
    pub fn size(&self) -> Option<(f64, f64)> {
        let g = self.grid?;
        let (w, h) = ((self.w - 1) as f64, (self.h - 1) as f64);
        match g.sys {
            Sys::Metres => Some((w * g.dx.abs(), h * g.dy.abs())),
            _ => {
                let c = self.centre()?;
                let d = |a: Option<LatLon>, b: Option<LatLon>| Some((local(a?, c), local(b?, c)));
                let (a, b) = d(g.earth(0.0, h * 0.5), g.earth(w, h * 0.5))?;
                let (p, q) = d(g.earth(w * 0.5, 0.0), g.earth(w * 0.5, h))?;
                Some(((a.0 - b.0).hypot(a.1 - b.1), (p.0 - q.0).hypot(p.1 - q.1)))
            }
        }
    }
}

impl Grid {
    pub fn earth(&self, i: f64, j: f64) -> Option<LatLon> {
        let (x, y) = (self.x0 + self.dx * i, self.y0 + self.dy * j);
        match self.sys {
            Sys::Degrees => Some(LatLon { lat: y, lon: x }),
            Sys::Utm(z, s) => Some(from_utm(x, y, z, s)),
            Sys::Mercator => Some(LatLon { lat: (y / R).sinh().atan().to_degrees(), lon: (x / R).to_degrees() }),
            Sys::Metres => None,
        }
    }

    /// The column and row of a place on earth.
    pub fn pixel(&self, p: LatLon) -> Option<(f64, f64)> {
        let (x, y) = match self.sys {
            Sys::Degrees => (p.lon, p.lat),
            Sys::Utm(z, s) => to_utm(p, z, s),
            Sys::Mercator => (p.lon.to_radians() * R, p.lat.to_radians().tan().asinh() * R),
            Sys::Metres => return None,
        };
        Some(((x - self.x0) / self.dx, (y - self.y0) / self.dy))
    }
}

/// The earth's radius at the equator, m.
const R: f64 = 6_378_137.0;
const E2: f64 = 0.006_694_379_990_14;

/// Metres east and north of `c`. (Exact near it; a metre off at 20 km.)
pub fn local(p: LatLon, c: LatLon) -> (f64, f64) {
    let s = c.lat.to_radians().sin();
    let w = (1.0 - E2 * s * s).sqrt();
    let (m, n) = (R * (1.0 - E2) / (w * w * w), R / w);
    ((p.lon - c.lon).to_radians() * n * c.lat.to_radians().cos(), (p.lat - c.lat).to_radians() * m)
}

/// The place `east`, `north` metres from `c`.
pub fn earth(east: f64, north: f64, c: LatLon) -> LatLon {
    let s = c.lat.to_radians().sin();
    let w = (1.0 - E2 * s * s).sqrt();
    let (m, n) = (R * (1.0 - E2) / (w * w * w), R / w);
    LatLon { lat: c.lat + (north / m).to_degrees(), lon: c.lon + (east / (n * c.lat.to_radians().cos().max(1e-6))).to_degrees() }
}

const K0: f64 = 0.9996;

/// UTM metres of a place (the usual series, a millimetre within a zone).
pub fn to_utm(p: LatLon, zone: u32, south: bool) -> (f64, f64) {
    let (f, l) = (p.lat.to_radians(), (p.lon - (zone as f64 * 6.0 - 183.0)).to_radians());
    let ep = E2 / (1.0 - E2);
    let (s, c, t) = (f.sin(), f.cos(), f.tan());
    let n = R / (1.0 - E2 * s * s).sqrt();
    let (t2, cc, a) = (t * t, ep * c * c, l * c);
    let m = arc(f);
    let x = K0 * n * (a + (1.0 - t2 + cc) * a.powi(3) / 6.0 + (5.0 - 18.0 * t2 + t2 * t2 + 72.0 * cc - 58.0 * ep) * a.powi(5) / 120.0) + 500_000.0;
    let y = K0 * (m + n * t * (a * a / 2.0 + (5.0 - t2 + 9.0 * cc + 4.0 * cc * cc) * a.powi(4) / 24.0 + (61.0 - 58.0 * t2 + t2 * t2 + 600.0 * cc - 330.0 * ep) * a.powi(6) / 720.0));
    (x, if south { y + 10_000_000.0 } else { y })
}

/// The length of the meridian from the equator.
fn arc(f: f64) -> f64 {
    let (e4, e6) = (E2 * E2, E2 * E2 * E2);
    R * ((1.0 - E2 / 4.0 - 3.0 * e4 / 64.0 - 5.0 * e6 / 256.0) * f - (3.0 * E2 / 8.0 + 3.0 * e4 / 32.0 + 45.0 * e6 / 1024.0) * (2.0 * f).sin()
        + (15.0 * e4 / 256.0 + 45.0 * e6 / 1024.0) * (4.0 * f).sin() - (35.0 * e6 / 3072.0) * (6.0 * f).sin())
}

pub fn from_utm(x: f64, y: f64, zone: u32, south: bool) -> LatLon {
    let y = if south { y - 10_000_000.0 } else { y };
    let mu = y / K0 / (R * (1.0 - E2 / 4.0 - 3.0 * E2 * E2 / 64.0 - 5.0 * E2.powi(3) / 256.0));
    let e1 = (1.0 - (1.0 - E2).sqrt()) / (1.0 + (1.0 - E2).sqrt());
    let f = mu + (3.0 * e1 / 2.0 - 27.0 * e1.powi(3) / 32.0) * (2.0 * mu).sin() + (21.0 * e1 * e1 / 16.0 - 55.0 * e1.powi(4) / 32.0) * (4.0 * mu).sin()
        + (151.0 * e1.powi(3) / 96.0) * (6.0 * mu).sin() + (1097.0 * e1.powi(4) / 512.0) * (8.0 * mu).sin();
    let ep = E2 / (1.0 - E2);
    let (s, c, t) = (f.sin(), f.cos(), f.tan());
    let (c1, t1) = (ep * c * c, t * t);
    let w = 1.0 - E2 * s * s;
    let (n, r) = (R / w.sqrt(), R * (1.0 - E2) / w.powf(1.5));
    let d = (x - 500_000.0) / (n * K0);
    let lat = f - n * t / r * (d * d / 2.0 - (5.0 + 3.0 * t1 + 10.0 * c1 - 4.0 * c1 * c1 - 9.0 * ep) * d.powi(4) / 24.0
        + (61.0 + 90.0 * t1 + 298.0 * c1 + 45.0 * t1 * t1 - 252.0 * ep - 3.0 * c1 * c1) * d.powi(6) / 720.0);
    let lon = (d - (1.0 + 2.0 * t1 + c1) * d.powi(3) / 6.0 + (5.0 - 2.0 * c1 + 28.0 * t1 - 3.0 * c1 * c1 + 8.0 * ep + 24.0 * t1 * t1) * d.powi(5) / 120.0) / c;
    LatLon { lat: lat.to_degrees(), lon: zone as f64 * 6.0 - 183.0 + lon.to_degrees() }
}

// ---------------------------------------------------------------- files --

/// What a file is before it can be read: only .raw / .r16 leave something
/// open.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Need {
    Nothing,
    /// the width and height, as good as they can be guessed
    Size(usize, usize),
}

fn ext(p: &Path) -> String {
    p.extension().map(|e| e.to_string_lossy().to_lowercase()).unwrap_or_default()
}

pub fn is_land(p: &Path) -> bool {
    matches!(ext(p).as_str(), "png" | "tif" | "tiff" | "asc" | "hgt" | "r16" | "raw" | "r32" | "f32")
}

/// Bytes a sample of a raw file has by its name and length.
fn raw_bytes(p: &Path, len: usize) -> usize {
    let sq = |n: usize| { let r = (n as f64).sqrt().round() as usize; r * r == n };
    match ext(p).as_str() {
        "r32" | "f32" => 4,
        "r16" => 2,
        _ if len % 2 == 0 && sq(len / 2) => 2,
        _ if len % 4 == 0 && sq(len / 4) => 4,
        _ if sq(len) => 1,
        _ => 2,
    }
}

pub fn need(p: &Path) -> Need {
    if !matches!(ext(p).as_str(), "r16" | "raw" | "r32" | "f32") {
        return Need::Nothing;
    }
    let len = std::fs::metadata(p).map_or(0, |m| m.len() as usize);
    let n = len / raw_bytes(p, len);
    // square, or the widest usual shape that fits
    let r = (n as f64).sqrt().round() as usize;
    if r * r == n {
        return Need::Size(r, r);
    }
    let w = (1..=r).rev().find(|h| n % h == 0).map_or(n, |h| n / h);
    Need::Size(w, n / w.max(1))
}

/// Reads a height map. `size`: a raw file's.
pub fn read(p: &Path, size: Option<(usize, usize)>) -> Result<Heights, String> {
    let len = std::fs::metadata(p).map_err(|e| format!("{} cannot be read: {e}", p.display()))?.len();
    if len > 1 << 30 {
        return Err("The file is larger than 1 GB: cut the part you need out of it first".into());
    }
    let b = std::fs::read(p).map_err(|e| format!("{} cannot be read: {e}", p.display()))?;
    let mut h = match ext(p).as_str() {
        "png" => png(&b),
        "tif" | "tiff" => tiff(&b),
        "asc" => asc(&b),
        "hgt" => hgt(&b, &p.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default()),
        "r16" | "raw" | "r32" | "f32" => {
            let (w, h) = match (size, need(p)) { (Some(s), _) => s, (_, Need::Size(w, h)) => (w, h), _ => (0, 0) };
            raw(&b, w, h, raw_bytes(p, b.len()))
        }
        e => Err(format!("A .{e} file is no height map this can read (.png .tif .asc .hgt .r16 .raw)")),
    }?;
    if h.w < 2 || h.h < 2 {
        return Err("The height map is empty".into());
    }
    h.tears();
    if h.z.iter().all(|v| !v.is_finite()) {
        return Err("The height map has no heights in it, only holes".into());
    }
    Ok(h)
}

fn sized(w: usize, h: usize) -> Result<usize, String> {
    match w.checked_mul(h) {
        Some(n) if n > 0 && n <= MOST => Ok(n),
        _ => Err(format!("{w} x {h} heights are more than can be read")),
    }
}

fn png(b: &[u8]) -> Result<Heights, String> {
    let bad = |e: png::DecodingError| format!("The picture cannot be read: {e}");
    let mut d = png::Decoder::new(b);
    d.set_transformations(png::Transformations::EXPAND);
    let mut r = d.read_info().map_err(bad)?;
    sized(r.info().width as usize, r.info().height as usize)?;
    let mut px = vec![0; r.output_buffer_size()];
    let i = r.next_frame(&mut px).map_err(bad)?;
    let (w, h, n) = (i.width as usize, i.height as usize, i.color_type.samples());
    let two = i.bit_depth == png::BitDepth::Sixteen;
    // (a colour picture: its green)
    let c = if n >= 3 { 1 } else { 0 };
    let z = (0..w * h).map(|k| {
        let q = k * n + c;
        if two { u16::from_be_bytes([px[q * 2], px[q * 2 + 1]]) as f32 / 65535.0 } else { px[q] as f32 / 255.0 }
    }).collect();
    Ok(Heights { w, h, z, grid: None, metres: false })
}

fn raw(b: &[u8], w: usize, h: usize, bytes: usize) -> Result<Heights, String> {
    let n = sized(w, h)?;
    if b.len() < n * bytes {
        return Err(format!("{w} x {h} heights need {} bytes, the file has {}", n * bytes, b.len()));
    }
    // (some start with a head: the heights are at the end)
    let b = &b[b.len() - n * bytes..];
    let z: Vec<f32> = match bytes {
        1 => b.iter().map(|v| *v as f32 / 255.0).collect(),
        2 => b.chunks_exact(2).map(|v| u16::from_le_bytes([v[0], v[1]]) as f32 / 65535.0).collect(),
        _ => b.chunks_exact(4).map(|v| f32::from_le_bytes([v[0], v[1], v[2], v[3]])).map(|v| if v.is_finite() { v } else { f32::NAN }).collect(),
    };
    Ok(Heights { w, h, z, grid: None, metres: bytes == 4 })
}

/// SRTM: a square of one degree, its south west corner in the file's name.
fn hgt(b: &[u8], name: &str) -> Result<Heights, String> {
    let n = ((b.len() / 2) as f64).sqrt().round() as usize;
    if n < 2 || n * n * 2 != b.len() {
        return Err("The .hgt file has no usual size".into());
    }
    let z = b.chunks_exact(2).map(|v| i16::from_be_bytes([v[0], v[1]])).map(|v| if v <= -9999 { f32::NAN } else { v as f32 }).collect();
    let u = name.to_uppercase();
    let c: Vec<char> = u.chars().collect();
    let num = |a: usize, b: usize| c.get(a..b).and_then(|s| s.iter().collect::<String>().parse::<f64>().ok());
    let grid = match (c.first(), num(1, 3), c.get(3), num(4, 7)) {
        (Some(ns @ ('N' | 'S')), Some(lat), Some(ew @ ('E' | 'W')), Some(lon)) => {
            let (lat, lon) = (if *ns == 'S' { -lat } else { lat }, if *ew == 'W' { -lon } else { lon });
            let d = 1.0 / (n - 1) as f64;
            Some(Grid { sys: Sys::Degrees, x0: lon, y0: lat + 1.0, dx: d, dy: -d })
        }
        _ => None,
    };
    Ok(Heights { w: n, h: n, z, grid, metres: true })
}

/// An ESRI ASCII grid.
fn asc(b: &[u8]) -> Result<Heights, String> {
    let t = String::from_utf8_lossy(b);
    let mut words = t.split_whitespace().peekable();
    let mut head = std::collections::HashMap::new();
    while let Some(w) = words.peek() {
        if !w.starts_with(|c: char| c.is_ascii_alphabetic()) || w.eq_ignore_ascii_case("nan") {
            break;
        }
        let k = words.next().unwrap().to_lowercase();
        let v = words.next().and_then(|v| v.replace(',', ".").parse::<f64>().ok()).ok_or(format!("The .asc file's {k} is no number"))?;
        head.insert(k, v);
    }
    let get = |k: &str| head.get(k).copied();
    let (w, h) = (get("ncols").unwrap_or(0.0) as usize, get("nrows").unwrap_or(0.0) as usize);
    let n = sized(w, h).map_err(|_| "The .asc file does not say how many columns and rows it has".to_string())?;
    let hole = get("nodata_value").unwrap_or(-9999.0);
    let mut z = Vec::with_capacity(n);
    for v in words.take(n) {
        let v = v.parse::<f64>().or_else(|_| v.replace(',', ".").parse()).unwrap_or(f64::NAN);
        z.push(if v == hole || !v.is_finite() { f32::NAN } else { v as f32 });
    }
    if z.len() < n {
        return Err(format!("The .asc file ends after {} of {n} heights", z.len()));
    }
    let (dx, dy) = (get("cellsize").or(get("dx")).unwrap_or(1.0), get("cellsize").or(get("dy")).unwrap_or(1.0));
    let half = |c: Option<f64>, m: Option<f64>, d: f64| c.map(|v| v + d * 0.5).or(m);
    let grid = match (half(get("xllcorner"), get("xllcenter"), dx), half(get("yllcorner"), get("yllcenter"), dy)) {
        (Some(x), Some(y)) => {
            let top = y + dy * (h - 1) as f64;
            // degrees when it can be degrees
            let sys = if dx < 0.1 && x.abs() <= 180.0 && y.abs() <= 90.0 { Sys::Degrees } else { Sys::Metres };
            Some(Grid { sys, x0: x, y0: top, dx, dy: -dy })
        }
        _ => Some(Grid { sys: Sys::Metres, x0: 0.0, y0: 0.0, dx, dy: -dy }),
    };
    Ok(Heights { w, h, z, grid, metres: true })
}

// ----------------------------------------------------------------- tiff --

struct Tiff<'a> {
    b: &'a [u8],
    big: bool,
    /// BigTIFF: 8 byte offsets
    wide: bool,
}

impl Tiff<'_> {
    fn n(&self, at: usize, len: usize) -> Option<u64> {
        let s = self.b.get(at..at.checked_add(len)?)?;
        Some(if self.big { s.iter().fold(0, |a, v| a << 8 | *v as u64) } else { s.iter().rev().fold(0, |a, v| a << 8 | *v as u64) })
    }

    /// The numbers of a tag's field.
    fn field(&self, kind: u64, count: u64, at: usize) -> Option<Vec<f64>> {
        let size = match kind { 1 | 2 | 6 | 7 => 1, 3 | 8 => 2, 4 | 9 | 11 => 4, 5 | 10 | 12 | 16 | 17 | 18 => 8, _ => return None };
        let count = usize::try_from(count).ok().filter(|c| *c < 50_000_000)?;
        let inline = if self.wide { 8 } else { 4 };
        let at = if size * count <= inline { at } else { self.n(at, inline)? as usize };
        self.b.get(at..at.checked_add(size * count)?)?;
        (0..count).map(|i| {
            let v = self.n(at + i * size, size)?;
            Some(match kind {
                6 => v as i8 as f64, 8 => v as i16 as f64, 9 => v as i32 as f64, 17 => v as i64 as f64,
                11 => f32::from_bits(v as u32) as f64,
                12 => f64::from_bits(v),
                5 => { let (a, b) = (self.n(at + i * 8, 4)?, self.n(at + i * 8 + 4, 4)?); a as f64 / (b as f64).max(1.0) }
                _ => v as f64,
            })
        }).collect()
    }
}

/// TIFF's LZW: codes from the top bit, one early.
fn lzw(b: &[u8], most: usize) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::with_capacity(most);
    // (where in `out` each code's bytes are)
    let mut dict: Vec<(u32, u32)> = Vec::with_capacity(4096);
    let (mut bits, mut have, mut at, mut width) = (0u32, 0u32, 0usize, 9u32);
    let mut last: Option<(u32, u32)> = None;
    while out.len() < most {
        while have < width {
            let Some(v) = b.get(at) else { return out };
            bits = bits << 8 | *v as u32;
            have += 8;
            at += 1;
        }
        let code = (bits >> (have - width)) & ((1 << width) - 1);
        have -= width;
        bits &= (1 << have) - 1;
        if code == 257 {
            break;
        }
        if code == 256 {
            dict.clear();
            (width, last) = (9, None);
            continue;
        }
        let start = out.len() as u32;
        if code < 256 {
            out.push(code as u8);
        } else if let Some(&(s, n)) = dict.get(code as usize - 258) {
            for i in s..s + n {
                out.push(out[i as usize]);
            }
        } else if let Some((s, n)) = last {
            for i in s..s + n {
                out.push(out[i as usize]);
            }
            out.push(out[s as usize]);
        } else {
            return out;
        }
        if let Some((s, n)) = last {
            // the last one and the first byte of this one
            if dict.len() < 4096 - 258 {
                dict.push((s, n + 1));
            }
        }
        last = Some((start, out.len() as u32 - start));
        width = match dict.len() + 258 + 1 { n if n >= 2048 => 12, n if n >= 1024 => 11, n if n >= 512 => 10, _ => 9 };
    }
    out
}

fn packbits(b: &[u8], most: usize) -> Vec<u8> {
    let (mut out, mut i) = (Vec::with_capacity(most), 0);
    while i < b.len() && out.len() < most {
        let n = b[i] as i8;
        i += 1;
        if n >= 0 {
            let e = (i + n as usize + 1).min(b.len());
            out.extend_from_slice(&b[i..e]);
            i = e;
        } else if n != -128 && i < b.len() {
            out.extend(std::iter::repeat(b[i]).take(1 - n as isize as usize as isize as usize & 0xff));
            i += 1;
        }
    }
    out
}

fn tiff(b: &[u8]) -> Result<Heights, String> {
    tiff_in(b).unwrap_or_else(|| Err("The .tif file is damaged or cut off".into()))
}

fn tiff_in(b: &[u8]) -> Option<Result<Heights, String>> {
    let big = match b.get(..2)? { b"II" => false, b"MM" => true, _ => return Some(Err("This is no .tif file inside".into())) };
    let mut t = Tiff { b, big, wide: false };
    t.wide = match t.n(2, 2)? { 42 => false, 43 => true, _ => return Some(Err("This is no .tif file inside".into())) };
    // the first picture in it (smaller copies come after it)
    let ifd = if t.wide { t.n(8, 8)? } else { t.n(4, 4)? } as usize;
    let (count, first, step) = if t.wide { (t.n(ifd, 8)?, ifd.checked_add(8)?, 20) } else { (t.n(ifd, 2)?, ifd.checked_add(2)?, 12) };
    let mut tags: std::collections::HashMap<u64, Vec<f64>> = Default::default();
    let mut nodata = None;
    for k in 0..count.min(4096) as usize {
        let e = first + k * step;
        let (tag, kind) = (t.n(e, 2)?, t.n(e + 2, 2)?);
        let (cnt, at) = if t.wide { (t.n(e + 4, 8)?, e + 12) } else { (t.n(e + 4, 4)?, e + 8) };
        if let Some(v) = t.field(kind, cnt, at) {
            if tag == 42113 {
                nodata = String::from_utf8_lossy(&v.iter().map(|c| *c as u8).collect::<Vec<_>>()).trim_matches(|c: char| c == '\0' || c.is_whitespace()).parse::<f64>().ok();
            }
            tags.insert(tag, v);
        }
    }
    let one = |k: u64, d: f64| tags.get(&k).and_then(|v| v.first()).copied().unwrap_or(d);
    let (w, h) = (one(256, 0.0) as usize, one(257, 0.0) as usize);
    let n = match sized(w, h) { Ok(n) => n, Err(e) => return Some(Err(e)) };
    let (bits, comp, spp, pred, fmt) = (one(258, 1.0) as usize, one(259, 1.0) as u32, one(277, 1.0).max(1.0) as usize, one(317, 1.0) as u32, one(339, 1.0) as u32);
    if !matches!((fmt, bits), (1 | 2, 8 | 16 | 32) | (3, 32 | 64)) {
        return Some(Err(format!("A .tif with {bits} bit samples cannot be read: 8, 16 or 32 bit are")));
    }
    if !matches!(comp, 1 | 5 | 8 | 32773 | 32946) {
        return Some(Err(format!("The .tif is packed in a way (number {comp}) this cannot unpack. Save it unpacked, or with deflate or LZW")));
    }
    let bs = bits / 8;
    let planar = one(284, 1.0) as u32 == 2 && spp > 1;
    let per = if planar { 1 } else { spp };
    let (tw, th, offs, lens) = if let Some(o) = tags.get(&324) {
        (one(322, 0.0) as usize, one(323, 0.0) as usize, o, tags.get(&325)?)
    } else {
        (w, (one(278, h as f64) as usize).clamp(1, h), tags.get(&273)?, tags.get(&279)?)
    };
    if tw == 0 || th == 0 || tw > 1 << 17 || th > 1 << 17 {
        return None;
    }
    let tiled = tags.contains_key(&324);
    let across = w.div_ceil(tw);
    let mut z = vec![f32::NAN; n];
    let cells = across * h.div_ceil(th);
    for c in 0..cells.min(offs.len()).min(lens.len()) {
        let (o, l) = (offs[c] as usize, lens[c] as usize);
        if l == 0 {
            continue;
        }
        let src = b.get(o..o.checked_add(l)?)?;
        let (cx, cy) = (c % across * tw, c / across * th);
        let rows = if tiled { th } else { th.min(h - cy) };
        let line = tw * per * bs;
        let want = line.checked_mul(rows)?;
        if want > 1 << 30 {
            return None;
        }
        let mut d = match comp {
            1 => src.to_vec(),
            5 => lzw(src, want),
            32773 => packbits(src, want),
            _ => {
                use std::io::Read;
                let mut v = Vec::with_capacity(want);
                let _ = flate2::read::ZlibDecoder::new(src).take(want as u64).read_to_end(&mut v);
                v
            }
        };
        d.resize(want, 0);
        // back from differences to values
        for r in d.chunks_exact_mut(line) {
            match pred {
                2 => {
                    for i in per..tw * per {
                        let (a, e) = ((i - per) * bs, i * bs);
                        let get = |r: &[u8], at: usize| if big { r[at..at + bs].iter().fold(0u64, |s, v| s << 8 | *v as u64) } else { r[at..at + bs].iter().rev().fold(0u64, |s, v| s << 8 | *v as u64) };
                        let v = get(r, a).wrapping_add(get(r, e));
                        for k in 0..bs {
                            r[e + k] = (v >> (8 * if big { bs - 1 - k } else { k })) as u8;
                        }
                    }
                }
                3 => {
                    // bytes apart by their weight, the highest first
                    for i in per..r.len() {
                        r[i] = r[i].wrapping_add(r[i - per]);
                    }
                    let q = r.to_vec();
                    let m = tw * per;
                    for i in 0..m {
                        for k in 0..bs {
                            r[i * bs + k] = q[(if big { k } else { bs - 1 - k }) * m + i];
                        }
                    }
                }
                _ => {}
            }
        }
        let e = Tiff { b: &d, big, wide: false };
        for y in 0..rows.min(h - cy) {
            for x in 0..tw.min(w - cx) {
                let v = e.n(y * line + x * per * bs, bs)?;
                let v = match (fmt, bits) {
                    (3, 32) => f32::from_bits(v as u32) as f64,
                    (3, _) => f64::from_bits(v),
                    (2, 8) => v as i8 as f64, (2, 16) => v as i16 as f64, (2, _) => v as i32 as f64,
                    _ => v as f64,
                };
                let hole = !v.is_finite() || nodata.is_some_and(|q| (v - q).abs() <= q.abs() * 1e-6) || v < -30000.0;
                z[(cy + y) * w + cx + x] = if hole { f32::NAN } else { v as f32 };
            }
        }
    }
    // where it is
    let keys: std::collections::HashMap<u32, u32> = tags.get(&34735).map_or(Default::default(), |k| k.chunks_exact(4).skip(1).filter(|e| e[1] == 0.0).map(|e| (e[0] as u32, e[3] as u32)).collect());
    let sys = match (keys.get(&1024), keys.get(&3072)) {
        (Some(2), _) => Sys::Degrees,
        (_, Some(e @ (32601..=32660))) => Sys::Utm(e - 32600, false),
        (_, Some(e @ (32701..=32760))) => Sys::Utm(e - 32700, true),
        (_, Some(e @ (25828..=25838))) => Sys::Utm(e - 25800, false),
        (_, Some(e @ (26901..=26923))) => Sys::Utm(e - 26900, false),
        (_, Some(e @ (6329..=6348))) => Sys::Utm(e - 6329 + 1, false),
        (_, Some(3857 | 3785 | 900913)) => Sys::Mercator,
        _ => Sys::Metres,
    };
    // (a sample's corner or its middle)
    let half = if keys.get(&1025) == Some(&2) { 0.0 } else { 0.5 };
    let grid = match (tags.get(&33550), tags.get(&33922), tags.get(&34264)) {
        (Some(s), Some(p), _) if s.len() >= 2 && p.len() >= 6 && s[0] > 0.0 && s[1] > 0.0 =>
            Some(Grid { sys, x0: p[3] + (half - p[0]) * s[0], y0: p[4] - (half - p[1]) * s[1], dx: s[0], dy: -s[1] }),
        (_, _, Some(m)) if m.len() >= 16 && m[0] != 0.0 && m[5] != 0.0 && m[1] == 0.0 && m[4] == 0.0 =>
            Some(Grid { sys, x0: m[3] + half * m[0], y0: m[7] + half * m[5], dx: m[0], dy: m[5] }),
        _ => None,
    };
    // whole numbers with no place on earth are a picture
    let metres = fmt == 3 || grid.is_some();
    if !metres {
        let top = if bits == 8 { 255.0 } else if bits == 16 { 65535.0 } else { z.iter().filter(|v| v.is_finite()).fold(1.0f32, |a, v| a.max(*v)) };
        z.iter_mut().for_each(|v| *v /= top);
    }
    Some(Ok(Heights { w, h, z, grid, metres }))
}

// -------------------------------------------------------- into the map --

/// How a height map becomes the map's ground.
#[derive(Clone, Debug, PartialEq)]
pub struct Fit {
    /// a side of the map, metres
    pub side: f32,
    /// what the file is across, metres (nothing known: asked for)
    pub across: f32,
    /// grey 0 and 1 in metres
    pub low: f32,
    pub high: f32,
    /// heights times this
    pub steep: f32,
    /// 0..1
    pub smooth: f32,
    /// quarter turns to the right
    pub turn: u8,
    /// the map's middle, metres east and south of the file's
    pub east: f32,
    pub south: f32,
    /// how far apart the heights were measured, when the file is finer than
    /// that (0: as far as its points)
    pub grain: f32,
}

impl Fit {
    pub fn of(h: &Heights) -> Fit {
        let known = h.size();
        let across = known.map_or((h.w - 1) as f32 * 4.0, |s| s.0 as f32);
        let deep = known.map_or(across * (h.h - 1) as f32 / (h.w - 1) as f32, |s| s.1 as f32);
        let side = across.min(deep).min(4096.0);
        Fit { side: (side / 64.0).floor().max(1.0) * 64.0, across: across.clamp(64.0, 200_000.0), low: 0.0, high: 120.0, steep: 1.0, smooth: 0.25, turn: 0, east: 0.0, south: 0.0, grain: 0.0 }
    }

    /// The distance between two points of the ground.
    pub fn cell(&self) -> f32 {
        [1.0f32, 2.0, 4.0, 8.0, 16.0].into_iter().find(|c| self.side / c <= if *c < 2.0 { 1025.0 } else { 1290.0 }).unwrap_or(16.0)
    }
}

/// What came of it: the ground, how high its level 0 is over the sea, and the
/// place on earth of the map's middle.
pub struct Ground {
    pub t: Terrain,
    pub sea: f32,
    pub at: Option<LatLon>,
}

/// Metres east and south of the map's middle -> the file's column and row.
fn to_file(h: &Heights, f: &Fit, middle: Option<LatLon>, x: f64, z: f64) -> (f64, f64) {
    if let (Some(g), Some(c)) = (&h.grid, middle) {
        if let Some(p) = g.pixel(earth(x, -z, c)) {
            return p;
        }
    }
    let step = f.across as f64 / (h.w - 1) as f64;
    let (x, z) = (x + f.east as f64, z + f.south as f64);
    let (x, z) = match f.turn % 4 { 1 => (z, -x), 2 => (-x, -z), 3 => (-z, x), _ => (x, z) };
    (x / step + (h.w - 1) as f64 * 0.5, z / step + (h.h - 1) as f64 * 0.5)
}

/// `at`: where on earth the map's middle is already (roads were there first).
pub fn ground(h: &Heights, f: &Fit, at: Option<LatLon>) -> Ground {
    let middle = at.filter(|_| h.centre().is_some()).or_else(|| h.centre().map(|c| earth(f.east as f64, -f.south as f64, c)));
    let cell = f.cell();
    let n = (f.side / cell).round() as usize + 1;
    let mut full;
    let h = if h.z.iter().any(|v| !v.is_finite()) { full = h.clone(); full.fill_holes(); &full } else { h };
    // the file may be finer than the ground: a mean over what a point stands for
    let (a, b) = (to_file(h, f, middle, 0.0, 0.0), to_file(h, f, middle, cell as f64, 0.0));
    let step = (a.0 - b.0).hypot(a.1 - b.1);
    let taps = (step.ceil() as usize).clamp(1, 6);
    let mut z = vec![0.0f32; n * n];
    let value = |v: f32| (if h.metres { v } else { f.low + (f.high - f.low) * v }) * f.steep;
    let row = |j: usize, out: &mut [f32]| {
        for (i, o) in out.iter_mut().enumerate() {
            let (x, y) = ((i as f64 - (n - 1) as f64 * 0.5) * cell as f64, (j as f64 - (n - 1) as f64 * 0.5) * cell as f64);
            let (mut s, mut k) = (0.0, 0.0);
            for q in 0..taps * taps {
                let d = |v: usize| ((v as f64 + 0.5) / taps as f64 - 0.5) * cell as f64;
                let p = to_file(h, f, middle, x + d(q % taps), y + d(q / taps));
                // (past the file's edge its last heights go on)
                if let Some(v) = h.at(p.0.clamp(0.0, (h.w - 1) as f64), p.1.clamp(0.0, (h.h - 1) as f64)) {
                    s += v;
                    k += 1.0;
                }
            }
            *o = value(if k > 0.0 { s / k } else { 0.0 });
        }
    };
    let threads = 3usize.min(n);
    std::thread::scope(|s| {
        for (k, part) in z.chunks_mut(n.div_ceil(threads) * n).enumerate() {
            let row = &row;
            s.spawn(move || part.chunks_mut(n).enumerate().for_each(|(j, r)| row(k * n.div_ceil(threads) + j, r)));
        }
    });
    // steps of a coarse or 8 bit file go; the metres it reaches grow with it
    let reach = f.smooth * f.smooth * 40.0 + if f.smooth > 0.0 { (1.0 / step.max(1e-6)) as f32 * cell * 0.5 } else { 0.0 };
    blur(&mut z, n, (reach / cell).min(40.0));
    // level 0 at the map's middle: heights of the sea are far from what a car is
    let sea = z[n / 2 * n + n / 2].round();
    let mut t = Terrain::flat(n, n, cell, 0.0, 0);
    // steep land is rock, the rest grass
    t.fill(|i, j| {
        let g = |i: usize, j: usize| z[j.min(n - 1) * n + i.min(n - 1)];
        let slope = ((g(i + 1, j) - g(i.saturating_sub(1), j)).hypot(g(i, j + 1) - g(i, j.saturating_sub(1)))) / (2.0 * cell);
        (z[j * n + i] - sea, if slope > 0.85 { 5 } else { 0 })
    });
    Ground { t, sea, at: middle }
}

/// Three box means are as good as a bell: `r` points wide.
fn blur(z: &mut Vec<f32>, n: usize, r: f32) {
    if r < 0.3 {
        return;
    }
    let mut out = vec![0.0f32; n * n];
    for _ in 0..3 {
        for flip in 0..2 {
            let at = |a: usize, b: usize| if flip == 0 { a * n + b } else { b * n + a };
            let (k, part) = (r as usize, r.fract());
            for a in 0..n {
                let g = |b: isize| z[at(a, b.clamp(0, n as isize - 1) as usize)];
                let mut s: f32 = (-(k as isize)..=k as isize).map(|b| g(b)).sum();
                for b in 0..n as isize {
                    let edge = (g(b - k as isize - 1) + g(b + k as isize + 1)) * part;
                    out[at(a, b as usize)] = (s + edge) / (2.0 * k as f32 + 1.0 + 2.0 * part);
                    s += g(b + k as isize + 1) - g(b - k as isize);
                }
            }
            std::mem::swap(z, &mut out);
        }
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A hill 100 m high in the middle of 0..1 squared.
    pub fn hill(x: f64, y: f64) -> f64 {
        100.0 * (-((x - 0.5).powi(2) + (y - 0.5).powi(2)) * 12.0).exp() + 20.0 * x
    }

    fn le(v: &mut Vec<u8>, n: u64, bytes: usize) {
        v.extend_from_slice(&n.to_le_bytes()[..bytes]);
    }

    /// A GeoTIFF: f32 or i16, plain or deflated with a predictor, in tiles or strips.
    pub fn make_tiff(w: usize, h: usize, f: impl Fn(usize, usize) -> f64, float: bool, comp: u16, pred: u16, tile: usize, geo: Option<(&str, u16, [f64; 4])>) -> Vec<u8> {
        let bs = if float { 4 } else { 2 };
        let (tw, th) = if tile > 0 { (tile, tile) } else { (w, 7) };
        let mut parts = Vec::new();
        for cy in 0..h.div_ceil(th) {
            for cx in 0..w.div_ceil(tw) {
                let rows = if tile > 0 { th } else { th.min(h - cy * th) };
                let mut d = Vec::new();
                for y in 0..rows {
                    let v: Vec<f64> = (0..tw).map(|x| f((cx * tw + x).min(w - 1), (cy * th + y).min(h - 1))).collect();
                    let mut line = Vec::new();
                    for q in &v {
                        if float { line.extend_from_slice(&(*q as f32).to_le_bytes()) } else { line.extend_from_slice(&(*q as i16).to_le_bytes()) }
                    }
                    if pred == 2 {
                        for i in (1..tw).rev() {
                            let g = |i: usize| i16::from_le_bytes([line[i * 2], line[i * 2 + 1]]);
                            let k = g(i).wrapping_sub(g(i - 1)).to_le_bytes();
                            line[i * 2..i * 2 + 2].copy_from_slice(&k);
                        }
                    } else if pred == 3 {
                        let mut s = vec![0u8; line.len()];
                        for i in 0..tw {
                            for k in 0..4 {
                                s[(3 - k) * tw + i] = line[i * 4 + k];
                            }
                        }
                        for i in (1..s.len()).rev() {
                            s[i] = s[i].wrapping_sub(s[i - 1]);
                        }
                        line = s;
                    }
                    d.extend(line);
                }
                if comp == 8 {
                    use std::io::Write;
                    let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::fast());
                    z.write_all(&d).unwrap();
                    d = z.finish().unwrap();
                }
                parts.push(d);
            }
        }
        let mut b = b"II*\0\0\0\0\0".to_vec();
        let mut offs = Vec::new();
        for p in &parts {
            offs.push(b.len() as u64);
            b.extend_from_slice(p);
        }
        let mut tags: Vec<(u16, u16, Vec<u8>, u32)> = Vec::new();
        let mut put = |t: u16, kind: u16, v: &[f64]| {
            let mut d = Vec::new();
            for x in v {
                match kind { 3 => le(&mut d, *x as u64, 2), 4 => le(&mut d, *x as u64, 4), _ => d.extend_from_slice(&x.to_le_bytes()) }
            }
            tags.push((t, kind, d, v.len() as u32));
        };
        put(256, 4, &[w as f64]);
        put(257, 4, &[h as f64]);
        put(258, 3, &[bs as f64 * 8.0]);
        put(259, 3, &[comp as f64]);
        let o: Vec<f64> = offs.iter().map(|v| *v as f64).collect();
        let l: Vec<f64> = parts.iter().map(|p| p.len() as f64).collect();
        if tile == 0 {
            put(273, 4, &o);
            put(278, 4, &[th as f64]);
            put(279, 4, &l);
        }
        put(317, 3, &[pred as f64]);
        if tile > 0 {
            put(322, 4, &[tw as f64]);
            put(323, 4, &[th as f64]);
            put(324, 4, &o);
            put(325, 4, &l);
        }
        put(339, 3, &[if float { 3.0 } else { 2.0 }]);
        if let Some((kind, epsg, [x, y, dx, dy])) = geo {
            put(33550, 12, &[dx, dy, 0.0]);
            put(33922, 12, &[0.0, 0.0, 0.0, x, y, 0.0]);
            let k = if kind == "deg" { [1024.0, 0.0, 1.0, 2.0, 2048.0, 0.0, 1.0, epsg as f64] } else { [1024.0, 0.0, 1.0, 1.0, 3072.0, 0.0, 1.0, epsg as f64] };
            put(34735, 3, &[&[1.0, 1.0, 0.0, 2.0][..], &k].concat());
        }
        let mut blobs = Vec::new();
        for (_, _, d, _) in &tags {
            blobs.push(b.len() as u32);
            if d.len() > 4 {
                b.extend_from_slice(d);
            }
        }
        let ifd = b.len() as u32;
        b[4..8].copy_from_slice(&ifd.to_le_bytes());
        le(&mut b, tags.len() as u64, 2);
        for ((t, k, d, n), at) in tags.iter().zip(blobs) {
            le(&mut b, *t as u64, 2);
            le(&mut b, *k as u64, 2);
            le(&mut b, *n as u64, 4);
            if d.len() > 4 { le(&mut b, at as u64, 4) } else { let mut q = d.clone(); q.resize(4, 0); b.extend(q) }
        }
        le(&mut b, 0, 4);
        b
    }

    #[test]
    fn utm_goes_there_and_back() {
        // the Eiffel tower: 448 252 E, 5 411 954 N in zone 31
        let p = LatLon { lat: 48.85837, lon: 2.294481 };
        let (x, y) = to_utm(p, 31, false);
        assert!((x - 448_252.0).abs() < 5.0 && (y - 5_411_943.0).abs() < 15.0, "{x} {y}");
        for (lat, lon, z, s) in [(50.33, 6.94, 32, false), (-33.4, 149.55, 55, true), (0.5, 4.2, 31, false)] {
            let (x, y) = to_utm(LatLon { lat, lon }, z, s);
            let q = from_utm(x, y, z, s);
            assert!((q.lat - lat).abs() < 1e-7 && (q.lon - lon).abs() < 1e-7, "{q:?}");
        }
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let q = earth(1500.0, -2300.0, c);
        let (e, n) = local(q, c);
        assert!((e - 1500.0).abs() < 1e-6 && (n + 2300.0).abs() < 1e-6);
        // and it is what the zone's metres say
        let (a, b) = (to_utm(c, 32, false), to_utm(q, 32, false));
        assert!(((a.0 - b.0).hypot(a.1 - b.1) - 1500f64.hypot(2300.0)).abs() < 2.0);
    }

    #[test]
    fn every_kind_of_tiff_gives_the_same_heights() {
        let f = |x: usize, y: usize| hill(x as f64 / 99.0, y as f64 / 79.0).round();
        for (float, comp, pred, tile) in [(true, 1, 1, 0), (true, 8, 3, 32), (true, 8, 1, 0), (false, 1, 1, 0), (false, 8, 2, 16), (false, 1, 2, 0)] {
            let b = make_tiff(100, 80, f, float, comp, pred, tile, Some(("utm", 32632, [350_000.0, 5_580_000.0, 10.0, 10.0])));
            let h = tiff(&b).unwrap();
            assert_eq!((h.w, h.h, h.metres), (100, 80, true));
            for (x, y) in [(0, 0), (99, 79), (50, 40), (31, 32), (33, 17)] {
                assert_eq!(h.z[y * 100 + x] as f64, f(x, y), "{float} {comp} {pred} {tile} at {x} {y}");
            }
            let s = h.size().unwrap();
            assert!((s.0 - 990.0).abs() < 1.5 && (s.1 - 790.0).abs() < 1.5, "{s:?}");
            assert_eq!(h.grid.unwrap().sys, Sys::Utm(32, false));
        }
        // cut off anywhere it says so, and never falls over
        let b = make_tiff(40, 30, f, true, 8, 3, 16, None);
        for n in (0..b.len()).step_by(7) {
            let _ = tiff(&b[..n]);
        }
        let mut c = b.clone();
        for k in 0..b.len() {
            c[k] ^= 0xa5;
            let _ = tiff(&c);
            c[k] = b[k];
        }
    }

    #[test]
    fn lzw_and_packbits_unpack() {
        // "-----A---B" as TIFF's writers pack it: codes of 9 bits
        let codes = [256u32, 45, 258, 258, 65, 259, 66, 257];
        let (mut acc, mut n, mut b) = (0u32, 0, Vec::new());
        for c in codes {
            acc = acc << 9 | c;
            n += 9;
            while n >= 8 {
                b.push((acc >> (n - 8)) as u8);
                n -= 8;
                acc &= (1 << n) - 1;
            }
        }
        b.push((acc << (8 - n)) as u8);
        assert_eq!(lzw(&b, 100), b"-----A---B");
        assert_eq!(packbits(&[0xfe, 0xaa, 0x02, 0x80, 0x00, 0x2a, 0xfd, 0xaa], 100), [0xaa, 0xaa, 0xaa, 0x80, 0x00, 0x2a, 0xaa, 0xaa, 0xaa, 0xaa]);
    }

    #[test]
    fn text_srtm_raw_and_pictures() {
        let d = super::super::project::tmp("land");
        std::fs::create_dir_all(&d).unwrap();
        let n = 41usize;
        let f = |x: usize, y: usize| hill(x as f64 / 40.0, y as f64 / 40.0);
        // .asc with a hole
        let mut t = String::from("ncols 41\nnrows 41\nxllcorner 1000\nyllcorner 2000\ncellsize 25\nNODATA_value -9999\n");
        for y in 0..n {
            t += &(0..n).map(|x| if (x, y) == (3, 3) { "-9999".into() } else { format!("{:.3}", f(x, y)) }).collect::<Vec<_>>().join(" ");
            t.push('\n');
        }
        std::fs::write(d.join("a.asc"), &t).unwrap();
        let mut h = read(&d.join("a.asc"), None).unwrap();
        assert!((h.size().unwrap().0 - 1000.0).abs() < 1e-6 && h.z[3 * n + 3].is_nan() && (h.z[20 * n + 20] - f(20, 20) as f32).abs() < 0.01);
        h.fill_holes();
        assert!((h.z[3 * n + 3] - f(3, 3) as f32).abs() < 3.0);
        assert!(read(&d.join("nothing.asc"), None).is_err());
        std::fs::write(d.join("b.asc"), &t[..t.len() / 2]).unwrap();
        assert!(read(&d.join("b.asc"), None).unwrap_err().contains("ends after"));
        // a seam with heights from nowhere in it: a hole; a steep hill is none
        std::fs::write(d.join("c.asc"), t.replace(&format!("{:.3}", f(20, 20)), "-6907.6")).unwrap();
        let h = read(&d.join("c.asc"), None).unwrap();
        assert!(h.z[20 * n + 20].is_nan() && h.z.iter().filter(|v| v.is_nan()).count() < 9, "{}", h.z.iter().filter(|v| v.is_nan()).count());
        // .hgt: its name is its place
        let b: Vec<u8> = (0..n * n).flat_map(|k| (f(k % n, k / n) as i16).to_be_bytes()).collect();
        std::fs::write(d.join("N50E006.hgt"), &b).unwrap();
        let h = read(&d.join("N50E006.hgt"), None).unwrap();
        let c = h.centre().unwrap();
        assert!((c.lat - 50.5).abs() < 1e-9 && (c.lon - 6.5).abs() < 1e-9);
        let s = h.size().unwrap();
        assert!((s.1 - 111_250.0).abs() < 300.0 && (s.0 - 70_900.0).abs() < 400.0, "{s:?}");
        // .r16, square and not
        let b: Vec<u8> = (0..n * n).flat_map(|k| ((f(k % n, k / n) * 500.0) as u16).to_le_bytes()).collect();
        std::fs::write(d.join("x.r16"), &b).unwrap();
        assert_eq!(need(&d.join("x.r16")), Need::Size(41, 41));
        assert!(!read(&d.join("x.r16"), None).unwrap().metres);
        std::fs::write(d.join("y.raw"), vec![0u8; 60 * 40 * 2]).unwrap();
        assert_eq!(need(&d.join("y.raw")), Need::Size(50, 48));
        assert!(read(&d.join("y.raw"), Some((100, 100))).is_err());
        // .png, 16 bit
        let b: Vec<u8> = (0..n * n).flat_map(|k| ((f(k % n, k / n) * 500.0) as u16).to_be_bytes()).collect();
        let mut e = png::Encoder::new(std::fs::File::create(d.join("p.png")).unwrap(), n as u32, n as u32);
        e.set_color(png::ColorType::Grayscale);
        e.set_depth(png::BitDepth::Sixteen);
        e.write_header().unwrap().write_image_data(&b).unwrap();
        let h = read(&d.join("p.png"), None).unwrap();
        assert!((h.z[20 * n + 20] - f(20, 20) as f32 * 500.0 / 65535.0).abs() < 1e-4);
        // and it becomes ground: as wide and high as asked for
        let fit = Fit { across: 1000.0, side: 640.0, low: 10.0, high: 10.0 + 65535.0 / 500.0, smooth: 0.0, ..Fit::of(&h) };
        let g = ground(&h, &fit, None);
        assert_eq!((g.t.nx, g.t.cell), (641, 1.0));
        let m = g.t.h(320, 320) + g.sea;
        assert!((m - 10.0 - f(20, 20) as f32).abs() < 0.3, "{m}");
        // 250 m east of the middle is a quarter of the file further
        let e = g.t.sample(250.0, 0.0).unwrap().0 + g.sea;
        assert!((e - 10.0 - f(30, 20) as f32).abs() < 0.5, "{e} {}", f(30, 20));
        // turned to the right, what was in the north is in the east
        let g = ground(&h, &Fit { turn: 1, ..fit }, None);
        let e = g.t.sample(250.0, 0.0).unwrap().0 + g.sea;
        assert!((e - 10.0 - f(20, 10) as f32).abs() < 0.5, "{e} {}", f(20, 10));
        std::fs::remove_dir_all(&d).unwrap();
    }
}
