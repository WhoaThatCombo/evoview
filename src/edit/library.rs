//! The things that can be put on a map. The builder says what there is
//! (library.json: docs/TRACK_EDITOR.md); without it these stand-ins of the
//! same names are drawn.
//!
//! A shape stands on y = 0 and looks along +z; right is -x. A `chain` (rails,
//! walls, fences) runs along z in pieces `spacing` long and looks along +x: in
//! a row it faces the left of the way the row is drawn.

use super::mesh::{mat, rgb, Mesh};
use glam::{Mat4, Vec3};
use serde_json::Value;
use std::path::Path;
use std::sync::Arc;

pub struct Asset {
    pub id: String,
    pub name: String,
    pub group: String,
    pub size: Vec3,
    pub mesh: Mesh,
    /// a car hits it
    pub solid: bool,
    /// in a row: how far apart (0: no usual way)
    pub spacing: f32,
    pub chain: bool,
    /// a plant or a rock: woods are made of them
    pub wild: bool,
    /// what a car runs into: a box round each of its bodies that comes down
    /// to a car's height (a gantry's posts, not its beam)
    pub hits: Vec<(Vec3, Vec3)>,
    /// its corners
    pub lo: Vec3,
    pub hi: Vec3,
    /// its little picture, made the first time it is wanted
    pub icon: std::sync::OnceLock<Icon>,
}

/// A small picture of a thing: runs of one colour (row, from, to), red, green,
/// blue and how much of it is covered.
pub type Icon = Vec<(u8, u8, u8, [u8; 4])>;
pub const ICON: (usize, usize) = (44, 38);

impl Asset {
    /// Its picture, from a little above and to one side, every triangle of it.
    pub fn icon(&self) -> &Icon {
        self.icon.get_or_init(|| {
            const FINE: usize = 3;
            let (w, h) = (ICON.0 * FINE, ICON.1 * FINE);
            let turn = |p: Vec3| {
                let (x, z) = (p.x * 0.82 + p.z * 0.57, -p.x * 0.57 + p.z * 0.82);
                Vec3::new(x, -p.y * 0.96 + z * 0.28, z * 0.96 + p.y * 0.28)
            };
            let p: Vec<Vec3> = self.mesh.v.iter().map(|v| turn(v.p.into())).collect();
            let (lo, hi) = p.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(*v), b.max(*v)));
            let k = ((w - 2) as f32 / (hi.x - lo.x).max(0.01)).min((h - 2) as f32 / (hi.y - lo.y).max(0.01));
            let at = |v: Vec3| Vec3::new(w as f32 * 0.5 + (v.x - (lo.x + hi.x) * 0.5) * k, h as f32 * 0.5 + (v.y - (lo.y + hi.y) * 0.5) * k, v.z);
            let mut px = vec![(f32::MIN, [0.0f32; 3]); w * h];
            for t in self.mesh.i.chunks_exact(3) {
                let v = [0, 1, 2].map(|i| &self.mesh.v[t[i] as usize]);
                let q = [0, 1, 2].map(|i| at(p[t[i] as usize]));
                let n = (Vec3::from(v[1].p) - Vec3::from(v[0].p)).cross(Vec3::from(v[2].p) - Vec3::from(v[0].p)).normalize_or_zero();
                let d = (q[1].x - q[0].x) * (q[2].y - q[0].y) - (q[2].x - q[0].x) * (q[1].y - q[0].y);
                if d.abs() < 1e-5 {
                    continue;
                }
                let l = (0.45 + 0.75 * n.dot(Vec3::new(0.35, 0.8, 0.45)).max(0.0)) * 1.5;
                let col = [0, 1, 2].map(|i| v[0].c[i] as f32 / 255.0 * l + 0.015);
                let (x0, x1) = (q[0].x.min(q[1].x).min(q[2].x).floor().max(0.0) as usize, q[0].x.max(q[1].x).max(q[2].x).ceil().min(w as f32 - 1.0) as usize);
                let (y0, y1) = (q[0].y.min(q[1].y).min(q[2].y).floor().max(0.0) as usize, q[0].y.max(q[1].y).max(q[2].y).ceil().min(h as f32 - 1.0) as usize);
                // (thin bars do not fall between the points)
                let near = -(0.35 * ((q[1] - q[0]).truncate().length().max((q[2] - q[0]).truncate().length())) / d.abs()).min(0.5);
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        let (ex, ey) = (x as f32 + 0.5 - q[0].x, y as f32 + 0.5 - q[0].y);
                        let a = (ex * (q[2].y - q[0].y) - (q[2].x - q[0].x) * ey) / d;
                        let b = ((q[1].x - q[0].x) * ey - ex * (q[1].y - q[0].y)) / d;
                        if a < near || b < near || a + b > 1.0 - near {
                            continue;
                        }
                        let z = q[0].z + (q[1].z - q[0].z) * a + (q[2].z - q[0].z) * b;
                        if z > px[y * w + x].0 {
                            px[y * w + x] = (z, col);
                        }
                    }
                }
            }
            let mut out: Icon = Vec::new();
            for y in 0..ICON.1 {
                for x in 0..ICON.0 {
                    let (mut c, mut n) = ([0.0f32; 3], 0.0f32);
                    for i in 0..FINE * FINE {
                        let q = px[(y * FINE + i / FINE) * w + x * FINE + i % FINE];
                        if q.0 > f32::MIN {
                            (0..3).for_each(|k| c[k] += q.1[k]);
                            n += 1.0;
                        }
                    }
                    if n == 0.0 {
                        continue;
                    }
                    let c = [c[0] / n, c[1] / n, c[2] / n, n / (FINE * FINE) as f32].map(|v| (v.min(1.0) * 255.0) as u8);
                    match out.last_mut() {
                        Some(l) if l.0 as usize == y && l.2 as usize == x && (0..4).all(|k| l.3[k].abs_diff(c[k]) < 7) => l.2 += 1,
                        _ => out.push((y as u8, x as u8, x as u8 + 1, c)),
                    }
                }
            }
            out
        })
    }
}

pub struct Library {
    pub assets: Vec<Arc<Asset>>,
}

pub const GROUPS: &[&str] = &["Barriers", "Track", "Signs", "Pits", "Buildings", "Plants", "Rocks", "Lights", "Bridges", "Small things"];

impl Library {
    pub fn get(&self, id: &str) -> Option<(usize, &Arc<Asset>)> {
        self.assets.iter().enumerate().find(|(_, a)| a.id == id)
    }

    pub fn groups(&self) -> Vec<String> {
        let mut g: Vec<String> = Vec::new();
        for k in GROUPS {
            if self.assets.iter().any(|a| a.group == *k) {
                g.push(k.to_string());
            }
        }
        for a in &self.assets {
            if !g.contains(&a.group) {
                g.push(a.group.clone());
            }
        }
        g
    }

    /// The builder's library.json where there is one, else the stand-ins;
    /// and the project's own shapes (assets\*.obj).
    pub fn load(project: &Path) -> Library {
        let mut at: Vec<std::path::PathBuf> = Vec::new();
        if let Some(p) = crate::envc::var_os("EVOVIEW_MAP_LIBRARY") {
            at.push(p.into());
        }
        if let Some(d) = crate::envc::var_os("EVOVIEW_MAP_BUILDER").and_then(|p| Path::new(&p).parent().map(|d| d.to_path_buf())) {
            at.push(d.join("library.json"));
        }
        at.push(project.join("library.json"));
        at.extend(from_builder());
        let mut lib = None;
        for p in at {
            match std::fs::read(&p) {
                Ok(b) => match read(&b) {
                    Ok(a) => {
                        println!("edit: {} things from {}", a.len(), p.display());
                        lib = Some(Library { assets: a.into_iter().map(Arc::new).collect() });
                        break;
                    }
                    Err(e) => eprintln!("edit: {}: {e}", p.display()),
                },
                Err(_) => {}
            }
        }
        let mut lib = lib.unwrap_or_else(|| Library { assets: stand_ins().into_iter().map(Arc::new).collect() });
        for a in own(project) {
            if lib.get(&a.id).is_none() {
                lib.assets.push(Arc::new(a));
            }
        }
        lib
    }
}

/// Asks the builder for its library, once a build of it.
fn from_builder() -> Option<std::path::PathBuf> {
    let exe = std::path::PathBuf::from(crate::envc::var_os("EVOVIEW_MAP_BUILDER")?);
    let m = std::fs::metadata(&exe).ok()?;
    let when = m.modified().ok()?.duration_since(std::time::UNIX_EPOCH).ok()?.as_secs();
    let out = std::env::temp_dir().join(format!("evoview_map_library_{}_{when}.json", m.len()));
    if !out.is_file() {
        let mut c = std::process::Command::new(&exe);
        c.args(["map", "library"]).arg(&out).stdin(std::process::Stdio::null()).stdout(std::process::Stdio::null()).stderr(std::process::Stdio::null());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            c.creation_flags(0x0800_0000);
        }
        c.status().ok().filter(|s| s.success())?;
    }
    Some(out)
}

fn floats(v: &Value, out: &mut Vec<f32>) {
    match v {
        Value::Array(a) => a.iter().for_each(|v| floats(v, out)),
        v => out.extend(v.as_f64().map(|v| v as f32)),
    }
}

/// library.json: {"assets": [{id, name, group, size, min, max, solid, spacing,
/// chain, mesh {pos [x y z ...], idx [a b c ...], col: r g b a triangle or a
/// vertex, 0..255 or 0..1}}]}.
fn read(b: &[u8]) -> Result<Vec<Asset>, String> {
    let v: Value = serde_json::from_slice(b).map_err(|e| e.to_string())?;
    let list = v.get("assets").or_else(|| v.get("items")).unwrap_or(&v).as_array().ok_or("no list of assets")?;
    let mut out = Vec::new();
    for a in list {
        let s = |k: &str| a.get(k).and_then(|v| v.as_str()).unwrap_or("").to_string();
        let nums = |keys: &[&str]| {
            let mut o = Vec::new();
            if let Some(v) = keys.iter().find_map(|k| a.get(*k).or_else(|| a.get("mesh")?.get(*k))) {
                floats(v, &mut o);
            }
            o
        };
        let id = s("id");
        if id.is_empty() {
            continue;
        }
        let (verts, tris, cols) = (nums(&["pos", "verts", "positions"]), nums(&["idx", "tris", "triangles"]), nums(&["col", "colors", "colours"]));
        // (triangles as corners themselves, nine numbers each)
        let (verts, tris): (Vec<f32>, Vec<usize>) = if verts.is_empty() && tris.len() % 9 == 0 {
            let n = tris.len() / 3;
            (tris, (0..n).collect())
        } else {
            (verts, tris.iter().map(|i| *i as usize).collect())
        };
        let (nt, nv) = (tris.len() / 3, verts.len() / 3);
        let k = if cols.iter().any(|c| *c > 1.0) { 1.0 / 255.0 } else { 1.0 };
        let per = if nt > 0 && cols.len() % nt == 0 && cols.len() / nt >= 3 && cols.len() / nt <= 4 { cols.len() / nt } else { 0 };
        let pv = if per == 0 && nv > 0 && cols.len() % nv == 0 && cols.len() / nv >= 3 { cols.len() / nv } else { 0 };
        // plants are soft: one light over the corners faces share
        let plant = s("group").eq_ignore_ascii_case("plants");
        let mut round: Vec<Vec3> = vec![Vec3::ZERO; if plant { nv } else { 0 }];
        if plant {
            let p = |i: usize| Vec3::new(verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]);
            let mut same: std::collections::HashMap<[i32; 3], Vec3> = Default::default();
            let key = |i: usize| p(i).to_array().map(|x| (x * 100.0).round() as i32);
            for t in tris.chunks_exact(3).filter(|t| t.iter().all(|i| *i < nv)) {
                let n = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
                t.iter().for_each(|i| *same.entry(key(*i)).or_default() += n);
            }
            (0..nv).for_each(|i| round[i] = same.get(&key(i)).copied().unwrap_or(Vec3::Y).normalize_or(Vec3::Y));
        }
        let mut m = Mesh::default();
        for t in 0..nt {
            let ix = [tris[t * 3], tris[t * 3 + 1], tris[t * 3 + 2]];
            if ix.iter().any(|i| *i >= nv) {
                return Err(format!("{id}: a triangle names a point that is not there"));
            }
            let p = ix.map(|i| Vec3::new(verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]));
            let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
            for c in 0..3 {
                let col = match (per, pv) {
                    (0, 0) => [0.5; 3],
                    (0, q) => [0, 1, 2].map(|x| cols[ix[c] * q + x] * k),
                    (q, _) => [0, 1, 2].map(|x| cols[t * q + x] * k),
                };
                // (written as seen on a screen)
                let col = col.map(|c| if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) });
                let v = if plant { m.push(p[c], round[ix[c]], col.map(|c| c * 1.35), mat::LEAF, [0.0; 2], [0.0; 2]) } else { m.push(p[c], n, col, mat::PLAIN, [0.0; 2], [0.0; 2]) };
                m.i.push(v);
            }
        }
        let (lo, hi) = if m.v.is_empty() { (Vec3::ZERO, Vec3::ONE) } else { m.bounds() };
        let size = nums(&["size"]);
        let size = if size.len() >= 3 { Vec3::new(size[0], size[1], size[2]) } else { hi - lo };
        if m.v.is_empty() {
            m.block(Vec3::ZERO, size.max(Vec3::splat(0.05)), [0.45; 3], mat::PLAIN);
        }
        let g = s("group");
        let group = {
            let mut c = g.chars();
            c.next().map_or("Other".into(), |f| f.to_uppercase().chain(c).collect::<String>())
        };
        let name = s("name");
        out.push(Asset {
            name: if name.is_empty() { id.clone() } else { name },
            solid: a.get("solid").and_then(|v| v.as_bool()).unwrap_or(true),
            chain: a.get("chain").and_then(|v| v.as_bool()).unwrap_or(false),
            wild: matches!(group.as_str(), "Plants" | "Rocks"),
            hits: bodies(&m), lo: m.bounds().0, hi: m.bounds().1,
            spacing: a.get("spacing").and_then(|v| v.as_f64()).unwrap_or(0.0) as f32,
            id, group, size, mesh: m, icon: Default::default(),
        });
    }
    if out.is_empty() { Err("no assets in it".into()) } else { Ok(out) }
}

/// The project's own .obj files: corners and faces, colours from the vertex
/// lines where they have them.
fn own(project: &Path) -> Vec<Asset> {
    let Ok(d) = std::fs::read_dir(project.join("assets")) else { return Vec::new() };
    let mut out = Vec::new();
    for p in d.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("obj"))) {
        let Ok(t) = std::fs::read_to_string(&p) else { continue };
        let stem = p.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        let (mut v, mut c, mut m): (Vec<Vec3>, Vec<[f32; 3]>, Mesh) = Default::default();
        for l in t.lines() {
            let mut it = l.split_whitespace();
            match it.next() {
                Some("v") => {
                    let f: Vec<f32> = it.filter_map(|x| x.parse().ok()).collect();
                    if f.len() >= 3 {
                        v.push(Vec3::new(f[0], f[1], f[2]));
                        c.push(if f.len() >= 6 { [f[3], f[4], f[5]] } else { [0.45; 3] });
                    }
                }
                Some("f") => {
                    let ix: Vec<usize> = it.filter_map(|x| {
                        let i: i64 = x.split('/').next()?.parse().ok()?;
                        let i = if i < 0 { v.len() as i64 + i } else { i - 1 };
                        (i >= 0 && (i as usize) < v.len()).then_some(i as usize)
                    }).collect();
                    for k in 1..ix.len().saturating_sub(1) {
                        let t = [ix[0], ix[k], ix[k + 1]];
                        let n = (v[t[1]] - v[t[0]]).cross(v[t[2]] - v[t[0]]).normalize_or_zero();
                        for i in t {
                            let q = m.push(v[i], n, c[i], mat::PLAIN, [0.0; 2], [0.0; 2]);
                            m.i.push(q);
                        }
                    }
                }
                _ => {}
            }
        }
        if m.i.is_empty() {
            eprintln!("edit: {}: no faces in it", p.display());
            continue;
        }
        let (lo, hi) = m.bounds();
        out.push(Asset { id: stem.clone(), name: stem, group: "My own".into(), size: hi - lo, hits: bodies(&m), mesh: m, solid: true, spacing: 0.0, chain: false, wild: false, lo, hi, icon: Default::default() });
    }
    out
}

/// A box round each connected body of a shape that a car can reach.
fn bodies(m: &Mesh) -> Vec<(Vec3, Vec3)> {
    // corners at one place are one
    let mut at: std::collections::HashMap<[i32; 3], usize> = Default::default();
    let mut up: Vec<usize> = Vec::new();
    let id: Vec<usize> = m.v.iter().map(|v| *at.entry(v.p.map(|x| (x * 200.0).round() as i32)).or_insert_with(|| { up.push(up.len()); up.len() - 1 })).collect();
    fn root(up: &mut [usize], mut i: usize) -> usize {
        while up[i] != i {
            up[i] = up[up[i]];
            i = up[i];
        }
        i
    }
    for t in m.i.chunks_exact(3) {
        let a = root(&mut up, id[t[0] as usize]);
        for k in [t[1], t[2]] {
            let b = root(&mut up, id[k as usize]);
            up[b] = a;
        }
    }
    let mut by: std::collections::BTreeMap<usize, (Vec3, Vec3)> = Default::default();
    for (v, i) in m.v.iter().zip(&id) {
        let e = by.entry(root(&mut up, *i)).or_insert((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)));
        *e = (e.0.min(v.p.into()), e.1.max(v.p.into()));
    }
    // (kerb-high and flat ones are driven over)
    let mut b: Vec<(Vec3, Vec3)> = by.into_values().filter(|(lo, hi)| lo.y < 1.1 && hi.y > 0.28).collect();
    if b.len() > 24 {
        b = vec![b.iter().fold(b[0], |a, x| (a.0.min(x.0), a.1.max(x.1)))];
    }
    // one inside another says nothing new
    let all = b.clone();
    b.retain(|x| !all.iter().any(|y| y != x && y.0.cmple(x.0).all() && y.1.cmpge(x.1).all()));
    b
}

fn stand_ins() -> Vec<Asset> {
    let mut out: Vec<Asset> = Vec::new();
    let mut add = |id: &str, name: &str, group: &str, solid: bool, spacing: f32, f: &dyn Fn(&mut Mesh)| {
        let mut m = Mesh::default();
        f(&mut m);
        // (made looking along +z: a chain is turned to +x)
        let chain = group == "Barriers" && spacing > 0.0 || id == "pit_wall";
        if chain {
            let mut n = Mesh::default();
            n.append(&m, Mat4::from_rotation_y(std::f32::consts::FRAC_PI_2));
            m = n;
        }
        let (lo, hi) = m.bounds();
        out.push(Asset { id: id.into(), name: name.into(), group: group.into(), size: hi - lo, hits: bodies(&m), mesh: m, solid, spacing, chain, wild: matches!(group, "Plants" | "Rocks"), lo, hi, icon: Default::default() });
    };
    let (white, red, steel, conc, wood) = (rgb(0xe8e8e4), rgb(0xb3261e), rgb(0x9aa0a6), rgb(0xb0aca4), rgb(0x6b4f34));
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    let v = Vec3::new;
    // ---- barriers: long along x, their front (+z) to the road
    add("armco", "Guard rail", "Barriers", true, 4.0, &|m| {
        for (h, d) in [(0.44, 0.0), (0.6, 0.0)] {
            m.block(v(0.0, h, d), v(4.0, 0.13, 0.05), steel, mat::METAL);
        }
        m.block(v(0.0, 0.56, -0.02), v(4.0, 0.06, 0.03), steel, mat::METAL);
        for p in [-1.0, 1.0] {
            m.block(v(p, 0.0, -0.1), v(0.1, 0.76, 0.12), rgb(0x767b80), mat::METAL);
        }
    });
    add("concrete_barrier", "Concrete barrier", "Barriers", true, 3.0, &|m| {
        m.block(Vec3::ZERO, v(3.0, 0.22, 0.6), conc, mat::CONCRETE);
        m.block(y * 0.22, v(3.0, 0.68, 0.26), conc, mat::CONCRETE);
    });
    add("tyre_wall", "Tyre wall", "Barriers", true, 2.0, &|m| {
        for i in 0..3 {
            for r in 0..2 {
                let p = v(-0.67 + i as f32 * 0.67, 0.0, -0.33 + r as f32 * 0.66);
                let c = if (i + r) % 3 == 0 { white } else if r == 1 && i == 1 { red } else { rgb(0x1b1c1e) };
                m.tube(p, p + y * 1.1, 0.33, 0.33, 10, c, mat::PLAIN);
            }
        }
    });
    add("fence", "Safety fence", "Barriers", true, 3.0, &|m| {
        for p in [-1.45, 1.45] {
            m.tube(x * p, x * p + y * 3.4, 0.05, 0.05, 6, steel, mat::METAL);
        }
        for k in 0..8 {
            m.block(v(0.0, 0.3 + k as f32 * 0.42, 0.0), v(3.0, 0.02, 0.02), steel, mat::METAL);
        }
        for k in 0..10 {
            m.block(v(-1.35 + k as f32 * 0.3, 0.2, 0.0), v(0.02, 3.1, 0.02), steel, mat::METAL);
        }
    });
    add("fence_wood", "Wooden fence", "Barriers", false, 3.0, &|m| {
        for h in [0.45, 0.85] {
            m.block(y * h, v(3.0, 0.12, 0.05), wood, mat::PLAIN);
        }
        m.block(v(-1.45, 0.0, 0.0), v(0.12, 1.1, 0.12), wood, mat::PLAIN);
    });
    // ---- signs
    add("cone", "Cone", "Track", false, 5.0, &|m| {
        m.block(Vec3::ZERO, v(0.4, 0.04, 0.4), rgb(0xe8590c), mat::PLAIN);
        m.tube(y * 0.04, y * 0.35, 0.15, 0.08, 10, rgb(0xe8590c), mat::PLAIN);
        m.tube(y * 0.35, y * 0.52, 0.08, 0.05, 10, white, mat::PLAIN);
        m.tube(y * 0.52, y * 0.7, 0.05, 0.02, 10, rgb(0xe8590c), mat::PLAIN);
    });
    let sign = |m: &mut Mesh, c: [f32; 3], w: f32, h: f32, at: f32| {
        m.tube(Vec3::ZERO, y * (at + h * 0.5), 0.035, 0.035, 6, steel, mat::METAL);
        m.block(v(0.0, at, 0.05), v(w, h, 0.03), white, mat::PLAIN);
        m.block(v(0.0, at + h * 0.12, 0.07), v(w * 0.8, h * 0.76, 0.012), c, mat::PLAIN);
    };
    for (id, name, n) in [("board_50", "50 m board", 1), ("board_100", "100 m board", 2), ("board_150", "150 m board", 3)] {
        add(id, name, "Track", false, 0.0, &|m| {
            sign(m, white, 0.8, 1.2, 0.7);
            for k in 0..n {
                m.block(v(0.0, 0.85 + k as f32 * 0.32, 0.08), v(0.66, 0.16, 0.012), rgb(0x16181b), mat::PLAIN);
            }
        });
    }
    for (id, name, d) in [("sign_bend_left", "Left bend", 1.0f32), ("sign_bend_right", "Right bend", -1.0)] {
        add(id, name, "Signs", false, 0.0, &|m| {
            sign(m, red, 1.2, 0.7, 0.8);
            // (who reads it looks the other way: its left is our right)
            for k in 0..3 {
                let c = v(0.32 - k as f32 * 0.32, 1.15, 0.09);
                m.cuboid(c + y * 0.1, (x + y * d).normalize(), z, v(0.15, 0.05, 0.006), white, mat::PLAIN);
                m.cuboid(c - y * 0.1, (x - y * d).normalize(), z, v(0.15, 0.05, 0.006), white, mat::PLAIN);
            }
        });
    }
    add("sign_limit_50", "50 km/h", "Signs", false, 0.0, &|m| {
        m.tube(Vec3::ZERO, y * 2.3, 0.035, 0.035, 6, steel, mat::METAL);
        m.tube(v(0.0, 2.2, 0.03), v(0.0, 2.2, 0.05), 0.32, 0.32, 18, red, mat::PLAIN);
        m.tube(v(0.0, 2.2, 0.05), v(0.0, 2.2, 0.06), 0.24, 0.24, 18, white, mat::PLAIN);
    });
    add("banner", "Advert banner", "Small things", true, 0.0, &|m| {
        for p in [-3.0, 3.0] {
            m.tube(x * p, x * p + y * 6.0, 0.14, 0.12, 8, steel, mat::METAL);
        }
        m.block(v(0.0, 3.0, 0.15), v(8.0, 3.2, 0.2), rgb(0x2c3e50), mat::PLAIN);
        m.block(v(0.0, 3.2, 0.26), v(7.6, 2.8, 0.02), rgb(0xe2b04a), mat::PLAIN);
    });
    // ---- track side
    add("marshal_post", "Marshal post", "Track", true, 0.0, &|m| {
        m.block(Vec3::ZERO, v(2.2, 0.5, 2.2), conc, mat::CONCRETE);
        for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            m.block(v(a, 0.5, b), v(0.08, 2.1, 0.08), steel, mat::METAL);
        }
        m.block(v(0.0, 0.5, 1.0), v(2.0, 1.0, 0.05), rgb(0xe8590c), mat::PLAIN);
        m.block(y * 2.6, v(2.6, 0.1, 2.6), rgb(0xe8590c), mat::PLAIN);
    });
    add("pit_wall", "Pit wall", "Pits", true, 4.0, &|m| {
        m.block(Vec3::ZERO, v(4.0, 1.0, 0.3), white, mat::CONCRETE);
        m.block(y, v(4.0, 0.1, 0.5), red, mat::PLAIN);
    });
    add("garage", "Garage", "Pits", true, 6.0, &|m| {
        m.block(v(0.0, 0.0, -4.0), v(6.0, 4.2, 8.0), rgb(0xc9ccd0), mat::CONCRETE);
        m.block(v(0.0, 0.0, 0.01), v(4.6, 3.0, 0.05), rgb(0x23262b), mat::PLAIN);
        m.block(v(0.0, 3.1, 0.05), v(6.0, 0.9, 0.12), rgb(0xb3261e), mat::PLAIN);
        m.block(v(0.0, 4.2, -3.6), v(6.0, 0.2, 9.0), rgb(0x4a4f57), mat::PLAIN);
    });
    add("grandstand", "Grandstand", "Buildings", true, 20.0, &|m| {
        for k in 0..9 {
            let h = 1.2 + k as f32 * 0.55;
            m.block(v(0.0, 0.0, -(k as f32) * 0.9), v(20.0, h, 0.9), conc, mat::CONCRETE);
            m.block(v(0.0, h, -(k as f32) * 0.9 - 0.1), v(19.6, 0.4, 0.4), if k % 2 == 0 { rgb(0x2b6cb0) } else { rgb(0xd9d9d6) }, mat::PLAIN);
        }
        for p in [-9.6, 0.0, 9.6] {
            m.block(v(p, 0.0, -8.4), v(0.25, 9.6, 0.25), steel, mat::METAL);
        }
        m.cuboid(v(0.0, 9.6, -4.6), x, (z + y * 0.12).normalize(), v(10.2, 0.1, 5.0), rgb(0x5a6068), mat::PLAIN);
    });
    add("start_gantry", "Start gantry", "Track", true, 0.0, &|m| {
        for p in [-8.5, 8.5] {
            m.block(x * p, v(0.5, 6.6, 0.5), steel, mat::METAL);
        }
        m.block(y * 5.4, v(17.4, 1.2, 0.6), rgb(0x16181b), mat::PLAIN);
        for k in 0..5 {
            let p = v(-1.6 + k as f32 * 0.8, 5.95, 0.31);
            m.tube(p, p + z * 0.06, 0.22, 0.22, 12, [0.9, 0.05, 0.03], mat::GLOW);
        }
    });
    add("tyre_stack", "Tyre stack", "Small things", false, 0.0, &|m| {
        for k in 0..4 {
            m.tube(y * (k as f32 * 0.24), y * (k as f32 * 0.24 + 0.22), 0.33, 0.33, 12, rgb(0x1b1c1e), mat::PLAIN);
        }
    });
    // ---- buildings
    let house = |m: &mut Mesh, s: Vec3, wall: [f32; 3], roof: [f32; 3]| {
        m.block(Vec3::ZERO, v(s.x, s.y, s.z), wall, mat::CONCRETE);
        let (a, h) = (s.x * 0.5 + 0.4, s.y + s.x * 0.32);
        let l = s.z * 0.5 + 0.4;
        let (r0, r1) = (v(0.0, h, l), v(0.0, h, -l));
        for k in [1.0f32, -1.0] {
            let (e0, e1) = (v(a * k, s.y - 0.1, l), v(a * k, s.y - 0.1, -l));
            m.face(if k > 0.0 { [e0, e1, r1, r0] } else { [e1, e0, r0, r1] }, roof, mat::PLAIN);
        }
        for k in [1.0f32, -1.0] {
            let (p, q, t) = (v(-s.x * 0.5 * k, s.y, s.z * 0.5 * k), v(s.x * 0.5 * k, s.y, s.z * 0.5 * k), v(0.0, h - 0.13, s.z * 0.5 * k));
            m.face([p, q, t, t], wall, mat::CONCRETE);
        }
        for f in 0..(s.y / 2.8).max(1.0) as i32 {
            for w in 0..3 {
                for k in [1.0f32, -1.0] {
                    m.block(v(-s.x * 0.32 + w as f32 * s.x * 0.32, 1.0 + f as f32 * 2.8, k * (s.z * 0.5 + 0.01)), v(1.0, 1.2, 0.06), rgb(0x3d4f5f), mat::GLASS);
                }
            }
        }
    };
    add("house_a", "House", "Buildings", true, 0.0, &|m| house(m, v(9.0, 5.6, 11.0), rgb(0xd8cfc0), rgb(0x7a3b2e)));
    add("shed", "Shed", "Buildings", true, 0.0, &|m| house(m, v(5.0, 2.8, 7.0), rgb(0x7d6a52), rgb(0x54585e)));
    add("tower_block", "Tower block", "Buildings", true, 0.0, &|m| {
        m.block(Vec3::ZERO, v(18.0, 42.0, 14.0), rgb(0xb7b2a8), mat::CONCRETE);
        for f in 0..13 {
            for k in [1.0f32, -1.0] {
                m.block(v(0.0, 1.4 + f as f32 * 3.1, 7.0 * k), v(16.4, 1.5, 0.12), rgb(0x34424f), mat::GLASS);
                m.block(v(9.0 * k, 1.4 + f as f32 * 3.1, 0.0), v(0.12, 1.5, 12.4), rgb(0x34424f), mat::GLASS);
            }
        }
    });
    add("petrol_station", "Petrol station", "Buildings", true, 0.0, &|m| {
        for (a, b) in [(-6.0, 3.0), (6.0, 3.0), (-6.0, -3.0), (6.0, -3.0)] {
            m.block(v(a, 0.0, b), v(0.4, 4.6, 0.4), white, mat::METAL);
        }
        m.block(y * 4.6, v(16.0, 0.9, 10.0), white, mat::PLAIN);
        m.block(v(0.0, 4.8, 5.01), v(16.0, 0.5, 0.05), red, mat::PLAIN);
        for p in [-3.5, 3.5] {
            m.block(x * p, v(3.4, 0.16, 1.2), conc, mat::CONCRETE);
            for q in [-0.9, 0.9] {
                m.block(v(p + q, 0.16, 0.0), v(0.8, 1.7, 0.6), rgb(0x2b6cb0), mat::PLAIN);
            }
        }
    });
    // ---- nature
    let tree = |m: &mut Mesh, h: f32, r: f32, c: [f32; 3], seed: u32| {
        m.tube(Vec3::ZERO, y * h * 0.5, 0.16 * r / 2.0, 0.1 * r / 2.0, 7, wood, mat::PLAIN);
        m.ball(y * h * 0.66, v(r, h * 0.3, r), seed, 0.5, c, mat::LEAF);
        m.ball(v(r * 0.5, h * 0.52, r * 0.2), v(r * 0.62, h * 0.19, r * 0.62), seed + 1, 0.5, c.map(|x| x * 0.85), mat::LEAF);
        m.ball(v(-r * 0.45, h * 0.56, -r * 0.3), v(r * 0.65, h * 0.2, r * 0.6), seed + 2, 0.5, c.map(|x| x * 1.1), mat::LEAF);
    };
    add("tree_oak", "Oak", "Plants", true, 9.0, &|m| tree(m, 9.0, 3.0, rgb(0x4c6b2f), 3));
    add("tree_beech", "Beech", "Plants", true, 9.0, &|m| tree(m, 15.0, 3.6, rgb(0x55722f), 11));
    add("tree_spruce", "Spruce", "Plants", true, 6.0, &|m| {
        m.tube(Vec3::ZERO, y * 2.0, 0.22, 0.18, 7, wood, mat::PLAIN);
        for k in 0..5 {
            let (b, r) = (1.5 + k as f32 * 2.3, 2.6 - k as f32 * 0.46);
            m.tube(y * b, y * (b + 3.4), r, 0.05, 9, rgb(0x2f4a2a).map(|c| c * (0.85 + k as f32 * 0.07)), mat::LEAF);
        }
    });
    add("bush", "Bush", "Plants", false, 2.5, &|m| {
        m.ball(y * 0.6, v(1.1, 0.8, 1.0), 5, 0.5, rgb(0x4a662d), mat::LEAF);
        m.ball(v(0.7, 0.4, 0.3), v(0.7, 0.55, 0.7), 8, 0.5, rgb(0x5a7634), mat::LEAF);
    });
    add("rock_big", "Rock", "Rocks", true, 0.0, &|m| m.ball(y * 0.55, v(1.3, 0.9, 1.0), 21, 0.6, rgb(0x8a857c), mat::CONCRETE));
    // ---- street
    add("lamp", "Street lamp", "Lights", true, 30.0, &|m| {
        m.tube(Vec3::ZERO, y * 8.0, 0.09, 0.06, 8, steel, mat::METAL);
        m.cuboid(v(0.0, 8.0, 0.8), x, z, v(0.04, 0.04, 0.85), steel, mat::METAL);
        m.block(v(0.0, 7.88, 1.6), v(0.3, 0.1, 0.8), rgb(0x3a3f46), mat::METAL);
        m.block(v(0.0, 7.85, 1.6), v(0.24, 0.03, 0.7), [1.0, 0.92, 0.75], mat::GLOW);
    });
    add("bollard", "Bollard", "Track", true, 1.5, &|m| {
        m.tube(Vec3::ZERO, y * 0.9, 0.09, 0.09, 10, rgb(0x3a3f46), mat::METAL);
        m.tube(y * 0.7, y * 0.78, 0.093, 0.093, 10, white, mat::PLAIN);
    });
    add("bench", "Bench", "Small things", true, 0.0, &|m| {
        m.block(y * 0.42, v(1.7, 0.06, 0.45), wood, mat::PLAIN);
        m.block(v(0.0, 0.62, -0.22), v(1.7, 0.36, 0.05), wood, mat::PLAIN);
        for p in [-0.7, 0.7] {
            m.block(x * p, v(0.07, 0.42, 0.4), rgb(0x2a2d31), mat::METAL);
        }
    });
    add("bin", "Bin", "Small things", false, 0.0, &|m| m.tube(Vec3::ZERO, y * 0.95, 0.24, 0.28, 12, rgb(0x2f5d43), mat::PLAIN));
    out
}

/// A car-sized stand-in, for places and parked cars.
pub fn car_mesh(col: [f32; 3]) -> Mesh {
    let mut m = Mesh::default();
    let v = Vec3::new;
    m.cuboid(v(0.0, 0.52, 0.0), Vec3::X, Vec3::Z, v(0.9, 0.27, 2.2), col, mat::METAL);
    let (w, t) = (0.8, 0.62);
    let (b, h) = (0.78, 1.34);
    let p = |x: f32, y: f32, z: f32| v(x, y, z);
    // the cabin: narrower and shorter at the top
    let (lo, hi) = ([p(-w, b, -1.5), p(w, b, -1.5), p(w, b, 0.9), p(-w, b, 0.9)], [p(-t, h, -1.0), p(t, h, -1.0), p(t, h, 0.1), p(-t, h, 0.1)]);
    for k in 0..4 {
        let n = (k + 1) % 4;
        m.face([lo[n], lo[k], hi[k], hi[n]], rgb(0x20262c), mat::GLASS);
    }
    m.face([hi[3], hi[2], hi[1], hi[0]], col, mat::METAL);
    for (x, z) in [(-0.8, 1.35), (0.8, 1.35), (-0.8, -1.35), (0.8, -1.35)] {
        m.tube(v(x - 0.11, 0.32, z), v(x + 0.11, 0.32, z), 0.32, 0.32, 14, rgb(0x141517), mat::PLAIN);
    }
    for x in [-0.6, 0.6] {
        m.block(v(x, 0.56, 2.2), v(0.36, 0.12, 0.03), rgb(0xf2f4f6), mat::PLAIN);
        m.block(v(x, 0.6, -2.2), v(0.36, 0.1, 0.03), red_lamp(), mat::PLAIN);
    }
    m
}

fn red_lamp() -> [f32; 3] {
    rgb(0xc01818)
}

pub fn person_mesh(col: [f32; 3]) -> Mesh {
    let mut m = Mesh::default();
    let y = Vec3::Y;
    for x in [-0.1, 0.1] {
        m.tube(Vec3::X * x, Vec3::X * x + y * 0.85, 0.07, 0.09, 7, rgb(0x2f3b52), mat::PLAIN);
    }
    m.tube(y * 0.82, y * 1.45, 0.17, 0.2, 9, col, mat::PLAIN);
    for x in [-0.26f32, 0.26] {
        m.tube(Vec3::new(x, 1.42, 0.0), Vec3::new(x * 1.15, 0.85, 0.05), 0.055, 0.045, 6, col, mat::PLAIN);
    }
    m.ball(Vec3::new(0.0, 1.63, 0.0), Vec3::new(0.1, 0.13, 0.115), 1, 0.0, rgb(0xc89a7a), mat::PLAIN);
    m
}

/// A camera on a stand, looking along +z.
pub fn camera_mesh(col: [f32; 3]) -> Mesh {
    let mut m = Mesh::default();
    m.cuboid(Vec3::ZERO, Vec3::X, Vec3::Z, Vec3::new(0.16, 0.18, 0.3), col, mat::PLAIN);
    m.tube(Vec3::Z * 0.3, Vec3::Z * 0.52, 0.1, 0.15, 12, rgb(0x17191c), mat::PLAIN);
    m.tube(Vec3::new(0.0, 0.26, -0.12), Vec3::new(0.0, 0.26, 0.0), 0.1, 0.1, 12, col, mat::PLAIN);
    m.tube(Vec3::new(0.0, 0.26, 0.05), Vec3::new(0.0, 0.26, 0.17), 0.08, 0.08, 12, col, mat::PLAIN);
    m
}

/// `mesh` drawn at a place: standing up, turned, scaled.
pub fn place(pos: Vec3, yaw: f32, pitch: f32, roll: f32, scale: f32) -> Mat4 {
    place_sized(pos, yaw, pitch, roll, Vec3::splat(scale))
}

/// ... wider, higher or deeper than its shape is.
pub fn place_sized(pos: Vec3, yaw: f32, pitch: f32, roll: f32, size: Vec3) -> Mat4 {
    Mat4::from_scale_rotation_translation(
        size,
        glam::Quat::from_euler(glam::EulerRot::YXZ, yaw.to_radians(), pitch.to_radians(), roll.to_radians()),
        pos,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_library_file_is_read() {
        let j = r#"{"assets":[{"id":"a","name":"A","group":"barriers","size":[1,2,3],"chain":true,"spacing":2,"mesh":{"pos":[0,0,0, 1,0,0, 0,1,0],"idx":[0,1,2],"col":[255,0,0]}},
                    {"id":"b","size":[2,1,2]}]}"#;
        let a = read(j.as_bytes()).unwrap();
        assert_eq!(a.len(), 2);
        assert_eq!((a[0].group.as_str(), a[0].chain, a[0].spacing), ("Barriers", true, 2.0));
        assert_eq!((a[0].mesh.i.len(), a[0].mesh.v[0].c[0], a[0].mesh.v[0].c[1]), (3, 255, 0));
        assert!((a[1].mesh.bounds().1.y - 1.0).abs() < 1e-5, "no triangles: a box of its size");
        assert!(read(br#"{"assets":[{"id":"a","verts":[0,0,0],"tris":[0,1,2]}]}"#).is_err());
    }

    #[test]
    fn stand_ins_are_whole() {
        let l = stand_ins();
        assert!(l.len() > 25);
        // under a start gantry there is room for a car
        let g = l.iter().find(|a| a.id == "start_gantry").unwrap();
        assert_eq!(g.hits.len(), 2);
        assert!(g.hits.iter().all(|h| h.0.x > 5.0 || h.1.x < -5.0));
        let t = l.iter().find(|a| a.id == "tree_oak").unwrap();
        assert!(t.hits.len() == 1 && t.hits[0].1.x < 0.5, "{:?}", t.hits);
        for a in &l {
            assert!(a.size.min_element() > 0.01 && !a.mesh.i.is_empty(), "{}", a.id);
            assert!(a.mesh.bounds().0.y > -0.8, "{} stands on the ground", a.id);
            assert!(!a.solid || !a.hits.is_empty(), "{} can be hit", a.id);
        }
    }
}
