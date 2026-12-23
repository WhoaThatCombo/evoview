//! An AC1 track folder -> what evoview drives on: the collision (the kn5
//! physics meshes, as the game reads them), the surfaces, the spawn spots,
//! the pit boxes, the timing gates and the racing line. Read in place, at
//! load time; nothing is written.
//!
//! The game's rules (rustyAC crates/rustyac-physics track/loader.rs,
//! surfaces.rs, timing.rs, spline.rs):
//! - a physics mesh is a Mesh node (not skinned) whose name starts with a
//!   number other than 0 ("1ROAD", "2GRASS_07", "10WALL"); its vertices are
//!   used as they are in the file - no node transform
//! - its surface is the ONE surfaces.ini KEY its upper-cased name contains;
//!   none, or several: the default surface (grip 1, valid). Keys: the
//!   built-in WALL (a wall: collision category 2), then system/data/
//!   surfaces.ini, then the track's data/surfaces.ini (same keys replace)
//! - helpers are the AC_* nodes, by their own (local) matrix: AC_PIT_n /
//!   AC_START_n / AC_HOTLAP_START_n / AC_TIME_ATTACK_n spawn spots (the car
//!   faces -Z of the node), AC_TIME_n_L/_R the timing gates (0 the line,
//!   the others the sector ends)
//! - ai/fast_lane.ai the racing line, ai/pit_lane.ai the pit lane's.

use super::fastlane;
use super::ini::Ini;
use crate::track::{Collision, SurfaceDef};
use glam::Vec3;
use rustyac_content::kn5::{Kn5, Matrix, NodeClass};
use rustyac_content::track_files::TrackFiles;
use std::collections::{BTreeMap, HashMap};

use std::sync::{Arc, Mutex};

/// The surface of a physics mesh that matches no key (or several).
pub const DEFAULT_SURFACE: &str = "AC1_DEFAULT";

pub struct Track {
    /// "ac1:<folder>[/<layout>]" as asked
    pub name: String,
    pub layout: String,
    pub files: TrackFiles,
    pub collision: Collision,
    pub defs: Vec<SurfaceDef>,
    /// AC_* nodes: name -> local matrix (the first of a name, as the game
    /// finds them)
    pub helpers: Vec<(String, Matrix)>,
    pub line: Option<fastlane::AiLine>,
    pub pit_line: Option<fastlane::AiLine>,
    pub notes: Vec<String>,
}

/// NKUtils::getSectorID: the number a name starts with (wcstol), 0 = none.
pub fn sector_id(name: &str) -> i64 {
    let s = name.trim_start();
    let (neg, s) = match s.as_bytes().first() {
        Some(b'-') => (true, &s[1..]),
        Some(b'+') => (false, &s[1..]),
        _ => (false, s),
    };
    let digits: String = s.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() || digits.len() > 10 {
        return 0;
    }
    let v: i64 = digits.parse().unwrap_or(0);
    if v > i32::MAX as i64 {
        return 0;
    }
    if neg { -v } else { v }
}

/// The surfaces of the game's surfaces.ini format into `out` by key.
pub fn read_surfaces(ini: &Ini, out: &mut BTreeMap<String, SurfaceDef>) {
    for n in 0.. {
        let s = format!("SURFACE_{n}");
        if !ini.has(&s) {
            break;
        }
        let key = ini.str_or(&s, "KEY", "");
        let up = key.to_ascii_uppercase();
        let damping = ini.f32_or(&s, "DAMPING", 0.0);
        let valid = ini.f32_or(&s, "IS_VALID_TRACK", 0.0) != 0.0;
        // evoview's surface types: 0 asphalt, 2 kerb, 3 grass, 4 sand.
        // 3 and 4 are "off" for the lap timer (AC1: IS_VALID_TRACK 0); 4
        // rolls x10 harder in the rig car (AC1's DAMPING drag, roughly)
        let kind = if up.contains("SAND") || up.contains("GRAVEL") || damping >= 0.05 {
            4
        } else if ["KERB", "CURB", "CRB", "RMBL", "RUMBLE"].iter().any(|k| up.contains(k)) {
            2
        } else if !valid || up.contains("GRASS") {
            3
        } else {
            0
        };
        out.insert(key.clone(), SurfaceDef {
            id: key,
            category: 1,
            grip: ini.f32_or(&s, "FRICTION", 1.0),
            sin_height: ini.f32_or(&s, "SIN_HEIGHT", 0.0),
            sin_length: ini.f32_or(&s, "SIN_LENGTH", 0.0),
            damping,
            valid,
            kind,
            wav: Some(ini.str_or(&s, "WAV", "").trim().to_lowercase().trim_end_matches(".wav").to_string()),
            vibration_gain: ini.f32_or(&s, "VIBRATION_GAIN", 0.0),
            vibration_length: ini.f32_or(&s, "VIBRATION_LENGTH", 0.0),
            ..Default::default()
        });
    }
}

/// The key a physics mesh's name picks (None: the default surface).
pub fn surface_key<'a>(keys: &'a [String], name: &str) -> Option<&'a str> {
    let up: String = name.chars().map(|c| c.to_ascii_uppercase()).collect();
    let mut hit = None;
    for k in keys {
        // an empty key is in every name (std::wstring::find)
        if up.contains(k.as_str()) {
            if hit.is_some() {
                return None;
            }
            hit = Some(k.as_str());
        }
    }
    hit
}

/// The layout to load: the one asked for, else the folder's only one, the
/// one named like the folder (ks_nordschleife -> nordschleife), a "main" one
/// (Shutoko: main_layout), the first. What is drawn picks with it too
/// (track.rs): it took <folder>.kn5 alone where that file exists, and
/// Shutoko was an empty world around the whole collision.
pub fn pick_layout(dir: &std::path::Path, asked: Option<&str>) -> String {
    if let Some(l) = asked {
        return l.to_string();
    }
    if dir.join("models.ini").is_file() {
        return String::new();
    }
    let mut lays: Vec<String> = dir.read_dir().map(|rd| rd.flatten().filter_map(|e| {
        let n = e.file_name().to_string_lossy().to_string();
        n.strip_prefix("models_").and_then(|r| r.strip_suffix(".ini")).map(str::to_string)
    }).collect()).unwrap_or_default();
    lays.sort();
    let folder = dir.file_name().map_or(String::new(), |n| n.to_string_lossy().to_lowercase());
    let bare = folder.trim_start_matches("ks_");
    lays.iter().find(|l| l.eq_ignore_ascii_case(bare))
        .or(lays.iter().find(|l| l.to_lowercase().contains("main"))).or(lays.first()).cloned().unwrap_or_default()
}

fn load_uncached(name: &str) -> Result<Track, String> {
    let (folder, layout) = super::parse(name).ok_or_else(|| format!("{name}: not an ac1:<folder>[/<layout>] name"))?;
    let dir = super::track_dir(&folder).ok_or_else(|| format!("{folder}: no such track in the Assetto Corsa install"))?;
    let layout = pick_layout(&dir, layout.as_deref());
    let files = TrackFiles::find_lenient(&dir, &layout)?;
    let mut notes = Vec::new();
    let t0 = std::time::Instant::now();

    // surfaces: the wall, the system's, the track's
    let mut surf: BTreeMap<String, SurfaceDef> = BTreeMap::new();
    surf.insert("WALL".into(), SurfaceDef { id: "WALL".into(), category: 2, grip: 1.0, valid: true, vibration_length: 1.5, ..Default::default() });
    if let Some(root) = super::install() {
        match std::fs::read(root.join("system/data/surfaces.ini")) {
            Ok(b) => read_surfaces(&Ini::parse(&b), &mut surf),
            Err(_) => notes.push("system/data/surfaces.ini missing".into()),
        }
    }
    match std::fs::read(files.data.join("surfaces.ini")) {
        Ok(b) => read_surfaces(&Ini::parse(&b), &mut surf),
        Err(_) => notes.push(format!("{}: no surfaces.ini", files.data.display())),
    }
    let keys: Vec<String> = surf.keys().cloned().collect();

    // the physics meshes + helpers
    let mut c = Collision::default();
    let mut index: HashMap<String, u16> = HashMap::new();
    let mut helpers: Vec<(String, Matrix)> = Vec::new();
    let mut unmatched = 0usize;
    let mut meshes = 0usize;
    let mut tri_mesh: Vec<(usize, Arc<str>)> = Vec::new();
    for m in &files.models {
        // (listed but not installed, marshals or a snow set: the look goes
        // without it too, track.rs)
        if !m.file.is_file() {
            notes.push(format!("{} is missing", m.file.display()));
            continue;
        }
        let kn5 = super::kn5dec::open(&m.file, false)?;
        let mut rd = kn5.reader().map_err(|e| format!("{}: {e}", m.file.display()))?;
        for node in &kn5.nodes {
            let nm = node.name.game_text();
            if nm.starts_with("AC_") && !helpers.iter().any(|h| h.0 == nm) {
                helpers.push((nm.to_string(), node.matrix));
            }
            if node.class != NodeClass::Mesh || sector_id(nm) == 0 {
                continue;
            }
            let Some(mesh) = node.mesh.as_ref().filter(|m| m.vertex_count > 0) else { continue };
            let key = match surface_key(&keys, nm) {
                Some(k) => k.to_string(),
                None => {
                    unmatched += 1;
                    DEFAULT_SURFACE.to_string()
                }
            };
            let si = *index.entry(key.clone()).or_insert_with(|| {
                c.surfaces.push(key.clone());
                (c.surfaces.len() - 1) as u16
            });
            let pos = rd.positions(mesh).map_err(|e| format!("{}: {e}", m.file.display()))?;
            let idx = rd.indices(mesh).map_err(|e| format!("{}: {e}", m.file.display()))?;
            let base = c.verts.len() as u32;
            let nv = pos.len() as u32;
            c.verts.extend(pos);
            for t in idx.chunks_exact(3) {
                if t.iter().any(|&i| i as u32 >= nv) {
                    continue;
                }
                c.tris.push([base + t[0] as u32, base + t[1] as u32, base + t[2] as u32]);
                c.tri_surf.push(si);
            }
            tri_mesh.push((c.tris.len(), Arc::from(format!("{} {nm}", m.file.file_name().map_or(String::new(), |f| f.to_string_lossy().to_string())))));
            meshes += 1;
        }
    }
    if c.tris.is_empty() {
        return Err(format!("{name}: no physics meshes (numbered nodes) in its models"));
    }
    if unmatched > 0 {
        notes.push(format!("{unmatched} physics mesh(es) match no surface key (or several): default surface"));
    }
    let mut defs: Vec<SurfaceDef> = c.surfaces.iter().filter_map(|s| surf.get(s).cloned()).collect();
    defs.push(SurfaceDef { id: DEFAULT_SURFACE.into(), category: 1, grip: 1.0, valid: true, vibration_length: 1.5, ..Default::default() });
    walls(&mut c, &tri_mesh);
    notes.push(format!("{meshes} physics meshes, {} tris, {} walls, {} surfaces, {:.1} s", c.tris.len(), c.walls.len(), c.surfaces.len(), t0.elapsed().as_secs_f32()));
    if surf.values().any(|d| d.damping > 0.0) {
        notes.push("surface DAMPING (sand drag): evoview's sand (kind 4, rolling resistance x10), not AC1's speed drag".into());
    }

    let read_ai = |f: &str| -> Option<fastlane::AiLine> {
        let b = std::fs::read(files.ai.join(f)).ok()?;
        match fastlane::parse(&b) {
            Ok(l) if l.points.len() > 10 => Some(l),
            Ok(_) => None,
            Err(e) => {
                eprintln!("ac1: {f}: {e}");
                None
            }
        }
    };
    let line = read_ai("fast_lane.ai");
    let pit_line = read_ai("pit_lane.ai");
    let mut t = Track { name: name.to_string(), layout, files, collision: c, defs, helpers, line, pit_line, notes };
    if t.line.is_none() {
        let mut made = super::makeline::make(&t);
        if let Some(m) = made.as_mut() {
            // the other layout's timing gates with its line
            t.helpers.append(&mut m.2);
        }
        t.notes.push(made.as_ref().map_or_else(|| "no ai/fast_lane.ai: no racing line (no AI, laps from the timing gates only)".into(), |m| m.1.clone()));
        t.line = made.map(|m| m.0);
    } else if let Some(l) = super::makeline::trim(&t) {
        t.notes.push(format!("ai/fast_lane.ai runs through the barriers at the road's ends: {} of its {} points kept", l.points.len(), t.line.as_ref().map_or(0, |l| l.points.len())));
        t.line = Some(l);
    }
    Ok(t)
}

/// load.rs build_collision's "walls 1": each near-vertical triangle as its
/// longest XZ edge with its height range; tall ones sliced every metre.
fn walls(c: &mut Collision, tri_mesh: &[(usize, Arc<str>)]) {
    let n_tris = c.tris.len();
    let mut mi = 0usize;
    for ti in 0..n_tris {
        while mi + 1 < tri_mesh.len() && ti >= tri_mesh[mi].0 {
            mi += 1;
        }
        let src = tri_mesh.get(mi).map_or_else(|| Arc::from("?"), |m| m.1.clone());
        let t = c.tris[ti];
        let p = t.map(|i| c.verts[i as usize]);
        let e1 = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
        let e2 = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
        let n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if l < 1e-9 || n[1].abs() / l > 0.35 {
            continue;
        }
        let mut best = (0.0f32, 0usize, 1usize);
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let d = (p[a][0] - p[b][0]).powi(2) + (p[a][2] - p[b][2]).powi(2);
            if d > best.0 {
                best = (d, a, b);
            }
        }
        if best.0 < 0.01 {
            continue;
        }
        let ylo = p[0][1].min(p[1][1]).min(p[2][1]);
        let yhi = p[0][1].max(p[1][1]).max(p[2][1]);
        if yhi - ylo < 0.25 {
            continue;
        }
        // a sliver along a slope (a kerb's edge strip on a hill: 7 m long,
        // its y range 0.58 m from the slope alone) is no wall: the face's
        // own height is twice its area over its length in XZ (Imola's
        // 18KERB002 stopped the AC1 lap dead at 84 km/h every lap)
        if l / best.0.sqrt() < 0.25 {
            continue;
        }
        let surf = c.tri_surf[ti];
        // a face that runs up a hill: in pieces, each with its own height
        // range. Its whole range over its whole length stood 0.6 m out of
        // the road above it (a grass skirt under Akagi's hairpin stopped
        // every car there)
        let rise = yhi - ylo - l / best.0.sqrt();
        if yhi - ylo <= 2.0 && rise > 0.2 {
            let n = (rise / 0.2).ceil().min(12.0) as usize;
            for k in 0..n {
                let (u0, u1) = (k as f32 / n as f32, (k + 1) as f32 / n as f32);
                let Some((lo, hi)) = y_between(&p, best.1, best.2, u0, u1).filter(|y| y.1 - y.0 > 0.05) else { continue };
                let at = |u: f32, i: usize| p[best.1][i] + (p[best.2][i] - p[best.1][i]) * u;
                c.walls.push([at(u0, 0), at(u0, 2), at(u1, 0), at(u1, 2), lo, hi]);
                c.wall_src.push(src.clone());
                c.wall_surf.push(surf);
            }
        } else if yhi - ylo <= 2.0 {
            c.walls.push([p[best.1][0], p[best.1][2], p[best.2][0], p[best.2][2], ylo, yhi]);
            c.wall_src.push(src);
            c.wall_surf.push(surf);
        } else {
            let mut h = ylo + 0.5;
            while h < yhi {
                let mut pts: Vec<[f32; 2]> = Vec::new();
                for (a, b) in [(0usize, 1usize), (1, 2), (2, 0)] {
                    let (ya, yb) = (p[a][1], p[b][1]);
                    if (ya - h) * (yb - h) <= 0.0 && (ya - yb).abs() > 1e-6 {
                        let t = (h - ya) / (yb - ya);
                        pts.push([p[a][0] + (p[b][0] - p[a][0]) * t, p[a][2] + (p[b][2] - p[a][2]) * t]);
                    }
                }
                if pts.len() >= 2 {
                    let (q0, q1) = (pts[0], pts[1]);
                    if (q0[0] - q1[0]).powi(2) + (q0[1] - q1[1]).powi(2) > 1e-4 {
                        c.walls.push([q0[0], q0[1], q1[0], q1[1], (h - 0.5).max(ylo), (h + 0.5).min(yhi)]);
                        c.wall_src.push(src.clone());
                        c.wall_surf.push(surf);
                    }
                }
                h += 1.0;
            }
        }
    }
}

/// The height range of the triangle `p` between `u0` and `u1` of the way
/// from its corner `a` to its corner `b` in plan.
fn y_between(p: &[[f32; 3]; 3], a: usize, b: usize, u0: f32, u1: f32) -> Option<(f32, f32)> {
    let d = [p[b][0] - p[a][0], p[b][2] - p[a][2]];
    let u = p.map(|q| ((q[0] - p[a][0]) * d[0] + (q[2] - p[a][2]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-9));
    let mut y: Option<(f32, f32)> = None;
    for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
        let (i, j) = if u[i] <= u[j] { (i, j) } else { (j, i) };
        let (s, e) = (u[i].max(u0), u[j].min(u1));
        if s > e {
            continue;
        }
        for v in [s, e] {
            let f = if u[j] - u[i] > 1e-6 { (v - u[i]) / (u[j] - u[i]) } else { 0.0 };
            let q = p[i][1] + (p[j][1] - p[i][1]) * f;
            y = Some(y.map_or((q, q), |r| (r.0.min(q), r.1.max(q))));
        }
        if u[j] - u[i] <= 1e-6 {
            y = y.map(|r| (r.0.min(p[j][1]), r.1.max(p[j][1])));
        }
    }
    y
}

static CACHE: Mutex<Option<(String, Arc<Track>)>> = Mutex::new(None);

/// The track of an `ac1:` name, read once per run.
pub fn load(name: &str) -> Result<Arc<Track>, String> {
    let key = name.to_ascii_lowercase();
    let mut g = CACHE.lock().unwrap();
    if let Some((k, t)) = g.as_ref() {
        if *k == key {
            return Ok(t.clone());
        }
    }
    let t = Arc::new(load_uncached(name)?);
    for n in &t.notes {
        println!("ac1 track: {n}");
    }
    *g = Some((key, t.clone()));
    Ok(t)
}

impl Track {
    /// A Collision sharing this one's buffers (cheap).
    pub fn collision(&self) -> Collision {
        let c = &self.collision;
        Collision {
            verts: c.verts.clone(),
            tris: c.tris.clone(),
            tri_surf: c.tri_surf.clone(),
            surfaces: c.surfaces.clone(),
            walls: c.walls.clone(),
            wall_src: c.wall_src.clone(),
            wall_surf: c.wall_surf.clone(),
            terrain: c.terrain.clone(),
        }
    }

    pub fn helper(&self, name: &str) -> Option<&Matrix> {
        self.helpers.iter().find(|h| h.0 == name).map(|h| &h.1)
    }

    /// A spawn set ("PIT", "START", "HOTLAP_START", "TIME_ATTACK"):
    /// position and heading (yaw = atan2(fwd.x, fwd.z)) of each slot.
    pub fn spawns(&self, set: &str) -> Vec<(Vec3, f32)> {
        let mut out = Vec::new();
        for n in 0.. {
            let Some(m) = self.helper(&format!("AC_{set}_{n}")) else { break };
            let pos = Vec3::new(m[3][0], m[3][1], m[3][2]);
            // Track::spawn_pose's "tail" is -Z of the node; the car's nose
            // is the other way (checked against the racing line: see
            // --ac1-track)
            let fwd = Vec3::new(m[2][0], 0.0, m[2][2]);
            let fwd = if self.nose_is_minus_z() { -fwd } else { fwd };
            out.push((pos, fwd.x.atan2(fwd.z)));
        }
        out
    }

    /// Whether a spawn's nose is the node's -Z: settled once on the start
    /// spots against the racing line (+Z when there is no line). Only the
    /// grid and hotlap spots vote: the pit places of free-roam and touge
    /// tracks are parking places facing anywhere (ebisu_touge_course's 41,
    /// no AC_START_n, voted -Z and spawned the car turned 180 deg from
    /// AC_PIT_0); every Kunos track with a grid is +Z.
    fn nose_is_minus_z(&self) -> bool {
        let Some(l) = self.line.as_ref() else { return false };
        let mut vote = 0.0f32;
        for set in ["START", "HOTLAP_START"] {
            for n in 0..4 {
                let Some(m) = self.helper(&format!("AC_{set}_{n}")) else { break };
                let pos = Vec3::new(m[3][0], m[3][1], m[3][2]);
                let z = Vec3::new(m[2][0], 0.0, m[2][2]);
                let (i, d) = l.points.iter().enumerate().map(|(i, p)| (i, p.distance_squared(pos))).fold((0, f32::MAX), |a, b| if b.1 < a.1 { b } else { a });
                if d > 40.0 * 40.0 {
                    continue;
                }
                let j = (i + 3).min(l.points.len() - 1);
                let dir = l.points[j] - l.points[i.saturating_sub(3)];
                vote += z.dot(Vec3::new(dir.x, 0.0, dir.z)).signum();
            }
        }
        vote < 0.0
    }

    /// The racing line, ~1.5 m apart.
    pub fn racing_line(&self) -> Vec<Vec3> {
        self.line.as_ref().map(|l| fastlane::thin(&l.points, 1.5)).unwrap_or_default()
    }

    /// What the game's AI reads beside each point of `racing_line` (an EVO
    /// line carries it in its file): the line's radius, the road's camber
    /// (positive where it leans into the corner), its grade, the surface's
    /// grip, the room either side (the AI line's own side widths).
    pub fn ai_payload(&self) -> Option<crate::aidrv::Payload> {
        let l = self.line.as_ref()?;
        let ix = fastlane::thin_ix(&l.points, 1.5);
        let g = crate::trackdrive::Ground::new(&self.collision(), &self.defs);
        let n = ix.len();
        let mut p = crate::aidrv::Payload { moved: true, ..Default::default() };
        for k in 0..n {
            // (about 10 m either side; an open line's ends bend nowhere)
            let q = |d: i32| l.points[ix[(k as i32 + d).clamp(0, n as i32 - 1) as usize]];
            let (a, c, b) = (q(-6), q(0), q(6));
            let along = Vec3::new(b.x - a.x, 0.0, b.z - a.z).normalize_or_zero();
            let left = Vec3::Y.cross(along);
            let bend = (b - c).normalize_or_zero().cross((c - a).normalize_or_zero()).y;
            let hit = g.probe(c.x, c.z, c.y + 1.0).filter(|h| (h.y - c.y).abs() < 1.0);
            // the ground's slope from wheel to wheel: down to the left is
            // positive (not its normal: the line crosses the odd kerb's edge)
            let y = |s: f32| g.probe(c.x + left.x * s, c.z + left.z * s, c.y + 1.0).map(|h| h.y).filter(|y| (y - c.y).abs() < 1.0);
            let lean = y(-0.8).zip(y(0.8)).map_or(0.0, |(r, l)| ((r - l) / 1.6).atan());
            p.radius.push(crate::aidrv::circum_radius(a, c, b));
            p.camber.push(if bend < 0.0 { lean } else { -lean });
            p.grade.push((b.y - a.y) / a.distance(b).max(1.0));
            p.grip.push(hit.map_or(1.0, |h| g.grip(h.surf)));
            // (0 0: a file that never had them)
            let [sl, sr] = l.sides[ix[k]];
            let known = sl + sr > 1.0;
            p.side_n.push(if known { sl.max(1.0) } else { 99.0 });
            p.side_m.push(if known { sr.max(1.0) } else { 99.0 });
        }
        // ⚠ a stunt road (the T-180s' Nordic: 40 degrees up, 50 across, loops)
        // is none for the game's AI, whose speeds take it for a flat one: the
        // T-180s stay on it longer with the simpler driver
        if p.grade.iter().any(|g| g.abs() > 0.5) {
            println!("ac1 track: too steep for the game's AI: evoview's line driver");
            return None;
        }
        // (the middle one of three: one point's edge is not the road's lean)
        let c = p.camber.clone();
        for k in 1..n.max(1) - 1 {
            p.camber[k] = c[k].clamp(c[k - 1].min(c[k + 1]), c[k - 1].max(c[k + 1]));
        }
        Some(p)
    }

    /// The timing gates AC_TIME_n_L/_R, n = 0.. (0 = the line).
    pub fn gates(&self) -> Vec<(Vec3, Vec3)> {
        let p = |m: &Matrix| Vec3::new(m[3][0], m[3][1], m[3][2]);
        let mut out = Vec::new();
        for n in 0.. {
            match (self.helper(&format!("AC_TIME_{n}_L")), self.helper(&format!("AC_TIME_{n}_R"))) {
                (Some(l), Some(r)) => out.push((p(l), p(r))),
                _ => break,
            }
        }
        out
    }

    /// Whether a car placed there has ground under its four wheels.
    fn stands(&self, at: Vec3, yaw: f32) -> bool {
        let (f, l) = (Vec3::new(yaw.sin(), 0.0, yaw.cos()), Vec3::new(yaw.cos(), 0.0, -yaw.sin()));
        let mut wheels: Vec<Vec3> = [(1.5, 0.8), (1.5, -0.8), (-1.5, 0.8), (-1.5, -0.8)].iter().map(|&(a, b)| at + f * a + l * b).collect();
        let c = &self.collision;
        for (t, s) in c.tris.iter().zip(c.tri_surf.iter()) {
            if c.surfaces.get(*s as usize).is_some_and(|k| k == "WALL") {
                continue;
            }
            let [p, q, r] = t.map(|i| Vec3::from(c.verts[i as usize]));
            wheels.retain(|w| {
                let (a, b, d) = (q - p, r - p, *w - p);
                let den = a.x * b.z - a.z * b.x;
                if den.abs() < 1e-9 {
                    return true;
                }
                let (u, v) = ((d.x * b.z - d.z * b.x) / den, (a.x * d.z - a.z * d.x) / den);
                !(u >= -1e-4 && v >= -1e-4 && u + v <= 1.0001 && (-12.0..3.0).contains(&(p.y + a.y * u + b.y * v - w.y)))
            });
            if wheels.is_empty() {
                return true;
            }
        }
        false
    }

    /// Where a car starts a session: the hotlap start, the first grid spot,
    /// the first pit, the racing line's start.
    pub fn spawn(&self) -> Option<(Vec3, f32)> {
        let places: Vec<(Vec3, f32)> = ["HOTLAP_START", "START", "PIT"].iter().filter_map(|s| self.spawns(s).first().copied()).collect();
        // the first with ground under all four wheels (Courtland AL-33's hot
        // lap starts on the last metre of its road with the back wheels over
        // a hole in the ground: the car fell through, and from below there is
        // nothing to see but sky)
        if let Some(s) = places.iter().find(|s| self.stands(s.0, s.1)).or(places.first()) {
            return Some(*s);
        }
        let pts = self.racing_line();
        let (a, b) = (pts.first()?, pts.get(5).or(pts.last())?);
        let d = *b - *a;
        Some((*a, d.x.atan2(d.z)))
    }

    /// pits.rs's PitLane: AC_PIT_n are both the stop spots and the garages,
    /// AC_START_n the grid, pit_lane.ai the lane's line. No zones (AC1 has
    /// no pit-lane polygons: the speed limit is not enforced).
    pub fn pit_lane(&self) -> crate::pits::PitLane {
        let spots = |set: &str| self.spawns(set).into_iter().enumerate().map(|(i, (pos, yaw))| crate::pits::Spot { slot: i as i32, pos, yaw }).collect::<Vec<_>>();
        crate::pits::PitLane {
            zones: Vec::new(),
            pits: spots("PIT"),
            boxes: spots("PIT"),
            spline: self.pit_line.as_ref().map(|l| fastlane::thin(&l.points, 1.5)).unwrap_or_default(),
            grid: spots("START"),
        }
    }

    /// A pair of AC1's gate nodes, <name>_L and <name>_R.
    fn gate(&self, name: &str) -> Option<(Vec3, Vec3)> {
        let p = |s: &str| self.helper(&format!("{name}_{s}")).map(|m| Vec3::new(m[3][0], m[3][1], m[3][2]));
        Some((p("L")?, p("R")?))
    }

    /// The timing of a road that is no lap: AC_AB_START to AC_AB_FINISH, or a
    /// drag strip's AC_OPEN_FINISH; without a start gate from the first start
    /// place on the line.
    fn stage(&self) -> Option<crate::laps::TimingTrack> {
        let line = self.racing_line();
        let c = crate::laps::Poly::open(line.clone())?;
        // where the line goes through the gate (a gate narrower than the road:
        // where it passes its middle)
        let at = |g: (Vec3, Vec3)| c.crossing(g.0, g.1).or_else(|| {
            let m = (g.0 + g.1) * 0.5;
            let p = c.project(m, None);
            (p.lat.abs() < 15.0).then_some(p.s)
        });
        let start = self.gate("AC_AB_START").and_then(at).or_else(|| {
            let s = ["START", "HOTLAP_START"].iter().find_map(|s| self.spawns(s).first().copied())?;
            let p = c.project(s.0, None);
            (p.lat.abs() < 15.0 && p.s < c.len * 0.25).then_some(p.s + 5.0)
        });
        let finish = ["AC_AB_FINISH", "AC_OPEN_FINISH"].iter().find_map(|n| self.gate(n)).and_then(at);
        let splits: Vec<f32> = self.gates().into_iter().filter_map(at).collect();
        crate::laps::TimingTrack::stage(line, start, finish, &splits, format!("{}: ", self.name), self.layout.clone())
    }

    /// laps.rs's TimingTrack: the racing line as the centre, AC_TIME_0 the
    /// line, AC_TIME_1 / _2 the sector ends (as many sectors as gates).
    pub fn timing(&self) -> Option<crate::laps::TimingTrack> {
        if crate::trackdrive::open_line(&self.racing_line()) {
            return self.stage();
        }
        let center = crate::laps::Poly::new(self.racing_line())?;
        let len = center.len;
        let gates = self.gates();
        let s_of = |g: &(Vec3, Vec3)| center.project((g.0 + g.1) * 0.5, None).s;
        // AC1: AC_TIME_0 is the line, each further gate ends a sector (as
        // many sectors as gates; Zandvoort has two)
        let (start, sectors, src) = match gates.len() {
            // no AC_TIME gates (ebisu_touge_course): the lap alone, from the
            // line's start, as the converter's one gate there
            0 => (0.0, [f32::INFINITY; 2], "finish = fast_lane.ai's start (no AC_TIME gates), no sectors".to_string()),
            1..=3 => {
                let st = s_of(&gates[0]);
                let mut rel: Vec<f32> = gates[1..].iter().map(|g| (s_of(g) - st).rem_euclid(len)).collect();
                rel.sort_by(|a, b| a.partial_cmp(b).unwrap());
                let sec = [rel.first().copied().unwrap_or(f32::INFINITY), rel.get(1).copied().unwrap_or(f32::INFINITY)];
                (st, sec, format!("finish + {} sector(s) = AC_TIME_0..{}", gates.len(), gates.len() - 1))
            }
            n => (s_of(&gates[0]), [len / 3.0, len * 2.0 / 3.0], format!("finish = AC_TIME_0; {n} gate(s), sectors = thirds")),
        };
        Some(crate::laps::TimingTrack { center, limits: None, start, sectors, source: format!("{} ({src})", self.name), layout: self.layout.clone(), stage: None })
    }
}

/// `--ac1-track <ac1:track[/layout]>`: the track as the physics reads it.
pub fn print_check(name: &str) {
    let name = if super::is_ac1(name) { name.to_string() } else { format!("{}{name}", super::PREFIX) };
    let t = match load(&name) {
        Ok(t) => t,
        Err(e) => return eprintln!("ac1-track: {e}"),
    };
    println!("{name}: layout {:?}, {} model(s), data {}", t.layout, t.files.models.len(), t.files.data.display());
    let mut per: Vec<(String, usize)> = t.collision.surfaces.iter().enumerate().map(|(i, s)| (s.clone(), t.collision.tri_surf.iter().filter(|x| **x as usize == i).count())).collect();
    per.sort_by(|a, b| b.1.cmp(&a.1));
    for (s, n) in &per {
        let d = t.defs.iter().find(|d| d.id == *s);
        println!("  surface {s:14} {n:8} tris  {}", d.map_or(String::new(), |d| format!("grip {:.3} cat {} kind {} valid {} sin {:.3}/{:.2} vib {:.2}/{:.2} damp {:.2}", d.grip, d.category, d.kind, d.valid, d.sin_height, d.sin_length, d.vibration_gain, d.vibration_length, d.damping)));
    }
    let line = t.racing_line();
    let line_len: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
    println!("  racing line {} pts ({} raw, v{}), {:.0} m, recorded lap {:.1} s; pit line {} pts",
             line.len(), t.line.as_ref().map_or(0, |l| l.points.len()), t.line.as_ref().map_or(0, |l| l.version), line_len,
             t.line.as_ref().map_or(0.0, |l| l.lap_ms as f32 * 1e-3), t.pit_line.as_ref().map_or(0, |l| l.points.len()));
    if let Some(p) = t.ai_payload() {
        let span = |v: &[f32]| v.iter().fold((f32::MAX, f32::MIN), |a, &x| (a.0.min(x), a.1.max(x)));
        let (r, c, g, k) = (span(&p.radius), span(&p.camber), span(&p.grade), span(&p.grip));
        println!("  the AI reads: radius {:.0} m and up, camber {:.2}..{:.2} rad (+ leans into the corner), grade {:.2}..{:.2}, grip {:.2}..{:.2}", r.0, c.0, c.1, g.0, g.1, k.0, k.1);
    }
    println!("  spawn nose = node {}Z", if t.nose_is_minus_z() { "-" } else { "+" });
    for set in ["PIT", "START", "HOTLAP_START", "TIME_ATTACK"] {
        let s = t.spawns(set);
        if let Some((p, y)) = s.first() {
            println!("  {set}: {} spot(s), first ({:.1}, {:.1}, {:.1}) heading {:.0} deg", s.len(), p.x, p.y, p.z, y.to_degrees());
        }
    }
    if let Some(tt) = t.timing() {
        println!("  timing: {:.0} m lap, line at {:.0} m, sectors {:.0} / {:.0} m; {}", tt.center.len, tt.start, tt.sectors[0], tt.sectors[1], tt.source);
    }
    // the ground under the spawn
    if let Some((p, _)) = t.spawn() {
        let g = crate::trackdrive::Ground::new(&t.collision(), &t.defs);
        println!("  ground under the spawn: {:?}", g.probe(p.x, p.z, p.y + 2.0).map(|h| (h.y, h.surf)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sector_ids() {
        assert_eq!(sector_id("1ROAD"), 1);
        assert_eq!(sector_id("12GRASS_07"), 12);
        assert_eq!(sector_id("0ROAD"), 0);
        assert_eq!(sector_id("ROAD1"), 0);
        assert_eq!(sector_id(" 4x"), 4);
        assert_eq!(sector_id("99999999999ROAD"), 0);
        assert_eq!(sector_id(""), 0);
    }

    #[test]
    fn a_wall_up_a_hill_keeps_to_its_own_height() {
        let one = |v: Vec<[f32; 3]>| {
            let mut c = Collision::default();
            c.verts.extend(v);
            c.tris.push([0, 1, 2]);
            c.tri_surf.push(0);
            c
        };
        // Akagi's grass skirt: 0.7 m high, 1.6 m from end to end
        let mut c = one(vec![[0.0, 43.49, 0.0], [7.0, 44.43, 0.0], [0.0, 42.83, 0.0]]);
        walls(&mut c, &[]);
        assert!(c.walls.len() > 2);
        for w in c.walls.iter() {
            let top = 43.49 + (w[0].max(w[2]) / 7.0) * (44.43 - 43.49);
            assert!(w[5] < top + 0.01 && w[4] >= 42.82, "{w:?}");
        }
        // end to end
        assert!(c.walls.iter().any(|w| w[0].min(w[2]) < 0.01) && c.walls.iter().any(|w| w[0].max(w[2]) > 5.0));
        // on the level, one wall with its whole height as ever
        let mut c = one(vec![[0.0, 0.0, 0.0], [7.0, 0.0, 0.0], [7.0, 1.0, 0.0]]);
        walls(&mut c, &[]);
        assert_eq!(c.walls.to_vec(), vec![[0.0, 0.0, 7.0, 0.0, 0.0, 1.0]]);
    }

    #[test]
    fn surfaces_and_keys() {
        let mut m = BTreeMap::new();
        read_surfaces(&Ini::parse(b"[SURFACE_0]\nKEY=ROAD\nFRICTION=0.98\nIS_VALID_TRACK=1\n[SURFACE_1]\nKEY=KERB\nFRICTION=0.93\nVIBRATION_GAIN=1\nVIBRATION_LENGTH=1.5\n[SURFACE_2]\nKEY=GRASS\nFRICTION=0.6\nSIN_HEIGHT=0.03\nSIN_LENGTH=0.5\n[SURFACE_4]\nKEY=NEVER\n"), &mut m);
        assert_eq!(m.len(), 3);
        assert_eq!(m["KERB"].kind, 2);
        assert_eq!(m["GRASS"].kind, 3);
        assert_eq!(m["ROAD"].kind, 0);
        assert!((m["ROAD"].grip - 0.98).abs() < 1e-6 && m["ROAD"].valid);
        let keys: Vec<String> = m.keys().cloned().collect();
        assert_eq!(surface_key(&keys, "1road_01"), Some("ROAD"));
        assert_eq!(surface_key(&keys, "2GRASS"), Some("GRASS"));
        assert_eq!(surface_key(&keys, "1FOO"), None);
        // two keys in one name: the default
        assert_eq!(surface_key(&keys, "1ROAD_KERB"), None);
    }
}
