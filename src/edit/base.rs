//! What the track a map is based on has of its own: pit and grid places,
//! lines, the pit lane, TV cameras, read from its scenes, to be offered as
//! things of the map (Core::bring_in).

use super::kinds;
use super::project::{num, vec, yaw_of, Object};
use crate::laps::{actors, sub, Src};
use crate::proto::{fields, text, Val};
use glam::{Mat4, Vec3};
use serde_json::json;
use std::collections::{HashMap, HashSet};
use std::path::Path;

/// One entity of the track (or a few that belong together), as things.
pub struct Own {
    /// the entities' names in the scenes
    pub names: Vec<String>,
    pub objects: Vec<Object>,
}

fn num_in(d: &[u8], r: (usize, usize), want: u32) -> Option<f32> {
    let mut o = None;
    fields(d, r.0, r.1, |f, v| if let (true, Val::F32(x)) = (f == want, v) { o = Some(x) });
    o
}

fn vec3(d: &[u8], r: (usize, usize)) -> Vec3 {
    let mut v = [0.0f32; 3];
    fields(d, r.0, r.1, |f, x| if (1..=3).contains(&f) { v[f as usize - 1] = x.f32() });
    v.into()
}

/// The containers of one layout of a track of the game's own, by their names
/// (`system\\track_containers.table`): what another layout has is not shown.
fn of_layout(pkg: &Path, track: &str, layout: &str) -> Option<HashSet<String>> {
    const TABLE: &str = "system\\track_containers.table";
    let p = crate::pkg::Package::open_filtered(pkg, &[TABLE]).ok()?;
    let d = p.read(*p.by_path.get(TABLE)?);
    let root = format!("content\\tracks\\{}\\containers\\", track.to_lowercase());
    let own = format!("{root}layout_{}.scene", layout.to_lowercase());
    // (rows of one layout share its name; the one with its container tells it)
    let mut rows: Vec<(String, String, Vec<String>)> = Vec::new();
    for r in sub(&d, (0, d.len()), 2).into_iter().flat_map(|t| sub(&d, t, 3)).flat_map(|l| sub(&d, l, 8)) {
        let s = |n: u32| sub(&d, r, n).first().map_or(String::new(), |x| text(&d, *x));
        rows.push((s(10), s(14), sub(&d, r, 11).into_iter().map(|x| text(&d, x).to_lowercase()).collect()));
    }
    let me = rows.iter().find(|r| r.2.contains(&own)).map(|r| (r.0.clone(), r.1.clone()))?;
    Some(rows.iter().filter(|r| (&r.0, &r.1) == (&me.0, &me.1)).flat_map(|r| &r.2).filter_map(|p| p.strip_prefix(&root).map(str::to_string)).collect())
}

/// The long middle line of a gate's outline: a line across the road is kept
/// as a thin box.
fn gate_ends(p: &[Vec3]) -> Option<(Vec3, Vec3)> {
    if p.len() < 2 {
        return None;
    }
    if p.len() != 4 {
        return Some((p[0], p[p.len() - 1]));
    }
    let (a, b) = (p[0].distance(p[1]), p[1].distance(p[2]));
    let (i, j, k, l) = if a > b { (0, 3, 1, 2) } else { (0, 1, 3, 2) };
    Some(((p[i] + p[j]) * 0.5, (p[k] + p[l]) * 0.5))
}

pub fn read(pkg: &Path, track: &str) -> Vec<Own> {
    let Some(src) = Src::open(pkg, track) else { return Vec::new() };
    let keys = src.keys();
    let base = |k: &str| k.rsplit(['\\', '/']).next().unwrap_or(k).to_lowercase();
    // where the track's own scene puts each container
    let mut placed: HashMap<String, Mat4> = HashMap::new();
    for k in keys.iter().filter(|k| !k.contains('\\') && k.ends_with(".scene")) {
        let Some(d) = src.read(k) else { continue };
        actors(&d, |_, node, r| {
            for c in sub(&d, r, 121) {
                if let Some(p) = sub(&d, c, 1).first() {
                    placed.insert(base(&text(&d, *p)), node);
                }
            }
        });
    }
    let line = crate::trackdrive::racing_line(pkg, track);
    let mut out: Vec<Own> = Vec::new();
    // the pit lane's areas: (what it is, its name, outline, speed)
    let mut pit: Vec<(u64, String, Vec<Vec3>, Option<String>)> = Vec::new();
    let listed = crate::envc::var("EVOVIEW_LAYOUT").ok().filter(|l| !l.is_empty()).and_then(|l| of_layout(pkg, track, &l));
    let want = |k: &str| ["spawn", "grid", "hotlap", "pit", "zone", "timeline", "camera"].iter().any(|w| k.contains(w)) && !k.contains("sequence") && !k.contains("vr_camera") && !k.contains("rolling");
    for k in keys.iter().filter(|k| k.starts_with("containers\\") && k.ends_with(".scene") && want(k)) {
        // (a container the track does not place is not in the game either)
        if !placed.is_empty() && !placed.contains_key(&base(k)) {
            continue;
        }
        if listed.as_ref().is_some_and(|l| !l.contains(&base(k))) {
            continue;
        }
        let Some(d) = src.read(k) else { continue };
        let cont = placed.get(&base(k)).copied().unwrap_or(Mat4::IDENTITY);
        actors(&d, |name, node, r| {
            let m = cont * node;
            let at = m.w_axis.truncate();
            let f = m.transform_vector3(Vec3::Z);
            for s in sub(&d, r, 104) {
                let (mut types, mut slot, mut hot) = (Vec::new(), 0i64, false);
                fields(&d, s.0, s.1, |g, w| match (g, w) {
                    (6, Val::Varint(t)) => types.push(t),
                    (6, Val::Bytes(a, b)) => types.extend(crate::proto::varints(&d, a, b).into_iter().map(|t| t as u64)),
                    (2, Val::Varint(n)) => slot = n as i64,
                    (1, Val::Varint(n)) => hot = n == 1,
                    _ => {}
                });
                let low = name.to_lowercase();
                let kind = if hot || low.contains("hotlap") || low.contains("hotstint") || k.contains("hotlap") {
                    "hotlap_start"
                } else if types.contains(&4) {
                    "pit_spot"
                } else if types.contains(&3) {
                    "grid_spot"
                } else if types.contains(&5) || k.contains("pit") {
                    "pit_spot"
                } else if k.contains("grid") {
                    "grid_spot"
                } else {
                    continue;
                };
                let mut o = Object::new(kind, at, yaw_of(f));
                if kind != "hotlap_start" {
                    o.set("order", slot);
                }
                // (the game's tracks have the two halves of a pit place apart,
                // under one number: where one stops, and the garage)
                if let ("pit_spot", [t @ (4 | 5)]) = (kind, &types[..]) {
                    o.set("place", if *t == 4 { "lane" } else { "box" });
                }
                out.push(Own { names: vec![name.to_string()], objects: vec![o] });
            }
            for z in sub(&d, r, 112) {
                for zd in sub(&d, z, 1000) {
                    let outline = |g: (usize, usize)| -> Vec<Vec3> {
                        sub(&d, g, 1).iter().map(|&(a, b)| m.transform_point3(crate::load::parse_transform(&d, a, b).0.into())).collect()
                    };
                    let info = sub(&d, zd, 2);
                    let part = info.iter().flat_map(|i| sub(&d, *i, 101)).next().map(|p| {
                        let mut t = 0;
                        fields(&d, p.0, p.1, |q, v| if let (1, Val::Varint(n)) = (q, v) { t = n });
                        t
                    });
                    if let Some(t) = part {
                        let limit = info.iter().flat_map(|i| sub(&d, *i, 111)).flat_map(|l| sub(&d, l, 1)).next().map(|r| text(&d, r));
                        for g in sub(&d, zd, 1) {
                            pit.push((t, name.to_string(), outline(g), limit.clone()));
                        }
                    } else if name.contains("Timing") || name.contains("timelines") || k.contains("timeline") {
                        let gates: Vec<(Vec3, Vec3)> = sub(&d, zd, 1).into_iter().filter_map(|g| gate_ends(&outline(g))).collect();
                        let objects = lines(&gates, &line);
                        if !objects.is_empty() {
                            out.push(Own { names: vec![name.to_string()], objects });
                        }
                    }
                }
            }
            for c in sub(&d, r, 102) {
                let mut o = kinds::make("tv_camera", at, yaw_of(f));
                if let Some(f) = sub(&d, c, 14).first().and_then(|b| num_in(&d, *b, 2)) {
                    o.set("fov_near", num(f));
                    o.set("fov_far", num((f * 0.3).max(3.0)));
                }
                // the stretch it films, in metres along the line
                if let Some(t) = sub(&d, c, 15).first() {
                    let end = |n: u32| sub(&d, *t, n).first().and_then(|s| sub(&d, *s, 1).first().copied()).map(|p| vec3(&d, p));
                    if let (Some(a), Some(b)) = (end(1).and_then(|p| along(&line, p)), end(2).and_then(|p| along(&line, p))) {
                        o.set("from", num(a.round()));
                        o.set("to", num(b.round()));
                        o.set("fixed", true);
                    }
                }
                let set: String = base(k).chars().filter(|c| c.is_ascii_digit()).collect();
                o.set("set", set.parse::<i64>().unwrap_or(1).clamp(1, 9));
                out.push(Own { names: vec![name.to_string()], objects: vec![o] });
            }
        });
    }
    // the pit lane is one thing: its main area, with the lines in and out
    pit.sort_by_key(|p| match p.0 { 3 => 0, 2 => 1, _ => 2 });
    if let Some((_, _, main, _)) = pit.first().cloned() {
        let mid = main.iter().copied().sum::<Vec3>() / main.len().max(1) as f32;
        let mut o = kinds::make("pit_zone", mid, 0.0);
        o.set_list("points", &main);
        let kmh = pit.iter().find_map(|p| p.3.as_ref()).and_then(|l| l.chars().filter(|c| c.is_ascii_digit()).collect::<String>().parse::<f32>().ok());
        o.set("speed_kmh", num(kmh.filter(|k| (20.0..200.0).contains(k)).unwrap_or(80.0)));
        for (kind, key) in [(0u64, "entry"), (1, "exit")] {
            if let Some(p) = pit.iter().find(|p| p.0 == kind) {
                // across the lane where the area meets the main one
                let near = |q: &Vec3| main.iter().map(|m| m.distance(*q)).fold(f32::MAX, f32::min);
                let mut v = p.2.clone();
                v.sort_by(|a, b| near(a).total_cmp(&near(b)));
                if v.len() >= 2 {
                    o.set_list(key, &v[..2]);
                }
            }
        }
        let mut names: Vec<String> = pit.iter().map(|p| p.1.clone()).collect();
        names.dedup();
        out.push(Own { names, objects: vec![o] });
    }
    println!("edit: {} of the track's own places, lines and cameras", out.iter().map(|o| o.objects.len()).sum::<usize>());
    out
}

/// Metres along a line at `p`, when it is near it.
fn along(line: &[Vec3], p: Vec3) -> Option<f32> {
    let (mut s, mut best) = (0.0, (f32::MAX, 0.0));
    for w in line.windows(2) {
        let d = super::ops::flat(w[0], p);
        if d < best.0 {
            best = (d, s);
        }
        s += w[0].distance(w[1]);
    }
    (best.0 < 60.0).then_some(best.1)
}

/// The gates of a lap: the one nearest the line's start is the start line,
/// the others end the sectors.
fn lines(gates: &[(Vec3, Vec3)], line: &[Vec3]) -> Vec<Object> {
    let len: f32 = line.windows(2).map(|w| w[0].distance(w[1])).sum();
    let mut v: Vec<(f32, usize)> = gates.iter().enumerate().map(|(i, g)| (along(line, (g.0 + g.1) * 0.5).unwrap_or(i as f32), i)).collect();
    if v.is_empty() {
        return Vec::new();
    }
    let k = (0..v.len()).min_by(|a, b| v[*a].0.min(len - v[*a].0).total_cmp(&v[*b].0.min(len - v[*b].0))).unwrap();
    let s0 = v[k].0;
    v.iter_mut().for_each(|x| x.0 = (x.0 - s0).rem_euclid(len.max(1.0)));
    v.sort_by(|a, b| a.0.total_cmp(&b.0));
    v.iter().enumerate().map(|(n, (_, i))| {
        let (a, b) = gates[*i];
        let mid = (a + b) * 0.5;
        // which end is left, going the way the line goes
        let fwd = line.windows(2).min_by(|p, q| super::ops::flat(p[0], mid).total_cmp(&super::ops::flat(q[0], mid))).map_or(Vec3::Z, |w| w[1] - w[0]);
        let right = super::project::right_of(fwd);
        let (l, r) = if (b - a).dot(right) > 0.0 { (a, b) } else { (b, a) };
        let mut o = Object::new(if n == 0 { "start_line" } else { "sector_line" }, mid, yaw_of(fwd));
        o.x.insert("left".into(), vec(l));
        o.x.insert("right".into(), vec(r));
        if n > 0 {
            o.set("order", json!(n));
        }
        o
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gates_become_lines() {
        let line: Vec<Vec3> = (0..=100).map(|i| { let a = i as f32 / 100.0 * std::f32::consts::TAU; Vec3::new(a.sin() * 100.0, 0.0, a.cos() * 100.0) }).collect();
        let box_at = |a: f32| { let d = Vec3::new(a.sin(), 0.0, a.cos()); let t = Vec3::new(d.z, 0.0, -d.x) * 0.4; [d * 94.0 - t, d * 106.0 - t, d * 106.0 + t, d * 94.0 + t] };
        let g: Vec<_> = [2.0f32, 0.01, 4.0].iter().map(|a| gate_ends(&box_at(*a)).unwrap()).collect();
        assert!((g[0].0.distance(g[0].1) - 12.0).abs() < 1e-3);
        let o = lines(&g, &line);
        assert_eq!(o.iter().map(|o| o.kind.as_str()).collect::<Vec<_>>(), ["start_line", "sector_line", "sector_line"]);
        assert_eq!(o[2].f("order", 0.0), 2.0);
        // going round this way the middle of the ring is on the left
        assert!(o[0].v("right").unwrap().length() > o[0].v("left").unwrap().length());
    }
}
