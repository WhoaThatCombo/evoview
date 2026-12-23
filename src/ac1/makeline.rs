// SPDX-License-Identifier: GPL-3.0-or-later
//! A racing line for an AC1 layout that ships none (no ai/fast_lane.ai):
//! without one there are no opponents, no pace and no lap by the line.
//! Kept in memory, nothing is written.
//!
//! 1. Another layout of the same track may have one on the same road (the
//!    free-roam layouts of the touge packs beside their downhill ones). Taken
//!    when all of it lies on this layout's road and this layout's start is
//!    beside it, not facing against it; cut where a wall stands across it.
//! 2. Else the road surface is followed from the start line (AC_TIME_0): the
//!    ground is filled outward from the line in 1 m cells, the cheapest way
//!    round that keeps clear of the edges is the lap (or, on a road that does
//!    not close, the way to its far end), and the line is smoothed inside the
//!    road's edges.
//!
//! A wrong line is worse than none. 2. is refused unless the road is ONE
//! road: nearly every cell reached lies beside the line (`STRAY`), and it
//! goes through all the timing gates in order. A car park, a junction, a town
//! or a motorway network fails that.

use super::fastlane::{self, AiLine};
use super::trackdata::Track;
use crate::trackdrive::Ground;
use glam::{Vec2, Vec3};
use rustyac_content::kn5::Matrix;
use rustyac_content::track_files::TrackFiles;
use std::collections::HashMap;

/// The share of the road reached that may lie away from the line.
const STRAY: f32 = 0.05;
/// 1 m cells of road at most (a 15 km road 8 m wide has 120 000).
const MAX_CELLS: usize = 700_000;
/// The points' spacing, m.
const STEP: f32 = 2.0;
/// The line's distance to the road's edge at least, m: half a car and a bit.
const MARGIN: f32 = 1.4;

fn flat(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.z)
}

/// The road under (x, z) about `y` high: None off the road.
fn road(g: &Ground, x: f32, z: f32, y: f32) -> Option<f32> {
    let h = g.probe(x, z, y + 1.0)?;
    ((h.y - y).abs() < 0.7 && matches!(g.kind(h.surf), 0 | 2)).then_some(h.y)
}

fn wall(g: &Ground, a: Vec3, b: Vec3) -> bool {
    let y = a.y.min(b.y);
    g.wall_across(a, b, y + 0.35, y + 1.0)
}

/// The line, what it was made from, and the timing gates that go with it.
pub fn make(t: &Track) -> Option<(AiLine, String, Vec<(String, Matrix)>)> {
    if crate::envc::var("EVOVIEW_AC1_MAKE_LINE").is_ok_and(|v| v == "0") {
        return None;
    }
    let others = other_layouts(t);
    let gates = t.gates();
    if others.is_empty() && gates.is_empty() {
        return None;
    }
    let t0 = std::time::Instant::now();
    let g = Ground::new(&t.collision(), &t.defs);
    if let Some((from, l)) = shared(t, &g, others) {
        let n = l.points.len();
        return Some((l, format!("no ai/fast_lane.ai: the line of layout {from} ({n} points; its road is this one's), {:.1} s", t0.elapsed().as_secs_f32()), if gates.is_empty() { gates_of(t, &from) } else { Vec::new() }));
    }
    match follow(t, &g, &gates) {
        Ok(l) => {
            let len: f32 = l.points.windows(2).map(|w| w[0].distance(w[1])).sum();
            Some((l, format!("no ai/fast_lane.ai: a line made from the road's own surface, {len:.0} m, {:.1} s", t0.elapsed().as_secs_f32()), Vec::new()))
        }
        Err(e) => {
            println!("ac1 track: no line made from the road: {e}");
            None
        }
    }
}

/// The timing gates of layout `from`: nodes of the models only it has.
fn gates_of(t: &Track, from: &str) -> Vec<(String, Matrix)> {
    let Ok(f) = TrackFiles::find_lenient(&t.files.folder, from) else { return Vec::new() };
    let mut out = Vec::new();
    for m in f.models.iter().filter(|m| m.file.is_file() && !t.files.models.iter().any(|o| o.file == m.file)) {
        let Ok(k) = super::kn5dec::open(&m.file, false) else { continue };
        for n in &k.nodes {
            let nm = n.name.game_text();
            if ["AC_AB_", "AC_TIME_", "AC_OPEN_FINISH"].iter().any(|p| nm.starts_with(p)) && t.helper(nm).is_none() {
                out.push((nm.to_string(), n.matrix));
            }
        }
    }
    out
}

/// The lines of the track's other layouts, by layout name.
fn other_layouts(t: &Track) -> Vec<(String, AiLine)> {
    let mut dirs: Vec<(String, std::path::PathBuf)> = vec![(String::new(), t.files.folder.join("ai"))];
    for e in t.files.folder.read_dir().into_iter().flatten().flatten() {
        dirs.push((e.file_name().to_string_lossy().to_string(), e.path().join("ai")));
    }
    dirs.sort();
    dirs.into_iter().filter(|d| !d.0.eq_ignore_ascii_case(&t.layout)).filter_map(|(n, d)| {
        let l = fastlane::parse(&std::fs::read(d.join("fast_lane.ai")).ok()?).ok()?;
        (l.points.len() > 10).then_some((n, l))
    }).collect()
}

/// Whether the line lies on this layout's road.
fn fits(g: &Ground, pts: &[Vec3]) -> bool {
    pts.iter().filter(|p| road(g, p.x, p.z, p.y).is_none()).count() * 200 <= pts.len()
}

/// The stretch of an open line round point `i` that no wall stands across
/// (first point, one past the last): a touge pack's lines run on through the
/// barriers at the road's two ends.
fn clear(g: &Ground, pts: &[Vec3], i: usize) -> (usize, usize) {
    let free = |k: usize| !wall(g, pts[k], pts[k + 1]);
    let a = (0..i).rev().find(|&k| !free(k)).map_or(0, |k| k + 1);
    let b = (i..pts.len() - 1).find(|&k| !free(k)).map_or(pts.len(), |k| k + 1);
    (a, b)
}

/// How a car placed at `at` facing `yaw` stands to the line: the nearest
/// point, and whether the line goes its way (1) or against it (-1). None:
/// not near it (a free-roam start is a parking place up to 30 m beside it).
fn stands(pts: &[Vec3], at: Vec3, yaw: f32) -> Option<(usize, f32)> {
    let i = (0..pts.len()).min_by(|&a, &b| pts[a].distance_squared(at).total_cmp(&pts[b].distance_squared(at)))?;
    let (a, b) = (pts[i.saturating_sub(3)], pts[(i + 3).min(pts.len() - 1)]);
    (pts[i].distance(at) < 60.0).then(|| (i, flat(b - a).normalize_or_zero().dot(Vec2::new(yaw.sin(), yaw.cos()))))
}

/// The track's own line, when it does not lead back to its start: cut at the
/// barriers across the two ends of its road (the stretch the start is on).
/// Opponents were lined up behind the one and drove into the other.
pub fn trim(t: &Track) -> Option<AiLine> {
    let l = t.line.as_ref().filter(|l| crate::trackdrive::open_line(&l.points))?;
    let at = ["START", "HOTLAP_START", "PIT"].iter().find_map(|s| t.spawns(s).first().copied())?.0;
    let i = stands(&l.points, at, 0.0)?.0;
    let (a, b) = clear(&Ground::new(&t.collision(), &t.defs), &l.points, i);
    let n = l.points.len();
    ((b - a) < n && (b - a) * 10 >= n * 7).then(|| {
        let mut l = l.clone();
        cut(&mut l, a, b);
        l
    })
}

fn shared(t: &Track, g: &Ground, others: Vec<(String, AiLine)>) -> Option<(String, AiLine)> {
    let start = ["HOTLAP_START", "START", "PIT"].iter().find_map(|s| t.spawns(s).first().copied())?;
    let mut best: Option<(f32, String, AiLine)> = None;
    for (n, mut l) in others {
        let Some((i, along)) = stands(&l.points, start.0, start.1) else { continue };
        if along < -0.3 || !fits(g, &l.points) {
            continue;
        }
        let whole = l.points.len();
        let (a, b) = clear(g, &l.points, i);
        if (b - a) * 10 < whole * 7 {
            continue;
        }
        // the way the car faces; parked across the road, the one with more
        // of the road ahead (a hill's lines both pass the car)
        let score = along + (b - i) as f32 / whole as f32;
        if best.as_ref().map_or(true, |x| score > x.0 + 0.01) {
            cut(&mut l, a, b);
            best = Some((score, n, l));
        }
    }
    best.map(|b| (b.1, b.2))
}

fn cut(l: &mut AiLine, a: usize, b: usize) {
    l.points = l.points[a..b].to_vec();
    l.sides = l.sides[a..b].to_vec();
    l.speed = l.speed[a..b].to_vec();
}

type Cell = (i32, i32, i32);

struct Fill {
    /// each cell's place on the road
    at: Vec<Vec3>,
    /// its neighbours (index, distance), at most eight
    near: Vec<Vec<(u32, f32)>>,
    /// whether it lies at an edge of the road
    edge: Vec<bool>,
}

/// The road's cells connected to `from`, never across the line `gate`.
fn fill(g: &Ground, from: Vec3, gate: (Vec2, Vec2)) -> Result<Fill, String> {
    let mut f = Fill { at: Vec::new(), near: Vec::new(), edge: Vec::new() };
    let mut index: HashMap<Cell, u32> = HashMap::new();
    // (two levels of road over one another are two cells: half a metre)
    let key = |p: Vec3| (p.x.round() as i32, p.z.round() as i32, (p.y * 2.0).floor() as i32);
    let y = road(g, from.x.round(), from.z.round(), from.y).ok_or("no road at the start line")?;
    let p0 = Vec3::new(from.x.round(), y, from.z.round());
    f.at.push(p0);
    index.insert(key(p0), 0);
    let mut i = 0;
    while i < f.at.len() {
        let p = f.at[i];
        let mut near = Vec::with_capacity(8);
        for (dx, dz) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
            let (x, z) = (p.x + dx as f32, p.z + dz as f32);
            let Some(y) = road(g, x, z, p.y) else { continue };
            let q = Vec3::new(x, y, z);
            if crosses(flat(p), flat(q), gate).is_some() || wall(g, p, q) {
                continue;
            }
            let j = *index.entry(key(q)).or_insert_with(|| {
                f.at.push(q);
                f.at.len() as u32 - 1
            });
            near.push((j, p.distance(q)));
        }
        f.edge.push(near.len() < 8);
        f.near.push(near);
        i += 1;
        if f.at.len() > MAX_CELLS {
            return Err("more road than one lap can be".into());
        }
    }
    Ok(f)
}

/// Whether a -> b crosses the line `g`: +1 from its back to its front (the
/// front is right of L -> R turned a quarter: see `follow`), -1 the other way.
fn crosses(a: Vec2, b: Vec2, g: (Vec2, Vec2)) -> Option<f32> {
    let d = g.1 - g.0;
    let (sa, sb) = (d.perp_dot(a - g.0), d.perp_dot(b - g.0));
    if (sa < 0.0) == (sb < 0.0) {
        return None;
    }
    let u = (a.lerp(b, sa / (sa - sb)) - g.0).dot(d) / d.length_squared().max(1e-6);
    (0.0..=1.0).contains(&u).then(|| (sb - sa).signum())
}

/// Shortest ways from `from` at `cost(from, to, distance)`: each cell's cost
/// and the cell before it.
fn ways(f: &Fill, from: &[u32], cost: impl Fn(u32, f32) -> f32) -> (Vec<f32>, Vec<u32>) {
    use std::cmp::Reverse;
    let mut best = vec![f32::MAX; f.at.len()];
    let mut prev = vec![u32::MAX; f.at.len()];
    let mut heap = std::collections::BinaryHeap::new();
    for &i in from {
        best[i as usize] = 0.0;
        heap.push(Reverse((0u32, i)));
    }
    while let Some(Reverse((c, i))) = heap.pop() {
        let c = f32::from_bits(c);
        if c > best[i as usize] {
            continue;
        }
        for &(j, d) in &f.near[i as usize] {
            let e = c + cost(j, d);
            if e < best[j as usize] {
                best[j as usize] = e;
                prev[j as usize] = i;
                // (positive floats order as their bits)
                heap.push(Reverse((e.to_bits(), j)));
            }
        }
    }
    (best, prev)
}

/// The road followed from the start line.
fn follow(t: &Track, g: &Ground, gates: &[(Vec3, Vec3)]) -> Result<AiLine, String> {
    let gate = *gates.first().ok_or("no timing gates")?;
    let mid = (gate.0 + gate.1) * 0.5;
    // which way it is driven: the grid, else the hot lap's start
    let yaw = ["START", "HOTLAP_START"].iter().find_map(|s| {
        t.spawns(s).into_iter().filter(|p| p.0.distance(mid) < 300.0).min_by(|a, b| a.0.distance(mid).total_cmp(&b.0.distance(mid)))
    }).ok_or("no start place near the start line")?.1;
    follow_road(g, gates, yaw)
}

/// `follow` from the first of `gates`, driven toward `yaw`.
fn follow_road(g: &Ground, gates: &[(Vec3, Vec3)], yaw: f32) -> Result<AiLine, String> {
    let gate = gates[0];
    let mid = (gate.0 + gate.1) * 0.5;
    let fwd = Vec2::new(yaw.sin(), yaw.cos());
    let across = flat(gate.1 - gate.0).normalize_or_zero();
    if across.perp_dot(fwd).abs() < 0.7 {
        return Err("the grid does not face the start line".into());
    }
    // the gate from wall to wall, laid so that driving over it counts +1
    let (mut a, mut b) = (flat(gate.0) - across * 6.0, flat(gate.1) + across * 6.0);
    if (b - a).perp_dot(fwd) < 0.0 {
        std::mem::swap(&mut a, &mut b);
    }
    let ahead = mid + Vec3::new(fwd.x, 0.0, fwd.y) * 2.0;
    let f = fill(g, ahead, (a, b))?;
    if f.at.len() < 500 {
        return Err(format!("only {} m2 of road at the start line", f.at.len()));
    }
    // each cell's distance to the road's edge
    let edges: Vec<u32> = (0..f.at.len() as u32).filter(|&i| f.edge[i as usize]).collect();
    let (clear, _) = ways(&f, &edges, |_, d| d);
    let (cost, prev) = ways(&f, &[0], |j, d| d * (1.0 + 12.0 / (1.0 + clear[j as usize]).powi(2)));
    // the lap's end: a cell right behind the line. None: the road's far end
    let behind = |p: Vec3| {
        let s = (b - a).perp_dot(flat(p) - a) / (b - a).length();
        let u = (flat(p) - a).dot(b - a) / (b - a).length_squared();
        (-2.5..0.0).contains(&s) && (0.0..=1.0).contains(&u) && (p.y - mid.y).abs() < 3.0
    };
    let least = |i: &usize, j: &usize| cost[*i].total_cmp(&cost[*j]);
    let lap = (0..f.at.len()).filter(|&i| cost[i] < f32::MAX && behind(f.at[i])).min_by(least);
    let end = lap.or_else(|| (0..f.at.len()).filter(|&i| cost[i] < f32::MAX).max_by(least)).ok_or("no way along the road")?;
    let mut way = vec![f.at[end]];
    let mut i = end as u32;
    while prev[i as usize] != u32::MAX {
        i = prev[i as usize];
        way.push(f.at[i as usize]);
    }
    way.reverse();
    let closed = lap.is_some();
    // one road? every cell reached lies beside the way
    let line = shape(g, &way, closed)?;
    let len: f32 = line.windows(2).map(|w| w[0].0.distance(w[1].0)).sum();
    if len < 400.0 {
        return Err(format!("{len:.0} m of road only"));
    }
    let mut grid: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (k, p) in line.iter().enumerate() {
        grid.entry(((p.0.x / 40.0).floor() as i32, (p.0.z / 40.0).floor() as i32)).or_default().push(k);
    }
    let stray = f.at.iter().filter(|p| {
        let (cx, cz) = ((p.x / 40.0).floor() as i32, (p.z / 40.0).floor() as i32);
        !(-1..=1).flat_map(|x| (-1..=1).map(move |z| (cx + x, cz + z))).filter_map(|c| grid.get(&c)).flatten().any(|&k| {
            let (c, [l, r]) = line[k];
            // (the widths are measured across: a wide corner's outside)
            c.distance(**p) < l.max(r) + 4.0
        })
    }).count();
    if stray as f32 > STRAY * f.at.len() as f32 {
        return Err(format!("{:.0} % of the road leads elsewhere: not one road", 100.0 * stray as f32 / f.at.len() as f32));
    }
    // the timing gates, in order
    let mut at = 0;
    for (n, (l, r)) in gates.iter().enumerate().skip(1) {
        let gate = (flat(*l), flat(*r));
        let hit = (at..line.len() - 1).find(|&k| crosses(flat(line[k].0), flat(line[k + 1].0), gate).is_some() && (line[k].0.y - (l.y + r.y) * 0.5).abs() < 8.0);
        at = hit.ok_or_else(|| format!("it misses timing gate {n}"))?;
    }
    let points: Vec<Vec3> = line.iter().map(|p| p.0).collect();
    // no driver here slows for a crest: every car flew off Courtland AL-33
    // (made from map data: 57 m) at its first one
    let r = crest(&points);
    if r < 100.0 {
        return Err(format!("a crest of {r:.0} m radius throws a car off the road"));
    }
    Ok(AiLine { version: 0, speed: vec![0.0; points.len()], sides: line.iter().map(|p| p.1).collect(), points, lap_ms: 0 })
}

/// The sharpest crest along the line: its radius, m, over 12 m each way.
fn crest(p: &[Vec3]) -> f32 {
    let d = (12.0 / STEP) as usize;
    let grade = |a: Vec3, b: Vec3| (b.y - a.y) / a.distance(b).max(0.1);
    let k = p.windows(2 * d + 1).map(|w| (grade(w[0], w[d]) - grade(w[d], w[2 * d])) / 12.0).fold(1e-6, f32::max);
    1.0 / k
}

/// The way over the cells as a line: even points in the middle, the room to
/// the road's edge either side, then the least bent line between the edges.
/// Each point with its room left and right.
fn shape(g: &Ground, way: &[Vec3], closed: bool) -> Result<Vec<(Vec3, [f32; 2])>, String> {
    let mut c = resample(way, closed);
    let (mut sides, mut n);
    let mut k = 0;
    loop {
        // the cells' corners smoothed off, then to the middle of the road
        smooth(&mut c, closed, if k == 0 { 6 } else { 3 });
        c = resample(&c, closed);
        n = normals(&c, closed);
        sides = Vec::with_capacity(c.len());
        for (p, l) in c.iter_mut().zip(&n) {
            p.y = road(g, p.x, p.z, p.y).unwrap_or(p.y);
            sides.push([reach(g, *p, *l), reach(g, *p, -*l)]);
        }
        k += 1;
        if k == 5 {
            break;
        }
        for i in 0..c.len() {
            // (half the way: a wide spot does not throw the line about)
            let m = ((sides[i][0] - sides[i][1]) * 0.5).clamp(-1.5, 1.5);
            c[i] += n[i] * m;
        }
    }
    if c.len() < 20 {
        return Err("too short".into());
    }
    let o = least_bent(&c, &n, &sides, closed);
    Ok((0..c.len()).map(|i| {
        let mut p = c[i] + n[i] * o[i];
        p.y = road(g, p.x, p.z, p.y).unwrap_or(p.y);
        (p, [sides[i][0] - o[i], sides[i][1] + o[i]])
    }).collect())
}

/// How far the road goes from `p` along `l`, m (30 at most).
fn reach(g: &Ground, p: Vec3, l: Vec3) -> f32 {
    let (mut a, mut d) = (p, 0.0);
    while d < 30.0 {
        let q = p + l * (d + 0.25);
        let Some(y) = road(g, q.x, q.z, a.y) else { break };
        let q = Vec3::new(q.x, y, q.z);
        if wall(g, a, q) {
            break;
        }
        a = q;
        d += 0.25;
    }
    d
}

fn resample(p: &[Vec3], closed: bool) -> Vec<Vec3> {
    let mut p = p.to_vec();
    if closed {
        p.push(p[0]);
    }
    let len: f32 = p.windows(2).map(|w| w[0].distance(w[1])).sum();
    let n = (len / STEP).round().max(1.0) as usize;
    let step = len / n as f32;
    let (mut out, mut i, mut s) = (Vec::with_capacity(n + 1), 0, 0.0);
    for k in 0..if closed { n } else { n + 1 } {
        let want = k as f32 * step;
        while i + 2 < p.len() && s + p[i].distance(p[i + 1]) < want {
            s += p[i].distance(p[i + 1]);
            i += 1;
        }
        let d = p[i].distance(p[i + 1]).max(1e-6);
        out.push(p[i].lerp(p[i + 1], ((want - s) / d).min(1.0)));
    }
    out
}

fn nb(i: usize, d: i32, n: usize, closed: bool) -> usize {
    let j = i as i32 + d;
    if closed { j.rem_euclid(n as i32) as usize } else { j.clamp(0, n as i32 - 1) as usize }
}

fn smooth(c: &mut [Vec3], closed: bool, times: usize) {
    let n = c.len();
    for _ in 0..times {
        let old = c.to_vec();
        for i in if closed { 0..n } else { 1..n - 1 } {
            c[i] = old[i] * 0.5 + (old[nb(i, -1, n, closed)] + old[nb(i, 1, n, closed)]) * 0.25;
        }
    }
}

/// The left of the way at each point.
fn normals(c: &[Vec3], closed: bool) -> Vec<Vec3> {
    (0..c.len()).map(|i| {
        let t = c[nb(i, 2, c.len(), closed)] - c[nb(i, -2, c.len(), closed)];
        Vec3::new(t.z, 0.0, -t.x).normalize_or_zero()
    }).collect()
}

/// Offsets to the left of `c` inside the edges that give the least bent
/// line: least sum of squared second differences, solved point by point,
/// coarse spacing first (a corner's line is a hundred points long and a
/// single point only knows its neighbours).
fn least_bent(c: &[Vec3], l: &[Vec3], sides: &[[f32; 2]], closed: bool) -> Vec<f32> {
    let n = c.len();
    let mut o = vec![0.0f32; n];
    let room = |i: usize| {
        let (a, b) = (-(sides[i][1] - MARGIN).max(0.0), (sides[i][0] - MARGIN).max(0.0));
        (a, b)
    };
    let mut gap = [32usize, 16, 8, 4, 2, 1].into_iter().find(|g| g * 8 < n).unwrap_or(1);
    loop {
        // the coarse points: every `gap`th (the last step round a closed lap
        // may be shorter: ⚠ it bends a little more there)
        let ix: Vec<usize> = (0..n).step_by(gap).collect();
        let m = ix.len();
        // (400 rounds are within 3 cm of 40 000)
        for _ in 0..400 {
            for k in 0..m {
                let q = |d: i32| {
                    let j = ix[nb(k, d, m, closed)];
                    flat(c[j] + l[j] * o[j])
                };
                if !closed && (k < 2 || k + 2 >= m) {
                    continue;
                }
                // the place that makes the three second differences least
                let want = ((q(-1) + q(1)) * 4.0 - q(-2) - q(2)) / 6.0;
                let i = ix[k];
                let (a, b) = room(i);
                let to = (want - flat(c[i])).dot(flat(l[i]));
                o[i] = (o[i] + (to - o[i]) * 1.5).clamp(a, b);
            }
        }
        // between them, straight
        for k in 0..m {
            let (i, j) = (ix[k], if k + 1 < m { ix[k + 1] } else if closed { n } else { break });
            let (oa, ob) = (o[i], o[j % n]);
            for h in i + 1..j {
                let (a, b) = room(h);
                o[h] = (oa + (ob - oa) * (h - i) as f32 / (j - i) as f32).clamp(a, b);
            }
        }
        if gap == 1 {
            return o;
        }
        gap /= 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::track::{Collision, SurfaceDef};

    fn defs() -> Vec<SurfaceDef> {
        vec![SurfaceDef { id: "ROAD".into(), category: 1, grip: 1.0, valid: true, ..Default::default() }]
    }

    /// A road 12 m wide along `mid` (its strip of quads), flat at 0.
    fn strip(c: &mut Collision, mid: &[Vec2]) {
        for w in mid.windows(2) {
            let l = (w[1] - w[0]).normalize().perp() * 6.0;
            let e = (w[1] - w[0]).normalize() * 1.0;
            let b = c.verts.len() as u32;
            for p in [w[0] - l - e, w[0] + l - e, w[1] + l + e, w[1] - l + e] {
                c.verts.push([p.x, 0.0, p.y]);
            }
            for t in [[b, b + 1, b + 2], [b, b + 2, b + 3]] {
                c.tris.push(t);
                c.tri_surf.push(0);
            }
        }
    }

    /// Two 300 m straights joined by half circles of 40 m.
    fn oval() -> Vec<Vec2> {
        let mut m = vec![Vec2::new(40.0, -150.0), Vec2::new(40.0, 150.0)];
        let arc = |z: f32, a0: f32| (1..=24).map(move |k| (a0 + k as f32 / 24.0 * std::f32::consts::PI, z)).map(|(a, z)| Vec2::new(a.cos() * 40.0, z + a.sin() * 40.0));
        m.extend(arc(150.0, 0.0));
        m.push(Vec2::new(-40.0, -150.0));
        m.extend(arc(-150.0, std::f32::consts::PI));
        m
    }

    fn ground(c: &Collision) -> Ground {
        Ground::new(c, &defs())
    }

    #[test]
    fn a_ring_road_gives_a_lap_inside_its_edges() {
        let mut c = Collision { surfaces: vec!["ROAD".into()], ..Default::default() };
        strip(&mut c, &oval());
        let gate = (Vec3::new(46.0, 0.0, 0.0), Vec3::new(34.0, 0.0, 0.0));
        let l = follow_road(&ground(&c), &[gate], 0.0).unwrap();
        let n = l.points.len();
        assert!(l.points[0].distance(l.points[n - 1]) < 6.0, "it closes");
        // driven the way the grid faces
        assert!(l.points[5].z > l.points[0].z);
        assert!(l.sides.iter().all(|s| s[0] > 1.0 && s[1] > 1.0 && (s[0] + s[1] - 12.0).abs() < 1.5), "{:?}", l.sides);
        // out, in, out: beside the inner edge half way round the corner, on
        // the outer edge before it
        let at = |z: f32| l.points.iter().filter(|p| p.x > 0.0).min_by(|a, b| (a.z - z).abs().total_cmp(&(b.z - z).abs())).unwrap();
        assert!(at(80.0).x > 44.0, "{}", at(80.0));
        let top = l.points.iter().map(|p| p.z).fold(0.0, f32::max);
        assert!(top < 187.0, "{top}");
        // a second road leaving it: not one road, no line
        strip(&mut c, &[Vec2::new(40.0, 60.0), Vec2::new(240.0, 60.0)]);
        let e = follow_road(&ground(&c), &[gate], 0.0).unwrap_err();
        assert!(e.contains("not one road"), "{e}");
    }

    #[test]
    fn an_open_road_gives_the_way_to_its_end_through_the_gates() {
        let mut c = Collision { surfaces: vec!["ROAD".into()], ..Default::default() };
        strip(&mut c, &[Vec2::new(0.0, -20.0), Vec2::new(0.0, 600.0)]);
        let g0 = (Vec3::new(6.0, 0.0, 0.0), Vec3::new(-6.0, 0.0, 0.0));
        let at = |z: f32| (Vec3::new(6.0, 0.0, z), Vec3::new(-6.0, 0.0, z));
        let l = follow_road(&ground(&c), &[g0, at(500.0)], 0.0).unwrap();
        assert!(l.points[l.points.len() - 1].z > 590.0);
        // a gate it cannot pass
        assert!(follow_road(&ground(&c), &[g0, at(700.0)], 0.0).unwrap_err().contains("gate 1"));
    }

    #[test]
    fn a_crest_is_measured() {
        let hill = |r: f32| (-40..40).map(|k| k as f32 * STEP).map(|z| Vec3::new(0.0, -z * z / (2.0 * r), z)).collect::<Vec<_>>();
        assert!((crest(&hill(200.0)) - 200.0).abs() < 25.0);
        assert!((crest(&hill(80.0)) - 80.0).abs() < 15.0);
        // a dip is none
        assert!(crest(&hill(-80.0)) > 1000.0);
    }

    #[test]
    fn a_borrowed_line_needs_the_road_and_the_start() {
        let pts: Vec<Vec3> = (0..100).map(|k| Vec3::new(0.0, 0.0, k as f32 * 3.0)).collect();
        let at = |x: f32, yaw: f32| stands(&pts, Vec3::new(x, 0.0, 30.0), yaw);
        assert_eq!(at(2.0, 0.0), Some((10, 1.0)));
        assert!(at(2.0, std::f32::consts::PI).unwrap().1 < -0.9, "facing back");
        assert!(at(80.0, 0.0).is_none(), "nowhere near it");
        let mut c = Collision { surfaces: vec!["ROAD".into()], ..Default::default() };
        strip(&mut c, &[Vec2::new(0.0, -10.0), Vec2::new(0.0, 310.0)]);
        assert!(fits(&ground(&c), &pts));
        let off: Vec<Vec3> = pts.iter().map(|p| *p + Vec3::X * 20.0).collect();
        assert!(!fits(&ground(&c), &off));
        // a barrier across the road's end: the line ends before it
        assert_eq!(clear(&ground(&c), &pts, 10), (0, 100));
        c.walls.push([-6.0, 280.0, 6.0, 280.0, -0.2, 1.2]);
        c.wall_src.push("end".into());
        c.wall_surf.push(0);
        assert_eq!(clear(&ground(&c), &pts, 10), (0, 94));
    }
}
