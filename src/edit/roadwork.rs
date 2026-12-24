//! Road pieces and edges: crossings and roundabouts at one click, a kerb on
//! one corner only, guard rails where it goes down beside the road.

use super::ops::{flat, node_no};
use super::project::{dir_of, right_of, Junction, Node};
use super::roads::{self, Curve};
use super::{Core, Sel};
use glam::Vec3;
use serde_json::json;
use std::sync::Arc;

pub const PIECES: &[(&str, &str, char, &str)] = &[
    ("tee", "T crossing", '\u{E8AB}', "A road branches off to the side you click"),
    ("cross", "Crossing", '\u{E710}', "A road straight across"),
    ("round", "Roundabout", '\u{E72C}', "Takes the place of what meets there, or stands alone with four roads"),
];

/// Length of the new roads of a piece.
const ARM: f32 = 45.0;

/// A stretch beside a road, metres along it; side -1 left, 1 right.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stretch {
    pub side: f32,
    pub from: f32,
    pub to: f32,
}

impl Core {
    fn new_road(&mut self, name: &str, pts: &[Vec3], race: bool) -> String {
        let mut p = &roads::PRESETS[self.opts.preset];
        if (p.id == "race" || p.id == "pit_lane") && !race {
            p = roads::preset("two_lane");
        }
        let mut r = p.road(name);
        r.id = self.s.free_id("r");
        r.nodes = pts.iter().map(|q| {
            let y = self.world.probe(q.x, q.z, q.y + 6.0).map_or(q.y, |h| h.p.y);
            Node::at(Vec3::new(q.x, y, q.z), p.width)
        }).collect();
        let id = r.id.clone();
        Arc::make_mut(&mut self.s.roads).push(Arc::new(r));
        self.world.sync(&self.s);
        id
    }

    fn join_at(&mut self, pos: Vec3, ends: Vec<(String, serde_json::Value)>) {
        let id = self.s.free_id("j");
        Arc::make_mut(&mut self.s.junctions).push(Arc::new(Junction { id, pos, ends, kind: "give_way".into(), x: Default::default() }));
    }

    fn end_of(&self, id: &str, n: usize) -> serde_json::Value {
        let r = self.s.road(id).unwrap();
        json!(if r.closed { n.to_string() } else if n == 0 { "start".into() } else if n + 1 == r.nodes.len() { "end".into() } else { n.to_string() })
    }

    /// One of PIECES at a spot: on the road there, or by itself in the
    /// country, looking along `yaw`. One step.
    pub fn piece(&mut self, what: &str, at: Vec3, yaw: f32) -> bool {
        let steps = self.undo.steps();
        let ok = match what {
            "round" => self.roundabout(at, yaw),
            _ => self.crossing(what == "cross", at, yaw),
        };
        if ok {
            self.tidy_junctions();
            self.sel.clear();
            self.commit("Road piece");
            self.undo.join(steps, PIECES.iter().find(|p| p.0 == what).map_or("Road piece", |p| p.1));
            self.say("Pull the ends of the new roads to where they go");
        }
        ok
    }

    fn crossing(&mut self, both: bool, at: Vec3, yaw: f32) -> bool {
        let Some((id, p, s)) = self.road_near(at, None) else {
            // by itself: a road, and the other on it
            let (f, r) = (dir_of(yaw), right_of(dir_of(yaw)));
            let a = self.new_road("Road", &[at - f * ARM, at, at + f * ARM], false);
            let c = self.s.road(&a).unwrap().nodes[1].pos;
            let q = if both { vec![c - r * ARM, c, c + r * ARM] } else { vec![c, c + r * ARM] };
            let b = self.new_road("Side road", &q, false);
            let k = both as usize;
            self.s.edit_road(&b, |q| q.nodes[k].pos = c);
            let e = self.end_of(&b, k);
            self.join_at(c, vec![(a, json!("1")), (b, e)]);
            return true;
        };
        let i = self.s.roads.iter().position(|r| r.id == id).unwrap();
        let c = self.world.curves[i].clone();
        let Some(q) = c.at(s) else { return false };
        if !c.closed && (s < 8.0 || s > c.len - 8.0) {
            self.warn("The road ends here: click further along it, or draw on from its end");
            return false;
        }
        if self.s.junctions.iter().any(|j| flat(j.pos, p) < 14.0) {
            self.warn("There is a crossing here already");
            return false;
        }
        let side = if (at - q.pos).dot(q.right) < 0.0 { -1.0 } else { 1.0 };
        let Some(n) = self.insert_node(&id, q.pos) else { return false };
        let m = self.s.road(&id).unwrap().nodes[n].pos;
        let d = q.right * side;
        let pts = if both { vec![m - d * ARM, m, m + d * ARM] } else { vec![m, m + d * ARM] };
        let b = self.new_road("Side road", &pts, false);
        let k = both as usize;
        self.s.edit_road(&b, |r| r.nodes[k].pos = m);
        let ends = vec![(id.clone(), self.end_of(&id, n)), (b.clone(), self.end_of(&b, k))];
        self.join_at(m, ends);
        self.world.sync(&self.s);
        true
    }

    /// What lies in a circle is taken out of every road that runs there; the
    /// ends left over: (road, at its start, where).
    fn cut_circle(&mut self, mid: Vec3, r: f32) -> Vec<(String, bool, Vec3)> {
        let mut out = Vec::new();
        let ids: Vec<String> = self.s.roads.iter().map(|r| r.id.clone()).collect();
        // crossings in there are no more
        let near: Vec<String> = self.s.junctions.iter().filter(|j| flat(j.pos, mid) < r).map(|j| j.id.clone()).collect();
        if !near.is_empty() {
            Arc::make_mut(&mut self.s.junctions).retain(|j| !near.contains(&j.id));
        }
        for id in ids {
            let i = self.s.roads.iter().position(|q| q.id == id).unwrap();
            let c: Arc<Curve> = self.world.curves[i].clone();
            let inside: Vec<usize> = (0..c.s.len()).filter(|k| flat(c.s[*k].pos, mid) < r && (c.s[*k].pos.y - mid.y).abs() < 5.0).collect();
            let (Some(&a), Some(&b)) = (inside.first(), inside.last()) else { continue };
            // (round the end of a loop the first and last sample are inside)
            let wraps = c.closed && a == 0 && b + 1 == c.s.len();
            let (a, b) = if wraps {
                let gap = (0..c.s.len()).find(|k| !inside.contains(k)).unwrap_or(0);
                let back = (0..c.s.len()).rev().find(|k| !inside.contains(k)).unwrap_or(0);
                (back + 1, gap.saturating_sub(1))
            } else { (a, b) };
            let (pa, pb) = (c.s[a.min(c.s.len() - 1)].pos, c.s[b].pos);
            let keeps_a = c.closed || a > 2;
            let keeps_b = c.closed || b + 3 < c.s.len();
            if !keeps_a && !keeps_b {
                Arc::make_mut(&mut self.s.roads).retain(|q| q.id != id);
                self.world.sync(&self.s);
                continue;
            }
            // (behind first: the numbers before it stay)
            let nb = if keeps_b { self.insert_node(&id, pb) } else { None };
            let na = if keeps_a { self.insert_node(&id, pa) } else { None };
            let nb = nb.map(|n| self.s.road(&id).unwrap().nodes.iter().position(|q| flat(q.pos, pb) < 1.6).unwrap_or(n));
            let road = (**self.s.road(&id).unwrap()).clone();
            if c.closed {
                // an open road from behind the circle all the way round
                let (Some(na), Some(nb)) = (na, nb) else { continue };
                let n = road.nodes.len();
                let list: Vec<usize> = (0..n).map(|k| (nb + k) % n).take_while({ let mut done = false; move |k| { let go = !done; done |= *k == na; go } }).collect();
                self.s.edit_road(&id, |q| { q.closed = false; q.nodes = list.iter().map(|k| road.nodes[*k].clone()).collect(); });
                self.renumber_ends(&id, &id, |k| list.iter().position(|q| *q == k), list.len());
                out.push((id.clone(), true, pb));
                out.push((id.clone(), false, pa));
                self.world.sync(&self.s);
                continue;
            }
            match (na, nb) {
                (Some(na), Some(nb)) => {
                    let mut t = road.clone();
                    t.id = self.s.free_id("r");
                    t.nodes = road.nodes[nb..].to_vec();
                    let new = t.id.clone();
                    let len = t.nodes.len();
                    self.s.edit_road(&id, |q| q.nodes.truncate(na + 1));
                    Arc::make_mut(&mut self.s.roads).push(Arc::new(t));
                    self.renumber_ends(&id, &new, |k| k.checked_sub(nb), len);
                    out.push((id.clone(), false, pa));
                    out.push((new, true, pb));
                }
                (Some(na), None) => {
                    self.s.edit_road(&id, |q| q.nodes.truncate(na + 1));
                    out.push((id.clone(), false, pa));
                }
                (None, Some(nb)) => {
                    self.s.edit_road(&id, |q| { q.nodes.drain(..nb); });
                    let n = self.s.road(&id).unwrap().nodes.len();
                    self.renumber_ends(&id, &id, |k| k.checked_sub(nb), n);
                    out.push((id.clone(), true, pb));
                }
                _ => {}
            }
            self.world.sync(&self.s);
        }
        out
    }

    /// Crossings that name points of `old`: those `to` gives a number are on
    /// `new` (with `len` points) now.
    fn renumber_ends(&mut self, old: &str, new: &str, to: impl Fn(usize) -> Option<usize>, len: usize) {
        let js = self.s.junctions.iter().map(|j| {
            if !j.ends.iter().any(|e| e.0 == old) {
                return j.clone();
            }
            let mut j = (**j).clone();
            for e in j.ends.iter_mut().filter(|e| e.0 == old) {
                let k = match e.1.as_str() { Some("end") if old != new => Some(len - 1), Some("start" | "end") => None, _ => node_no(&e.1).and_then(&to) };
                if let Some(k) = k.filter(|k| *k < len) {
                    *e = (new.to_string(), json!(if k == 0 { "start".into() } else if k + 1 == len { "end".into() } else { k.to_string() }));
                }
            }
            Arc::new(j)
        }).collect();
        self.s.junctions = Arc::new(js);
    }

    fn roundabout(&mut self, at: Vec3, yaw: f32) -> bool {
        // in the middle of what is there
        let mid = self.s.junctions.iter().map(|j| j.pos).filter(|p| flat(*p, at) < 14.0).min_by(|a, b| flat(*a, at).total_cmp(&flat(*b, at)))
            .or_else(|| self.road_near(at, None).map(|q| q.1)).unwrap_or(at);
        if let Some((Some(lap), _)) = self.lap_line() {
            if self.s.road(&lap).is_some_and(|r| r.closed && roads::is_race(r)) && self.road_near(mid, None).is_some_and(|q| q.0 == lap) {
                self.warn("The race track would not go round any more: a roundabout belongs on other roads");
                return false;
            }
        }
        const R: f32 = 17.0;
        let mut arms = self.cut_circle(mid, R);
        if arms.is_empty() {
            for k in 0..4 {
                let d = dir_of(yaw + k as f32 * 90.0);
                let id = self.new_road("Road", &[mid + d * R, mid + d * (R + ARM * 0.5), mid + d * (R + ARM)], false);
                let p = self.s.road(&id).unwrap().nodes[0].pos;
                arms.push((id, true, p));
            }
        }
        // the ring through the ends, with points between them; round the way
        // the traffic goes
        let left = self.s.meta.get("traffic").and_then(|t| t.get("side")).and_then(|v| v.as_str()) == Some("left");
        // (clockwise from above on this map is a growing angle from +x to +z)
        let turn = if left { 1.0f32 } else { -1.0 };
        let angle = |p: Vec3| ((p.z - mid.z).atan2(p.x - mid.x) * turn).rem_euclid(std::f32::consts::TAU);
        let mut list: Vec<(f32, f32, Option<usize>)> = arms.iter().enumerate().map(|(i, a)| (angle(a.2), a.2.y, Some(i))).collect();
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
        let n = list.len();
        let mut ring: Vec<(f32, f32, Option<usize>)> = Vec::new();
        for k in 0..n {
            let (a, b) = (list[k], list[(k + 1) % n]);
            let span = if n == 1 { std::f32::consts::TAU } else { (b.0 - a.0).rem_euclid(std::f32::consts::TAU) };
            ring.push(a);
            let m = (span / 0.7).round().max(1.0) as usize;
            for q in 1..m {
                let u = q as f32 / m as f32;
                ring.push((a.0 + span * u, a.1 + (b.1 - a.1) * u, None));
            }
        }
        let mut r = roads::preset("two_lane").road("Roundabout");
        r.id = self.s.free_id("r");
        r.closed = true;
        (r.lanes, r.markings, r.speed_kmh) = ((1, 0), "edge_lines".into(), 30.0);
        r.nodes = ring.iter().map(|(a, y, _)| { let a = a * turn; Node::at(Vec3::new(mid.x + a.cos() * R, *y, mid.z + a.sin() * R), 7.0) }).collect();
        let id = r.id.clone();
        let spots: Vec<(usize, usize, Vec3)> = ring.iter().enumerate().filter_map(|(k, q)| q.2.map(|a| (k, a, r.nodes[k].pos))).collect();
        Arc::make_mut(&mut self.s.roads).push(Arc::new(r));
        for (k, a, p) in spots {
            let (road, start, _) = arms[a].clone();
            self.s.edit_road(&road, |r| { let n = if start { 0 } else { r.nodes.len() - 1 }; r.nodes[n].pos = p; });
            self.join_at(p, vec![(id.clone(), json!(k.to_string())), (road, json!(if start { "start" } else { "end" }))]);
        }
        self.world.sync(&self.s);
        true
    }

    // ----------------------------------------------------------- the edges --

    /// Along `at` the edge is `what`; before and after it stays as it was.
    pub fn edge_between(&mut self, road: &str, at: Stretch, what: &str) -> bool {
        let Some(i) = self.s.roads.iter().position(|r| r.id == road) else { return false };
        let c = self.world.curves[i].clone();
        let (Some(a), Some(b)) = (c.at(at.from), c.at(at.to)) else { return false };
        let own = roads::edge_at(&self.s.roads[i], b.node, at.side).to_string();
        let to_end = !c.closed && at.to > c.len - 4.0;
        if !to_end && self.insert_node(road, b.pos).is_none() {
            return false;
        }
        if self.insert_node(road, a.pos).is_none() {
            return false;
        }
        let near = |r: &super::project::Road, p: Vec3| (0..r.nodes.len()).min_by(|x, y| flat(r.nodes[*x].pos, p).total_cmp(&flat(r.nodes[*y].pos, p))).unwrap_or(0);
        self.s.edit_road(road, |r| {
            let (from, to) = (near(r, a.pos), if to_end { r.nodes.len() } else { near(r, b.pos) });
            let n = r.nodes.len();
            let mut set = |k: usize, w: Option<&str>| { let e = &mut r.nodes[k % n]; *(if at.side < 0.0 { &mut e.left } else { &mut e.right }) = w.map(str::to_string) };
            set(from, Some(what));
            let mut k = from + 1;
            let stop = if to < from { to + n } else { to };
            while k < stop {
                set(k, None);
                k += 1;
            }
            if !to_end {
                set(to, Some(&own));
            }
            // (round the start of a loop what is said last still holds)
            if to < from && to > 0 {
                set(0, Some(what));
            }
        });
        self.world.sync(&self.s);
        true
    }

    /// The bend a point of a road lies in: from where to where, and its
    /// inside (-1 left, 1 right).
    pub fn bend_at(&self, road: &str, p: Vec3) -> Option<Stretch> {
        let i = self.s.roads.iter().position(|r| r.id == road)?;
        let c = &self.world.curves[i];
        let (k, ..) = c.nearest(p)?;
        // the tightest place within 30 m is its middle
        let s0 = c.s[k].s;
        let mid = (0..c.s.len()).filter(|j| (c.s[*j].s - s0).abs() < 30.0).max_by(|a, b| c.s[*a].curv.abs().total_cmp(&c.s[*b].curv.abs()))?;
        let bent = |j: usize| c.s[j].curv.abs() > (1.0f32 / 400.0).max(c.s[mid].curv.abs() * 0.25) && c.s[j].curv.signum() == c.s[mid].curv.signum();
        if c.s[mid].curv.abs() < 1.0 / 400.0 {
            return None;
        }
        let (mut a, mut b) = (mid, mid);
        while a > 0 && bent(a - 1) { a -= 1; }
        while b + 1 < c.s.len() && bent(b + 1) { b += 1; }
        // which side is inside: where the road turns to
        let turn = c.s[a].fwd.cross(c.s[b].fwd).y;
        Some(Stretch { side: if turn > 0.0 { -1.0 } else { 1.0 }, from: c.s[a].s, to: c.s[b].s })
    }

    /// A kerb on the inside of the bend at the picked point, or none there
    /// any more when it has one.
    pub fn kerb_here(&mut self, road: &str, n: usize) -> bool {
        let Some(p) = self.s.road(road).and_then(|r| r.nodes.get(n)).map(|n| n.pos) else { return false };
        let Some(b) = self.bend_at(road, p) else {
            self.warn("The road is straight here: kerbs belong in a bend");
            return false;
        };
        let r = self.s.road(road).unwrap().clone();
        let i = self.s.roads.iter().position(|r| r.id == road).unwrap();
        let mid = self.world.curves[i].at((b.from + b.to) * 0.5).map_or(0, |s| s.node);
        let has = roads::edge_at(&r, mid, b.side) == "kerb";
        let own = if b.side < 0.0 { r.edge_left.clone() } else { r.edge_right.clone() };
        let ok = if has {
            // (what began it goes; what is said after it still holds)
            let k = (0..=mid).rev().find(|k| (if b.side < 0.0 { &r.nodes[*k].left } else { &r.nodes[*k].right }).is_some()).unwrap_or(0);
            self.s.edit_road(road, |r| *(if b.side < 0.0 { &mut r.nodes[k].left } else { &mut r.nodes[k].right }) = Some(own));
            true
        } else {
            self.edge_between(road, b, "kerb")
        };
        if ok {
            self.sel = vec![Sel::Road(road.into())];
            self.commit(if has { "Take a kerb away" } else { "Kerb in a bend" });
        }
        ok
    }

    /// Stretches of a road where it goes down beside it and nothing holds a
    /// car: (where, how deep).
    pub fn drops(&self, road: &str) -> Vec<(Stretch, f32)> {
        let Some(i) = self.s.roads.iter().position(|r| r.id == road) else { return Vec::new() };
        let (r, c) = (&self.s.roads[i], &self.world.curves[i]);
        let mut out: Vec<(Stretch, f32)> = Vec::new();
        for side in [-1.0f32, 1.0] {
            let mut run: Option<(f32, f32, f32)> = None;
            let mut close = |run: &mut Option<(f32, f32, f32)>| if let Some((a, b, d)) = run.take() {
                // (a rail begins a little before it is needed)
                if b - a > 6.0 {
                    out.push((Stretch { side, from: (a - 6.0).max(0.0), to: (b + 6.0).min(c.len) }, d));
                }
            };
            for q in c.s.iter().step_by(2) {
                let h = q.width * 0.5;
                let held = matches!(roads::edge_at(r, q.node, side), "barrier" | "wall");
                let edge = q.at(side * h, 0.0).y;
                let y = |d: f32| { let p = q.at(side * (h + d), 0.0); self.world.probe(p.x, p.z, edge + 1.5).map_or(edge, |x| x.p.y) };
                // steep and deep: a car that leaves the road does not come back
                let (a, b) = (edge - y(5.0), edge - y(10.0));
                let deep = if held { 0.0 } else { a.max(b) };
                if deep > 2.6 {
                    run = Some(match run { Some((a, _, d)) => (a, q.s, d.max(deep)), None => (q.s, q.s, deep) });
                } else if run.is_some_and(|x| held || q.s - x.1 > 28.0) {
                    close(&mut run);
                }
            }
            close(&mut run);
        }
        out
    }

    /// Guard rails there. Returns how many stretches.
    pub fn rail_drops(&mut self, road: &str) -> usize {
        let list = self.drops(road);
        for (s, _) in &list {
            self.edge_between(road, *s, "barrier");
        }
        if !list.is_empty() {
            self.commit("Guard rails where it goes down");
            self.say(format!("Guard rails on {} stretch{}", list.len(), if list.len() == 1 { "" } else { "es" }));
        }
        list.len()
    }
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates};
    use super::*;

    fn sound(c: &Core) {
        for j in c.s.junctions.iter() {
            assert!(j.ends.len() >= 2, "{j:?}");
            for (id, e) in &j.ends {
                let r = c.s.road(id).unwrap_or_else(|| panic!("{j:?}"));
                let p = match e.as_str() { Some("start") => r.nodes[0].pos, Some("end") => r.nodes[r.nodes.len() - 1].pos, _ => r.nodes[node_no(e).unwrap()].pos };
                assert!(p.distance(j.pos) < 0.3, "{id} {e} is {} m off", p.distance(j.pos));
            }
        }
        assert!(c.s.roads.iter().all(|r| r.nodes.len() > 1));
        let ids: std::collections::HashSet<&str> = c.s.roads.iter().map(|r| r.id.as_str()).collect();
        assert_eq!(ids.len(), c.s.roads.len());
    }

    #[test]
    fn crossings_at_one_click() {
        let mut c = templates::make("empty", project::tmp("piece"), "a", "a").unwrap();
        let at = |c: &Core, x: f32, z: f32| c.world.drop(Vec3::new(x, 50.0, z));
        let (p, q) = (at(&c, 0.0, -300.0), at(&c, 0.0, 300.0));
        assert!(c.piece("cross", p, 0.0) && c.piece("tee", q, 90.0));
        assert_eq!((c.s.roads.len(), c.s.junctions.len()), (4, 2));
        sound(&c);
        run_all(&mut c, "undo 2\nexpect 0 roads\nroad two_lane -200 0 200 0").unwrap();
        // on a road: it runs on through, the new one to the side clicked
        let p = at(&c, 40.0, 2.0);
        assert!(c.piece("tee", p, 0.0));
        sound(&c);
        assert_eq!((c.s.roads.len(), c.s.junctions.len()), (2, 1));
        assert!(c.s.roads[1].nodes[1].pos.z > 30.0);
        assert!(!c.piece("cross", p, 0.0), "not twice in one place");
        let p = at(&c, -60.0, 0.0);
        assert!(c.piece("cross", p, 0.0));
        sound(&c);
        // the crossing becomes a roundabout with its four roads
        assert!(c.piece("round", p, 0.0));
        sound(&c);
        let ring = c.s.roads.iter().find(|r| r.closed).unwrap();
        assert_eq!(c.s.junctions.iter().filter(|j| j.ends.iter().any(|e| e.0 == ring.id)).count(), 4);
        assert_eq!(ring.lanes, (1, 0));
        // counter-clockwise seen from above (north up, x to the east)
        let m = ring.nodes.iter().map(|n| n.pos).sum::<Vec3>() / ring.nodes.len() as f32;
        let (a, b) = (ring.nodes[0].pos - m, ring.nodes[1].pos - m);
        assert!(a.cross(b).y > 0.0);
        // traffic finds its way
        let n = crate::traffic::Net::from_scene(&super::super::lanes::plan(&c).unwrap().scene());
        assert_eq!(n.stats.unresolved, 0, "{}", n.report());
        // the T it was next to is still one
        assert_eq!(c.s.junctions.iter().filter(|j| !j.ends.iter().any(|e| e.0 == ring.id)).count(), 1);
        run_all(&mut c, "undo").unwrap();
        sound(&c);
        assert!(c.s.roads.iter().all(|r| !r.closed));
        // alone in the country
        let p = at(&c, 0.0, 350.0);
        assert!(c.piece("round", p, 20.0));
        sound(&c);
        // through a loop's own start
        run_all(&mut c, "road two_lane -300 -200 -100 -200 -100 -400 -300 -400 close").unwrap();
        let id = c.s.roads.last().unwrap().id.clone();
        let p = c.s.roads.last().unwrap().nodes[0].pos;
        assert!(c.piece("round", p, 0.0));
        sound(&c);
        assert!(!c.s.road(&id).unwrap().closed);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn a_kerb_in_one_bend_and_rails_at_a_drop() {
        let mut c = templates::make("empty", project::tmp("edge"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -200 0 -60 0 20 60 20 200").unwrap();
        assert!(c.kerb_here("r1", 2));
        let r = c.s.road("r1").unwrap().clone();
        let said: Vec<_> = r.nodes.iter().map(|n| (n.left.clone(), n.right.clone())).collect();
        // from east towards south (+z): to the right
        assert!(r.nodes.iter().any(|n| n.right.as_deref() == Some("kerb")) && r.nodes.iter().all(|n| n.left.is_none()), "{said:?}");
        assert_eq!(roads::edge_at(&r, r.nodes.len() - 1, 1.0), "grass");
        let k = r.nodes.iter().position(|n| n.right.as_deref() == Some("kerb")).unwrap();
        assert!(c.kerb_here("r1", k + 1));
        assert!(c.s.road("r1").unwrap().nodes.iter().all(|n| n.right.as_deref() != Some("kerb")));
        assert!(!c.kerb_here("r1", 0));
        // a road on a dam: down on both sides
        run_all(&mut c, "undo 3\nroad two_lane 0 -300 0 -100").unwrap();
        let id = c.s.roads.last().unwrap().id.clone();
        c.s.edit_road(&id, |r| { r.shape_terrain = 6.0; r.nodes.iter_mut().for_each(|n| n.pos.y += 6.0) });
        c.commit("up");
        let d = c.drops(&id);
        assert!(d.len() == 2 && d.iter().all(|x| x.1 > 3.0 && x.0.to - x.0.from > 120.0), "{d:?}");
        assert_eq!(c.rail_drops(&id), 2);
        assert!(c.drops(&id).is_empty(), "{:?}", c.drops(&id));
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
