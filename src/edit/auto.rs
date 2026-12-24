//! What a lap needs, set up at one press: the start line with its grid and
//! sectors on the longest straight, a pit lane beside it, cameras all round.
//! All of it is things of the map as if put down by hand.

use super::ops::flat;
use super::project::{yaw_of, Node, Object};
use super::roads::{self, Curve};
use super::Core;
use glam::Vec3;
use serde_json::json;
use std::sync::Arc;

/// The longest straight of a line: (from, length), metres.
pub fn straight(c: &Curve) -> (f32, f32) {
    let n = c.s.len();
    if n < 3 {
        return (0.0, c.len);
    }
    let bent: Vec<bool> = c.s.iter().map(|s| s.curv.abs() > 1.0 / 260.0).collect();
    let mut best = (0.0f32, 0.0f32);
    let mut i = 0;
    while i < n {
        if bent[i] {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 < n && !bent[j + 1] {
            j += 1;
        }
        let mut long = c.s[j].s - c.s[i].s;
        // over the end of a loop
        if c.closed && j + 1 == n && !bent[0] && i > 0 {
            let k = bent.iter().position(|b| *b).unwrap_or(0);
            long += c.s[k].s;
        }
        if long > best.1 {
            best = (c.s[i].s, long);
        }
        i = j + 1;
    }
    if best.1 < 1.0 { (0.0, c.len) } else { best }
}

impl Core {
    fn lap(&mut self) -> Option<Arc<Curve>> {
        match self.lap_line() {
            Some((_, l)) if l.len > 120.0 => Some(l),
            Some(_) => {
                self.warn("The road is too short for a lap");
                None
            }
            None => {
                self.warn("Draw a road first: the lap goes round it");
                None
            }
        }
    }

    /// Start line, sectors, grid and hot lap start. What is there of them
    /// already is put down anew.
    pub fn auto_start(&mut self) -> bool {
        let Some(l) = self.lap() else { return false };
        let (from, long) = straight(&l);
        Arc::make_mut(&mut self.s.objects).retain(|o| !matches!(o.kind.as_str(), "start_line" | "finish_line" | "sector_line" | "grid_spot" | "hotlap_start"));
        // towards the end of the straight, with room for the grid behind
        let start = if l.closed { from + (long * 0.62).max(long - 160.0).min(long - 10.0).max(0.0) } else { (l.len * 0.05).clamp(40.0, 130.0) };
        let steps = self.undo.steps();
        let on = |c: &Core, s: f32, side: f32| { let q = l.at(s).unwrap(); c.world.drop(q.at(side, 0.0) + Vec3::Y) };
        let p = on(self, start, 0.0);
        self.place("start_line", p, None, 0.0);
        let run = if l.closed { l.len } else { l.len - start - 60.0 };
        for k in 1..3 {
            let p = on(self, start + run * k as f32 / 3.0, 0.0);
            self.place("sector_line", p, None, 0.0);
        }
        if !l.closed {
            let p = on(self, l.len - 60.0, 0.0);
            self.place("finish_line", p, None, 0.0);
        }
        // as many cars as there is straight road for
        let (count, apart) = (self.opts.count, self.opts.apart);
        let behind = if l.closed { long.min(l.len * 0.5) } else { start - 8.0 };
        self.opts.count = ((behind / 8.0) as u32).clamp(2, if l.closed { 24 } else { 8 });
        self.opts.apart = 8.0;
        let w = l.at(start).unwrap().width;
        let p = on(self, start - 9.0, -w * 0.22);
        self.place("grid_spot", p, None, 0.0);
        (self.opts.count, self.opts.apart) = (count, apart);
        let p = on(self, if l.closed { start - (l.len * 0.12).clamp(120.0, 320.0) } else { 12.0f32.min(start * 0.4) }, 0.0);
        self.place("hotlap_start", p, None, 0.0);
        self.sel.clear();
        self.undo.join(steps, "Set up the start");
        self.say("Start line, sectors, grid and hot lap start are there. Ctrl+Z takes them back");
        true
    }

    /// A pit lane along the start, on the inside of the lap, with places,
    /// its zone and garages.
    pub fn auto_pits(&mut self) -> bool {
        let Some(l) = self.lap() else { return false };
        let Some((Some(road), _)) = self.lap_line() else {
            self.warn("The track this map is based on has its own pit lane");
            return false;
        };
        let (from, long) = straight(&l);
        if !l.closed || long < 150.0 {
            self.warn("A pit lane needs a loop with a straight of 150 m at least");
            return false;
        }
        // the lap's inside: right when it goes round clockwise
        let area: f32 = l.s.windows(2).map(|w| w[0].pos.x * w[1].pos.z - w[1].pos.x * w[0].pos.z).sum();
        let side = if area > 0.0 { 1.0 } else { -1.0 };
        let side = if self.room(&l, from, long, side) { side } else { -side };
        // out before its middle, back in after it
        let len = long.clamp(150.0, 380.0) + 40.0;
        let _ = road;
        self.lay_pits(&l, from + (long - len) * 0.5, len, side)
    }

    /// The road that is driven is an everyday one, not a race track.
    pub fn everyday(&self) -> bool {
        self.lap_line().and_then(|l| l.0).and_then(|i| self.s.road(&i).cloned()).is_some_and(|r| r.traffic && r.markings != "race")
    }

    /// Houses with their fronts to a road, on both sides of it, where there
    /// is room. Returns how many.
    pub fn auto_houses(&mut self, road: &str) -> usize {
        let Some(i) = self.s.roads.iter().position(|r| r.id == road) else { return 0 };
        let c = self.world.curves[i].clone();
        // (homes: what looks at a street and is no hall)
        let homes: Vec<(String, f32, f32)> = self.lib.assets.iter().filter(|a| a.id.starts_with("house")).map(|a| (a.id.clone(), a.size.x, a.hi.z)).collect();
        if homes.is_empty() {
            self.warn("The library has no houses");
            return 0;
        }
        let mut seed = (c.len * 100.0) as u32 ^ 0x5a17;
        let mut rnd = || { seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); (seed >> 12) as f32 / (1u32 << 20) as f32 };
        let mut there: Vec<(Vec3, f32)> = self.s.objects.iter().filter(|o| matches!(o.kind.as_str(), "prop" | "freeroam_place" | "parked_car")).map(|o| (o.pos, self.lib.get(o.s("asset")).map_or(4.0, |(_, a)| a.size.x.max(a.size.z) * 0.5))).collect();
        let mut n = 0;
        for side in [-1.0f32, 1.0] {
            let mut at = 14.0 + rnd() * 10.0;
            while at < c.len - 14.0 {
                let (id, wide, front) = &homes[(rnd() * homes.len() as f32) as usize % homes.len()];
                let step = wide + 7.0 + rnd() * 9.0;
                let back = 5.0 + rnd() * 3.5;
                let q = c.at(at + wide * 0.5);
                at += step;
                let Some(q) = q else { break };
                let p = self.world.drop(q.at(side * (q.width * 0.5 + 2.0 + back + front), 0.0) + Vec3::Y * 2.0);
                let r = wide * 0.5 + 1.5;
                // level enough, clear of every road and of what stands there
                let y: Vec<f32> = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)].iter().filter_map(|(a, b)| self.world.probe(p.x + a * r, p.z + b * r, p.y + 20.0)).map(|h| h.p.y).collect();
                let steep = y.iter().any(|h| (h - p.y).abs() > 2.2);
                let road_near = self.world.curves.iter().any(|c| c.nearest(p).is_some_and(|(k, u, _)| { let s = c.lerp(k, u); flat(s.pos, p) < s.width * 0.5 + r + 1.0 }));
                if steep || road_near || there.iter().any(|t| flat(t.0, p) < t.1 + r + 1.0) {
                    continue;
                }
                let mut o = Object::new("prop", p, (yaw_of(q.right * -side) * 10.0).round() / 10.0);
                o.set("asset", json!(id));
                o.set("solid", json!(true));
                self.s.add(o);
                there.push((p, r));
                n += 1;
            }
        }
        if n > 0 {
            self.sel.clear();
            self.commit("Houses along the road");
        }
        n
    }

    /// The pit lane itself: out at `a` metres along the lap, back in `len`
    /// metres on, on a side of it. One step.
    pub fn lay_pits(&mut self, l: &Arc<Curve>, a: f32, len: f32, side: f32) -> bool {
        let steps = self.undo.steps();
        let w = l.at(a).unwrap().width;
        let at = |s: f32, out: f32| l.at(a + s).unwrap().at(side * out, 0.0);
        let far = w * 0.5 + 17.0;
        let pts = [(0.0, w * 0.15), (len * 0.13, far * 0.62), (len * 0.24, far), (len * 0.5, far), (len * 0.76, far), (len * 0.87, far * 0.62), (len, w * 0.15)];
        let mut r = roads::preset("pit_lane").road("Pit lane");
        r.id = self.s.free_id("r");
        r.nodes = pts.iter().map(|(s, o)| Node::at(at(*s, *o), 10.0)).collect();
        let pit = r.id.clone();
        let last = r.nodes.len() - 1;
        Arc::make_mut(&mut self.s.roads).push(Arc::new(r));
        self.world.sync(&self.s);
        self.snap_node(&pit, last);
        self.snap_node(&pit, 0);
        self.commit("Pit lane");
        let i = self.s.roads.iter().position(|r| r.id == pit).unwrap();
        let c = self.world.curves[i].clone();
        // the level middle of it
        let (p0, p1) = (c.len * 0.26, c.len * 0.74);
        Arc::make_mut(&mut self.s.objects).retain(|o| !matches!(o.kind.as_str(), "pit_spot" | "pit_zone"));
        let (count, apart, asset) = (self.opts.count, self.opts.apart, self.opts.asset.clone());
        let n = (((p1 - p0) / 9.0) as u32).clamp(2, 24);
        (self.opts.count, self.opts.apart) = (n, (p1 - p0) / n as f32);
        // (their place is on the garages' side of the lane)
        let p = c.at(p0 + 2.0).unwrap().at(side * 2.6, 0.0);
        self.place("pit_spot", p, None, 0.0);
        (self.opts.count, self.opts.apart) = (count, apart);
        let edge = |s: f32, k: f32| c.at(c.len * 0.18 + s * c.len * 0.64).unwrap().at(k * 5.0, 0.0);
        let mut zone: Vec<Vec3> = (0..=8).map(|i| edge(i as f32 / 8.0, 1.0)).collect();
        zone.extend((0..=8).rev().map(|i| edge(i as f32 / 8.0, -1.0)));
        self.place_points("pit_zone", &zone);
        if let Some((_, g)) = self.lib.get("garage") {
            let (wide, front) = (g.size.x.max(3.0) + 0.05, g.hi.z);
            self.opts.asset = "garage".into();
            for k in 0..((p1 - p0) / wide) as u32 {
                let q = c.at(p0 + wide * (k as f32 + 0.5)).unwrap();
                let p = self.world.drop(q.at(side * (q.width * 0.5 + 2.5 + front), 0.0));
                self.place("prop", p, Some(yaw_of(q.right * -side)), 0.0);
            }
        }
        self.opts.asset = asset;
        self.sel.clear();
        self.undo.join(steps, "A pit lane");
        self.say("The pit lane is there, with places, garages and its speed zone");
        true
    }

    /// Is there room for a pit lane on that side: no road, no steep hill?
    pub fn room(&self, l: &Curve, from: f32, long: f32, side: f32) -> bool {
        (0..=8).all(|i| {
            let q = l.at(from + long * i as f32 / 8.0).unwrap();
            let p = q.at(side * (q.width * 0.5 + 26.0), 0.0);
            self.world.curves.iter().all(|c| c.nearest(p).map_or(true, |(k, u, _)| flat(c.lerp(k, u).pos, p) > 12.0))
                && self.land(p + Vec3::Y * 60.0).is_some_and(|y| (y - q.pos.y).abs() < 9.0)
        })
    }

    /// TV cameras all round the lap, outside the bends. The ones there are
    /// (of the first set) go.
    pub fn auto_cameras(&mut self) -> bool {
        let Some(l) = self.lap() else { return false };
        let steps = self.undo.steps();
        Arc::make_mut(&mut self.s.objects).retain(|o| o.kind != "tv_camera" || o.f("set", 1.0) != 1.0);
        let n = (l.len / 240.0).round().clamp(3.0, 60.0) as usize;
        for j in 0..n {
            let s = (j as f32 + 0.5) * l.len / n as f32;
            let (Some(a), Some(b), Some(d)) = (l.at(s - 25.0), l.at(s), l.at(s + 25.0)) else { continue };
            let left = a.fwd.cross(d.fwd).y > 0.0;
            let out = b.width * 0.5 + 8.0;
            let p = self.world.drop(b.at(if left { out } else { -out }, 0.0) + Vec3::Y * 30.0);
            self.place("tv_camera", p, None, 0.0);
        }
        self.sel.clear();
        self.undo.join(steps, "Cameras round the lap");
        self.say(format!("{n} cameras stand round the lap. Pick one and look through it"));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::super::ops::flat;
    use super::super::script::run_all;
    use super::super::{project, templates};

    #[test]
    fn a_lap_is_set_up_at_one_press() {
        let mut c = templates::make("empty", super::super::project::tmp("auto"), "a", "a").unwrap();
        assert!(!c.auto_start(), "no road yet");
        run_all(&mut c, "road race -200 -150 0 -155 200 -150 300 0 200 150 -200 150 -300 0 close").unwrap();
        let before = c.s.to_json();
        assert!(c.auto_start());
        run_all(&mut c, "expect 1 start_line\nexpect 2 sector_line\nexpect 1 hotlap_start").unwrap();
        let grid = c.s.objects.iter().filter(|o| o.kind == "grid_spot").count();
        assert!(grid >= 8, "{grid}");
        assert!(c.auto_pits() && c.auto_cameras());
        run_all(&mut c, "expect 2 roads\nexpect 2 joins\nexpect 1 pit_zone").unwrap();
        assert!(c.s.objects.iter().filter(|o| o.kind == "pit_spot").count() >= 6);
        // the start line is ahead of the grid
        let at = |k: &str| c.s.objects.iter().find(|o| o.kind == k).unwrap().pos;
        let l = c.lap_line().unwrap().1;
        let s = |p| { let (i, u, _) = l.nearest(p).unwrap(); l.lerp(i, u).s };
        assert!((s(at("start_line")) - s(at("grid_spot")) - 9.0).abs() < 0.5);
        // each was one step
        run_all(&mut c, "undo 3").unwrap();
        assert_eq!(c.s.to_json(), before);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn houses_look_at_their_road_and_leave_room() {
        let mut c = templates::make("empty", project::tmp("houses"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -200 0 200 0\nroad two_lane 0 0 0 150").unwrap();
        let n = c.auto_houses("r1");
        assert!(n >= 10, "{n}");
        for (k, o) in c.s.objects.iter().enumerate() {
            // off both roads, the front to its own
            assert!(o.pos.z.abs() > 8.0 && (o.pos.z < 0.0 || o.pos.x.abs() > 6.0), "{:?}", o.pos);
            assert!(super::super::project::dir_of(o.yaw).z * o.pos.z < 0.0);
            assert!(c.s.objects[..k].iter().all(|q| flat(q.pos, o.pos) > 8.0));
        }
        // once more finds no room for as many
        assert!(c.auto_houses("r1") < n / 2 && c.everyday());
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn a_hill_climb_starts_at_its_foot() {
        let mut c = templates::make("empty", super::super::project::tmp("auto2"), "a", "a").unwrap();
        run_all(&mut c, "road touge -400 -100 -200 0 0 -50 200 60 400 0").unwrap();
        assert!(c.auto_start());
        run_all(&mut c, "expect 1 finish_line\nexpect 1 start_line").unwrap();
        assert!(!c.auto_pits());
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
