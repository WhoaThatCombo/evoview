//! What the tools do to the map: putting things down, moving them, roads
//! and where they meet. Every one of them ends in one undo step.

use super::kinds::{self, Shape};
use super::project::{dir_of, num, right_of, vec, wrap_deg, yaw_of, Junction, Node, Object, State};
use super::roads::{self, Curve, Sample};
use super::{Core, Sel};
use glam::{Vec2, Vec3};
use serde_json::{json, Value};
use std::sync::Arc;

/// How near a road's middle still counts as on it, for things that line up
/// with it.
const REACH: f32 = 30.0;

/// How close two roads are brought together by a click or a drag.
pub const SNAP: f32 = 7.0;

impl Core {
    /// The heading a thing gets at `p`: along the road, else as given.
    pub fn heading(&self, p: Vec3, else_: f32) -> f32 {
        self.world.along(p, REACH).map_or(else_, |s| yaw_of(s.fwd))
    }

    /// The land without the roads in it (a road's points go by it).
    pub fn land(&self, p: Vec3) -> Option<f32> {
        match &self.s.terrain {
            Some(t) => t.sample(p.x, p.z).map(|h| h.0),
            None => self.world.base.as_ref()?.probe(p.x, p.z, p.y + 3.0).map(|h| h.y),
        }
    }

    pub fn next_order(&self, kind: &str) -> i64 {
        self.s.objects.iter().filter(|o| o.kind == kind).map(|o| o.f("order", -1.0) as i64).max().unwrap_or(-1) + 1
    }

    /// The numbers of a kind's places without gaps, in the order they have.
    fn renumber(&mut self, kind: &str) {
        let mut v: Vec<(f32, usize, String)> = self.s.objects.iter().enumerate().filter(|(_, o)| o.kind == kind).map(|(i, o)| (o.f("order", 0.0), i, o.id.clone())).collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        for (n, (was, _, id)) in v.into_iter().enumerate() {
            if was != n as f32 {
                self.s.edit(&id, |o| o.set("order", n as i64));
            }
        }
    }

    /// Puts a kind down at `at` (on the ground), facing `yaw` or along the
    /// road. Places come `count` at a time, in a row. Returns the new ids.
    pub fn place(&mut self, kind: &str, at: Vec3, yaw: Option<f32>, else_yaw: f32) -> Vec<String> {
        let k = kinds::kind(kind);
        let road = self.world.along(at, REACH);
        let yaw0 = yaw.unwrap_or_else(|| road.map_or(else_yaw, |s| yaw_of(s.fwd)));
        let mut ids = Vec::new();
        match k.shape {
            Shape::Car if kind != "hotlap_start" => {
                let n = if kind == "freeroam_place" { 1 } else { self.opts.count.max(1) };
                let mut order = self.next_order(kind);
                for (p, y) in self.row(kind, at, yaw, yaw0, n) {
                    let mut o = kinds::make(kind, p, y);
                    if o.x.contains_key("order") {
                        o.set("order", order);
                        order += 1;
                    }
                    if kind == "parked_car" {
                        o.set("model", self.opts.model.clone());
                    }
                    if kind == "freeroam_place" {
                        let name = (1..).map(|i| format!("Place {i}")).find(|n| !self.s.objects.iter().any(|o| o.s("name") == n)).unwrap();
                        o.set("name", name);
                        // four cars side by side, as the game's own places have
                        let r = right_of(dir_of(y));
                        let spots: Vec<Value> = (0..4).map(|i| {
                            let q = self.world.drop(p + r * (i as f32 * 3.2));
                            json!([num(q.x), num(q.y), num(q.z), num(wrap_deg(y))])
                        }).collect();
                        o.set("spots", spots);
                    }
                    ids.push(self.s.add(o));
                }
            }
            Shape::Line => {
                let mut o = kinds::make(kind, at, yaw0);
                let (l, r) = self.line_at(at, yaw0);
                kinds::across(&mut o, l, r);
                if kind == "sector_line" {
                    o.set("order", self.next_order(kind).max(1));
                } else if kind == "start_line" || kind == "finish_line" {
                    // there is one of these
                    Arc::make_mut(&mut self.s.objects).retain(|x| x.kind != kind);
                }
                ids.push(self.s.add(o));
            }
            Shape::Camera => {
                // beside the road, not on it, at a man's height over the fence
                let mut p = at;
                if let Some(s) = road {
                    let side = (at - s.pos).dot(s.right);
                    let min = s.width * 0.5 + 6.0;
                    if side.abs() < min {
                        p = self.world.drop(at + s.right * (if side < 0.0 { -min - side } else { min - side }));
                    }
                }
                p.y += 3.5;
                let look = road.map_or(p + dir_of(yaw0), |s| s.pos);
                let o = kinds::make(kind, p, yaw.unwrap_or(yaw_of(look - p)));
                ids.push(self.s.add(o));
                self.share_cameras();
            }
            _ => {
                let mut o = kinds::make(kind, at, yaw0);
                match kind {
                    "prop" => {
                        o.set("asset", self.opts.asset.clone());
                        if let Some((_, a)) = self.lib.get(&self.opts.asset) {
                            o.set("solid", a.solid);
                            // what stands beside a road looks at it
                            if let (Some(s), None) = (road, yaw) {
                                let side = (at - s.pos).dot(s.right);
                                o.yaw = match a.group.as_str() {
                                    _ if a.wild => (self.s.objects.len() as f32 * 137.5).rem_euclid(360.0) - 180.0,
                                    // (a sign is read by who comes)
                                    "Signs" => wrap_deg(yaw_of(s.fwd) + 180.0),
                                    // (a chain looks along its +x)
                                    _ => wrap_deg(yaw_of(s.right * if side > 0.0 { -1.0 } else { 1.0 }) - if a.chain { 90.0 } else { 0.0 }),
                                };
                            }
                        }
                    }
                    "light" => o.pos.y += 5.0,
                    "sound" => {
                        let s = &super::sounds::SOUNDS[self.opts.sound];
                        o.set("event", json!(s.event));
                        o.set("radius", num(s.radius));
                        o.pos.y += 2.0;
                    }
                    "figure" => {
                        o.set("what", self.opts.animal.clone());
                        // (birds are in the air)
                        if matches!(self.opts.animal.as_str(), "bird" | "birds") {
                            o.pos.y += 6.0;
                        }
                    }
                    "person" => {
                        o.set("pose", self.opts.pose.clone());
                        if let (Some(s), None) = (road, yaw) {
                            o.yaw = yaw_of(s.pos - at);
                        }
                    }
                    _ => {}
                }
                ids.push(self.s.add(o));
            }
        }
        self.sel = ids.iter().cloned().map(Sel::Object).collect();
        self.commit(&if ids.len() > 1 { format!("Put down {} {}", ids.len(), k.many.to_lowercase()) } else { format!("Put down: {}", k.name.to_lowercase()) });
        ids
    }

    /// Where `n` places of a row go: a grid back from the first, two and two
    /// at an angle; the others on along the road.
    pub fn row(&self, kind: &str, at: Vec3, yaw: Option<f32>, yaw0: f32, n: u32) -> Vec<(Vec3, f32)> {
        let road = if yaw.is_none() { self.world.along(at, REACH) } else { None };
        let line = road.and_then(|s| self.world.curves.iter().chain(&self.world.guides)
            .find(|c| c.nearest(at).is_some_and(|(i, u, _)| c.lerp(i, u).pos.distance(s.pos) < 0.01)).map(|c| (c.clone(), s)));
        let grid = kind == "grid_spot";
        let every = self.opts.apart.max(1.0) * if grid { -1.0 } else { 1.0 };
        (0..n).map(|i| {
            let along = i as f32 * every;
            let (p, f, r) = match &line {
                Some((c, s)) => {
                    let side = (at - s.pos).dot(s.right);
                    let q = c.at(s.s + along).unwrap_or(*s);
                    // the second row's cars start on the other side
                    let side = if grid && i % 2 == 1 { if side.abs() < 1.0 { q.width * 0.25 } else { -side } } else if grid && n > 1 && side.abs() < 1.0 { -q.width * 0.25 } else { side };
                    (q.at(side, 0.0), q.fwd, q.right)
                }
                None => {
                    let f = dir_of(yaw0);
                    let r = right_of(f);
                    (at + f * along + r * if grid && i % 2 == 1 { 4.0 } else { 0.0 }, f, r)
                }
            };
            let _ = r;
            (self.world.probe(p.x, p.z, p.y + 3.0).map_or(p, |h| h.p), yaw_of(f))
        }).collect()
    }

    /// A line across the road at `at`: its left and right end.
    pub fn line_at(&self, at: Vec3, yaw: f32) -> (Vec3, Vec3) {
        let on = |c: &Curve| c.nearest(at).map(|(i, u, _)| c.lerp(i, u));
        // our own road: as wide as it is; the base track: as far as its asphalt goes
        let own = self.world.curves.iter().filter_map(|c| on(c)).min_by(|a, b| a.pos.distance(at).total_cmp(&b.pos.distance(at))).filter(|s| s.pos.distance(at) < s.width);
        if let Some(s) = own {
            let h = s.width * 0.5 + 0.5;
            return (s.at(-h, 0.0), s.at(h, 0.0));
        }
        let guide = self.world.along(at, REACH);
        let (p, f) = guide.map_or((at, dir_of(yaw)), |s| (self.world.drop(s.pos), s.fwd));
        let (l, r) = self.world.sides(p, f);
        let right = right_of(f);
        (self.world.drop(p - right * l), self.world.drop(p + right * r))
    }

    /// Finishes a thing made of points (an area, a row, a DRS zone).
    pub fn place_points(&mut self, kind: &str, pts: &[Vec3]) -> Option<String> {
        let k = kinds::kind(kind);
        let need = match k.shape { Shape::Area => 3, Shape::Path => 2, Shape::Lines3 => 3, _ => return None };
        if pts.len() < need {
            self.warn(format!("{}: {need} points at least", k.name));
            return None;
        }
        if matches!(kind, "water" | "stream") && self.s.terrain.is_none() {
            self.warn("Water needs ground that can be shaped: only new maps have it");
            return None;
        }
        if kind == "fence_crowd" {
            // behind the line: on the side away from the road
            let (a, b) = (pts[0], pts[1]);
            let r = right_of((b - a).normalize_or(Vec3::Z));
            let side = self.world.along((a + b) * 0.5, 120.0).map_or(1.0, |s| if (s.pos - (a + b) * 0.5).dot(r) > 0.0 { -1.0 } else { 1.0 });
            let area: Vec<Vec3> = super::figures::strip(pts, side, 0.5, 0.5 + self.opts.depth).into_iter().map(|p| self.world.drop(p + Vec3::Y)).collect();
            let steps = self.undo.steps();
            let id = self.place_points("crowd", &area)?;
            self.s.edit(&id, |o| o.set("per_100m2", num(80.0)));
            self.commit("People");
            self.undo.join(steps, "Put down: people at a fence");
            return Some(id);
        }
        let mid = pts.iter().copied().sum::<Vec3>() / pts.len() as f32;
        let mut o = kinds::make(kind, mid, 0.0);
        match k.shape {
            Shape::Lines3 => {
                for (name, p) in ["detect", "start", "end"].iter().zip(pts) {
                    let (l, r) = self.line_at(*p, 0.0);
                    o.set_list(name, &[l, r]);
                }
            }
            _ => o.set_list("points", pts),
        }
        match kind {
            // as high as its shore is at its lowest place, or a brook in its bed
            "water" => {
                let y = pts.iter().map(|p| p.y).fold(f32::INFINITY, f32::min) - 0.3;
                o.pos.y = y;
                o.set_list("course", &[Vec3::new(mid.x, y, mid.z)]);
            }
            "stream" => o.edit_points(|_, p| p.y -= 0.4),
            "line_of_props" => {
                let a = self.opts.row_asset.clone();
                let own = self.lib.get(&a).map_or((4.0, true), |(_, a)| (super::things::row_step(a, self.opts.row_every), a.solid));
                o.set("asset", a);
                o.set("spacing", num(own.0));
                o.set("solid", own.1);
                // its front, the left of the way it goes, to the road beside it
                let m = pts.len() / 2;
                let at = (pts[m - 1] + pts[m]) * 0.5;
                if let Some(s) = self.world.along(at, 40.0) {
                    if right_of(pts[m] - pts[m - 1]).dot(s.pos - at) > 0.0 {
                        o.set_list("points", &pts.iter().rev().copied().collect::<Vec<_>>());
                    }
                }
            }
            "scatter" => {
                o.set("assets", self.opts.scatter.clone());
                o.set("per_100m2", num(self.opts.per_100m2));
                o.set("seed", (self.s.objects.len() as i64 * 37 + 1) % 10_000);
            }
            "crowd" => {
                // (without a "look" each of them looks at the road nearest)
                o.set("pose", self.opts.pose.clone());
            }
            "herd" => {
                o.set("what", self.opts.herd.clone());
                o.set("seed", (self.s.objects.len() as i64 * 37 + 1) % 10_000);
            }
            "walkway" => o.set("seed", (self.s.objects.len() as i64 * 37 + 1) % 10_000),
            "pit_zone" => {
                // the lines a car drives in and out over: the area's ends
                // along the way it lies
                if let Some(((a0, a1), (b0, b1))) = pit_ends(pts, self.world.along(mid, 60.0)) {
                    o.set_list("entry", &[a0, a1]);
                    o.set_list("exit", &[b0, b1]);
                }
            }
            _ => {}
        }
        let id = self.s.add(o);
        self.sel = vec![Sel::Object(id.clone())];
        self.draft.clear();
        self.commit(&format!("Put down: {}", k.name.to_lowercase()));
        Some(id)
    }

    /// A row of things beside a road, all along it: `side` -1 left, 1 right.
    pub fn row_along(&mut self, road: &str, side: f32, out: f32) -> Option<String> {
        let i = self.s.roads.iter().position(|r| r.id == road)?;
        let c = self.world.curves[i].clone();
        let pts: Vec<Vec3> = beside(&c, side, out).into_iter().map(|p| self.world.drop(p)).collect();
        self.place_points("line_of_props", &pts)
    }

    /// Adds the camera's view to a flyover, as its next picture.
    pub fn flyover_key(&mut self, id: Option<&str>, eye: Vec3, look: Vec3, fov: f32) -> String {
        let id = match id.filter(|i| self.s.object(i).is_some_and(|o| o.kind == "flyover_camera")) {
            Some(i) => i.to_string(),
            None => {
                let mut o = kinds::make("flyover_camera", eye, yaw_of(look - eye));
                let n = self.s.objects.iter().filter(|o| o.kind == "flyover_camera").count() + 1;
                o.set("name", format!("Flyover {n}"));
                self.s.add(o)
            }
        };
        self.s.edit(&id, |o| {
            let mut k = o.x.get("keys").and_then(|k| k.as_array()).cloned().unwrap_or_default();
            // by default 15 m a second, 2 s at least
            let t = k.last().and_then(|l| Some((l.get("t")?.as_f64()? as f32, super::project::as_vec(l.get("pos")?)?)))
                .map_or(0.0, |(t, p)| t + (p.distance(eye) / 15.0).clamp(2.0, 12.0));
            if k.is_empty() {
                o.pos = eye;
            }
            k.push(json!({"pos": vec(eye), "look": vec(look), "fov": num(fov), "t": num(t)}));
            o.x.insert("keys".into(), Value::Array(k));
        });
        self.sel = vec![Sel::Object(id.clone())];
        self.commit("Add a view to the flyover");
        id
    }

    /// The road the lap goes round: the map's own choice, else a closed one,
    /// else the longest; else the base track's line.
    pub fn lap_line(&self) -> Option<(Option<String>, Arc<Curve>)> {
        let want = self.s.meta.get("layout").and_then(|l| l.get("racing_line")).and_then(|v| v.as_str()).unwrap_or("");
        let c = &self.world.curves;
        let i = self.s.roads.iter().position(|r| r.id == want).or_else(|| {
            (0..c.len().min(self.s.roads.len())).filter(|i| c[*i].len > 0.0)
                .max_by(|a, b| (c[*a].closed, c[*a].len).partial_cmp(&(c[*b].closed, c[*b].len)).unwrap())
        });
        match i {
            Some(i) if i < c.len() => Some((Some(self.s.roads[i].id.clone()), c[i].clone())),
            _ => self.world.guides.first().map(|g| (None, g.clone())),
        }
    }

    /// The lap shared out between the TV cameras: each films the stretch
    /// it is closest to. A camera whose stretch was set by hand keeps it.
    pub fn share_cameras(&mut self) {
        let Some((_, line)) = self.lap_line() else { return };
        let mut sets: std::collections::BTreeMap<i64, Vec<(f32, String)>> = Default::default();
        for o in self.s.objects.iter().filter(|o| o.kind == "tv_camera" && !o.b("fixed", false)) {
            if let Some((i, u, _)) = line.nearest(o.pos) {
                sets.entry(o.f("set", 1.0) as i64).or_default().push((line.lerp(i, u).s, o.id.clone()));
            }
        }
        for v in sets.values_mut() {
            v.sort_by(|a, b| a.0.total_cmp(&b.0));
            let n = v.len();
            for i in 0..n {
                let half = |a: f32, b: f32| if b >= a { (a + b) * 0.5 } else { (a + (b + line.len)) * 0.5 % line.len };
                let (from, to) = if line.closed && n > 1 {
                    (half(v[(i + n - 1) % n].0, v[i].0), half(v[i].0, v[(i + 1) % n].0))
                } else {
                    (if i == 0 { 0.0 } else { half(v[i - 1].0, v[i].0) }, if i + 1 == n { line.len } else { half(v[i].0, v[i + 1].0) })
                };
                self.s.edit(&v[i].1, |o| {
                    o.set("from", num(from.round()));
                    o.set("to", num(to.round()));
                });
            }
        }
    }

    // ------------------------------------------------------------ picked --

    /// The middle of what is picked.
    pub fn middle(&self) -> Option<Vec3> {
        let mut p = Vec::new();
        for s in &self.sel {
            match s {
                Sel::Object(i) => p.extend(self.s.object(i).map(|o| o.pos)),
                Sel::Road(i) => p.extend(self.s.road(i).into_iter().flat_map(|r| r.nodes.iter().map(|n| n.pos))),
                Sel::Node(i, n) => p.extend(self.s.road(i).and_then(|r| r.nodes.get(*n)).map(|n| n.pos)),
                Sel::Point(i, n) => p.extend(self.s.object(i).and_then(|o| o.points().get(*n).copied())),
            }
        }
        (!p.is_empty()).then(|| p.iter().copied().sum::<Vec3>() / p.len() as f32)
    }

    /// Everything picked moved by `d` from where `from` has it. With `stick`
    /// each keeps its height over the ground.
    pub fn shifted(&mut self, from: &State, d: Vec3, stick: bool) {
        self.s = from.clone();
        let sel = self.sel.clone();
        let w = &self.world;
        let ride = |p: Vec3| -> Vec3 {
            let q = p + d;
            if !stick {
                return q;
            }
            let under = |x: Vec3| w.probe(x.x, x.z, x.y + 2.0).filter(|h| !matches!(h.on, super::world::On::Nothing)).map(|h| h.p.y);
            match (under(p), under(Vec3::new(q.x, q.y + 30.0, q.z)).or_else(|| under(q))) {
                (Some(a), Some(b)) => Vec3::new(q.x, b + p.y - a + d.y, q.z),
                _ => q,
            }
        };
        let land = |p: Vec3| match &from.terrain {
            Some(t) => t.sample(p.x, p.z).map(|h| h.0),
            None => w.base.as_ref().and_then(|b| b.probe(p.x, p.z, p.y + 5.0)).map(|h| h.y),
        };
        let ride_node = |p: Vec3| -> Vec3 {
            let q = p + d;
            match (land(p), land(q)) {
                (Some(a), Some(b)) if stick => Vec3::new(q.x, q.y + b - a, q.z),
                _ => q,
            }
        };
        let whole: std::collections::HashSet<&str> = sel.iter().filter(|s| matches!(s, Sel::Object(_) | Sel::Road(_))).map(|s| s.id()).collect();
        for s in &sel {
            match s {
                // (water stays level)
                Sel::Object(i) if self.s.object(i).is_some_and(|o| o.kind == "water") => {
                    self.s.edit(i, |o| o.shift(d));
                }
                Sel::Object(i) => {
                    self.s.edit(i, |o| {
                        o.pos = ride(o.pos);
                        o.edit_points(|_, p| *p = ride(*p));
                    });
                }
                Sel::Point(i, n) if !whole.contains(i.as_str()) => {
                    self.s.edit(i, |o| {
                        o.edit_points(|k, p| if k == *n { *p = ride(*p) });
                        o.centre();
                    });
                }
                Sel::Road(i) => {
                    self.s.edit_road(i, |r| r.nodes.iter_mut().for_each(|n| n.pos = ride_node(n.pos)));
                }
                Sel::Node(i, n) if !whole.contains(i.as_str()) => {
                    self.s.edit_road(i, |r| if let Some(n) = r.nodes.get_mut(*n) { n.pos = ride_node(n.pos) });
                }
                _ => {}
            }
        }
    }

    /// Everything picked turned by `deg` about `c`, from where `from` has it.
    pub fn turned(&mut self, from: &State, c: Vec3, deg: f32) {
        self.s = from.clone();
        let turn = |p: Vec3| {
            let mut o = Object::new("", p, 0.0);
            o.turn(c, deg);
            o.pos
        };
        for s in self.sel.clone() {
            match &s {
                Sel::Object(i) => {
                    self.s.edit(i, |o| o.turn(c, deg));
                }
                Sel::Road(i) => {
                    self.s.edit_road(i, |r| r.nodes.iter_mut().for_each(|n| n.pos = turn(n.pos)));
                }
                Sel::Node(i, n) => {
                    self.s.edit_road(i, |r| if let Some(n) = r.nodes.get_mut(*n) { n.pos = turn(n.pos) });
                }
                Sel::Point(..) => {}
            }
        }
    }

    /// What is picked, seen in a mirror: `n` is the way left and right swap.
    pub fn mirror(&mut self, n: Vec3) -> bool {
        let Some(c) = self.middle() else { return false };
        // along the map's own directions
        let n = if n.x.abs() >= n.z.abs() { Vec3::X } else { Vec3::Z };
        for s in self.sel.clone() {
            match &s {
                Sel::Object(i) => { self.s.edit(i, |o| o.mirror(c, n)); }
                Sel::Road(i) => {
                    self.s.edit_road(i, |r| {
                        for q in &mut r.nodes {
                            q.pos -= n * (2.0 * (q.pos - c).dot(n));
                            q.bank = -q.bank;
                            std::mem::swap(&mut q.left, &mut q.right);
                        }
                        std::mem::swap(&mut r.edge_left, &mut r.edge_right);
                    });
                }
                Sel::Node(i, k) => { self.s.edit_road(i, |r| if let Some(q) = r.nodes.get_mut(*k) { q.pos -= n * (2.0 * (q.pos - c).dot(n)) }); }
                Sel::Point(..) => {}
            }
        }
        let name = self.count_name("Mirror");
        self.end_move(&name);
        true
    }

    /// The points of other roads that lie in the same crossing go to `y`.
    pub fn lift_joined(&mut self, road: &str, node: usize, y: f32) {
        let number = |s: &State, id: &str, e: &Value| -> Option<usize> {
            match e.as_str() { Some("start") => Some(0), Some("end") => Some(s.road(id)?.nodes.len() - 1), _ => node_no(e) }
        };
        for j in self.s.junctions.clone().iter() {
            if !j.ends.iter().any(|(id, e)| id == road && number(&self.s, id, e) == Some(node)) {
                continue;
            }
            for (id, e) in j.ends.iter().filter(|e| e.0 != road) {
                if let Some(k) = number(&self.s, id, e) {
                    self.s.edit_road(id, |r| if let Some(n) = r.nodes.get_mut(k) { n.pos.y = y });
                }
            }
        }
    }

    /// Two points beside the same road: what lies between them along it.
    pub fn along_edge(&self, a: Vec3, b: Vec3) -> Vec<Vec3> {
        let near = |c: &Curve, p: Vec3| -> Option<(f32, f32, f32)> {
            let (k, u, side) = c.nearest(p)?;
            let q = c.lerp(k, u);
            let out = side.abs() - q.width * 0.5;
            ((-0.5..6.0).contains(&out) && (flat(q.pos, p) - side.abs()).abs() < 1.0).then_some((q.s, side.signum(), out))
        };
        for c in &self.world.curves {
            let (Some(p), Some(q)) = (near(c, a), near(c, b)) else { continue };
            if p.1 != q.1 {
                continue;
            }
            // the shorter way round a loop
            let mut d = q.0 - p.0;
            if c.closed {
                d = (d + c.len * 0.5).rem_euclid(c.len) - c.len * 0.5;
            }
            if d.abs() < 14.0 || d.abs() > 1500.0 {
                return Vec::new();
            }
            let n = (d.abs() / 9.0).round().max(1.0) as usize;
            return (1..n).filter_map(|i| {
                let t = i as f32 / n as f32;
                let s = c.at(p.0 + d * t)?;
                Some(self.world.drop(s.at(p.1 * (s.width * 0.5 + p.2 + (q.2 - p.2) * t), 0.0) + Vec3::Y))
            }).collect();
        }
        Vec::new()
    }

    /// What was moved is one step; roads brought to others are joined.
    pub fn end_move(&mut self, name: &str) {
        for s in self.sel.clone() {
            if let Sel::Node(r, n) = &s {
                self.snap_node(r, *n);
            }
        }
        self.tidy_junctions();
        // a thing held up in the air says so: the builder sets others down
        for s in self.sel.clone() {
            let Some(o) = self.s.object(s.id()).filter(|o| o.kind == "prop") else { continue };
            let up = self.world.probe(o.pos.x, o.pos.z, o.pos.y + 1.5).map_or(true, |h| (h.p.y - o.pos.y).abs() > 0.05);
            if up != o.b("float", false) {
                self.s.edit(s.id(), |o| if up { o.set("float", true) } else { o.x.remove("float"); });
            }
        }
        if self.sel.iter().any(|s| self.s.object(s.id()).is_some_and(|o| o.kind == "tv_camera")) {
            self.share_cameras();
        }
        self.commit(name);
    }

    fn count_name(&self, what: &str) -> String {
        match self.sel.len() {
            1 => match &self.sel[0] {
                Sel::Object(i) => format!("{what}: {}", self.s.object(i).map_or("thing".into(), |o| kinds::label(o, &self.lib))),
                Sel::Road(_) => format!("{what}: road"),
                Sel::Node(..) => format!("{what}: road point"),
                Sel::Point(..) => format!("{what}: point"),
            },
            n => format!("{what}: {n} things"),
        }
    }

    pub fn move_by(&mut self, d: Vec3, stick: bool) {
        let from = self.s.clone();
        self.shifted(&from, d, stick);
        let n = self.count_name("Move");
        self.end_move(&n);
    }

    pub fn turn_by(&mut self, deg: f32) {
        if let Some(c) = self.middle() {
            let from = self.s.clone();
            self.turned(&from, c, deg);
            let n = self.count_name("Turn");
            self.end_move(&n);
        }
    }

    /// Everything picked set on the ground under it.
    pub fn to_ground(&mut self) {
        for s in self.sel.clone() {
            match &s {
                Sel::Object(i) | Sel::Point(i, _) if self.s.object(i).is_some_and(|o| super::waters::is_water(o)) => {}
                Sel::Object(i) => {
                    let w = &self.world;
                    self.s.edit(i, |o| {
                        o.pos = w.drop(o.pos);
                        o.edit_points(|_, p| *p = w.drop(*p));
                    });
                }
                Sel::Road(i) => {
                    let n = self.s.road(i).map_or(0, |r| r.nodes.len());
                    (0..n).for_each(|k| self.node_to_land(i, k));
                }
                Sel::Node(i, n) => self.node_to_land(i, *n),
                Sel::Point(i, n) => {
                    let w = &self.world;
                    self.s.edit(i, |o| o.edit_points(|k, p| if k == *n { *p = w.drop(*p) }));
                }
            }
        }
        let n = self.count_name("Set on the ground");
        self.commit(&n);
    }

    fn node_to_land(&mut self, road: &str, n: usize) {
        let Some(p) = self.s.road(road).and_then(|r| r.nodes.get(n)).map(|n| n.pos) else { return };
        if let Some(y) = self.land(p + Vec3::Y * 200.0) {
            self.s.edit_road(road, |r| r.nodes[n].pos.y = y);
        }
    }

    pub fn delete(&mut self) -> usize {
        if self.sel.is_empty() {
            return 0;
        }
        let name = self.count_name("Delete");
        let mut nodes: std::collections::HashMap<String, Vec<usize>> = Default::default();
        let mut points: std::collections::HashMap<String, Vec<usize>> = Default::default();
        let mut gone: std::collections::HashSet<String> = Default::default();
        for s in &self.sel {
            match s {
                Sel::Object(i) | Sel::Road(i) => {
                    gone.insert(i.clone());
                }
                Sel::Node(i, n) => nodes.entry(i.clone()).or_default().push(*n),
                Sel::Point(i, n) => points.entry(i.clone()).or_default().push(*n),
            }
        }
        for (r, n) in nodes {
            if self.s.road(&r).map_or(true, |x| x.nodes.len() < n.len() + 2) {
                gone.insert(r);
            } else {
                self.remove_nodes(&r, &n);
            }
        }
        for (id, n) in points {
            // only a point of an outline or a row can go; the ends of a line stay
            let Some(o) = self.s.object(&id).cloned() else { continue };
            let (list, min) = (o.list("points"), if kinds::kind(&o.kind).shape == Shape::Area { 3 } else { 2 });
            if list.len() >= n.len() + min {
                let keep: Vec<Vec3> = list.iter().enumerate().filter(|(i, _)| !n.contains(i)).map(|x| *x.1).collect();
                self.s.edit(&id, |o| {
                    o.set_list("points", &keep);
                    o.centre();
                });
            } else if o.x.contains_key("points") {
                gone.insert(id);
            }
        }
        let count = self.sel.len();
        if !gone.is_empty() {
            Arc::make_mut(&mut self.s.objects).retain(|o| !gone.contains(&o.id));
            if self.s.roads.iter().any(|r| gone.contains(&r.id)) {
                Arc::make_mut(&mut self.s.roads).retain(|r| !gone.contains(&r.id));
            }
        }
        self.sel.clear();
        for k in ["pit_spot", "grid_spot"] {
            self.renumber(k);
        }
        self.world.sync(&self.s);
        self.tidy_junctions();
        self.share_cameras();
        self.commit(&name);
        self.say(format!("{name} (Ctrl+Z brings it back)"));
        count
    }

    fn picked_objects(&self) -> Vec<Object> {
        let ids: std::collections::HashSet<&str> = self.sel.iter().map(|s| s.id()).collect();
        self.s.objects.iter().filter(|o| ids.contains(o.id.as_str())).map(|o| (**o).clone()).collect()
    }

    pub fn copy(&mut self) -> usize {
        if self.no_copies() {
            return 0;
        }
        let set = self.take_set("Copied");
        let n = set.objects.len() + set.roads.len();
        if n == 0 {
            self.warn("Nothing picked that can be copied");
            return 0;
        }
        if let Some(f) = &self.clip_file {
            // (for the editor of another map)
            let part = f.with_extension("part");
            let _ = f.parent().map(std::fs::create_dir_all);
            if std::fs::write(&part, serde_json::to_vec(&set.to_json()).unwrap()).is_ok() {
                let _ = std::fs::rename(&part, f);
            }
        }
        self.clip = set;
        self.say(format!("Copied {n} (Ctrl+V puts them where the mouse is, in this map or another)"));
        n
    }

    /// The copied things again, their middle at `at`.
    pub fn paste(&mut self, at: Vec3) -> Vec<String> {
        // what was copied last, wherever that was
        let set = self.clip_file.as_ref().and_then(|f| super::sets::Set::read(f)).unwrap_or_else(|| self.clip.clone());
        if set.is_empty() {
            self.warn("Nothing copied yet");
            return Vec::new();
        }
        let n = set.objects.len() + set.roads.len();
        self.put_set(&set, at, 0.0, &format!("Paste {n}"))
    }

    fn put_copies(&mut self, list: Vec<Object>, d: Vec3, name: &str) -> Vec<String> {
        let mut ids = Vec::new();
        for mut o in list {
            o.id = String::new();
            if matches!(o.kind.as_str(), "pit_spot" | "grid_spot") {
                o.set("order", self.next_order(&o.kind));
            }
            ids.push(self.s.add(o));
        }
        self.sel = ids.iter().cloned().map(Sel::Object).collect();
        self.world.sync(&self.s);
        let from = self.s.clone();
        self.shifted(&from, d, true);
        self.share_cameras();
        self.commit(&format!("{name} {}", ids.len()));
        ids
    }

    /// The picked things once more beside themselves; a picked road as well.
    pub fn duplicate(&mut self) -> Vec<String> {
        if self.no_copies() {
            return Vec::new();
        }
        let list = self.picked_objects();
        if let ([Sel::Road(i)], true) = (self.sel.as_slice(), list.is_empty()) {
            let Some(mut r) = self.s.road(i).map(|r| (**r).clone()) else { return Vec::new() };
            r.id = self.s.free_id("r");
            r.name = format!("{} 2", r.name);
            let id = r.id.clone();
            Arc::make_mut(&mut self.s.roads).push(Arc::new(r));
            self.sel = vec![Sel::Road(id.clone())];
            let from = self.s.clone();
            self.shifted(&from, Vec3::new(20.0, 0.0, 20.0), true);
            self.commit("Copy the road");
            return vec![id];
        }
        if list.is_empty() {
            self.warn("Pick something first");
            return Vec::new();
        }
        // a place goes on one behind the other, a thing beside itself
        let (o, n) = (&list[0], list.len());
        let car = kinds::kind(&o.kind).shape == Shape::Car;
        let d = if car { dir_of(o.yaw) * self.opts.apart * if o.kind == "grid_spot" { -(n as f32) } else { n as f32 } } else { right_of(dir_of(o.yaw)) * 4.0 };
        self.put_copies(list, d, "Copy")
    }

    /// Sets a field of everything picked that has it.
    pub fn set_field(&mut self, key: &str, v: Value) -> usize {
        let mut n = 0;
        for s in self.sel.clone() {
            match &s {
                Sel::Object(i) => {
                    let ok = self.s.object(i).is_some_and(|o| key == "yaw" || o.x.contains_key(key) || kinds::kind(&o.kind).fields.iter().any(|f| f.key == key));
                    if ok {
                        n += 1;
                        let v = v.clone();
                        self.s.edit(i, |o| match (key, v.as_f64()) {
                            ("yaw", Some(y)) => {
                                let d = y as f32 - o.yaw;
                                let c = o.pos;
                                o.turn(c, d);
                            }
                            _ => {
                                // (another sound reaches as far as that one does)
                                if let ("event", Some(s)) = (key, v.as_str().and_then(super::sounds::sound)) {
                                    o.set("radius", num(s.radius));
                                }
                                if key == "from" || key == "to" {
                                    o.set("fixed", true);
                                }
                                o.set(key, v);
                            }
                        });
                    }
                }
                Sel::Road(i) => n += self.set_road(i, None, key, &v) as usize,
                Sel::Node(i, k) => n += self.set_road(i, Some(*k), key, &v) as usize,
                Sel::Point(..) => {}
            }
        }
        n
    }

    fn set_road(&mut self, id: &str, node: Option<usize>, key: &str, v: &Value) -> bool {
        let (f, t) = (v.as_f64().map(|v| v as f32), v.as_str().map(str::to_string));
        let mut ok = true;
        self.s.edit_road(id, |r| {
            if let Some(n) = node.and_then(|n| r.nodes.get_mut(n)) {
                match (key, f, v.as_bool()) {
                    ("width", Some(w), _) => n.width = w.clamp(1.0, 100.0),
                    ("bank", Some(b), _) => n.bank = b.clamp(-35.0, 35.0),
                    ("height", Some(y), _) => n.pos.y = y,
                    ("tight", _, Some(b)) => n.tight = b,
                    ("left", ..) => n.left = t.filter(|t| !t.is_empty()),
                    ("right", ..) => n.right = t.filter(|t| !t.is_empty()),
                    _ => ok = false,
                }
                return;
            }
            match (key, f, t, v.as_bool()) {
                ("name", _, Some(t), _) => r.name = t,
                ("surface", _, Some(t), _) => r.surface = t,
                ("markings", _, Some(t), _) => r.markings = t,
                ("edge_left", _, Some(t), _) => r.edge_left = t,
                ("edge_right", _, Some(t), _) => r.edge_right = t,
                ("closed", _, _, Some(b)) => r.closed = b,
                ("traffic", _, _, Some(b)) => r.traffic = b,
                ("speed_kmh", Some(f), ..) => r.speed_kmh = f,
                ("shape_terrain", Some(f), ..) => r.shape_terrain = f.clamp(0.0, 200.0),
                ("forward", Some(f), ..) => r.lanes.0 = f as u32,
                ("back", Some(f), ..) => r.lanes.1 = f as u32,
                // the whole road's width
                ("width", Some(w), ..) => r.nodes.iter_mut().for_each(|n| n.width = w.clamp(1.0, 100.0)),
                ("preset", _, Some(t), _) => {
                    let p = roads::preset(&t);
                    let was = r.clone();
                    let mut q = p.road(&was.name);
                    (q.id, q.closed, q.nodes, q.x) = (was.id, was.closed, was.nodes, was.x);
                    q.nodes.iter_mut().for_each(|n| n.width = p.width);
                    *r = q;
                }
                _ => ok = false,
            }
        });
        ok
    }

    // ------------------------------------------------------------- roads --

    /// The next point of the road being drawn; the first click starts one
    /// (or goes on from the end of a road clicked). True: the road is done.
    pub fn road_click(&mut self, at: Vec3) -> bool {
        let width = roads::PRESETS[self.opts.preset].width;
        // the road under the click, other than the one being drawn
        let me = self.drawing.as_ref().map(|d| d.0.clone());
        if let Some((id, at_start)) = self.drawing.clone() {
            let Some(r) = self.s.road(&id).cloned() else {
                self.stop_drawing();
                return self.road_click(at);
            };
            // back on its own first point: closed
            let first = if at_start { r.nodes[r.nodes.len() - 1].pos } else { r.nodes[0].pos };
            if r.nodes.len() >= 3 && flat(first, at) < SNAP.max(width * 0.6) {
                self.close_road(&id);
                return true;
            }
            let meet = self.road_near(at, me.as_deref());
            let p = meet.as_ref().map_or(at, |m| m.1);
            self.s.edit_road(&id, |r| {
                let w = r.nodes.last().map_or(width, |n| n.width);
                if at_start { r.nodes.insert(0, Node::at(p, w)) } else { r.nodes.push(Node::at(p, w)) }
            });
            let end = if at_start { 0 } else { self.s.road(&id).unwrap().nodes.len() - 1 };
            self.shift_junction_nodes(&id, if at_start { Some((0, 1)) } else { None });
            self.world.sync(&self.s);
            if meet.is_some() {
                self.snap_node(&id, end);
                self.stop_drawing();
            }
            self.sel = vec![Sel::Road(id)];
            self.commit("Draw the road on");
            return meet.is_some();
        }
        if self.draft.is_empty() {
            // on the end of a road: go on with that one
            if let Some((id, p, s)) = self.road_near(at, None) {
                let r = self.s.road(&id).unwrap().clone();
                let (a, b) = (r.nodes[0].pos, r.nodes[r.nodes.len() - 1].pos);
                if !r.closed && (flat(a, at) < SNAP || flat(b, at) < SNAP) && !self.s.junctions.iter().any(|j| flat(j.pos, p) < 3.0) {
                    let start = flat(a, at) < flat(b, at);
                    self.drawing = Some((id.clone(), start));
                    self.sel = vec![Sel::Road(id)];
                    self.say("Going on with this road");
                    return false;
                }
                let _ = s;
                self.draft.push(p);
            } else {
                self.draft.push(at);
            }
            return false;
        }
        // the second point makes the road
        let from = self.draft[0];
        if flat(from, at) < 2.0 {
            return false;
        }
        let meet = self.road_near(at, None);
        let mut r = roads::PRESETS[self.opts.preset].road("");
        r.id = self.s.free_id("r");
        r.name = format!("Road {}", self.s.roads.len() + 1);
        r.nodes = vec![Node::at(from, width), Node::at(meet.as_ref().map_or(at, |m| m.1), width)];
        let id = r.id.clone();
        Arc::make_mut(&mut self.s.roads).push(Arc::new(r));
        if self.s.roads.len() == 1 {
            self.set_lap_road(&id);
        }
        self.draft.clear();
        self.sel = vec![Sel::Road(id.clone())];
        self.world.sync(&self.s);
        self.snap_node(&id, 0);
        self.snap_node(&id, 1);
        self.drawing = meet.is_none().then(|| (id, false));
        self.commit("Draw a road");
        meet.is_some()
    }

    fn set_lap_road(&mut self, id: &str) {
        let mut l = self.s.meta.get("layout").and_then(|l| l.as_object()).cloned().unwrap_or_default();
        l.insert("racing_line".into(), json!(id));
        self.s.set_meta("layout", Value::Object(l));
    }

    pub fn close_road(&mut self, id: &str) {
        let Some(r) = self.s.road(id).cloned() else { return };
        if r.nodes.len() < 3 {
            self.warn("Three points at least for a round road");
            return;
        }
        self.s.edit_road(id, |r| {
            // (a last point on the first one is that one)
            while r.nodes.len() > 3 && flat(r.nodes[0].pos, r.nodes[r.nodes.len() - 1].pos) < r.nodes[0].width {
                r.nodes.pop();
            }
            r.closed = true;
        });
        let mut l = self.s.meta.get("layout").and_then(|l| l.as_object()).cloned().unwrap_or_default();
        if l.get("racing_line").and_then(|v| v.as_str()).map_or(true, |v| v.is_empty() || v == id) {
            l.insert("racing_line".into(), json!(id));
            l.insert("closed".into(), json!(true));
            self.s.set_meta("layout", Value::Object(l));
        }
        self.stop_drawing();
        self.sel = vec![Sel::Road(id.into())];
        self.tidy_junctions();
        self.commit("Close the loop");
        self.say("The road is a loop now");
    }

    /// The closest road within reach of `p` that is not `but`: its id, the
    /// spot on it (a road's end when that is near), metres along.
    pub fn road_near(&self, p: Vec3, but: Option<&str>) -> Option<(String, Vec3, f32)> {
        let mut best: Option<(f32, String, Vec3, f32)> = None;
        for (r, c) in self.s.roads.iter().zip(&self.world.curves) {
            if but == Some(r.id.as_str()) {
                continue;
            }
            let Some((i, u, side)) = c.nearest(p) else { continue };
            let s = c.lerp(i, u);
            let d = flat(s.pos, p).max(side.abs());
            if d > (s.width * 0.5).max(SNAP) || (s.pos.y - p.y).abs() > 6.0 || best.as_ref().is_some_and(|b| b.0 <= d) {
                continue;
            }
            let mut q = (s.pos, s.s);
            if !c.closed {
                if s.s < SNAP * 1.5 {
                    q = (c.s[0].pos, 0.0);
                } else if c.len - s.s < SNAP * 1.5 {
                    q = (c.s[c.s.len() - 1].pos, c.len);
                }
            }
            best = Some((d, r.id.clone(), q.0, q.1));
        }
        best.map(|b| (b.1, b.2, b.3))
    }

    /// A point into a road between two of its points, on the road as it is.
    pub fn insert_node(&mut self, id: &str, at: Vec3) -> Option<usize> {
        let i = self.s.roads.iter().position(|r| r.id == id)?;
        let c = self.world.curves.get(i)?.clone();
        let (k, u, _) = c.nearest(at)?;
        let s = c.lerp(k, u);
        let r = self.s.roads[i].clone();
        // on a point that is there: that one
        if let Some(n) = r.nodes.iter().position(|n| flat(n.pos, s.pos) < 1.5) {
            return Some(n);
        }
        let n = s.node + 1;
        self.s.edit_road(id, |r| {
            let mut x = Node::at(s.pos, (s.width * 10.0).round() / 10.0);
            x.bank = (s.bank * 10.0).round() / 10.0;
            let w = &r.nodes[s.node];
            (x.left, x.right) = (w.left.clone(), w.right.clone());
            r.nodes.insert(n, x);
        });
        self.shift_junction_nodes(id, Some((n, 1)));
        self.world.sync(&self.s);
        Some(n)
    }

    fn remove_nodes(&mut self, id: &str, gone: &[usize]) {
        let mut g = gone.to_vec();
        g.sort_unstable_by(|a, b| b.cmp(a));
        g.dedup();
        for n in g {
            self.s.edit_road(id, |r| {
                r.nodes.remove(n);
            });
            // (a crossing on the point itself is no more)
            let end = json!(n.to_string());
            if self.s.junctions.iter().any(|j| j.ends.iter().any(|e| e.0 == id && e.1 == end)) {
                let js: Vec<Arc<Junction>> = self.s.junctions.iter().map(|j| {
                    let mut j = (**j).clone();
                    j.ends.retain(|e| !(e.0 == id && e.1 == end));
                    Arc::new(j)
                }).collect();
                self.s.junctions = Arc::new(js);
            }
            self.shift_junction_nodes(id, Some((n + 1, -1)));
        }
    }

    /// Crossings name a point on the way by its number: from `at.0` on they
    /// go up or down by `at.1`.
    fn shift_junction_nodes(&mut self, id: &str, at: Option<(usize, i64)>) {
        let Some((from, by)) = at else { return };
        if !self.s.junctions.iter().any(|j| j.ends.iter().any(|e| e.0 == id && node_no(&e.1).is_some_and(|n| n >= from))) {
            return;
        }
        let js: Vec<Arc<Junction>> = self.s.junctions.iter().map(|j| {
            let mut j = (**j).clone();
            for e in j.ends.iter_mut().filter(|e| e.0 == id) {
                if let Some(n) = node_no(&e.1).filter(|n| *n >= from) {
                    e.1 = json!((n as i64 + by).max(0).to_string());
                }
            }
            Arc::new(j)
        }).collect();
        self.s.junctions = Arc::new(js);
    }

    /// A road's end on another road: brought right onto it and joined there.
    pub fn snap_node(&mut self, id: &str, n: usize) {
        let Some(r) = self.s.road(id).cloned() else { return };
        if r.closed || (n != 0 && n + 1 != r.nodes.len()) {
            return;
        }
        self.fresh();
        let Some((other, p, along)) = self.road_near(r.nodes[n].pos, Some(id)) else { return };
        let oi = self.s.roads.iter().position(|r| r.id == other).unwrap();
        let c = self.world.curves[oi].clone();
        let end = if c.closed || (along > 0.01 && along < c.len - 0.01) {
            let Some(k) = self.insert_node(&other, p) else { return };
            json!(k.to_string())
        } else {
            json!(if along <= 0.01 { "start" } else { "end" })
        };
        let p = match node_no(&end) {
            Some(k) => self.s.road(&other).unwrap().nodes[k].pos,
            None => p,
        };
        self.s.edit_road(id, |r| r.nodes[n].pos = p);
        let mine = (id.to_string(), json!(if n == 0 { "start" } else { "end" }));
        let theirs = (other, end);
        // into the crossing that is there, or a new one
        let mut js = self.s.junctions.to_vec();
        match js.iter().position(|j| flat(j.pos, p) < 4.0) {
            Some(i) => {
                let j = Arc::make_mut(&mut js[i]);
                for e in [mine, theirs] {
                    if !j.ends.contains(&e) {
                        j.ends.push(e);
                    }
                }
            }
            None => js.push(Arc::new(Junction { id: self.s.free_id("j"), pos: p, ends: vec![theirs, mine], kind: "give_way".into(), x: Default::default() })),
        }
        self.s.junctions = Arc::new(js);
        self.fresh();
        self.say("The roads are joined");
    }

    /// Crossings where their roads still meet: moved with them, or gone.
    pub fn tidy_junctions(&mut self) {
        if self.s.junctions.is_empty() {
            return;
        }
        let mut out: Vec<Arc<Junction>> = Vec::new();
        for j in self.s.junctions.iter() {
            let at = |e: &(String, Value)| -> Option<Vec3> {
                let r = self.s.road(&e.0)?;
                match (e.1.as_str(), node_no(&e.1)) {
                    (Some("start"), _) => (!r.closed).then(|| r.nodes[0].pos),
                    (Some("end"), _) => (!r.closed).then(|| r.nodes[r.nodes.len() - 1].pos),
                    (_, Some(n)) => r.nodes.get(n).map(|n| n.pos),
                    _ => None,
                }
            };
            let pos: Vec<Option<Vec3>> = j.ends.iter().map(at).collect();
            // where most of them are
            let Some(p) = pos.iter().flatten().max_by_key(|p| pos.iter().flatten().filter(|q| flat(**p, **q) < 1.0).count()).copied() else { continue };
            let ends: Vec<_> = j.ends.iter().zip(&pos).filter(|(_, q)| q.is_some_and(|q| flat(q, p) < 1.0)).map(|x| x.0.clone()).collect();
            let roads: usize = ends.iter().map(|e| if node_no(&e.1).is_some() { 2 } else { 1 }).sum();
            if roads < 2 || ends.len() < 2 {
                continue;
            }
            if ends == j.ends && p == j.pos {
                out.push(j.clone());
            } else {
                out.push(Arc::new(Junction { pos: p, ends, ..(**j).clone() }));
            }
        }
        if out.len() != self.s.junctions.len() || out.iter().zip(self.s.junctions.iter()).any(|(a, b)| !Arc::ptr_eq(a, b)) {
            self.s.junctions = Arc::new(out);
        }
        self.fresh();
    }

    /// Joins `id` with every road it runs across on the same level.
    pub fn join_crossings(&mut self, id: &str) -> usize {
        let mut made = 0;
        let others: Vec<String> = self.s.roads.iter().filter(|r| r.id != id).map(|r| r.id.clone()).collect();
        for o in others {
            // (the curves change with every point put in: look again)
            for _ in 0..16 {
                let ix = |id: &str| self.s.roads.iter().position(|r| r.id == id).unwrap();
                let (a, b) = (self.world.curves[ix(id)].clone(), self.world.curves[ix(&o)].clone());
                let there = |p: Vec3| self.s.junctions.iter().any(|j| flat(j.pos, p) < 8.0);
                let Some(p) = crossings(&a, &b).into_iter().find(|p| !there(*p)) else { break };
                let (Some(n), Some(m)) = (self.insert_node(id, p), self.insert_node(&o, p)) else { break };
                self.s.edit_road(&o, |r| r.nodes[m].pos = p);
                self.s.edit_road(id, |r| r.nodes[n].pos = p);
                let end = |s: &State, id: &str, n: usize| {
                    let r = s.road(id).unwrap();
                    json!(if r.closed { n.to_string() } else if n == 0 { "start".into() } else if n + 1 == r.nodes.len() { "end".into() } else { n.to_string() })
                };
                let j = Junction { id: self.s.free_id("j"), pos: p, ends: vec![(id.into(), end(&self.s, id, n)), (o.clone(), end(&self.s, &o, m))], kind: "give_way".into(), x: Default::default() };
                Arc::make_mut(&mut self.s.junctions).push(Arc::new(j));
                self.world.sync(&self.s);
                made += 1;
            }
        }
        if made > 0 {
            self.commit(&format!("Join {made} crossing{}", if made > 1 { "s" } else { "" }));
            self.say(format!("{made} crossing{} joined", if made > 1 { "s" } else { "" }));
        } else {
            self.warn("This road crosses no other on the same level");
        }
        made
    }

    /// Takes the bumps out of a road's heights.
    pub fn smooth_road(&mut self, id: &str) {
        self.s.edit_road(id, |r| {
            let n = r.nodes.len();
            let y: Vec<f32> = r.nodes.iter().map(|n| n.pos.y).collect();
            for i in 0..n {
                if !r.closed && (i == 0 || i + 1 == n) {
                    continue;
                }
                let (a, b) = ((i + n - 1) % n, (i + 1) % n);
                let (da, db) = (flat(r.nodes[a].pos, r.nodes[i].pos), flat(r.nodes[b].pos, r.nodes[i].pos));
                let line = (y[a] * db + y[b] * da) / (da + db).max(0.1);
                r.nodes[i].pos.y = y[i] + (line - y[i]) * 0.6;
            }
        });
        self.tidy_junctions();
        self.commit("Smooth the road's heights");
    }

    /// Banks every bend of a road for the speed it is driven at.
    pub fn bank_road(&mut self, id: &str, most: f32) {
        let Some(i) = self.s.roads.iter().position(|r| r.id == id) else { return };
        let c = self.world.curves[i].clone();
        let v = self.s.roads[i].speed_kmh.min(160.0) / 3.6;
        self.s.edit_road(id, |r| {
            for n in r.nodes.iter_mut() {
                if let Some((k, _, _)) = c.nearest(n.pos) {
                    let (a, b) = (c.s[k.saturating_sub(3)], c.s[(k + 3).min(c.s.len() - 1)]);
                    let right = a.fwd.cross(b.fwd).y < 0.0;
                    let want = (v * v / (9.81 * c.radius(k).max(5.0)) * 0.25).atan().to_degrees().min(most);
                    n.bank = ((if right { want } else { -want }) * 2.0).round() / 2.0;
                }
            }
        });
        self.commit("Bank the bends");
    }

    /// The road split in two at a point.
    pub fn split_road(&mut self, id: &str, n: usize) -> Option<String> {
        let r = self.s.road(id)?.clone();
        if r.closed || n == 0 || n + 1 >= r.nodes.len() {
            self.warn("A road can be cut at a point on its way, not at its ends");
            return None;
        }
        let mut b = (*r).clone();
        b.id = self.s.free_id("r");
        b.name = format!("{} b", r.name);
        b.nodes = r.nodes[n..].to_vec();
        let new = b.id.clone();
        self.s.edit_road(id, |r| r.nodes.truncate(n + 1));
        Arc::make_mut(&mut self.s.roads).push(Arc::new(b));
        self.world.sync(&self.s);
        self.tidy_junctions();
        self.sel = vec![Sel::Road(new.clone())];
        self.commit("Cut the road");
        Some(new)
    }

    pub fn reverse_road(&mut self, id: &str) {
        let n = self.s.road(id).map_or(0, |r| r.nodes.len());
        self.s.edit_road(id, |r| {
            r.nodes.reverse();
            for n in r.nodes.iter_mut() {
                n.bank = -n.bank;
                std::mem::swap(&mut n.left, &mut n.right);
            }
            std::mem::swap(&mut r.edge_left, &mut r.edge_right);
        });
        let js: Vec<Arc<Junction>> = self.s.junctions.iter().map(|j| {
            let mut j = (**j).clone();
            for e in j.ends.iter_mut().filter(|e| e.0 == id) {
                e.1 = match (e.1.as_str(), node_no(&e.1)) {
                    (Some("start"), _) => json!("end"),
                    (Some("end"), _) => json!("start"),
                    (_, Some(k)) => json!((n - 1 - k.min(n - 1)).to_string()),
                    _ => e.1.clone(),
                };
            }
            Arc::new(j)
        }).collect();
        self.s.junctions = Arc::new(js);
        self.commit("Turn the road round");
    }

    // -------------------------------------------------- the track's own --

    /// Is the track's `i`-th own thing still the track's?
    pub fn own_left(&self, i: usize) -> bool {
        self.own.get(i).is_some_and(|o| !o.names.iter().all(|n| self.s.removed.contains(n)))
    }

    fn take_own(&mut self, i: usize) -> Vec<String> {
        if !self.own_left(i) {
            return Vec::new();
        }
        let own = self.own.clone();
        let o = &own[i];
        let ids = o.objects.iter().map(|x| {
            let mut n = x.clone();
            n.set("from_track", o.names[0].clone());
            self.s.add(n)
        }).collect();
        let gone = Arc::make_mut(&mut self.s.removed);
        for n in &o.names {
            if !gone.contains(n) {
                gone.push(n.clone());
            }
        }
        ids
    }

    /// One of the track's own things made a thing of the map, and picked.
    pub fn bring_one(&mut self, i: usize) {
        let ids = self.take_own(i);
        if !ids.is_empty() {
            self.sel = ids.into_iter().map(Sel::Object).collect();
            self.commit("Bring in one of the track's own");
        }
    }

    /// A thing of the track's scenery made a thing of the map, and picked.
    pub fn take_scenery(&mut self, mut o: Object, key: String) {
        o.id = String::new();
        let id = self.s.add(o);
        let gone = Arc::make_mut(&mut self.s.removed);
        if !gone.contains(&key) {
            gone.push(key);
        }
        self.sel = vec![Sel::Object(id)];
        self.commit("Take one of the track's things");
    }

    /// The picked things of the track stand where the track has them again.
    pub fn scenery_back(&mut self) {
        let l: Vec<Object> = self.picked_objects().into_iter().filter(|o| o.kind == "scenery").collect();
        let mut n = 0;
        for o in &l {
            let Some(was) = o.v("was") else { continue };
            let key = super::scenery::key(o.s("mesh"), was);
            // (copies of it go on; the first of them is the thing itself no more)
            Arc::make_mut(&mut self.s.removed).retain(|r| *r != key);
            Arc::make_mut(&mut self.s.objects).retain(|q| q.id != o.id);
            n += 1;
        }
        if n > 0 {
            self.sel.clear();
            self.commit("Back where the track has it");
        }
    }

    /// Meshes made where they stand are moved, not copied.
    fn no_copies(&mut self) -> bool {
        let bad = self.picked_objects().iter().any(|o| o.kind == "scenery" && !o.b("many", false));
        if bad {
            self.warn("The track has only one of this, as a part of its own: it can be moved or deleted, not copied");
        }
        bad
    }

    /// Makes the base track's own places, lines, cameras (of `kinds`, all
    /// when empty) things of this map, to be moved or deleted: the track's
    /// are left out of what is built.
    pub fn bring_in(&mut self, only: &[&str]) -> usize {
        let own = self.own.clone();
        let ids: Vec<String> = (0..own.len()).filter(|i| only.is_empty() || own[*i].objects.iter().any(|x| only.contains(&x.kind.as_str())))
            .flat_map(|i| self.take_own(i)).collect();
        if ids.is_empty() {
            self.say("Nothing more of the track's own to bring in");
            return 0;
        }
        self.sel.clear();
        let n = ids.len();
        self.commit(&format!("Bring in {n} of the track's own"));
        self.say(format!("{n} of the track's own places, lines and cameras can be changed now"));
        n
    }
}

/// Distance seen from above.
pub fn flat(a: Vec3, b: Vec3) -> f32 {
    Vec2::new(a.x - b.x, a.z - b.z).length()
}

/// A crossing end that is a point on the way.
pub fn node_no(e: &Value) -> Option<usize> {
    e.as_u64().map(|n| n as usize).or_else(|| e.as_str()?.parse().ok())
}

/// A line beside a road, `out` metres from its edge.
pub fn beside(c: &Curve, side: f32, out: f32) -> Vec<Vec3> {
    let mut p: Vec<Vec3> = Vec::new();
    let mut last = -1e9f32;
    for (i, s) in c.s.iter().enumerate() {
        // a point every 12 m, closer in bends
        let gap = (c.radius(i) * 0.12).clamp(2.0, 12.0);
        if s.s - last >= gap || i + 1 == c.s.len() {
            last = s.s;
            p.push(s.at(side * (s.width * 0.5 + out), 0.0));
        }
    }
    p
}

/// The two ends of a pit lane's outline, across the way it lies.
fn pit_ends(p: &[Vec3], road: Option<Sample>) -> Option<((Vec3, Vec3), (Vec3, Vec3))> {
    let mid = p.iter().copied().sum::<Vec3>() / p.len() as f32;
    let f = road.map(|s| s.fwd).or_else(|| {
        let far = p.iter().max_by(|a, b| a.distance(mid).total_cmp(&b.distance(mid)))?;
        Some((*far - mid).normalize_or(Vec3::Z))
    })?;
    let r = right_of(f);
    let on = |q: &Vec3| (*q - mid).dot(f);
    let (lo, hi) = p.iter().map(on).fold((f32::MAX, f32::MIN), |a, v| (a.0.min(v), a.1.max(v)));
    let end = |at: f32| {
        let near: Vec<&Vec3> = p.iter().filter(|q| (on(q) - at).abs() < (hi - lo) * 0.15 + 0.5).collect();
        let l = near.iter().min_by(|a, b| a.dot(r).total_cmp(&b.dot(r)))?;
        let g = near.iter().max_by(|a, b| a.dot(r).total_cmp(&b.dot(r)))?;
        Some((**l, **g))
    };
    Some((end(lo)?, end(hi)?))
}

/// Where two roads run across each other, less than 1.5 m over each other.
pub fn crossings(a: &Curve, b: &Curve) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = Vec::new();
    for w in a.s.windows(2) {
        let (p, r) = (w[0].pos, w[1].pos - w[0].pos);
        for v in b.s.windows(2) {
            let (q, s) = (v[0].pos, v[1].pos - v[0].pos);
            if (q.x - p.x).abs() > 8.0 || (q.z - p.z).abs() > 8.0 {
                continue;
            }
            let den = r.x * s.z - r.z * s.x;
            if den.abs() < 1e-6 {
                continue;
            }
            let t = ((q.x - p.x) * s.z - (q.z - p.z) * s.x) / den;
            let u = ((q.x - p.x) * r.z - (q.z - p.z) * r.x) / den;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                let (x, y) = (p + r * t, q + s * u);
                if (x.y - y.y).abs() < 1.5 && !out.iter().any(|o| flat(*o, x) < 6.0) {
                    out.push((x + y) * 0.5);
                }
            }
        }
    }
    out
}
