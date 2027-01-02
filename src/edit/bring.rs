//! Real places: a height map becomes the map's ground, an OpenStreetMap file
//! its roads, houses, woods and waters. Both lie right to each other when both say
//! where on earth they are (map.json `origin`: the place of x = 0, z = 0).

use super::gui::Gui;
use super::land::{self, local, Fit, Heights, LatLon, Need};
use super::osm::{self, Osm, Take};
use super::project::{num, Node, Object, Road};
use super::roads::Curve;
use super::terrain::{Terrain, KINDS};
use super::view::Editor;
use super::Core;
use crate::hud::{theme as t, Hud, Weight};
use glam::{Vec2, Vec3};
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

const CREDIT: &str = "Map data (c) OpenStreetMap contributors";
/// Where one drives on the left (ISO 3166).
const DRIVES_LEFT: &str = "AG AI AU BB BD BM BN BS BT BW CY DM FJ FK GB GD GG GY HK ID IE IM IN JE JM JP KE KI KN KY LC LK LS MO MS MT MU MV MW MY MZ NA NP NR NZ PG PK SB SC SG SH SR SZ TC TH TL TO TT TV TZ UG VC VG VI WS ZA ZM ZW";
/// The steepest a real road is laid: 15 %.
const STEEP: f32 = 0.15;
/// A bridge's road over the one below.
const OVER: f32 = 6.3;

impl Core {
    /// Where on earth the middle of the map is, when a file said so.
    pub fn origin(&self) -> Option<LatLon> {
        let o = self.s.meta.get("origin")?;
        Some(LatLon { lat: o.get("lat")?.as_f64()?, lon: o.get("lon")?.as_f64()? })
    }

    fn set_origin(&mut self, p: LatLon, sea: Option<(f32, f32)>) {
        let r = |v: f64| (v * 1e7).round() / 1e7;
        let mut o = self.s.meta.get("origin").and_then(|v| v.as_object()).cloned().unwrap_or_default();
        o.insert("lat".into(), json!(r(p.lat)));
        o.insert("lon".into(), json!(r(p.lon)));
        if let Some((h, grain)) = sea {
            o.insert("height".into(), num(h));
            o.insert("grain".into(), num(grain));
        }
        self.s.set_meta("origin", Value::Object(o));
        // (the sun goes by it)
        let mut q = self.s.meta.get("place").and_then(|v| v.as_object()).cloned().unwrap_or_default();
        q.insert("lat".into(), json!((p.lat * 1e4).round() / 1e4));
        q.insert("lon".into(), json!((p.lon * 1e4).round() / 1e4));
        self.s.set_meta("place", Value::Object(q));
    }

    /// How far apart the heights of the land really are, metres: a height map
    /// drawn finer than it was measured says nothing in between.
    fn grain(&self) -> f32 {
        let o = self.s.meta.get("origin").and_then(|o| o.get("grain")).and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
        o.clamp(0.0, 40.0)
    }

    /// The level of the sea round the map.
    pub fn sea(&self) -> Option<f32> {
        super::world::sea(&self.s)
    }

    fn empty(&self) -> bool {
        self.s.roads.is_empty() && self.s.objects.is_empty()
    }

    /// The map's ground from a height map; what stands on the map goes up or
    /// down with it.
    pub fn bring_land(&mut self, h: &Heights, f: &Fit) -> Result<String, String> {
        if self.s.base_track().is_some() {
            return Err("Only new maps have ground of their own: this one is based on a track".into());
        }
        let here = self.origin().filter(|_| !self.empty());
        if let (Some(a), Some(b)) = (here, h.centre()) {
            let (e, n) = local(b, a);
            let s = h.size().unwrap_or((0.0, 0.0));
            if e.abs() > s.0 * 0.5 || n.abs() > s.1 * 0.5 {
                return Err(format!("This land is somewhere else: its middle is {:.0} km from the roads of the map", e.hypot(n) / 1000.0));
            }
        }
        let g = land::ground(h, f, here);
        let old = self.s.terrain.take();
        let mut t = g.t;
        if let Some(o) = &old {
            // what was painted stays
            if (0..o.nz).step_by(4).any(|j| (0..o.nx).step_by(4).any(|i| !matches!(o.kind(i, j), 0 | 5))) && !self.empty() {
                let keep = t.clone();
                t.fill(|i, j| {
                    let p = keep.world(i, j);
                    (keep.h(i, j), o.sample(p.x, p.y).map(|s| s.2).filter(|k| *k != 0).unwrap_or(keep.kind(i, j)))
                });
            }
        }
        let level = |t: &Terrain, p: Vec3| {
            let (a, b) = (Vec2::new(t.x0, t.z0), Vec2::new(t.x0, t.z0) + t.size() - Vec2::splat(0.01));
            let q = Vec2::new(p.x, p.z).clamp(a, b);
            t.sample(q.x, q.y).map_or(0.0, |s| s.0)
        };
        if let Some(o) = &old {
            let lift = |p: Vec3| Vec3::new(p.x, ((p.y + level(&t, p) - level(o, p)) * 100.0).round() / 100.0, p.z);
            let ids: Vec<String> = self.s.objects.iter().map(|o| o.id.clone()).collect();
            for i in ids {
                self.s.edit(&i, |o| {
                    o.pos = lift(o.pos);
                    o.edit_points(|_, p| *p = lift(*p));
                });
            }
            let ids: Vec<String> = self.s.roads.iter().map(|r| r.id.clone()).collect();
            for i in ids {
                self.s.edit_road(&i, |r| r.nodes.iter_mut().for_each(|n| n.pos = lift(n.pos)));
            }
        }
        let (lo, hi) = t.tiles.iter().flat_map(|t| &t.h).fold((f32::MAX, f32::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
        let side = t.size().x;
        self.s.terrain = Some(t);
        if let Some(p) = g.at {
            self.set_origin(p, Some((g.sea, f.grain.max(h.step()))));
        }
        self.world.sync(&self.s);
        let real: HashSet<String> = self.s.roads.iter().filter(|r| r.x.get("source").and_then(|v| v.as_str()) == Some("osm")).map(|r| r.id.clone()).collect();
        self.lay_roads(&real);
        self.lean_roads(&real);
        self.tidy_junctions();
        self.world.sync(&self.s);
        self.commit("Bring in the land");
        Ok(format!("The land is there: {:.1} km a side, {:.0} m from its lowest to its highest", side / 1000.0, hi - lo))
    }

    /// Roads, houses, woods and waters of an OpenStreetMap file.
    pub fn bring_osm(&mut self, o: &Osm, take: &Take) -> Result<String, String> {
        if self.s.base_track().is_some() {
            return Err("Roads from a file need a new map: this one is based on a track".into());
        }
        let c = self.origin().or_else(|| o.centre()).ok_or("The file has no roads with a place")?;
        let mut take = *take;
        if o.reach(c) > 0.0 && o.count(c, &take).0 == 0 {
            let far = o.centre().map_or(0.0, |q| { let (e, n) = local(q, c); e.hypot(n) / 1000.0 });
            return Err(if far > 2.0 { format!("These roads are somewhere else: {far:.0} km from the land of the map") } else { "There are no roads of that kind in reach".into() });
        }
        let known = self.s.meta.get("origin").is_some_and(|v| v.get("height").is_some());
        let half = self.s.terrain.as_ref().map_or(0.0, |t| t.size().min_element() * 0.5);
        if known {
            // no further than the land is known
            take.reach = take.reach.min(half - 15.0);
        } else if take.reach + 60.0 > half {
            self.widen((take.reach + 120.0) * 2.0);
        }
        let mut busy: HashSet<String> = self.s.objects.iter().map(|o| o.id.clone()).chain(self.s.roads.iter().map(|r| r.id.clone())).chain(self.s.junctions.iter().map(|j| j.id.clone())).collect();
        let m = osm::make(o, c, &take, &self.lib, &busy);
        if m.roads.is_empty() {
            return Err("There are no roads of that kind in reach".into());
        }
        let count = (m.roads.len(), m.junctions.len(), m.objects.iter().filter(|o| o.kind == "scatter").count());
        if let Some(t) = self.s.terrain.as_mut() {
            if let Some(w) = &m.town {
                // (what someone painted stays, and so does the rock of a slope)
                let reach = Vec2::splat(take.reach);
                // (yards of asphalt, here and there slabs)
                let slabs = |p: Vec2| (p.x * 0.031 + 1.7 * (p.y * 0.013).sin()).sin() * (p.y * 0.027 + 1.3 * (p.x * 0.017).sin()).sin() > 0.42;
                t.edit(-reach, reach, |p, _, _, _, k| if *k == 0 && w.at(p) { *k = if slabs(p) { 7 } else { 6 } });
            }
            for (k, p) in &m.paint {
                fill(t, *k, p);
            }
        }
        let ids: HashSet<String> = m.roads.iter().map(|r| r.id.clone()).collect();
        let roads = Arc::make_mut(&mut self.s.roads);
        for mut r in m.roads {
            r.x.insert("source".into(), json!("osm"));
            roads.push(Arc::new(r));
        }
        Arc::make_mut(&mut self.s.junctions).extend(m.junctions.into_iter().map(Arc::new));
        if self.origin().is_none() {
            self.set_origin(c, None);
        }
        // (level 0 is the land in the middle: the sea lies that much under it)
        if let (true, None, Some(h)) = (o.coast(c, half.max(take.reach) + 100.0), self.s.meta.get("sea_level"), self.s.meta.get("origin").and_then(|v| v.get("height")).and_then(|v| v.as_f64())) {
            self.s.set_meta("sea_level", num(-h as f32));
        }
        if let (Some(sea), Some(t)) = (self.sea(), self.s.terrain.as_mut()) {
            if let Some(shore) = o.shore(c, t.size().max_element() * 0.5) {
                shore.settle(t, sea);
            }
        }
        if let (Some(id), true) = (&m.race, self.s.meta.get("layout").and_then(|l| l.get("racing_line")).and_then(|v| v.as_str()).unwrap_or("").is_empty()) {
            self.s.set_meta("layout", json!({"id": "main", "closed": true, "racing_line": id}));
        }
        // (its licence asks to be named)
        let about = self.s.meta_str("description").to_string();
        if !about.contains("OpenStreetMap") {
            self.s.set_meta("description", json!(if about.is_empty() { CREDIT.to_string() } else { format!("{about}. {CREDIT}") }));
        }
        // the waters are there before the roads: those run over them
        let (mut wide, mut thin) = (0, 0);
        let mut notes = m.notes;
        if let (true, Some(t)) = (take.water, self.s.terrain.clone()) {
            busy.extend(self.s.roads.iter().map(|r| r.id.clone()).chain(self.s.junctions.iter().map(|j| j.id.clone())).chain(m.objects.iter().map(|o| o.id.clone())));
            let sea = self.sea();
            let mut next = 0;
            let id = || loop {
                next += 1;
                let s = format!("w{next}");
                if !busy.contains(&s) {
                    return s;
                }
            };
            let land = |p: Vec2| t.sample(p.x, p.y).map(|s| s.0);
            let (l, n) = super::waters::make(o, c, t.size().min_element() * 0.5, &land, sea, id);
            wide = l.iter().filter(|o| o.kind == "water").count();
            thin = l.len() - wide;
            notes.extend(n);
            let l: Vec<_> = l.into_iter().map(Arc::new).collect();
            if let (Some(w), Some(t)) = (super::waters::read(&l, sea, 0.0), self.s.terrain.as_mut()) {
                super::waters::settle(t, &w);
            }
            Arc::make_mut(&mut self.s.objects).extend(l);
        }
        self.world.sync(&self.s);
        if thin > 0 {
            // (where a brook runs is known less well than where a road does)
            self.lay_over(&ids, false);
            self.brooks_under_roads();
        }
        self.lay_roads(&ids);
        self.lean_roads(&ids);
        self.tidy_junctions();
        self.world.sync(&self.s);
        // (a height map shows the roofs of a town as well)
        if let (Some(town), Some(mut t)) = (&m.town, self.s.terrain.take()) {
            let wet = |p: Vec2| self.world.water.as_ref().is_some_and(|w| w.depth(p.x, p.y) > -3.0);
            super::between::level(&mut t, town, &self.world.bed, &wet, self.sea());
            self.s.terrain = Some(t);
            self.world.sync(&self.s);
        }
        // the houses stand on the ground the roads left
        let w = &self.world;
        // (an outline drawn into the water: no house there)
        let dry = |o: &Object| o.kind != "prop" || w.water.as_ref().is_none_or(|w| w.depth(o.pos.x, o.pos.z) < 0.5);
        let streets = Streets::of(w);
        let mut houses = 0;
        let ground = |p: Vec3| w.ground.as_ref().and_then(|g| g.sample(p.x, p.z)).map_or(0.0, |s| s.0);
        let free = |o: Object| {
            if o.kind != "prop" {
                return Some(o);
            }
            let o = streets.make_room(o, &self.lib, &ground)?;
            houses += 1;
            Some(o)
        };
        let objects = m.objects.into_iter().filter(dry).filter_map(free).map(|mut o| {
            let on = |p: Vec3| w.ground.as_ref().and_then(|g| g.sample(p.x, p.z)).map_or(p, |s| Vec3::new(p.x, (s.0 * 100.0).round() / 100.0, p.z));
            o.pos = on(o.pos);
            o.edit_points(|_, p| *p = on(*p));
            Arc::new(o)
        }).collect::<Vec<_>>();
        Arc::make_mut(&mut self.s.objects).extend(objects);
        self.sel.clear();
        self.commit("Bring in the roads");
        let mut said = format!("{} roads, {} crossings", count.0, count.1);
        if houses > 0 {
            said += &format!(", {houses} houses");
        }
        if count.2 > 0 {
            said += &format!(", {} woods", count.2);
        }
        if wide > 0 {
            said += &format!(", {wide} lakes and rivers");
        }
        if thin > 0 {
            said += &format!(", {thin} streams");
        }
        for n in notes {
            said += &format!(". {n}");
        }
        Ok(said)
    }

    /// What makes a real place one to drive in at once: the side of the road
    /// its country drives on, and places to start from, named after their
    /// streets. `country`: two letters, or nothing.
    pub fn settle(&mut self, country: &str) -> Result<String, String> {
        let cc = country.to_uppercase();
        let left = DRIVES_LEFT.split(' ').any(|c| c == cc);
        if cc.len() == 2 {
            let mut q = self.s.meta.get("place").and_then(|v| v.as_object()).cloned().unwrap_or_default();
            q.insert("country".into(), json!(cc));
            self.s.set_meta("place", Value::Object(q));
            let mut t = self.s.meta.get("traffic").and_then(|v| v.as_object()).cloned().unwrap_or_default();
            t.insert("side".into(), json!(if left { "left" } else { "right" }));
            self.s.set_meta("traffic", Value::Object(t));
        }
        let mut n = 0;
        let brought = |o: &Object| o.kind == "freeroam_place" && o.s("source") == "osm";
        if !self.s.objects.iter().any(|o| o.kind == "freeroam_place" && !brought(o)) {
            // (the streets first, then the car parks that came with them)
            let (lots, rest): (Vec<Arc<Object>>, Vec<Arc<Object>>) = self.s.objects.iter().cloned().partition(|o| brought(o));
            self.s.objects = Arc::new(rest);
            for o in self.street_places(left) {
                self.s.add(o);
                n += 1;
            }
            n += lots.len();
            Arc::make_mut(&mut self.s.objects).extend(lots);
        }
        self.sel.clear();
        self.commit("Places to start from");
        Ok(format!("{n} places to start from, traffic on the {}", if left { "left" } else { "right" }))
    }

    /// Up to eight places on the streets, spread over the map, the first one
    /// in its middle: four cars behind each other in their lane, and the road
    /// goes on in front of them.
    fn street_places(&self, left: bool) -> Vec<Object> {
        const CARS: usize = 4;
        const STEP: f32 = 8.0;
        /// so much road in front of them, or one that meets another
        const AHEAD: f32 = 300.0;
        let need = CARS as f32 * STEP + 16.0;
        // (where, the road, how far along it, the way it was drawn, how steep)
        let mut at: Vec<(Vec3, usize, f32, bool, f32)> = Vec::new();
        let mut short = Vec::new();
        for (i, r) in self.s.roads.iter().enumerate().filter(|(_, r)| r.traffic && r.nodes.len() > 1) {
            let Some(c) = self.world.curves.get(i).filter(|c| c.len > need * 1.6) else { continue };
            let meets = |s: f32| c.at(s).is_some_and(|q| self.s.junctions.iter().any(|j| j.pos.distance(q.pos) < 25.0));
            let goes_on = [meets(0.0), meets(c.len - 0.01)];
            let mut s = need;
            while s < c.len - 20.0 {
                let on = |w: &str| c.at(s).is_some_and(|q| r.nodes.get(q.node).is_some_and(|n| n.x.contains_key(w)));
                let clear = |q: Vec3| self.s.junctions.iter().all(|j| j.pos.distance(q) > 14.0);
                if let (Some(q), Some(b)) = (c.at(s), c.at(s - need + 16.0)) {
                    // (level, straight, and not where roads meet)
                    let steep = (q.pos.y - b.pos.y).abs() / (need - 16.0);
                    if !on("bridge") && !on("tunnel") && clear(q.pos) && clear(b.pos) && q.fwd.dot(b.fwd) > 0.97 && steep < 0.105 {
                        let back = s - need + 16.0;
                        if r.closed || goes_on[1] || c.len - s > AHEAD {
                            at.push((q.pos, i, s, true, steep));
                        } else if r.lanes.1 > 0 && (goes_on[0] || back > AHEAD) {
                            at.push((b.pos, i, back, false, steep));
                        } else {
                            short.push((q.pos, i, s, true, steep));
                        }
                    }
                }
                s += 40.0;
            }
        }
        if at.is_empty() {
            at = short;
        }
        let mut got: Vec<(Vec3, usize, f32, bool, f32)> = Vec::new();
        // (nobody likes to start on a hill with traffic behind: a level place
        // is worth a third of the way)
        let even = |p: &(Vec3, usize, f32, bool, f32)| 1.0 - 9.0 * (p.4 - 0.025).max(0.0);
        let apart = self.s.terrain.as_ref().map_or(300.0, |t| t.size().min_element() * 0.12);
        while got.len() < 8 {
            let far = |p: &Vec3| got.iter().map(|g| g.0.distance(*p)).fold(f32::INFINITY, f32::min);
            let next = if got.is_empty() { at.iter().min_by(|a, b| ((a.0.length() + 60.0) / even(a)).total_cmp(&((b.0.length() + 60.0) / even(b)))) } else { at.iter().filter(|p| far(&p.0) > apart).max_by(|a, b| (far(&a.0) * even(a)).total_cmp(&(far(&b.0) * even(b)))) };
            let Some(p) = next else { break };
            got.push(*p);
        }
        let mut names: HashSet<String> = HashSet::new();
        got.into_iter().map(|(_, i, s, on, _)| {
            let (r, c) = (&self.s.roads[i], &self.world.curves[i]);
            let spots: Vec<(Vec3, f32)> = (0..CARS).filter_map(|k| c.at(if on { s - k as f32 * STEP } else { s + k as f32 * STEP })).map(|q| {
                let side = if r.lanes.1 == 0 { 0.0 } else { q.width * if left == on { -0.25 } else { 0.25 } };
                (q.at(side, 0.0), (super::project::yaw_of(if on { q.fwd } else { -q.fwd }) * 10.0).round() / 10.0)
            }).collect();
            let name = (1..).map(|k| if k == 1 { r.name.clone() } else { format!("{} {k}", r.name) }).find(|n| names.insert(n.clone())).unwrap();
            let mut o = super::kinds::make("freeroam_place", spots[0].0, spots[0].1);
            o.set("name", json!(name));
            o.set("spots", json!(spots.iter().map(|(p, y)| json!([num(p.x), num(p.y), num(p.z), num(*y)])).collect::<Vec<_>>()));
            o
        }).collect()
    }

    /// More ground round the ground there is, level with its edge.
    fn widen(&mut self, side: f32) {
        let f = Fit { side: (side / 64.0).ceil() * 64.0, across: 1.0, low: 0.0, high: 0.0, steep: 1.0, smooth: 0.0, turn: 0, east: 0.0, south: 0.0, grain: 0.0 };
        let old = self.s.terrain.clone();
        let cell = f.cell().max(old.as_ref().map_or(1.0, |o| if o.size().x >= side { o.cell } else { 1.0 }));
        let n = (f.side / cell).round() as usize + 1;
        let mut t = Terrain::flat(n, n, cell, 0.0, 0);
        if let Some(o) = old {
            let grid = t.clone();
            let (a, b) = (Vec2::new(o.x0, o.z0), Vec2::new(o.x0, o.z0) + o.size() - Vec2::splat(0.01));
            t.fill(|i, j| {
                let p = grid.world(i, j);
                o.sample(p.x.clamp(a.x, b.x), p.y.clamp(a.y, b.y)).map_or((0.0, 0), |s| (s.0, s.2))
            });
        }
        self.s.terrain = Some(t);
        self.world.sync(&self.s);
    }

    /// Lays roads over the land as they are built: they go with the hills but
    /// not with every bump, no steeper than 15 %, the same height where they
    /// meet, a bridge over what it crosses, and all of it over the water.
    pub fn lay_roads(&mut self, ids: &HashSet<String>) {
        self.lay_over(ids, true);
    }

    /// Streams that come in cross roads lower than those, as far as their
    /// channels can go down.
    fn brooks_under_roads(&mut self) {
        let Some(land) = self.s.terrain.clone() else { return };
        let Some(w) = self.world.water.clone() else { return };
        for o in self.s.objects.clone().iter().filter(|o| o.kind == "stream" && o.s("source") == "osm") {
            let half = o.f("width", 3.0) * 0.5;
            let l = o.list("points");
            let mut p: Vec<Vec3> = l.windows(2).flat_map(|q| { let n = (q[0].distance(q[1]) / 6.0).ceil().max(1.0) as usize; (0..n).map(move |k| q[0].lerp(q[1], k as f32 / n as f32)) }).chain(l.last().copied()).collect();
            let was = p.clone();
            // the lake or river it ends in
            let end = p.last().and_then(|e| w.near(e.x, e.z).filter(|q| q.depth > 0.0 && !w.bodies[q.body].is_stream()).map(|q| q.level).reduce(f32::max)).unwrap_or(f32::MIN);
            for (r, c) in self.s.roads.iter().zip(&self.world.curves) {
                let on = |k: usize, what: &str| super::spans::is(r, k, what) && super::spans::is(r, k + 1, what);
                for q in &mut p {
                    let Some((k, u, side)) = c.nearest(*q) else { continue };
                    let s = c.lerp(k, u);
                    if side.abs().max(Vec2::new(s.pos.x - q.x, s.pos.z - q.z).length()) > s.width * 0.5 + half + 3.0 || on(s.node, "tunnel") {
                        continue;
                    }
                    let y = s.pos.y - if on(s.node, "bridge") { 1.5 } else { 0.5 };
                    if land.sample(q.x, q.z).is_some_and(|h| h.0 - y < super::waters::TRENCH + 1.0) {
                        q.y = q.y.min(y);
                    }
                }
            }
            for k in 1..p.len() {
                p[k].y = p[k].y.min(p[k - 1].y);
            }
            p.iter_mut().for_each(|q| q.y = q.y.max(end));
            if p != was {
                let p = super::waters::slim(&p);
                self.s.edit(&o.id, |o| {
                    o.set_list("points", &p);
                    o.pos.y = p[p.len() / 2].y;
                });
            }
        }
        self.world.sync(&self.s);
    }

    /// `brooks`: over the streams too.
    fn lay_over(&mut self, ids: &HashSet<String>, brooks: bool) {
        let Some(land) = self.s.terrain.clone() else { return };
        let level = |p: Vec3| -> f32 {
            let (mut s, mut n) = (0.0, 0.0);
            for (dx, dz) in [(0.0, 0.0), (5.0, 0.0), (-5.0, 0.0), (0.0, 5.0), (0.0, -5.0)] {
                if let Some(h) = land.sample(p.x + dx, p.z + dz) {
                    s += h.0;
                    n += 1.0;
                }
            }
            if n > 0.0 { s / n } else { p.y }
        };
        // ---- points where the land between two is not between their heights
        let mut moved: HashMap<String, Vec<usize>> = HashMap::new();
        for (i, r) in self.s.roads.clone().iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
            let c: Arc<Curve> = self.world.curves[i].clone();
            let n = r.nodes.len();
            let first: Vec<f32> = (0..n).map(|k| c.s.iter().find(|s| s.node >= k).map_or(c.len, |s| s.s)).collect();
            let (mut nodes, mut map): (Vec<Node>, Vec<usize>) = (Vec::new(), Vec::new());
            for k in 0..n {
                map.push(nodes.len());
                nodes.push(r.nodes[k].clone());
                let to = if k + 1 < n { first[k + 1] } else if r.closed { c.len } else { continue };
                let (a, d) = (first[k], to - first[k]);
                let parts = (d / 45.0).ceil() as usize;
                if d < 65.0 || parts < 2 {
                    continue;
                }
                let at: Vec<_> = (0..=parts).filter_map(|q| c.at(a + d * q as f32 / parts as f32 - 0.001)).collect();
                if at.len() <= parts {
                    continue;
                }
                let (h0, h1) = (level(at[0].pos), level(at[parts].pos));
                let bent = (1..parts).any(|q| (level(at[q].pos) - (h0 + (h1 - h0) * q as f32 / parts as f32)).abs() > 0.8);
                let bridge = r.nodes[k].x.contains_key("bridge") && r.nodes[(k + 1) % n].x.contains_key("bridge");
                // (straight on through a hill)
                let tunnel = super::spans::is(r, k, "tunnel") && super::spans::is(r, k + 1, "tunnel");
                if (bent && !tunnel) || (bridge && d > 90.0) {
                    for s in &at[1..parts] {
                        let mut q = Node::at(s.pos, r.nodes[k].width);
                        (q.left, q.right) = (r.nodes[k].left.clone(), r.nodes[k].right.clone());
                        if bridge {
                            q.x.insert("bridge".into(), json!(true));
                        }
                        nodes.push(q);
                    }
                }
            }
            if nodes.len() > n {
                self.s.edit_road(&r.id, |r| r.nodes = nodes);
                moved.insert(r.id.clone(), map);
            }
        }
        if !moved.is_empty() {
            let js = self.s.junctions.iter().map(|j| {
                if !j.ends.iter().any(|e| moved.contains_key(&e.0) && super::ops::node_no(&e.1).is_some()) {
                    return j.clone();
                }
                let mut j = (**j).clone();
                for e in &mut j.ends {
                    if let (Some(m), Some(k)) = (moved.get(&e.0), super::ops::node_no(&e.1)) {
                        e.1 = json!(m.get(k).copied().unwrap_or(k).to_string());
                    }
                }
                Arc::new(j)
            }).collect();
            self.s.junctions = Arc::new(js);
        }
        // ---- one height a point, one for all roads that meet in it
        let roads: Vec<Arc<Road>> = self.s.roads.iter().cloned().collect();
        let at: HashMap<&str, usize> = roads.iter().enumerate().map(|(i, r)| (r.id.as_str(), i)).collect();
        let mut var: Vec<Vec<usize>> = Vec::with_capacity(roads.len());
        let mut count = 0;
        for r in &roads {
            var.push((count..count + r.nodes.len()).collect());
            count += r.nodes.len();
        }
        let mut same: Vec<usize> = (0..count).collect();
        for j in self.s.junctions.iter() {
            let mut one = None;
            for (id, e) in &j.ends {
                let Some(&i) = at.get(id.as_str()) else { continue };
                let k = match e.as_str() { Some("start") => 0, Some("end") => roads[i].nodes.len() - 1, _ => super::ops::node_no(e).unwrap_or(0).min(roads[i].nodes.len() - 1) };
                let v = var[i][k];
                match one { None => one = Some(same[v]), Some(o) => { let old = same[v]; same.iter_mut().filter(|s| **s == old).for_each(|s| *s = o); } }
            }
        }
        var.iter_mut().flatten().for_each(|v| *v = same[*v]);
        // height of the land, how much it counts, neighbours with their distance
        let mut floors: Vec<Floor> = Vec::new();
        if self.world.water.is_some() {
            self.world.sync(&self.s);
            for (i, _) in roads.iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
                floors.extend(self.floors(i, &var[i], brooks));
            }
        }
        let mut g = vec![(0.0f32, 1.0f32); count];
        let mut near: Vec<Vec<(usize, f32)>> = vec![Vec::new(); count];
        let mut fixed = vec![true; count];
        let over = 6.0 * self.grain();
        // (where roads meet the wider one has more of a say)
        let mut say = vec![(0.0f32, 0.0f32, 0.0f32); count];
        for (i, r) in roads.iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
            let run = (over > 12.0).then(|| trend(r, over, &level));
            for (k, n) in r.nodes.iter().enumerate() {
                let v = var[i][k];
                // (inside a hill the land over it does not count)
                let inside = super::spans::is(r, k, "tunnel") && (k + 1 >= r.nodes.len() || super::spans::is(r, k + 1, "tunnel")) && (k == 0 || super::spans::is(r, k - 1, "tunnel"));
                // (nor the water under a bridge)
                let over_water = n.x.contains_key("bridge") && self.world.water.as_ref().is_some_and(|w| w.depth(n.pos.x, n.pos.z) > 0.0);
                let (w, m) = (n.width * n.width, if (inside || over_water) && run.is_none() { 0.001 } else { 1.0 });
                let h = run.as_ref().map_or_else(|| level(n.pos), |t| t[k]);
                say[v] = (say[v].0 + h * w * m, say[v].1 + w * m, say[v].2.max(m));
                fixed[v] = false;
            }
        }
        for (v, s) in say.iter().enumerate().filter(|x| x.1.1 > 0.0) {
            g[v] = (s.0 / s.1, s.2);
        }
        for (i, r) in roads.iter().enumerate() {
            for (k, n) in r.nodes.iter().enumerate() {
                // (a road that was there keeps its heights)
                if !ids.contains(&r.id) {
                    g[var[i][k]] = (n.pos.y, 1.0);
                    fixed[var[i][k]] = true;
                }
            }
            if ids.contains(&r.id) {
                let n = r.nodes.len();
                for k in 0..if r.closed { n } else { n - 1 } {
                    let (a, b) = (var[i][k], var[i][(k + 1) % n]);
                    let d = Vec2::new(r.nodes[k].pos.x - r.nodes[(k + 1) % n].pos.x, r.nodes[k].pos.z - r.nodes[(k + 1) % n].pos.z).length().max(1.0);
                    if a != b {
                        near[a].push((b, d));
                        near[b].push((a, d));
                    }
                }
            }
        }
        let solve = |g: &[(f32, f32)], floors: &[Floor]| -> Vec<f32> {
            // (over the water: each end of the piece as much as it lies near)
            let lift = |y: &mut Vec<f32>| {
                let mut most = 0.0f32;
                for f in floors {
                    let (a, b) = (1.0 - f.t, f.t);
                    let low = f.y - y[f.a] * a - y[f.b] * b;
                    if low > 0.0 {
                        most = most.max(low);
                        let (fa, fb) = (!fixed[f.a], !fixed[f.b]);
                        let k = low / if f.a == f.b { 1.0 } else { a * a + b * b };
                        if fa { y[f.a] += k * if f.a == f.b { 1.0 } else { a }; }
                        if fb && f.a != f.b { y[f.b] += k * b; }
                    }
                }
                most
            };
            let mut y: Vec<f32> = g.iter().map(|x| x.0).collect();
            for _ in 0..120 {
                for v in 0..count {
                    if fixed[v] || near[v].is_empty() {
                        continue;
                    }
                    let (mut s, mut n) = (g[v].0 * g[v].1, g[v].1);
                    for (b, d) in &near[v] {
                        s += y[*b] * 28.0 / d;
                        n += 28.0 / d;
                    }
                    y[v] = s / n;
                }
                lift(&mut y);
            }
            // nowhere too steep: the higher end comes down, the lower one up
            for _ in 0..400 {
                let mut most = 0.0f32;
                for v in 0..count {
                    for &(b, d) in near[v].iter().filter(|x| x.0 > v) {
                        let over = (y[v] - y[b]).abs() - d * STEEP * 0.93;
                        if over > 0.0 {
                            most = most.max(over);
                            let m = over * (y[v] - y[b]).signum() * match (fixed[v], fixed[b]) { (false, false) => 0.5, (true, true) => 0.0, _ => 1.0 };
                            if !fixed[v] { y[v] -= m; }
                            if !fixed[b] { y[b] += m; }
                        }
                    }
                }
                most = most.max(lift(&mut y));
                if most < 0.02 {
                    break;
                }
            }
            y
        };
        let mut y = solve(&g, &floors);
        // ---- bridges: over every road that runs under them
        let flat = |p: Vec3| Vec2::new(p.x, p.z);
        let mut decks: Vec<(usize, usize, usize)> = Vec::new();
        for (i, r) in roads.iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
            let n = r.nodes.len();
            for k in 0..if r.closed { n } else { n - 1 } {
                if r.nodes[k].x.contains_key("bridge") && r.nodes[(k + 1) % n].x.contains_key("bridge") {
                    decks.push((i, k, (k + 1) % n));
                }
            }
        }
        for _ in 0..3 {
            let mut raised = false;
            for &(i, a, b) in &decks {
                let (p, q) = (flat(roads[i].nodes[a].pos), flat(roads[i].nodes[b].pos));
                for (o, r) in roads.iter().enumerate().filter(|(o, _)| *o != i) {
                    for k in 0..r.nodes.len() - 1 {
                        let (s, e) = (flat(r.nodes[k].pos), flat(r.nodes[k + 1].pos));
                        if s.min(e).cmpgt(p.max(q)).any() || s.max(e).cmplt(p.min(q)).any() {
                            continue;
                        }
                        let (u, v) = (q - p, e - s);
                        let den = u.perp_dot(v);
                        if den.abs() < 1e-4 {
                            continue;
                        }
                        let (x, z) = ((s - p).perp_dot(v) / den, (s - p).perp_dot(u) / den);
                        // (joined there: that is no bridge)
                        let joined = [var[i][a], var[i][b]].iter().any(|v| [var[o][k], var[o][k + 1]].contains(v));
                        if joined || !(-0.001..=1.001).contains(&x) || !(-0.001..=1.001).contains(&z) {
                            continue;
                        }
                        // (two bridges: the first one is the upper one)
                        if decks.contains(&(o, k, k + 1)) && o < i {
                            continue;
                        }
                        let under = y[var[o][k]] + (y[var[o][k + 1]] - y[var[o][k]]) * z;
                        let (va, vb) = (var[i][a], var[i][b]);
                        let now = y[va] + (y[vb] - y[va]) * x;
                        let want = under + OVER;
                        if now < want - 0.15 && !fixed[va] && !fixed[vb] {
                            for v in [va, vb] {
                                g[v] = (y[v] + (want - now) * 1.05, 14.0);
                            }
                            raised = true;
                        }
                    }
                }
            }
            if !raised {
                break;
            }
            y = solve(&g, &floors);
        }
        // ---- tunnels: under every street over or beside them, a deeper one
        // under the other
        let pipe = |r: &Road, k: usize| super::spans::is(r, k, "tunnel") && (r.closed || k + 1 < r.nodes.len()) && super::spans::is(r, k + 1, "tunnel");
        let floor = |r: &Road, k: usize| [k, (k + 1) % r.nodes.len()].iter().map(|k| r.nodes[*k].x.get("floor").and_then(|v| v.as_i64()).unwrap_or(-1)).max().unwrap_or(-1);
        for _ in 0..5 {
            let mut lower: HashMap<usize, f32> = HashMap::new();
            for (i, r) in roads.iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
                let n = r.nodes.len();
                for a in (0..n).filter(|a| pipe(r, *a)) {
                    let b = (a + 1) % n;
                    let (p, q, va, vb) = (flat(r.nodes[a].pos), flat(r.nodes[b].pos), var[i][a], var[i][b]);
                    if fixed[va] || fixed[vb] || va == vb {
                        continue;
                    }
                    let long = p.distance(q);
                    // (at its mouth it comes up)
                    let from = if (r.closed || a > 0) && pipe(r, (a + n - 1) % n) { 0.0 } else { 16.0 };
                    let to = long - if (r.closed || b + 1 < n) && pipe(r, b) { 0.0 } else { 16.0 };
                    let m = (long / 10.0).ceil().max(1.0) as usize;
                    let mut most = 0.0f32;
                    for s in (0..=m).map(|k| long * k as f32 / m as f32).filter(|s| *s >= from && *s <= to) {
                        let c = p.lerp(q, s / long.max(0.1));
                        let now = y[va] + (y[vb] - y[va]) * s / long.max(0.1);
                        for (o, x) in roads.iter().enumerate().filter(|(o, _)| *o != i) {
                            let m = x.nodes.len();
                            for k in 0..if x.closed { m } else { m - 1 } {
                                let (s, e) = (flat(x.nodes[k].pos), flat(x.nodes[(k + 1) % m].pos));
                                let room = (r.nodes[a].width + x.nodes[k].width) * 0.5 + 2.5;
                                if (c - s.min(e)).min_element() < -room || (s.max(e) - c).min_element() < -room {
                                    continue;
                                }
                                let (vc, vd) = (var[o][k], var[o][(k + 1) % m]);
                                let under = pipe(x, k);
                                if [vc, vd].contains(&va) || [vc, vd].contains(&vb) || (under && floor(r, a) >= floor(x, k)) || (x.nodes[k].x.contains_key("bridge") && x.nodes[(k + 1) % m].x.contains_key("bridge")) {
                                    continue;
                                }
                                let t = ((c - s).dot(e - s) / (e - s).length_squared().max(1e-6)).clamp(0.0, 1.0);
                                if c.distance(s.lerp(e, t)) < room {
                                    most = most.max(now - (y[vc] + (y[vd] - y[vc]) * t - super::spans::ROOF - if under { 0.5 } else { 0.9 }));
                                }
                            }
                        }
                    }
                    if most > 0.15 {
                        for v in [va, vb] {
                            let l = lower.entry(v).or_insert(0.0);
                            *l = l.max(most);
                        }
                    }
                }
            }
            if lower.is_empty() {
                break;
            }
            for (v, by) in lower {
                g[v] = (y[v] - by * 1.05, 14.0);
            }
            y = solve(&g, &floors);
        }
        for turn in 0..4 {
            for (i, r) in roads.iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
                self.s.edit_road(&r.id, |r| for (k, n) in r.nodes.iter_mut().enumerate() {
                    n.pos.y = (y[var[i][k]] * 100.0).round() / 100.0;
                });
            }
            self.world.sync(&self.s);
            // (between two points the curve hangs a little lower than they do)
            let mut again = false;
            for f in &mut floors {
                let low = f.want - self.world.curves[f.road].at(f.s).map_or(f32::INFINITY, |q| q.pos.y);
                if low > 0.03 {
                    f.y += low;
                    again = true;
                }
            }
            if !again || turn == 3 {
                break;
            }
            y = solve(&g, &floors);
        }
    }

    /// Roads in the open lean into their bends, as they are built: up to
    /// 5.5 %, level again where others join them.
    fn lean_roads(&mut self, ids: &HashSet<String>) {
        self.world.sync(&self.s);
        let joints: Vec<Vec2> = self.s.junctions.iter().map(|j| Vec2::new(j.pos.x, j.pos.z)).collect();
        for (i, r) in self.s.roads.clone().iter().enumerate().filter(|(_, r)| ids.contains(&r.id)) {
            let race = r.markings == "race";
            let v = if race { 120.0 } else { r.speed_kmh.min(100.0) } / 3.6;
            if (!race && r.speed_kmh < 60.0) || r.nodes.len() < 3 {
                continue;
            }
            let c = self.world.curves[i].clone();
            let n = r.nodes.len();
            let bank: Vec<f32> = (0..n).map(|k| {
                let Some(at) = c.s.iter().find(|s| s.node >= k).map(|s| s.s) else { return 0.0 };
                if !r.closed && (k == 0 || k + 1 == n) {
                    return 0.0;
                }
                let (sum, m) = c.s.iter().filter(|s| (s.s - at).abs() < 12.0).fold((0.0, 0.0), |a, s| (a.0 + s.curv, a.1 + 1.0));
                let bend: f32 = sum / f32::max(m, 1.0);
                let p = Vec2::new(r.nodes[k].pos.x, r.nodes[k].pos.z);
                let free = joints.iter().map(|j| j.distance(p)).fold(f32::INFINITY, f32::min);
                let lean = (0.30 * v * v * bend.abs() / 9.81).min(0.055) * ((free - 14.0) / 26.0).clamp(0.0, 1.0);
                // (the left edge is up in a bend to the right)
                -bend.signum() * (lean.atan().to_degrees() * 10.0).round() / 10.0
            }).collect();
            if bank.iter().any(|b| b.abs() > 0.3) {
                self.s.edit_road(&r.id, |r| r.nodes.iter_mut().zip(&bank).for_each(|(n, b)| n.bank = *b));
            }
        }
        self.world.sync(&self.s);
    }

    /// How high road `i` has to lie at the water: a bridge well over it, any
    /// other road on a bank. `var`: the number of each of its points.
    fn floors(&self, i: usize, var: &[usize], brooks: bool) -> Vec<Floor> {
        let (r, c) = (&self.s.roads[i], &self.world.curves[i]);
        let Some(w) = self.world.water.as_ref() else { return Vec::new() };
        let n = r.nodes.len();
        // (where along the curve each point lies)
        let mut first = vec![c.len; n + 1];
        for s in c.s.iter().rev() {
            first[s.node.min(n)] = s.s;
        }
        let mut out: Vec<Floor> = Vec::new();
        let mut last = f32::NEG_INFINITY;
        for s in &c.s {
            let k = s.node;
            if s.s - last < 4.0 || k >= n || (!r.closed && k + 1 >= n) || super::spans::is(r, k, "tunnel") && super::spans::is(r, k + 1, "tunnel") {
                continue;
            }
            last = s.s;
            let half = s.width * 0.5;
            let bridge = super::spans::is(r, k, "bridge") && super::spans::is(r, k + 1, "bridge");
            let mut want = f32::NEG_INFINITY;
            for side in [-half, 0.0, half] {
                let p = s.pos + s.right * side;
                for q in w.near(p.x, p.z).filter(|q| brooks || !w.bodies[q.body].is_stream()) {
                    let (out, brook) = (-q.depth, w.bodies[q.body].is_stream());
                    let over = match (brook, bridge) {
                        (false, true) if out < 2.0 => 3.0,
                        (true, true) if out < 1.0 => 1.4,
                        // (the bank goes down to the water; farther off the
                        // land between is a dyke)
                        (false, _) if out < 20.0 => 0.9 - 0.5 * ((out - 3.0) / 10.0).clamp(0.0, 1.0),
                        (true, _) if out < 2.0 => 0.35,
                        _ => continue,
                    };
                    want = want.max(q.level + over);
                }
            }
            if want > f32::NEG_INFINITY {
                let t = ((s.s - first[k]) / (first[k + 1] - first[k]).max(0.1)).clamp(0.0, 1.0);
                out.push(Floor { a: var[k], b: var[(k + 1) % n], t, y: want, want, road: i, s: s.s });
            }
        }
        out
    }
}

/// A place of a road that must not lie lower than `want`: between its points
/// `a` and `b` (numbers of their heights), `t` of the way; `y` is what is
/// asked of the straight line between them.
struct Floor {
    a: usize,
    b: usize,
    t: f32,
    y: f32,
    want: f32,
    road: usize,
    s: f32,
}

/// How high the land runs along a road, at each of its points, without the
/// ups and downs the height map only has because it is coarse: a straight
/// line through the land `over` metres to both sides. Under a bridge and over
/// a tunnel the land says nothing.
fn trend(r: &Road, over: f32, level: &dyn Fn(Vec3) -> f32) -> Vec<f32> {
    let n = r.nodes.len();
    let (mut at, mut land): (Vec<f32>, Vec<(f32, f32)>) = (Vec::with_capacity(n), Vec::new());
    let mut s = 0.0;
    for k in 0..n {
        at.push(s);
        if k + 1 == n && !r.closed {
            land.push((s, level(r.nodes[k].pos)));
            break;
        }
        let (a, b) = (&r.nodes[k], &r.nodes[(k + 1) % n]);
        let d = Vec2::new(a.pos.x - b.pos.x, a.pos.z - b.pos.z).length();
        let off = |w: &str| a.x.contains_key(w) && b.x.contains_key(w);
        if !off("bridge") && !off("tunnel") {
            let m = (d / 10.0).ceil().max(1.0) as usize;
            land.extend((0..m).map(|i| { let t = i as f32 / m as f32; (s + d * t, level(a.pos.lerp(b.pos, t))) }));
        }
        s += d;
    }
    if land.is_empty() {
        return r.nodes.iter().map(|n| level(n.pos)).collect();
    }
    let round = r.closed.then_some(s);
    at.iter().enumerate().map(|(k, &a)| {
        let mut reach = over;
        loop {
            let (mut w, mut x, mut y, mut xx, mut xy) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
            for &(q, h) in &land {
                let mut d = q - a;
                if let Some(l) = round {
                    d -= (d / l).round() * l;
                }
                let u = (d / reach).abs();
                if u < 1.0 {
                    let (c, d, h) = ((1.0 - (u * u * u) as f64).powi(3), d as f64, h as f64);
                    w += c;
                    x += c * d;
                    y += c * h;
                    xx += c * d * d;
                    xy += c * d * h;
                }
            }
            // (in the middle of a long tunnel: from further away)
            if w < 2.0 && reach < 5000.0 && land.len() > 3 {
                reach *= 2.0;
                continue;
            }
            let den = w * xx - x * x;
            break if w < 1e-6 { level(r.nodes[k].pos) } else if den > w * w { ((y * xx - x * xy) / den) as f32 } else { (y / w) as f32 };
        }
    }).collect()
}

/// The finished roads as points close together, with the room each needs.
struct Streets(HashMap<(i32, i32), Vec<(Vec3, f32)>>);

impl Streets {
    const CELL: f32 = 24.0;

    fn of(w: &super::world::World) -> Streets {
        let mut l: HashMap<(i32, i32), Vec<(Vec3, f32)>> = HashMap::new();
        for (r, c) in w.roads.iter().zip(&w.curves) {
            for q in c.s.windows(2) {
                let n = (q[0].pos.distance(q[1].pos) / 1.5).ceil().max(1.0) as usize;
                let beside = [-1.0, 1.0].map(|side| if super::roads::edge_at(r, q[0].node, side) == "pavement" { super::osm::PAVEMENT - 0.1 } else { 0.3 });
                for p in (0..n).map(|i| q[0].pos.lerp(q[1].pos, i as f32 / n as f32)) {
                    l.entry(Self::cell(Vec2::new(p.x, p.z))).or_default().push((p, q[0].width.max(q[1].width) * 0.5 + beside[0].max(beside[1])));
                }
            }
        }
        Streets(l)
    }

    fn cell(p: Vec2) -> (i32, i32) {
        ((p.x / Self::CELL).floor() as i32, (p.y / Self::CELL).floor() as i32)
    }

    /// The way a house has to go to be off the road that it stands on most.
    fn push(&self, c: Vec2, half: Vec2, yaw: f32, y: f32, top: f32) -> Option<Vec2> {
        // (its own right and front, seen from above)
        let (fx, fz) = (Vec2::new(yaw.cos(), -yaw.sin()), Vec2::new(yaw.sin(), yaw.cos()));
        let reach = half.length() + 20.0;
        let (a, b) = (Self::cell(c - reach), Self::cell(c + reach));
        let mut worst: Option<(f32, Vec2)> = None;
        for (p, need) in (a.0..=b.0).flat_map(|i| (a.1..=b.1).map(move |j| (i, j))).filter_map(|k| self.0.get(&k)).flatten() {
            // (a tunnel under it, a bridge over it)
            if p.y < y - 4.5 || p.y > top + 1.0 {
                continue;
            }
            let d = Vec2::new(p.x, p.z) - c;
            let q = Vec2::new(d.dot(fx), d.dot(fz));
            let out = q.abs() - half;
            let (deep, way) = if out.max_element() > 0.0 {
                let e = out.max(Vec2::ZERO);
                (need - e.length(), -(e * q.signum()) / e.length().max(1e-4))
            } else if out.x > out.y {
                (need - out.x, Vec2::new(-q.x.signum(), 0.0))
            } else {
                (need - out.y, Vec2::new(0.0, -q.y.signum()))
            };
            if deep > 0.02 && worst.is_none_or(|w| deep > w.0) {
                worst = Some((deep, (fx * way.x + fz * way.y) * deep));
            }
        }
        worst.map(|w| w.1)
    }

    /// The house where no road is: moved a step, a little smaller, or not at
    /// all.
    fn make_room(&self, mut o: Object, lib: &super::library::Library, ground: &dyn Fn(Vec3) -> f32) -> Option<Object> {
        let Some((_, a)) = lib.get(o.s("asset")) else { return Some(o) };
        // (what a car runs into: a roof may hang over the pavement)
        let (lo, hi) = a.hits.iter().fold((Vec3::MAX, Vec3::MIN), |b, h| (b.0.min(h.0), b.1.max(h.1)));
        let (lo, hi) = if a.hits.is_empty() { (a.lo, a.hi) } else { (lo, hi) };
        let (size, yaw, y) = (o.size(), o.yaw.to_radians(), ground(o.pos));
        let turn = |q: Vec2| Vec2::new(q.x * yaw.cos() + q.y * yaw.sin(), q.y * yaw.cos() - q.x * yaw.sin());
        for k in [1.0f32, 0.9, 0.8, 0.7] {
            let (lo, hi) = (lo * size * k, hi * size * k);
            let (mid, half) = (turn(Vec2::new(lo.x + hi.x, lo.z + hi.z) * 0.5), Vec2::new(hi.x - lo.x, hi.z - lo.z) * 0.5);
            let (from, mut at) = (Vec2::new(o.pos.x, o.pos.z), Vec2::new(o.pos.x, o.pos.z));
            for _ in 0..8 {
                let Some(d) = self.push(at + mid, half, yaw, y, y + hi.y) else {
                    o.pos = Vec3::new((at.x * 100.0).round() / 100.0, o.pos.y, (at.y * 100.0).round() / 100.0);
                    if k < 1.0 {
                        // (as high as before)
                        let w = o.v("stretch").unwrap_or(Vec3::ONE) * Vec3::new(k, 1.0, k);
                        o.set("stretch", json!([num((w.x * 100.0).floor() / 100.0), num(w.y), num((w.z * 100.0).floor() / 100.0)]));
                    }
                    return Some(o);
                };
                at += d * 1.02;
                // (farther, and it stands in the house behind)
                if at.distance(from) > 2.0 {
                    break;
                }
            }
        }
        None
    }
}

/// Paints an area with a kind of ground.
fn fill(t: &mut Terrain, kind: u8, p: &[Vec3]) {
    let kind = kind.min(KINDS.len() as u8 - 1);
    let (lo, hi) = p.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), q| (a.min(Vec2::new(q.x, q.z)), b.max(Vec2::new(q.x, q.z))));
    // the pieces of each row that lie inside
    let mut rows: HashMap<usize, Vec<f32>> = HashMap::new();
    let (z0, cell) = (t.z0, t.cell);
    t.edit(lo, hi, |q, i, j, _, k| {
        let _ = i;
        let cuts = rows.entry(j).or_insert_with(|| {
            let z = z0 + j as f32 * cell;
            let mut v: Vec<f32> = (0..p.len()).filter_map(|a| {
                let (a, b) = (p[a], p[(a + 1) % p.len()]);
                ((a.z > z) != (b.z > z)).then(|| a.x + (b.x - a.x) * (z - a.z) / (b.z - a.z))
            }).collect();
            v.sort_by(f32::total_cmp);
            v
        });
        // (a meadow on a cliff is a cliff)
        if cuts.partition_point(|x| *x < q.x) % 2 == 1 && !(kind == 0 && *k == 5) {
            *k = kind;
        }
    });
}

// -------------------------------------------------------------- the box --

/// A file being brought in: read on a thread, then asked about.
pub enum Bring {
    Reading(PathBuf, std::thread::JoinHandle<Result<Read, String>>),
    Land(PathBuf, Arc<Heights>, Fit, Vec<[f32; 3]>, Option<(usize, usize)>),
    Roads(PathBuf, Arc<Osm>, Take, (usize, usize, usize)),
    /// a raw file without a usual size
    Size(PathBuf, usize, usize, String),
}

pub enum Read {
    Land(Heights, Vec<[f32; 3]>, Option<(usize, usize)>),
    Roads(Osm),
}

/// Points a side of the small picture of a height map.
const THUMB: usize = 72;

/// The land from above with the light from the north west.
fn thumb(h: &Heights) -> Vec<[f32; 3]> {
    let (lo, hi) = h.range();
    let at = |i: f64, j: f64| h.at(i / THUMB as f64 * (h.w - 1) as f64, j / THUMB as f64 * (h.h - 1) as f64);
    (0..THUMB * THUMB).map(|k| {
        let (i, j) = ((k % THUMB) as f64 + 0.5, (k / THUMB) as f64 + 0.5);
        let Some(v) = at(i, j) else { return [0.02, 0.05, 0.12] };
        let u = (v - lo) / (hi - lo).max(1e-6);
        let d = (at(i + 0.5, j + 0.5).unwrap_or(v) - at(i - 0.5, j - 0.5).unwrap_or(v)) / (hi - lo).max(1e-6);
        let s = (1.0 + d * 9.0).clamp(0.35, 1.7);
        [(0.10 + 0.45 * u) * s, (0.20 + 0.33 * u) * s, (0.08 + 0.36 * u * u) * s]
    }).collect()
}

fn load(p: &Path, size: Option<(usize, usize)>) -> Result<Read, String> {
    if land::is_land(p) {
        let h = land::read(p, size)?;
        let t = thumb(&h);
        return Ok(Read::Land(h, t, size));
    }
    match p.extension().map(|e| e.to_string_lossy().to_lowercase()).unwrap_or_default().as_str() {
        "osm" | "xml" => {
            if std::fs::metadata(p).map_or(0, |m| m.len()) > 1 << 30 {
                return Err("The file is larger than 1 GB: export a smaller area".into());
            }
            Ok(Read::Roads(osm::read(&std::fs::read(p).map_err(|e| format!("{} cannot be read: {e}", p.display()))?)?))
        }
        "pbf" => Err("A .pbf file cannot be read: use the Export page of OpenStreetMap, it gives an .osm file".into()),
        _ => Err("That is neither a height map (.png .tif .asc .hgt .r16 .raw) nor an .osm file".into()),
    }
}

impl Editor {
    /// Starts reading a file that was picked or dropped on the window.
    pub fn bring_file(&mut self, p: PathBuf) {
        if p.extension().is_some_and(|e| e.eq_ignore_ascii_case(super::packed::EXT)) {
            return self.coming_file(p);
        }
        if self.c.s.base_track().is_some() {
            return self.c.warn("Land and roads from a file need a new map: this one is based on a track");
        }
        if let Need::Size(w, h) = land::need(&p) {
            if w * h == 0 || w != h {
                self.bring = Some(Bring::Size(p, w, h, String::new()));
                return;
            }
        }
        self.bring_read(p, None);
    }

    fn bring_read(&mut self, p: PathBuf, size: Option<(usize, usize)>) {
        let q = p.clone();
        self.bring = Some(Bring::Reading(p, std::thread::spawn(move || load(&q, size))));
        self.wake();
    }

    /// The system's own window to pick a file, beside this one.
    pub fn bring_pick(&mut self) {
        if self.picking.is_none() {
            self.picking = Some(std::thread::spawn(pick_file));
        }
        self.wake();
    }

    /// Whether something is still being read or picked.
    pub fn bring_step(&mut self) {
        if self.picking.as_ref().is_some_and(|j| j.is_finished()) {
            if let Ok(Some(p)) = self.picking.take().unwrap().join() {
                self.bring_file(p);
            }
        }
        if let Some(Bring::Reading(..)) = &self.bring {
            self.wake();
            if matches!(&self.bring, Some(Bring::Reading(_, j)) if j.is_finished()) {
                let Some(Bring::Reading(p, j)) = self.bring.take() else { return };
                self.bring = match j.join().unwrap_or_else(|_| Err("The file could not be understood".into())) {
                    Ok(Read::Land(h, thumb, size)) => Some(Bring::Land(p, Arc::new(h.clone()), Fit::of(&h), thumb, size)),
                    Ok(Read::Roads(o)) => {
                        let c = self.c.origin().or_else(|| o.centre()).unwrap_or(LatLon { lat: 0.0, lon: 0.0 });
                        let known = self.c.s.meta.get("origin").is_some_and(|v| v.get("height").is_some());
                        let half = self.c.s.terrain.as_ref().map_or(1000.0, |t| t.size().min_element() * 0.5);
                        let far = o.reach(c);
                        let mut take = Take { reach: if known { half } else { far.clamp(300.0, 2000.0) }, ..Take::default() };
                        take.reach = (take.reach / 50.0).round() * 50.0;
                        let n = o.count(c, &take);
                        Some(Bring::Roads(p, Arc::new(o), take, n))
                    }
                    Err(e) => {
                        self.c.warn(e);
                        None
                    }
                };
            }
        }
    }

    /// Does what the box asks for.
    pub fn bring_go(&mut self) {
        let said = match self.bring.take() {
            Some(Bring::Land(_, h, f, ..)) => self.c.bring_land(&h, &f),
            Some(Bring::Roads(_, o, t, _)) => self.c.bring_osm(&o, &t),
            o => {
                self.bring = o;
                return;
            }
        };
        match said {
            Ok(m) => self.c.say(m),
            Err(e) => return self.c.warn(e),
        }
        // and there it is
        let (eye, at) = if self.c.s.roads.is_empty() {
            // the whole of the land, from a side
            let side = self.c.s.terrain.as_ref().map_or(1000.0, |t| t.size().x);
            let at = self.c.world.drop(Vec3::new(0.0, 1.0e5, 0.0));
            (at + Vec3::new(0.0, side * 0.32, side * 0.62), at)
        } else {
            super::templates::postcard(&self.c)
        };
        self.cam.top = None;
        self.cam.go(eye, at);
        self.wake();
    }

    pub fn bring_box(&mut self, hud: &mut Hud, dt: f32) {
        let Some(mut b) = self.bring.take() else { return };
        let s = super::ui::scale(self.size);
        let (w, h) = (self.size.0 as f32, self.size.1 as f32);
        let mut keep = std::mem::take(&mut self.keep);
        let inp = self.inp.clone();
        let mut g = Gui { h: hud, i: &inp, k: &mut keep, s, w, hh: h, dt, panels: Vec::new(), blocked: false };
        g.rect([0.0, 0.0, w, h], [0.0, 0.0, 0.0, 0.45]);
        let tall = match &b { Bring::Land(..) => 430.0, Bring::Roads(..) => 360.0, _ => 190.0 };
        let r = [(w - 620.0 * s) * 0.5, (h - tall * s) * 0.42, 620.0 * s, tall * s];
        g.panel(r, 10.0);
        let (x, fw) = (r[0] + 24.0 * s, 300.0 * s);
        let mut y = r[1] + 18.0 * s;
        let name = |p: &Path| p.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        let (mut go, mut stop, mut again) = (false, false, None);
        let row = |y: f32| [x, y, fw, 26.0 * s];
        match &mut b {
            Bring::Reading(p, _) => {
                g.text("Reading...", x, y, 17.0, Weight::Semibold, t::fg(1.0));
                g.line(&name(p), [x, y + 30.0 * s, r[2] - 48.0 * s, 20.0 * s], 13.0, Weight::Regular, t::label(1.0));
            }
            Bring::Size(p, a, c, bad) => {
                g.text("How large is this height map?", x, y, 17.0, Weight::Semibold, t::fg(1.0));
                y += 30.0 * s;
                g.line(&format!("{} does not say how many heights a row has", name(p)), [x, y, r[2] - 48.0 * s, 20.0 * s], 13.0, Weight::Regular, t::label(1.0));
                y += 30.0 * s;
                if let Some((v, _)) = g.number(row(y), "raw_w", "In a row", *a as f32, 2.0, 20000.0, 1.0, "") { *a = v as usize; }
                y += 31.0 * s;
                if let Some((v, _)) = g.number(row(y), "raw_h", "Rows", *c as f32, 2.0, 20000.0, 1.0, "") { *c = v as usize; }
                g.line(bad, [x + fw + 14.0 * s, y, 240.0 * s, 26.0 * s], 12.0, Weight::Regular, t::red(1.0));
            }
            Bring::Land(p, h, f, pic, size) => {
                g.text("Bring in the land", x, y, 17.0, Weight::Semibold, t::fg(1.0));
                y += 27.0 * s;
                let known = h.size();
                let mut info = format!("{}: {} x {} heights", name(p), h.w, h.h);
                if let Some(q) = known {
                    info += &format!(", {:.1} x {:.1} km", q.0 / 1000.0, q.1 / 1000.0);
                }
                if let Some(c) = h.centre() {
                    info += &format!(", at {:.3}, {:.3}", c.lat, c.lon);
                }
                g.line(&info, [x, y, r[2] - 48.0 * s, 20.0 * s], 12.5, Weight::Regular, t::label(1.0));
                y += 34.0 * s;
                let top = y;
                if let Some((v, _)) = g.number(row(y), "l_side", "The map, a side", f.side, 256.0, 8192.0, 64.0, "m") { f.side = (v / 64.0).round() * 64.0; }
                y += 31.0 * s;
                if known.is_none() {
                    if let Some((v, _)) = g.number(row(y), "l_across", "The file is across", f.across, 64.0, 200_000.0, 50.0, "m") { f.across = v; }
                    y += 31.0 * s;
                }
                if h.metres {
                    let (lo, hi) = h.range();
                    g.line(&format!("Heights from {lo:.0} to {hi:.0} m"), row(y), 12.5, Weight::Regular, t::label(1.0));
                    y += 27.0 * s;
                    if let Some((v, _)) = g.number(row(y), "l_steep", "Heights times", f.steep, 0.1, 5.0, 0.05, "x") { f.steep = v; }
                    y += 31.0 * s;
                } else {
                    if let Some((v, _)) = g.number(row(y), "l_low", "Black is at", f.low, -500.0, 9000.0, 1.0, "m") { f.low = v; }
                    y += 31.0 * s;
                    if let Some((v, _)) = g.number(row(y), "l_high", "White is at", f.high, -500.0, 9000.0, 1.0, "m") { f.high = v; }
                    y += 31.0 * s;
                }
                if h.centre().is_none() {
                    g.line("Turned", row(y), 12.5, Weight::Regular, t::label(1.0));
                    if let Some(k) = g.choice([x + 104.0 * s, y, fw - 104.0 * s, 26.0 * s], &["0", "90", "180", "270"], Some(f.turn as usize)) { f.turn = k as u8; }
                    y += 34.0 * s;
                }
                if let Some(v) = g.slider([x, y, fw, 36.0 * s], "l_smooth", "Smooth", f.smooth, 0.0, 1.0, &format!("{:.0} %", f.smooth * 100.0)) { f.smooth = v; }
                y += 44.0 * s;
                if let Some((q, _)) = size {
                    if g.button([x, y, 170.0 * s, 26.0 * s], &format!("{q} in a row is wrong"), None, false) {
                        again = Some(Bring::Size(p.clone(), h.w, h.h, String::new()));
                    }
                }
                // the picture: the square that becomes the map, moved by a click
                let side = 236.0 * s;
                let (pw, ph) = if h.w >= h.h { (side, side * h.h as f32 / h.w as f32) } else { (side * h.w as f32 / h.h as f32, side) };
                let q = [r[0] + r[2] - 24.0 * s - pw, top, pw, ph];
                let (cw, ch) = (pw / THUMB as f32, ph / THUMB as f32);
                for (k, c) in pic.iter().enumerate() {
                    g.rect([q[0] + (k % THUMB) as f32 * cw, q[1] + (k / THUMB) as f32 * ch, cw + 0.6, ch + 0.6], [c[0], c[1], c[2], 1.0]);
                }
                let (mw, mh) = known.map_or((f.across, f.across * (h.h - 1) as f32 / (h.w - 1) as f32), |k| (k.0 as f32, k.1 as f32));
                let fixed = self.c.origin().filter(|_| h.centre().is_some() && !self.c.s.roads.is_empty());
                if let (Some(o), Some(c)) = (fixed, h.centre()) {
                    let (e, n) = local(o, c);
                    (f.east, f.south) = (e as f32, -n as f32);
                }
                let (hx, hy) = (f.side / mw * pw * 0.5, f.side / mh * ph * 0.5);
                let m = [q[0] + pw * (0.5 + f.east / mw), q[1] + ph * (0.5 + f.south / mh)];
                let clip = |v: f32, a: f32, b: f32| v.clamp(a, b);
                let (x0, x1) = (clip(m[0] - hx, q[0], q[0] + pw), clip(m[0] + hx, q[0], q[0] + pw));
                let (y0, y1) = (clip(m[1] - hy, q[1], q[1] + ph), clip(m[1] + hy, q[1], q[1] + ph));
                let b = 2.0 * s;
                for e in [[x0, y0, x1 - x0, b], [x0, y1 - b, x1 - x0, b], [x0, y0, b, y1 - y0], [x1 - b, y0, b, y1 - y0]] {
                    g.rect(e, [1.0, 0.75, 0.1, 1.0]);
                }
                if fixed.is_none() && f.turn == 0 && g.over(q) && g.i.left {
                    (f.east, f.south) = (((g.i.m[0] - q[0]) / pw - 0.5) * mw, ((g.i.m[1] - q[1]) / ph - 0.5) * mh);
                }
                g.wrap(if fixed.is_some() { "The map's roads say where it is." } else { "North is up. Click where the middle of the map is." }, q[0], q[1] + ph + 6.0 * s, pw.max(180.0 * s), 11.5, t::dim(1.0));
            }
            Bring::Roads(p, o, take, n) => {
                g.text("Bring in roads", x, y, 17.0, Weight::Semibold, t::fg(1.0));
                y += 27.0 * s;
                let c = self.c.origin().or_else(|| o.centre()).unwrap_or(LatLon { lat: 0.0, lon: 0.0 });
                g.line(&format!("{}, round {:.4}, {:.4}", name(p), c.lat, c.lon), [x, y, r[2] - 48.0 * s, 20.0 * s], 12.5, Weight::Regular, t::label(1.0));
                y += 34.0 * s;
                let was = *take;
                if let Some(k) = g.choice([x, y, r[2] - 48.0 * s, 28.0 * s], &["Main roads", "All roads", "And yards and field tracks"], Some(take.roads as usize)) { take.roads = k as u8; }
                y += 38.0 * s;
                if let Some((v, _)) = g.number(row(y), "o_reach", "From the middle", take.reach, 200.0, 4000.0, 50.0, "m") { take.reach = v; }
                y += 34.0 * s;
                if let Some(v) = g.switch(row(y), "Houses", take.houses) { take.houses = v; }
                y += 30.0 * s;
                if let Some(v) = g.switch(row(y), "Woods", take.woods) { take.woods = v; }
                y += 30.0 * s;
                if let Some(v) = g.switch(row(y), "Lakes and rivers", take.water) { take.water = v; }
                y += 36.0 * s;
                if *take != was {
                    *n = o.count(c, take);
                }
                let mut said = format!("{} pieces of road", n.0);
                if take.houses { said += &format!(", {} houses", n.1); }
                if take.woods { said += &format!(", {} woods", n.2); }
                g.line(&said, [x, y, r[2] - 48.0 * s, 20.0 * s], 13.0, Weight::Semibold, if n.0 > 0 { t::fg(1.0) } else { t::red(1.0) });
                let tip = if self.c.s.meta.get("origin").is_some_and(|v| v.get("height").is_some()) { "They are laid over the land you brought in." } else { "Real hills? Bring in the land first: the roads are then laid over it." };
                g.wrap(tip, x + fw + 20.0 * s, r[1] + 122.0 * s, 230.0 * s, 12.0, t::dim(1.0));
            }
        }
        let by = r[1] + r[3] - 50.0 * s;
        let ready = !matches!(b, Bring::Reading(..));
        let mut bx = x;
        if ready {
            let what = if matches!(b, Bring::Size(..)) { "Read it" } else { "Bring it in" };
            go = g.button([bx, by, 130.0 * s, 32.0 * s], what, None, true) || g.i.keys.contains(&winit::keyboard::KeyCode::Enter) && g.k.typing.is_none();
            bx += 138.0 * s;
        }
        stop |= g.button([bx, by, 100.0 * s, 32.0 * s], "Cancel", None, false) || g.i.keys.contains(&winit::keyboard::KeyCode::Escape) && g.k.typing.is_none();
        self.keep = keep;
        self.t.over_ui = true;
        if stop {
            return;
        }
        self.bring = Some(again.unwrap_or(b));
        if go {
            if let Some(Bring::Size(p, a, c, _)) = &self.bring {
                let (p, a, c) = (p.clone(), *a, *c);
                self.bring_read(p, Some((a, c)));
            } else {
                self.bring_go();
            }
        }
    }
}

fn pick_file() -> Option<PathBuf> {
    file_window("Bring in land or roads", "Land and roads\0*.png;*.tif;*.tiff;*.asc;*.hgt;*.r16;*.raw;*.r32;*.osm\0All files\0*.*\0\0", None)
}

/// Asks where to put a file, and under which name.
pub fn save_as(name: &str, ext: &str) -> Option<PathBuf> {
    file_window("Where to put it", &format!("*.{ext}\0*.{ext}\0\0"), Some((name, ext)))
}

/// Windows' own window for a file: one that is there, or one to `save`.
#[cfg(windows)]
fn file_window(title: &str, filter: &str, save: Option<(&str, &str)>) -> Option<PathBuf> {
    use std::os::windows::ffi::OsStringExt;
    #[repr(C)]
    struct Ofn {
        size: u32,
        owner: isize,
        instance: isize,
        filter: *const u16,
        custom: *mut u16,
        custom_len: u32,
        filter_index: u32,
        file: *mut u16,
        file_len: u32,
        title_file: *mut u16,
        title_len: u32,
        dir: *const u16,
        title: *const u16,
        flags: u32,
        offset: u16,
        ext: u16,
        def_ext: *const u16,
        data: isize,
        hook: isize,
        template: *const u16,
        reserved: *mut u8,
        reserved2: u32,
        flags_ex: u32,
    }
    #[link(name = "comdlg32")]
    extern "system" {
        fn GetOpenFileNameW(o: *mut Ofn) -> i32;
        fn GetSaveFileNameW(o: *mut Ofn) -> i32;
    }
    #[link(name = "ole32")]
    extern "system" {
        fn CoInitializeEx(r: *mut u8, how: u32) -> i32;
        fn CoUninitialize();
    }
    #[link(name = "user32")]
    extern "system" {
        fn GetForegroundWindow() -> isize;
    }
    let wide = |s: &str| s.encode_utf16().collect::<Vec<u16>>();
    let filter = wide(filter);
    let title = wide(&format!("{title}\0"));
    let mut name = vec![0u16; 4096];
    let ext = save.map(|s| wide(&format!("{}\0", s.1)));
    if let Some((n, _)) = save {
        wide(n).iter().take(200).enumerate().for_each(|(i, c)| name[i] = *c);
    }
    // SAFETY: every pointer is to a buffer that outlives the call, `size` is
    // the struct's own, and the thread is this function's alone.
    let ok = unsafe {
        let com = CoInitializeEx(std::ptr::null_mut(), 2);
        let mut o: Ofn = std::mem::zeroed();
        o.size = std::mem::size_of::<Ofn>() as u32;
        o.owner = GetForegroundWindow();
        o.filter = filter.as_ptr();
        o.filter_index = 1;
        o.file = name.as_mut_ptr();
        o.file_len = name.len() as u32;
        o.title = title.as_ptr();
        // explorer style, the file has to be there, the folder of the
        // process stays, no "read only" box
        o.flags = 0x80000 | 0x800 | 0x8 | 0x4 | if save.is_some() { 0x2 } else { 0x1000 };
        o.def_ext = ext.as_ref().map_or(std::ptr::null(), |e| e.as_ptr());
        // (saving: a file of that name is asked about first)
        let ok = if save.is_some() { GetSaveFileNameW(&mut o) } else { GetOpenFileNameW(&mut o) } != 0;
        if com >= 0 {
            CoUninitialize();
        }
        ok
    };
    let n = name.iter().position(|c| *c == 0)?;
    (ok && n > 0).then(|| PathBuf::from(std::ffi::OsString::from_wide(&name[..n])))
}

#[cfg(not(windows))]
fn file_window(_: &str, _: &str, _: Option<(&str, &str)>) -> Option<PathBuf> {
    None
}

#[cfg(test)]
mod tests {
    use super::super::land::{tests::{hill, make_tiff}, to_utm};
    use super::super::osm::tests::town;
    use super::super::{project, script::run_all, templates};
    use super::*;

    /// 4 km of hills in zone 32, 25 m a point, as a GeoTIFF round `c`.
    pub fn land_file(c: LatLon) -> Vec<u8> {
        let (x, y) = to_utm(c, 32, false);
        let n = 161usize;
        let f = |i: usize, j: usize| 300.0 + hill(i as f64 / 160.0, j as f64 / 160.0) + 6.0 * (i as f64 * 0.35).sin() * (j as f64 * 0.31).cos();
        make_tiff(n, n, f, true, 8, 3, 32, Some(("utm", 32632, [x - 2012.5, y + 2012.5, 25.0, 25.0])))
    }

    #[test]
    fn land_and_roads_of_one_place_fit_together() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let d = project::tmp("bring");
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("hills.tif"), land_file(c)).unwrap();
        std::fs::write(d.join("town.osm"), town(c)).unwrap();
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        let before = m.s.to_json();
        run_all(&mut m, &format!("land {} side 2560 smooth 0\nosm {} reach 1200", d.join("hills.tif").display(), d.join("town.osm").display())).unwrap();
        let o = m.origin().unwrap();
        assert!((o.lat - c.lat).abs() < 1e-5 && (o.lon - c.lon).abs() < 1e-5, "{o:?}");
        assert_eq!(m.s.roads.len(), 5);
        let t = m.s.terrain.clone().unwrap();
        // level 0 is the land at the middle of the map
        assert!(t.sample(0.0, 0.0).unwrap().0.abs() < 1.0);
        for r in m.s.roads.iter() {
            let n = r.nodes.len();
            for w in r.nodes.windows(2) {
                let d = Vec2::new(w[0].pos.x - w[1].pos.x, w[0].pos.z - w[1].pos.z).length();
                assert!((w[0].pos.y - w[1].pos.y).abs() < d * STEEP + 0.05, "{} is too steep", r.name);
            }
            if !r.nodes.iter().any(|n| n.x.contains_key("bridge")) {
                let off = r.nodes.iter().map(|n| (n.pos.y - t.sample(n.pos.x, n.pos.z).unwrap().0).abs()).fold(0.0f32, f32::max);
                assert!(off < 7.0, "{} is {off} m off the land with {n} points", r.name);
            }
        }
        // where they meet they are as high as each other
        for j in m.s.junctions.iter() {
            for (id, e) in &j.ends {
                let r = m.s.road(id).unwrap();
                let k = match e.as_str() { Some("start") => 0, Some("end") => r.nodes.len() - 1, _ => super::super::ops::node_no(e).unwrap() };
                assert!(r.nodes[k].pos.distance(j.pos) < 0.05, "{id} {e} {:?} {:?}", r.nodes[k].pos, j.pos);
            }
        }
        // the bridge goes over the main road
        let i = m.s.roads.iter().position(|r| r.nodes[0].x.contains_key("bridge")).unwrap();
        let k = m.s.roads.iter().position(|r| r.name.starts_with("High")).unwrap();
        let (a, b) = (&m.world.curves[i], &m.world.curves[k]);
        let gap = a.s.iter().flat_map(|p| b.s.iter().map(move |q| (super::super::ops::flat(p.pos, q.pos), p.pos.y - q.pos.y))).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
        assert!(gap.0 < 2.0 && gap.1 > 5.0 && gap.1 < 9.0, "{gap:?}");
        assert_eq!(m.s.terrain.as_ref().map(|t| t.sample(550.0, -300.0).unwrap().2), Some(8), "forest floor under the wood");
        assert!(m.s.meta_str("description").contains("OpenStreetMap"));
        m.save().unwrap();
        run_all(&mut m, "expect_saved\nundo 2").unwrap();
        assert_eq!(m.s.to_json(), before);
        // the other way round: roads first, then the land under them
        run_all(&mut m, &format!("osm {} reach 1200\nland {} side 2560 smooth 0", d.join("town.osm").display(), d.join("hills.tif").display())).unwrap();
        let o = m.origin().unwrap();
        let q = m.s.road(&m.s.roads[0].id).unwrap().nodes[0].pos;
        assert!((m.s.terrain.as_ref().unwrap().sample(q.x, q.z).unwrap().0 - q.y).abs() < 7.0, "{o:?}");
        assert!(m.s.junctions.iter().all(|j| j.ends.len() >= 2));
        // and land from elsewhere is not taken
        std::fs::write(d.join("far.tif"), land_file(LatLon { lat: 51.0, lon: 7.5 })).unwrap();
        assert!(run_all(&mut m, &format!("land {}", d.join("far.tif").display())).unwrap_err().contains("somewhere else"));
        std::fs::remove_dir_all(&d).unwrap();
    }

    /// A slope of 6 % whose heights were measured every 30 m, each a few
    /// metres off: the road goes down it, and not up and down.
    #[test]
    fn a_coarse_height_map_makes_no_hills_of_a_road() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let d = project::tmp("coarse");
        std::fs::create_dir_all(&d).unwrap();
        let (x, y) = to_utm(c, 32, false);
        let off = |i: usize, j: usize| ((i * 7919 + j * 104_729) % 97) as f64 / 97.0 * 8.0 - 4.0;
        let f = |i: usize, j: usize| 400.0 - i as f64 * 30.0 * 0.06 + off(i, j);
        std::fs::write(d.join("land.tif"), make_tiff(101, 101, f, true, 1, 1, 0, Some(("utm", 32632, [x - 1515.0, y + 1515.0, 30.0, 30.0])))).unwrap();
        let node = |id: i64, e: f64, n: f64| { let p = super::super::land::earth(e, n, c); format!("<node id=\"{id}\" lat=\"{}\" lon=\"{}\"/>", p.lat, p.lon) };
        let mut o = String::from("<osm version=\"0.6\">");
        for k in 0..21 {
            o += &node(k + 1, k as f64 * 100.0 - 1000.0, if k % 2 == 0 { 20.0 } else { -20.0 });
        }
        o += &format!("<way id=\"1\">{}<tag k=\"highway\" v=\"secondary\"/><tag k=\"name\" v=\"Slope Road\"/></way></osm>", (1..=21).map(|k| format!("<nd ref=\"{k}\"/>")).collect::<String>());
        std::fs::write(d.join("roads.osm"), o).unwrap();
        let climb = |grain: f32| {
            let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
            run_all(&mut m, &format!("land {} side 2560 smooth 0 grain {grain}\nosm {} reach 1200", d.join("land.tif").display(), d.join("roads.osm").display())).unwrap();
            let y: Vec<f32> = m.s.roads[0].nodes.iter().map(|n| n.pos.y).collect();
            (y.windows(2).map(|w| (w[1] - w[0]).max(0.0)).sum::<f32>().min(y.windows(2).map(|w| (w[0] - w[1]).max(0.0)).sum()), (y[0] - y[y.len() - 1]).abs())
        };
        let (up, all) = climb(30.0);
        assert!(up < 2.0 && (all - 120.0).abs() < 8.0, "{up} the wrong way, {all} in all");
        std::fs::remove_dir_all(&d).unwrap();
    }

    /// does a car turned by `yaw` look along `fwd`?
    fn ahead_of(yaw: f32, fwd: Vec3) -> bool {
        (super::super::project::yaw_of(fwd) - yaw).to_radians().cos() > 0.0
    }

    #[test]
    fn nobody_starts_before_a_dead_end() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let d = project::tmp("dead_end");
        std::fs::create_dir_all(&d).unwrap();
        let node = |id: i64, e: f64| { let p = super::super::land::earth(e, 0.0, c); format!("<node id=\"{id}\" lat=\"{}\" lon=\"{}\"/>", p.lat, p.lon) };
        for (way, oneway) in [([1, 2, 3], false), ([3, 2, 1], false), ([1, 2, 3], true)] {
            // (a road that ends 90 m after the middle of the map)
            let o = format!("<osm version=\"0.6\">{}{}{}<way id=\"1\">{}<tag k=\"highway\" v=\"secondary\"/><tag k=\"name\" v=\"Dead End\"/>{}</way></osm>", node(1, -900.0), node(2, -300.0), node(3, 90.0),
                way.map(|n| format!("<nd ref=\"{n}\"/>")).concat(), if oneway { "<tag k=\"oneway\" v=\"yes\"/>" } else { "" });
            std::fs::write(d.join("roads.osm"), o).unwrap();
            let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
            run_all(&mut m, &format!("osm {} reach 1200\nsettle DE", d.join("roads.osm").display())).unwrap();
            let places: Vec<_> = m.s.objects.iter().filter(|o| o.kind == "freeroam_place").collect();
            assert!(!places.is_empty(), "{way:?} {oneway}");
            for o in places {
                let v: Vec<f32> = o.x["spots"][0].as_array().unwrap().iter().map(|v| v.as_f64().unwrap() as f32).collect();
                let k = &m.world.curves[0];
                let (i, u, _) = k.nearest(Vec3::new(v[0], v[1], v[2])).unwrap();
                let at = k.lerp(i, u);
                let on = ahead_of(v[3], at.fwd);
                assert!(on || !oneway, "the wrong way on a one way road");
                assert!(if on { k.len - at.s } else { at.s } > 290.0, "{way:?}: {} of {}, {on}", at.s, k.len);
            }
        }
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_real_place_is_ready_to_drive() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let d = project::tmp("settle");
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("hills.tif"), land_file(c)).unwrap();
        // (a coast 9 km away, and where it says so one in the map)
        let shore = |r: &str| format!("<node id=\"901\" lat=\"50.41\" lon=\"6.94\"/><node id=\"902\" lat=\"50.41\" lon=\"6.95\"/><way id=\"900\">{r}<nd ref=\"901\"/><nd ref=\"902\"/><tag k=\"natural\" v=\"coastline\"/></way></osm>");
        std::fs::write(d.join("inland.osm"), town(c).replace("</osm>", &shore(""))).unwrap();
        std::fs::write(d.join("town.osm"), town(c).replace("</osm>", &shore("<nd ref=\"100\"/>"))).unwrap();
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        run_all(&mut m, &format!("land {} side 2560\nosm {} reach 1200", d.join("hills.tif").display(), d.join("inland.osm").display())).unwrap();
        assert!(!m.s.meta.contains_key("sea_level"));
        for (cc, side) in [("gb", "left"), ("DE", "right"), ("", "right")] {
            let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
            run_all(&mut m, &format!("land {} side 2560\nosm {} reach 1200\nsettle {cc}", d.join("hills.tif").display(), d.join("town.osm").display())).unwrap();
            assert_eq!(m.s.meta["traffic"]["side"], *side);
            // the sea lies as far under level 0 as the middle of the map over it
            let over = m.s.meta["origin"]["height"].as_f64().unwrap();
            assert_eq!(m.s.meta["sea_level"].as_f64(), Some(-over));
            let places: Vec<_> = m.s.objects.iter().filter(|o| o.kind == "freeroam_place").collect();
            assert!(!places.is_empty());
            let names: HashSet<&str> = places.iter().map(|o| o.s("name")).collect();
            assert_eq!(names.len(), places.len());
            for o in &places {
                let spots = o.x["spots"].as_array().unwrap();
                assert_eq!(spots.len(), 4);
                for q in spots {
                    let v: Vec<f32> = q.as_array().unwrap().iter().map(|v| v.as_f64().unwrap() as f32).collect();
                    let p = Vec3::new(v[0], v[1], v[2]);
                    // on a road, in its lane
                    let (s, off) = m.world.curves.iter().filter_map(|c| c.nearest(p).map(|(k, u, _)| { let s = c.lerp(k, u); (s, (p - s.pos).dot(s.right)) })).min_by(|a, b| { let d = |x: &(super::super::roads::Sample, f32)| x.1.abs() + 3.0 * (p.y - x.0.pos.y).abs(); d(a).total_cmp(&d(b)) }).unwrap();
                    let off = if ahead_of(v[3], s.fwd) { off } else { -off };
                    assert!(off.abs() < s.width * 0.3 && (p.y - s.pos.y).abs() < 0.3, "{off} of {}", s.width);
                    assert!(if side == "left" { off < 0.1 } else { off > -0.1 }, "{cc}: {off}");
                }
            }
            // doing it again adds nothing
            let n = m.s.objects.len();
            run_all(&mut m, "settle FR").unwrap();
            assert_eq!(m.s.objects.len(), n);
        }
        std::fs::remove_dir_all(&d).unwrap();
    }

    /// Houses drawn closer to a bend than its road is wide, and one across it.
    #[test]
    fn no_house_stands_on_a_road() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let d = project::tmp("plots");
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("hills.tif"), land_file(c)).unwrap();
        let mut more = String::new();
        for k in 0..60 {
            // (beside the main road, which is a gentle S)
            let e = -760.0 + 25.0 * k as f64;
            let n = 60.0 * ((e + 800.0) / 40.0 * 0.16).sin() + if k == 30 { 0.0 } else if k % 2 == 0 { 10.0 } else { -10.5 };
            let at: Vec<String> = [(-6.0, -5.0), (6.0, -5.0), (6.0, 5.0), (-6.0, 5.0)].iter().enumerate().map(|(i, q)| {
                let p = super::super::land::earth(e + q.0, n + q.1, c);
                format!("<node id=\"{}\" lat=\"{:.8}\" lon=\"{:.8}\"/>", 9000 + k * 4 + i, p.lat, p.lon)
            }).collect();
            let n = 9000 + k * 4;
            more += &format!("{}<way id=\"{}\"><nd ref=\"{n}\"/><nd ref=\"{}\"/><nd ref=\"{}\"/><nd ref=\"{}\"/><nd ref=\"{n}\"/><tag k=\"building\" v=\"house\"/></way>", at.concat(), 8000 + k, n + 1, n + 2, n + 3);
        }
        std::fs::write(d.join("town.osm"), town(c).replace("</osm>", &(more + "</osm>"))).unwrap();
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        run_all(&mut m, &format!("land {} side 2560\nosm {} reach 1200", d.join("hills.tif").display(), d.join("town.osm").display())).unwrap();
        let l: Vec<&Arc<Object>> = m.s.objects.iter().filter(|o| o.kind == "prop").collect();
        assert!(l.len() > 35, "only {} houses are left", l.len());
        for o in l {
            // none of its corners and sides is on a road
            let a = m.lib.get(o.s("asset")).unwrap().1;
            let (lo, hi) = a.hits.iter().fold((Vec3::MAX, Vec3::MIN), |b, h| (b.0.min(h.0), b.1.max(h.1)));
            let (lo, hi) = if a.hits.is_empty() { (a.lo, a.hi) } else { (lo, hi) };
            let place = super::super::library::place_sized(o.pos, o.yaw, 0.0, 0.0, o.size());
            for i in 0..=8 {
                for j in 0..=8 {
                    let p = place.transform_point3(Vec3::new(lo.x + (hi.x - lo.x) * i as f32 / 8.0, 0.0, lo.z + (hi.z - lo.z) * j as f32 / 8.0));
                    for r in m.world.curves.iter() {
                        let Some((k, u, _)) = r.nearest(p) else { continue };
                        let s = r.lerp(k, u);
                        assert!(Vec2::new(p.x - s.pos.x, p.z - s.pos.z).length() > s.width * 0.5 || (p.y - s.pos.y).abs() > 4.0, "{} at {} on a road", o.s("asset"), o.pos);
                    }
                }
            }
        }
        std::fs::remove_dir_all(&d).unwrap();
    }

    /// A city tunnel right under a street that runs along over it, and a
    /// second one a floor deeper that crosses both.
    #[test]
    fn a_tunnel_lies_under_the_streets() {
        let d = project::tmp("under");
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        m.s.terrain = Some(Terrain::flat(129, 129, 8.0, 0.0, 0));
        m.world.sync(&m.s);
        let line = |f: &dyn Fn(f32) -> (f32, f32)| (0..=8).map(|k| { let p = f(k as f32 * 50.0 - 200.0); format!("{:.1} {:.1}", p.0, p.1) }).collect::<Vec<_>>().join(" ");
        run_all(&mut m, &format!("road city {}\nroad two_lane {}\nroad two_lane {}", line(&|x| (x, 0.0)), line(&|x| (x, 104.0)), line(&|x| (405.0, x)))).unwrap();
        let id: Vec<String> = m.s.roads.iter().map(|r| r.id.clone()).collect();
        // (drawn apart, or the pen joins them)
        m.s.edit_road(&id[1], |r| r.nodes.iter_mut().for_each(|n| n.pos.z -= 100.0));
        m.s.edit_road(&id[2], |r| r.nodes.iter_mut().for_each(|n| n.pos.x -= 400.0));
        for (r, floor) in [(1, -1), (2, -2)] {
            m.s.edit_road(&id[r], |r| { let n = r.nodes.len(); r.nodes[1..n - 1].iter_mut().for_each(|n| {
                n.x.insert("tunnel".into(), json!(true));
                n.x.insert("floor".into(), json!(floor));
            }) });
        }
        m.lay_roads(&id.iter().cloned().collect());
        let y = |r: usize, x: f32, z: f32| { let c = &m.world.curves[r]; let (k, u, _) = c.nearest(Vec3::new(x, 0.0, z)).unwrap(); c.lerp(k, u).pos.y };
        // in the middle it has the room of a tunnel, its ends come up
        for x in [-50.0, 0.0, 50.0] {
            assert!(y(1, x, 4.0) < y(0, x, 0.0) - super::super::spans::ROOF - 0.5, "{x}: {} under {}", y(1, x, 4.0), y(0, x, 0.0));
        }
        assert!(y(2, 5.0, 4.0) < y(1, 5.0, 4.0) - super::super::spans::ROOF, "{} under {}", y(2, 5.0, 4.0), y(1, 5.0, 4.0));
        assert!(y(1, -200.0, 4.0).abs() < 3.5 && y(0, 0.0, 0.0).abs() < 0.3, "{} {}", y(1, -200.0, 4.0), y(0, 0.0, 0.0));
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn roads_in_the_open_lean_into_their_bends() {
        let d = project::tmp("lean");
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        // a quarter of a circle of 120 m, the same as a street
        let line = |x0: f32| (0..=8).map(|k| { let a = k as f32 / 8.0 * 1.5708; format!("{:.1} {:.1}", x0 + 120.0 * a.sin(), 120.0 * a.cos()) }).collect::<Vec<_>>().join(" ");
        run_all(&mut m, &format!("road two_lane {}\nroad city {}", line(-180.0), line(40.0))).unwrap();
        let (a, b) = (m.s.roads[0].id.clone(), m.s.roads[1].id.clone());
        m.s.edit_road(&a, |r| r.speed_kmh = 80.0);
        m.s.edit_road(&b, |r| r.speed_kmh = 50.0);
        m.lean_roads(&m.s.roads.iter().map(|r| r.id.clone()).collect());
        let (a, b) = (m.s.roads[0].clone(), m.s.roads[1].clone());
        assert!(a.nodes[0].bank == 0.0 && a.nodes[8].bank == 0.0 && b.nodes.iter().all(|n| n.bank == 0.0));
        let bend = m.world.curves[0].s.iter().map(|s| s.curv).sum::<f32>().signum();
        assert!(a.nodes[2..7].iter().all(|n| n.bank * -bend > 2.0 && n.bank.abs() < 3.3), "{:?}", a.nodes.iter().map(|n| n.bank).collect::<Vec<_>>());
        // the inner edge is the lower one
        let s = m.world.curves[0].at(m.world.curves[0].len * 0.5).unwrap();
        assert!(s.at(3.0 * s.curv.signum(), 0.0).y > s.at(-3.0 * s.curv.signum(), 0.0).y + 0.1);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn no_grass_comes_through_the_roads() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let d = project::tmp("poke");
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(d.join("hills.tif"), land_file(c)).unwrap();
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        run_all(&mut m, &format!("land {} side 2560 times 1.6 smooth 0", d.join("hills.tif").display())).unwrap();
        // crooked streets over the hills, all joined
        for k in 0..4 {
            let at = |i: usize| (i as f32 * 130.0 - 260.0, k as f32 * 130.0 - 200.0 + ((i * 7 + k * 5) % 5) as f32 * 11.0);
            let line = |f: &dyn Fn(usize) -> (f32, f32)| (0..5).map(|i| { let p = f(i); format!("{} {}", p.0, p.1) }).collect::<Vec<_>>().join(" ");
            run_all(&mut m, &format!("road city {}\nroad two_lane {}", line(&at), line(&|i| { let p = at(i); (p.1 + 7.0, p.0 + 3.0) }))).unwrap();
        }
        for i in 1..=8 {
            let _ = m.join_crossings(&format!("r{i}"));
        }
        let ids: HashSet<String> = m.s.roads.iter().map(|r| r.id.clone()).collect();
        m.lay_roads(&ids);
        assert!(m.s.junctions.len() >= 10, "{}", m.s.junctions.len());
        let (all, bad) = pokes(&m);
        assert!(bad.len() * 2000 < all, "{} of {all}: {:?}", bad.len(), &bad[..bad.len().min(6)]);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    #[ignore = "where the ground comes through the roads of EVOVIEW_POKE=<project folder>"]
    fn grass_on_roads_of() {
        let d = PathBuf::from(std::env::var("EVOVIEW_POKE").unwrap());
        let m = super::super::Core::new(d.clone(), project::load(&d).unwrap());
        let (all, bad) = pokes(&m);
        println!("{} of {all}", bad.len());
        bad.iter().take(20).for_each(|b| println!("{} at {:.1}: {:.2} m, {:?}", m.s.roads[b.0].name, b.1, b.2, m.s.roads[b.0].id));
    }

    /// Places on roads where the ground is over them: road, place, how much.
    fn pokes(m: &super::super::Core) -> (usize, Vec<(usize, Vec3, f32)>) {
        let (mut all, mut bad) = (0, Vec::new());
        for (i, c) in m.world.curves.iter().enumerate() {
            for s in c.s.iter() {
                for k in -6..=6 {
                    let p = s.at(k as f32 / 6.0 * (s.width * 0.5 - 0.15), 0.0);
                    all += 1;
                    if let Some(h) = m.world.probe(p.x, p.z, p.y + 5.0).filter(|h| matches!(h.on, super::super::world::On::Ground(_))) {
                        bad.push((i, p, h.p.y - p.y));
                    }
                }
            }
        }
        bad.sort_by(|a, b| b.2.total_cmp(&a.2));
        (all, bad)
    }

    #[test]
    #[ignore = "writes the files the pictures are taken with: EVOVIEW_BRING_FILES=<folder>"]
    fn write_test_files() {
        let d = PathBuf::from(std::env::var("EVOVIEW_BRING_FILES").unwrap());
        std::fs::create_dir_all(&d).unwrap();
        let c = LatLon { lat: 50.33, lon: 6.94 };
        std::fs::write(d.join("hills.tif"), land_file(c)).unwrap();
        std::fs::write(d.join("town.osm"), town(c)).unwrap();
        std::fs::write(d.join("odd.raw"), (0..300 * 200).flat_map(|k| ((hill((k % 300) as f64 / 299.0, (k / 300) as f64 / 199.0) * 500.0) as u16).to_le_bytes()).collect::<Vec<u8>>()).unwrap();
    }
}
