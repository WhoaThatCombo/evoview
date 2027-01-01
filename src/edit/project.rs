//! A map project: the folder with map.json (docs/TRACK_EDITOR.md) and the
//! ground beside it. Fields this editor does not know are kept as they are.
//!
//! The state is made of shared, never changed in place parts (Arc): an undo
//! step is a copy of a few pointers, and what is drawn from a part is made
//! again only when that part is another one.

use super::terrain::Terrain;
use glam::Vec3;
use serde_json::{json, Map, Value};
use std::path::{Path, PathBuf};
use std::sync::Arc;

pub const VERSION: u64 = 1;

/// One placed thing. What its kind needs beyond a place and a heading is in
/// `x`, under the names of the plan.
#[derive(Clone, Debug, PartialEq)]
pub struct Object {
    pub id: String,
    pub kind: String,
    pub pos: Vec3,
    /// degrees: 0 looks along +z, atan2(dx, dz)
    pub yaw: f32,
    pub x: Map<String, Value>,
}

/// A number as map.json keeps it: millimetres are enough.
pub fn num(v: f32) -> Value {
    // (what is no number would be nothing in the file, and the thing with it)
    if !v.is_finite() {
        return json!(0.0);
    }
    json!((v as f64 * 1000.0).round() / 1000.0)
}

pub fn vec(p: Vec3) -> Value {
    Value::Array(vec![num(p.x), num(p.y), num(p.z)])
}

pub fn as_vec(v: &Value) -> Option<Vec3> {
    let a = v.as_array()?;
    let f = |i: usize| a.get(i).and_then(|x| x.as_f64()).map(|x| x as f32);
    Some(Vec3::new(f(0)?, f(1)?, f(2)?)).filter(|p| p.is_finite())
}

/// An angle in (-180, 180].
pub fn wrap_deg(a: f32) -> f32 {
    let r = a.rem_euclid(360.0);
    if r > 180.0 { r - 360.0 } else { r }
}

/// The heading of a direction, as the scenes keep it.
pub fn yaw_of(d: Vec3) -> f32 {
    d.x.atan2(d.z).to_degrees()
}

pub fn dir_of(yaw: f32) -> Vec3 {
    let r = yaw.to_radians();
    Vec3::new(r.sin(), 0.0, r.cos())
}

/// To the right of a direction (looking along +z, right is -x).
pub fn right_of(d: Vec3) -> Vec3 {
    Vec3::new(-d.z, 0.0, d.x).normalize_or_zero()
}

fn turn_about(p: Vec3, c: Vec3, deg: f32) -> Vec3 {
    let (s, k) = deg.to_radians().sin_cos();
    let d = p - c;
    c + Vec3::new(d.x * k + d.z * s, d.y, d.z * k - d.x * s)
}

impl Object {
    pub fn new(kind: &str, pos: Vec3, yaw: f32) -> Object {
        Object { id: String::new(), kind: kind.into(), pos, yaw: wrap_deg(yaw), x: Map::new() }
    }

    pub fn from_json(v: &Value) -> Option<Object> {
        let mut x = v.as_object()?.clone();
        let id = x.remove("id").and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default();
        let kind = x.remove("kind")?.as_str()?.to_string();
        let mut o = Object { id, kind, pos: Vec3::ZERO, yaw: 0.0, x };
        if let Some(p) = o.x.get("pos").and_then(as_vec) {
            o.x.remove("pos");
            o.pos = p;
        } else {
            // a line or an area without a place of its own: its middle
            let p = o.points();
            if !p.is_empty() {
                o.pos = p.iter().copied().sum::<Vec3>() / p.len() as f32;
            }
        }
        if let Some(y) = o.x.get("yaw").and_then(|v| v.as_f64()) {
            o.x.remove("yaw");
            o.yaw = y as f32;
        }
        Some(o)
    }

    pub fn to_json(&self) -> Value {
        let mut m = Map::new();
        m.insert("id".into(), json!(self.id));
        m.insert("kind".into(), json!(self.kind));
        m.insert("pos".into(), vec(self.pos));
        m.insert("yaw".into(), num(self.yaw));
        for (k, v) in &self.x {
            m.insert(k.clone(), v.clone());
        }
        Value::Object(m)
    }

    pub fn f(&self, k: &str, d: f32) -> f32 {
        self.x.get(k).and_then(|v| v.as_f64()).map_or(d, |v| v as f32)
    }

    /// How much wider, higher and deeper than its shape it stands there: its
    /// `scale`, and the `stretch` that fits a house to the real one's outline.
    pub fn size(&self) -> Vec3 {
        self.f("scale", 1.0) * self.v("stretch").filter(|w| w.min_element() > 0.05 && w.max_element() < 20.0).unwrap_or(Vec3::ONE)
    }

    pub fn b(&self, k: &str, d: bool) -> bool {
        self.x.get(k).and_then(|v| v.as_bool()).unwrap_or(d)
    }

    pub fn s(&self, k: &str) -> &str {
        self.x.get(k).and_then(|v| v.as_str()).unwrap_or("")
    }

    pub fn v(&self, k: &str) -> Option<Vec3> {
        self.x.get(k).and_then(as_vec)
    }

    /// A list of points (`points`), or a pair of ends (`detect`, `entry`...).
    pub fn list(&self, k: &str) -> Vec<Vec3> {
        self.x.get(k).and_then(|v| v.as_array()).map_or(Vec::new(), |a| a.iter().filter_map(as_vec).collect())
    }

    pub fn set(&mut self, k: &str, v: impl Into<Value>) {
        self.x.insert(k.into(), v.into());
    }

    pub fn set_list(&mut self, k: &str, p: &[Vec3]) {
        self.x.insert(k.into(), Value::Array(p.iter().map(|p| vec(*p)).collect()));
    }

    /// Every point the thing has besides `pos`, in a fixed order: the
    /// handles, and what a move takes along.
    pub fn points(&self) -> Vec<Vec3> {
        let mut out = Vec::new();
        self.each_point(|p| out.push(*p));
        out
    }

    fn each_point(&self, mut f: impl FnMut(&Vec3)) {
        let mut c = self.clone();
        c.edit_points(|_, p| f(p));
    }

    /// Runs `f` over every point (its number, the point) and keeps what it
    /// made of it.
    pub fn edit_points(&mut self, mut f: impl FnMut(usize, &mut Vec3)) {
        let mut n = 0;
        let mut one = |v: &mut Value, n: &mut usize| {
            if let Some(mut p) = as_vec(v) {
                let was = p;
                f(*n, &mut p);
                *n += 1;
                if p != was {
                    // (a spot's heading stays behind the three numbers)
                    let rest: Vec<Value> = v.as_array().map_or(Vec::new(), |a| a.iter().skip(3).cloned().collect());
                    let mut a = vec(p);
                    a.as_array_mut().unwrap().extend(rest);
                    *v = a;
                }
            }
        };
        for k in ["left", "right"] {
            if let Some(v) = self.x.get_mut(k) {
                one(v, &mut n);
            }
        }
        for k in ["points", "spots", "detect", "start", "end", "entry", "exit", "course"] {
            if let Some(Value::Array(a)) = self.x.get_mut(k) {
                for v in a.iter_mut() {
                    one(v, &mut n);
                }
            }
        }
        if let Some(Value::Array(a)) = self.x.get_mut("holes") {
            for v in a.iter_mut().filter_map(|h| h.as_array_mut()).flatten() {
                one(v, &mut n);
            }
        }
        if let Some(Value::Array(a)) = self.x.get_mut("keys") {
            for key in a.iter_mut().filter_map(|k| k.as_object_mut()) {
                for k in ["pos", "look"] {
                    if let Some(v) = key.get_mut(k) {
                        one(v, &mut n);
                    }
                }
            }
        }
        if let Some(v) = self.x.get_mut("target").filter(|v| v.is_array()) {
            one(v, &mut n);
        }
    }

    pub fn shift(&mut self, d: Vec3) {
        self.pos += d;
        self.edit_points(|_, p| *p += d);
    }

    /// Turned by `deg` about `c` (heading, place and points).
    pub fn turn(&mut self, c: Vec3, deg: f32) {
        self.pos = turn_about(self.pos, c, deg);
        self.yaw = wrap_deg(self.yaw + deg);
        self.edit_points(|_, p| *p = turn_about(*p, c, deg));
        if let Some(Value::Array(a)) = self.x.get_mut("spots") {
            for s in a.iter_mut().filter_map(|s| s.as_array_mut()) {
                if let Some(y) = s.get(3).and_then(|y| y.as_f64()) {
                    s[3] = num(wrap_deg(y as f32 + deg));
                }
            }
        }
    }

    /// Seen in a mirror that stands at `c` with its face along `n`.
    pub fn mirror(&mut self, c: Vec3, n: Vec3) {
        let flip = |p: Vec3| p - n * (2.0 * (p - c).dot(n));
        let turn = |y: f32| { let d = dir_of(y); wrap_deg(yaw_of(d - n * (2.0 * d.dot(n)))) };
        self.pos = flip(self.pos);
        self.yaw = turn(self.yaw);
        self.edit_points(|_, p| *p = flip(*p));
        // what was left is right now
        if let (Some(l), Some(r)) = (self.x.get("left").cloned(), self.x.get("right").cloned()) {
            self.x.insert("left".into(), r);
            self.x.insert("right".into(), l);
        }
        for k in ["detect", "start", "end", "entry", "exit"] {
            if let Some(Value::Array(a)) = self.x.get_mut(k) {
                a.reverse();
            }
        }
        // (a row's front is to the left of the way it is drawn)
        if self.kind == "line_of_props" {
            let p: Vec<Vec3> = self.list("points").into_iter().rev().collect();
            self.set_list("points", &p);
        }
        if let Some(Value::Array(a)) = self.x.get_mut("spots") {
            for s in a.iter_mut().filter_map(|s| s.as_array_mut()) {
                if let Some(y) = s.get(3).and_then(|y| y.as_f64()) {
                    s[3] = num(turn(y as f32));
                }
            }
        }
    }

    /// `pos` back in the middle of a line's or an area's points.
    pub fn centre(&mut self) {
        let k = if self.x.contains_key("points") { "points" } else { "" };
        let p = if k.is_empty() { [self.v("left"), self.v("right")].into_iter().flatten().collect() } else { self.list(k) };
        if p.len() >= 2 {
            self.pos = p.iter().copied().sum::<Vec3>() / p.len() as f32;
        }
    }
}

/// One point of a road.
#[derive(Clone, Debug, PartialEq)]
pub struct Node {
    pub pos: Vec3,
    pub width: f32,
    /// degrees; positive: the right side lies lower
    pub bank: f32,
    /// what the road's edge is from here on, when not the road's own
    pub left: Option<String>,
    pub right: Option<String>,
    /// a corner instead of a wide curve
    pub tight: bool,
    pub x: Map<String, Value>,
}

impl Node {
    pub fn at(pos: Vec3, width: f32) -> Node {
        Node { pos, width, bank: 0.0, left: None, right: None, tight: false, x: Map::new() }
    }

    fn from_json(v: &Value) -> Option<Node> {
        let mut x = v.as_object()?.clone();
        let pos = as_vec(&x.remove("pos")?)?;
        let f = |v: Option<Value>, d: f32| v.and_then(|v| v.as_f64()).map_or(d, |v| v as f32);
        let mut side = |k: &str| match x.get(k) {
            Some(Value::String(s)) => {
                let s = s.clone();
                x.remove(k);
                Some(s)
            }
            Some(Value::Null) => {
                x.remove(k);
                None
            }
            _ => None,
        };
        let (left, right) = (side("left"), side("right"));
        Some(Node {
            pos,
            width: f(x.remove("width"), 7.0).clamp(1.0, 100.0),
            bank: f(x.remove("bank"), 0.0),
            left,
            right,
            tight: x.remove("tight").and_then(|v| v.as_bool()).unwrap_or(false),
            x,
        })
    }

    fn to_json(&self) -> Value {
        let mut m = Map::new();
        m.insert("pos".into(), vec(self.pos));
        m.insert("width".into(), num(self.width));
        m.insert("bank".into(), num(self.bank));
        m.insert("left".into(), json!(self.left));
        m.insert("right".into(), json!(self.right));
        m.insert("tight".into(), json!(self.tight));
        m.extend(self.x.clone());
        Value::Object(m)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Road {
    pub id: String,
    pub name: String,
    pub preset: String,
    pub closed: bool,
    pub nodes: Vec<Node>,
    pub surface: String,
    pub markings: String,
    pub edge_left: String,
    pub edge_right: String,
    /// forward, back
    pub lanes: (u32, u32),
    pub speed_kmh: f32,
    pub traffic: bool,
    /// metres of ground beside the road that follow it
    pub shape_terrain: f32,
    pub x: Map<String, Value>,
}

impl Road {
    pub fn from_json(v: &Value) -> Option<Road> {
        let mut x = v.as_object()?.clone();
        let nodes = x.remove("nodes")?.as_array()?.iter().filter_map(Node::from_json).collect();
        let mut s = |k: &str, d: &str| x.remove(k).and_then(|v| v.as_str().map(str::to_string)).unwrap_or_else(|| d.into());
        let (id, name, preset) = (s("id", ""), s("name", "Road"), s("preset", "two_lane"));
        let (surface, markings) = (s("surface", "asphalt"), s("markings", "two_lane"));
        let (edge_left, edge_right) = (s("edge_left", "grass"), s("edge_right", "grass"));
        let mut lanes = x.remove("lanes").and_then(|v| v.as_object().cloned()).unwrap_or_default();
        let mut l = |k: &str, d: f64| lanes.remove(k).and_then(|v| v.as_f64()).unwrap_or(d);
        let (fw, bk, sp) = (l("forward", 1.0), l("back", 1.0), l("speed_kmh", 80.0));
        if !lanes.is_empty() {
            x.insert("lanes".into(), Value::Object(lanes));
        }
        Some(Road {
            id, name, preset, nodes, surface, markings, edge_left, edge_right,
            closed: x.remove("closed").and_then(|v| v.as_bool()).unwrap_or(false),
            lanes: (fw.max(0.0) as u32, bk.max(0.0) as u32),
            speed_kmh: sp as f32,
            traffic: x.remove("traffic").and_then(|v| v.as_bool()).unwrap_or(true),
            shape_terrain: x.remove("shape_terrain").and_then(|v| v.as_f64()).unwrap_or(12.0) as f32,
            x,
        })
    }

    pub fn to_json(&self) -> Value {
        let mut m = Map::new();
        m.insert("id".into(), json!(self.id));
        m.insert("name".into(), json!(self.name));
        m.insert("preset".into(), json!(self.preset));
        m.insert("closed".into(), json!(self.closed));
        m.insert("nodes".into(), Value::Array(self.nodes.iter().map(|n| n.to_json()).collect()));
        m.insert("surface".into(), json!(self.surface));
        m.insert("markings".into(), json!(self.markings));
        m.insert("edge_left".into(), json!(self.edge_left));
        m.insert("edge_right".into(), json!(self.edge_right));
        let mut x = self.x.clone();
        let mut lanes = Map::new();
        lanes.insert("forward".into(), json!(self.lanes.0));
        lanes.insert("back".into(), json!(self.lanes.1));
        lanes.insert("speed_kmh".into(), num(self.speed_kmh));
        if let Some(Value::Object(l)) = x.remove("lanes") {
            lanes.extend(l);
        }
        m.insert("lanes".into(), Value::Object(lanes));
        m.insert("traffic".into(), json!(self.traffic));
        m.insert("shape_terrain".into(), num(self.shape_terrain));
        m.extend(x);
        Value::Object(m)
    }
}

/// Where roads meet: `ends` are (road, "start" | "end" | the number of its
/// point there, as text). The numbers are kept as `through` in the file.
#[derive(Clone, Debug, PartialEq)]
pub struct Junction {
    pub id: String,
    pub pos: Vec3,
    pub ends: Vec<(String, Value)>,
    pub kind: String,
    pub x: Map<String, Value>,
}

impl Junction {
    pub fn from_json(v: &Value) -> Option<Junction> {
        let mut x = v.as_object()?.clone();
        let s = |v: Option<Value>, d: &str| v.and_then(|v| v.as_str().map(str::to_string)).unwrap_or_else(|| d.into());
        let list = |v: Option<Value>| -> Vec<(String, Value)> {
            v.as_ref().and_then(|v| v.as_array()).map_or(Vec::new(), |a| a.iter()
                .filter_map(|e| Some((e.get(0)?.as_str()?.to_string(), e.get(1)?.clone()))).collect())
        };
        let mut ends = list(x.remove("ends"));
        ends.extend(list(x.remove("through")).into_iter().map(|(r, n)| (r, json!(n.as_u64().map_or_else(|| n.as_str().unwrap_or("").to_string(), |n| n.to_string())))));
        Some(Junction {
            id: s(x.remove("id"), ""),
            pos: x.remove("pos").as_ref().and_then(as_vec)?,
            ends,
            kind: s(x.remove("kind"), "give_way"),
            x,
        })
    }

    pub fn to_json(&self) -> Value {
        let mut m = Map::new();
        m.insert("id".into(), json!(self.id));
        m.insert("pos".into(), vec(self.pos));
        // the ends that are ends; roads running through have a point there
        let (on, ends): (Vec<_>, Vec<_>) = self.ends.iter().partition(|(_, e)| super::ops::node_no(e).is_some());
        m.insert("ends".into(), Value::Array(ends.iter().map(|(r, e)| json!([r, e])).collect()));
        if !on.is_empty() {
            m.insert("through".into(), Value::Array(on.iter().map(|(r, e)| json!([r, super::ops::node_no(e)])).collect()));
        }
        m.insert("kind".into(), json!(self.kind));
        m.extend(self.x.clone());
        Value::Object(m)
    }
}

/// The whole map at one moment.
#[derive(Clone)]
pub struct State {
    /// the top level fields not split out below (id, name, base, layout ...)
    pub meta: Arc<Map<String, Value>>,
    pub objects: Arc<Vec<Arc<Object>>>,
    pub roads: Arc<Vec<Arc<Road>>>,
    pub junctions: Arc<Vec<Arc<Junction>>>,
    pub removed: Arc<Vec<String>>,
    pub terrain: Option<Terrain>,
}

impl State {
    /// Whether the two are the same parts (not equal ones: the same).
    pub fn same(&self, o: &State) -> bool {
        Arc::ptr_eq(&self.meta, &o.meta) && Arc::ptr_eq(&self.objects, &o.objects) && Arc::ptr_eq(&self.roads, &o.roads)
            && Arc::ptr_eq(&self.junctions, &o.junctions) && Arc::ptr_eq(&self.removed, &o.removed)
            && match (&self.terrain, &o.terrain) {
                (Some(a), Some(b)) => a.same(b),
                (None, None) => true,
                _ => false,
            }
    }

    pub fn object(&self, id: &str) -> Option<&Arc<Object>> {
        self.objects.iter().find(|o| o.id == id)
    }

    pub fn road(&self, id: &str) -> Option<&Arc<Road>> {
        self.roads.iter().find(|r| r.id == id)
    }

    pub fn meta_str(&self, k: &str) -> &str {
        self.meta.get(k).and_then(|v| v.as_str()).unwrap_or("")
    }

    /// The folder of the track the map is based on (None: a new map).
    pub fn base_track(&self) -> Option<&str> {
        let b = self.meta.get("base")?;
        (b.get("kind")?.as_str()? == "track").then(|| b.get("folder")?.as_str()).flatten()
    }

    /// An id nothing has yet: `prefix` and the next number.
    pub fn free_id(&self, prefix: &str) -> String {
        let used: std::collections::HashSet<&str> = self.objects.iter().map(|o| o.id.as_str())
            .chain(self.roads.iter().map(|r| r.id.as_str()))
            .chain(self.junctions.iter().map(|j| j.id.as_str())).collect();
        let mut n = used.iter().filter_map(|i| i.strip_prefix(prefix)?.parse::<u64>().ok()).max().unwrap_or(0);
        loop {
            n += 1;
            let id = format!("{prefix}{n}");
            if !used.contains(id.as_str()) {
                return id;
            }
        }
    }

    /// Adds `o` (with an id of its own when it has none, or one in use).
    pub fn add(&mut self, mut o: Object) -> String {
        if o.id.is_empty() || self.object(&o.id).is_some() {
            o.id = self.free_id("o");
        }
        let id = o.id.clone();
        Arc::make_mut(&mut self.objects).push(Arc::new(o));
        id
    }

    pub fn edit(&mut self, id: &str, f: impl FnOnce(&mut Object)) -> bool {
        let Some(i) = self.objects.iter().position(|o| o.id == id) else { return false };
        let mut o = (*self.objects[i]).clone();
        f(&mut o);
        if o != *self.objects[i] {
            Arc::make_mut(&mut self.objects)[i] = Arc::new(o);
        }
        true
    }

    pub fn edit_road(&mut self, id: &str, f: impl FnOnce(&mut Road)) -> bool {
        let Some(i) = self.roads.iter().position(|o| o.id == id) else { return false };
        let mut r = (*self.roads[i]).clone();
        f(&mut r);
        if r != *self.roads[i] {
            Arc::make_mut(&mut self.roads)[i] = Arc::new(r);
        }
        true
    }

    pub fn set_meta(&mut self, k: &str, v: Value) {
        if self.meta.get(k) != Some(&v) {
            Arc::make_mut(&mut self.meta).insert(k.into(), v);
        }
    }

    pub fn from_json(v: &Value, dir: &Path) -> Result<State, String> {
        let mut m = v.as_object().ok_or("map.json is not a map project")?.clone();
        if m.get("format").and_then(|f| f.as_str()) != Some("acecm-map") {
            return Err("map.json is not a map project (its \"format\" is not \"acecm-map\")".into());
        }
        let ver = m.get("version").and_then(|v| v.as_u64()).unwrap_or(1);
        if ver > VERSION {
            return Err(format!("this map was made by a newer editor (version {ver}, this one reads {VERSION})"));
        }
        let list = |m: &mut Map<String, Value>, k: &str| match m.remove(k) {
            Some(Value::Array(a)) => a,
            _ => Vec::new(),
        };
        let objects: Vec<Arc<Object>> = list(&mut m, "objects").iter().filter_map(Object::from_json).map(Arc::new).collect();
        let roads: Vec<Arc<Road>> = list(&mut m, "roads").iter().filter_map(Road::from_json).map(Arc::new).collect();
        let junctions: Vec<Arc<Junction>> = list(&mut m, "junctions").iter().filter_map(Junction::from_json).map(Arc::new).collect();
        let removed: Vec<String> = list(&mut m, "removed").iter().filter_map(|v| v.as_str().map(str::to_string)).collect();
        let terrain = match m.remove("terrain") {
            Some(t) if t.is_object() => Some(Terrain::load(&t, dir)?),
            _ => None,
        };
        let mut s = State {
            meta: Arc::new(m), objects: Arc::new(Vec::new()), roads: Arc::new(roads),
            junctions: Arc::new(junctions), removed: Arc::new(removed), terrain,
        };
        // every thing gets an id nobody else has
        // (what a herd or a walking place was spread out into is made anew)
        for mut o in objects.into_iter().filter(|o| !o.x.contains_key("of")) {
            if o.kind == "sound" {
                super::sounds::untell(Arc::make_mut(&mut o));
            }
            // (nor the mesh that was named for the builder)
            if o.kind == "figure" && o.x.contains_key("what") && o.x.contains_key("mesh") {
                let o = Arc::make_mut(&mut o);
                o.x.remove("mesh");
                o.x.remove("scale");
            }
            if o.id.is_empty() || s.object(&o.id).is_some() {
                s.add((*o).clone());
            } else {
                Arc::make_mut(&mut s.objects).push(o);
            }
        }
        for i in 0..s.roads.len() {
            if s.roads[i].id.is_empty() {
                let id = s.free_id("r");
                Arc::make_mut(&mut Arc::make_mut(&mut s.roads)[i]).id = id;
            }
        }
        Ok(s)
    }

    pub fn to_json(&self) -> Value {
        // the order people read it in
        let mut m = Map::new();
        for k in ["format", "version", "id", "name", "author", "description", "base", "place", "layout"] {
            if let Some(v) = self.meta.get(k) {
                m.insert(k.into(), v.clone());
            }
        }
        // no lap, or one round a road that went: then none is named
        let new = self.meta.get("base").and_then(|b| b.get("kind")).and_then(|k| k.as_str()) == Some("new");
        if let Some(Value::Object(l)) = m.get_mut("layout") {
            if l.get("racing_line").and_then(|v| v.as_str()).is_some_and(|v| v.is_empty() || (new && !self.roads.iter().any(|r| r.id == v))) {
                l.remove("racing_line");
            }
        }
        if let Some(t) = &self.terrain {
            m.insert("terrain".into(), t.to_json());
        }
        m.insert("roads".into(), Value::Array(self.roads.iter().map(|r| r.to_json()).collect()));
        m.insert("junctions".into(), Value::Array(self.junctions.iter().map(|r| r.to_json()).collect()));
        m.insert("objects".into(), Value::Array(self.objects.iter().map(|r| r.to_json()).collect()));
        m.insert("removed".into(), json!(*self.removed));
        for (k, v) in self.meta.iter() {
            if !m.contains_key(k) {
                m.insert(k.clone(), v.clone());
            }
        }
        Value::Object(m)
    }

    /// An empty map on `track`, or from nothing.
    pub fn blank(id: &str, name: &str, track: Option<&str>) -> State {
        let base = match track {
            Some(t) => json!({"kind": "track", "folder": t}),
            None => json!({"kind": "new"}),
        };
        let m = json!({
            "format": "acecm-map", "version": VERSION, "id": id, "name": name, "author": "", "description": "",
            "base": base, "place": {"country": "DE", "lat": 50.3, "lon": 6.9},
            "layout": {"id": "main", "closed": true},
            "traffic": {"side": "right", "density": 1.0}, "crowd": {"density": 1.0},
        });
        State {
            meta: Arc::new(m.as_object().unwrap().clone()), objects: Default::default(), roads: Default::default(),
            junctions: Default::default(), removed: Default::default(), terrain: None,
        }
    }
}

/// An id a folder and the game can have: small letters, digits, _.
pub fn clean_id(name: &str) -> String {
    let mut s: String = name.trim().to_lowercase().chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
    while s.contains("__") {
        s = s.replace("__", "_");
    }
    let s = s.trim_matches('_').to_string();
    if s.is_empty() { "my_map".into() } else { s }
}

/// Files of one map written together: all of them beside their places first
/// (a full disk stops here, with nothing of the old map touched), then put
/// there.
fn write_all(dir: &Path, files: &[(String, Vec<u8>)]) -> Result<(), String> {
    let part = |n: &str| dir.join(format!("{n}.new"));
    let clear = || files.iter().for_each(|f| { let _ = std::fs::remove_file(part(&f.0)); });
    for (n, b) in files {
        let done = std::fs::File::create(part(n)).and_then(|mut f| {
            use std::io::Write;
            f.write_all(b)?;
            // (on the disk itself before it takes the old one's place)
            f.sync_all()
        });
        if let Err(e) = done {
            clear();
            return Err(format!("could not write {}: {e}", dir.join(n).display()));
        }
    }
    for (n, _) in files {
        let mut tries = 0;
        while let Err(e) = std::fs::rename(part(n), dir.join(n)) {
            // (somebody reads it just now: the builder, a virus scanner)
            tries += 1;
            if tries > 40 {
                clear();
                return Err(format!("could not write {}: {e}", dir.join(n).display()));
            }
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
    }
    Ok(())
}

fn stamp() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// How many older versions of a map are kept in its `backup` folder: the
/// newest ones, and of what is older the last one of each day.
const KEEP: usize = 12;
const KEEP_DAYS: usize = 14;

/// One write at a time, and how many saves there were: a slower autosave
/// that comes after a save must not pass for something newer.
static WRITING: std::sync::Mutex<u64> = std::sync::Mutex::new(0);

pub fn saves() -> u64 {
    *WRITING.lock().unwrap_or_else(|p| p.into_inner())
}

/// Reads the project in `dir`.
pub fn load(dir: &Path) -> Result<State, String> {
    let p = dir.join("map.json");
    let t = std::fs::read_to_string(&p).map_err(|e| format!("could not read {}: {e}", p.display()))?;
    let v: Value = serde_json::from_str(&t).map_err(|e| format!("{} is damaged: {e}", p.display()))?;
    State::from_json(&v, dir)
}

/// Reads the project; one that cannot be read comes from its newest version
/// that can, and what is there is kept. Says so then.
pub fn load_or_older(dir: &Path) -> Result<(State, Option<String>), String> {
    let e = match load(dir) {
        Ok(s) => {
            // (what was not understood would be gone with the next save)
            let n = unread(dir);
            if n == 0 {
                return Ok((s, None));
            }
            let _one = WRITING.lock().unwrap_or_else(|p| p.into_inner());
            backup(dir, true);
            return Ok((s, Some(format!("{n} part{} of this map could not be read and {} left out. The map as it was is among its older versions (F1)", if n == 1 { "" } else { "s" }, if n == 1 { "is" } else { "are" }))));
        }
        Err(e) => e,
    };
    if e.contains("newer editor") || e.contains("is not a map project") {
        return Err(e);
    }
    let mut from: Vec<(u64, PathBuf)> = versions(dir);
    let a = dir.join("autosave");
    if a.join("map.json").is_file() {
        from.insert(0, (stamp(), a));
    }
    for (at, d) in from {
        let Ok(s) = load(&d) else { continue };
        // (what is there now stays, for whoever can mend it)
        let to = dir.join("backup").join(format!("damaged_{}", stamp()));
        let _ = std::fs::create_dir_all(&to);
        for f in FILES {
            let _ = std::fs::copy(dir.join(f), to.join(f));
        }
        return Ok((s, Some(format!("The map could not be read, so this is the version from {}. ({e})", ago(at)))));
    }
    Err(e)
}

/// How many things, roads, road points and crossings of a map.json cannot be
/// read.
fn unread(dir: &Path) -> usize {
    let Some(v) = std::fs::read(dir.join("map.json")).ok().and_then(|b| serde_json::from_slice::<Value>(&b).ok()) else { return 0 };
    let list = |v: &Value, k: &str| v.get(k).and_then(|a| a.as_array()).cloned().unwrap_or_default();
    list(&v, "objects").iter().filter(|o| Object::from_json(o).is_none()).count()
        + list(&v, "junctions").iter().filter(|o| Junction::from_json(o).is_none()).count()
        + list(&v, "roads").iter().map(|r| match Road::from_json(r) { Some(q) => list(r, "nodes").len() - q.nodes.len(), None => 1 }).sum::<usize>()
}

const FILES: [&str; 3] = ["map.json", "terrain.f32", "terrain.u8"];

/// "5 minutes ago"
pub fn ago(at: u64) -> String {
    let s = stamp().saturating_sub(at);
    let n = |v: u64, w: &str| format!("{v} {w}{} ago", if v == 1 { "" } else { "s" });
    match s {
        0..=59 => "just now".into(),
        60..=3599 => n(s / 60, "minute"),
        3600..=86_399 => n(s / 3600, "hour"),
        _ => n(s / 86_400, "day"),
    }
}

/// The older versions of a map, the newest first.
pub fn versions(dir: &Path) -> Vec<(u64, PathBuf)> {
    let mut v: Vec<(u64, PathBuf)> = std::fs::read_dir(dir.join("backup")).map_or(Vec::new(), |d| {
        d.flatten().filter_map(|e| Some((e.file_name().to_str()?.parse().ok()?, e.path()))).filter(|e| e.1.join("map.json").is_file()).collect()
    });
    v.sort_by(|a, b| b.0.cmp(&a.0));
    v
}

/// What map.json is at the moment: another program may write it too.
pub fn seen(dir: &Path) -> Option<(std::time::SystemTime, u64)> {
    std::fs::metadata(dir.join("map.json")).ok().and_then(|m| Some((m.modified().ok()?, m.len())))
}

/// Writes `s` into `dir`; the map that was there goes to `backup` first (at
/// most once a minute, `keep`: in any case).
pub fn save(s: &State, dir: &Path, keep: bool) -> Result<(), String> {
    let mut n = WRITING.lock().unwrap_or_else(|p| p.into_inner());
    std::fs::create_dir_all(dir).map_err(|e| format!("could not make {}: {e}", dir.display()))?;
    backup(dir, keep);
    write_all(dir, &files(s)?)?;
    // what was not saved is saved now
    *n += 1;
    let _ = std::fs::remove_dir_all(dir.join("autosave"));
    Ok(())
}

fn files(s: &State) -> Result<Vec<(String, Vec<u8>)>, String> {
    let mut out: Vec<(String, Vec<u8>)> = s.terrain.iter().flat_map(|t| t.files()).collect();
    let mut txt = serde_json::to_string_pretty(&s.to_json()).map_err(|e| e.to_string())?;
    txt.push('\n');
    out.push(("map.json".into(), txt.into_bytes()));
    Ok(out)
}

/// The map as it is now into a folder of its own, for the builder: what is
/// there already is left.
pub fn write_copy(s: &State, dir: &Path) -> Result<(), String> {
    for (n, b) in files(s)? {
        let p = dir.join(&n);
        if std::fs::read(&p).map_or(true, |was| was != b) {
            std::fs::write(&p, b).map_err(|e| format!("could not write {}: {e}", p.display()))?;
        }
    }
    Ok(())
}

/// A place for one more version: (being written, when it is whole).
fn next_version(dir: &Path) -> (PathBuf, PathBuf) {
    let root = dir.join("backup");
    let at = (stamp()..).find(|t| !root.join(t.to_string()).exists()).unwrap();
    (root.join(format!("{at}.part")), root.join(at.to_string()))
}

fn backup(dir: &Path, keep: bool) {
    if !dir.join("map.json").is_file() {
        return;
    }
    // one a minute is enough
    if !keep && versions(dir).first().is_some_and(|h| h.0 + 60 > stamp()) {
        return;
    }
    let (part, to) = next_version(dir);
    let _ = std::fs::remove_dir_all(&part);
    let whole = std::fs::create_dir_all(&part).is_ok() && FILES.iter().all(|f| !dir.join(f).is_file() || std::fs::copy(dir.join(f), part.join(f)).is_ok()) && std::fs::rename(&part, &to).is_ok();
    if whole {
        thin(dir);
    } else {
        // (no room: then the older ones are worth all the more)
        let _ = std::fs::remove_dir_all(&part);
    }
}

/// Lets go of versions there are enough of.
fn thin(dir: &Path) {
    // (one that was being written when the editor stopped)
    for e in std::fs::read_dir(dir.join("backup")).into_iter().flatten().flatten() {
        if e.file_name().to_string_lossy().ends_with(".part") {
            let _ = std::fs::remove_dir_all(e.path());
        }
    }
    let mut days = std::collections::BTreeSet::new();
    for (at, p) in versions(dir).into_iter().skip(KEEP) {
        if !days.insert(at / 86_400) || days.len() > KEEP_DAYS {
            let _ = std::fs::remove_dir_all(p);
        }
    }
}

/// The unsaved map, beside the saved one, in case evoview is closed or stops.
/// `after`: how many saves there had been when it was taken.
pub fn autosave(s: &State, dir: &Path, after: u64) -> Result<(), String> {
    let n = WRITING.lock().unwrap_or_else(|p| p.into_inner());
    if *n != after {
        return Ok(());
    }
    let a = dir.join("autosave");
    std::fs::create_dir_all(&a).map_err(|e| e.to_string())?;
    write_all(&a, &files(s)?)
}

/// Changes an earlier run left unsaved (newer than the saved map).
pub fn unsaved(dir: &Path) -> Option<State> {
    let t = |p: PathBuf| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    let a = t(dir.join("autosave").join("map.json"))?;
    if t(dir.join("map.json")).is_some_and(|m| m > a) {
        return None;
    }
    load(&dir.join("autosave")).ok()
}

/// Somebody does not want these changes: they go to the older versions, not
/// away. `now`: as the map is this moment, else what was kept of it.
pub fn put_aside(now: Option<&State>, dir: &Path) {
    let mut n = WRITING.lock().unwrap_or_else(|p| p.into_inner());
    let a = dir.join("autosave");
    let (part, to) = next_version(dir);
    let done = match now {
        Some(s) => std::fs::create_dir_all(&part).is_ok() && files(s).and_then(|f| write_all(&part, &f)).is_ok() && std::fs::rename(&part, &to).is_ok(),
        None => a.join("map.json").is_file() && std::fs::create_dir_all(dir.join("backup")).is_ok() && std::fs::rename(&a, &to).is_ok(),
    };
    let _ = std::fs::remove_dir_all(&part);
    if done {
        *n += 1;
        let _ = std::fs::remove_dir_all(&a);
        thin(dir);
    }
}

/// Holds a map: no second editor opens it meanwhile.
pub struct Held(#[allow(dead_code)] Option<std::fs::File>);

/// None: another editor has it.
pub fn hold(dir: &Path) -> Option<Held> {
    let p = dir.join("editor.lock");
    let mut o = std::fs::OpenOptions::new();
    o.write(true).create(true);
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        // (for us alone, and gone with us however we end)
        o.share_mode(0).custom_flags(0x0400_0000);
    }
    match o.open(&p) {
        Ok(f) => Some(Held(Some(f))),
        // (a folder one cannot write in is no reason not to look)
        Err(e) if e.raw_os_error() == Some(32) => None,
        Err(_) => Some(Held(None)),
    }
}

#[cfg(test)]
pub fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("evoview_edit_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_fields_stay() {
        let d = tmp("unknown");
        let v = json!({
            "format": "acecm-map", "version": 1, "id": "a", "name": "A", "base": {"kind": "new", "more": 1}, "future": {"x": [1, 2]},
            "roads": [{"id": "r1", "name": "R", "nodes": [{"pos": [0, 1, 2], "width": 6.5, "why": "x"}], "lanes": {"forward": 2, "bus": true}, "zz": 3}],
            "junctions": [{"id": "j1", "pos": [0, 0, 0], "ends": [["r1", "start"]], "through": [["r2", 3]], "kind": "lights", "q": 1}],
            "objects": [{"id": "o1", "kind": "from_the_future", "pos": [1, 2, 3], "yaw": 10.5, "k": {"deep": [1]}},
                        {"id": "o1", "kind": "pit_spot", "pos": [1, 2, 3], "order": 2}, {"kind": "start_line", "left": [0, 0, 0], "right": [4, 0, 0]}],
            "removed": ["x"]
        });
        std::fs::write(d.join("map.json"), v.to_string()).unwrap();
        let s = load(&d).unwrap();
        assert_eq!(s.objects.len(), 3);
        assert_ne!(s.objects[1].id, "o1", "two things, two ids");
        assert_eq!(s.objects[2].pos, Vec3::new(2.0, 0.0, 0.0));
        save(&s, &d, false).unwrap();
        let w: Value = serde_json::from_str(&std::fs::read_to_string(d.join("map.json")).unwrap()).unwrap();
        assert_eq!(w["future"], v["future"]);
        assert_eq!(w["base"], v["base"]);
        assert_eq!(w["objects"][0]["k"], v["objects"][0]["k"]);
        assert_eq!(w["objects"][0]["yaw"], json!(10.5));
        assert_eq!(w["roads"][0]["zz"], json!(3));
        assert_eq!(w["roads"][0]["nodes"][0]["why"], json!("x"));
        assert_eq!(w["roads"][0]["lanes"], json!({"forward": 2, "back": 1, "speed_kmh": 80.0, "bus": true}));
        assert_eq!(w["junctions"][0]["ends"], v["junctions"][0]["ends"]);
        assert_eq!(w["junctions"][0]["through"], v["junctions"][0]["through"]);
        assert_eq!(w["junctions"][0]["q"], json!(1));
        // and once more the same
        let again = load(&d).unwrap();
        assert_eq!(again.to_json(), s.to_json());
        assert!(d.join("backup").is_dir());
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn autosave_comes_back() {
        let d = tmp("autosave");
        let mut s = State::blank("m", "M", None);
        save(&s, &d, false).unwrap();
        assert!(unsaved(&d).is_none());
        s.add(Object::new("pit_spot", Vec3::X, 0.0));
        std::thread::sleep(std::time::Duration::from_millis(30));
        // (the count is one for all maps here: other tests save meanwhile)
        let keep = |s: &State| for _ in 0..200 { autosave(s, &d, saves()).unwrap(); if d.join("autosave").join("map.json").is_file() { break } };
        keep(&s);
        assert_eq!(unsaved(&d).unwrap().objects.len(), 1);
        save(&s, &d, false).unwrap();
        assert!(unsaved(&d).is_none());
        // one that was under way when the map was saved comes too late
        let before = saves();
        save(&s, &d, false).unwrap();
        autosave(&State::blank("old", "old", None), &d, before).unwrap();
        assert!(unsaved(&d).is_none());
        // not wanted: among the older versions, not gone
        s.add(Object::new("pit_spot", Vec3::X, 0.0));
        std::thread::sleep(std::time::Duration::from_millis(30));
        keep(&s);
        let n = versions(&d).len();
        put_aside(None, &d);
        assert!(unsaved(&d).is_none() && versions(&d).len() == n + 1);
        assert_eq!(load(&versions(&d)[0].1).unwrap().objects.len(), 2);
        s.add(Object::new("pit_spot", Vec3::X, 0.0));
        put_aside(Some(&s), &d);
        assert_eq!(load(&versions(&d)[0].1).unwrap().objects.len(), 3);
        assert_eq!(load(&d).unwrap().objects.len(), 1, "the saved map stays as it is");
        std::fs::remove_dir_all(&d).unwrap();
    }

    fn with_ground(n: usize) -> State {
        let mut s = State::blank("m", "M", None);
        s.terrain = Some(Terrain::flat(n, n, 2.0, 0.0, 0));
        s
    }

    #[test]
    fn a_save_that_fails_leaves_the_old_map_whole() {
        let d = tmp("full");
        save(&with_ground(65), &d, false).unwrap();
        let old: Vec<Vec<u8>> = FILES.iter().map(|f| std::fs::read(d.join(f)).unwrap()).collect();
        // the last of the files cannot be written, as on a disk that is full
        std::fs::create_dir(d.join("map.json.new")).unwrap();
        assert!(save(&with_ground(129), &d, true).is_err());
        assert!(FILES.iter().zip(&old).all(|(f, b)| std::fs::read(d.join(f)).unwrap() == *b));
        assert!(load(&d).is_ok() && !d.join("terrain.f32.new").exists());
        std::fs::remove_dir(d.join("map.json.new")).unwrap();
        save(&with_ground(129), &d, true).unwrap();
        assert!(load(&d).is_ok());
        // and the versions can be read
        assert!(versions(&d).iter().all(|v| load(&v.1).is_ok()) && versions(&d).len() >= 2);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_damaged_map_opens_as_its_last_good_version() {
        let d = tmp("damaged");
        let mut s = with_ground(65);
        s.add(Object::new("pit_spot", Vec3::X, 0.0));
        save(&s, &d, true).unwrap();
        s.add(Object::new("pit_spot", Vec3::X, 0.0));
        save(&s, &d, true).unwrap();
        for bad in ["", "{\"format\": \"acecm-map\", \"obj", "\0\0\0\0"] {
            std::fs::write(d.join("map.json"), bad).unwrap();
            let (got, said) = load_or_older(&d).unwrap();
            assert_eq!(got.objects.len(), 1, "{bad:?}");
            assert!(said.unwrap().contains("could not be read"));
        }
        // the damaged file is kept as well
        assert!(std::fs::read_dir(d.join("backup")).unwrap().flatten().any(|e| e.file_name().to_string_lossy().starts_with("damaged_")));
        // half a ground
        save(&s, &d, true).unwrap();
        std::fs::write(d.join("terrain.f32"), [0u8; 10]).unwrap();
        assert!(load(&d).is_err() && load_or_older(&d).is_ok());
        // a newer editor's map is no damage: it is left alone
        let mut v = s.to_json();
        v["version"] = json!(VERSION + 1);
        std::fs::write(d.join("map.json"), v.to_string()).unwrap();
        assert!(load_or_older(&d).err().unwrap().contains("newer"));
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn versions_are_thinned_but_a_day_keeps_its_last() {
        let d = tmp("thin");
        save(&State::blank("m", "M", None), &d, true).unwrap();
        let now = stamp();
        for k in 0..60u64 {
            let p = d.join("backup").join((now - 1000 - k * 7200).to_string());
            std::fs::create_dir_all(&p).unwrap();
            std::fs::write(p.join("map.json"), "{}").unwrap();
        }
        save(&State::blank("m", "M", None), &d, true).unwrap();
        let v = versions(&d);
        assert!((KEEP + 3..KEEP + 7).contains(&v.len()), "{}", v.len());
        assert!(v[v.len() - 1].0 < now - 4 * 86_400);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn what_cannot_be_read_is_told_and_kept() {
        let d = tmp("unread");
        let v = json!({"format": "acecm-map", "id": "a", "name": "A", "base": {"kind": "new"},
            "objects": [{"id": "o1", "kind": "pit_spot", "pos": [1, 2, 3]}, {"id": "o2", "pos": [1, 2, 3]}],
            "roads": [{"id": "r1", "nodes": [{"pos": [0, 0, 0]}, {"pos": [null, 0, 0]}, {"pos": [9, 0, 0]}]}]});
        std::fs::write(d.join("map.json"), v.to_string()).unwrap();
        // (no version in it: an old one)
        let (s, said) = load_or_older(&d).unwrap();
        assert!(s.objects.len() == 1 && s.roads[0].nodes.len() == 2 && said.unwrap().starts_with("2 parts"));
        save(&s, &d, false).unwrap();
        assert_eq!(std::fs::read_to_string(versions(&d)[0].1.join("map.json")).unwrap(), v.to_string());
        assert!(load_or_older(&d).unwrap().1.is_none());
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn one_editor_a_map() {
        let d = tmp("held");
        let a = hold(&d).unwrap();
        assert!(cfg!(not(windows)) || hold(&d).is_none());
        drop(a);
        assert!(hold(&d).is_some() && !d.join("editor.lock").exists());
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn what_is_no_number_does_not_lose_the_thing() {
        let d = tmp("nan");
        let mut s = State::blank("m", "M", None);
        s.add(Object::new("pit_spot", Vec3::new(f32::NAN, 1.0, f32::INFINITY), f32::NAN));
        save(&s, &d, false).unwrap();
        assert_eq!(load(&d).unwrap().objects.len(), 1);
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn right_is_minus_x_looking_along_z() {
        assert!((right_of(dir_of(0.0)) - Vec3::NEG_X).length() < 1e-6);
        assert!((yaw_of(Vec3::new(1.0, 0.0, 0.0)) - 90.0).abs() < 1e-4);
        let mut o = Object::new("start_line", Vec3::ZERO, 0.0);
        o.set("left", vec(Vec3::X * 4.0));
        o.set("right", vec(Vec3::X * -4.0));
        o.turn(Vec3::ZERO, 90.0);
        // facing +x now: right is +z
        assert!((o.v("right").unwrap() - Vec3::new(0.0, 0.0, 4.0)).length() < 2e-3, "{:?}", o.x);
        assert!((right_of(dir_of(o.yaw)) - Vec3::Z).length() < 1e-5);
    }
}
