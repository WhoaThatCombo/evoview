//! Roads, houses and woods from an OpenStreetMap export (.osm, its XML), in
//! metres round a place on earth. Only a file is read, nothing is fetched.

use super::land::{local, LatLon};
use super::library::Library;
use super::project::{dir_of, yaw_of, Junction, Node, Object, Road};
use super::roads::{Preset, PRESETS};
use super::things::inside;
use glam::{Vec2, Vec3};
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

#[derive(Clone, Debug, Default)]
pub struct Way {
    pub nodes: Vec<i64>,
    pub tags: HashMap<String, String>,
}

/// An area made of several ways: round it, and round what is not in it.
#[derive(Clone, Debug, Default)]
pub struct Area {
    pub tags: HashMap<String, String>,
    pub outer: Vec<i64>,
    pub inner: Vec<i64>,
}

#[derive(Clone, Debug, Default)]
pub struct Osm {
    pub nodes: HashMap<i64, LatLon>,
    /// (kept by number: one file always gives the same roads)
    pub ways: BTreeMap<i64, Way>,
    /// areas made of several ways
    pub areas: Vec<Area>,
    /// crossings with lights, stop signs
    pub signs: HashMap<i64, String>,
    /// petrol stations drawn as a point
    pub fuel: Vec<i64>,
}

impl Way {
    fn tag(&self, k: &str) -> &str {
        self.tags.get(k).map_or("", |s| s.as_str())
    }

    fn yes(&self, k: &str) -> bool {
        matches!(self.tag(k), "yes" | "true" | "1")
    }
}

/// `&amp;` and friends.
fn text(s: &str) -> String {
    if !s.contains('&') {
        return s.into();
    }
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(i) = rest.find('&') {
        out.push_str(&rest[..i]);
        rest = &rest[i..];
        let Some(e) = rest.char_indices().take(12).find(|c| c.1 == ';').map(|c| c.0) else { break };
        let c = match &rest[1..e] {
            "amp" => Some('&'), "lt" => Some('<'), "gt" => Some('>'), "quot" => Some('"'), "apos" => Some('\''),
            n => n.strip_prefix("#x").map(|h| u32::from_str_radix(h, 16).ok()).or_else(|| n.strip_prefix('#').map(|d| d.parse().ok())).flatten().and_then(char::from_u32),
        };
        match c { Some(c) => out.push(c), None => out.push_str(&rest[..=e]) }
        rest = &rest[e + 1..];
    }
    out.push_str(rest);
    out
}

/// The attributes of a tag's inside: name="value" ...
fn attrs<'a>(mut s: &'a str, mut f: impl FnMut(&'a str, &'a str)) {
    while let Some(e) = s.find('=') {
        let k = s[..e].trim();
        let r = s[e + 1..].trim_start();
        let Some(q) = r.chars().next().filter(|c| *c == '"' || *c == '\'') else { return };
        let Some(end) = r[1..].find(q) else { return };
        f(k, &r[1..1 + end]);
        s = &r[end + 2..];
    }
}

pub fn read(b: &[u8]) -> Result<Osm, String> {
    let t = std::str::from_utf8(b).map(std::borrow::Cow::Borrowed).unwrap_or_else(|_| String::from_utf8_lossy(b));
    if !t.trim_start_matches('\u{feff}').trim_start().starts_with('<') || !t.contains("<osm") {
        return Err("This is no .osm file (the XML that OpenStreetMap's Export gives)".into());
    }
    let mut o = Osm::default();
    enum In {
        Node(i64),
        Way(i64, Way),
        Rel(Area),
        Not,
    }
    let mut now = In::Not;
    let mut rest: &str = &t;
    while let Some(i) = rest.find('<') {
        rest = &rest[i + 1..];
        if rest.starts_with("!--") {
            rest = rest.find("-->").map_or("", |e| &rest[e + 3..]);
            continue;
        }
        // (a > inside a value does not end the tag)
        let mut q = None;
        let Some(end) = rest.bytes().position(|c| match (q, c) {
            (None, b'>') => true,
            (None, b'"' | b'\'') => { q = Some(c); false }
            (Some(x), c) if x == c => { q = None; false }
            _ => false,
        }) else { break };
        let tag = &rest[..end];
        rest = &rest[end + 1..];
        let alone = tag.ends_with('/');
        let tag = tag.trim_end_matches('/');
        let (name, inside) = tag.split_once(|c: char| c.is_whitespace()).unwrap_or((tag, ""));
        match name {
            "node" => {
                let (mut id, mut lat, mut lon) = (None, None, None);
                attrs(inside, |k, v| match k { "id" => id = v.parse().ok(), "lat" => lat = v.parse::<f64>().ok(), "lon" => lon = v.parse::<f64>().ok(), _ => {} });
                if let (Some(id), Some(lat), Some(lon)) = (id, lat, lon) {
                    if lat.abs() <= 90.0 && lon.abs() <= 180.0 {
                        o.nodes.insert(id, LatLon { lat, lon });
                    }
                    now = if alone { In::Not } else { In::Node(id) };
                }
            }
            "way" | "relation" => {
                let mut id = 0;
                attrs(inside, |k, v| if k == "id" { id = v.parse().unwrap_or(0) });
                now = if alone { In::Not } else if name == "way" { In::Way(id, Way::default()) } else { In::Rel(Area::default()) };
            }
            "nd" => if let In::Way(_, w) = &mut now {
                attrs(inside, |k, v| if let ("ref", Ok(n)) = (k, v.parse()) { w.nodes.push(n) });
            },
            "member" => if let In::Rel(m) = &mut now {
                let (mut way, mut id, mut role) = (false, 0, "");
                attrs(inside, |k, v| match k { "type" => way = v == "way", "ref" => id = v.parse().unwrap_or(0), "role" => role = v, _ => {} });
                if way {
                    match role { "outer" | "" => m.outer.push(id), "inner" => m.inner.push(id), _ => {} }
                }
            },
            "tag" => {
                let (mut key, mut val) = ("", "");
                attrs(inside, |k, v| match k { "k" => key = v, "v" => val = v, _ => {} });
                match &mut now {
                    In::Way(_, w) => { w.tags.insert(text(key), text(val)); }
                    In::Rel(a) => { a.tags.insert(text(key), text(val)); }
                    In::Node(id) if key == "highway" && matches!(val, "traffic_signals" | "stop" | "give_way" | "mini_roundabout") => { o.signs.insert(*id, val.into()); }
                    In::Node(id) if key == "amenity" && val == "fuel" => o.fuel.push(*id),
                    _ => {}
                }
            }
            "/node" => now = In::Not,
            "/way" => if let In::Way(id, w) = std::mem::replace(&mut now, In::Not) {
                if w.nodes.len() > 1 {
                    o.ways.insert(id, w);
                }
            },
            "/relation" => if let In::Rel(a) = std::mem::replace(&mut now, In::Not) {
                if a.tags.get("type").is_some_and(|t| t == "multipolygon" || t == "boundary") {
                    o.areas.push(a);
                }
            },
            _ => {}
        }
    }
    if o.ways.is_empty() {
        return Err("There are no roads or areas in this .osm file".into());
    }
    Ok(o)
}

/// What of a file is brought in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Take {
    /// 0: main roads, 1: all roads, 2: with yards' and field tracks
    pub roads: u8,
    pub houses: bool,
    pub woods: bool,
    /// lakes, rivers, streams
    pub water: bool,
    /// from the middle to a side of the square taken, metres
    pub reach: f32,
}

impl Default for Take {
    fn default() -> Take {
        Take { roads: 1, houses: true, woods: true, water: true, reach: 1000.0 }
    }
}

/// What came out of it: heights are all 0, `Core::lay_roads` sets them.
#[derive(Default)]
pub struct Made {
    pub roads: Vec<Road>,
    pub junctions: Vec<Junction>,
    pub objects: Vec<Object>,
    /// ground kinds over areas
    pub paint: Vec<(u8, Vec<Vec3>)>,
    /// where houses stand close together
    pub town: Option<Town>,
    /// the longest race track, if there is one
    pub race: Option<String>,
    pub notes: Vec<String>,
}

/// How much a road matters: smaller is more; None: not for cars.
fn rank(w: &Way) -> Option<u8> {
    let r = match w.tag("highway") {
        "raceway" => 0,
        "motorway" | "trunk" => 1,
        "motorway_link" | "trunk_link" | "primary" => 2,
        "primary_link" | "secondary" | "secondary_link" => 3,
        "tertiary" | "tertiary_link" => 4,
        "unclassified" | "residential" | "living_street" | "road" => 5,
        "service" => 6,
        "track" => 7,
        _ => return None,
    };
    let no = |k: &str| matches!(w.tag(k), "no" | "private" if k != "access") || (k == "access" && w.tag(k) == "no");
    (!w.yes("area") && !no("motor_vehicle") && !no("access")).then_some(r)
}

pub fn most_rank(take: u8) -> u8 {
    match take { 0 => 4, 1 => 5, _ => 7 }
}

impl Osm {
    /// The middle of what matters: the race track, else all roads.
    pub fn centre(&self) -> Option<LatLon> {
        let of = |f: &dyn Fn(&Way) -> bool| {
            let (mut a, mut b, mut n) = (LatLon { lat: 90.0, lon: 180.0 }, LatLon { lat: -90.0, lon: -180.0 }, 0);
            for p in self.ways.values().filter(|w| f(w)).flat_map(|w| &w.nodes).filter_map(|n| self.nodes.get(n)) {
                a = LatLon { lat: a.lat.min(p.lat), lon: a.lon.min(p.lon) };
                b = LatLon { lat: b.lat.max(p.lat), lon: b.lon.max(p.lon) };
                n += 1;
            }
            (n > 1).then(|| LatLon { lat: (a.lat + b.lat) * 0.5, lon: (a.lon + b.lon) * 0.5 })
        };
        of(&|w| rank(w) == Some(0)).or_else(|| of(&|w| rank(w).is_some())).or_else(|| of(&|_| true))
    }

    /// Is there a coast within reach? (A wood or a park in the file can
    /// bring one along that lies far away.)
    pub fn coast(&self, c: LatLon, reach: f32) -> bool {
        self.ways.values().filter(|w| w.tag("natural") == "coastline").flat_map(|w| &w.nodes).filter_map(|n| self.place(*n, c)).any(|p| p.abs().max_element() < reach)
    }

    /// The coast in and just round a map of `half` metres to its edge.
    pub fn shore(&self, c: LatLon, half: f32) -> Option<Shore> {
        let mut l: Vec<(Vec2, Vec2)> = Vec::new();
        for w in self.ways.values().filter(|w| w.tag("natural") == "coastline") {
            let p: Vec<Vec2> = w.nodes.iter().filter_map(|n| self.place(*n, c)).collect();
            l.extend(p.windows(2).map(|q| (q[0], q[1])).filter(|(a, b)| a != b && a.min(*b).max_element() < half + 300.0 && a.max(*b).min_element() > -half - 300.0));
        }
        (!l.is_empty()).then(|| Shore::of(&l, half))
    }

    /// From the middle to the farthest road, metres.
    pub fn reach(&self, c: LatLon) -> f32 {
        self.ways.values().filter(|w| rank(w).is_some()).flat_map(|w| &w.nodes).filter_map(|n| self.nodes.get(n)).map(|p| {
            let (e, n) = local(*p, c);
            e.abs().max(n.abs()) as f32
        }).fold(0.0, f32::max)
    }

    /// Roads, houses, woods within reach.
    pub fn count(&self, c: LatLon, take: &Take) -> (usize, usize, usize) {
        let near = |w: &Way| w.nodes.iter().filter_map(|n| self.nodes.get(n)).any(|p| { let (e, n) = local(*p, c); e.abs().max(n.abs()) as f32 <= take.reach });
        let n = |f: &dyn Fn(&Way) -> bool| self.ways.values().filter(|w| f(w) && near(w)).count();
        (n(&|w| rank(w).is_some_and(|r| r <= most_rank(take.roads))), n(&|w| w.tags.contains_key("building")), n(&|w| wood(&w.tags)) + self.areas.iter().filter(|a| wood(&a.tags)).count())
    }

    /// Metres east (+x) and south (+z) of the middle.
    pub fn place(&self, n: i64, c: LatLon) -> Option<Vec2> {
        let (e, no) = local(*self.nodes.get(&n)?, c);
        Some(Vec2::new(e as f32, -no as f32))
    }
}

/// Metres from the coast, every few metres of the map: out at sea they are
/// positive, on land negative.
pub struct Shore {
    n: usize,
    cell: f32,
    half: f32,
    d: Vec<f32>,
}

impl Shore {
    /// `l`: pieces of the coast. Whoever follows one has the sea on the right.
    fn of(l: &[(Vec2, Vec2)], half: f32) -> Shore {
        let cell = (half / 150.0).max(10.0);
        let n = (2.0 * half / cell).ceil() as usize + 1;
        let mut d = vec![0.0f32; n * n];
        let at = |p: Vec2| {
            // (past a corner two pieces are as near: the one seen more from
            // the side tells)
            let mut best = (f32::INFINITY, 0.0f32);
            for (a, b) in l {
                let v = *b - *a;
                let e = p - *a - v * ((p - *a).dot(v) / v.length_squared()).clamp(0.0, 1.0);
                let (far, side) = (e.length_squared(), v.perp_dot(p - *a) / v.length());
                if far < best.0 * 0.9999 || (far < best.0 * 1.0001 && side.abs() > best.1.abs()) {
                    best = (far, side);
                }
            }
            best.0.sqrt().copysign(best.1)
        };
        std::thread::scope(|s| {
            for (k, part) in d.chunks_mut(n.div_ceil(3) * n).enumerate() {
                let at = &at;
                s.spawn(move || part.iter_mut().enumerate().for_each(|(i, o)| {
                    let (x, z) = (i % n, k * n.div_ceil(3) + i / n);
                    *o = at(Vec2::new(x as f32, z as f32) * cell - half);
                }));
            }
        });
        Shore { n, cell, half, d }
    }

    pub fn at(&self, p: Vec2) -> f32 {
        let q = ((p + self.half) / self.cell).clamp(Vec2::ZERO, Vec2::splat(self.n as f32 - 1.001));
        let (i, j, f) = (q.x as usize, q.y as usize, q.fract());
        let g = |a: usize, b: usize| self.d[(j + b).min(self.n - 1) * self.n + (i + a).min(self.n - 1)];
        (g(0, 0) * (1.0 - f.x) + g(1, 0) * f.x) * (1.0 - f.y) + (g(0, 1) * (1.0 - f.x) + g(1, 1) * f.x) * f.y
    }

    /// Most height maps have the sea as land at level 0, with noise on it, and
    /// the quays of a harbour no higher: the sea gets its bed, they get dry.
    pub fn settle(&self, t: &mut super::terrain::Terrain, sea: f32) {
        t.edit(Vec2::splat(-1.0e6), Vec2::splat(1.0e6), |p, _, _, h, k| {
            let s = self.at(p);
            if s > 0.0 {
                let bed = sea - (0.6 + 0.06 * s).min(8.0);
                if *h > bed {
                    // (a cliff is not cut off: a height map is too coarse for where it ends)
                    *h += (bed - *h) * (s / 12.0).min(1.0);
                    if *k == 0 {
                        *k = 4;
                    }
                }
            } else if *h > sea - 3.0 {
                *h = h.max(sea + (0.3 - 0.07 * s).min(1.3));
            }
        });
    }
}

fn wood(t: &HashMap<String, String>) -> bool {
    let g = |k: &str| t.get(k).map_or("", |s| s.as_str());
    matches!(g("landuse"), "forest") || matches!(g("natural"), "wood" | "scrub")
}

/// The ground kind of an area.
fn ground_kind(t: &HashMap<String, String>) -> Option<u8> {
    let g = |k: &str| t.get(k).map_or("", |s| s.as_str());
    Some(match (g("landuse"), g("natural"), g("amenity")) {
        ("forest", ..) | (_, "wood", _) => 8,
        ("farmland" | "farmyard" | "vineyard" | "orchard", ..) => 1,
        (_, "sand" | "beach" | "dune", _) => 4,
        (_, "bare_rock" | "scree" | "cliff", _) => 5,
        (_, "heath" | "scrub", _) => 1,
        (_, _, "parking") => 6,
        ("quarry" | "railway", ..) => 3,
        ("industrial" | "commercial" | "retail", ..) => 6,
        // (so a park in the middle of a city stays one)
        ("grass" | "meadow" | "cemetery" | "village_green" | "recreation_ground" | "allotments", ..) | (_, "grassland", _) => 0,
        _ if g("place") == "square" => 7,
        _ if matches!(g("leisure"), "park" | "garden" | "golf_course" | "pitch" | "playground" | "dog_park") => if matches!(g("surface"), "asphalt" | "concrete" | "tartan" | "acrylic") { 6 } else { 0 },
        _ => return None,
    })
}

/// A pavement and a hand's breadth, metres.
pub const PAVEMENT: f32 = 2.3;

/// How much of the land round a point houses stand on, 0..1. Where that is a
/// lot there are no lawns between them but yards, lanes and pavements.
pub struct Town {
    n: usize,
    r: f32,
    share: Vec<f32>,
}

impl Town {
    const CELL: f32 = 8.0;
    /// Half the side of the square a share is of, cells.
    const ROUND: usize = 4;
    /// From here on it is a town. Houses with gardens cover a tenth to a
    /// fifth of the land, old towns and city blocks a third to a half.
    const DENSE: f32 = 0.25;

    /// `l`: the outlines of the houses, `r`: metres from the middle.
    pub fn of(l: &[&[Vec2]], r: f32) -> Town {
        let n = (2.0 * r / Self::CELL).ceil() as usize + 1;
        let mut on = vec![0.0f32; n * n];
        for p in l {
            let (lo, hi) = p.iter().fold((Vec2::MAX, Vec2::MIN), |a, q| (a.0.min(*q), a.1.max(*q)));
            // (a house is often smaller than a cell: its area goes to the cells it touches)
            let c = |v: f32| (((v + r) / Self::CELL).floor().max(0.0) as usize).min(n - 1);
            let (x, z) = (c(lo.x)..=c(hi.x), c(lo.y)..=c(hi.y));
            let each = area(p) / (x.clone().count() * z.clone().count()) as f32 / (Self::CELL * Self::CELL);
            z.for_each(|j| x.clone().for_each(|i| on[j * n + i] += each));
        }
        on.iter_mut().for_each(|v| *v = v.min(1.0));
        // a mean along the rows, then along the columns
        for flip in [false, true] {
            let at = |a: usize, b: usize| if flip { b * n + a } else { a * n + b };
            let mut out = vec![0.0f32; n * n];
            for a in 0..n {
                for b in 0..n {
                    let (from, to) = (b.saturating_sub(Self::ROUND), (b + Self::ROUND).min(n - 1));
                    out[at(a, b)] = (from..=to).map(|q| on[at(a, q)]).sum::<f32>() / (to - from + 1) as f32;
                }
            }
            on = out;
        }
        Town { n, r, share: on }
    }

    /// How much of a town it is there: 0 outside, 1 inside, smoothly.
    pub fn much(&self, p: Vec2) -> f32 {
        let c = |v: f32| (v + self.r) / Self::CELL - 0.5;
        let (x, z) = (c(p.x), c(p.y));
        if self.n < 2 || x < 0.0 || z < 0.0 || x >= (self.n - 1) as f32 || z >= (self.n - 1) as f32 {
            return 0.0;
        }
        let (i, j) = (x as usize, z as usize);
        let (u, v) = (x - i as f32, z - j as f32);
        let q = |a: usize, b: usize| self.share[(j + b) * self.n + i + a];
        let s = (q(0, 0) * (1.0 - u) + q(1, 0) * u) * (1.0 - v) + (q(0, 1) * (1.0 - u) + q(1, 1) * u) * v;
        let t = ((s - Self::DENSE * 0.6) / (Self::DENSE * 0.5)).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }

    pub fn at(&self, p: Vec2) -> bool {
        let c = |v: f32| (v + self.r) / Self::CELL;
        let (i, j) = (c(p.x), c(p.y));
        i >= 0.0 && j >= 0.0 && (i as usize) < self.n && (j as usize) < self.n && self.share[j as usize * self.n + i as usize] >= Self::DENSE
    }
}

/// "7.5", "24'", "7,5 m" in metres.
pub fn metres(s: &str) -> Option<f32> {
    let n: String = s.chars().take_while(|c| c.is_ascii_digit() || matches!(c, '.' | ',')).collect();
    let v: f32 = n.replace(',', ".").parse().ok()?;
    Some(if s.contains('\'') || s.contains("ft") { v * 0.3048 } else { v })
}

fn preset(id: &str) -> &'static Preset {
    PRESETS.iter().find(|p| p.id == id).unwrap_or(&PRESETS[1])
}

/// Its names, the best first. In another script than ours its Latin one comes
/// first: the game's own list shows these names.
fn called(w: &Way) -> Vec<&str> {
    let own = w.tag("name");
    if own.chars().all(|c| (c as u32) < 0x370) {
        return vec![own, w.tag("ref")];
    }
    vec![w.tag("name:en"), w.tag("int_name"), w.tag("name:ja_rm"), w.tag("name:ja-Latn"), w.tag("name:ko-Latn"), w.tag("ref"), own]
}

/// A curve through the points of a long straight and the bend after it swings
/// out to the other side before the bend: 2.7 m in a street of San Francisco.
/// Points shortly before and after a bend hold the straight.
fn straight(l: &mut Line, p: Vec<Vec2>, joins: Vec<bool>, keep: Vec<bool>, shut: bool) -> (Vec<Vec2>, Vec<bool>, Vec<bool>) {
    const LONG: f32 = 42.0;
    let k: Vec<usize> = (0..p.len()).filter(|i| keep[*i]).collect();
    let m = k.len();
    if m < 3 {
        return (p, joins, keep);
    }
    // (how much it bends at a kept point, radians)
    let bend = |i: usize| -> f32 {
        if !shut && (i == 0 || i + 1 == m) {
            return 0.0;
        }
        let (a, b, c) = (p[k[(i + m - 1) % m]], p[k[i]], p[k[(i + 1) % m]]);
        let t = (b - a).angle_to(c - b).abs();
        // (a real corner ends both straights by itself)
        if t > 1.04 && !joins[k[i]] { 0.0 } else { t }
    };
    let (mut q, mut j, mut on, mut n, mut bridge): (Vec<Vec2>, Vec<bool>, Vec<bool>, Vec<i64>, Vec<u8>) = Default::default();
    for i in 0..m {
        let to = if i + 1 < m { k[i + 1] } else { p.len() };
        for t in k[i]..to {
            (q.push(p[t]), j.push(joins[t]), on.push(keep[t]), n.push(l.n[t]), bridge.push(l.bridge[t]));
        }
        if i + 1 == m && !shut {
            break;
        }
        let (a, b) = (p[k[i]], p[k[(i + 1) % m]]);
        let long = a.distance(b);
        if long < LONG {
            continue;
        }
        let (x, y) = (bend(i), bend((i + 1) % m));
        let at = 0.3 * long.min(60.0);
        for (s, need) in [(at, x), (long - at, y)] {
            if need > 0.035 {
                (q.push(a.lerp(b, s / long)), j.push(false), on.push(true), n.push(i64::MIN), bridge.push(l.bridge[to - 1]));
            }
        }
    }
    (l.n, l.bridge) = (n, bridge);
    (q, j, on)
}

/// A road of the map with what its tags say.
fn road_of(w: &Way) -> Road {
    let h = w.tag("highway");
    let way1 = w.yes("oneway") || w.tag("oneway") == "-1" || matches!(h, "motorway" | "motorway_link") || matches!(w.tag("junction"), "roundabout" | "circular") || h == "raceway";
    let lanes: Option<u32> = w.tag("lanes").parse().ok().filter(|n| (1..=8).contains(n));
    let loose = matches!(w.tag("surface"), "gravel" | "unpaved" | "ground" | "dirt" | "earth" | "grass" | "fine_gravel" | "compacted" | "sand" | "mud" | "pebblestone") || (h == "track" && w.tag("surface").is_empty() && w.tag("tracktype") != "grade1");
    let town = matches!(h, "residential" | "living_street") || matches!(w.tag("sidewalk"), "both" | "left" | "right" | "yes") || (w.yes("lit") && !matches!(h, "motorway" | "trunk" | "raceway"));
    let p = match h {
        "raceway" => preset("race"),
        "motorway" | "trunk" if way1 => preset("motorway"),
        _ if loose => preset("gravel"),
        "service" | "track" => preset("narrow"),
        _ if town => preset("city"),
        _ => preset("two_lane"),
    };
    let mut r = p.road("");
    let n = lanes.unwrap_or(match h { "motorway" | "trunk" if way1 => 2, "raceway" => 1, _ if way1 => 1, "service" | "track" => 1, _ => 2 });
    let each = if matches!(h, "motorway" | "trunk") { 3.6 } else { 3.1 };
    let by_class = match h {
        "raceway" => 12.0, "motorway" | "trunk" => n as f32 * each + 2.5, "service" => 4.2, "track" => 3.4, "living_street" => 5.0,
        "residential" | "unclassified" => (n as f32 * 2.9).max(4.0), "primary" | "secondary" => n as f32 * 3.4 + 0.6, _ => n as f32 * each + if way1 { 1.0 } else { 0.3 },
    };
    let width = metres(w.tag("width")).filter(|v| (2.5..=30.0).contains(v)).unwrap_or(by_class).clamp(3.0, 30.0);
    r.nodes = vec![Node::at(Vec3::ZERO, (width * 10.0).round() / 10.0)];
    r.lanes = if way1 { (n.min(3), 0) } else { ((n / 2).max(1), (n / 2).max(1)) };
    if h != "raceway" {
        r.markings = if width < 5.2 || loose { "none" } else if way1 { if n > 1 { "one_way" } else { "edge_lines" } } else { "two_lane" }.into();
        r.shape_terrain = if rank(w).unwrap_or(9) <= 3 { 14.0 } else { 8.0 };
    }
    let speed = w.tag("maxspeed");
    if let Some(v) = metres(speed).filter(|v| (5.0..=300.0).contains(v)) {
        r.speed_kmh = if speed.contains("mph") { (v * 1.609).round() } else { v };
    } else if h == "residential" || town {
        r.speed_kmh = 50.0;
    }
    r.traffic = !matches!(h, "raceway" | "track" | "service");
    // (two cars need 4.5 m; a lane narrower than that has none)
    if r.traffic && !way1 {
        if width >= 3.8 { r.nodes[0].width = r.nodes[0].width.max(4.5); } else { r.traffic = false; }
    }
    r.name = called(w).into_iter().find(|s| !s.is_empty()).map_or_else(|| match h {
        "raceway" => "Race track", "motorway" => "Motorway", "service" => "Yard road", "track" => "Field track", "motorway_link" | "trunk_link" | "primary_link" => "Slip road", _ => "Road",
    }.to_string(), |s| s.to_string());
    r
}

/// A run of points on its way to become a road.
struct Line {
    way: Way,
    rank: u8,
    n: Vec<i64>,
    /// what the piece after point i is: 0 plain, 1 a bridge, 2 a tunnel, 3
    /// and more one that lies so many floors deeper
    bridge: Vec<u8>,
}

impl Line {
    fn turned(&mut self) {
        self.n.reverse();
        self.bridge.reverse();
        if self.bridge.len() > 1 {
            self.bridge.rotate_left(1);
        }
    }
}

/// A roundabout no wider than a street with its pavements is a plain
/// crossing: there is no room on the ring between the roads that meet it.
fn tiny_rings(lines: &mut Vec<Line>, at: &mut HashMap<i64, Vec2>) {
    const WIDE: f32 = 18.0;
    let ring = |l: &Line| l.rank != 0 && l.way.tag("junction") == "roundabout";
    // (one ring may be drawn in several pieces)
    let mut sets: Vec<BTreeSet<i64>> = Vec::new();
    for l in lines.iter().filter(|l| ring(l)) {
        let mut one: BTreeSet<i64> = l.n.iter().copied().collect();
        sets.retain(|s| { let touch = !s.is_disjoint(&one); if touch { one.extend(s) } !touch });
        sets.push(one);
    }
    sets.retain(|s| {
        let (lo, hi) = s.iter().fold((Vec2::MAX, Vec2::MIN), |b, n| (b.0.min(at[n]), b.1.max(at[n])));
        (hi - lo).max_element() < WIDE
    });
    if sets.is_empty() {
        return;
    }
    let mut of: HashMap<i64, i64> = HashMap::new();
    for s in &sets {
        let a = *s.first().unwrap();
        let mid = s.iter().map(|n| at[n]).sum::<Vec2>() / s.len() as f32;
        s.iter().for_each(|n| { of.insert(*n, a); });
        at.insert(a, mid);
    }
    lines.retain(|l| !(ring(l) && of.contains_key(&l.n[0])));
    for l in lines.iter_mut() {
        l.n.iter_mut().for_each(|n| *n = *of.get(n).unwrap_or(n));
        for i in (1..l.n.len()).rev() {
            if l.n[i] == l.n[i - 1] {
                l.n.remove(i);
                l.bridge.remove(i - 1);
            }
        }
    }
    lines.retain(|l| l.n.len() > 1);
}

/// Crossings so near each other that a street's tarmac would lie on the next
/// one's become one, in their middle: where two one way streets cross two
/// others, or a side street meets the main road beside another one.
fn join_close(lines: &mut Vec<Line>, at: &mut HashMap<i64, Vec2>) {
    /// so far apart along a road, metres
    const NEAR: f32 = 12.0;
    /// and so far all in all
    const WIDE: f32 = 16.0;
    let mut arms: HashMap<i64, usize> = HashMap::new();
    let mut stay: HashSet<i64> = HashSet::new();
    for l in lines.iter() {
        let keep = l.rank == 0 || l.way.tag("junction") == "roundabout";
        for (k, n) in l.n.iter().enumerate() {
            *arms.entry(*n).or_default() += if k == 0 || k + 1 == l.n.len() { 1 } else { 2 };
            if keep {
                stay.insert(*n);
            }
        }
    }
    let meets = |n: &i64| arms[n] > 2 && !stay.contains(n);
    // (from one crossing of a line to the next: how far, by which points)
    let hops = |l: &Line, at: &HashMap<i64, Vec2>| -> Vec<(f32, usize, usize)> {
        let mut out = Vec::new();
        let mut last: Option<usize> = None;
        for i in 0..l.n.len() {
            if arms[&l.n[i]] > 2 {
                if let Some(j) = last {
                    if l.bridge[j..i].iter().all(|b| *b == 0) {
                        out.push((l.n[j..=i].windows(2).map(|w| at[&w[0]].distance(at[&w[1]])).sum(), j, i));
                    }
                }
                last = Some(i);
            }
        }
        out
    };
    let mut pairs: Vec<(f32, i64, i64)> = lines.iter().flat_map(|l| hops(l, at).into_iter().map(|(d, j, i)| (d, l.n[j].min(l.n[i]), l.n[j].max(l.n[i]))).collect::<Vec<_>>())
        .filter(|(d, a, b)| *d < NEAR && a != b && meets(a) && meets(b)).collect();
    if pairs.is_empty() {
        return;
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
    let mut of: HashMap<i64, i64> = HashMap::new();
    let mut all: BTreeMap<i64, Vec<i64>> = BTreeMap::new();
    for (_, a, b) in pairs {
        let (a, b) = (*of.get(&a).unwrap_or(&a), *of.get(&b).unwrap_or(&b));
        if a == b {
            continue;
        }
        let mut l = all.get(&a).cloned().unwrap_or_else(|| vec![a]);
        l.extend(all.get(&b).cloned().unwrap_or_else(|| vec![b]));
        if l.iter().any(|p| l.iter().any(|q| at[p].distance(at[q]) > WIDE)) {
            continue;
        }
        all.remove(&b);
        l.iter().for_each(|n| { of.insert(*n, a); });
        all.insert(a, l);
    }
    // (the pieces between them go)
    for l in lines.iter_mut() {
        let gone: Vec<(usize, usize)> = hops(l, at).into_iter().filter(|(d, j, i)| *d < WIDE * 1.5 && of.get(&l.n[*j]).is_some_and(|a| of.get(&l.n[*i]) == Some(a))).map(|h| (h.1, h.2)).collect();
        for (j, i) in gone.into_iter().rev() {
            l.bridge[j] = l.bridge[i];
            l.n.drain(j + 1..=i);
            l.bridge.drain(j + 1..=i);
        }
        l.n.iter_mut().for_each(|n| *n = *of.get(n).unwrap_or(n));
    }
    lines.retain(|l| l.n.len() > 1);
    for (a, l) in &all {
        let mid = l.iter().map(|n| at[n]).sum::<Vec2>() / l.len() as f32;
        at.insert(*a, mid);
    }
}

/// Two streets from one crossing to the same next one, so near each other that
/// their tarmac overlaps (the ways round a traffic island), become one. Two
/// one way streets against each other: one with both ways.
fn join_beside(lines: &mut Vec<Line>, at: &HashMap<i64, Vec2>) {
    const NEAR: f32 = 6.0;
    let mut arms: HashMap<i64, usize> = HashMap::new();
    for l in lines.iter() {
        for (k, n) in l.n.iter().enumerate() {
            *arms.entry(*n).or_default() += if k == 0 || k + 1 == l.n.len() { 1 } else { 2 };
        }
    }
    // (between two crossings: line, from its point, to its point)
    let mut hops: BTreeMap<(i64, i64), Vec<(usize, usize, usize)>> = BTreeMap::new();
    for (k, l) in lines.iter().enumerate().filter(|(_, l)| l.rank != 0 && l.way.tag("junction") != "roundabout") {
        let mut last: Option<usize> = None;
        for i in (0..l.n.len()).filter(|i| arms[&l.n[*i]] > 2) {
            if let Some(j) = last {
                let (a, b) = (l.n[j], l.n[i]);
                if a != b {
                    hops.entry((a.min(b), a.max(b))).or_default().push((k, j, i));
                }
            }
            last = Some(i);
        }
    }
    let to = |p: Vec2, l: &[Vec2]| l.windows(2).map(|w| { let d = w[1] - w[0]; p.distance(w[0] + d * ((p - w[0]).dot(d) / d.length_squared().max(1e-6)).clamp(0.0, 1.0)) }).fold(f32::INFINITY, f32::min);
    // per line: pieces that go, pieces that get both ways
    let mut gone: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    let mut both: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    for l in hops.values().filter(|l| l.len() > 1) {
        let mut l = l.clone();
        l.sort_by_key(|h| (lines[h.0].rank, h.0, h.1));
        let path = |h: &(usize, usize, usize)| lines[h.0].n[h.1..=h.2].iter().map(|n| at[n]).collect::<Vec<_>>();
        let mut kept: Vec<(usize, usize, usize)> = Vec::new();
        for h in l {
            let p = path(&h);
            let same = kept.iter().find(|k| {
                let q = path(k);
                lines[h.0].bridge[h.1..h.2].iter().all(|b| *b == lines[k.0].bridge[k.1]) && p.iter().all(|x| to(*x, &q) < NEAR) && q.iter().all(|x| to(*x, &p) < NEAR)
            });
            match same {
                Some(k) => {
                    gone.entry(h.0).or_default().push((h.1, h.2));
                    let one = |i: usize| lines[i].way.yes("oneway");
                    if one(k.0) && (!one(h.0) || lines[k.0].n[k.1] != lines[h.0].n[h.1]) {
                        both.entry(k.0).or_default().push((k.1, k.2));
                    }
                }
                None => kept.push(h),
            }
        }
    }
    if gone.is_empty() {
        return;
    }
    let old = std::mem::take(lines);
    for (k, l) in old.into_iter().enumerate() {
        let (mut cuts, two) = (gone.remove(&k).unwrap_or_default(), both.remove(&k).unwrap_or_default());
        if cuts.is_empty() && two.is_empty() {
            lines.push(l);
            continue;
        }
        let drop = cuts.clone();
        cuts.extend(&two);
        cuts.sort_unstable();
        cuts.dedup();
        let mut from = 0;
        let part = |a: usize, b: usize| Line { way: l.way.clone(), rank: l.rank, n: l.n[a..=b].to_vec(), bridge: l.bridge[a..=b].to_vec() };
        for (a, b) in cuts {
            if a > from {
                lines.push(part(from, a));
            }
            if !drop.contains(&(a, b)) {
                let mut p = part(a, b);
                p.way.tags.insert("oneway".into(), "no".into());
                lines.push(p);
            }
            from = b;
        }
        if from + 1 < l.n.len() {
            lines.push(part(from, l.n.len() - 1));
        }
    }
}

/// Ends that go on into each other become one road.
fn merge(lines: Vec<Line>, at: &dyn Fn(i64) -> Vec2) -> Vec<Line> {
    let mut lines: Vec<Option<Line>> = lines.into_iter().map(Some).collect();
    let mut ends: BTreeMap<i64, Vec<usize>> = BTreeMap::new();
    let mut uses: HashMap<i64, usize> = HashMap::new();
    for (i, l) in lines.iter().enumerate() {
        let l = l.as_ref().unwrap();
        for (k, n) in l.n.iter().enumerate() {
            *uses.entry(*n).or_default() += if k == 0 || k + 1 == l.n.len() { 1 } else { 2 };
        }
        if l.n[0] != l.n[l.n.len() - 1] {
            ends.entry(l.n[0]).or_default().push(i);
            ends.entry(l.n[l.n.len() - 1]).or_default().push(i);
        }
    }
    let one = |w: &Way| w.yes("oneway") || w.tag("highway") == "motorway" || w.tag("junction") == "roundabout";
    let mut into: Vec<usize> = (0..lines.len()).collect();
    fn root(into: &[usize], mut i: usize) -> usize { while into[i] != i { i = into[i]; } i }
    for (node, list) in &ends {
        loop {
            // the two that go on into each other the straightest
            let mut live: Vec<usize> = list.iter().map(|i| root(&into, *i)).filter(|i| lines[*i].as_ref().is_some_and(|l| l.n[0] == *node || l.n[l.n.len() - 1] == *node)).collect();
            live.sort_unstable();
            live.dedup();
            let alone = uses[node] == 2;
            let mut best: Option<(f32, usize, usize)> = None;
            for (x, &a) in live.iter().enumerate() {
                for &b in &live[x + 1..] {
                    let (la, lb) = (lines[a].as_ref().unwrap(), lines[b].as_ref().unwrap());
                    if la.n[0] == la.n[la.n.len() - 1] || lb.n[0] == lb.n[lb.n.len() - 1] {
                        continue;
                    }
                    let away = |l: &Line| (at(if l.n[0] == *node { l.n[1] } else { l.n[l.n.len() - 2] }) - at(*node)).normalize_or_zero();
                    let turn = away(la).dot(away(lb));
                    let same = la.way.tag("highway") == lb.way.tag("highway") && one(&la.way) == one(&lb.way)
                        && (la.way.tag("name") == lb.way.tag("name") || la.way.tag("name").is_empty() || lb.way.tag("name").is_empty());
                    // one way roads: head to tail
                    let flow = !one(&la.way) || (la.n[0] == *node) != (lb.n[0] == *node);
                    let ring = |l: &Line| l.way.tag("junction") == "roundabout";
                    if same && flow && ring(la) == ring(lb) && turn < if alone { 0.5 } else { -0.7 } && best.map_or(true, |q| turn < q.0) {
                        best = Some((turn, a, b));
                    }
                }
            }
            let Some((_, a, b)) = best else { break };
            let (mut la, mut lb) = (lines[a].take().unwrap(), lines[b].take().unwrap());
            if one(&la.way) {
                if la.n[0] == *node {
                    std::mem::swap(&mut la, &mut lb);
                }
            } else {
                if la.n[0] == *node { la.turned(); }
                if lb.n[0] != *node { lb.turned(); }
            }
            let k = la.n.len() - 1;
            la.bridge[k] = lb.bridge[0];
            la.n.extend(&lb.n[1..]);
            la.bridge.extend(&lb.bridge[1..]);
            la.rank = la.rank.min(lb.rank);
            for (k, v) in lb.way.tags {
                la.way.tags.entry(k).or_insert(v);
            }
            lines[a] = Some(la);
            into[b] = a;
        }
    }
    lines.into_iter().flatten().collect()
}

/// Which points a line needs to stay within `off` metres of itself.
pub fn thin(p: &[Vec2], keep: &[bool], off: f32) -> Vec<bool> {
    let mut out = keep.to_vec();
    let n = p.len();
    (out[0], out[n - 1]) = (true, true);
    let mut todo: Vec<(usize, usize)> = Vec::new();
    let mut a = 0;
    for i in 1..n {
        if out[i] {
            todo.push((a, i));
            a = i;
        }
    }
    while let Some((a, b)) = todo.pop() {
        let d = p[b] - p[a];
        let far = (a + 1..b).map(|i| {
            let u = ((p[i] - p[a]).dot(d) / d.length_squared().max(1e-6)).clamp(0.0, 1.0);
            (p[i].distance(p[a] + d * u), i)
        }).max_by(|x, y| x.0.total_cmp(&y.0));
        if let Some((f, i)) = far.filter(|x| x.0 > off) {
            let _ = f;
            out[i] = true;
            todo.push((a, i));
            todo.push((i, b));
        }
    }
    out
}

/// Cuts an outline to a square round the middle.
pub fn cut(p: &[Vec2], r: f32) -> Vec<Vec2> {
    let mut p = p.to_vec();
    for (axis, sign) in [(0, 1.0f32), (0, -1.0), (1, 1.0), (1, -1.0)] {
        let d = |q: &Vec2| r - q[axis] * sign;
        let mut out = Vec::with_capacity(p.len() + 4);
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            let (da, db) = (d(&a), d(&b));
            if da >= 0.0 {
                out.push(a);
            }
            if (da >= 0.0) != (db >= 0.0) {
                out.push(a + (b - a) * (da / (da - db)));
            }
        }
        p = out;
        if p.len() < 3 {
            return Vec::new();
        }
    }
    p
}

pub fn area(p: &[Vec2]) -> f32 {
    (0..p.len()).map(|i| p[i].perp_dot(p[(i + 1) % p.len()])).sum::<f32>().abs() * 0.5
}

/// The smallest rectangle round an outline: middle, way of its long side,
/// long and short side.
fn rect(p: &[Vec2]) -> Option<(Vec2, Vec2, f32, f32)> {
    let mut best: Option<(f32, Vec2, Vec2, f32, f32)> = None;
    for i in 0..p.len() {
        let u = (p[(i + 1) % p.len()] - p[i]).normalize_or_zero();
        if u == Vec2::ZERO {
            continue;
        }
        let v = u.perp();
        let (a, b) = p.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), q| { let w = Vec2::new(q.dot(u), q.dot(v)); (a.min(w), b.max(w)) });
        let s = b - a;
        if best.map_or(true, |x| s.x * s.y < x.0) {
            let m = (a + b) * 0.5;
            best = Some((s.x * s.y, u * m.x + v * m.y, u, s.x, s.y));
        }
    }
    best.map(|(_, m, u, a, b)| if a >= b { (m, u, a, b) } else { (m, u.perp(), b, a) })
}

/// The file as things of the map round `c`. `busy`: ids in use.
pub fn make(o: &Osm, c: LatLon, take: &Take, lib: &Library, busy: &HashSet<String>) -> Made {
    let mut m = Made::default();
    let r = take.reach;
    let mut at: HashMap<i64, Vec2> = HashMap::new();
    for n in o.ways.values().flat_map(|w| &w.nodes) {
        if let Some(p) = o.place(*n, c) {
            at.insert(*n, p);
        }
    }
    let inside: HashSet<i64> = at.iter().filter(|(_, p)| p.x.abs() <= r && p.y.abs() <= r).map(|q| *q.0).collect();
    let within = |n: &i64| inside.contains(n);
    // ---- roads: what lies inside, in runs
    let mut lines: Vec<Line> = Vec::new();
    for w in o.ways.values() {
        let Some(k) = rank(w).filter(|k| *k <= most_rank(take.roads) || *k == 0) else { continue };
        let is = |k: &str| w.tags.contains_key(k) && w.tag(k) != "no";
        // (a way under a house is no tunnel through a hill)
        let bridge = if is("tunnel") && w.tag("tunnel") != "building_passage" { 1 + w.tag("layer").parse::<i32>().map_or(1, |n| (-n).clamp(1, 5)) as u8 } else { is("bridge") as u8 };
        let mut run: Vec<i64> = Vec::new();
        let mut flush = |run: &mut Vec<i64>| {
            run.dedup();
            if run.len() > 1 {
                let mut l = Line { way: w.clone(), rank: k, bridge: vec![bridge; run.len()], n: std::mem::take(run) };
                if w.tag("oneway") == "-1" {
                    l.turned();
                    l.way.tags.insert("oneway".into(), "yes".into());
                }
                lines.push(l);
            }
            run.clear();
        };
        for n in &w.nodes {
            if within(n) { run.push(*n) } else { flush(&mut run) }
        }
        flush(&mut run);
    }
    tiny_rings(&mut lines, &mut at);
    join_close(&mut lines, &mut at);
    join_beside(&mut lines, &at);
    let lines = merge(lines, &|n| at[&n]);
    let length = |l: &Line| l.n.windows(2).map(|w| at[&w[0]].distance(at[&w[1]])).sum::<f32>();
    // what is shared is a crossing
    let count = |lines: &[Line]| {
        let mut u: HashMap<i64, usize> = HashMap::new();
        for l in lines {
            let shut = l.n[0] == l.n[l.n.len() - 1];
            for n in &l.n[shut as usize..] {
                *u.entry(*n).or_default() += 1;
            }
        }
        u
    };
    // stubs into nothing are left out, then the least roads when it is too much
    let u = count(&lines);
    let mut lines: Vec<Line> = lines.into_iter().filter(|l| {
        let free = |n: i64| u[&n] < 2;
        length(l) >= if l.rank >= 5 && (free(l.n[0]) || free(l.n[l.n.len() - 1])) { 25.0 } else { 6.0 }
    }).collect();
    lines.sort_by(|a, b| (a.rank, a.n[0]).cmp(&(b.rank, b.n[0])));
    let (mut sum, all) = (0.0, lines.iter().map(&length).sum::<f32>());
    const MOST: f32 = 90_000.0;
    lines.retain(|l| { sum += length(l); sum <= MOST });
    if all > MOST {
        m.notes.push(format!("{:.0} km of roads are too much for one map: the first {:.0} km were taken, the main roads first. A smaller area brings all of them", all / 1000.0, MOST / 1000.0));
    }
    let u = count(&lines);
    let mut next = 1;
    let mut id = |p: &str| loop {
        let s = format!("{p}{next}");
        next += 1;
        if !busy.contains(&s) {
            return s;
        }
    };
    // (crossing -> the roads there, by which point)
    let mut meets: BTreeMap<i64, Vec<(String, serde_json::Value)>> = BTreeMap::new();
    let mut race: Option<(f32, String)> = None;
    for l in &lines {
        let mut l = Line { way: l.way.clone(), rank: l.rank, n: l.n.clone(), bridge: l.bridge.clone() };
        let shut = l.n.len() > 4 && l.n[0] == l.n[l.n.len() - 1];
        if shut {
            l.n.pop();
            l.bridge.pop();
        }
        let p: Vec<Vec2> = l.n.iter().map(|n| at[n]).collect();
        let joins: Vec<bool> = l.n.iter().map(|n| u[n] > 1).collect();
        let mut need = joins.clone();
        for i in 1..l.n.len() {
            // where a bridge or a tunnel begins and ends
            need[i] |= l.bridge[i] != l.bridge[i - 1];
        }
        if shut {
            need[l.n.len() / 2] = true;
        }
        let keep = thin(&p, &need, if l.rank == 0 { 0.35 } else { 0.6 });
        let (p, joins, keep) = straight(&mut l, p, joins, keep, shut);
        let mut road = road_of(&l.way);
        let width = road.nodes[0].width;
        road.nodes.clear();
        road.id = id("r");
        road.closed = shut;
        let mut src: Vec<usize> = Vec::new();
        for i in 0..p.len() {
            if !keep[i] {
                continue;
            }
            // points on top of each other bend a curve badly
            if let Some(&k) = src.last() {
                if p[k].distance(p[i]) < 3.5 {
                    if joins[i] && !joins[k] && src.len() > 1 { src.pop(); } else if !joins[i] && i + 1 != p.len() { continue; }
                }
            }
            src.push(i);
        }
        if shut && src.len() > 3 && p[src[0]].distance(p[src[src.len() - 1]]) < 3.5 && !joins[src[src.len() - 1]] {
            src.pop();
        }
        if src.len() < 2 || (shut && src.len() < 3) {
            continue;
        }
        for (k, &i) in src.iter().enumerate() {
            let mut n = Node::at(Vec3::new(p[i].x, 0.0, p[i].y), width);
            let here = [l.bridge[i], if i > 0 { l.bridge[i - 1] } else { 0 }];
            if here.contains(&1) {
                n.x.insert("bridge".into(), json!(true));
            }
            let deep = here[0].max(here[1]);
            if deep > 1 {
                n.x.insert("tunnel".into(), json!(true));
                if deep > 2 {
                    n.x.insert("floor".into(), json!(1 - deep as i32));
                }
            }
            // a real corner: not where roads meet, they need the point itself
            if k > 0 && k + 1 < src.len() && !joins[i] {
                let (a, b) = (p[i] - p[src[k - 1]], p[src[k + 1]] - p[i]);
                n.tight = a.normalize_or_zero().dot(b.normalize_or_zero()) < 0.5 && a.length().min(b.length()) > width * 2.6;
            }
            road.nodes.push(n);
            if joins[i] {
                let e = if shut { json!(k.to_string()) } else if k == 0 { json!("start") } else if k + 1 == src.len() { json!("end") } else { json!(k.to_string()) };
                meets.entry(l.n[i]).or_default().push((road.id.clone(), e));
            }
        }
        if l.rank == 0 && shut {
            let d = p.windows(2).map(|w| w[0].distance(w[1])).sum::<f32>();
            if race.as_ref().map_or(true, |r| d > r.0) {
                race = Some((d, road.id.clone()));
            }
        }
        m.roads.push(road);
    }
    m.race = race.map(|r| r.1);
    for (n, mut ends) in meets {
        let mut seen = HashSet::new();
        ends.retain(|e| seen.insert(e.0.clone()));
        if ends.len() < 2 {
            continue;
        }
        let kind = match o.signs.get(&n).map(|s| s.as_str()) { Some("traffic_signals") => "lights", Some("stop") => "stop", _ => "give_way" };
        let p = at[&n];
        m.junctions.push(Junction { id: id("j"), pos: Vec3::new(p.x, 0.0, p.y), ends, kind: kind.into(), x: Default::default() });
    }
    // ---- a net over the roads, to keep things off them
    const CELL: f32 = 40.0;
    let mut net: HashMap<(i32, i32), Vec<(Vec2, Vec2, f32)>> = HashMap::new();
    for road in &m.roads {
        let q: Vec<Vec2> = road.nodes.iter().map(|n| Vec2::new(n.pos.x, n.pos.z)).collect();
        for w in q.windows(2) {
            let k = (w[0].distance(w[1]) / CELL).ceil().max(1.0) as usize;
            for i in 0..k {
                let (a, b) = (w[0].lerp(w[1], i as f32 / k as f32), w[0].lerp(w[1], (i + 1) as f32 / k as f32));
                let c = (a + b) * 0.5 / CELL;
                net.entry((c.x.floor() as i32, c.y.floor() as i32)).or_default().push((a, b, road.nodes[0].width * 0.5));
            }
        }
    }
    // (how far from a road's edge, and the way there)
    let road_at = |p: Vec2| -> Option<(f32, Vec2)> {
        let c = (p / CELL).floor();
        let mut best: Option<(f32, Vec2)> = None;
        for dz in -2..=2 {
            for dx in -2..=2 {
                for (a, b, h) in net.get(&(c.x as i32 + dx, c.y as i32 + dz)).into_iter().flatten() {
                    let d = *b - *a;
                    let q = *a + d * ((p - *a).dot(d) / d.length_squared().max(1e-6)).clamp(0.0, 1.0);
                    let e = p.distance(q) - h;
                    if best.map_or(true, |x| e < x.0) {
                        best = Some((e, q - p));
                    }
                }
            }
        }
        best
    };
    // ---- houses
    if take.houses {
        let homes: Vec<&std::sync::Arc<super::library::Asset>> = ["house_a", "house_b", "house_c", "house_d", "house_e", "house_f", "house_g", "house_h", "house_i", "shed", "garage_small", "barn", "stable", "shop", "bakery", "inn", "church", "tower_block", "warehouse",
            "city_a", "city_b", "city_c", "city_d", "city_e", "city_f", "city_g", "city_h", "city_i", "city_j", "city_k", "city_l", "city_m", "city_n"].iter().filter_map(|i| lib.assets.iter().find(|a| a.id == *i)).collect();
        let high_of = |w: &Way| metres(w.tag("height")).or_else(|| w.tag("building:levels").parse::<f32>().ok().map(|n| n * 3.0 + 1.5)).filter(|h| (2.0..400.0).contains(h));
        let plots: Vec<(&Way, Vec<Vec2>)> = o.ways.values().filter(|w| w.tags.contains_key("building") && w.tag("building") != "no").filter_map(|w| {
            let p: Vec<Vec2> = w.nodes.iter().filter_map(|n| at.get(n)).copied().collect();
            (p.len() >= 4 && p.iter().all(|q| q.x.abs() <= r && q.y.abs() <= r) && area(&p) >= 12.0).then_some((w, p))
        }).collect();
        let town = (!plots.is_empty()).then(|| Town::of(&plots.iter().map(|p| &p.1[..]).collect::<Vec<_>>(), r));
        // north of the Alps the old towns have steep roofs, most other cities flat ones
        let steep = c.lat > 45.0 && (-12.0..40.0).contains(&c.lon);
        // (how much it is missed, how near to a road, half its narrow side, the thing)
        let mut found: Vec<(f32, f32, Object)> = Vec::new();
        for (w, p) in if homes.is_empty() { &[][..] } else { &plots[..] } {
            let Some((mid, along, long, short)) = rect(p) else { continue };
            // (an L or a yard in the middle: what is built on, not all round it)
            let fill = (area(p) / (long * short).max(1.0)).clamp(0.3, 1.0);
            let fit = if fill < 0.72 { (fill / 0.72).sqrt() } else { 1.0 };
            let (long, short) = (long * fit, short * fit);
            let Some((edge, to)) = road_at(mid) else { continue };
            if edge < short * 0.3 + 0.8 {
                continue;
            }
            let u = to.normalize_or_zero();
            let city = town.as_ref().is_some_and(|t| t.at(mid));
            let near_town = town.as_ref().is_some_and(|t| t.much(mid) > 0.02);
            let high = high_of(w).or(city.then_some(if long * short > 250.0 { 13.0 } else { 9.5 }));
            let (kind, roof) = (w.tag("building"), w.tag("roof:shape"));
            // a city's buildings are as long, deep and high as the real ones,
            // with the front to the street
            let turned = along.dot(u).abs() > 0.72;
            let (wide, deep) = if turned { (short, long) } else { (long, short) };
            // the shape most like it, a little larger or smaller
            let pick = homes.iter().enumerate().map(|(n, a)| {
                let (sx, sz) = (a.hi.x - a.lo.x, a.hi.z - a.lo.z);
                // (not twice the same beside each other when several would do)
                let some = ((w.nodes[0].unsigned_abs().wrapping_mul(2_654_435_761) >> 7).wrapping_add(n as u64 * 7919) % 101) as f32 / 101.0;
                if a.id.starts_with("city_") {
                    let (kx, kz) = ((wide / sx).clamp(0.7, 1.45), (deep / sz).clamp(0.7, 1.45));
                    let mut off = (wide / (sx * kx)).ln().abs() * 2.0 + (deep / (sz * kz)).ln().abs() * 2.0 + (kx.ln().abs() + kz.ln().abs()) * 0.35 + 0.3 * some;
                    let ky = high.map_or(1.0, |h| (h / a.hi.y).clamp(0.72, 1.4));
                    off += high.map_or(if a.hi.y > 14.0 { 1.5 } else { 0.0 }, |h| (h / (a.hi.y * ky)).ln().abs() * 1.5 + ky.ln().abs() * 0.3);
                    off += if city { if steep && high.unwrap_or(9.0) < 14.0 { 0.9 } else { -0.3 } } else { 0.9 };
                    off += match roof { "" => 0.0, "flat" | "skillion" => -0.8, _ => 1.5 };
                    off += match (kind, a.id.as_str()) {
                        ("church" | "chapel" | "cathedral" | "garage" | "garages" | "shed" | "hut" | "roof" | "barn" | "farm_auxiliary" | "stable" | "greenhouse", _) => 3.0,
                        ("industrial" | "warehouse", _) => 0.6,
                        ("office" | "commercial" | "retail" | "supermarket" | "public" | "hotel", "city_e" | "city_h" | "city_j" | "city_k" | "city_l" | "city_m") => -0.3,
                        ("apartments" | "residential", "city_e" | "city_h" | "city_j" | "city_k" | "city_l" | "city_m") => 0.5,
                        _ => 0.0,
                    };
                    return (off, *a, Vec3::new(kx, ky, kz), if turned { along } else { along.perp() });
                }
                let (l, s) = (sx.max(sz), sx.min(sz));
                let k = ((long * short) / (l * s).max(1.0)).sqrt().clamp(0.6, 1.8);
                let mut off = (long / (l * k)).ln().abs() + (short / (s * k)).ln().abs() + 0.15 * some;
                off += high.map_or(if a.hi.y > 20.0 { 1.5 } else { 0.0 }, |h| (h / (a.hi.y * k)).ln().abs() * 0.7);
                off += match (kind, a.id.as_str()) {
                    ("church" | "chapel" | "cathedral", "church") => -3.0,
                    (_, "church") => 5.0,
                    ("garage" | "garages", "garage_small") | ("hotel" | "pub", "inn") | ("shed" | "hut" | "roof" | "garage", "shed") | ("stable", "stable") | ("barn" | "farm_auxiliary", "barn") | ("industrial" | "warehouse" | "commercial", "warehouse") | ("retail" | "supermarket", "shop") => -0.5,
                    ("house" | "detached" | "residential" | "yes", "shop" | "warehouse" | "bakery" | "stable" | "barn" | "inn") if long < 25.0 => 0.6,
                    _ => 0.0,
                };
                // (no farm in the middle of a city)
                off += match a.id.as_str() { "barn" | "stable" | "house_d" | "house_g" if city => 0.8, "barn" | "stable" if !matches!(kind, "barn" | "farm_auxiliary" | "farm" | "stable") => if near_town { 0.8 } else { 0.35 }, _ => 0.0 };
                // (gables and shutters are not what Tokyo is built of)
                off += if city && c.lon > 95.0 && a.id.starts_with("house_") && matches!(roof, "" | "flat") { 0.5 } else { 0.0 };
                off += if matches!(roof, "flat") { 0.5 } else { 0.0 };
                (off, *a, Vec3::splat(k), if sx >= sz { along.perp() } else { along })
            }).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap();
            // its front to the road, square with its outline
            let mut front = if pick.3.dot(to) < 0.0 { -pick.3 } else { pick.3 };
            let mut size = pick.2;
            // (a garage has nothing but its gate to show)
            if matches!(pick.1.id.as_str(), "garage_small" | "shed") && front.dot(u).abs() < 0.7 {
                front = if front.perp().dot(u) < 0.0 { -front.perp() } else { front.perp() };
                let s = pick.1.hi - pick.1.lo;
                size = Vec3::new((wide / s.x).clamp(0.6, 2.0), size.y, (deep / s.z).clamp(0.6, 2.0));
            }
            // (the shape can be deeper than the house was, or a corner nearer)
            let reach = (front.dot(u).abs() * (pick.1.hi.z - pick.1.lo.z) * size.z + front.perp().dot(u).abs() * (pick.1.hi.x - pick.1.lo.x) * size.x) * 0.5;
            if edge < reach + 0.8 {
                // a little smaller it may still stand there
                let k = (edge - 0.8) / reach;
                if k < 0.62 {
                    continue;
                }
                size = Vec3::new(size.x * k, if k < 0.85 { size.y * 0.9 } else { size.y }, size.z * k);
            }
            let mut b = Object::new("prop", Vec3::new(mid.x, 0.0, mid.y), (yaw_of(Vec3::new(front.x, 0.0, front.y)) * 10.0).round() / 10.0);
            b.set("asset", json!(pick.1.id));
            b.set("solid", json!(true));
            let round = |v: f32| super::project::num((v * 100.0).round() / 100.0);
            if size.x == size.y && size.y == size.z {
                if (size.x - 1.0).abs() > 0.04 {
                    b.set("scale", round(size.x));
                }
            } else {
                b.set("stretch", json!([round(size.x), round(size.y), round(size.z)]));
            }
            // (a tall one is seen from far)
            found.push((edge - 0.5 * (pick.1.hi.y * size.y).min(80.0), ((pick.1.hi.x - pick.1.lo.x) * size.x).min((pick.1.hi.z - pick.1.lo.z) * size.z) * 0.5, b));
        }
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        const HOUSES: usize = 6000;
        if found.len() > HOUSES {
            m.notes.push(format!("{} houses: the {HOUSES} nearest to a road were taken", found.len()));
        }
        // (standing in each other they look broken)
        let mut taken: HashMap<(i32, i32), Vec<(Vec2, f32)>> = HashMap::new();
        for (_, size, mut b) in found.into_iter().take(HOUSES) {
            let p = Vec2::new(b.pos.x, b.pos.z);
            let c = ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32);
            if (-1..=1).any(|x| (-1..=1).any(|z| taken.get(&(c.0 + x, c.1 + z)).is_some_and(|l| l.iter().any(|q| q.0.distance(p) < (q.1 + size) * 0.8)))) {
                continue;
            }
            taken.entry(c).or_default().push((p, size));
            b.id = id("o");
            m.objects.push(b);
        }
        // the streets of a city have pavements, where the houses leave room
        if let Some(t) = &town {
            let mut walls: HashMap<(i32, i32), Vec<(Vec2, Vec2)>> = HashMap::new();
            for (_, p) in &plots {
                for (k, a) in p.iter().enumerate() {
                    let b = p[(k + 1) % p.len()];
                    for i in 0..=(a.distance(b) / 10.0) as usize {
                        let c = (a.lerp(b, (i as f32 * 10.0 / a.distance(b).max(0.01)).min(1.0)) / 20.0).floor();
                        let l = walls.entry((c.x as i32, c.y as i32)).or_default();
                        if l.last() != Some(&(*a, b)) {
                            l.push((*a, b));
                        }
                    }
                }
            }
            // (metres to the nearest wall, when there is one close by)
            let wall = |p: Vec2| -> Option<f32> {
                let c = (p / 20.0).floor();
                let mut best = 15.0f32;
                for (a, b) in (-1..=1).flat_map(|x| (-1..=1).map(move |z| (x, z))).filter_map(|(x, z)| walls.get(&(c.x as i32 + x, c.y as i32 + z))).flatten() {
                    let v = *b - *a;
                    best = best.min(p.distance(*a + v * ((p - *a).dot(v) / v.length_squared().max(1e-6)).clamp(0.0, 1.0)));
                }
                (best < 15.0).then_some(best)
            };
            for w in m.roads.iter_mut().filter(|w| !matches!(w.preset.as_str(), "race" | "motorway" | "gravel")) {
                // (along it, not at its points: a straight street has only two)
                let (mut inside, mut all, mut room) = (0, 0, Vec::new());
                for n in w.nodes.windows(2) {
                    let (a, b) = (Vec2::new(n[0].pos.x, n[0].pos.z), Vec2::new(n[1].pos.x, n[1].pos.z));
                    let k = (a.distance(b) / 10.0).ceil().max(1.0) as usize;
                    for q in (0..k).map(|i| a.lerp(b, (i as f32 + 0.5) / k as f32)) {
                        inside += t.at(q) as usize;
                        room.extend(wall(q));
                    }
                    all += k;
                }
                room.sort_by(f32::total_cmp);
                let wide = w.nodes.iter().map(|n| n.width).fold(0.0, f32::max);
                let free = room.get(room.len() / 5).copied().unwrap_or(f32::INFINITY);
                let paved = inside * 2 > all && w.edge_left == "grass" && w.edge_right == "grass";
                let least = if w.traffic && w.lanes.1 > 0 { 4.5 } else { 3.2 };
                // a street that is narrower than its kind mostly is
                let beside = if paved && free * 2.0 >= (wide * 0.75).max(least) + 2.0 * PAVEMENT { PAVEMENT } else { 0.4 };
                let fits = ((free - beside) * 2.0).max(least);
                if fits < wide {
                    w.nodes.iter_mut().for_each(|n| n.width = (n.width.min(fits) * 10.0).floor() / 10.0);
                    if fits < 5.2 && matches!(w.markings.as_str(), "two_lane" | "edge_lines" | "one_way") {
                        w.markings = "none".into();
                    }
                }
                if paved && beside == PAVEMENT {
                    (w.edge_left, w.edge_right) = ("pavement".into(), "pavement".into());
                }
            }
        }
        m.town = town;
    }
    // ---- areas: closed ways, and rings put together from several
    let mut shapes: Vec<(&HashMap<String, String>, Vec<Vec2>)> = Vec::new();
    let useful = |t: &HashMap<String, String>| wood(t) || ground_kind(t).is_some();
    for w in o.ways.values().filter(|w| w.nodes.len() > 3 && w.nodes[0] == w.nodes[w.nodes.len() - 1] && useful(&w.tags)) {
        shapes.push((&w.tags, w.nodes[1..].iter().filter_map(|n| at.get(n)).copied().collect()));
    }
    for (t, ways) in o.areas.iter().filter(|a| useful(&a.tags)).map(|a| (&a.tags, &a.outer)) {
        let mut parts: Vec<Vec<i64>> = ways.iter().filter_map(|w| o.ways.get(w)).map(|w| w.nodes.clone()).collect();
        while let Some(mut ring) = parts.pop() {
            while ring[0] != ring[ring.len() - 1] {
                let end = ring[ring.len() - 1];
                let Some(k) = parts.iter().position(|p| p[0] == end || p[p.len() - 1] == end) else { break };
                let mut p = parts.swap_remove(k);
                if p[0] != end {
                    p.reverse();
                }
                ring.extend(&p[1..]);
            }
            if ring.len() > 3 && ring[0] == ring[ring.len() - 1] {
                shapes.push((t, ring[1..].iter().filter_map(|n| at.get(n)).copied().collect()));
            }
        }
    }
    let have = |l: &[&str]| -> Vec<String> { l.iter().filter(|i| lib.assets.iter().any(|a| a.id == **i)).map(|s| s.to_string()).collect() };
    let mut woods: Vec<(f32, Vec<Vec3>, Vec<String>)> = Vec::new();
    for (t, p) in shapes {
        let p = cut(&p, r);
        if p.len() < 3 || area(&p) < 60.0 {
            continue;
        }
        // (an outline needs no more points than one can see)
        let mut off = 2.0;
        let q = loop {
            let mut ring = p.clone();
            ring.push(p[0]);
            let mut half = vec![false; ring.len()];
            half[ring.len() / 2] = true;
            let k = thin(&ring, &half, off);
            let q: Vec<Vec3> = ring.iter().zip(&k).take(ring.len() - 1).filter(|x| *x.1).map(|x| Vec3::new(x.0.x, 0.0, x.0.y)).collect();
            if q.len() <= 64 {
                break q;
            }
            off *= 1.6;
        };
        if q.len() < 3 {
            continue;
        }
        if let Some(k) = ground_kind(t) {
            m.paint.push((k, q.clone()));
        }
        if take.woods && wood(t) {
            let g = |k: &str| t.get(k).map_or("", |s| s.as_str());
            let mut kinds = if g("natural") == "scrub" { have(&["bush", "bush_big"]) } else if g("leaf_type") == "needleleaved" { have(&["tree_spruce", "tree_pine"]) }
                else if g("leaf_type") == "broadleaved" { have(&["tree_oak", "tree_beech", "tree_small", "bush_big"]) } else { have(&["tree_oak", "tree_beech", "tree_spruce", "tree_small"]) };
            if kinds.is_empty() {
                kinds = lib.assets.iter().filter(|a| a.wild && a.group == "Plants").take(3).map(|a| a.id.clone()).collect();
            }
            woods.push((area(&p), q, kinds));
        }
    }
    // large areas under small ones
    m.paint.sort_by(|a, b| { let s = |p: &[Vec3]| area(&p.iter().map(|v| Vec2::new(v.x, v.z)).collect::<Vec<_>>()); s(&b.1).total_cmp(&s(&a.1)) });
    let sum: f32 = woods.iter().map(|w| w.0).sum();
    // so many trees a map can have
    let per = (22_000.0 / (sum / 100.0).max(1.0)).min(1.0);
    for (k, (_, q, kinds)) in woods.into_iter().enumerate() {
        let mut b = Object::new("scatter", Vec3::ZERO, 0.0);
        b.set_list("points", &q);
        b.centre();
        b.set("assets", json!(kinds));
        b.set("per_100m2", super::project::num((per * 100.0).round().max(1.0) / 100.0));
        b.set("seed", json!(k + 1));
        b.id = id("o");
        m.objects.push(b);
    }
    let _ = (dir_of, inside);
    let built: Vec<(Vec2, Vec2, Vec<Vec2>)> = o.ways.values().filter(|w| w.tags.contains_key("building") && w.tag("building") != "no").map(|w| w.nodes.iter().filter_map(|n| at.get(n)).copied().collect::<Vec<_>>()).filter(|p| p.len() > 3)
        .map(|p| { let b = p.iter().fold((Vec2::MAX, Vec2::MIN), |b, q| (b.0.min(*q), b.1.max(*q))); (b.0, b.1, p) }).collect();
    let free = |p: Vec2| road_at(p).is_none_or(|e| e.0 > 3.2) && !built.iter().any(|(a, b, q)| p.cmpgt(*a - 1.6).all() && p.cmplt(*b + 1.6).all() && (within_ring(q, p) || to_ring(q, p) < 1.6));
    let named = |p: Vec2| m.roads.iter().filter(|r| !r.name.is_empty()).flat_map(|r| r.nodes.iter().map(move |n| (Vec2::new(n.pos.x, n.pos.z).distance(p), &r.name))).min_by(|a, b| a.0.total_cmp(&b.0)).map(|n| n.1.clone());
    let lots = car_parks(o, &at, r, &free, &named);
    // ---- petrol stations, in place of the buildings drawn there
    let pumps: Vec<(Vec2, String)> = o.ways.values().filter(|w| w.tag("amenity") == "fuel").filter_map(|w| {
        let p: Vec<Vec2> = w.nodes.iter().filter_map(|n| at.get(n)).copied().collect();
        Some((rect(&p)?.0, [w.tag("brand"), w.tag("name")].into_iter().find(|s| !s.is_empty()).unwrap_or("").to_string()))
    }).chain(o.fuel.iter().filter_map(|n| o.place(*n, c)).map(|p| (p, String::new()))).filter(|p| p.0.abs().max_element() < r - 30.0).collect();
    let mut stations: Vec<(Vec2, Vec2, String)> = Vec::new();
    for (p, _) in pumps {
        if stations.len() == 6 || stations.iter().any(|s| s.0.distance(p) < 120.0) {
            continue;
        }
        let Some((edge, to)) = road_at(p).filter(|e| e.0 < 45.0) else { continue };
        // (its front to the road, room to drive in)
        let f = to.normalize_or_zero();
        let p = p - f * (10.8 - edge).clamp(0.0, 12.0);
        let x = Vec2::new(f.y, -f.x);
        let on = |p: Vec2| road_at(p).is_some_and(|e| e.0 < 1.0);
        if f == Vec2::ZERO || (-4..=4).any(|i| (-5..=3).any(|j| on(p + x * (i as f32 * 2.9) + f * (j as f32 * 2.7)))) {
            continue;
        }
        let name = named(p).map_or("Petrol station".into(), |s| format!("{s} petrol station"));
        stations.push((p, f, name));
    }
    if take.houses && lib.assets.iter().any(|a| a.id == "petrol_station") {
        for (p, f, name) in stations {
            let x = Vec2::new(f.y, -f.x);
            m.objects.retain(|o| o.kind == "freeroam_place" || { let d = Vec2::new(o.pos.x, o.pos.z) - p; d.dot(x).abs() > 17.0 || !(-22.0..13.0).contains(&d.dot(f)) });
            let yaw = (f.x.atan2(f.y).to_degrees() * 10.0).round() / 10.0;
            let num = super::project::num;
            let to = |p: Vec2| Vec3::new((p.x * 100.0).round() / 100.0, 0.0, (p.y * 100.0).round() / 100.0);
            let mut s = Object::new("prop", to(p), yaw);
            s.id = id("o");
            s.set("asset", json!("petrol_station"));
            m.objects.push(s);
            let spots: Vec<Vec3> = [2.1f32, -2.1, 5.9, -5.9].iter().map(|k| to(p + x * *k)).collect();
            let mut g = super::kinds::make("freeroam_place", spots[0], yaw);
            g.id = id("o");
            g.set("name", json!(name));
            g.set("type", json!("gas"));
            g.set("source", json!("osm"));
            g.set("spots", json!(spots.iter().map(|p| json!([num(p.x), 0.0, num(p.z), num(yaw)])).collect::<Vec<_>>()));
            m.objects.push(g);
        }
    }
    m.objects.extend(lots.into_iter().map(|mut o| { o.id = id("o"); o }));
    m
}

/// Is a point in a ring?
fn within_ring(p: &[Vec2], q: Vec2) -> bool {
    let mut on = false;
    for i in 0..p.len() {
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            on = !on;
        }
    }
    on
}

/// How far a point is from a ring's line.
fn to_ring(p: &[Vec2], q: Vec2) -> f32 {
    (0..p.len()).map(|i| {
        let (a, d) = (p[i], p[(i + 1) % p.len()] - p[i]);
        q.distance(a + d * ((q - a).dot(d) / d.length_squared().max(1e-6)).clamp(0.0, 1.0))
    }).fold(f32::INFINITY, f32::min)
}

/// The largest car parks, well apart: each a place to start from with a row
/// of free bays, and cars in some of the others.
fn car_parks(o: &Osm, at: &HashMap<i64, Vec2>, reach: f32, free: &dyn Fn(Vec2) -> bool, named: &dyn Fn(Vec2) -> Option<String>) -> Vec<Object> {
    const MOST: usize = 6;
    const BAY: f32 = 2.7;
    const CARS: usize = 130;
    let mut all: Vec<(f32, Vec2, Vec2, f32, f32, Vec<Vec2>, String)> = o.ways.values().filter(|w| w.tag("amenity") == "parking" && !matches!(w.tag("parking"), "underground" | "multi-storey" | "rooftop" | "sheds" | "carports") && w.nodes.len() > 4 && w.nodes[0] == w.nodes[w.nodes.len() - 1]).filter_map(|w| {
        let p: Vec<Vec2> = w.nodes[1..].iter().filter_map(|n| at.get(n)).copied().collect();
        let (mid, along, long, short) = rect(&p)?;
        let a = area(&p);
        // (an L of narrow lanes is no yard)
        (p.iter().all(|q| q.abs().max_element() < reach - 12.0) && long > 22.0 && short > 13.0 && a > long * short * 0.6).then(|| (a, mid, along, long, short, p, w.tag("name").to_string()))
    }).collect();
    all.sort_by(|a, b| b.0.total_cmp(&a.0));
    let (mut out, mut got, mut cars): (Vec<Object>, Vec<Vec2>, usize) = Default::default();
    for (_, mid, u, long, short, ring, name) in all {
        if got.len() == MOST {
            break;
        }
        if got.iter().any(|g| g.distance(mid) < reach * 0.22) {
            continue;
        }
        let v = u.perp();
        // rows: (across from the middle, the way the noses look); cars stand
        // on both long sides, and back to back down the middle of a wide one
        let side = short * 0.5 - 3.0;
        let mut rows = vec![(-side, 1.0f32), (side, -1.0)];
        if short < 17.0 {
            rows.pop();
        }
        if short > 34.0 {
            rows.extend([(-2.6, -1.0), (2.6, 1.0)]);
        }
        let n = ((long - 4.0) / BAY).floor() as usize;
        let stand = |k: usize, c: f32| mid + u * ((k as f32 - (n as f32 - 1.0) * 0.5) * BAY) + v * c;
        let ok = |k: usize, c: f32| { let p = stand(k, c); [-2.2f32, 0.0, 2.2].iter().all(|d| within_ring(&ring, p + v * *d) && free(p + v * *d)) };
        // the longest free run of a row, as near to its middle as can be
        let mut best: Option<(usize, usize, usize)> = None;
        for (q, row) in rows.iter().enumerate() {
            let mut from = 0;
            for k in 0..=n {
                if k == n || !ok(k, row.0) {
                    if k - from > best.map_or(3, |b| b.2) {
                        best = Some((q, from, k - from));
                    }
                    from = k + 1;
                }
            }
        }
        let Some((row, from, len)) = best else { continue };
        let take = len.min(6);
        let from = from + (len - take) / 2;
        let yaw = |way: f32| { let f = v * way; (f.x.atan2(f.y).to_degrees() * 10.0).round() / 10.0 };
        let num = super::project::num;
        let to = |p: Vec2| Vec3::new((p.x * 100.0).round() / 100.0, 0.0, (p.y * 100.0).round() / 100.0);
        let spots: Vec<Vec3> = (from..from + take).map(|k| to(stand(k, rows[row].0))).collect();
        let w = yaw(rows[row].1);
        let mut f = super::kinds::make("freeroam_place", spots[0], w);
        let name = if name.is_empty() { named(mid).map_or("Car park".into(), |s| format!("{s} car park")) } else { name };
        f.set("name", json!(name));
        f.set("source", json!("osm"));
        f.set("spots", json!(spots.iter().map(|p| json!([num(p.x), 0.0, num(p.z), num(w)])).collect::<Vec<_>>()));
        out.push(f);
        got.push(mid);
        // (the same cars every time)
        let mut h = (mid.x * 13.7 + mid.y * 7.3).abs() as u64 + 11;
        for (q, (c, way)) in rows.iter().enumerate() {
            for k in 0..n {
                h = h.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let dice = (h >> 33) % 1000;
                if dice > 430 || cars >= CARS || (q == row && k + 1 >= from && k <= from + take) || !ok(k, *c) {
                    continue;
                }
                let model = ["golf", "fiat", "audi", "hyundai", "toyota", "bmw", "van", "mercedes"][((h >> 45) % 8) as usize];
                let mut car = Object::new("parked_car", to(stand(k, *c)), yaw(if dice % 3 == 0 { -way } else { *way }));
                car.set("model", json!(model));
                car.set("bay", json!(true));
                out.push(car);
                cars += 1;
            }
        }
    }
    out
}

#[cfg(test)]
pub mod tests {
    use super::super::land::{earth, tests::hill};
    use super::*;

    /// A small town: a main road, two streets crossing it, a ring, a bridge
    /// road, a field track, houses, a wood of two ways, a race track.
    pub fn town(c: LatLon) -> String {
        let mut s = String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!-- made by a test --><osm version=\"0.6\">\n");
        let mut nodes: Vec<(i64, f64, f64, &str)> = Vec::new();
        for i in 0..=40 {
            // the main road, a gentle S
            nodes.push((100 + i, -800.0 + 40.0 * i as f64, 60.0 * ((i as f64) * 0.16).sin(), if i == 20 { "traffic_signals" } else { "" }));
        }
        nodes.extend([(201, 0.0, -500.0, ""), (202, 0.0, -250.0, ""), (203, 0.0, 250.0, ""), (204, 10.0, 500.0, "")]);
        nodes.extend([(301, -400.0, -400.0, ""), (302, -400.0, 400.0, "")]);
        for i in 0..12 {
            let a = i as f64 / 12.0 * std::f64::consts::TAU;
            nodes.push((400 + i, 300.0 + 20.0 * a.cos(), -300.0 + 20.0 * a.sin(), ""));
        }
        nodes.extend([(501, 280.0, -120.0, ""), (601, 60.0, 100.0, ""), (602, 75.0, 100.0, ""), (603, 75.0, 110.0, ""), (604, 60.0, 110.0, ""), (605, -60.0, 90.0, ""), (606, -40.0, 90.0, ""), (607, -40.0, 130.0, ""), (608, -60.0, 130.0, "")]);
        nodes.extend([(701, 400.0, 200.0, ""), (702, 700.0, 200.0, ""), (703, 700.0, 450.0, ""), (704, 400.0, 450.0, "")]);
        for i in 0..24 {
            let a = i as f64 / 24.0 * std::f64::consts::TAU;
            nodes.push((800 + i, -550.0 + 220.0 * a.cos(), 700.0 + 120.0 * a.sin(), ""));
        }
        for (id, e, n, t) in &nodes {
            let p = earth(*e, *n, c);
            if t.is_empty() { s += &format!(" <node id=\"{id}\" lat=\"{:.8}\" lon=\"{:.8}\"/>\n", p.lat, p.lon) } else {
                s += &format!(" <node id=\"{id}\" lat=\"{:.8}\" lon=\"{:.8}\"><tag k=\"highway\" v=\"{t}\"/></node>\n", p.lat, p.lon);
            }
        }
        let mut way = |id: i64, n: Vec<i64>, tags: &[(&str, &str)]| {
            s += &format!(" <way id=\"{id}\">\n");
            n.iter().for_each(|n| s += &format!("  <nd ref=\"{n}\"/>\n"));
            tags.iter().for_each(|(k, v)| s += &format!("  <tag k=\"{k}\" v=\"{v}\"/>\n"));
            s += " </way>\n";
        };
        // (cut in two in the middle, as they come)
        way(1, (100..=115).collect(), &[("highway", "secondary"), ("name", "High &amp; Low Street"), ("maxspeed", "60")]);
        way(2, (115..=140).collect(), &[("highway", "secondary"), ("name", "High &amp; Low Street"), ("maxspeed", "60")]);
        way(3, vec![201, 202, 120], &[("highway", "residential"), ("name", "Mill Lane")]);
        way(4, vec![120, 203, 204], &[("highway", "residential"), ("name", "Mill Lane")]);
        way(5, vec![301, 302], &[("highway", "tertiary"), ("bridge", "yes"), ("layer", "1"), ("width", "6.5 m")]);
        way(6, (400..412).chain([400]).collect(), &[("highway", "tertiary"), ("junction", "roundabout")]);
        way(7, vec![501, 403], &[("highway", "track")]);
        way(8, vec![601, 602, 603, 604, 601], &[("building", "house")]);
        way(9, vec![605, 606, 607, 608, 605], &[("building", "industrial")]);
        way(10, vec![701, 702, 703], &[]);
        way(11, vec![703, 704, 701], &[]);
        way(12, (800..824).chain([800]).collect(), &[("highway", "raceway"), ("oneway", "yes")]);
        way(13, vec![204, 601], &[("highway", "footway")]);
        s += " <relation id=\"1\"><member type=\"way\" ref=\"10\" role=\"outer\"/><member type=\"way\" ref=\"11\" role=\"outer\"/><tag k=\"type\" v=\"multipolygon\"/><tag k=\"natural\" v=\"wood\"/></relation>\n</osm>\n";
        s
    }

    #[test]
    fn a_town_comes_in() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let o = read(town(c).as_bytes()).unwrap();
        let lib = Library::load(std::path::Path::new("."));
        let m = make(&o, c, &Take { roads: 1, houses: true, woods: true, water: true, reach: 1200.0 }, &lib, &HashSet::from(["r1".to_string()]));
        // the two halves of a street are one road, the field track is not taken
        let names: Vec<&str> = m.roads.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(m.roads.len(), 5, "{names:?}");
        let main = m.roads.iter().find(|r| r.name == "High & Low Street").unwrap();
        assert!(m.roads.iter().all(|r| r.id != "r1") && main.speed_kmh == 60.0 && main.nodes[0].width > 7.0);
        let long: f32 = main.nodes.windows(2).map(|w| w[0].pos.distance(w[1].pos)).sum();
        assert!((1600.0..1680.0).contains(&long) && main.nodes.len() < 41, "{long} {}", main.nodes.len());
        // east is +x, north is -z
        assert!(main.nodes[0].pos.x < -790.0 && main.nodes[main.nodes.len() - 1].pos.x > 790.0);
        // they cross at the lights, and both run on through
        assert_eq!(m.junctions.len(), 1);
        let j = &m.junctions[0];
        assert!(j.kind == "lights" && j.ends.len() == 2 && j.ends.iter().all(|e| super::super::ops::node_no(&e.1).is_some()), "{j:?}");
        for (id, n) in &j.ends {
            let r = m.roads.iter().find(|r| r.id == *id).unwrap();
            assert!(r.nodes[super::super::ops::node_no(n).unwrap()].pos.distance(j.pos) < 0.01);
        }
        let over = m.roads.iter().find(|r| r.nodes[0].x.contains_key("bridge")).unwrap();
        assert_eq!(over.nodes[0].width, 6.5);
        let ring: Vec<&Road> = m.roads.iter().filter(|r| r.closed).collect();
        assert_eq!(ring.len(), 2);
        assert_eq!(m.race.as_deref(), ring.iter().find(|r| r.preset == "race").map(|r| r.id.as_str()));
        // houses and the wood
        let of = |k: &str| m.objects.iter().filter(|o| o.kind == k).collect::<Vec<_>>();
        assert_eq!((of("prop").len(), of("scatter").len()), (2, 1));
        let p = of("scatter")[0].list("points");
        assert!(p.len() == 4 && inside(&p, 550.0, -300.0) && !inside(&p, 550.0, 300.0), "{p:?}");
        assert_eq!(m.paint.len(), 1);
        // with field tracks: one more, joined to the ring
        let m = make(&o, c, &Take { roads: 2, houses: false, woods: false, water: false, reach: 1200.0 }, &lib, &HashSet::new());
        assert_eq!((m.roads.len(), m.junctions.len(), m.objects.len()), (6, 2, 0));
        // a small square cuts them off at its edge
        let m = make(&o, c, &Take { reach: 300.0, ..Take::default() }, &lib, &HashSet::new());
        assert!(m.roads.iter().flat_map(|r| &r.nodes).all(|n| n.pos.x.abs() <= 300.0 && n.pos.z.abs() <= 300.0));
        let _ = hill;
    }

    /// Two one way streets over two others: four crossings 9 m apart are one,
    /// with four roads; the next crossing, 60 m on, stays.
    #[test]
    fn crossings_close_together_are_one() {
        let c = LatLon { lat: 50.0, lon: 7.0 };
        let pts: Vec<(i64, f64, f64)> = vec![(1, 0.0, 0.0), (2, 9.0, 0.0), (3, 9.0, 9.0), (4, 0.0, 9.0), (11, -80.0, 0.0), (12, 69.0, 0.0), (13, 69.0, 9.0), (14, -80.0, 9.0),
            (21, 0.0, -80.0), (22, 0.0, 90.0), (23, 9.0, 90.0), (24, 9.0, -80.0), (31, 69.0, -70.0), (32, 69.0, 80.0), (33, 140.0, 0.0)];
        let node = |p: &(i64, f64, f64)| { let q = super::super::land::earth(p.1, p.2, c); format!("<node id=\"{}\" lat=\"{}\" lon=\"{}\"/>", p.0, q.lat, q.lon) };
        let way = |id: i64, n: &[i64], name: &str| format!("<way id=\"{id}\">{}<tag k=\"highway\" v=\"residential\"/><tag k=\"oneway\" v=\"yes\"/><tag k=\"name\" v=\"{name}\"/></way>", n.iter().map(|n| format!("<nd ref=\"{n}\"/>")).collect::<String>());
        let x = format!("<osm>{}{}{}{}{}{}</osm>", pts.iter().map(node).collect::<String>(), way(1, &[11, 1, 2, 12, 33], "East"), way(2, &[13, 3, 4, 14], "West"), way(3, &[22, 4, 1, 21], "South"), way(4, &[24, 2, 3, 23], "North"), way(5, &[31, 12, 32], "Far"));
        let o = read(x.as_bytes()).unwrap();
        let m = make(&o, c, &Take { reach: 400.0, ..Take::default() }, &Library::load(std::path::Path::new(".")), &Default::default());
        let near: Vec<_> = m.junctions.iter().filter(|j| Vec2::new(j.pos.x, j.pos.z).length() < 25.0).collect();
        assert_eq!(near.len(), 1, "{:?}", m.junctions.iter().map(|j| j.pos).collect::<Vec<_>>());
        assert!(near[0].ends.len() >= 4, "{:?}", near[0].ends);
        assert!(m.junctions.iter().any(|j| j.pos.distance(near[0].pos) > 50.0));
        // (every road ends or runs on there, none is a bit of four metres)
        assert!(m.roads.iter().all(|r| r.nodes.windows(2).map(|w| w[0].pos.distance(w[1].pos)).sum::<f32>() > 40.0));
    }

    /// A roundabout 12 m across becomes a crossing, one 40 m across stays.
    #[test]
    fn a_tiny_roundabout_is_a_crossing() {
        let c = LatLon { lat: 50.0, lon: 7.0 };
        for (wide, rings) in [(6.0f64, 0), (20.0, 1)] {
            let ring: Vec<(i64, f64, f64)> = (0..12).map(|k| { let a = k as f64 * std::f64::consts::TAU / 12.0; (100 + k, wide * a.cos(), wide * a.sin()) }).collect();
            let out: Vec<(i64, f64, f64)> = [0i64, 3, 6, 9].iter().map(|k| { let a = *k as f64 * std::f64::consts::TAU / 12.0; (200 + k, 90.0 * a.cos(), 90.0 * a.sin()) }).collect();
            let node = |p: &(i64, f64, f64)| { let q = super::super::land::earth(p.1, p.2, c); format!("<node id=\"{}\" lat=\"{}\" lon=\"{}\"/>", p.0, q.lat, q.lon) };
            let nd = |n: i64| format!("<nd ref=\"{n}\"/>");
            let mut x: String = ring.iter().chain(&out).map(node).collect();
            x += &format!("<way id=\"1\">{}<tag k=\"highway\" v=\"residential\"/><tag k=\"junction\" v=\"roundabout\"/></way>", (0..=12).map(|k| nd(100 + k % 12)).collect::<String>());
            for k in [0, 3, 6, 9] {
                x += &format!("<way id=\"{}\">{}{}<tag k=\"highway\" v=\"residential\"/><tag k=\"name\" v=\"S{k}\"/></way>", 10 + k, nd(200 + k), nd(100 + k));
            }
            let m = make(&read(format!("<osm>{x}</osm>").as_bytes()).unwrap(), c, &Take { reach: 400.0, ..Take::default() }, &Library::load(std::path::Path::new(".")), &Default::default());
            assert_eq!(m.roads.iter().filter(|r| r.closed).count(), rings, "{wide}");
            if rings == 0 {
                assert!(m.junctions.len() == 1 && m.junctions[0].ends.len() == 4 && m.junctions[0].pos.length() < 0.5, "{:?}", m.junctions);
            }
        }
    }

    /// The two ways round a traffic island become one street with both ways.
    #[test]
    fn two_ways_round_an_island_are_one() {
        let c = LatLon { lat: 50.0, lon: 7.0 };
        let pts: Vec<(i64, f64, f64)> = vec![(1, -90.0, 0.0), (2, 0.0, 0.0), (3, 15.0, 2.0), (4, 15.0, -2.0), (5, 30.0, 0.0), (6, 120.0, 0.0), (7, 0.0, 70.0), (8, 30.0, 70.0)];
        let node = |p: &(i64, f64, f64)| { let q = super::super::land::earth(p.1, p.2, c); format!("<node id=\"{}\" lat=\"{}\" lon=\"{}\"/>", p.0, q.lat, q.lon) };
        let way = |id: i64, n: &[i64], name: &str, one: bool| format!("<way id=\"{id}\">{}<tag k=\"highway\" v=\"residential\"/><tag k=\"name\" v=\"{name}\"/>{}</way>", n.iter().map(|n| format!("<nd ref=\"{n}\"/>")).collect::<String>(), if one { "<tag k=\"oneway\" v=\"yes\"/>" } else { "" });
        let x = format!("<osm>{}{}{}{}{}{}{}</osm>", pts.iter().map(node).collect::<String>(), way(1, &[1, 2], "A", false), way(2, &[2, 3, 5], "A", true), way(3, &[5, 4, 2], "A", true), way(4, &[5, 6], "A", false), way(5, &[2, 7], "B", false), way(6, &[5, 8], "C", false));
        let m = make(&read(x.as_bytes()).unwrap(), c, &Take { reach: 400.0, ..Take::default() }, &Library::load(std::path::Path::new(".")), &Default::default());
        let long = |r: &Road| r.nodes.windows(2).map(|w| w[0].pos.distance(w[1].pos)).sum::<f32>();
        let all: f32 = m.roads.iter().map(long).sum();
        assert!((all - 350.0).abs() < 3.0, "{all}: {:?}", m.roads.iter().map(|r| (r.name.clone(), long(r), r.lanes)).collect::<Vec<_>>());
        assert!(m.roads.iter().all(|r| r.lanes.1 > 0), "a one way street is left");
    }

    /// A car park of 70 x 36 m with a kiosk in one corner, a road beside it.
    #[test]
    fn a_car_park_is_a_place_to_start_from() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let mut s = String::from("<osm version=\"0.6\">\n");
        for (i, (e, n)) in [(-300.0, -30.0), (300.0, -30.0), (-35.0, -18.0), (35.0, -18.0), (35.0, 18.0), (-35.0, 18.0), (-36.0, 10.0), (-14.0, 10.0), (-14.0, 19.0), (-36.0, 19.0)].iter().enumerate() {
            let p = earth(*e, *n, c);
            s += &format!("<node id=\"{}\" lat=\"{:.8}\" lon=\"{:.8}\"/>\n", i + 1, p.lat, p.lon);
        }
        s += "<way id=\"1\"><nd ref=\"1\"/><nd ref=\"2\"/><tag k=\"highway\" v=\"secondary\"/><tag k=\"name\" v=\"Station Road\"/></way>\n";
        for (id, n, t) in [(2, 3, "k=\"amenity\" v=\"parking\""), (3, 7, "k=\"building\" v=\"kiosk\"")] {
            s += &format!("<way id=\"{id}\"><nd ref=\"{n}\"/><nd ref=\"{}\"/><nd ref=\"{}\"/><nd ref=\"{}\"/><nd ref=\"{n}\"/><tag {t}/></way>\n", n + 1, n + 2, n + 3);
        }
        let p = earth(200.0, -42.0, c);
        s += &format!("<node id=\"90\" lat=\"{:.8}\" lon=\"{:.8}\"><tag k=\"amenity\" v=\"fuel\"/></node></osm>", p.lat, p.lon);
        let lib = Library::load(std::path::Path::new("."));
        let m = make(&read(s.as_bytes()).unwrap(), c, &Take { reach: 1200.0, ..Take::default() }, &lib, &HashSet::new());
        // the petrol station looks at the road (that runs north of it, -z)
        if lib.assets.iter().any(|a| a.id == "petrol_station") {
            let s = m.objects.iter().find(|o| o.s("asset") == "petrol_station").unwrap();
            assert!((s.pos.x - 200.0).abs() < 1.0 && s.pos.z > 42.0 && s.pos.z < 50.0 && s.yaw.abs() > 179.0, "{} {}", s.pos, s.yaw);
            assert!(m.objects.iter().any(|o| o.kind == "freeroam_place" && o.s("type") == "gas"));
        }
        let place = m.objects.iter().find(|o| o.kind == "freeroam_place" && o.s("type") != "gas").unwrap();
        assert_eq!(place.s("name"), "Station Road car park");
        let spots: Vec<Vec2> = place.x["spots"].as_array().unwrap().iter().map(|v| Vec2::new(v[0].as_f64().unwrap() as f32, v[2].as_f64().unwrap() as f32)).collect();
        let cars: Vec<Vec2> = m.objects.iter().filter(|o| o.kind == "parked_car").map(|o| Vec2::new(o.pos.x, o.pos.z)).collect();
        assert!(spots.len() == 6 && cars.len() > 6, "{} {}", spots.len(), cars.len());
        for (k, q) in spots.iter().chain(&cars).enumerate() {
            assert!(q.x.abs() < 34.0 && q.y.abs() < 17.0, "{q}");
            // (north is -z: the kiosk is at the back left)
            assert!(!(q.x < -13.0 && q.y < -9.0 && q.y > -20.0), "{q} in the kiosk");
            assert!(spots.iter().chain(&cars).enumerate().all(|(j, o)| j == k || o.distance(*q) > 2.5), "{q} on another car");
        }
    }

    /// A street straight for 200 m, then a bend of 12 degrees.
    #[test]
    fn a_straight_street_is_straight() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let mut s = String::from("<osm version=\"0.6\">\n");
        let bend = 12f64.to_radians();
        for (i, (e, n)) in [(-200.0, 0.0), (-90.0, 0.1), (0.0, 0.0), (30.0 * bend.cos(), 30.0 * bend.sin()), (200.0 * bend.cos(), 200.0 * bend.sin())].iter().enumerate() {
            let p = earth(*e, *n, c);
            s += &format!("<node id=\"{}\" lat=\"{:.8}\" lon=\"{:.8}\"/>\n", i + 1, p.lat, p.lon);
        }
        s += "<way id=\"1\"><nd ref=\"1\"/><nd ref=\"2\"/><nd ref=\"3\"/><nd ref=\"4\"/><nd ref=\"5\"/><tag k=\"highway\" v=\"residential\"/></way></osm>";
        let lib = Library::load(std::path::Path::new("."));
        let m = make(&read(s.as_bytes()).unwrap(), c, &Take { reach: 1200.0, ..Take::default() }, &lib, &HashSet::new());
        let r = &m.roads[0];
        let q = super::super::roads::Curve::through(&r.nodes, false);
        let b = bend as f32;
        for s in &q.s {
            let off = if s.pos.x < 0.0 { s.pos.z.abs() } else { (s.pos.x * b.sin() + s.pos.z * b.cos()).abs() };
            assert!(off < 0.8, "{off} m beside the street at {}", s.pos);
        }
        assert!(r.nodes.len() <= 7, "{}", r.nodes.len());
    }

    #[test]
    fn a_tunnel_comes_in_as_one() {
        let c = LatLon { lat: 50.33, lon: 6.94 };
        let mut s = String::from("<osm version=\"0.6\">\n");
        for (i, e) in [-400.0, -150.0, 150.0, 400.0].iter().enumerate() {
            let p = earth(*e, 0.0, c);
            s += &format!("<node id=\"{}\" lat=\"{:.8}\" lon=\"{:.8}\"/>\n", i + 1, p.lat, p.lon);
        }
        for (id, a, b, t) in [(1, 1, 2, ""), (2, 2, 3, "<tag k=\"tunnel\" v=\"yes\"/><tag k=\"layer\" v=\"-1\"/>"), (3, 3, 4, "<tag k=\"tunnel\" v=\"building_passage\"/>")] {
            s += &format!("<way id=\"{id}\"><nd ref=\"{a}\"/><nd ref=\"{b}\"/><tag k=\"highway\" v=\"secondary\"/><tag k=\"name\" v=\"Hill Road\"/>{t}</way>\n");
        }
        s += "</osm>";
        let o = read(s.as_bytes()).unwrap();
        let lib = Library::load(std::path::Path::new("."));
        let m = make(&o, c, &Take { reach: 1200.0, ..Take::default() }, &lib, &HashSet::new());
        // one road, and only its middle piece is the tunnel
        assert_eq!(m.roads.len(), 1);
        let mut at: Vec<f32> = m.roads[0].nodes.iter().filter(|n| n.x.contains_key("tunnel")).map(|n| n.pos.x).collect();
        at.sort_by(f32::total_cmp);
        assert!(at.len() == 2 && (at[0] + 150.0).abs() < 1.0 && (at[1] - 150.0).abs() < 1.0, "{at:?}");
        assert!(m.roads[0].nodes.iter().all(|n| !n.x.contains_key("bridge")));
    }

    #[test]
    fn the_sea_is_no_meadow() {
        // a coast that runs east, a harbour cut into it: the sea lies south
        let p = [(-900.0, 0.0), (-100.0, 0.0), (-100.0, -200.0), (100.0, -200.0), (100.0, 0.0), (900.0, 0.0)].map(|q| Vec2::new(q.0, q.1));
        let c = Shore::of(&p.windows(2).map(|q| (q[0], q[1])).collect::<Vec<_>>(), 600.0);
        for (x, z, want) in [(-400.0, 300.0, 300.0), (-400.0, -50.0, -50.0), (0.0, -100.0, 100.0), (0.0, -300.0, -100.0), (300.0, 80.0, 80.0), (200.0, -60.0, -60.0), (0.0, 400.0, 412.3)] {
            assert!((c.at(Vec2::new(x, z)) - want).abs() < 6.0, "{x} {z}: {}", c.at(Vec2::new(x, z)));
        }
        let mut t = super::super::terrain::Terrain::flat(241, 241, 5.0, -20.0, 0);
        c.settle(&mut t, -20.0);
        let h = |x: f32, z: f32| t.sample(x, z).unwrap();
        assert!(h(-400.0, 300.0).0 < -27.0 && h(0.0, -100.0).0 < -25.0 && h(-400.0, 300.0).2 == 4);
        assert!((h(-400.0, -50.0).0 + 18.7).abs() < 0.1 && (h(0.0, -215.0).0 + 18.7).abs() < 0.5 && h(-400.0, -50.0).2 == 0);
    }

    #[test]
    fn a_town_has_no_lawns_between_its_houses() {
        let house = |x: f32, z: f32, s: f32| vec![Vec2::new(x, z), Vec2::new(x + s, z), Vec2::new(x + s, z + s), Vec2::new(x, z + s)];
        // city blocks west of the middle, houses in gardens east of it
        let mut l = Vec::new();
        for i in 0..12 {
            for j in 0..12 {
                l.push(house(-280.0 + i as f32 * 20.0, -120.0 + j as f32 * 20.0, 13.0));
                l.push(house(80.0 + i as f32 * 28.0, -160.0 + j as f32 * 28.0, 11.0));
            }
        }
        let t = Town::of(&l.iter().map(|p| &p[..]).collect::<Vec<_>>(), 500.0);
        for z in [-60.0, 0.0, 37.0] {
            assert!([-230.0, -170.0, -101.0].iter().all(|x| t.at(Vec2::new(*x, z))));
            assert!([-480.0, 20.0, 150.0, 203.0, 300.0, 499.0].iter().all(|x| !t.at(Vec2::new(*x, z))));
        }
        assert!(!t.at(Vec2::new(-900.0, 0.0)) && !t.at(Vec2::new(0.0, 900.0)));
        let kind = |t: &[(&str, &str)]| ground_kind(&t.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect());
        assert_eq!([kind(&[("leisure", "park")]), kind(&[("landuse", "retail")]), kind(&[("leisure", "pitch"), ("surface", "asphalt")]), kind(&[("landuse", "residential")]), kind(&[("place", "square")])], [Some(0), Some(6), Some(6), None, Some(7)]);
    }

    /// Rows of flats along a street: each as long, deep and high as the real
    /// one, its front to the street, which has pavements.
    #[test]
    fn city_buildings_fit_their_outlines() {
        let c = LatLon { lat: 37.8, lon: -122.4 };
        let mut s = String::from("<osm version=\"0.6\">\n");
        let mut node = |id: i64, e: f64, n: f64| { let p = earth(e, n, c); s += &format!("<node id=\"{id}\" lat=\"{:.8}\" lon=\"{:.8}\"/>\n", p.lat, p.lon) };
        node(1, -200.0, 0.0);
        node(2, 200.0, 0.0);
        for k in 0..16 {
            // (to the north and south of the street, 28 x 13 m)
            let (e, n) = (-180.0 + (k % 8) as f64 * 30.0, if k < 8 { 9.0 } else { -22.0 });
            for (i, (x, y)) in [(0.0, 0.0), (28.0, 0.0), (28.0, 13.0), (0.0, 13.0)].into_iter().enumerate() {
                node(100 + k * 4 + i as i64, e + x, n + y);
            }
        }
        s += "<way id=\"1\"><nd ref=\"1\"/><nd ref=\"2\"/><tag k=\"highway\" v=\"tertiary\"/></way>\n";
        for k in 0..16 {
            let n = 100 + k * 4;
            s += &format!("<way id=\"{}\"><nd ref=\"{n}\"/><nd ref=\"{}\"/><nd ref=\"{}\"/><nd ref=\"{}\"/><nd ref=\"{n}\"/><tag k=\"building\" v=\"apartments\"/><tag k=\"building:levels\" v=\"4\"/></way>\n", 10 + k, n + 1, n + 2, n + 3);
        }
        s += "</osm>";
        let mut lib = Library::load(std::path::Path::new("."));
        let (lo, hi) = (Vec3::new(-12.0, 0.0, -7.5), Vec3::new(12.0, 12.7, 7.5));
        lib.assets.push(std::sync::Arc::new(super::super::library::Asset { id: "city_f".into(), name: String::new(), group: "Buildings".into(), size: hi - lo, mesh: Default::default(), solid: true,
            spacing: 0.0, chain: false, wild: false, hits: Vec::new(), lo, hi, icon: Default::default() }));
        let m = make(&read(s.as_bytes()).unwrap(), c, &Take { reach: 400.0, ..Take::default() }, &lib, &HashSet::new());
        let of = |o: &&Object| o.kind == "prop";
        assert_eq!(m.objects.iter().filter(of).count(), 16);
        // (the last ones of a row lie at the town's edge, where others may stand)
        let l: Vec<&Object> = m.objects.iter().filter(of).filter(|o| (-130.0..0.0).contains(&o.pos.x)).collect();
        assert!(l.len() >= 8 && l.iter().all(|o| o.s("asset") == "city_f"), "{:?}", m.objects.iter().map(|o| (o.s("asset").to_string(), o.pos.x, o.pos.z)).collect::<Vec<_>>());
        for o in l {
            let k = o.size();
            assert!((24.0 * k.x - 28.0).abs() < 0.5 && (15.0 * k.z - 13.0).abs() < 0.5 && (12.7 * k.y - 13.5).abs() < 0.3, "{k:?}");
            let front = (o.yaw.to_radians().sin(), o.yaw.to_radians().cos());
            assert!(front.1 * -o.pos.z > 1.0, "{} at {:?}", o.yaw, o.pos);
        }
        assert!(m.roads[0].edge_left == "pavement" && m.roads[0].edge_right == "pavement" && m.town.unwrap().at(Vec2::new(-60.0, 0.0)));
    }

    #[test]
    fn streets_go_by_their_latin_names() {
        let way = |t: &[(&str, &str)]| Way { nodes: vec![1, 2], tags: t.iter().map(|(k, v)| (k.to_string(), v.to_string())).chain([("highway".to_string(), "secondary".to_string())]).collect() };
        for (t, want) in [(&[("name", "Endertstraße"), ("name:en", "End Street")][..], "Endertstraße"), (&[("name", "箱根新道"), ("name:en", "Hakone-Shindo")], "Hakone-Shindo"),
                          (&[("name", "箱根新道"), ("ref", "1")], "1"), (&[("name", "箱根新道")], "箱根新道"), (&[("ref", "B 49")], "B 49"), (&[], "Road")] {
            assert_eq!(road_of(&way(t)).name, want);
        }
    }

    #[test]
    fn broken_files_say_so() {
        assert!(read(b"PK\x03\x04").is_err());
        assert!(read(b"<html></html>").is_err());
        assert!(read(b"<osm></osm>").is_err());
        let t = town(LatLon { lat: 1.0, lon: 1.0 });
        for n in (0..t.len()).step_by(37) {
            let _ = read(&t.as_bytes()[..n]);
        }
        assert_eq!(text("a &amp;&#x41;&#66; &no; & b"), "a &AB &no; & b");
    }
}
