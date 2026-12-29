//! Free-roam traffic: the game's model, rebuilt from the track's own data.
//!
//! The game (TrafficManager / TrafficSpawner / TrafficCar2) needs nothing
//! per track but ordinary scene actors:
//!   * roads: SceneActorData f50 -> f108 SplineActorData. f1 data.nodes are a
//!     cubic Bezier (node f1 transform pos, f10/f11 handles relative to the
//!     node), f31 traffic {f1 flow TwoWay / OneWayForward / OneWayBackward /
//!     Closed, f2 no_spawn}. Each node's f12 markers carry the cross-section
//!     (f100 road -> f70 widths {f1 right, f2 left}); in `Widths` field n is
//!     strip n-1. Traffic drives strips 1..5 (inner turn, lanes 1-3, outer
//!     turn); a lane's centre is the sum of the strips inside it plus half
//!     its own width, measured from the spline.
//!   * junctions: f136 IntersectionActorData, `ai_connections` (f4) or, when
//!     empty, `render_connections` (f2): RoadConnection {road0 guid f1,
//!     beginning f2, left f3, strip f4; road1 f5..f8}, guid = the road
//!     actor's SceneActorData f12 (fixed64).
//! Global: system\traffic_settings.trafficsettings (TrafficParams + 24
//! vehicles) and system\traffic\*.curve (spawn weight by hour / weekday).
//!
//! Driving is kinematic, as in the game: each car runs along its lane
//! polylines with its front axle on the path and its rear axle trailing it
//! by the wheelbase (a bicycle model that never leaves the lane), speed from
//! the params, capped by curvature and in junctions, a following gap to the
//! car ahead and a geometric right of way at crossings (the car that would
//! arrive later yields; no lights - the data has none).
//!
//! On: EVOVIEW_TRAFFIC=off|low|medium|high (default medium in free roam).
//! Headless check: evoview --traffic-test <content.kspkg> <track> [secs]
//! prints the graph and the run's numbers and writes a lane map PNG.

use crate::proto::{fields, text, Val};
use glam::{Mat3, Mat4, Vec2, Vec3};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

// ------------------------------------------------------------- sources --

/// Reads track files from a loose mod folder first, then the package.
pub struct Files {
    pkg: Option<crate::pkg::Package>,
    dir: Option<PathBuf>,
    /// "content/tracks/<id>/" (lowercase, '/')
    root: String,
}

fn norm(p: &str) -> String {
    p.replace('\\', "/").to_lowercase()
}

impl Files {
    /// `track`: a folder id (mod or stock) or a loose track folder.
    pub fn open(pkg: &Path, track: &str) -> Files {
        let as_dir = Path::new(track);
        let (id, dir) = if as_dir.is_dir() {
            (as_dir.file_name().map(|s| s.to_string_lossy().to_lowercase()).unwrap_or_default(), Some(as_dir.to_path_buf()))
        } else {
            let m = crate::envc::var_os("USERPROFILE")
                .map(|h| Path::new(&h).join("Saved Games").join("ACE").join("mods").join("content").join("tracks").join(track))
                .filter(|d| d.is_dir());
            (track.to_lowercase(), m)
        };
        let prefixes = ["system\\traffic".to_string(), "content\\tracks\\common_assets\\meshes\\props\\ow_cars".to_string(),
                        format!("content\\tracks\\{id}\\")];
        let pre: Vec<&str> = prefixes.iter().map(|s| s.as_str()).collect();
        let pkg = crate::pkg::Package::open_filtered(pkg, &pre).ok();
        Files { pkg, dir, root: format!("content/tracks/{id}/") }
    }

    pub fn read(&self, path: &str) -> Option<Vec<u8>> {
        let p = norm(path);
        if let Some(d) = self.dir.as_ref() {
            let rel = p.strip_prefix(&self.root).unwrap_or(&p);
            // the mod folder's own files, matched case-insensitively
            let f = d.join(rel);
            if let Ok(b) = std::fs::read(&f) {
                return Some(b);
            }
        }
        let pk = self.pkg.as_ref()?;
        let e = pk.by_path.get(&p.replace('/', "\\"))?;
        Some(pk.read(*e))
    }

    /// The track's main scene: <id>.scene in its folder.
    fn main_scene(&self) -> Option<(String, Vec<u8>)> {
        let id = self.root.trim_end_matches('/').rsplit('/').next().unwrap_or("").to_string();
        let p = format!("{}{id}.scene", self.root);
        self.read(&p).map(|b| (p, b))
    }
}

// ------------------------------------------------------------ settings --

#[derive(Clone, Debug)]
pub struct Params {
    pub max_cars: usize,
    pub spawn_delay: f32,
    pub spawn_min: f32,
    pub spawn_max: f32,
    pub despawn: f32,
    /// m/s
    pub avg_speed: f32,
    pub avg_speed_multi: f32,
    pub multi_threshold: u32,
    pub safety: f32,
    /// m/s^2
    pub max_accel: f32,
    pub curve_lat: f32,
    /// m/s
    pub min_speed: f32,
    pub junction_factor: f32,
    pub multi_bias: f32,
    pub wheelbase: f32,
    pub rear_axle: f32,
    pub stop_gap: f32,
    pub dead_end_park: f32,
}

impl Default for Params {
    fn default() -> Params {
        // the schema's documented defaults; the spawn ring (fields 25-27) is
        // unset in the shipped file and its runtime default is unknown
        Params {
            max_cars: 30,
            spawn_delay: 0.1,
            spawn_min: 120.0,
            spawn_max: 260.0,
            despawn: 320.0,
            avg_speed: 30.0 / 3.6,
            avg_speed_multi: 50.0 / 3.6,
            multi_threshold: 2,
            safety: 10.0,
            max_accel: 40.0 / 3.6,
            curve_lat: 2.5,
            min_speed: 10.0 / 3.6,
            junction_factor: 0.5,
            multi_bias: 2.5,
            wheelbase: 2.6,
            rear_axle: 1.3,
            stop_gap: 2.0,
            dead_end_park: 45.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Curve(pub Vec<(f32, f32)>);

impl Curve {
    fn parse(d: &[u8]) -> Curve {
        let mut pts = Vec::new();
        fields(d, 0, d.len(), |f, v| {
            if f != 1 {
                return;
            }
            let Some((a, b)) = v.range() else { return };
            let (mut t, mut val) = (0.0f32, 0.0f32);
            fields(d, a, b, |pf, pv| match pf {
                1 => t = pv.f32(),
                10 => val = pv.f32(),
                _ => {}
            });
            pts.push((t, val));
        });
        pts.sort_by(|a, b| a.0.total_cmp(&b.0));
        Curve(pts)
    }

    /// Linear between points, held at the ends; 1 with no points.
    pub fn at(&self, t: f32) -> f32 {
        let p = &self.0;
        if p.is_empty() {
            return 1.0;
        }
        if t <= p[0].0 {
            return p[0].1;
        }
        for w in p.windows(2) {
            if t <= w[1].0 {
                let k = if w[1].0 > w[0].0 { (t - w[0].0) / (w[1].0 - w[0].0) } else { 1.0 };
                return w[0].1 + (w[1].1 - w[0].1) * k;
            }
        }
        p[p.len() - 1].1
    }
}

#[derive(Clone, Debug)]
pub struct VehicleDef {
    pub mesh: String,
    pub prob: f32,
    pub day: Curve,
    pub week: Curve,
    pub mass: f32,
    pub speed_factor: f32,
    pub wheelbase: f32,
    pub rear_axle: f32,
    pub up_offset: f32,
    /// TrafficVehicle.body_colors (f10): linear rgb and its weight; each
    /// car draws one at spawn (the paint layer of TrafficVehicleMaterial)
    pub colors: Vec<([f32; 3], f32)>,
}

#[derive(Clone, Debug, Default)]
pub struct Settings {
    pub p: Params,
    pub vehicles: Vec<VehicleDef>,
}

impl Settings {
    pub fn load(files: &Files) -> Settings {
        let mut s = Settings::default();
        let Some(d) = files.read("system/traffic_settings.trafficsettings") else {
            eprintln!("traffic: no system/traffic_settings.trafficsettings - built-in defaults, no vehicles");
            return s;
        };
        let mut curves: HashMap<String, Curve> = HashMap::new();
        let mut curve = |path: &str| -> Curve {
            if path.is_empty() {
                return Curve::default();
            }
            curves.entry(norm(path)).or_insert_with(|| files.read(path).map(|b| Curve::parse(&b)).unwrap_or_default()).clone()
        };
        fields(&d, 0, d.len(), |f, v| {
            let Some((a, b)) = v.range() else { return };
            match f {
                1 => fields(&d, a, b, |pf, pv| {
                    let x = pv.f32();
                    let p = &mut s.p;
                    match pf {
                        1 if x > 0.0 => p.max_cars = x as usize,
                        3 if x > 0.0 => p.spawn_delay = x,
                        6 if x > 0.0 => p.avg_speed = x / 3.6,
                        7 if x > 0.0 => p.safety = x,
                        8 if x > 0.0 => p.max_accel = x / 3.6,
                        15 if x > 0.0 => p.avg_speed_multi = x / 3.6,
                        16 if x > 0.0 => p.multi_threshold = x as u32,
                        17 if x > 0.0 => p.curve_lat = x,
                        18 if x > 0.0 => p.min_speed = x / 3.6,
                        19 if x > 0.0 => p.junction_factor = x,
                        24 if x > 0.0 => p.multi_bias = x,
                        25 if x > 0.0 => p.spawn_min = x,
                        26 if x > 0.0 => p.spawn_max = x,
                        27 if x > 0.0 => p.despawn = x,
                        32 if x > 0.0 => p.wheelbase = x,
                        33 if x > 0.0 => p.rear_axle = x,
                        46 if x > 0.0 => p.stop_gap = x,
                        54 if x > 0.0 => p.dead_end_park = x,
                        _ => {}
                    }
                }),
                2 => {
                    let mut vd = VehicleDef {
                        mesh: String::new(), prob: 0.0, day: Curve::default(), week: Curve::default(),
                        mass: 1300.0, speed_factor: 1.0, wheelbase: 0.0, rear_axle: 0.0, up_offset: 0.0,
                        colors: Vec::new(),
                    };
                    let (mut day, mut week) = (String::new(), String::new());
                    fields(&d, a, b, |vf, vv| match (vf, vv) {
                        (1, Val::Bytes(x, y)) => vd.mesh = text(&d, (x, y)),
                        (3, v) => vd.up_offset = v.f32(),
                        // BodyColor { Vector3Data body_color = 1 {x 1, y 2, z 3}, probability = 2 }
                        (10, Val::Bytes(x, y)) => {
                            let (mut c, mut w) = ([0.0f32; 3], 1.0f32);
                            fields(&d, x, y, |cf, cv| match (cf, cv) {
                                (1, Val::Bytes(a, b)) => fields(&d, a, b, |k, kv| {
                                    if (1..=3).contains(&k) {
                                        c[k as usize - 1] = kv.f32();
                                    }
                                }),
                                (2, v) => w = v.f32(),
                                _ => {}
                            });
                            if w > 0.0 {
                                vd.colors.push((c, w));
                            }
                        }
                        (9, v) => vd.prob = v.f32(),
                        (14, Val::Bytes(x, y)) => day = text(&d, (x, y)),
                        (15, Val::Bytes(x, y)) => week = text(&d, (x, y)),
                        (16, v) => vd.mass = v.f32(),
                        (17, v) => vd.speed_factor = v.f32(),
                        (19, v) => vd.wheelbase = v.f32(),
                        (20, v) => vd.rear_axle = v.f32(),
                        _ => {}
                    });
                    vd.day = curve(&day);
                    vd.week = curve(&week);
                    if vd.speed_factor <= 0.0 {
                        vd.speed_factor = 1.0;
                    }
                    if !vd.mesh.is_empty() {
                        s.vehicles.push(vd);
                    }
                }
                _ => {}
            }
        });
        if s.p.despawn <= s.p.spawn_max {
            s.p.despawn = s.p.spawn_max + 40.0;
        }
        s
    }
}

// ----------------------------------------------------------- road graph --

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Road,
    Junction,
}

pub struct Lane {
    pub kind: Kind,
    /// driving order
    pub pts: Vec<Vec3>,
    /// cumulative length at each point
    pub s: Vec<f32>,
    pub len: f32,
    pub next: Vec<u32>,
    /// road lanes: lanes per side on this road (multi-lane speed / bias)
    pub per_side: u8,
    pub no_spawn: bool,
    /// junction paths: the intersection index
    pub junction: u32,
    /// junction paths: (other path, my s at the crossing, its s there)
    pub conflicts: Vec<(u32, f32, f32)>,
    /// road lanes: (road guid, left, strip); junction: the two lanes joined
    pub key: (u64, bool, u8),
    pub from_to: (u32, u32),
}

impl Lane {
    /// Point and unit direction at distance `x` (clamped).
    pub fn at(&self, x: f32) -> (Vec3, Vec3) {
        let n = self.pts.len();
        if n < 2 {
            return (self.pts.first().copied().unwrap_or(Vec3::ZERO), Vec3::Z);
        }
        let x = x.clamp(0.0, self.len);
        let i = match self.s.binary_search_by(|v| v.total_cmp(&x)) {
            Ok(i) => i.min(n - 2),
            Err(i) => i.saturating_sub(1).min(n - 2),
        };
        let (a, b) = (self.pts[i], self.pts[i + 1]);
        let seg = (self.s[i + 1] - self.s[i]).max(1e-6);
        let k = ((x - self.s[i]) / seg).clamp(0.0, 1.0);
        (a + (b - a) * k, (b - a).normalize_or(Vec3::Z))
    }

    /// -1 a left turn, 1 a right turn, 0 straight on (heading change under
    /// ~25 degrees from its start to its end).
    pub fn turn(&self) -> i8 {
        let n = self.pts.len();
        if n < 2 {
            return 0;
        }
        let d0 = (self.pts[1] - self.pts[0]).normalize_or(Vec3::Z);
        let d1 = (self.pts[n - 1] - self.pts[n - 2]).normalize_or(Vec3::Z);
        let x = Vec3::new(d1.x, 0.0, d1.z).dot(right_of(d0));
        if x > 0.42 { 1 } else if x < -0.42 { -1 } else { 0 }
    }

    fn from_pts(kind: Kind, pts: Vec<Vec3>) -> Lane {
        let mut s = Vec::with_capacity(pts.len());
        let mut acc = 0.0;
        for (i, p) in pts.iter().enumerate() {
            if i > 0 {
                acc += (*p - pts[i - 1]).length();
            }
            s.push(acc);
        }
        Lane { kind, len: acc, pts, s, next: Vec::new(), per_side: 1, no_spawn: false, junction: u32::MAX,
               conflicts: Vec::new(), key: (0, false, 0), from_to: (u32::MAX, u32::MAX) }
    }
}

#[derive(Default)]
pub struct NetStats {
    pub roads: usize,
    pub roads_with_lanes: usize,
    pub closed: usize,
    pub junctions: usize,
    pub connections: usize,
    pub from_render: usize,
    pub paths: usize,
    pub unresolved: usize,
    pub bad_direction: usize,
    pub uturns: usize,
    pub snapped: usize,
    pub dead_ends: usize,
    pub narrow: usize,
    pub lane_km: f32,
    pub scenes: Vec<String>,
    pub why: std::collections::BTreeMap<String, usize>,
}

pub struct Net {
    pub lanes: Vec<Lane>,
    pub stats: NetStats,
    /// spawn candidates every SPAWN_STEP m on road lanes: (lane, s, pos)
    spawn: Vec<(u32, f32, Vec3)>,
    spawn_grid: HashMap<(i32, i32), Vec<u32>>,
    /// the bad connections, for the map: (a, b)
    pub bad: Vec<(Vec3, Vec3)>,
    /// road guid -> actor name
    pub names: HashMap<u64, String>,
}

const SPAWN_STEP: f32 = 8.0;
const GRID: f32 = 128.0;

fn min_lane_width() -> f32 {
    // 2.4 m: Eifel then gives 1,306 lanes / 371.8 lane-km against its
    // shipped traffic.roadcache's 1,328 / 375 (2.5: 1,288; 2.3: 1,551 - the
    // game's limit is in between).
    crate::envc::var("EVOVIEW_TRAFFIC_MIN_LANE").ok().and_then(|v| v.parse().ok()).unwrap_or(2.4)
}

struct Marker {
    u: f32,
    w: [[f32; 11]; 2],
    /// lane types for strips 1..5 (index strip-1); 1 = Emergency
    t: [[u8; 5]; 2],
}

struct RoadActor {
    name: String,
    guid: u64,
    xf: Mat4,
    nodes: Vec<(Vec3, Vec3, Vec3)>,
    closed: bool,
    markers: Vec<Marker>,
    flow: u32,
    no_spawn: bool,
}

struct Conn {
    g: [u64; 2],
    beg: [bool; 2],
    left: [bool; 2],
    strip: [u8; 2],
}

struct JunctionActor {
    conns: Vec<Conn>,
    from_render: bool,
}

fn vec3(d: &[u8], a: usize, b: usize) -> Vec3 {
    let mut v = [0.0f32; 3];
    fields(d, a, b, |f, x| {
        if (1..=3).contains(&f) {
            v[f as usize - 1] = x.f32();
        }
    });
    Vec3::from_array(v)
}

fn parse_widths(d: &[u8], a: usize, b: usize) -> [f32; 11] {
    let mut w = [0.0f32; 11];
    fields(d, a, b, |f, v| {
        if (1..=11).contains(&f) {
            w[f as usize - 1] = v.f32().max(0.0);
        }
    });
    w
}

fn parse_marker(d: &[u8], a: usize, b: usize, node: usize) -> Option<Marker> {
    let mut pos = 0.0f32;
    let mut road = None;
    fields(d, a, b, |f, v| match (f, v) {
        (1, v) => pos = v.f32(),
        (100, Val::Bytes(x, y)) => road = Some((x, y)),
        _ => {}
    });
    let (ra, rb) = road?;
    let mut m = Marker { u: node as f32 + pos.clamp(0.0, 1.0), w: [[0.0; 11]; 2], t: [[0; 5]; 2] };
    fields(d, ra, rb, |f, v| {
        let Some((x, y)) = v.range() else { return };
        match f {
            70 => fields(d, x, y, |sf, sv| {
                if let (1 | 2, Some((p, q))) = (sf, sv.range()) {
                    m.w[sf as usize - 1] = parse_widths(d, p, q);
                }
            }),
            76 => fields(d, x, y, |sf, sv| {
                if let (1 | 2, Some((p, q))) = (sf, sv.range()) {
                    let side = sf as usize - 1;
                    fields(d, p, q, |tf, tv| {
                        // LaneTypes: lane1..3 = 1..3, inner_turn 4, outer_turn 5
                        let strip = match tf { 4 => 1, 1 => 2, 2 => 3, 3 => 4, 5 => 5, _ => return };
                        m.t[side][strip - 1] = tv.f32() as u8;
                    });
                }
            }),
            _ => {}
        }
    });
    Some(m)
}

fn parse_conn(d: &[u8], a: usize, b: usize) -> Conn {
    let mut c = Conn { g: [0; 2], beg: [false; 2], left: [false; 2], strip: [0; 2] };
    fields(d, a, b, |f, v| match (f, v) {
        (1, Val::F64(x)) => c.g[0] = x.to_bits(),
        (5, Val::F64(x)) => c.g[1] = x.to_bits(),
        (2, v) => c.beg[0] = v.f32() != 0.0,
        (6, v) => c.beg[1] = v.f32() != 0.0,
        (3, v) => c.left[0] = v.f32() != 0.0,
        (7, v) => c.left[1] = v.f32() != 0.0,
        (4, v) => c.strip[0] = v.f32() as u8,
        (8, v) => c.strip[1] = v.f32() as u8,
        _ => {}
    });
    c
}

/// Walk one scene (and the containers it loads) for road and junction actors.
fn walk_scene(files: &Files, path: &str, d: &[u8], parent: Mat4, depth: u32, seen: &mut Vec<String>,
              roads: &mut Vec<RoadActor>, juncs: &mut Vec<JunctionActor>, stats: &mut NetStats) {
    let before = (roads.len(), juncs.len());
    let mut kids: Vec<(String, Mat4)> = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        if f != 2 {
            return;
        }
        let Some((a, b)) = v.range() else { return };
        let mut guid = 0u64;
        let mut name = String::new();
        let mut xf = Mat4::IDENTITY;
        let mut enabled = true;
        let mut actor = None;
        fields(d, a, b, |af, av| match (af, av) {
            (1, Val::Bytes(x, y)) => name = text(d, (x, y)),
            (2, v) => enabled = v.f32() != 0.0,
            (4, Val::Bytes(x, y)) => {
                let (p, r, s) = crate::load::parse_transform(d, x, y);
                xf = crate::load::trs(p, r, s);
            }
            (12, Val::F64(x)) => guid = x.to_bits(),
            (50, Val::Bytes(x, y)) => actor = Some((x, y)),
            _ => {}
        });
        let Some((x, y)) = actor else { return };
        if !enabled {
            return;
        }
        let world = parent * xf;
        fields(d, x, y, |kf, kv| {
            let Some((p, q)) = kv.range() else { return };
            match kf {
                108 => {
                    let mut r = RoadActor { name: name.clone(), guid, xf: world, nodes: Vec::new(), closed: false, markers: Vec::new(), flow: 0, no_spawn: false };
                    fields(d, p, q, |sf, sv| {
                        let Some((s0, s1)) = sv.range() else { return };
                        match sf {
                            1 => fields(d, s0, s1, |df, dv| match (df, dv) {
                                (3, Val::Bytes(n0, n1)) => {
                                    let (mut pos, mut prev, mut next) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
                                    let ni = r.nodes.len();
                                    let mut ms = Vec::new();
                                    fields(d, n0, n1, |nf, nv| match (nf, nv) {
                                        (1, Val::Bytes(t0, t1)) => pos = Vec3::from_array(crate::load::parse_transform(d, t0, t1).0),
                                        (10, Val::Bytes(t0, t1)) => prev = vec3(d, t0, t1),
                                        (11, Val::Bytes(t0, t1)) => next = vec3(d, t0, t1),
                                        (12, Val::Bytes(t0, t1)) => ms.extend(parse_marker(d, t0, t1, ni)),
                                        _ => {}
                                    });
                                    r.nodes.push((pos, prev, next));
                                    r.markers.extend(ms);
                                }
                                (10, v) => r.closed = v.f32() != 0.0,
                                _ => {}
                            }),
                            31 => fields(d, s0, s1, |tf, tv| match tf {
                                1 => r.flow = tv.f32() as u32,
                                2 => r.no_spawn = tv.f32() != 0.0,
                                _ => {}
                            }),
                            _ => {}
                        }
                    });
                    if r.nodes.len() >= 2 {
                        roads.push(r);
                    }
                }
                136 => {
                    let (mut ai, mut render) = (Vec::new(), Vec::new());
                    fields(d, p, q, |jf, jv| match (jf, jv) {
                        (4, Val::Bytes(c0, c1)) => ai.push(parse_conn(d, c0, c1)),
                        (2, Val::Bytes(c0, c1)) => render.push(parse_conn(d, c0, c1)),
                        _ => {}
                    });
                    let from_render = ai.is_empty();
                    juncs.push(JunctionActor { conns: if from_render { render } else { ai }, from_render });
                }
                121 => {
                    let mut cp = String::new();
                    fields(d, p, q, |cf, cv| {
                        if let (1, Val::Bytes(c0, c1)) = (cf, cv) {
                            cp = text(d, (c0, c1));
                        }
                    });
                    if !cp.is_empty() {
                        kids.push((cp, world));
                    }
                }
                _ => {}
            }
        });
    });
    if roads.len() > before.0 || juncs.len() > before.1 {
        stats.scenes.push(format!("{path}: {} road(s), {} junction(s)", roads.len() - before.0, juncs.len() - before.1));
    }
    if depth >= 4 {
        return;
    }
    for (cp, m) in kids {
        let key = norm(&cp);
        if seen.contains(&key) {
            continue;
        }
        seen.push(key.clone());
        if let Some(b) = files.read(&cp) {
            walk_scene(files, &key, &b, m, depth + 1, seen, roads, juncs, stats);
        }
    }
}

fn bezier(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: f32) -> Vec3 {
    let u = 1.0 - t;
    p0 * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + p3 * (t * t * t)
}

/// Right of travel, flat. ⚠ Facing +Z, right is -X: Eifel's traffic.roadcache
/// has road 1847146925428343314's strip-2 right lane 7.2 m to +(0.83, 0.56)
/// of the left one on a road heading (0.56, -0.83) - the stored world is
/// right-handed. (+X first put every lane on the wrong side of its road,
/// which no topology check can see.)
fn right_of(t: Vec3) -> Vec3 {
    Vec3::new(-t.z, 0.0, t.x).normalize_or(Vec3::NEG_X)
}

fn lerp_marker(ms: &[Marker], u: f32) -> ([[f32; 11]; 2], [[u8; 5]; 2]) {
    if u <= ms[0].u {
        return (ms[0].w, ms[0].t);
    }
    for w in ms.windows(2) {
        if u <= w[1].u {
            let k = if w[1].u > w[0].u { (u - w[0].u) / (w[1].u - w[0].u) } else { 1.0 };
            let mut out = [[0.0f32; 11]; 2];
            for side in 0..2 {
                for i in 0..11 {
                    out[side][i] = w[0].w[side][i] + (w[1].w[side][i] - w[0].w[side][i]) * k;
                }
            }
            return (out, if k < 0.5 { w[0].t } else { w[1].t });
        }
    }
    let l = &ms[ms.len() - 1];
    (l.w, l.t)
}

impl Net {
    pub fn load(files: &Files) -> Result<Net, String> {
        let (path, d) = files.main_scene().ok_or("no <track>.scene")?;
        let mut roads = Vec::new();
        let mut juncs = Vec::new();
        let mut stats = NetStats::default();
        let mut seen = vec![norm(&path)];
        walk_scene(files, &path, &d, Mat4::IDENTITY, 0, &mut seen, &mut roads, &mut juncs, &mut stats);
        Ok(Self::build(roads, juncs, stats))
    }

    /// The lanes of a scene in memory (a map being edited, src/edit/lanes).
    pub fn from_scene(d: &[u8]) -> Net {
        let files = Files { pkg: None, dir: None, root: String::new() };
        let (mut roads, mut juncs, mut stats) = (Vec::new(), Vec::new(), NetStats::default());
        walk_scene(&files, "", d, Mat4::IDENTITY, 0, &mut Vec::new(), &mut roads, &mut juncs, &mut stats);
        Self::build(roads, juncs, stats)
    }

    fn build(mut roads: Vec<RoadActor>, juncs: Vec<JunctionActor>, mut stats: NetStats) -> Net {
        let min_w = min_lane_width();
        let mut lanes: Vec<Lane> = Vec::new();
        // (guid, left, strip) -> lane, plus whether the lane drives start->end
        let mut by_key: HashMap<(u64, bool, u8), (u32, bool)> = HashMap::new();
        let names: HashMap<u64, String> = roads.iter().map(|r| (r.guid, r.name.clone())).collect();
        // EVOVIEW_TRAFFIC_AI_NARROW=1: strips a hand-made movement
        // (ai_connections) drives count as lanes down to 1.2 m. Off: on
        // Eifel it overshoots the shipped roadcache (1,369 lanes / 385 km
        // against 1,328 / 375; width-only at 2.4 m: 1,306 / 372) and still
        // misses the cache's two lanes on single-track road10 (1.8 m strips,
        // cache index 0 and 1) - how the game lanes those is open.
        let mut ai_used: std::collections::HashSet<(u64, bool, u8)> = std::collections::HashSet::new();
        if crate::envc::var("EVOVIEW_TRAFFIC_AI_NARROW").map_or(false, |v| v == "1") {
            for j in juncs.iter().filter(|j| !j.from_render) {
                for c in &j.conns {
                    for k in 0..2 {
                        ai_used.insert((c.g[k], c.left[k], c.strip[k]));
                    }
                }
            }
        }
        stats.roads = roads.len();
        for r in roads.iter_mut() {
            r.markers.sort_by(|a, b| a.u.total_cmp(&b.u));
            if r.flow == 3 {
                stats.closed += 1;
                continue;
            }
            if r.markers.is_empty() {
                continue;
            }
            // sample the centreline: (position, global parameter)
            let n = r.nodes.len();
            let segs = if r.closed { n } else { n - 1 };
            let mut cl: Vec<(Vec3, f32)> = Vec::new();
            for i in 0..segs {
                let j = (i + 1) % n;
                let (a, _, an) = r.nodes[i];
                let (b, bp, _) = r.nodes[j];
                let (p0, p1, p2, p3) = (a, a + an, b + bp, b);
                let poly = (p1 - p0).length() + (p2 - p1).length() + (p3 - p2).length();
                let k = ((poly / 2.0).ceil() as usize).clamp(1, 400);
                for s in 0..k {
                    let t = s as f32 / k as f32;
                    cl.push((r.xf.transform_point3(bezier(p0, p1, p2, p3, t)), i as f32 + t));
                }
            }
            let (last, _, _) = r.nodes[if r.closed { 0 } else { n - 1 }];
            cl.push((r.xf.transform_point3(last), segs as f32));
            cl.dedup_by(|b, a| (b.0 - a.0).length_squared() < 1e-6);
            if cl.len() < 2 {
                continue;
            }
            let tangents: Vec<Vec3> = (0..cl.len()).map(|i| {
                let a = cl[i.saturating_sub(1)].0;
                let b = cl[(i + 1).min(cl.len() - 1)].0;
                Vec3::new(b.x - a.x, 0.0, b.z - a.z).normalize_or(Vec3::Z)
            }).collect();
            // which driving strips are lanes: wide enough and Driving on
            // every marker
            let mut valid = [[false; 6]; 2];
            if crate::envc::var_os("EVOVIEW_TRAFFIC_LOG").is_some() {
                for side in 0..2 {
                    for strip in 1..=5usize {
                        let lo = r.markers.iter().map(|m| m.w[side][strip]).fold(f32::MAX, f32::min);
                        let hi = r.markers.iter().map(|m| m.w[side][strip]).fold(0.0f32, f32::max);
                        let emerg = r.markers.iter().any(|m| m.t[side][strip - 1] != 0);
                        if hi > 0.3 && (lo < min_w || emerg) {
                            println!("NARROW {} side {} strip {} min {:.2} max {:.2} emergency {}", r.name, side, strip, lo, hi, emerg);
                        }
                    }
                }
            }
            for side in 0..2 {
                for strip in 1..=5usize {
                    let wide = r.markers.iter().all(|m| m.w[side][strip] >= min_w);
                    let used = ai_used.contains(&(r.guid, side == 1, strip as u8))
                        && r.markers.iter().all(|m| m.w[side][strip] >= 1.2);
                    let ok = (wide || used) && r.markers.iter().all(|m| m.t[side][strip - 1] == 0);
                    let any = r.markers.iter().any(|m| m.w[side][strip] > 0.3);
                    if any && !ok {
                        stats.narrow += 1;
                    }
                    valid[side][strip] = ok;
                }
            }
            let count = |side: usize| valid[side][1..].iter().filter(|v| **v).count() as u8;
            let per = [count(0), count(1)];
            let mut made = false;
            for side in 0..2 {
                for strip in 1..=5usize {
                    if !valid[side][strip] {
                        continue;
                    }
                    let left = side == 1;
                    // TwoWay: right drives start->end, left end->start;
                    // OneWay: every lane the flow's way
                    let forward = match r.flow {
                        1 => true,
                        2 => false,
                        _ => !left,
                    };
                    let mut pts: Vec<Vec3> = cl.iter().zip(&tangents).map(|((p, u), t)| {
                        let (w, _) = lerp_marker(&r.markers, *u);
                        let ws = &w[side];
                        let off: f32 = ws[..strip].iter().sum::<f32>() + ws[strip] * 0.5;
                        let rt = right_of(*t);
                        *p + if left { -rt } else { rt } * off
                    }).collect();
                    if !forward {
                        pts.reverse();
                    }
                    let mut l = Lane::from_pts(Kind::Road, pts);
                    if l.len < 1.0 {
                        continue;
                    }
                    l.per_side = per[side].max(1);
                    l.no_spawn = r.no_spawn;
                    l.key = (r.guid, left, strip as u8);
                    stats.lane_km += l.len / 1000.0;
                    by_key.insert(l.key, (lanes.len() as u32, forward));
                    lanes.push(l);
                    made = true;
                }
            }
            if made {
                stats.roads_with_lanes += 1;
            }
        }
        let n_road = lanes.len();
        // junction paths
        stats.junctions = juncs.len();
        let mut bad = Vec::new();
        let mut joined: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
        for (ji, j) in juncs.iter().enumerate() {
            if j.from_render {
                stats.from_render += 1;
            }
            for c in &j.conns {
                stats.connections += 1;
                let la = by_key.get(&(c.g[0], c.left[0], c.strip[0])).copied();
                let lb = by_key.get(&(c.g[1], c.left[1], c.strip[1])).copied();
                let (Some((a, fa)), Some((b, fb))) = (la, lb) else {
                    stats.unresolved += 1;
                    if crate::envc::var_os("EVOVIEW_TRAFFIC_LOG").is_some() {
                        for k in 0..2 {
                            if by_key.contains_key(&(c.g[k], c.left[k], c.strip[k])) {
                                continue;
                            }
                            let why = if !names.contains_key(&c.g[k]) {
                                "no-road".to_string()
                            } else if !(1..=5).contains(&c.strip[k]) {
                                format!("strip{}", c.strip[k])
                            } else if by_key.keys().any(|x| x.0 == c.g[k]) {
                                format!("lane-missing-strip{}-{}", c.strip[k], if c.left[k] { "L" } else { "R" })
                            } else {
                                format!("road-has-no-lanes-strip{}", c.strip[k])
                            };
                            *stats.why.entry(format!("{}{why}", if j.from_render { "render:" } else { "ai:" })).or_insert(0) += 1;
                        }
                    }
                    continue;
                };
                // a forward lane ends at the road's end, a backward one at
                // its beginning
                let ends = |fwd: bool, beg: bool| fwd != beg;
                let (from, to) = if ends(fa, c.beg[0]) && !ends(fb, c.beg[1]) {
                    (a, b)
                } else if ends(fb, c.beg[1]) && !ends(fa, c.beg[0]) {
                    (b, a)
                } else {
                    stats.bad_direction += 1;
                    let pa = if c.beg[0] { lanes[a as usize].pts[0] } else { *lanes[a as usize].pts.last().unwrap() };
                    let pb = if c.beg[1] { lanes[b as usize].pts[0] } else { *lanes[b as usize].pts.last().unwrap() };
                    bad.push((pa, pb));
                    continue;
                };
                if from == to || !joined.insert((from, to)) {
                    continue;
                }
                let (p0, d0) = { let l = &lanes[from as usize]; l.at(l.len) };
                let (p3, d3) = lanes[to as usize].at(0.0);
                let dist = (p3 - p0).length();
                if d0.dot(d3) < -0.9 && dist < 20.0 {
                    stats.uturns += 1;
                    continue;
                }
                if dist < 0.25 {
                    lanes[from as usize].next.push(to);
                    continue;
                }
                let h = (dist * 0.4).min(25.0);
                let (p1, p2) = (p0 + d0 * h, p3 - d3 * h);
                let k = ((dist / 1.5).ceil() as usize).clamp(2, 200);
                let pts: Vec<Vec3> = (0..=k).map(|i| bezier(p0, p1, p2, p3, i as f32 / k as f32)).collect();
                let mut l = Lane::from_pts(Kind::Junction, pts);
                l.junction = ji as u32;
                l.from_to = (from, to);
                let id = lanes.len() as u32;
                l.next.push(to);
                lanes.push(l);
                lanes[from as usize].next.push(id);
                stats.paths += 1;
            }
        }
        // lane ends that meet another lane's start with nothing joining them
        // (roads split without a junction actor)
        let mut starts: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        let cell = |p: Vec3| ((p.x / 4.0).floor() as i32, (p.z / 4.0).floor() as i32);
        for i in 0..n_road {
            starts.entry(cell(lanes[i].pts[0])).or_default().push(i as u32);
        }
        for i in 0..n_road {
            if !lanes[i].next.is_empty() {
                continue;
            }
            let (e, de) = lanes[i].at(lanes[i].len);
            let (cx, cz) = cell(e);
            let mut best: Option<(f32, u32)> = None;
            for dx in -1..=1 {
                for dz in -1..=1 {
                    for &o in starts.get(&(cx + dx, cz + dz)).map_or(&[][..], |v| v.as_slice()) {
                        if o as usize == i || lanes[o as usize].key.0 == lanes[i].key.0 {
                            continue;
                        }
                        let (s, ds) = lanes[o as usize].at(0.0);
                        let d = (s - e).length();
                        if d < 1.0 && ds.dot(de) > 0.7 && best.map_or(true, |b| d < b.0) {
                            best = Some((d, o));
                        }
                    }
                }
            }
            if let Some((_, o)) = best {
                lanes[i].next.push(o);
                stats.snapped += 1;
            }
        }
        stats.dead_ends = lanes.iter().filter(|l| l.next.is_empty()).count();
        // conflicts between the paths of one junction
        let mut by_j: HashMap<u32, Vec<u32>> = HashMap::new();
        for (i, l) in lanes.iter().enumerate() {
            if l.kind == Kind::Junction {
                by_j.entry(l.junction).or_default().push(i as u32);
            }
        }
        for ps in by_j.values() {
            for (x, &p) in ps.iter().enumerate() {
                for &q in &ps[x + 1..] {
                    let (lp, lq) = (&lanes[p as usize], &lanes[q as usize]);
                    if lp.from_to.0 == lq.from_to.0 {
                        continue; // one queue: the lane they leave from orders them
                    }
                    let hit = if lp.from_to.1 == lq.from_to.1 {
                        Some((lp.len, lq.len))
                    } else {
                        crossing(lp, lq)
                    };
                    if let Some((sp, sq)) = hit {
                        lanes[p as usize].conflicts.push((q, sp, sq));
                        lanes[q as usize].conflicts.push((p, sq, sp));
                    }
                }
            }
        }
        // spawn candidates
        let mut spawn = Vec::new();
        let mut spawn_grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        for (i, l) in lanes.iter().enumerate() {
            if l.kind != Kind::Road || l.no_spawn || l.next.is_empty() || l.len < 12.0 {
                continue;
            }
            let mut s = 4.0;
            while s < l.len - 4.0 {
                let p = l.at(s).0;
                spawn_grid.entry(((p.x / GRID).floor() as i32, (p.z / GRID).floor() as i32)).or_default().push(spawn.len() as u32);
                spawn.push((i as u32, s, p));
                s += SPAWN_STEP;
            }
        }
        Net { lanes, stats, spawn, spawn_grid, bad, names }
    }

    pub fn report(&self) -> String {
        let s = &self.stats;
        let paths = self.lanes.iter().filter(|l| l.kind == Kind::Junction).count();
        let conflicts: usize = self.lanes.iter().map(|l| l.conflicts.len()).sum::<usize>() / 2;
        format!(
            "{} road actor(s) ({} with traffic lanes, {} closed), {} lane(s), {:.1} lane-km; {} junction(s) ({} from render connections), \
             {} connection(s) -> {} path(s), {} crossing pair(s); unresolved {}, wrong direction {}, u-turns dropped {}, \
             narrow strips {}, joined without a junction {}, dead ends {}",
            s.roads, s.roads_with_lanes, s.closed, self.lanes.len() - paths, s.lane_km, s.junctions, s.from_render,
            s.connections, paths, conflicts, s.unresolved, s.bad_direction, s.uturns, s.narrow, s.snapped, s.dead_ends)
    }
}

/// First crossing of two paths in plan (within 3 m vertically): the
/// distance along each.
fn crossing(a: &Lane, b: &Lane) -> Option<(f32, f32)> {
    let flat = |p: Vec3| Vec2::new(p.x, p.z);
    for i in 0..a.pts.len().saturating_sub(1) {
        let (a0, a1) = (flat(a.pts[i]), flat(a.pts[i + 1]));
        for j in 0..b.pts.len().saturating_sub(1) {
            let (b0, b1) = (flat(b.pts[j]), flat(b.pts[j + 1]));
            let r = a1 - a0;
            let s = b1 - b0;
            let den = r.perp_dot(s);
            if den.abs() < 1e-9 {
                continue;
            }
            let t = (b0 - a0).perp_dot(s) / den;
            let u = (b0 - a0).perp_dot(r) / den;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                let ya = a.pts[i].y + (a.pts[i + 1].y - a.pts[i].y) * t;
                let yb = b.pts[j].y + (b.pts[j + 1].y - b.pts[j].y) * u;
                if (ya - yb).abs() < 3.0 {
                    let sa = a.s[i] + (a.s[i + 1] - a.s[i]) * t;
                    let sb = b.s[j] + (b.s[j + 1] - b.s[j]) * u;
                    return Some((sa, sb));
                }
            }
        }
    }
    None
}

// ------------------------------------------------------------ vehicles --

/// What the renderer measured from a vehicle's mesh (mesh space).
#[derive(Clone, Copy, Debug)]
pub struct VehGeom {
    /// wheel hubs LF, RF, LR, RR
    pub hubs: [Vec3; 4],
    pub radius: f32,
    /// rear axle -> front axle, unit
    pub fwd: Vec3,
    /// right -> left, unit
    pub left: Vec3,
    pub wheelbase: f32,
    pub length: f32,
    /// the indicator lamps whose vertex colour B is over 0.5 are on the
    /// mesh's left (TrafficVehicleMaterial: Indicator > 0.5 lights those,
    /// 0 < Indicator <= 0.5 the others)
    pub ind_hi_left: bool,
    /// its body marks lamps in its vertex colour (a mesh with none would
    /// read the stream's fill as lamps everywhere: it gets no lamps)
    pub lamps: bool,
    /// the whole mesh's box (mesh space): centre, and half extents across
    /// (along `left`) and along (`fwd`) - the car's contact box
    pub box_c: Vec3,
    pub half_w: f32,
    pub half_l: f32,
}

impl VehGeom {
    pub fn guess(wheelbase: f32) -> VehGeom {
        let (hf, hr) = (wheelbase * 0.5, -wheelbase * 0.5);
        VehGeom {
            hubs: [Vec3::new(0.8, 0.32, hf), Vec3::new(-0.8, 0.32, hf), Vec3::new(0.8, 0.32, hr), Vec3::new(-0.8, 0.32, hr)],
            radius: 0.32, fwd: Vec3::Z, left: Vec3::X, wheelbase, length: wheelbase + 1.8, ind_hi_left: true, lamps: true,
            box_c: Vec3::new(0.0, 0.7, 0.0), half_w: 0.9, half_l: wheelbase * 0.5 + 0.9,
        }
    }

    /// Mesh-space front axle centre.
    fn front(&self) -> Vec3 {
        (self.hubs[0] + self.hubs[1]) * 0.5
    }

    /// The mesh's up: fwd x left, or its opposite, whichever has +Y.
    fn up(&self) -> Vec3 {
        let u = self.fwd.cross(self.left).normalize_or(Vec3::Y);
        if u.y < 0.0 { -u } else { u }
    }

    /// From a traffic prop's rest skeleton (bones Body, LF, RF, LR, RR, any
    /// order) and the lowest vertex under each wheel bone (mesh space).
    /// None when a wheel bone is missing.
    pub fn from_bones(hub: [Option<Vec3>; 4], wheel_low: [f32; 4], bb: (Vec3, Vec3)) -> Option<VehGeom> {
        let z_extent = (bb.0.z, bb.1.z);
        let h = [hub[0]?, hub[1]?, hub[2]?, hub[3]?];
        let fm = (h[0] + h[1]) * 0.5;
        let rm = (h[2] + h[3]) * 0.5;
        let wheelbase = (fm - rm).length();
        if wheelbase < 0.5 {
            return None;
        }
        let fwd = (fm - rm) / wheelbase;
        let left = (h[0] - h[1] + h[2] - h[3]).normalize_or(Vec3::X);
        let radius = (0..4).map(|k| h[k].y - wheel_low[k]).filter(|r| *r > 0.1).fold(0.0f32, f32::max);
        Some(VehGeom {
            hubs: h,
            radius: if radius > 0.1 { radius } else { 0.32 },
            fwd,
            left,
            wheelbase,
            length: (z_extent.1 - z_extent.0).abs().max(wheelbase + 1.0),
            ind_hi_left: true,
            lamps: true,
            box_c: (bb.0 + bb.1) * 0.5,
            half_w: ((bb.1 - bb.0).abs().dot(left.abs()) * 0.5).max(0.5),
            half_l: ((bb.1 - bb.0).abs().dot(fwd.abs()) * 0.5).max(wheelbase * 0.5 + 0.3),
        })
    }
}

// ------------------------------------------------------------- drive hook --

/// What a drive needs before its track loads: the graph and settings, so the
/// track loader can add the settings' vehicle meshes (load.rs
/// traffic_meshes), which in turn report each vehicle's geometry back here.
pub struct Prep {
    pub net: Net,
    pub set: Settings,
    pub geom: Vec<Option<VehGeom>>,
    pub quantity: f32,
}

static PREP: std::sync::Mutex<Option<Prep>> = std::sync::Mutex::new(None);

/// Instance rows each vehicle part has room for: every car of one type.
pub fn slots(set: &Settings, quantity: f32) -> usize {
    ((set.p.max_cars as f32 * quantity.max(1.0)).ceil() as usize).clamp(1, 256)
}

/// Load the graph for a drive on `track`, when wanted: EVOVIEW_TRAFFIC
/// (off/low/medium/high or a factor) or, unset, free roam at medium.
pub fn prepare(pkg: &Path, track: &str, free_roam: bool) {
    let q = quantity_from_env().unwrap_or(if free_roam { 1.0 } else { 0.0 });
    if q <= 0.0 {
        return;
    }
    let t0 = std::time::Instant::now();
    let files = Files::open(pkg, track);
    let set = Settings::load(&files);
    // (a map being edited: its lanes come when it is driven, the vehicles now)
    let edit = crate::edit::on();
    if set.vehicles.is_empty() {
        println!("traffic: no vehicles in the traffic settings - off");
        return;
    }
    let net = match Net::load(&files) {
        Ok(n) if !n.spawn.is_empty() => n,
        _ if edit => Net::from_scene(&[]),
        Ok(_) => {
            println!("traffic: {track} has no traffic lanes - off");
            return;
        }
        Err(e) => {
            println!("traffic: {e} - off");
            return;
        }
    };
    println!("traffic: {} ({:.1}s); quantity {q}", net.report(), t0.elapsed().as_secs_f32());
    let n = set.vehicles.len();
    *PREP.lock().unwrap() = Some(Prep { net, set, geom: vec![None; n], quantity: q });
}

/// The vehicles' mesh paths and instance slots, for the track loader.
pub fn wanted_meshes() -> Option<(Vec<String>, usize)> {
    let g = PREP.lock().unwrap();
    let p = g.as_ref()?;
    Some((p.set.vehicles.iter().map(|v| v.mesh.clone()).collect(), slots(&p.set, p.quantity)))
}

pub fn set_geom(vt: usize, g: VehGeom) {
    if let Some(p) = PREP.lock().unwrap().as_mut() {
        if let Some(x) = p.geom.get_mut(vt) {
            *x = Some(g);
        }
    }
}

/// The traffic for the drive, once the track (and the vehicles' meshes)
/// loaded. Vehicles whose mesh did not load never spawn.
pub fn take() -> Option<Traffic> {
    let p = PREP.lock().unwrap().take()?;
    // EVOVIEW_TRAFFIC_SEED=n: the same cars every run (A/B captures; with a
    // fixed step seed 1)
    let seed = crate::envc::var("EVOVIEW_TRAFFIC_SEED").ok().and_then(|v| v.parse().ok())
        .or_else(|| crate::envc::var_os("EVOVIEW_FIXED_DT").map(|_| 1))
        .unwrap_or_else(|| std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |d| d.as_nanos() as u64));
    let mut t = Traffic::new(p.net, p.set, seed);
    t.quantity = p.quantity;
    for (k, g) in p.geom.iter().enumerate() {
        match g {
            Some(g) => t.geom[k] = *g,
            None => t.set.vehicles[k].prob = 0.0,
        }
    }
    if t.set.vehicles.iter().all(|v| v.prob <= 0.0) {
        println!("traffic: no vehicle mesh loaded - off");
        return None;
    }
    Some(t)
}

// ----------------------------------------------------------------- sim --

pub struct Car {
    pub id: u32,
    pub vt: usize,
    /// lanes, the current one first; `s` is from the start of route[0]
    route: Vec<u32>,
    s: f32,
    pub v: f32,
    v_pref: f32,
    pub body: Mat4,
    pub wheels: [Mat4; 4],
    /// the paint (linear rgb), None = the material's own
    pub color: Option<[f32; 3]>,
    spin: f32,
    steer: f32,
    wait: f32,
    parked: f32,
    y_front: f32,
    y_rear: f32,
    placed: bool,
    /// the junction path it is waiting to enter (yielding)
    pub yielding: bool,
    /// index in `route` of the lane the front axle is on
    cur: usize,
    /// went through on patience (counted once per wait)
    pushed: bool,
    /// lamps lit (LAMP_*), for the renderer
    pub lights: u32,
    /// brake lamps held on for this long yet (no flicker)
    brake_t: f32,
    /// how dark it has to be before this car's headlights come on (sky
    /// night 0..1; spread so a street does not switch on at once)
    dusk: f32,
    /// seconds left standing after the player hit it (hazard lights)
    pub hit: f32,
}

/// Lamp bits of `Car::lights`. TrafficVehicleMaterial lights them by the
/// vertex colour of the body: G front lights (FrontLights x
/// ColorFrontLights), R rear (BackLights x 4 x ColorBackLights), B the
/// indicators, B > 0.5 one side, below the other (VehGeom::ind_hi_left).
pub const LAMP_FRONT: u32 = 1;
pub const LAMP_TAIL: u32 = 2;
pub const LAMP_BRAKE: u32 = 4;
/// the indicator lamps with B > 0.5 / B <= 0.5 (lit phase of the blink)
pub const LAMP_IND_HI: u32 = 8;
pub const LAMP_IND_LO: u32 = 16;

/// The player's car as the traffic sees it (render.rs builds it from the
/// TrackDrive, as race.rs boxes its cars).
#[derive(Clone, Copy, Debug)]
pub struct Player {
    /// contact box centre (at the car's origin height)
    pub c: Vec3,
    /// unit, flat
    pub fwd: Vec3,
    pub half_w: f32,
    pub half_l: f32,
    /// world, horizontal
    pub vel: Vec3,
    pub mass: f32,
    /// yaw inertia, kg m^2
    pub iz: f32,
    /// the car's origin (its yaw kick is about it)
    pub origin: Vec3,
}

/// What a contact does to the player's car: TrackDrive::nudge's position
/// shift, velocity change and yaw rate change.
#[derive(Clone, Copy, Debug, Default)]
pub struct Push {
    pub dp: Vec3,
    pub dv: Vec3,
    pub dr: f32,
}

/// Two boxes in the ground plane (centre, unit forward, unit left, half
/// length, half width): the separating-axis overlap as (normal from a to
/// b, depth, contact point on a's face) - race.rs `overlap`.
fn box_overlap(a: (Vec3, Vec3, Vec3, f32, f32), b: (Vec3, Vec3, Vec3, f32, f32)) -> Option<(Vec3, f32, Vec3)> {
    let (ca, fa, la, ha, wa) = a;
    let (cb, fb, lb, hb, wb) = b;
    let d = Vec3::new(cb.x - ca.x, 0.0, cb.z - ca.z);
    let mut best = (f32::MAX, Vec3::X);
    for ax in [fa, la, fb, lb] {
        let ra = ha * fa.dot(ax).abs() + wa * la.dot(ax).abs();
        let rb = hb * fb.dot(ax).abs() + wb * lb.dot(ax).abs();
        let dist = d.dot(ax);
        let o = ra + rb - dist.abs();
        if o <= 0.0 {
            return None;
        }
        if o < best.0 {
            best = (o, if dist >= 0.0 { ax } else { -ax });
        }
    }
    let n = best.1;
    let ra = ha * fa.dot(n).abs() + wa * la.dot(n).abs();
    Some((n, best.0, Vec3::new(ca.x, ca.y, ca.z) + n * (ra - best.0 * 0.5)))
}

pub struct Run {
    pub spawned: u32,
    pub despawned: u32,
    pub dead_end: u32,
    pub forced: u32,
    pub overlap_max: u32,
    pub yields: u32,
    /// player contacts (a new one per car per second)
    pub hits: u32,
}

pub struct Traffic {
    pub net: Net,
    pub set: Settings,
    pub geom: Vec<VehGeom>,
    pub cars: Vec<Car>,
    rng: u64,
    t_spawn: f32,
    next_id: u32,
    /// 0..24
    pub hour: f32,
    /// 0 = Monday .. 6
    pub weekday: u32,
    /// Off 0, Low 0.5, Medium 1, High 1.5 (the game's factors are unknown)
    pub quantity: f32,
    pub run: Run,
    first: bool,
    /// lane -> cars on it (rebuilt each step)
    on_lane: HashMap<u32, Vec<(usize, f32)>>,
    /// how dark it is (sky night, 0 day .. 1 night): headlights and tail
    /// lights
    pub night: f32,
    /// seconds run (the indicators' blink)
    clock: f32,
    /// the camera (eye, unit forward) last frame: new cars appear out of
    /// its view, or far down it (no popping in front of the player)
    pub look: Option<(Vec3, Vec3)>,
}

pub fn quantity_from_env() -> Option<f32> {
    match crate::envc::var("EVOVIEW_TRAFFIC").ok()?.to_lowercase().as_str() {
        "0" | "off" | "none" => Some(0.0),
        "low" => Some(0.5),
        "1" | "on" | "medium" | "" => Some(1.0),
        "high" => Some(1.5),
        v => v.parse::<f32>().ok(),
    }
}

impl Traffic {
    pub fn new(net: Net, set: Settings, seed: u64) -> Traffic {
        let geom = set.vehicles.iter().map(|v| VehGeom::guess(if v.wheelbase > 0.0 { v.wheelbase } else { set.p.wheelbase })).collect();
        Traffic {
            net, set, geom, cars: Vec::new(), rng: seed | 1, t_spawn: 0.0, next_id: 1,
            hour: 13.0, weekday: 2, quantity: 1.0,
            run: Run { spawned: 0, despawned: 0, dead_end: 0, forced: 0, overlap_max: 0, yields: 0, hits: 0 },
            first: true, on_lane: HashMap::new(), night: 0.0, clock: 0.0, look: None,
        }
    }

    /// Starts over: no cars, and on other lanes when there are some.
    pub fn restart(&mut self, net: Option<Net>, quantity: f32) {
        if let Some(n) = net {
            self.net = n;
        }
        self.cars.clear();
        self.on_lane.clear();
        (self.t_spawn, self.first, self.quantity) = (0.0, true, quantity);
    }

    fn rand(&mut self) -> f32 {
        // xorshift64*
        let mut x = self.rng;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng = x;
        ((x.wrapping_mul(0x2545F4914F6CDD1D) >> 40) as f32) / (1u64 << 24) as f32
    }

    fn lane(&self, i: u32) -> &Lane {
        &self.net.lanes[i as usize]
    }

    fn route_len(&self, c: &Car, upto: usize) -> f32 {
        c.route[..upto].iter().map(|&l| self.lane(l).len).sum()
    }

    /// Route point at distance `x` from the start of route[0].
    fn route_at(&self, route: &[u32], x: f32) -> (Vec3, Vec3, u32) {
        let mut acc = 0.0;
        for (k, &l) in route.iter().enumerate() {
            let ln = self.lane(l);
            if x <= acc + ln.len || k + 1 == route.len() {
                let (p, d) = ln.at(x - acc);
                return (p, d, l);
            }
            acc += ln.len;
        }
        (Vec3::ZERO, Vec3::Z, u32::MAX)
    }

    fn pick_next(&mut self, lane: u32) -> Option<u32> {
        let n = self.lane(lane).next.len();
        if n == 0 {
            return None;
        }
        let k = ((self.rand() * n as f32) as usize).min(n - 1);
        Some(self.lane(lane).next[k])
    }

    /// Keep `ahead` metres of route past the car's position.
    fn extend(&mut self, ci: usize, ahead: f32) {
        loop {
            let c = &self.cars[ci];
            let total = self.route_len(c, c.route.len());
            if total - c.s >= ahead {
                return;
            }
            let last = *c.route.last().unwrap();
            match self.pick_next(last) {
                Some(n) => self.cars[ci].route.push(n),
                None => return,
            }
        }
    }

    fn base_speed(&self, vt: usize, lane: u32) -> f32 {
        let p = &self.set.p;
        let multi = self.lane(lane).per_side as u32 >= p.multi_threshold;
        let v = if multi { p.avg_speed_multi } else { p.avg_speed };
        v * self.set.vehicles.get(vt).map_or(1.0, |d| d.speed_factor)
    }

    fn vehicle_weights(&self) -> Vec<f32> {
        let (h, w) = (self.hour / 24.0, self.weekday as f32 / 7.0);
        self.set.vehicles.iter().map(|v| (v.prob * v.day.at(h) * v.week.at(w)).max(0.0)).collect()
    }

    fn pick_vehicle(&mut self) -> Option<usize> {
        let w = self.vehicle_weights();
        let sum: f32 = w.iter().sum();
        if sum <= 0.0 {
            return None;
        }
        let mut r = self.rand() * sum;
        for (i, x) in w.iter().enumerate() {
            if r < *x {
                return Some(i);
            }
            r -= x;
        }
        Some(w.len() - 1)
    }

    /// One of the vehicle's body colours, by weight.
    fn pick_color(&mut self, vt: usize) -> Option<[f32; 3]> {
        // EVOVIEW_TRAFFIC_PAINT=r,g,b (linear): every car that colour (to
        // see which surfaces take the paint)
        if let Ok(v) = crate::envc::var("EVOVIEW_TRAFFIC_PAINT") {
            let c: Vec<f32> = v.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            if c.len() == 3 {
                return Some([c[0], c[1], c[2]]);
            }
        }
        let sum: f32 = self.set.vehicles.get(vt)?.colors.iter().map(|c| c.1).sum();
        if sum <= 0.0 {
            return None;
        }
        let mut r = self.rand() * sum;
        let cols = &self.set.vehicles[vt].colors;
        for (c, w) in cols {
            if r < *w {
                return Some(*c);
            }
            r -= w;
        }
        cols.last().map(|c| c.0)
    }

    /// Cars wanted around the viewer.
    fn cap(&self, viewer: Vec3) -> usize {
        // local lane length within the despawn radius / metres per car
        let r = self.set.p.despawn;
        let (cx, cz) = ((viewer.x / GRID).floor() as i32, (viewer.z / GRID).floor() as i32);
        let k = (r / GRID).ceil() as i32;
        let mut pts = 0usize;
        for dx in -k..=k {
            for dz in -k..=k {
                if let Some(v) = self.net.spawn_grid.get(&(cx + dx, cz + dz)) {
                    pts += v.iter().filter(|&&i| (self.net.spawn[i as usize].2 - viewer).length() < r).count();
                }
            }
        }
        let metres = pts as f32 * SPAWN_STEP;
        let per_car = crate::envc::var("EVOVIEW_TRAFFIC_M_PER_CAR").ok().and_then(|v| v.parse().ok()).unwrap_or(40.0f32);
        let local = (metres / per_car) as usize;
        ((self.set.p.max_cars.min(local.max(6)) as f32) * self.quantity * self.density()).round() as usize
    }

    /// How busy the roads are at `hour` / `weekday`: the vehicles' day and
    /// week curves summed by their probability, over the same at the
    /// busiest hour of a weekday (1 = as many cars as `quantity` gives; the
    /// urban curve is 0.15 at night, ~1 from 9 to 20 h, 0.8 at weekends).
    pub fn density(&self) -> f32 {
        let at = |hour: f32, wd: f32| -> f32 {
            self.set.vehicles.iter().map(|v| (v.prob * v.day.at(hour / 24.0) * v.week.at(wd / 7.0)).max(0.0)).sum()
        };
        let peak = (0..96).map(|k| at(k as f32 * 0.25, 2.0)).fold(0.0f32, f32::max);
        if peak <= 0.0 {
            return 1.0;
        }
        (at(self.hour, self.weekday as f32) / peak).clamp(0.0, 1.0)
    }

    /// Whether a car appearing at `p` could be seen popping in: inside the
    /// camera's view cone (+-60 degrees, wider than any drive camera's
    /// half-angle across) nearer than EVOVIEW_TRAFFIC_HIDE m (200; 0 =
    /// anywhere).
    fn in_view(&self, p: Vec3) -> bool {
        let Some((eye, fwd)) = self.look else { return false };
        let hide = crate::envc::var("EVOVIEW_TRAFFIC_HIDE").ok().and_then(|v| v.parse().ok()).unwrap_or(200.0f32);
        let to = p + Vec3::Y * 0.8 - eye;
        let d = to.length();
        d < hide && to.dot(fwd) > d * 0.5
    }

    fn try_spawn(&mut self, viewer: Vec3, lo: f32, hi: f32) -> bool {
        self.try_spawn_x(viewer, lo, hi, false)
    }

    /// `hidden`: only where the camera does not see it appear (in_view).
    fn try_spawn_x(&mut self, viewer: Vec3, lo: f32, hi: f32, hidden: bool) -> bool {
        let (cx, cz) = ((viewer.x / GRID).floor() as i32, (viewer.z / GRID).floor() as i32);
        let k = (hi / GRID).ceil() as i32;
        let mut cand: Vec<u32> = Vec::new();
        for dx in -k..=k {
            for dz in -k..=k {
                if let Some(v) = self.net.spawn_grid.get(&(cx + dx, cz + dz)) {
                    for &i in v {
                        let sp = self.net.spawn[i as usize].2;
                        let d = (sp - viewer).length();
                        if d >= lo && d <= hi && !(hidden && self.in_view(sp)) {
                            cand.push(i);
                        }
                    }
                }
            }
        }
        if cand.is_empty() {
            return false;
        }
        for _ in 0..12 {
            let i = cand[((self.rand() * cand.len() as f32) as usize).min(cand.len() - 1)];
            let (lane, s, p) = self.net.spawn[i as usize];
            // multi-lane roads are favoured
            let bias = if self.lane(lane).per_side as u32 >= self.set.p.multi_threshold { self.set.p.multi_bias } else { 1.0 };
            if self.rand() * self.set.p.multi_bias > bias {
                continue;
            }
            let clear = self.cars.iter().all(|c| (c.body.w_axis.truncate() - p).length() > self.set.p.safety + 6.0);
            if !clear {
                continue;
            }
            let Some(vt) = self.pick_vehicle() else { return false };
            let spread = 0.9 + 0.2 * self.rand();
            let v_pref = self.base_speed(vt, lane) * spread;
            let id = self.next_id;
            self.next_id += 1;
            let g = self.geom[vt];
            let color = self.pick_color(vt);
            let mut c = Car {
                id, vt, route: vec![lane], s, v: v_pref * 0.7, v_pref,
                body: Mat4::from_translation(p), wheels: [Mat4::IDENTITY; 4], color, spin: 0.0, steer: 0.0,
                wait: 0.0, parked: 0.0, y_front: p.y, y_rear: p.y, placed: false, yielding: false, cur: 0, pushed: false,
                lights: 0, brake_t: 0.0, dusk: 0.3 + 0.4 * self.rand(), hit: 0.0,
            };
            // a short history behind, so the rear axle has a lane to stand on
            if c.s < g.wheelbase + 1.0 {
                c.s = (g.wheelbase + 1.0).min(self.lane(lane).len - 0.5);
            }
            self.cars.push(c);
            self.run.spawned += 1;
            return true;
        }
        false
    }

    /// The nearest thing ahead on the car's route: (distance from its
    /// front axle, its speed).
    fn leader(&self, ci: usize, look: f32, player: Option<&Player>) -> Option<(f32, f32)> {
        let c = &self.cars[ci];
        let mut best: Option<(f32, f32)> = None;
        let mut acc = 0.0f32;
        for &l in &c.route {
            if acc - c.s > look {
                break;
            }
            if let Some(list) = self.on_lane.get(&l) {
                for &(oj, os) in list {
                    if oj == ci {
                        continue;
                    }
                    let d = acc + os - c.s;
                    if d <= 0.0 {
                        continue;
                    }
                    let o = &self.cars[oj];
                    // front axle to front axle, less the leader's axle-to-rear
                    // and our nose
                    let gap = d - self.geom[o.vt].length * 0.8 - self.geom[c.vt].length * 0.15;
                    if best.map_or(true, |b| gap < b.0) {
                        best = Some((gap, o.v));
                    }
                }
            }
            acc += self.lane(l).len;
        }
        // the player, if their car is on our way: our path within half our
        // width of their box (in their frame), gap to its near end; their
        // speed along our way, so one coming at us or across is standing
        if let Some(pl) = player {
            let mut x = c.s;
            let hw = self.geom[c.vt].half_w + 0.3;
            let pf = Vec3::new(pl.fwd.x, 0.0, pl.fwd.z).normalize_or(Vec3::Z);
            let pr = right_of(pf);
            while x < c.s + look.min(80.0) {
                let (p, d, _) = self.route_at(&c.route, x);
                let rel = p - pl.c;
                if rel.y.abs() < 3.0 && rel.dot(pf).abs() < pl.half_l + hw && rel.dot(pr).abs() < pl.half_w + hw {
                    // our front axle to the box, less our nose
                    let gap = x - c.s - self.geom[c.vt].length * 0.2;
                    if best.map_or(true, |b| gap < b.0) {
                        best = Some((gap, pl.vel.dot(d).max(0.0)));
                    }
                    break;
                }
                x += 1.0;
            }
        }
        best
    }

    /// Who keeps the car out of junction path `p`: (car index, already on
    /// the crossing path, its speed). Geometric right of way: a car already
    /// on a crossing path that has not cleared the crossing keeps it; of two
    /// cars still to enter, the one arriving later yields (ties: the lower
    /// id goes).
    fn blocker(&self, ci: usize, p: u32, my_eta: f32) -> Option<(usize, bool, f32)> {
        let me = &self.cars[ci];
        for &(q, _sp, sq) in &self.lane(p).conflicts {
            if let Some(list) = self.on_lane.get(&q) {
                for &(oj, os) in list {
                    if oj != ci && os < sq + self.geom[self.cars[oj].vt].length {
                        return Some((oj, true, self.cars[oj].v));
                    }
                }
            }
            // cars about to take q
            let from = self.lane(q).from_to.0;
            if let Some(list) = self.on_lane.get(&from) {
                for &(oj, os) in list {
                    let o = &self.cars[oj];
                    if oj == ci || o.route.get(o.cur + 1) != Some(&q) {
                        continue;
                    }
                    let rem = self.lane(from).len - os;
                    let eta = rem / o.v.max(0.5);
                    if rem < 25.0 && !o.yielding && (eta + 0.3 < my_eta || ((eta - my_eta).abs() <= 0.3 && o.id < me.id)) {
                        return Some((oj, false, o.v));
                    }
                }
            }
        }
        None
    }

    /// One step. `viewer`: the camera / player position; `player`: the
    /// player's car (position, speed) as an obstacle; `ground`: snaps the
    /// wheels to the drivable surface.
    pub fn step(&mut self, dt: f32, viewer: Vec3, player: Option<&Player>, ground: Option<&crate::trackdrive::Ground>) {
        if self.net.lanes.is_empty() || self.set.vehicles.is_empty() {
            return;
        }
        let p = self.set.p.clone();
        // despawn
        let before = self.cars.len();
        let mut dead = 0;
        self.cars.retain(|c| {
            let far = (c.body.w_axis.truncate() - viewer).length() > p.despawn;
            let park = c.parked > p.dead_end_park;
            if park && !far {
                dead += 1;
            }
            !(far || park)
        });
        self.run.dead_end += dead;
        self.run.despawned += (before - self.cars.len()) as u32;
        // spawn: the first frame fills the ring's inside too (the game's
        // spawn boost when a player joins)
        let cap = self.cap(viewer);
        if self.first {
            self.first = false;
            let mut tries = 0;
            while self.cars.len() < cap && tries < cap * 4 {
                // EVOVIEW_TRAFFIC_NEAR: the fill's inner radius (40 m; less to
                // see cars at once in a capture)
                let near = crate::envc::var("EVOVIEW_TRAFFIC_NEAR").ok().and_then(|v| v.parse().ok()).unwrap_or(40.0f32);
                self.try_spawn(viewer, near, p.spawn_max);
                tries += 1;
            }
        }
        self.t_spawn += dt;
        while self.t_spawn >= p.spawn_delay {
            self.t_spawn -= p.spawn_delay;
            if self.cars.len() < cap {
                // out of the camera's sight (EVOVIEW_TRAFFIC_HIDE=0: anywhere)
                self.try_spawn_x(viewer, p.spawn_min, p.spawn_max, true);
            }
        }
        // who is on which lane
        self.on_lane.clear();
        for i in 0..self.cars.len() {
            let mut x = self.cars[i].s;
            let n = self.cars[i].route.len();
            for k in 0..n {
                let l = self.cars[i].route[k];
                let len = self.lane(l).len;
                if x <= len || k + 1 == n {
                    self.on_lane.entry(l).or_default().push((i, x));
                    self.cars[i].cur = k;
                    break;
                }
                x -= len;
            }
        }
        let accel = p.max_accel.min(3.0);
        let brake = 6.0f32;
        let mut moves: Vec<(f32, bool, bool, bool)> = Vec::with_capacity(self.cars.len());
        for ci in 0..self.cars.len() {
            let look = {
                let c = &self.cars[ci];
                c.v * c.v / (2.0 * brake) + 40.0
            };
            self.extend(ci, look + 10.0);
            let c = &self.cars[ci];
            // curvature and junction caps ahead
            let mut v_cap = c.v_pref;
            let mut x = c.s;
            let (mut prev_p, mut prev_d, _) = self.route_at(&c.route, x);
            while x < c.s + look {
                x += 4.0;
                let (pt, d, l) = self.route_at(&c.route, x);
                let ang = prev_d.dot(d).clamp(-1.0, 1.0).acos();
                let ds = (pt - prev_p).length().max(0.5);
                let k = ang / ds;
                let mut v_here = if k > 1e-4 { (p.curve_lat / k).sqrt().max(p.min_speed) } else { f32::MAX };
                if self.lane(l).kind == Kind::Junction {
                    v_here = v_here.min((c.v_pref * p.junction_factor).max(p.min_speed));
                }
                let reach = (v_here * v_here + 2.0 * brake * (x - c.s - 4.0).max(0.0)).sqrt();
                v_cap = v_cap.min(reach);
                prev_p = pt;
                prev_d = d;
            }
            // the car ahead
            if let Some((gap, lv)) = self.leader(ci, look, player) {
                let want = p.stop_gap + c.v * 1.2;
                let room = (gap - want).max(0.0);
                v_cap = v_cap.min((lv.max(0.0).powi(2) + 2.0 * brake * room).sqrt());
                if gap < p.stop_gap {
                    v_cap = 0.0;
                }
            }
            // a junction ahead: yield at its start when another car has the
            // right of way
            let mut yielding = false;
            let mut pushed = false;
            let mut acc = 0.0;
            for (k, &l) in c.route.iter().enumerate() {
                if acc - c.s > look {
                    break;
                }
                let ln = self.lane(l);
                if ln.kind == Kind::Junction && k > 0 && acc > c.s {
                    let dist = acc - c.s;
                    let eta = dist / c.v.max(0.5);
                    // patience: after 8 s a waiting car stops yielding to cars
                    // that are only approaching; one already in the crossing
                    // keeps it unless the wait passes 20 s (gridlock)
                    if dist < 30.0 {
                        if let Some((b, on, _)) = self.blocker(ci, l, eta) {
                            let hold = if on { c.wait < 20.0 } else { c.wait < 8.0 };
                            if hold {
                                yielding = true;
                                let room = (dist - 1.0).max(0.0);
                                v_cap = v_cap.min((2.0 * brake * room).sqrt());
                            } else if { pushed = true; crate::envc::var_os("EVOVIEW_TRAFFIC_LOG").is_some() && !c.pushed } {
                                let bc = &self.cars[b];
                                println!("FORCED car {} at junction {} ({:.0}, {:.0}) after {:.1}s: car {} {} at {:.1} m/s",
                                         c.id, ln.junction, ln.pts[0].x, ln.pts[0].z, c.wait, bc.id,
                                         if on { "in the crossing" } else { "approaching" }, bc.v);
                            }
                        }
                    }
                    break;
                }
                acc += ln.len;
            }
            // hit by the player: it stops where it is for a while
            if c.hit > 0.0 {
                v_cap = 0.0;
            }
            let total = self.route_len(c, c.route.len());
            let dead_end = total - c.s < look && self.lane(*c.route.last().unwrap()).next.is_empty();
            if dead_end {
                let room = (total - c.s - 1.0).max(0.0);
                v_cap = v_cap.min((2.0 * brake * room).sqrt());
            }
            let dv = (v_cap - c.v).clamp(-brake * 1.5 * dt, accel * dt);
            moves.push(((c.v + dv).max(0.0), yielding, dead_end, pushed));
        }
        let mut forced = 0;
        let mut yields = 0;
        self.clock += dt;
        // indicators blink at ~1.5 Hz, every car in step
        let blink_on = (self.clock * 1.5).fract() < 0.5;
        for (ci, (v, yielding, dead_end, pushed)) in moves.into_iter().enumerate() {
            let turn = self.turn_ahead(ci, 35.0);
            let g_hi_left = self.geom[self.cars[ci].vt].ind_hi_left;
            let has_lamps = self.geom[self.cars[ci].vt].lamps;
            let night = self.night;
            let c = &mut self.cars[ci];
            if yielding && !c.yielding {
                yields += 1;
            }
            // lamps: brakes when slowing harder than a lift-off or standing
            // (held 0.4 s so they do not flicker), headlights and tail
            // lights once it is dark enough for this car, the indicator for
            // a turn at the next junction
            let decel = (c.v - v) / dt.max(1e-4);
            if decel > 1.2 || (v < 0.5 && dt > 0.0) {
                c.brake_t = 0.4;
            } else {
                c.brake_t = (c.brake_t - dt).max(0.0);
            }
            let mut lamps = 0;
            if night > c.dusk {
                lamps |= LAMP_FRONT | LAMP_TAIL;
            }
            if c.brake_t > 0.0 && c.parked <= 0.0 {
                lamps |= LAMP_BRAKE;
            }
            if c.hit > 0.0 {
                c.hit = (c.hit - dt).max(0.0);
                // hazards
                if blink_on {
                    lamps |= LAMP_IND_HI | LAMP_IND_LO;
                }
            } else if turn != 0 && blink_on {
                // turn -1 left: the lamps on the mesh's left
                lamps |= if (turn < 0) == g_hi_left { LAMP_IND_HI } else { LAMP_IND_LO };
            }
            c.lights = if has_lamps { lamps } else { 0 };
            c.yielding = yielding;
            c.v = v;
            c.s += v * dt;
            if v < 0.3 {
                c.wait += dt;
                if dead_end {
                    c.parked += dt;
                }
            } else {
                c.wait = 0.0;
            }
            if pushed && !c.pushed {
                forced += 1;
            }
            c.pushed = pushed;
        }
        self.run.forced += forced;
        self.run.yields += yields;
        // drop the lanes well behind
        for ci in 0..self.cars.len() {
            loop {
                let c = &self.cars[ci];
                let first = self.lane(c.route[0]).len;
                let behind = self.geom[c.vt].wheelbase + 4.0;
                if c.route.len() > 1 && c.s - first > behind {
                    let c = &mut self.cars[ci];
                    c.s -= first;
                    c.route.remove(0);
                } else {
                    break;
                }
            }
        }
        self.pose(dt, ground);
    }

    fn pose(&mut self, dt: f32, ground: Option<&crate::trackdrive::Ground>) {
        for ci in 0..self.cars.len() {
            let (vt, s, route) = {
                let c = &self.cars[ci];
                (c.vt, c.s, c.route.clone())
            };
            let g = self.geom[vt];
            let (mut pf, df, _) = self.route_at(&route, s);
            let (mut pr, _, _) = self.route_at(&route, s - g.wheelbase);
            let snap = |p: Vec3| -> f32 {
                ground.and_then(|gr| gr.probe(p.x, p.z, p.y + 2.5)).map(|h| h.y).filter(|y| (y - p.y).abs() < 4.0).unwrap_or(p.y)
            };
            let (yf, yr) = (snap(pf), snap(pr));
            let c = &mut self.cars[ci];
            let k = if c.placed { (dt * 12.0).min(1.0) } else { 1.0 };
            c.y_front += (yf - c.y_front) * k;
            c.y_rear += (yr - c.y_rear) * k;
            c.placed = true;
            pf.y = c.y_front;
            pr.y = c.y_rear;
            let fw = (pf - pr).normalize_or(df);
            // body: mesh forward -> world forward, mesh up -> world up
            // (a proper rotation; left follows)
            let up_w = {
                let side = Vec3::new(-fw.z, 0.0, fw.x).normalize_or(Vec3::X);
                side.cross(fw).normalize_or(Vec3::Y)
            };
            let up_w = if up_w.y < 0.0 { -up_w } else { up_w };
            let up_m = g.fwd.cross(g.left).normalize_or(Vec3::Y);
            let up_m = if up_m.y < 0.0 { -up_m } else { up_m };
            let mw = Mat3::from_cols(fw, up_w, fw.cross(up_w));
            let mm = Mat3::from_cols(g.fwd, up_m, g.fwd.cross(up_m));
            let rot = mw * mm.transpose();
            // the mesh's front axle lands on the path point
            let origin = pf - rot * (g.front() - g.up() * g.radius);
            let body = Mat4::from_cols(rot.x_axis.extend(0.0), rot.y_axis.extend(0.0), rot.z_axis.extend(0.0), origin.extend(1.0));
            // steering: the path's heading at the front axle against the body
            let side_flat = Vec3::new(fw.x, 0.0, fw.z).normalize_or(Vec3::Z);
            let steer = side_flat.cross(Vec3::new(df.x, 0.0, df.z)).y.asin().clamp(-0.6, 0.6);
            c.steer += (steer - c.steer) * (dt * 8.0).min(1.0);
            c.spin += c.v * dt / g.radius.max(0.15);
            c.body = body;
            for w in 0..4 {
                let hub = g.hubs[w];
                let mut m = Mat4::from_translation(hub);
                if w < 2 {
                    m *= Mat4::from_axis_angle(up_m, c.steer);
                }
                // forward roll about the axle: the top of the wheel moves
                // forward (sign from the mesh's own handedness)
                let sign = if g.fwd.cross(g.left).dot(up_m) > 0.0 { 1.0 } else { -1.0 };
                m *= Mat4::from_axis_angle(g.left, c.spin * sign);
                m *= Mat4::from_translation(-hub);
                c.wheels[w] = body * m;
            }
        }
    }

    /// The turn (-1 left, 1 right) of the junction path the car is on or
    /// will take within `within` metres, 0 none / straight on.
    fn turn_ahead(&self, ci: usize, within: f32) -> i8 {
        let c = &self.cars[ci];
        let mut acc = 0.0;
        for (k, &l) in c.route.iter().enumerate() {
            let ln = self.lane(l);
            if acc - c.s > within {
                break;
            }
            // passed lanes (behind the front axle) do not count
            if acc + ln.len >= c.s && k >= c.cur && ln.kind == Kind::Junction {
                return ln.turn();
            }
            acc += ln.len;
        }
        0
    }

    /// A traffic car's contact box in the ground plane (centre, forward,
    /// left, half length, half width) and its heading (unit, flat).
    fn car_box(&self, ci: usize) -> ((Vec3, Vec3, Vec3, f32, f32), Vec3) {
        let c = &self.cars[ci];
        let g = &self.geom[c.vt];
        let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z).normalize_or(Vec3::Z);
        let f = flat(c.body.transform_vector3(g.fwd));
        let l = flat(c.body.transform_vector3(g.left));
        ((c.body.transform_point3(g.box_c), f, l, g.half_l, g.half_w), f)
    }

    /// The player's car against every traffic car: boxes pushed apart (all
    /// on the player - traffic is on rails) and speed traded along the
    /// contact normal. A traffic car can only move along its lane, so it
    /// takes the impulse with its mass (the settings' vehicle mass) seen
    /// through its heading: (n.d)^2 / m. Restitution 0.1, friction 0.3 as
    /// race.rs; a car hit at over 1 m/s closing stops for 6 s with its
    /// hazards on. Returns the player's push, or None (no contact).
    pub fn collide(&mut self, pl: &Player, t: f32) -> Option<Push> {
        let mut push = Push::default();
        let mut any = false;
        let mut me = *pl;
        let pbox = |p: &Player| (p.c, p.fwd, right_of(p.fwd) * -1.0, p.half_l, p.half_w);
        for ci in 0..self.cars.len() {
            let (bx, d) = self.car_box(ci);
            if (bx.0 - me.c).length_squared() > 12.0 * 12.0 || (bx.0.y - me.c.y).abs() > 3.0 {
                continue;
            }
            let Some((n, depth, cp)) = box_overlap(pbox(&me), bx) else { continue };
            any = true;
            let c = &self.cars[ci];
            let mt = self.set.vehicles.get(c.vt).map_or(1300.0, |v| v.mass).max(300.0);
            let vt = d * c.v;
            let rel = vt - me.vel;
            let vn = rel.dot(n);
            let mut dv_p = Vec3::ZERO;
            let mut dr = 0.0;
            let mut dv_t = 0.0;
            if vn < 0.0 {
                let ind = n.dot(d).powi(2) / mt;
                let inv = 1.0 / me.mass + ind;
                let jn = -(1.1 * vn) / inv;
                let vtan = rel - n * vn;
                let tdir = vtan.normalize_or_zero();
                let inv_t = 1.0 / me.mass + tdir.dot(d).powi(2) / mt;
                let jt = (0.3 * jn).min(vtan.length() / inv_t);
                let imp = n * jn + tdir * jt;
                // on the player: -imp; on the traffic car: +imp, along its lane
                dv_p = -imp / me.mass;
                dv_t = imp.dot(d) / mt;
                // a yaw kick from where it hit, half strength (race.rs)
                let r = cp - me.origin;
                let j = -imp;
                dr = (r.z * j.x - r.x * j.z) * 0.5 / me.iz.max(100.0);
                let closing = -vn;
                let (id, v_before) = (c.id, c.v);
                let c = &mut self.cars[ci];
                let new_hit = c.hit <= 5.0;
                c.v = (c.v + dv_t).clamp(0.0, c.v_pref * 1.5);
                // it stops (hazards on): 6 s after a knock, a touch keeps
                // it standing a while
                c.hit = if closing > 1.0 { 6.0 } else { c.hit.max(5.5) };
                if new_hit && closing > 0.3 {
                    self.run.hits += 1;
                    if crate::envc::var_os("EVOVIEW_TRAFFIC_LOG").is_some() {
                        println!("TRAFFIC HIT t {t:6.2} car {id} ({:.0} kg) {:.1} km/h closing, {:.2} m deep at ({:.1}, {:.1}): impulse {:.0} N s, player dv {:.2} m/s yaw {:+.3} rad/s, traffic {:.1} -> {:.1} km/h",
                                 mt, closing * 3.6, depth, cp.x, cp.z, imp.length(), dv_p.length(), dr, v_before * 3.6, c.v * 3.6);
                    }
                }
            }
            // all of the separation on the player (traffic does not leave
            // its lane)
            let dp = -n * depth;
            push.dp += dp;
            push.dv += dv_p;
            push.dr += dr;
            me.c += dp;
            me.origin += dp;
            me.vel += dv_p;
            let _ = dv_t;
        }
        any.then_some(push)
    }

    /// A spot `behind` m back along the lanes of the moving traffic car
    /// nearest `near` (with that much of its lanes behind it): (position,
    /// unit heading, the car's id and speed) - EVOVIEW_TRAFFIC_RAM puts the
    /// player there to drive into it.
    pub fn ram_spot(&self, near: Vec3, behind: f32) -> Option<(Vec3, Vec3, u32, f32)> {
        let c = self.cars.iter().filter(|c| c.v > 3.0 && c.s > behind + 2.0)
            .min_by(|a, b| (a.body.w_axis.truncate() - near).length_squared().total_cmp(&(b.body.w_axis.truncate() - near).length_squared()))?;
        let (p, d, _) = self.route_at(&c.route, c.s - behind);
        Some((p, Vec3::new(d.x, 0.0, d.z).normalize_or(Vec3::Z), c.id, c.v))
    }

    /// The deepest overlap of the player's box with any traffic car (m).
    pub fn player_depth(&self, pl: &Player) -> f32 {
        let pb = (pl.c, pl.fwd, right_of(pl.fwd) * -1.0, pl.half_l, pl.half_w);
        (0..self.cars.len()).filter_map(|ci| box_overlap(pb, self.car_box(ci).0).map(|o| o.1)).fold(0.0, f32::max)
    }

    /// The headlight beams of the `n` lit cars nearest `eye`: per car
    /// one lamp at its nose along its heading, dipped 4 degrees, `k` times a
    /// head light's strength, for track.rs BEAMS.
    pub fn beams(&self, eye: Vec3, k: f32, out: &mut [crate::track::Beam]) {
        let mut lit: Vec<(f32, usize)> = self.cars.iter().enumerate()
            .filter(|(_, c)| c.lights & LAMP_FRONT != 0)
            .map(|(i, c)| ((c.body.w_axis.truncate() - eye).length_squared(), i)).collect();
        lit.sort_by(|a, b| a.0.total_cmp(&b.0));
        for o in out.iter_mut() {
            *o = [[0.0; 4]; 4];
        }
        for (slot, &(_, ci)) in lit.iter().take(out.len()).enumerate() {
            let c = &self.cars[ci];
            let g = &self.geom[c.vt];
            let up = g.fwd.cross(g.left).normalize_or(Vec3::Y);
            let up = if up.y < 0.0 { -up } else { up };
            let nose = Vec3::new(g.box_c.x, 0.0, g.box_c.z) + up * 0.7 + g.fwd * (g.half_l * 0.95);
            let p = c.body.transform_point3(nose);
            let d = c.body.transform_vector3(g.fwd - up * 0.07).normalize_or(Vec3::Z);
            out[slot] = [[p.x, p.y, p.z, 300.0], [d.x, d.y, d.z, 0.642788], [1.8841 * k, 2.0690 * k, 1.6372 * k, 1.2], [0.939693, 0.0, 0.0, 0.0]];
        }
    }

    /// Debug overlay (EVOVIEW_TRAFFIC_LANES=1 in a drive): the lanes within
    /// `r` m of the eye drawn over the frame - roads grey with a yellow
    /// tick showing the way they run, junction paths blue, dead ends
    /// magenta - and each car's speed and state (yield, hit) at its roof.
    pub fn overlay(&self, hud: &mut crate::hud::Hud, vp: Mat4, eye: Vec3, r: f32) {
        let proj = |p: Vec3| -> Option<(f32, f32)> {
            let c = vp * p.extend(1.0);
            if c.w < 0.5 {
                return None;
            }
            let (x, y) = (c.x / c.w, c.y / c.w);
            if x.abs() > 1.5 || y.abs() > 1.5 {
                return None;
            }
            Some((x * 0.5 + 0.5, 0.5 - y * 0.5))
        };
        let (px, py) = (hud.px_x(1.5), hud.px_y(1.5));
        let seg = |hud: &mut crate::hud::Hud, a: Vec3, b: Vec3, col: [f32; 4]| {
            let (Some(sa), Some(sb)) = (proj(a + Vec3::Y * 0.15), proj(b + Vec3::Y * 0.15)) else { return };
            let d = Vec2::new((sb.0 - sa.0) / px, (sb.1 - sa.1) / py);
            let n = Vec2::new(-d.y, d.x).normalize_or_zero();
            let (ox, oy) = (n.x * px, n.y * py);
            hud.tri([(sa.0 - ox, sa.1 - oy), (sa.0 + ox, sa.1 + oy), (sb.0 + ox, sb.1 + oy)], col);
            hud.tri([(sa.0 - ox, sa.1 - oy), (sb.0 + ox, sb.1 + oy), (sb.0 - ox, sb.1 - oy)], col);
        };
        let r2 = r * r;
        for l in &self.net.lanes {
            if !l.pts.iter().step_by(4).any(|p| (*p - eye).length_squared() < r2) {
                continue;
            }
            let col = match l.kind {
                Kind::Road if l.next.is_empty() => [0.9, 0.25, 0.9, 0.9],
                Kind::Road => [0.75, 0.75, 0.75, 0.75],
                Kind::Junction => [0.3, 0.55, 1.0, 0.9],
            };
            for w in l.pts.windows(2) {
                if (w[0] - eye).length_squared() < r2 {
                    seg(hud, w[0], w[1], col);
                }
            }
            if l.kind == Kind::Road {
                let mut x = 10.0;
                while x < l.len {
                    let (p, d) = l.at(x);
                    if (p - eye).length_squared() < r2 {
                        let rt = right_of(d);
                        seg(hud, p, p - d * 1.5 + rt * 0.8, [1.0, 0.82, 0.3, 0.9]);
                        seg(hud, p, p - d * 1.5 - rt * 0.8, [1.0, 0.82, 0.3, 0.9]);
                    }
                    x += 20.0;
                }
            }
        }
        for (ci, c) in self.cars.iter().enumerate() {
            let (bx, _) = self.car_box(ci);
            if (bx.0 - eye).length_squared() > r2 {
                continue;
            }
            let Some((x, y)) = proj(bx.0 + Vec3::Y * 1.8) else { continue };
            let what = if c.hit > 0.0 { " HIT" } else if c.yielding { " yield" } else { "" };
            let s = format!("{:.0}{what}", c.v * 3.6);
            let col = if c.hit > 0.0 { [1.0, 0.35, 0.3, 1.0] } else if c.yielding { [1.0, 0.82, 0.3, 1.0] } else { [0.9, 0.95, 1.0, 1.0] };
            hud.label(&s, x, y, 0.018, crate::hud::Weight::Semibold, col);
        }
    }

    /// Pairs of cars closer than 2 m (a debug measure of the right of way).
    pub fn overlaps(&self) -> u32 {
        let mut n = 0;
        for i in 0..self.cars.len() {
            for j in i + 1..self.cars.len() {
                if (self.cars[i].body.w_axis - self.cars[j].body.w_axis).truncate().length() < 2.0 {
                    n += 1;
                }
            }
        }
        n
    }

    /// Cars stopped for longer than `secs`.
    pub fn stopped_longer(&self, secs: f32) -> usize {
        self.cars.iter().filter(|c| c.wait > secs).count()
    }

    /// A car's route point now (for the map's trails).
    pub fn car_pos(&self, i: usize) -> Vec3 {
        let c = &self.cars[i];
        self.route_at(&c.route, c.s).0
    }
}

// ------------------------------------------------------------- headless --

/// Draws the lane graph (and car trails) into a PNG: roads light grey with a
/// direction tick every 40 m, junction paths blue, dead ends magenta,
/// wrong-direction connections red, trails green.
pub fn write_map(net: &Net, trails: &[Vec3], out: &Path, around: Option<(Vec3, f32)>) -> Result<(), String> {
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for l in &net.lanes {
        for p in &l.pts {
            lo = lo.min(Vec2::new(p.x, p.z));
            hi = hi.max(Vec2::new(p.x, p.z));
        }
    }
    if let Some((c, r)) = around {
        lo = Vec2::new(c.x - r, c.z - r);
        hi = Vec2::new(c.x + r, c.z + r);
    }
    if lo.x > hi.x {
        return Err("no lanes".into());
    }
    let span = (hi - lo).max_element().max(1.0);
    let size = 4096usize;
    let k = (size as f32 - 20.0) / span;
    let mut img = vec![[16u8, 18, 22]; size * size];
    let px = |p: Vec3| -> (f32, f32) { (10.0 + (p.x - lo.x) * k, size as f32 - 10.0 - (p.z - lo.y) * k) };
    let plot = |x: f32, y: f32, c: [u8; 3], img: &mut Vec<[u8; 3]>| {
        if x >= 0.0 && y >= 0.0 && (x as usize) < size && (y as usize) < size {
            img[y as usize * size + x as usize] = c;
        }
    };
    let line = |a: Vec3, b: Vec3, c: [u8; 3], img: &mut Vec<[u8; 3]>| {
        let (ax, ay) = px(a);
        let (bx, by) = px(b);
        let n = ((bx - ax).abs().max((by - ay).abs()).ceil() as usize).clamp(1, 20000);
        for i in 0..=n {
            let t = i as f32 / n as f32;
            plot(ax + (bx - ax) * t, ay + (by - ay) * t, c, img);
        }
    };
    for l in &net.lanes {
        let col = match l.kind {
            Kind::Road if l.next.is_empty() => [230, 60, 230],
            Kind::Road => [170, 170, 170],
            Kind::Junction => [70, 140, 255],
        };
        for w in l.pts.windows(2) {
            line(w[0], w[1], col, &mut img);
        }
        if l.kind == Kind::Road {
            // a tick to the left-rear of each arrow point shows the direction
            let mut s = 20.0;
            while s < l.len {
                let (p, d) = l.at(s);
                let back = p - d * 3.0 + right_of(d) * -1.5;
                let back2 = p - d * 3.0 + right_of(d) * 1.5;
                line(p, back, [255, 210, 80], &mut img);
                line(p, back2, [255, 210, 80], &mut img);
                s += 40.0;
            }
        }
    }
    for (a, b) in &net.bad {
        line(*a, *b, [255, 40, 40], &mut img);
    }
    for t in trails {
        let (x, y) = px(*t);
        plot(x, y, [60, 230, 90], &mut img);
    }
    let f = std::fs::File::create(out).map_err(|e| e.to_string())?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), size as u32, size as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header().map_err(|e| e.to_string())?;
    let flat: Vec<u8> = img.iter().flat_map(|c| c.iter().copied()).collect();
    w.write_image_data(&flat).map_err(|e| e.to_string())?;
    Ok(())
}

/// evoview --traffic-test <content.kspkg> <track> [secs]: build the graph,
/// run the sim around a viewer that drives the network itself, print the
/// numbers and write traffic_<track>.png (whole map) and
/// traffic_<track>_near.png (the area driven) to the current folder.
pub fn test(pkg: &Path, track: &str, secs: f32) {
    let t0 = std::time::Instant::now();
    let files = Files::open(pkg, track);
    let net = match Net::load(&files) {
        Ok(n) => n,
        Err(e) => {
            eprintln!("traffic: {e}");
            return;
        }
    };
    for s in &net.stats.scenes {
        println!("  scene {s}");
    }
    for (k, v) in &net.stats.why {
        println!("  unresolved end {k}: {v}");
    }
    // EVOVIEW_TRAFFIC_PROBE="x,y,z;dx,dz": the nearest lane point to a known
    // lane point (e.g. one from the game's roadcache) and its direction
    if let Ok(pr) = crate::envc::var("EVOVIEW_TRAFFIC_PROBE") {
        for one in pr.split('|') {
            let v: Vec<f32> = one.split([',', ';']).filter_map(|x| x.trim().parse().ok()).collect();
            if v.len() < 5 {
                continue;
            }
            let (q, qd) = (Vec3::new(v[0], v[1], v[2]), Vec3::new(v[3], 0.0, v[4]).normalize_or(Vec3::Z));
            let mut best = (f32::MAX, 0usize, 0.0f32);
            for (i, l) in net.lanes.iter().enumerate().filter(|(_, l)| l.kind == Kind::Road) {
                for (k, p) in l.pts.iter().enumerate() {
                    let d = (*p - q).length();
                    if d < best.0 {
                        best = (d, i, l.s[k]);
                    }
                }
            }
            let l = &net.lanes[best.1];
            let (_, d) = l.at(best.2);
            println!("probe ({:.1}, {:.1}, {:.1}): nearest lane {} {} strip {} at {:.2} m, heading dot {:+.3} (+1 = drives the cache's road direction)",
                     q.x, q.y, q.z, net.names.get(&l.key.0).map_or("?", |s| s.as_str()), if l.key.1 { "left" } else { "right" }, l.key.2,
                     best.0, Vec3::new(d.x, 0.0, d.z).normalize_or(Vec3::Z).dot(qd));
        }
    }
    println!("traffic graph: {} ({:.1}s)", net.report(), t0.elapsed().as_secs_f32());
    {
        // dead ends, for the map's author: each lane with nothing after
        // it, and what else ends or starts within 40 m (a junction it
        // should belong to; none = the road leaves the map)
        let mut out = String::new();
        let mut interior = 0;
        for l in net.lanes.iter().filter(|l| l.kind == Kind::Road && l.next.is_empty()) {
            let e = *l.pts.last().unwrap();
            let near = net.lanes.iter().filter(|o| o.kind == Kind::Road && o.key.0 != l.key.0
                && ((o.pts[0] - e).length() < 40.0 || (*o.pts.last().unwrap() - e).length() < 40.0)).count();
            if near > 0 {
                interior += 1;
            }
            let same_road_ok = net.lanes.iter().filter(|o| o.key.0 == l.key.0 && o.key.1 == l.key.1 && !o.next.is_empty()).count();
            out += &format!("{}	{}	strip {}	end ({:.1}, {:.1}, {:.1})	{} lane(s) of other roads within 40 m	{} other lane(s) of this side do continue
",
                net.names.get(&l.key.0).map_or("?", |s| s.as_str()), if l.key.1 { "left" } else { "right" }, l.key.2,
                e.x, e.y, e.z, near, same_road_ok);
        }
        let f = format!("traffic_{}_deadends.txt", Path::new(track).file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default());
        let _ = std::fs::write(&f, &out);
        println!("dead ends: {} ({} near other roads, i.e. likely a missing junction movement) -> {f}", net.stats.dead_ends, interior);
    }
    let set = Settings::load(&files);
    println!("traffic settings: {} vehicle(s); max {} cars, ring {:.0}-{:.0} m, despawn {:.0} m, {:.0}/{:.0} km/h (multi-lane from {} lanes), safety {:.0} m",
             set.vehicles.len(), set.p.max_cars, set.p.spawn_min, set.p.spawn_max, set.p.despawn,
             set.p.avg_speed * 3.6, set.p.avg_speed_multi * 3.6, set.p.multi_threshold, set.p.safety);
    let name: String = Path::new(track).file_name().map(|s| s.to_string_lossy().to_string()).unwrap_or_default()
        .chars().map(|c| if c.is_alphanumeric() || c == '_' { c } else { '_' }).collect();
    if let Err(e) = write_map(&net, &[], Path::new(&format!("traffic_{name}.png")), None) {
        eprintln!("map: {e}");
    }
    if net.spawn.is_empty() {
        println!("traffic: nowhere to spawn");
        return;
    }
    let mut tr = Traffic::new(net, set, 0x9E3779B97F4A7C15);
    if let Some(q) = quantity_from_env() {
        tr.quantity = q;
    }
    // the viewer rides a traffic car of its own: start at the busiest spot
    let start = {
        let n = &tr.net;
        let mut best = (0usize, 0usize);
        for (i, sp) in n.spawn.iter().enumerate().step_by(37) {
            let near = n.spawn_grid.get(&((sp.2.x / GRID).floor() as i32, (sp.2.z / GRID).floor() as i32)).map_or(0, |v| v.len());
            if near > best.1 {
                best = (i, near);
            }
        }
        n.spawn[best.0].2
    };
    let mut viewer = start;
    tr.step(1.0 / 60.0, viewer, None, None);
    let dt = 1.0 / 60.0;
    let steps = (secs / dt) as usize;
    let mut trails = Vec::new();
    let mut over_max = 0;
    let mut speed_sum = 0.0f64;
    let mut speed_n = 0u64;
    let follow = tr.cars.first().map(|c| c.id);
    for i in 0..steps {
        // follow the first car so the ring moves across the map
        if let Some(fid) = follow {
            if let Some(k) = tr.cars.iter().position(|c| c.id == fid) {
                viewer = tr.car_pos(k);
            }
        }
        tr.step(dt, viewer, None, None);
        let o = tr.overlaps();
        over_max = over_max.max(o);
        for c in &tr.cars {
            speed_sum += c.v as f64;
            speed_n += 1;
        }
        if i % 30 == 0 {
            for k in 0..tr.cars.len() {
                trails.push(tr.car_pos(k));
            }
        }
        if i % 600 == 0 {
            let moving = tr.cars.iter().filter(|c| c.v > 1.0).count();
            println!("  t={:5.0}s cars {:2} moving {:2} yielding {:2} stopped>20s {:2} overlaps {} | spawned {} despawned {} dead-end {} forced {}",
                     i as f32 * dt, tr.cars.len(), moving, tr.cars.iter().filter(|c| c.yielding).count(), tr.stopped_longer(20.0),
                     o, tr.run.spawned, tr.run.despawned, tr.run.dead_end, tr.run.forced);
        }
    }
    tr.run.overlap_max = over_max;
    println!("traffic run {secs:.0}s: avg speed {:.0} km/h, max overlapping pairs {}, yields {}, forced after 8 s {}, stuck now {}",
             speed_sum / speed_n.max(1) as f64 * 3.6, over_max, tr.run.yields, tr.run.forced, tr.stopped_longer(20.0));
    if let Err(e) = write_map(&tr.net, &trails, Path::new(&format!("traffic_{name}_near.png")), Some((start, tr.set.p.despawn * 1.5))) {
        eprintln!("map: {e}");
    }
    println!("wrote traffic_{name}.png and traffic_{name}_near.png ({:.1}s)", t0.elapsed().as_secs_f32());
    ram_test(&mut tr);
}

/// The player's car against the traffic, headless (--traffic-test): a
/// 1200 kg, 4.2 x 1.9 m box that follows a traffic car's own lanes (no
/// tyres: speed along the lane, pushed by `Traffic::collide` as the drive
/// pushes the TrackDrive), each scenario on a different car:
///   rear-end: 30 m behind a moving car, 12 m/s faster
///   standing: stopped in a car's lane 40 m ahead of it (it must stop short)
///   head-on: 40 m ahead in its lane, coming at it at 10 m/s
fn ram_test(tr: &mut Traffic) {
    let dt = 1.0 / 60.0;
    let mut used: Vec<u32> = Vec::new();
    for (name, rel, v_rel, toward) in [("rear-end", -30.0f32, 12.0f32, false), ("standing", 40.0, 0.0, false), ("head-on", 40.0, 10.0, true)] {
        // a moving car with room behind it on its first lane, not hit
        // (and no other car within 15 m of where the player starts)
        let Some(ci) = (0..tr.cars.len()).find(|&k| {
            let c = &tr.cars[k];
            if !(c.v > 4.0 && c.hit <= 0.0 && c.s > 40.0 && !used.contains(&c.id)) {
                return false;
            }
            let (at, _, _) = tr.route_at(&c.route, c.s + rel);
            tr.cars.iter().enumerate().all(|(o, oc)| o == k || (oc.body.w_axis.truncate() - at).length() > 15.0)
        }) else {
            println!("ram {name}: no car with 40 m of lane behind it");
            continue;
        };
        let id = tr.cars[ci].id;
        used.push(id);
        // the player rides a copy of the car's lanes
        let route = tr.cars[ci].route.clone();
        let mut s = tr.cars[ci].s + rel;
        let v_car = tr.cars[ci].v;
        let mut v = if rel < 0.0 { v_car + v_rel } else if toward { -v_rel } else { 0.0 };
        let v0 = v.abs();
        let place = |tr: &Traffic, s: f32, v: f32, toward: bool| -> Player {
            let (p, d, _) = tr.route_at(&route, s);
            let d = Vec3::new(d.x, 0.0, d.z).normalize_or(Vec3::Z);
            let fwd = if toward { -d } else { d };
            let c = p + Vec3::Y * 0.6;
            Player { c, fwd, half_w: 0.95, half_l: 2.1, vel: d * v, mass: 1200.0,
                     iz: 1200.0 * 2.6f32.powi(2) * 0.28, origin: c - fwd * 0.3 }
        };
        let hits0 = tr.run.hits;
        let (mut deepest, mut gap_min, mut hazard_max, mut v_after) = (0.0f32, f32::MAX, 0.0f32, None);
        let mut first: Option<(f32, f32, f32, f32)> = None;
        let mut t = 0.0;
        while t < 8.0 {
            let pl = place(tr, s, v, toward);
            tr.step(dt, pl.c, Some(&pl), None);
            let Some(k) = tr.cars.iter().position(|c| c.id == id) else { break };
            if let Some(pu) = tr.collide(&pl, t) {
                let (_, d, _) = tr.route_at(&route, s);
                let d = Vec3::new(d.x, 0.0, d.z).normalize_or(Vec3::Z);
                let v_before = v;
                v += pu.dv.dot(d);
                s += pu.dp.dot(d);
                if first.is_none() {
                    first = Some((t, v_before.abs(), v.abs(), tr.cars[k].v));
                }
            }
            let pl = place(tr, s, v, toward);
            deepest = deepest.max(tr.player_depth(&pl));
            let (cb, _) = tr.car_box(k);
            gap_min = gap_min.min(((cb.0 - pl.c).length() - cb.3 - pl.half_l).max(0.0));
            let c = &tr.cars[k];
            hazard_max = hazard_max.max(c.hit);
            if first.is_some() && v_after.is_none() && t > first.unwrap().0 + 1.5 {
                v_after = Some((c.v, c.hit, c.lights));
            }
            s += v * dt;
            if rel > 0.0 && !toward {
                v = 0.0;
            }
            t += dt;
        }
        println!("ram {name}: car {id} at {:.0} km/h, player {:.0} km/h: {} hit(s){}, deepest overlap left after a push {:.3} m, closest {:.1} m{}",
                 v_car * 3.6, v0 * 3.6, tr.run.hits - hits0,
                 first.map_or(String::new(), |(t, a, b, c)| format!(" (first at {t:.2} s: player {:.0} -> {:.0} km/h, car -> {:.0} km/h)", a * 3.6, b * 3.6, c * 3.6)),
                 deepest, gap_min,
                 v_after.map_or(String::new(), |(v, h, l)| format!("; 1.5 s later the car {:.0} km/h, hazards {h:.1} s left, lamps {l:#x}", v * 3.6)));
        let _ = hazard_max;
    }
}
