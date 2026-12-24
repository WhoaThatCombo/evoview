//! Racing against AI cars: `--ai N` (EVOVIEW_AI=N) puts N opponents on the
//! track with the driven car.
//!
//! - Each opponent is its own TrackDrive (the simple model, or the rig car
//!   with EVOVIEW_AI_RIG=1) driven by a trackdrive::LineDriver with its own
//!   pace, line offset and braking point, so they do not drive nose to tail.
//! - Traffic: a car ahead in the driver's path caps its speed (follow), or,
//!   with asphalt beside it and the speed to do it, the driver moves its
//!   line over to pass. A car alongside pushes the line away from it (room
//!   for the player too).
//! - Contact: every pair of cars as oriented boxes; overlapping ones are
//!   pushed apart and trade the speed along the contact normal (a little
//!   bounce, some friction) - nobody drives through anybody.
//! - Start: the grid (spawnpoints_grid.scene, else slots off the racing
//!   line), a standing start with five red lights (EVOVIEW_AI_START=standing,
//!   the default), or rolling (=rolling: a formation 200 m back, capped to
//!   90 km/h until the leader crosses the line), or flying (=flying: the
//!   formation at 180 km/h and 20 m apart with the green flag at once).
//! - Order: every car's laps + fraction along the racing line (race_order);
//!   lap timing / the leaderboard live elsewhere (branch gfx-laps).
//!
//! Knobs: EVOVIEW_AI_CARS=id1,id2 (models, default the player's), EVOVIEW_AI_PACE=lo,hi
//! (share of the line's corner speeds, default 0.9,1.0), EVOVIEW_AI_GRID_POS=n
//! (the player's grid slot, 1 = pole; default the middle), EVOVIEW_AI_RIG,
//! EVOVIEW_AI_THREADS, EVOVIEW_AI_LOG=1 (contacts / stuck / resets to stdout).

use crate::trackdrive::{Controls, LineDriver, TrackDrive};
use glam::{Vec2, Vec3};

/// AI driver names, in grid order.
pub const NAMES: [&str; 24] = [
    "M. Rossetti", "J. Lindqvist", "A. Okafor", "T. Brandt", "L. Moreau", "K. Tanaka",
    "R. Alvarez", "S. Novak", "D. Fischer", "P. Costa", "E. Kowalski", "H. Nakamura",
    "F. Bianchi", "N. Petrov", "C. Dubois", "G. Hartmann", "I. Silva", "O. Jensen",
    "B. Marino", "V. Horvat", "W. Becker", "Y. Sato", "Z. Romano", "U. Larsen",
];

pub fn env_count() -> usize {
    crate::envc::var("EVOVIEW_AI").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(0).min(NAMES.len())
}

/// EVOVIEW_AI_CARS, else the player's car, one model per opponent (cycled).
pub fn models(player: &str, n: usize) -> Vec<String> {
    let list: Vec<String> = crate::envc::var("EVOVIEW_AI_CARS").ok()
        .map(|v| v.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect())
        .filter(|l: &Vec<String>| !l.is_empty())
        .unwrap_or_else(|| vec![player.to_string()]);
    // EVOVIEW_AI_SEED: the list starts further on (another car per slot)
    let rot = crate::envc::var("EVOVIEW_AI_SEED").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(0);
    (0..n).map(|i| list[(i + rot) % list.len()].clone()).collect()
}

/// The racing line with its running distance, for progress.
pub struct Line {
    pub pts: Vec<Vec3>,
    cum: Vec<f32>,
    pub len: f32,
    /// how far off the line a car may go here, m: the line's curvature
    /// over +-15 m (an offset in a corner changes its radius - inside, the
    /// driver's speed for the line is too fast)
    room: Vec<f32>,
    /// a road from one place to another, not a lap (trackdrive open_line)
    open: bool,
    /// the metres along it of an open road's start
    from: f32,
}

impl Line {
    fn new(pts: Vec<Vec3>) -> Line {
        let n = pts.len();
        let mut cum = vec![0.0; n];
        for i in 1..n {
            cum[i] = cum[i - 1] + pts[i - 1].distance(pts[i]);
        }
        let len = if n > 1 { cum[n - 1] + pts[n - 1].distance(pts[0]) } else { 1.0 };
        let open = crate::trackdrive::open_line(&pts);
        let len = if open { cum[n - 1] } else { len };
        let mut l = Line { pts, cum, len: len.max(1.0), room: Vec::new(), open, from: 0.0 };
        if n > 8 {
            l.room = (0..n).map(|i| {
                let (a, b) = (l.walk(i, -15.0), l.walk(i, 15.0));
                let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z).normalize_or_zero();
                let (u, v) = (flat(l.pts[i] - l.pts[a]), flat(l.pts[b] - l.pts[i]));
                let k = u.dot(v).clamp(-1.0, 1.0).acos() / 30.0;
                // R 180 m and wider: 4.5 m; R 60 m: 1.5 m
                (0.025 / k.max(1e-4)).clamp(0.5, 4.5)
            }).collect();
        }
        l
    }

    /// The room off the line over the `d` m from point `j`.
    fn room_ahead(&self, j: usize, d: f32) -> f32 {
        if self.room.is_empty() {
            return 4.5;
        }
        let n = self.pts.len();
        let (mut j, mut s, mut r) = (j, 0.0, f32::MAX);
        while s < d {
            r = r.min(self.room[j]);
            let k = (j + 1) % n;
            s += self.pts[j].distance(self.pts[k]);
            j = k;
        }
        r
    }

    fn left(&self, j: usize) -> Vec3 {
        let n = self.pts.len();
        let (p0, p1) = (self.pts[(j + n - 1) % n], self.pts[(j + 1) % n]);
        let t = Vec3::new(p1.x - p0.x, 0.0, p1.z - p0.z).normalize_or_zero();
        Vec3::new(t.z, 0.0, -t.x)
    }

    fn nearest(&self, p: Vec3, from: usize) -> usize {
        let n = self.pts.len();
        let mut best = (f32::MAX, from);
        for k in 0..80 {
            let j = (from + n - 10 + k) % n;
            let d = self.pts[j].distance_squared(p);
            if d < best.0 {
                best = (d, j);
            }
        }
        if best.0 > 20.0 * 20.0 {
            for j in 0..n {
                let d = self.pts[j].distance_squared(p);
                if d < best.0 {
                    best = (d, j);
                }
            }
        }
        best.1
    }

    /// The point `d` metres along the line from point `j` (negative: back).
    fn walk(&self, j: usize, d: f32) -> usize {
        let n = self.pts.len();
        let (mut j, mut left) = (j, d.abs());
        while left > 0.0 {
            let k = if d >= 0.0 { (j + 1) % n } else { (j + n - 1) % n };
            if self.open && j.abs_diff(k) != 1 {
                break;
            }
            left -= self.pts[j].distance(self.pts[k]);
            j = k;
        }
        j
    }
}

/// Where a car is along the line: its nearest point, laps done.
#[derive(Clone, Copy, Debug)]
struct Progress {
    i: usize,
    laps: i32,
}

impl Progress {
    fn start(line: &Line, p: Vec3) -> Progress {
        let i = line.nearest(p, 0);
        // a grid slot behind the line has not started its first lap
        let laps = if line.cum[i] > line.len * 0.5 && !line.open { -1 } else { 0 };
        Progress { i, laps }
    }

    fn update(&mut self, line: &Line, p: Vec3) {
        let j = line.nearest(p, self.i);
        let (a, b) = (line.cum[self.i] / line.len, line.cum[j] / line.len);
        if a > 0.75 && b < 0.25 {
            self.laps += 1;
        } else if a < 0.25 && b > 0.75 {
            self.laps -= 1;
        }
        self.i = j;
    }

    fn value(&self, line: &Line) -> f32 {
        self.laps as f32 + line.cum[self.i] / line.len
    }
}

pub struct Ai {
    pub td: TrackDrive,
    pub drv: LineDriver,
    pub name: &'static str,
    /// the render slot (Scene::slots index, 1..) and the instance in it
    pub slot: usize,
    pub inst: usize,
    /// the driver's own line offset, m
    base_off: f32,
    /// a pass under way: the offset it took and seconds it is held for
    pass: Option<(f32, f32)>,
    /// seconds without making 5 m of progress along the line, and the
    /// best progress (m) it is measured from
    slow: f32,
    best: f32,
    /// seconds more than 20 m off the line (a gravel trap, a field)
    far: f32,
    ctl: Controls,
    /// EVOVIEW_AI_FAR_M: the time of a skipped step, owed to the next one
    owed: f32,
    /// tyre smoke 0..1, eased toward TrackDrive::smoke_target
    pub smoke: f32,
    /// the game AI's records of the other cars (racecraft.rs), by car (0
    /// the player)
    recs: Vec<crate::racecraft::Rec>,
    /// over a stage's finish and out of the way in its pit place
    parked: bool,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Start {
    Standing,
    Rolling,
    /// a formation at 180 km/h, 20 m apart, green at once: flat out from the start
    Flying,
}

/// One contact or stuck event, for the drive-test log.
#[derive(Default, Debug, Clone, Copy)]
pub struct Stats {
    pub contacts: u32,
    pub contacts_player: u32,
    /// pairs still overlapping more than 0.3 m after the push (pass-through)
    pub deep: u32,
    pub stuck: u32,
    pub resets: u32,
}

pub struct Race {
    pub ai: Vec<Ai>,
    pub line: Line,
    /// 0 the player, 1.. the AI
    prog: Vec<Progress>,
    /// seconds since the race was set up
    pub t: f32,
    pub start: Start,
    /// standing: the lights go out at this time; None until they have
    lights_out: f32,
    /// the race is on (lights out / green flag), at race time
    pub go: Option<f32>,
    pub stats: Stats,
    log: bool,
    threads: usize,
    /// the workers of `threads` (EVOVIEW_AI_POOL=0: None - threads spawned
    /// per step and the traffic on one thread, as before)
    pool: Option<crate::simpool::Pool>,
    /// EVOVIEW_AI_FAR_M=<m> (off unless set: it changes what the far cars
    /// do): an opponent further than that from the player drives and steps
    /// every other frame, over both frames' time
    far_m: Option<f32>,
    tick: u32,
    /// contacts already logged, per pair, until this time
    quiet: std::collections::HashMap<(usize, usize), f32>,
    /// the radar: None = automatic (a car near), Some(on) forced
    pub radar: Option<bool>,
    /// online (mp.rs): the cars are other players, placed from the server
    /// each frame - nothing here drives them
    pub net: bool,
    /// an evonet server's session on the HUD (netrace.rs)
    pub net_hud: Option<NetHud>,
    /// a road that is no lap: the metres along the line of its finish
    finish: Option<f32>,
    /// each car's time from the lights to the finish (0 the player)
    done: Vec<Option<f32>>,
    /// where the cars that are done go: the pit places
    parks: Vec<crate::pits::Spot>,
    /// the results are out: everyone is in, or two minutes after the winner
    pub over: bool,
}

/// What an evonet session shows (netrace.rs fills it, draw_hud draws it).
#[derive(Clone, Default, Debug)]
pub struct NetHud {
    /// top centre: the session and its clock / our lap and place
    pub banner: String,
    /// 0 plain, 1 gold (last lap, waiting), 2 green (finished)
    pub tone: u8,
    pub title: String,
    /// the results: place, driver, car, laps, time / gap, best
    pub results: Vec<[String; 6]>,
    /// our row in it
    pub you: Option<usize>,
}

/// A value in 0..1 from an index and a salt, the same every run.
/// EVOVIEW_AI_SEED=<n> (default 0, the old values) draws another set: the
/// drivers' paces, braking points, own lines and the start lights move -
/// for measuring over several races.
fn hash01(i: usize, salt: u32) -> f32 {
    let seed = crate::envc::var("EVOVIEW_AI_SEED").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(0);
    let salt = salt.wrapping_add(seed.wrapping_mul(16));
    let mut x = (i as u32).wrapping_mul(0x9E37_79B9) ^ salt.wrapping_mul(0x85EB_CA6B);
    x ^= x >> 15;
    x = x.wrapping_mul(0x2C1B_3C6D);
    x ^= x >> 12;
    x = x.wrapping_mul(0x297A_2D39);
    x ^= x >> 15;
    (x & 0xFFFF) as f32 / 65535.0
}

impl Race {
    /// `cars`: one TrackDrive per opponent with its render slot / instance.
    /// Places everyone (the player too) on the grid or in the formation.
    /// `stage`: a hill road's start and finish (laps.rs).
    pub fn new(line: Vec<Vec3>, cars: Vec<(TrackDrive, usize, usize)>, grid: &[crate::pits::Spot], stage: Option<(Vec3, Vec3)>, parks: Vec<crate::pits::Spot>, player: &mut TrackDrive) -> Race {
        let mut line = Line::new(line);
        let finish = stage.filter(|_| line.open).map(|(a, b)| {
            line.from = line.cum[line.nearest(a, 0)];
            line.cum[line.nearest(b, line.pts.len() - 1)]
        });
        let start = match crate::envc::var("EVOVIEW_AI_START").as_deref() {
            Ok("rolling") => Start::Rolling,
            Ok("flying") => Start::Flying,
            _ => Start::Standing,
        };
        let (lo, hi) = crate::envc::var("EVOVIEW_AI_PACE").ok()
            .and_then(|v| {
                let mut it = v.split(',').filter_map(|x| x.trim().parse::<f32>().ok());
                let a = it.next()?;
                Some((a, it.next().unwrap_or(a)))
            })
            .unwrap_or((0.9, 1.0));
        let n = cars.len();
        let mut ai: Vec<Ai> = cars.into_iter().enumerate().map(|(i, (td, slot, inst))| {
            let mut drv = LineDriver::new(line.pts.clone());
            drv.pace = lo + (hi - lo) * hash01(i, 1);
            // EVOVIEW_AI_VARY=0: every driver on the line itself, braking alike
            let vary = crate::envc::var("EVOVIEW_AI_VARY").map_or(1.0, |v| v.parse::<f32>().unwrap_or(1.0));
            drv.brake_k = 1.0 + (0.15 * hash01(i, 2) - 0.1) * vary;
            let base_off = (hash01(i, 3) - 0.5) * 1.2 * vary;
            drv.offset = base_off;
            drv.offset_target = base_off;
            Ai { td, drv, name: NAMES[i % NAMES.len()], slot, inst, base_off, pass: None, slow: 0.0, best: f32::MIN, far: 0.0, ctl: Controls::default(), owed: 0.0, smoke: 0.0, recs: Vec::new(), parked: false }
        }).collect();
        // the player's slot on the grid, 0-based (default: the middle)
        let pp = crate::envc::var("EVOVIEW_AI_GRID_POS").ok().and_then(|v| v.parse::<usize>().ok())
            .map_or(n / 2, |p| p.max(1) - 1).min(n);
        let spots = Self::slots(&line, grid, n + 1, start);
        let mut k = 0;
        for (s, &(p, yaw)) in spots.iter().enumerate() {
            // a rolling start rolls: the formation at 80 km/h
            let roll = match start { Start::Rolling => 22.0, Start::Flying => 50.0, Start::Standing => 0.0 };
            if s == pp {
                player.place_from(p, yaw, 2.0);
                if roll > 0.0 {
                    player.roll(roll);
                }
                continue;
            }
            if let Some(a) = ai.get_mut(k) {
                if !a.td.place_from(p, yaw, 2.0) {
                    a.td.place(p, yaw);
                }
                if roll > 0.0 {
                    a.td.roll(roll);
                }
                a.drv.snap(a.td.pos);
                // start on the grid slot's own line, easing over to the
                // driver's (not all of them turning for the line at once)
                let o = lateral(&line, a.td.pos);
                a.drv.offset = o;
            }
            k += 1;
        }
        let mut prog = vec![Progress::start(&line, player.pos)];
        prog.extend(ai.iter().map(|a| Progress::start(&line, a.td.pos)));
        let threads = crate::envc::var("EVOVIEW_AI_THREADS").ok().and_then(|v| v.parse::<usize>().ok())
            .unwrap_or(if n >= 4 { 3 } else { 1 }).clamp(1, 8);
        println!("race: {n} AI, {:?} start, player P{} of {}, pace {lo:.2}-{hi:.2}, {} model, {} thread(s)",
                 start, pp + 1, n + 1, if ai.first().map_or(false, |a| a.td.rig.is_some()) { "rig" } else { "simple" }, threads);
        for (i, a) in ai.iter().enumerate() {
            let aids = a.td.rig.as_ref().map_or(String::new(), |(rc, _)| format!("  bias {:.1} TC {:?} ABS {:?}", rc.brake_bias() * 100.0,
                crate::aids::level(rc, crate::aids::Knob::Tc), crate::aids::level(rc, crate::aids::Knob::Abs)));
            println!("  AI {:2} {:14} {}  pace {:.3} brake x{:.2} line {:+.2} m{aids}", i + 1, a.name, a.td.slot.model, a.drv.pace, a.drv.brake_k, a.base_off);
        }
        // the lights: 2 s to settle, one red a second, out 0.4..2.4 s after the fifth
        let lights_out = 2.0 + 5.0 + 0.4 + 2.0 * hash01(n, 7);
        crate::simprof::CARS.store(n.max(1) as u64, std::sync::atomic::Ordering::Relaxed);
        Race {
            ai,
            line,
            prog,
            t: 0.0,
            start,
            lights_out,
            go: if start == Start::Flying { Some(0.0) } else { None },
            stats: Stats::default(),
            log: crate::envc::var_os("EVOVIEW_AI_LOG").is_some(),
            threads,
            pool: (threads > 1 && crate::envc::var("EVOVIEW_AI_POOL").map_or(true, |v| v != "0")).then(|| crate::simpool::Pool::new(threads)),
            far_m: crate::envc::var("EVOVIEW_AI_FAR_M").ok().and_then(|v| v.parse::<f32>().ok()).filter(|m| *m > 0.0),
            tick: 0,
            quiet: Default::default(),
            radar: None,
            net: false,
            net_hud: None,
            finish,
            done: vec![None; n + 1],
            parks,
            over: false,
        }
    }

    /// The opponents' lines made ready before the first frame (LineDriver::
    /// prepare). Not for a race on a server: nothing drives them here.
    pub fn prepare_drivers(&mut self) {
        let mut known = Vec::new();
        for a in &mut self.ai {
            a.drv.prepare(&a.td, &mut known);
        }
    }

    /// `n` starting places: the track's grid when it has enough slots (and
    /// the start is standing), else two staggered columns down the racing
    /// line behind its start (rolling: 200 m back).
    fn slots(line: &Line, grid: &[crate::pits::Spot], n: usize, start: Start) -> Vec<(Vec3, f32)> {
        // a grid only if its slots are on this line: Spa's sit 1,100 m
        // under the track (a container transform), the Nordschleife layout
        // gets the GP circuit's - cars spawned 300 m off and fell / reset
        let off = |p: Vec3| line.pts.iter().map(|q| q.distance(p)).fold(f32::MAX, f32::min);
        let worst = grid.iter().take(n).map(|s| off(s.pos)).fold(0.0f32, f32::max);
        if start == Start::Standing && grid.len() >= n && worst < 25.0 {
            println!("race: grid from the track ({} slots)", grid.len());
            return grid.iter().take(n).map(|s| (s.pos, s.yaw)).collect();
        }
        if start == Start::Standing && grid.len() >= n {
            println!("race: the track's grid is {worst:.0} m off the racing line - slots off the line instead");
        }
        let np = line.pts.len();
        if line.open {
            // a road that is no lap (a touge): nothing lies behind the line's
            // first point (behind it was its END, 5 km off, the whole field
            // there). In two columns behind the start, as far as there is
            // road, else up from the line's first point
            let first = (line.from - 6.0 - 8.0 * (n - 1) as f32).max(10.0);
            return (0..n).map(|k| {
                let j = line.walk(0, first + 8.0 * (n - 1 - k) as f32);
                let side = if k % 2 == 0 { 1.5 } else { -1.5 };
                let d = line.pts[(j + 3) % np] - line.pts[j];
                (line.pts[j] + line.left(j) * side, d.x.atan2(d.z))
            }).collect();
        }
        let back = if start == Start::Standing { 12.0 } else { 200.0 };
        let gap = if start == Start::Flying { 20.0 } else { 8.0 };
        (0..n).map(|k| {
            let j = line.walk(0, -(back + gap * k as f32));
            let side = if k % 2 == 0 { 2.2 } else { -2.2 };
            let p = line.pts[j] + line.left(j) * side;
            let d = line.pts[(j + 3) % np] - line.pts[j];
            (p, d.x.atan2(d.z))
        }).collect()
    }

    /// Grid slot `k` (0 = pole) of `n`: the track's grid, else slots off
    /// the racing line (online races, netrace.rs).
    pub fn grid_spot(&self, grid: &[crate::pits::Spot], k: usize, n: usize) -> (Vec3, f32) {
        let s = Self::slots(&self.line, grid, n.max(k + 1), Start::Standing);
        s.get(k).copied().unwrap_or((self.line.pts[0], 0.0))
    }

    /// An online race's start on the server's clock: `red` the first red
    /// light, `go` lights out, `now` (all server time). Held until then;
    /// true on the frame the lights go out.
    pub fn net_race(&mut self, red: f64, go: f64, now: f64) -> bool {
        self.start = Start::Standing;
        // lights() counts the reds from t = 2
        let t0 = red - 2.0;
        self.t = (now - t0) as f32;
        self.lights_out = (go - t0) as f32;
        if self.go.is_none() && now >= go {
            self.go = Some(self.t);
            return true;
        }
        false
    }

    /// Online outside a race start: nobody held, no lights.
    pub fn net_free(&mut self) {
        if self.go.is_none() {
            self.go = Some(self.t - 10.0);
        }
    }

    /// Online (mp.rs): one more car (a late joiner's), drawn from render
    /// slot `slot` (1..), instance `inst`; returns its opponent index.
    pub fn add_net(&mut self, td: TrackDrive, slot: usize, inst: usize) -> usize {
        let i = self.ai.len();
        let p = Progress::start(&self.line, td.pos);
        let drv = LineDriver::new(self.line.pts.clone());
        self.ai.push(Ai { td, drv, name: NAMES[i % NAMES.len()], slot, inst, base_off: 0.0, pass: None, slow: 0.0,
                          best: f32::MIN, far: 0.0, ctl: Controls::default(), owed: 0.0, smoke: 0.0, recs: Vec::new(), parked: false });
        self.prog.push(p);
        i
    }

    /// The start-light state for the HUD: (lit 0..5, out). Standing only.
    pub fn lights(&self) -> Option<(u32, bool)> {
        if self.start != Start::Standing {
            return None;
        }
        match self.go {
            Some(g) if self.t - g > 3.0 => None,
            Some(_) => Some((0, true)),
            None => Some((((self.t - 2.0).floor() + 1.0).clamp(0.0, 5.0) as u32, false)),
        }
    }

    /// The rolling start's banner: true until the green flag (and 3 s after).
    pub fn rolling_banner(&self) -> Option<bool> {
        if self.start != Start::Rolling {
            return None;
        }
        match self.go {
            Some(g) if self.t - g > 3.0 => None,
            Some(_) => Some(true),
            None => Some(false),
        }
    }

    /// Whether the cars are held on the grid (standing start, lights on).
    pub fn held(&self) -> bool {
        self.go.is_none() && self.start == Start::Standing
    }

    /// Held, and the drivers have their engines up: ⚠ from the first red light.
    fn lit(&self) -> bool {
        self.held() && self.lights().is_some_and(|l| l.0 > 0)
    }

    /// Hold the player on the grid until the lights go out: the handbrake,
    /// the clutch open and the gas free to rev; no brake (an automatic box
    /// takes the brake pedal at a standstill as reverse - the car would back
    /// into the one behind). Behind the
    /// rolling start's pace the throttle is governed to the field's 90 km/h
    /// (`kmh` = the player's speed), like the pit limiter.
    pub fn filter_player(&self, c: &mut Controls, kmh: f32) {
        if self.held() {
            c.hold = true;
            c.brake = 0.0;
            c.handbrake = true;
            c.handbrake_v = Some(1.0);
        }
        if self.go.is_none() && self.start == Start::Rolling {
            let target = 90.0 - 1.0;
            let cap = ((target - kmh.abs()) / 3.6 * 1.2 + 0.15).clamp(0.0, 1.0);
            c.throttle = c.throttle.min(cap);
        }
    }

    /// The frame the race went (lights out / green flag).
    pub fn just_started(&self) -> bool {
        self.go == Some(self.t)
    }

    /// Positions in race order: (car, laps done + fraction of this one);
    /// car 0 is the player, k the AI `ai[k - 1]`. For the leaderboard. Cars
    /// over a stage's finish first, by their time, at 1.
    pub fn race_order(&self) -> Vec<(usize, f32)> {
        let done = |i: usize| self.done.get(i).copied().flatten();
        let mut v: Vec<(usize, f32)> = self.prog.iter().enumerate().map(|(i, p)| (i, if done(i).is_some() { 1.0 } else { p.value(&self.line) })).collect();
        v.sort_by(|a, b| match (done(a.0), done(b.0)) {
            (Some(x), Some(y)) => x.total_cmp(&y),
            (Some(_), None) => std::cmp::Ordering::Less,
            (None, Some(_)) => std::cmp::Ordering::Greater,
            _ => b.1.total_cmp(&a.1),
        });
        v
    }

    /// Car k's time over a stage's finish, from the lights.
    pub fn done(&self, k: usize) -> Option<f32> {
        self.done.get(k).copied().flatten()
    }

    /// The cars over a stage's finish: their times, the AI cars to their pit
    /// places once they have slowed (they would block the road's end, 25 m
    /// long at Deals Gap), and the results when all are in.
    fn stage_step(&mut self) {
        let (Some(f), Some(go)) = (self.finish, self.go) else { return };
        for k in 0..self.prog.len() {
            if self.done[k].is_none() && self.line.cum[self.prog[k].i] >= f {
                self.done[k] = Some(self.t - go);
                println!("race: {} finishes P{} in {}", self.name(k), self.done.iter().flatten().count(), crate::laps::fmt(self.t - go, 3));
            }
        }
        for k in 0..self.ai.len() {
            let a = &mut self.ai[k];
            if self.done[k + 1].is_some() && !a.parked && (a.td.vx < 8.0 || self.line.cum[self.prog[k + 1].i] > self.line.len - 30.0) {
                // (from the last place: the first ones are the player's)
                if let Some(s) = self.parks.len().checked_sub(k + 1).filter(|i| *i > 0).map(|i| self.parks[i]) {
                    a.td.place_from(s.pos, s.yaw, 2.0);
                    a.parked = true;
                }
            }
        }
        let first = self.done.iter().flatten().fold(f32::MAX, |a, &b| a.min(b));
        if !self.over && (self.done.iter().all(|d| d.is_some()) || self.t - go > first + 120.0) {
            self.over = true;
            for (i, (k, v)) in self.race_order().into_iter().enumerate() {
                println!("RESULT P{} {} {}", i + 1, self.name(k), self.done[k].map_or(format!("not in ({:.0} %)", v * 100.0), |t| crate::laps::fmt(t, 3)));
            }
        }
    }

    /// Car k's name ("You" for the player).
    pub fn name(&self, k: usize) -> &str {
        if k == 0 { "You" } else { self.ai.get(k - 1).map_or("?", |a| a.name) }
    }

    /// One frame, after the player's car has stepped: the opponents'
    /// driving, their physics, contacts with everyone, progress.
    pub fn step(&mut self, player: &mut TrackDrive, dt: f32) {
        use crate::simprof::{scope, Id};
        let dt = dt.clamp(0.0, 0.1);
        self.t += dt;
        if self.net {
            return;
        }
        let _step = scope(Id::Step);
        // the start
        if self.go.is_none() {
            match self.start {
                Start::Standing if self.t >= self.lights_out => {
                    self.go = Some(self.t);
                    println!("race: lights out at {:.1} s", self.t);
                }
                Start::Rolling if self.prog.iter().any(|p| p.laps >= 0 && self.line.cum[p.i] / self.line.len < 0.5) => {
                    self.go = Some(self.t);
                    println!("race: green flag at {:.1} s", self.t);
                }
                _ => {}
            }
        }
        {
            let _t = scope(Id::Traffic);
            self.traffic(player, dt);
        }
        // controls and physics: each car alone, so in parallel
        let held = self.held();
        let lit = self.lit();
        self.tick = self.tick.wrapping_add(1);
        let (far2, tick, ppos) = (self.far_m.map(|m| m * m), self.tick as usize, player.pos);
        let work = |k: usize, a: &mut Ai| {
            if a.parked {
                a.ctl = Controls { handbrake: true, ..Default::default() };
                return;
            }
            // a far car's off frame (half of them each frame)
            let dt = dt + std::mem::take(&mut a.owed);
            if far2.map_or(false, |f| (k + tick) % 2 == 1 && a.td.pos.distance_squared(ppos) > f) {
                a.owed = dt;
                return;
            }
            let t = scope(Id::Controls);
            a.ctl = if held {
                a.drv.rest();
                // (the game's AI revs its engine for the start)
                let gas = if lit { a.drv.game.as_mut().map(|g| g.grid(&a.td, dt)) } else { None };
                Controls { handbrake: true, auto_box: true, hold: gas.is_some(), throttle: gas.unwrap_or(0.0), ..Default::default() }
            } else {
                a.drv.controls(&a.td, dt)
            };
            drop(t);
            let _t = scope(Id::Physics);
            // stalled (a spin): the starter, as a driver would
            a.ctl.starter = a.td.rig.as_ref().map_or(false, |(rc, _)| rc.needs_starter());
            a.td.step(&a.ctl, dt);
            a.smoke += (a.td.smoke_target() - a.smoke) * (dt * 6.0).min(1.0);
        };
        let _t = crate::bench::cpu("ai physics");
        let _td = scope(Id::Drive);
        if self.threads <= 1 || self.ai.len() < 2 {
            self.ai.iter_mut().enumerate().for_each(|(k, a)| work(k, a));
        } else if let Some(p) = self.pool.as_ref() {
            // ⚠ The ODE port's random numbers (quickstep's constraint order)
            // are per thread (ode/math.rs SEED). A thread spawned for the
            // step began at seed 0 and stepped its share of the cars in
            // order, so a rig car's result depends on the cars before it
            // in its share, and the player's car (this thread) on nobody.
            // The pool's threads live on and this thread joins in: rig cars
            // go round in the same shares, each from seed 0, and this
            // thread's seed is put back. (A simple-model car draws none:
            // those are handed out one by one.)
            let seed = crate::ode::math::rand_get_seed();
            if self.ai.iter().any(|a| a.td.rig.is_some()) {
                let per = self.ai.len().div_ceil(self.threads);
                let mut shares: Vec<&mut [Ai]> = self.ai.chunks_mut(per).collect();
                p.for_each_mut(&mut shares, |c, share| {
                    crate::ode::math::rand_set_seed(0);
                    share.iter_mut().enumerate().for_each(|(k, a)| work(c * per + k, a));
                });
            } else {
                p.for_each_mut(&mut self.ai, work);
            }
            crate::ode::math::rand_set_seed(seed);
        } else {
            let per = self.ai.len().div_ceil(self.threads);
            std::thread::scope(|s| {
                let work = &work;
                for (c, chunk) in self.ai.chunks_mut(per).enumerate() {
                    s.spawn(move || chunk.iter_mut().enumerate().for_each(|(k, a)| work(c * per + k, a)));
                }
            });
        }
        drop(_t);
        drop(_td);
        let _rest = crate::bench::cpu("ai traffic + contacts");
        // EVOVIEW_AI_CONTACT=0: cars pass through each other (A/B)
        if crate::envc::var("EVOVIEW_AI_CONTACT").map_or(true, |v| v != "0") {
            let _t = scope(Id::Contacts);
            self.contacts(player);
        }
        {
            let _t = scope(Id::Progress);
            self.prog[0].update(&self.line, player.pos);
            for (k, a) in self.ai.iter().enumerate() {
                self.prog[k + 1].update(&self.line, a.td.pos);
            }
            self.stage_step();
        }
        let _t = scope(Id::Unstick);
        self.unstick(player, dt);
    }

    /// Each AI's speed cap and line offset from the cars round it.
    fn traffic(&mut self, player: &TrackDrive, dt: f32) {
        // every car: position, velocity, progress (m), its offset off the line
        let cars: Vec<(Vec3, Vec3, f32, f32)> = std::iter::once(player)
            .chain(self.ai.iter().map(|a| &a.td))
            .zip(self.prog.iter())
            .map(|(td, p)| {
                let off = (td.pos - self.line.pts[p.i]).dot(self.line.left(p.i));
                (td.pos, td.vel(), p.value(&self.line) * self.line.len, off)
            })
            .collect();
        let rolling = self.go.is_none() && self.start == Start::Rolling;
        let line = &self.line;
        // the game-AI cars' racecraft (racecraft.rs; EVOVIEW_AI_RACECRAFT=0:
        // race.rs's own rules below for them too)
        let rc = crate::aidrv::race_fixes().racecraft && self.ai.iter().any(|a| a.drv.game.is_some());
        let snaps = if rc { self.snaps(player) } else { Vec::new() };
        // each car reads the snapshot and writes its own driver: in parallel
        let one = |k: usize, a: &mut Ai| if rc && a.drv.game.is_some() {
            racecraft_one(line, &snaps, k, a, rolling, dt)
        } else {
            traffic_one(line, &cars, k, a, rolling, dt)
        };
        match self.pool.as_ref() {
            Some(p) => p.for_each_mut(&mut self.ai, one),
            None => self.ai.iter_mut().enumerate().for_each(|(k, a)| one(k, a)),
        }
    }

    /// Every car (0 the player) as the game's AI sees it (racecraft::Snap):
    /// place and offset on the line, speed along it, footprint, the track's
    /// edges there.
    fn snaps(&self, player: &TrackDrive) -> Vec<crate::racecraft::Snap> {
        let g = self.ai.iter().find_map(|a| a.drv.game.as_deref());
        std::iter::once(player).chain(self.ai.iter().map(|a| &a.td)).zip(self.prog.iter()).map(|(td, p)| {
            let n = self.line.pts.len();
            let j = p.i;
            let t = self.line.pts[(j + 1) % n] - self.line.pts[j];
            let seg = t.length().max(1e-4);
            let along = ((td.pos - self.line.pts[j]).dot(t) / seg).clamp(-seg, seg);
            let s = (self.line.cum[j] + along).rem_euclid(self.line.len);
            let left = self.line.left(j);
            let tan = Vec3::new(-left.z, 0.0, left.x);
            let v = td.vel().dot(tan);
            let (hw, zf, zr) = td.footprint();
            let (edge_l, edge_r) = g.map_or((6.0, 6.0), |g| g.edges(&self.line.pts, s));
            crate::racecraft::Snap { pos: td.pos, s, v, lat: (td.pos - self.line.pts[j]).dot(left), hw, front: zf, rear: -zr, mu: 1.0, edge_l, edge_r }
        }).collect()
    }

    /// Cars as boxes: push overlapping pairs apart and trade speed.
    fn contacts(&mut self, player: &mut TrackDrive) {
        let n = self.ai.len() + 1;
        let names: Vec<&'static str> = std::iter::once("You").chain(self.ai.iter().map(|a| a.name)).collect();
        for i in 0..n {
            for j in i + 1..n {
                let (a, b): (&mut TrackDrive, &mut TrackDrive) = if i == 0 {
                    (player, &mut self.ai[j - 1].td)
                } else {
                    let (x, y) = self.ai.split_at_mut(j - 1);
                    (&mut x[i - 1].td, &mut y[0].td)
                };
                if a.pos.distance_squared(b.pos) > 8.0 * 8.0 || (a.pos.y - b.pos.y).abs() > 3.0 {
                    continue;
                }
                let Some((nrm, depth, cp)) = overlap(a, b) else { continue };
                // a car just put back is a ghost to the others until clear
                // of them (carreset::ResetGhost, 20261209 collision mode 1)
                if a.reset_ghost.on() || b.reset_ghost.on() {
                    a.reset_ghost.overlapping();
                    b.reset_ghost.overlapping();
                    continue;
                }
                let (ma, mb) = (a.mass_kg(), b.mass_kg());
                let (wa, wb) = (mb / (ma + mb), ma / (ma + mb));
                let rel = b.vel() - a.vel();
                let vn = rel.dot(nrm);
                let (mut dva, mut dvb, mut dra, mut drb) = (Vec3::ZERO, Vec3::ZERO, 0.0, 0.0);
                if vn < 0.0 {
                    // restitution 0.1, sliding friction 0.3 of the normal impulse
                    let inv = 1.0 / ma + 1.0 / mb;
                    let jn = -(1.1 * vn) / inv;
                    let vt = rel - nrm * vn;
                    let jt = (0.3 * jn).min(vt.length() / inv);
                    // (friction against b's slide along a: minus vt - it was
                    // plus, which sped the slide up)
                    let imp = nrm * jn - vt.normalize_or_zero() * jt;
                    dva = -imp / ma;
                    dvb = imp / mb;
                    // a yaw kick from where it hit, half strength (the box is
                    // a coarse body, and a full kick spun cars at a tap)
                    let iz = |m: f32, td: &TrackDrive| m * (td.a + td.b).powi(2) * 0.28;
                    let kick = |td: &TrackDrive, j: Vec3| {
                        let r = cp - td.pos;
                        (r.z * j.x - r.x * j.z) * 0.5
                    };
                    dra = kick(a, -imp) / iz(ma, a);
                    drb = kick(b, imp) / iz(mb, b);
                    let key = (i, j);
                    if self.quiet.get(&key).map_or(true, |&t| self.t > t) {
                        self.quiet.insert(key, self.t + 1.0);
                        self.stats.contacts += 1;
                        if i == 0 {
                            self.stats.contacts_player += 1;
                        }
                        if self.log {
                            println!("CONTACT t {:6.2}  {} <-> {}  {:4.1} km/h closing, {:.2} m deep at ({:.0} {:.0})",
                                     self.t, names[i], names[j], -vn * 3.6, depth, cp.x, cp.z);
                        }
                    }
                }
                if vn < 0.0 {
                    a.impact(cp, -nrm, -vn * 3.6);
                    b.impact(cp, nrm, -vn * 3.6);
                }
                a.nudge(-nrm * depth * wa, dva, dra);
                b.nudge(nrm * depth * wb, dvb, drb);
                if let Some((_, d2, _)) = overlap(a, b) {
                    if d2 > 0.3 {
                        self.stats.deep += 1;
                        if self.log {
                            println!("DEEP t {:6.2}  {} <-> {} still {:.2} m inside", self.t, names[i], names[j], d2);
                        }
                    }
                }
            }
        }
    }

    /// A car that has not got 5 m further along the line in 8 s is stuck
    /// (logged: beached, in a wall, backing and filling); at 15 s it is put
    /// back on the line where nobody is.
    fn unstick(&mut self, player: &TrackDrive, dt: f32) {
        if self.go.is_none() {
            return;
        }
        let others: Vec<Vec3> = std::iter::once(player.pos).chain(self.ai.iter().map(|a| a.td.pos)).collect();
        for k in 0..self.ai.len() {
            let m = self.prog[k + 1].value(&self.line) * self.line.len;
            let a = &mut self.ai[k];
            if a.parked {
                continue;
            }
            // (at the end of a road that is no lap they stand, in a queue)
            let arrived = self.line.open && (self.finish.is_none() || self.done[k + 1].is_some()) && m > self.line.len - 200.0;
            if m > a.best + 5.0 || arrived {
                a.best = m;
                a.slow = 0.0;
            } else {
                a.slow += dt;
            }
            if a.slow > 8.0 && a.slow - dt <= 8.0 {
                self.stats.stuck += 1;
                let rig = a.td.rig.as_ref().map_or(String::new(), |(rc, _)| format!(" running {} clutch {:.2} manual {}", rc.running, rc.clutch_e, rc.manual));
                let near = others.iter().enumerate().filter(|(o, _)| *o != k + 1).map(|(_, p)| p.distance(a.td.pos)).fold(f32::MAX, f32::min);
                let wall = { let mut h = Vec::new(); a.td.ground.walls_near(a.td.pos, 4.0, a.td.pos.y + 0.1, a.td.pos.y + 1.2, &mut h); h.iter().map(|w| w.1).fold(f32::MAX, f32::min) };
                println!("STUCK t {:6.1}  {} at ({:.0} {:.0} {:.0}) car {near:.1} m wall {wall:.1} m on {} line {:.1} m v {:.1} gear {} rpm {:.0} ctl thr {:.2} brk {:.2} steer {:+.2} hb {} vcap {:.1} off {:+.1}->{:+.1}{rig}", self.t, a.name, a.td.pos.x, a.td.pos.y, a.td.pos.z,
                         a.td.ground.probe(a.td.pos.x, a.td.pos.z, a.td.pos.y + 1.0).map_or("nothing".to_string(), |h| format!("{}/{:.2}", a.td.ground.surf_name(h.surf), h.n.y)),
                         self.line.pts.iter().map(|p| Vec3::new(p.x - a.td.pos.x, 0.0, p.z - a.td.pos.z).length()).fold(f32::MAX, f32::min),
                         a.td.speed_kmh(),
                         a.td.gear, a.td.rpm, a.ctl.throttle, a.ctl.brake, a.ctl.steer, a.ctl.handbrake, a.drv.vcap, a.drv.offset, a.drv.offset_target);
            }
            // 20 m off the line for 6 s: it is not finding its way back
            let off = Vec3::new(a.td.pos.x - self.line.pts[self.prog[k + 1].i].x, 0.0, a.td.pos.z - self.line.pts[self.prog[k + 1].i].z).length();
            a.far = if off > 20.0 { a.far + dt } else { 0.0 };
            if a.slow > 10.0 || a.far > 6.0 {
                a.far = 0.0;
                // back on the line 30 m on, further while another car is near
                // (after 10 s: 15 left wedged cars out for a quarter lap)
                let mut j = self.line.walk(self.prog[k + 1].i, 30.0);
                for _ in 0..20 {
                    if others.iter().enumerate().all(|(o, p)| o == k + 1 || p.distance(self.line.pts[j]) > 12.0) {
                        break;
                    }
                    j = self.line.walk(j, 10.0);
                }
                let np = self.line.pts.len();
                let d = self.line.pts[(j + 3) % np] - self.line.pts[j];
                a.td.place_from(self.line.pts[j], d.x.atan2(d.z), 2.0);
                a.drv.snap(a.td.pos);
                a.slow = 0.0;
                a.best = f32::MIN;
                self.stats.resets += 1;
                println!("RESET t {:6.1}  {} back on the line at ({:.0} {:.0})", self.t, a.name, a.td.pos.x, a.td.pos.z);
            }
        }
    }

    /// Cars within `r` m of the player, in its frame: (x right, y forward)
    /// of the centre, heading (rad, 0 = same way, + = turned right), half
    /// width and half length.
    pub fn near(&self, player: &TrackDrive, r: f32) -> Vec<(Vec2, f32, f32, f32)> {
        self.near_of(player, None, r)
    }

    /// `near` around opponent `view` (online: the player the camera follows)
    /// when given: the other cars then include the player's own.
    pub fn near_of(&self, player: &TrackDrive, view: Option<usize>, r: f32) -> Vec<(Vec2, f32, f32, f32)> {
        let me = view.and_then(|k| self.ai.get(k)).map_or(player, |a| &a.td);
        let (f, l) = (me.forward(), me.left());
        let (_, pzf, pzr) = me.footprint();
        let pc = me.pos + f * (pzf + pzr) * 0.5;
        let others = self.ai.iter().enumerate().filter(|(k, _)| Some(*k) != view).map(|(_, a)| &a.td)
            .chain(view.is_some().then_some(player));
        others.filter_map(|o| {
            let (hw, zf, zr) = o.footprint();
            let c = o.pos + o.forward() * (zf + zr) * 0.5;
            let d = c - pc;
            if d.length_squared() > r * r || d.y.abs() > 4.0 {
                return None;
            }
            let af = o.forward();
            let head = (-af.dot(l)).atan2(af.dot(f));
            Some((Vec2::new(-d.dot(l), d.dot(f)), head, hw, (zf - zr) * 0.5))
        }).collect()
    }
}

/// How far `p` is to the left of the line (m) at its nearest point.
pub fn lateral(line: &Line, p: Vec3) -> f32 {
    let j = line.nearest(p, 0);
    (p - line.pts[j]).dot(line.left(j))
}

/// One AI's speed cap and line offset from the cars round it (`cars`:
/// everyone's position, velocity, progress and offset; this one is k + 1).
fn traffic_one(line: &Line, cars: &[(Vec3, Vec3, f32, f32)], k: usize, a: &mut Ai, rolling: bool, dt: f32) {
    let len = line.len;
    let me = k + 1;
    let (pos, vel, s, _) = cars[me];
    let v = vel.length();
    let mut cap = if rolling { 25.0 } else { f32::INFINITY };
    let (cur, at, td) = (a.drv.offset, a.drv.progress(), &a.td);
    let mut pass = a.pass;
    if let Some((_, t)) = pass.as_mut() {
        *t -= dt;
    }
    if pass.map_or(false, |(_, t)| t <= 0.0) {
        pass = None;
    }
    let mut want = pass.map_or(a.base_off, |p| p.0);
    let look = 10.0 + v * 1.4;
    for (b, &(bp, bv, bs, boff)) in cars.iter().enumerate() {
        if b == me || bp.distance_squared(pos) > (look + 20.0).powi(2) {
            continue;
        }
        // gap along the line, wrapped to the near side
        let mut ds = bs - s;
        ds -= (ds / len).round() * len;
        let vb = bv.dot(vel.normalize_or_zero());
        if ds.abs() < 5.5 {
            // alongside: keep a car's width of air between us
            let dl = boff - cur;
            if dl.abs() < 2.9 {
                want = boff - dl.signum() * 3.0;
            }
        } else if ds > 0.0 && ds < look {
            // ahead and in the way of where we are heading
            if (boff - want).abs() < 2.4 {
                let faster = v > vb + 1.0;
                let side = faster.then(|| {
                    let ahead = line.walk(at, ds + 10.0);
                    [boff + 3.2, boff - 3.2].into_iter()
                        .filter(|o| o.abs() < 4.5)
                        .filter(|o| room(line, td, ahead, *o) && room(line, td, at, *o))
                        .min_by(|x, y| (x - want).abs().total_cmp(&(y - want).abs()))
                }).flatten();
                match side {
                    // room to move over before reaching it
                    Some(o) if ds > 7.0 || (o - cur).abs() < 1.0 => {
                        want = o;
                        pass = Some((o, 2.0));
                    }
                    _ => {
                        // follow: close to a safe gap at its speed
                        let safe = 7.0 + v * 0.35;
                        cap = cap.min((vb + (ds - safe) * 0.5).max(0.0));
                    }
                }
            }
        }
    }
    // never off the asphalt to make room (a chicane's kerbs and
    // bollards): halve back toward the driver's own line until there
    // is road there, here and a little ahead
    let base = a.base_off;
    let ahead = line.walk(at, 8.0 + v * 0.6);
    let lim = line.room_ahead(at, 15.0 + v * 1.2);
    let mut want = want.clamp(-lim, lim);
    for _ in 0..4 {
        if (want - base).abs() < 0.3 || (room(line, td, at, want) && room(line, td, ahead, want)) {
            break;
        }
        want = base + (want - base) * 0.5;
    }
    a.pass = pass;
    a.drv.offset_target = want;
    a.drv.vcap = cap;
}

/// A game-AI car's offset and car ahead from its racecraft
/// (racecraft::decide; its own lateral g at its speed as the snapshot's
/// grip, FUN_1426fef20 +0x40).
fn racecraft_one(line: &Line, snaps: &[crate::racecraft::Snap], k: usize, a: &mut Ai, rolling: bool, dt: f32) {
    let mut cars = snaps.to_vec();
    if let Some(g) = a.drv.game.as_deref() {
        cars[k + 1].mu = g.car.lat_g(cars[k + 1].v.max(0.0));
    }
    let out = crate::racecraft::decide(&cars, k + 1, 0.0, line.len, &mut a.recs, dt);
    a.pass = None;
    a.drv.offset_target = out.lat;
    a.drv.ahead = out.ahead;
    a.drv.gates = out.gates;
    a.drv.vcap = if rolling { 25.0 } else { f32::INFINITY };
}

/// Asphalt (or kerb) at `off` m beside line point `j`, under the car's level.
fn room(line: &Line, td: &TrackDrive, j: usize, off: f32) -> bool {
    let p = line.pts[j] + line.left(j) * off;
    let road = td.ground.probe(p.x, p.z, p.y + 2.0).map_or(false, |h| (h.y - p.y).abs() < 1.0 && td.ground.grip(h.surf) > 0.9);
    // asphalt is not enough: Laguna's pit lane is asphalt too, the other
    // side of the pit wall. No wall between the line and a car's width past
    // the spot
    road && !td.ground.wall_across(line.pts[j], line.pts[j] + line.left(j) * (off + off.signum() * 1.2), p.y - 0.3, p.y + 1.0)
}

/// Two cars' footprints as oriented boxes (SAT): the normal from a to b,
/// the depth along it, and a contact point. None: apart.
fn overlap(a: &TrackDrive, b: &TrackDrive) -> Option<(Vec3, f32, Vec3)> {
    let bx = |td: &TrackDrive| {
        let (hw, zf, zr) = td.footprint();
        let f = td.forward();
        crate::mpcollide::Obb { c: td.pos + f * (zf + zr) * 0.5, f, l: td.left(), hl: (zf - zr) * 0.5, hw }
    };
    crate::mpcollide::sat(&bx(a), &bx(b), a.pos.y)
}

/// `--drive-test` with AI: the player's car on its own racing-line driver,
/// everyone stepped at 120 Hz for `secs`; prints the order every 10 s, laps,
/// contacts, deep overlaps and stuck cars.
pub fn test_run(race: &mut Race, player: &mut TrackDrive, mut drv: LineDriver, secs: f32) {
    let dt = 1.0 / 120.0;
    let mut t = 0.0;
    let mut next = 0.0;
    drv.snap(player.pos);
    drv.offset = lateral(&race.line, player.pos);
    drv.pace = crate::envc::var("EVOVIEW_PLAYER_PACE").ok().and_then(|v| v.parse().ok()).unwrap_or(0.95);
    let mut laps_seen = vec![i32::MIN; race.ai.len() + 1];
    let mut prev_y: Vec<f32> = std::iter::once(player.pos.y).chain(race.ai.iter().map(|a| a.td.pos.y)).collect();
    let wall = std::time::Instant::now();
    let mut ai_ms = 0.0f64;
    // per AI: the most tyre smoke and seconds with some (> 0.2)
    let mut smoke = vec![(0.0f32, 0.0f32); race.ai.len()];
    let (mut sim_dump, mut sim_steps, mut sim_allocs) = (crate::simprof::Dump::from_env(), 0u64, crate::simprof::allocs());
    let reset_onto = crate::envc::var("EVOVIEW_RACE_RESET_ONTO").ok().and_then(|v| v.parse::<f32>().ok());
    let mut onto: Option<(usize, f32, f32)> = None;
    while t < secs {
        if race.held() {
            drv.rest();
        }
        let mut c = drv.controls(player, dt);
        race.filter_player(&mut c, player.speed_kmh());
        if race.held() {
            // (it starts as the others do)
            c.throttle = drv.game.as_mut().filter(|_| race.lit()).map_or(0.0, |g| g.grid(player, dt));
        }
        {
            let _t = crate::simprof::scope(crate::simprof::Id::Player);
            player.step(&c, dt);
        }
        let t0 = std::time::Instant::now();
        race.step(player, dt);
        ai_ms += t0.elapsed().as_secs_f64() * 1000.0;
        sim_dump.tick(player, race.ai.iter().map(|a| &a.td));
        sim_steps += 1;
        // the first step is each driver's one-off line clearing
        if sim_steps == 1 {
            sim_allocs = crate::simprof::allocs();
            crate::simprof::reset();
        }
        t += dt;
        // EVOVIEW_RACE_RESET_ONTO=<s>: at s seconds the player is put back
        // on top of the nearest AI car (the reset ghost, carreset.rs), and
        // the two are logged every 0.25 s for 4 s
        if let Some(at) = reset_onto {
            if t >= at && onto.is_none() {
                if let Some((k, a)) = race.ai.iter().enumerate().min_by(|x, y| x.1.td.pos.distance(player.pos).total_cmp(&y.1.td.pos.distance(player.pos))) {
                    let (p, yaw) = (a.td.pos, a.td.yaw);
                    player.place_from(p, yaw, 2.0);
                    drv.snap(player.pos);
                    println!("RESETONTO t {t:6.2}  player put on {} at ({:.1} {:.1} {:.1}) ({:.0} km/h)", race.name(k + 1), p.x, p.y, p.z, a.td.speed_kmh());
                    onto = Some((k, t, t));
                }
            }
            if let Some((k, t0, next_log)) = onto.as_mut() {
                if t >= *next_log && t - *t0 <= 4.0 {
                    *next_log += 0.25;
                    let a = &race.ai[*k];
                    let depth = overlap(player, &a.td).map_or(0.0, |o| o.1);
                    println!("RESETONTO t {:5.2}  overlap {depth:.2} m, player {:.1} km/h gear {} ghost {}, {} {:.1} km/h ghost {}, gap {:.1} m",
                             t - *t0, player.speed_kmh(), player.gear, player.reset_ghost.on(), race.name(*k + 1), a.td.speed_kmh(), a.td.reset_ghost.on(), player.pos.distance(a.td.pos));
                }
            }
        }
        // a car going up fast is a launch (walls, contacts)
        for (k, td) in std::iter::once(&*player).chain(race.ai.iter().map(|a| &a.td)).enumerate() {
            let vy = (td.pos.y - prev_y.get(k).copied().unwrap_or(td.pos.y)) / dt;
            if let Some(p) = prev_y.get_mut(k) { *p = td.pos.y; }
            // EVOVIEW_Y_LOG="k,t0,t1": car k's height every step in a window
            if let Some((yk, t0, t1)) = crate::envc::var("EVOVIEW_Y_LOG").ok().and_then(|v| {
                let p: Vec<f32> = v.split(',').filter_map(|x| x.parse().ok()).collect();
                (p.len() == 3).then(|| (p[0] as usize, p[1], p[2]))
            }) {
                if yk == k && t >= t0 && t <= t1 {
                    let w = td.rig.as_ref().map_or(String::new(), |(rc, _)| format!(" cg {:.2} v ({:+.1} {:+.1} {:+.1}) w ({:+.1} {:+.1} {:+.1}) up {:.2} fz [{:.0} {:.0} {:.0} {:.0}]",
                        rc.cg.y, rc.v.x, rc.v.y, rc.v.z, rc.w.x, rc.w.y, rc.w.z, rc.up().y, rc.c[0].fz, rc.c[1].fz, rc.c[2].fz, rc.c[3].fz));
                    println!("YLOG t {t:7.3} y {:.3}{w}", td.pos.y);
                }
            }
            if vy > 10.0 {
                println!("LAUNCH t {t:6.2}  {} up {vy:.1} m/s at ({:.0} {:.1} {:.0}) {:.0} km/h", race.name(k), td.pos.x, td.pos.y, td.pos.z, td.speed_kmh());
            }
        }
        for (s, a) in smoke.iter_mut().zip(&race.ai) {
            s.0 = s.0.max(a.smoke);
            if a.smoke > 0.2 {
                s.1 += dt;
            }
        }
        for (k, p) in race.prog.iter().enumerate() {
            if laps_seen[k] != i32::MIN && p.laps > laps_seen[k] && p.laps >= 1 {
                println!("LAPDONE t {t:6.1}  {} completes lap {}", race.name(k), p.laps);
            }
            laps_seen[k] = p.laps;
        }
        // EVOVIEW_AI_TRACE=k: car k (0 the player) four times a second
        if let Some(k) = crate::envc::var("EVOVIEW_AI_TRACE").ok().and_then(|v| v.parse::<usize>().ok()).filter(|_| (t * 4.0).fract() < dt * 4.0) {
            let (td, c, extra) = if k == 0 { (&*player, c, String::new()) } else {
                let a = &race.ai[k - 1];
                (&a.td, a.ctl, format!(" vcap {:.1} off {:+.1}->{:+.1} smoke {:.2} slip_r {:.3} spin {:.2}", a.drv.vcap, a.drv.offset, a.drv.offset_target,
                                        a.smoke, a.td.snd.slip_r, a.td.snd.spin) + &{
                    let (st, b, r) = a.drv.recovery();
                    let cl = a.td.rig.as_ref().map_or(String::new(), |(rc, _)| format!(" ce {:.2} run {}", rc.clutch_e, rc.running));
                    format!(" rec {st:.1}/{b:.1}/{r:.1} vx {:.1}{cl}", a.td.vx)
                })
            };
            let line = race.line.pts.iter().map(|p| Vec3::new(p.x - td.pos.x, 0.0, p.z - td.pos.z).length()).fold(f32::MAX, f32::min);
            println!("TRACE t {t:6.2} {} ({:.1} {:.1} {:.1}) v {:.1} gear {} rpm {:.0} thr {:.2} brk {:.2} steer {:+.2} line {line:.1}{extra}", race.name(k), td.pos.x, td.pos.y, td.pos.z, td.speed_kmh(), td.gear, td.rpm, c.throttle, c.brake, c.steer);
        }
        if t >= next {
            next += 10.0;
            let order: Vec<String> = race.race_order().iter().map(|(k, v)| {
                let kmh = if *k == 0 { player.speed_kmh() } else { race.ai[k - 1].td.speed_kmh() };
                format!("{}:{:.2}@{:.0}", race.name(*k), v, kmh)
            }).collect();
            let pr = player.rig.as_ref().map_or(String::new(), |(rc, _)| format!(" running {} clutch {:.2} hb {:.2}", rc.running, rc.clutch_e, rc.hb));
            println!("ORDER t {t:5.1}  {}   [player gear {} rpm {:.0} thr {:.2} brk {:.2}{pr}]", order.join("  "), player.gear, player.rpm, c.throttle, c.brake);
        }
    }
    let s = race.stats;
    let min_laps = race.prog.iter().skip(1).map(|p| p.laps).min().unwrap_or(0);
    println!("RACE {secs:.0} s: contacts {} ({} with the player), deep overlaps {}, stuck {}, resets {}; slowest AI {} laps",
             s.contacts, s.contacts_player, s.deep, s.stuck, s.resets, min_laps);
    println!("RACE tyre smoke (max, s > 0.2): {}", race.ai.iter().zip(&smoke)
        .map(|(a, s)| format!("{} {:.2} {:.1}s", a.name, s.0, s.1)).collect::<Vec<_>>().join(", "));
    println!("RACE cpu: AI step {:.3} ms per 120 Hz step for {} cars ({:.1} s wall)", ai_ms / (secs as f64 * 120.0), race.ai.len(), wall.elapsed().as_secs_f32());
    println!("RACE line: {} points over {:.0} m", race.line.pts.len(), race.line.len);
    crate::simprof::report(sim_steps.saturating_sub(1), sim_allocs);
}

// ---- HUD: the start lights and the proximity radar (hud.rs look) ----

/// Radar range, m: cars inside it show, and the panel's half side (15 m
/// drew a car 12 px long on a 720 p screen).
const RADAR_M: f32 = 12.0;

impl Race {
    /// Every AI car's engine-sound feed, placed in the world (carsound.rs
    /// update_ai).
    pub fn sound_cars(&self) -> Vec<crate::carsound::AiCar<'_>> {
        self.ai.iter().map(|a| {
            let p = a.td.pose();
            crate::carsound::AiCar { name: a.name, model: &a.td.slot.model, pos: (p.pos + p.up * 0.5).to_array(), src: crate::carsound::AiSrc::Drive(&a.td) }
        }).collect()
    }
}

impl Ai {
    /// The driver's brake pedal 0..1 (its brake lamps).
    pub fn brake(&self) -> f32 {
        self.ctl.brake
    }
}

impl Race {
    /// R: the radar automatic (a car within range) -> always on -> off.
    pub fn radar_key(&mut self) {
        self.radar = match self.radar {
            None => Some(true),
            Some(true) => Some(false),
            Some(false) => None,
        };
        println!("radar: {}", match self.radar { None => "automatic", Some(true) => "on", Some(false) => "off" });
    }

    pub fn draw_hud(&self, hud: &mut crate::hud::Hud, player: &TrackDrive, view: Option<usize>, aspect: f32) {
        use crate::hud::{theme as t, Weight};
        let u = |v: f32| v / aspect;
        if let Some(n) = self.net_hud.as_ref() {
            draw_net(hud, n, aspect);
        }
        // the start lights, top centre: five reds, then all out
        if let Some((lit, out)) = self.lights() {
            let (d, gap, pad) = (0.045, 0.012, 0.014);
            let w = u(d * 5.0 + gap * 4.0 + pad * 2.0);
            let (x, y) = (0.5 - w * 0.5, 0.06);
            hud.panel(x, y, w, d + pad * 2.0, 10.0, t::panel(0.55), t::line(0.5));
            for i in 0..5u32 {
                let c = if !out && i < lit { t::red(1.0) } else { t::well(0.9) };
                hud.round_rect(x + u(pad + i as f32 * (d + gap)), y + pad, u(d), d, 999.0, c);
            }
            if out {
                let s = "GO";
                let sz = 0.04;
                let tw = hud.label_w(s, sz, Weight::Semibold);
                hud.label(s, 0.5 - tw * 0.5, y + d + pad * 2.0 + 0.01, sz, Weight::Semibold, t::ok(1.0));
            }
        }
        if let Some(green) = self.rolling_banner() {
            let (s, c) = if green { ("GREEN FLAG", t::ok(1.0)) } else { ("ROLLING START - HOLD POSITION", t::gold(1.0)) };
            let sz = 0.03;
            let tw = hud.label_w(s, sz, Weight::Semibold);
            hud.panel(0.5 - tw * 0.5 - u(0.015), 0.06, tw + u(0.03), sz * 1.6, 8.0, t::panel(0.55), t::line(0.5));
            hud.label(s, 0.5 - tw * 0.5, 0.06 + sz * 0.25, sz, Weight::Semibold, c);
        }
        // the radar: bottom, left of the car in the chase view (the cluster and
        // the aids sit bottom right, the pit menu left), EVOVIEW_RADAR_POS=x,y
        let near: Vec<_> = self.near_of(player, view, RADAR_M * 1.5).into_iter()
            .filter(|(c, ..)| c.x.abs() < RADAR_M && c.y.abs() < RADAR_M).collect();
        let show = self.radar.unwrap_or(!near.is_empty());
        if !show {
            return;
        }
        let side = 0.2;
        let (w, h) = (u(side), side);
        let (x, y) = crate::envc::var("EVOVIEW_RADAR_POS").ok()
            .and_then(|v| v.split_once(',').and_then(|(a, b)| Some((a.trim().parse::<f32>().ok()?, b.trim().parse::<f32>().ok()?))))
            .map_or((0.5 - w * 0.5 - u(0.42), 1.0 - h - 0.025), |(a, b)| (a.clamp(0.0, 1.0 - w), b.clamp(0.0, 1.0 - h)));
        hud.panel(x, y, w, h, 10.0, t::panel(0.55), t::line(0.45));
        let (cx, cy) = (x + w * 0.5, y + h * 0.5);
        // metres -> screen: +x right, +y forward (up the screen)
        let k = (side * 0.5 - 0.012) / RADAR_M;
        let to = |p: Vec2| (cx + u(p.x * k), cy - p.y * k);
        // guides: the centre lines and the 5 / 10 m rings' ticks
        hud.rect(cx - hud.px_x(1.0), y + 0.01, hud.px_x(2.0), h - 0.02, t::dim2(0.25));
        hud.rect(x + u(0.01), cy - hud.px_y(1.0), w - u(0.02), hud.px_y(2.0), t::dim2(0.25));
        let boxq = |hud: &mut crate::hud::Hud, c: Vec2, head: f32, hw: f32, hl: f32, col: [f32; 4]| {
            let (s, co) = head.sin_cos();
            // heading + = turned right: forward (0, 1) -> (sin, cos)
            let f = Vec2::new(s, co);
            let r = Vec2::new(co, -s);
            let pts = [c + f * hl + r * hw, c + f * hl - r * hw, c - f * hl - r * hw, c - f * hl + r * hw].map(to);
            hud.tri([pts[0], pts[1], pts[2]], col);
            hud.tri([pts[0], pts[2], pts[3]], col);
        };
        let (phw, pzf, pzr) = player.footprint();
        let phl = (pzf - pzr) * 0.5;
        let mut left = None::<(f32, f32)>;
        let mut right = None::<(f32, f32)>;
        for &(c, head, hw, hl) in &near {
            if c.x.abs() > RADAR_M || c.y.abs() > RADAR_M {
                continue;
            }
            // alongside: overlapping the player's length, within a lane
            let beside = c.y.abs() < phl + hl && c.x.abs() < 4.5 && c.x.abs() > phw;
            if beside {
                let span = (c.y - hl, c.y + hl);
                let e = if c.x < 0.0 { &mut left } else { &mut right };
                *e = Some(e.map_or(span, |s: (f32, f32)| (s.0.min(span.0), s.1.max(span.1))));
            }
            // closer = stronger
            let a = (1.0 - (c.length() - 4.0) / RADAR_M).clamp(0.45, 1.0);
            boxq(hud, c, head, hw, hl, if beside { t::red(a) } else { t::gold(a) });
        }
        boxq(hud, Vec2::ZERO, 0.0, phw, phl, t::fg(0.95));
        // red brackets on the side a car is alongside, over its length
        for (side, span) in [(-1.0f32, left), (1.0, right)] {
            let Some((a, b)) = span else { continue };
            let (a, b) = (a.max(-RADAR_M), b.min(RADAR_M));
            let bx = if side < 0.0 { x + u(0.006) } else { x + w - u(0.006) - u(0.006) };
            let (_, y0) = to(Vec2::new(0.0, b));
            let (_, y1) = to(Vec2::new(0.0, a));
            hud.round_rect(bx, y0, u(0.006), (y1 - y0).max(0.01), 3.0, t::red(1.0));
        }
    }
}

/// An evonet session: the banner, top centre, and the results table.
fn draw_net(hud: &mut crate::hud::Hud, n: &NetHud, aspect: f32) {
    use crate::hud::{theme as t, Weight};
    let u = |v: f32| v / aspect;
    if !n.banner.is_empty() {
        let sz = 0.022;
        let tw = hud.label_w(&n.banner, sz, Weight::Semibold);
        let c = match n.tone { 1 => t::gold(1.0), 2 => t::ok(1.0), _ => t::fg(1.0) };
        hud.panel(0.5 - tw * 0.5 - u(0.012), 0.004, tw + u(0.024), sz * 1.5, 8.0, t::panel(0.6), t::line(0.5));
        hud.label(&n.banner, 0.5 - tw * 0.5, 0.004 + sz * 0.25, sz, Weight::Semibold, c);
    }
    if n.results.is_empty() {
        return;
    }
    // columns, in height units from the panel's left edge
    let cols = [0.025, 0.07, 0.30, 0.50, 0.56, 0.70];
    let (w, row, sz) = (u(0.80), 0.032, 0.02);
    let rows = n.results.len().min(20);
    let h = 0.07 + row * (rows as f32 + 1.0) + 0.015;
    let (x, y) = (0.5 - w * 0.5, 0.16);
    hud.panel(x, y, w, h, 12.0, t::panel(0.82), t::line(0.6));
    hud.label(&n.title, x + u(0.025), y + 0.018, 0.028, Weight::Semibold, t::fg(1.0));
    let head = ["", "Driver", "Car", "Laps", "Time", "Best lap"];
    let y0 = y + 0.07;
    for (c, s) in head.iter().enumerate() {
        hud.label(s, x + u(cols[c]), y0, sz * 0.85, Weight::Semibold, t::dim(1.0));
    }
    for (i, r) in n.results.iter().take(rows).enumerate() {
        let ry = y0 + row * (i as f32 + 1.0);
        if n.you == Some(i) {
            hud.round_rect(x + u(0.012), ry - row * 0.2, w - u(0.024), row * 0.95, 6.0, t::panel2(1.0));
        }
        for (c, s) in r.iter().enumerate() {
            let col = if c == 0 && i == 0 { t::gold(1.0) } else if c == 5 { t::dim(1.0) } else { t::fg(1.0) };
            hud.label(s, x + u(cols[c]), ry, sz, if c <= 1 { Weight::Semibold } else { Weight::Regular }, col);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_road_that_is_no_lap_starts_and_ends_on_the_road() {
        let pts: Vec<Vec3> = (0..500).map(|k| Vec3::new(0.0, 0.0, k as f32 * 2.0)).collect();
        let l = Line::new(pts);
        assert!(l.open && (l.len - 998.0).abs() < 0.1);
        let s = Race::slots(&l, &[], 11, Start::Standing);
        assert!(s.iter().all(|(p, yaw)| p.z > 5.0 && p.z < 120.0 && yaw.abs() < 0.01), "{s:?}");
        assert!(s[0].0.z > s[10].0.z, "the first slot is in front");
        // the last car near the end is on its first lap, not before it
        assert_eq!(Progress::start(&l, Vec3::new(0.0, 0.0, 990.0)).laps, 0);
        assert_eq!(l.walk(490, 500.0), 499);
        // a lap: the grid stands behind the line, as before
        let ring: Vec<Vec3> = (0..628).map(|k| k as f32 / 100.0).map(|a| Vec3::new(200.0 * a.cos(), 0.0, 200.0 * a.sin())).collect();
        let l = Line::new(ring);
        assert!(!l.open);
        let s = Race::slots(&l, &[], 3, Start::Standing);
        assert!(s.iter().all(|(p, _)| p.z < -5.0), "{s:?}");
        assert_eq!(Progress::start(&l, s[0].0).laps, -1);
    }
}
