//! The race side: the line a fast car takes and the time it makes, a pit
//! lane between two clicks, the TV cameras played through, lap times.

use super::ops::flat;
use super::project::Object;
use super::roads::Curve;
use super::Core;
use glam::{Vec2, Vec3};
use std::sync::Arc;

/// The line of a lap, a point every few metres.
#[derive(Clone, Debug, Default)]
pub struct RaceLine {
    pub p: Vec<Vec3>,
    /// metres along the road's middle, at each point
    pub at: Vec<f32>,
    /// m/s
    pub v: Vec<f32>,
    /// seconds from the start of the road to each point
    pub t: Vec<f32>,
    pub closed: bool,
    /// a lap, seconds
    pub time: f32,
}

/// A quick road car: grip in bends, pull and brakes, m/s2, and what the air
/// leaves of its speed.
const GRIP: f32 = 10.5;
const PULL: f32 = 4.2;
const BRAKE: f32 = 9.0;
const TOP: f32 = 62.0;

/// The way through a lap with the widest bends the road allows: the middle
/// line's points move sideways until the line bends as little as it can.
pub fn line(c: &Curve) -> RaceLine {
    let step = (c.len / 1400.0).clamp(3.0, 8.0);
    // (a number that halves five times)
    let n = (c.len / step / 32.0).round() as usize * 32;
    if n < 32 {
        return RaceLine::default();
    }
    let s: Vec<_> = (0..if c.closed { n } else { n + 1 }).filter_map(|i| c.at(c.len * i as f32 / n as f32 * 0.99999)).collect();
    let n = s.len();
    let q: Vec<Vec2> = s.iter().map(|s| Vec2::new(s.pos.x, s.pos.z)).collect();
    let r: Vec<Vec2> = s.iter().map(|s| Vec2::new(s.right.x, s.right.z)).collect();
    // (half a car and a hand's width inside the edge)
    let w: Vec<f32> = s.iter().map(|s| (s.width * 0.5 - 1.15).max(0.0)).collect();
    let mut o = vec![0.0f32; n];
    // a few points first, then ever more between them: the shape as a whole
    // settles while they are few
    for k in [32usize, 16, 8, 4, 2, 1] {
        if k < 32 {
            for i in (k..n).step_by(k * 2) {
                let b = if i + k < n { o[i + k] } else if c.closed { o[(i + k) % n] } else { o[i - k] };
                o[i] = (o[i - k] + b) * 0.5;
            }
        }
        // (the same share of the short way whatever the spacing)
        let near = (0.0003 * (k * k) as f32).min(0.3);
        for _ in 0..if k > 2 { 250 } else { 120 } {
            for i in (0..n).step_by(k) {
                let far = |m: isize| -> Option<Vec2> {
                    let j = i as isize + m * k as isize;
                    let j = if c.closed { j.rem_euclid(n as isize) } else if j < 0 || j >= n as isize { return None } else { j } as usize;
                    Some(q[j] + r[j] * o[j])
                };
                let (Some(a), Some(b)) = (far(-1), far(1)) else { continue };
                // the place that bends least with its neighbours, and a
                // little of the short way
                let short = (a + b) * 0.5;
                let calm = match (far(-2), far(2)) { (Some(x), Some(y)) => (a * 4.0 + b * 4.0 - x - y) / 6.0, _ => short };
                let want = (calm * (1.0 - near) + short * near - q[i]).dot(r[i]);
                o[i] = (o[i] + (want - o[i]) * 0.8).clamp(-w[i], w[i]);
            }
        }
    }
    timed((0..n).map(|i| s[i].at(o[i], 0.0)).collect(), s.iter().map(|s| s.s).collect(), c.closed)
}

/// How fast a car goes along these points, and how long it takes.
fn timed(p: Vec<Vec3>, at: Vec<f32>, closed: bool) -> RaceLine {
    let n = p.len();
    let idx = |i: isize| if closed { i.rem_euclid(n as isize) as usize } else { i.clamp(0, n as isize - 1) as usize };
    // as fast as the bend lets it, then as pull and brakes let it
    let mut v: Vec<f32> = (0..n as isize).map(|i| {
        let (a, b, d) = (p[idx(i - 2)], p[idx(i)], p[idx(i + 2)]);
        let (u, x) = (b - a, d - b);
        let (lu, lx) = (u.length().max(0.1), x.length().max(0.1));
        let bend = (u.x * x.z - u.z * x.x).atan2(u.x * x.x + u.z * x.z).abs() / ((lu + lx) * 0.5);
        (GRIP / bend.max(1e-5)).sqrt().min(TOP)
    }).collect();
    let gap = |i: usize, j: usize| p[i].distance(p[j]).max(0.1);
    if !closed {
        v[0] = 1.0;
    }
    for _ in 0..if closed { 2 } else { 1 } {
        for i in 1..=if closed { n } else { n - 1 } {
            let (a, b) = (i - 1, i % n);
            let pull = PULL * (1.0 - (v[a] / TOP).powi(2)) - 9.81 * (p[b].y - p[a].y) / gap(a, b);
            v[b] = v[b].min((v[a] * v[a] + 2.0 * pull * gap(a, b)).max(1.0).sqrt());
        }
        for i in (0..if closed { n } else { n - 1 }).rev() {
            let (a, b) = (i, (i + 1) % n);
            v[a] = v[a].min((v[b] * v[b] + 2.0 * BRAKE * gap(a, b)).sqrt());
        }
    }
    let mut t = vec![0.0f32; n];
    for i in 1..n {
        t[i] = t[i - 1] + gap(i - 1, i) * 2.0 / (v[i - 1] + v[i]).max(0.5);
    }
    let time = t[n - 1] + if closed { gap(n - 1, 0) * 2.0 / (v[n - 1] + v[0]).max(0.5) } else { 0.0 };
    RaceLine { at, p, v, t, closed, time }
}

impl RaceLine {
    /// Where the car is `t` seconds after the road's start: place, way,
    /// metres along the road, m/s.
    pub fn car(&self, t: f32) -> Option<(Vec3, Vec3, f32, f32)> {
        let n = self.p.len();
        if n < 2 {
            return None;
        }
        let t = if self.closed { t.rem_euclid(self.time) } else { t.clamp(0.0, self.time) };
        let i = self.t.partition_point(|x| *x <= t).clamp(1, n) - 1;
        let j = if i + 1 < n { i + 1 } else if self.closed { 0 } else { i };
        let end = if j > i { self.t[j] } else { self.time };
        let u = ((t - self.t[i]) / (end - self.t[i]).max(1e-4)).clamp(0.0, 1.0);
        let way = (self.p[j] - self.p[i]).normalize_or(Vec3::Z);
        let to = if j > i { self.at[j] } else { self.at[i] };
        Some((self.p[i].lerp(self.p[j], u), way, self.at[i] + (to - self.at[i]) * u, self.v[i] + (self.v[j] - self.v[i]) * u))
    }

    /// Seconds from the road's start to `s` metres along it.
    pub fn when(&self, s: f32) -> f32 {
        let i = self.at.partition_point(|x| *x <= s).clamp(1, self.at.len().max(1)) - 1;
        self.t.get(i).copied().unwrap_or(0.0)
    }
}

/// "1:02.345"
pub fn clock(t: f32) -> String {
    let ms = (t.max(0.0) * 1000.0).round() as u64;
    format!("{}:{:02}.{:03}", ms / 60000, ms / 1000 % 60, ms % 1000)
}

/// Lap times while the map is driven.
#[derive(Clone, Debug, Default)]
pub struct Laps {
    /// the start and the finish line: left and right end
    lines: Vec<(Vec3, Vec3)>,
    /// those in between, each with the time it was last crossed at
    sectors: Vec<((Vec3, Vec3), Option<f32>)>,
    was: Option<Vec3>,
    /// seconds since the line; None before the first time over it
    pub now: Option<f32>,
    pub last: Option<f32>,
    pub best: Option<f32>,
    pub count: u32,
}

impl Laps {
    pub fn new(c: &Core) -> Laps {
        let of = |k: &str| c.s.objects.iter().find(|o| o.kind == k).and_then(|o| Some((o.v("left")?, o.v("right")?)));
        let start = of("start_line");
        let end = of("finish_line").filter(|_| c.lap_line().is_some_and(|l| !l.1.closed));
        let mut sectors: Vec<_> = c.s.objects.iter().filter(|o| o.kind == "sector_line").filter_map(|o| Some((o.f("order", 1.0), (o.v("left")?, o.v("right")?)))).collect();
        sectors.sort_by(|a, b| a.0.total_cmp(&b.0));
        Laps { lines: start.into_iter().chain(end).collect(), sectors: sectors.into_iter().map(|s| (s.1, None)).collect(), ..Default::default() }
    }

    pub fn any(&self) -> bool {
        !self.lines.is_empty()
    }

    /// How long each sector took so far; the last one ends at the line.
    pub fn splits(&self) -> Vec<Option<f32>> {
        let mut was = Some(0.0);
        self.sectors.iter().map(|s| { let d = s.1.zip(was).map(|(t, w)| t - w); was = s.1; d }).collect()
    }

    /// The car is at `p` now. Some: a lap (or run) is over, its time.
    pub fn step(&mut self, p: Vec3, dt: f32) -> Option<f32> {
        let was = self.was.replace(p)?;
        // over which line did it go, the right way round, and when
        let over = |l: &(Vec3, Vec3)| -> Option<f32> {
            let f = |v: Vec3| Vec2::new(v.x, v.z);
            let (a, d, l0, e) = (f(was), f(p) - f(was), f(l.0), f(l.1) - f(l.0));
            let den = d.perp_dot(e);
            if den.abs() < 1e-9 || (was.y - l.0.y).abs() > 6.0 || d.length() > 40.0 {
                return None;
            }
            let (t, u) = ((l0 - a).perp_dot(e) / den, (l0 - a).perp_dot(d) / den);
            // (looking along the way driven, left is on the left)
            let ahead = Vec2::new(e.y, -e.x).dot(d) > 0.0;
            ((0.0..1.0).contains(&t) && (-0.2..1.2).contains(&u) && ahead).then_some(t)
        };
        let hit = self.lines.iter().enumerate().find_map(|(i, l)| over(l).map(|t| (i, t)));
        if let Some(n) = &mut self.now {
            *n += dt;
        }
        for k in 0..self.sectors.len() {
            if let (Some(t), Some(n)) = (over(&self.sectors[k].0), self.now) {
                self.sectors[k].1 = Some(n - dt * (1.0 - t));
            }
        }
        let (i, t) = hit?;
        self.sectors.iter_mut().filter(|_| i == 0).for_each(|s| s.1 = None);
        let end = i == 1 || self.lines.len() == 1;
        let done = self.now.filter(|n| end && *n > 5.0).map(|n| n - dt * (1.0 - t));
        if let Some(d) = done {
            self.last = Some(d);
            self.best = Some(self.best.map_or(d, |b| b.min(d)));
            self.count += 1;
        }
        self.now = if i == 0 { Some(dt * (1.0 - t)) } else { None };
        done
    }
}

impl Core {
    /// The TV camera that has the car at `s` metres along the lap (of `set`).
    pub fn camera_for(&self, s: f32, set: i64) -> Option<&Arc<Object>> {
        self.s.objects.iter().filter(|o| o.kind == "tv_camera" && o.f("set", 1.0) as i64 == set).find(|o| {
            let (a, b) = (o.f("from", 0.0), o.f("to", 0.0));
            if a <= b { (a..b).contains(&s) } else { s >= a || s < b }
        })
    }

    /// A pit lane that leaves the lap at `a` and comes back at `b`, on the
    /// side of the lap `b` lies on, with places, garages and its zone.
    pub fn pits_between(&mut self, a: Vec3, b: Vec3) -> bool {
        let Some((Some(road), l)) = self.lap_line() else {
            self.warn("Draw the lap first: the pit lane leaves it and comes back to it");
            return false;
        };
        let _ = road;
        let (Some(p), Some(q)) = (l.nearest(a), l.nearest(b)) else { return false };
        let (sa, sb) = (l.lerp(p.0, p.1), l.lerp(q.0, q.1));
        if flat(sa.pos, a) > 60.0 || flat(sb.pos, b) > 60.0 {
            self.warn("Click on the lap, or close beside it");
            return false;
        }
        let mut len = sb.s - sa.s;
        if l.closed {
            len = len.rem_euclid(l.len);
        }
        if !(120.0..1200.0).contains(&len) || (l.closed && len > l.len * 0.6) {
            self.warn("The way back has to be 120 m to 1200 m after the way out, in the direction of the lap");
            return false;
        }
        // the side clicked; exactly on the road: the one with room
        let side = if q.2.abs() > 2.0 { q.2.signum() } else if p.2.abs() > 2.0 { p.2.signum() } else if self.room(&l, sa.s, len, 1.0) { 1.0 } else { -1.0 };
        self.lay_pits(&l, sa.s, len, side)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates};
    use super::*;

    #[test]
    fn the_line_is_quicker_than_the_middle_and_stays_on_the_road() {
        let c = templates::make("circuit", project::tmp("line"), "a", "a").unwrap();
        let (_, l) = c.lap_line().unwrap();
        let t0 = std::time::Instant::now();
        let r = line(&l);
        println!("{} points in {:.1?}, {}", r.p.len(), t0.elapsed(), clock(r.time));
        for p in &r.p {
            let (i, u, side) = l.nearest(*p).unwrap();
            assert!(side.abs() < l.lerp(i, u).width * 0.5 - 0.9);
        }
        // it bends less than the middle does at its worst
        let worst = |p: &dyn Fn(usize) -> Vec3, n: usize| (0..n).map(|i| {
            let (a, b, c) = (p(i), p((i + 3) % n), p((i + 6) % n));
            let (u, v) = (b - a, c - b);
            (u.x * v.z - u.z * v.x).atan2(u.x * v.x + u.z * v.z).abs() / u.length().max(0.1)
        }).fold(0.0f32, f32::max);
        let n = r.p.len();
        let mid: Vec<Vec3> = r.at.iter().map(|s| l.at(*s).unwrap().pos).collect();
        let (a, b) = (worst(&|i| r.p[i], n), worst(&|i| mid[i], n));
        assert!(a < b, "{} m and {} m", 1.0 / a, 1.0 / b);
        let m = timed(mid.clone(), r.at.clone(), true).time;
        println!("the middle: {}", clock(m));
        assert!(r.time < m * 0.98, "{} against {m}", r.time);
        assert!((30.0..180.0).contains(&r.time), "{}", r.time);
        // the car goes round and is where the time says
        let (a, _, s, _) = r.car(0.0).unwrap();
        let (b, ..) = r.car(r.time).unwrap();
        assert!(a.distance(b) < 3.0 && s < 5.0);
        let (_, _, s, v) = r.car(r.time * 0.5).unwrap();
        assert!(s > 200.0 && v > 5.0 && (r.when(s) - r.time * 0.5).abs() < 1.0);
        // every place of the lap has its camera
        assert!((0..40).all(|k| c.camera_for(l.len * k as f32 / 40.0, 1).is_some()));
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn laps_are_timed_at_the_line() {
        let mut c = templates::make("empty", project::tmp("laps"), "a", "a").unwrap();
        run_all(&mut c, "road race -200 -100 200 -100 260 0 200 100 -200 100 -260 0 close").unwrap();
        assert!(c.auto_start());
        let (_, l) = c.lap_line().unwrap();
        let mut t = Laps::new(&c);
        assert!(t.any());
        // 50 m/s round, 100 steps a second, from behind the line
        let o = c.s.objects.iter().find(|o| o.kind == "start_line").unwrap().pos;
        let from = l.nearest(o).map(|(i, u, _)| l.lerp(i, u).s).unwrap() - 30.0;
        let mut got = Vec::new();
        for k in 0..(l.len * 2.2 / 0.5) as usize {
            got.extend(t.step(l.at(from + k as f32 * 0.5).unwrap().pos, 0.01));
        }
        assert_eq!(got.len(), 2);
        // (0.2 of a lap past the line: no sector yet or the first; none is
        // longer than the lap)
        assert_eq!(t.splits().len(), 2);
        assert!(t.splits().iter().flatten().all(|s| (0.1..l.len / 50.0).contains(s)), "{:?}", t.splits());
        // half a lap more: both are there, in order
        let on = from + (l.len * 2.2 / 0.5).floor() * 0.5;
        for k in 0..(l.len * 0.65 / 0.5) as usize {
            t.step(l.at(on + k as f32 * 0.5).unwrap().pos, 0.01);
        }
        assert!(t.splits().iter().all(|s| s.is_some_and(|s| s > 0.1)), "{:?}", t.splits());
        assert!(got.iter().all(|g| (g - l.len / 50.0).abs() < 0.05), "{got:?} {}", l.len / 50.0);
        // backwards over it is no lap
        let mut t = Laps::new(&c);
        assert!((0..(l.len * 1.5 / 0.5) as usize).all(|k| t.step(l.at(from + 60.0 - k as f32 * 0.5).unwrap().pos, 0.01).is_none()) && t.now.is_none());
        assert_eq!(clock(62.3456), "1:02.346");
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn a_pit_lane_between_two_clicks() {
        let mut c = templates::make("empty", project::tmp("pits2"), "a", "a").unwrap();
        run_all(&mut c, "road race -300 -100 300 -100 360 0 300 100 -300 100 -360 0 close").unwrap();
        let before = c.s.to_json();
        let at = |c: &Core, x: f32, z: f32| c.world.drop(Vec3::new(x, 50.0, z));
        let (a, b) = (at(&c, -180.0, -100.0), at(&c, 200.0, -112.0));
        assert!(c.pits_between(a, b));
        let n = c.s.objects.iter().filter(|o| o.kind == "pit_spot").count();
        assert!(n >= 8 && c.s.junctions.len() == 2, "{n}");
        assert!(c.s.objects.iter().filter(|o| o.kind == "pit_spot").all(|o| o.pos.z < -110.0), "on the side of the second click");
        assert!(!c.pits_between(b, a), "against the lap");
        run_all(&mut c, "undo").unwrap();
        assert_eq!(c.s.to_json(), before);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
