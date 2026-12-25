//! Car-to-car contact online: the other players' cars are obstacles for
//! ours, in every drive mode (the simple model, the rig car, its ODE modes:
//! all take the push through TrackDrive::nudge).
//!
//! - Each client resolves only its own car. The others are boxes from their
//!   model's wheel centres (TrackDrive::footprint, as race.rs's AI contacts)
//!   placed where they are NOW - their newest state carried on to the
//!   present (Mp::obstacles), not where they are drawn, 35-350 ms back.
//! - A contact: our share of the push-out (by mass) and a rigid-body impulse
//!   at the contact point (restitution 0.15, friction 0.3), so a hit off the
//!   centre turns the car. Every change is clamped: no launches.
//! - evonet: the impulse on the other car goes to its owner (a Hit through
//!   the server), who applies it unless it saw the contact itself; until the
//!   other car's own states show its answer, we carry the change we gave it
//!   (`Peer::corr`), so we do not hit it again on its old path.
//! - Ghosts (no contact): a car silent for 0.5 s (lagging), both cars in
//!   the pit lane (one alone: the pit exit's merge still touches), a car more than 2 m above or below, a state that is not
//!   finite or not believable, and a car found already deep inside ours (a
//!   shared pit box, a reset onto us) until the two are apart.
//!
//! EVOVIEW_MP_COLLIDE=0 turns it off; EVOVIEW_MP_COLLIDE_PITS=1 keeps
//! contacts in the pit lane; EVOVIEW_MP_COLLIDE_LOG=1 logs every contact.

use crate::mp::evonet::Hit;
use crate::mp::{Mp, Obstacle};
use crate::trackdrive::TrackDrive;
use glam::Vec3;
use std::collections::HashMap;

/// restitution and sliding friction (as race.rs's AI contacts)
const E: f32 = 0.15;
const MU: f32 = 0.3;
/// the most one contact changes a car's speed (m/s) and turn rate (rad/s)
const MAX_DV: f32 = 10.0;
const MAX_DR: f32 = 1.5;
/// the most a car is pushed out in one frame (m)
const MAX_PUSH: f32 = 0.25;
/// no packet for this long: a ghost (s)
const LAG_GHOST: f32 = 0.5;
/// hits to one car at most this often (s); the impulses in between add up
const HIT_GAP: f64 = 1.0 / 30.0;
/// a hit is not applied when we saw a contact with its sender this recently (s)
const OWN_WINDOW: f64 = 0.3;

/// A car for the contact maths: its footprint on the ground plane.
#[derive(Clone, Copy, Debug)]
pub struct Body {
    /// the origin (y only for the height check)
    pub pos: Vec3,
    /// evoview's yaw: forward = (sin, 0, cos)
    pub yaw: f32,
    /// horizontal velocity, m/s
    pub vel: Vec3,
    /// rad/s about +Y
    pub yaw_rate: f32,
    pub mass: f32,
    /// yaw inertia, kg m^2
    pub iz: f32,
    /// half width, front and rear extent along forward (rear negative), m
    pub fp: (f32, f32, f32),
}

/// A footprint box: centre, forward and left axes, half length and width.
#[derive(Clone, Copy, Debug)]
pub struct Obb {
    pub c: Vec3,
    pub f: Vec3,
    pub l: Vec3,
    pub hl: f32,
    pub hw: f32,
}

/// Yaw inertia of a car of mass `m` and wheelbase `wb` (race.rs's estimate).
pub fn iz(m: f32, wb: f32) -> f32 {
    m * wb * wb * 0.28
}

impl Body {
    pub fn of(td: &TrackDrive) -> Body {
        Body { pos: td.pos, yaw: td.yaw, vel: td.vel(), yaw_rate: td.yaw_rate(), mass: td.mass_kg(),
               iz: iz(td.mass_kg(), td.a + td.b), fp: td.footprint() }
    }

    pub fn fwd(&self) -> Vec3 {
        Vec3::new(self.yaw.sin(), 0.0, self.yaw.cos())
    }

    pub fn left(&self) -> Vec3 {
        Vec3::new(self.yaw.cos(), 0.0, -self.yaw.sin())
    }

    /// Its box, grown by `grow` m all round.
    pub fn obb(&self, grow: f32) -> Obb {
        let (hw, zf, zr) = self.fp;
        let f = self.fwd();
        Obb { c: self.pos + f * (zf + zr) * 0.5, f, l: self.left(), hl: (zf - zr) * 0.5 + grow, hw: hw + grow }
    }

    /// The velocity of the body's point `p`.
    fn point_vel(&self, p: Vec3) -> Vec3 {
        let r = p - self.pos;
        self.vel + Vec3::new(self.yaw_rate * r.z, 0.0, -self.yaw_rate * r.x)
    }
}

/// Two boxes on the ground plane (SAT): the normal from a to b, the depth
/// along it, and a contact point (at height `y`). None: apart.
pub fn sat(a: &Obb, b: &Obb, y: f32) -> Option<(Vec3, f32, Vec3)> {
    let d = Vec3::new(b.c.x - a.c.x, 0.0, b.c.z - a.c.z);
    let mut best = (f32::MAX, Vec3::X);
    for ax in [a.f, a.l, b.f, b.l] {
        let ra = a.hl * a.f.dot(ax).abs() + a.hw * a.l.dot(ax).abs();
        let rb = b.hl * b.f.dot(ax).abs() + b.hw * b.l.dot(ax).abs();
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
    // the contact: a's surface along the normal, toward b
    let ra = a.hl * a.f.dot(n).abs() + a.hw * a.l.dot(n).abs();
    Some((n, best.0, Vec3::new(a.c.x, y, a.c.z) + n * (ra - best.0 * 0.5)))
}

/// One contact between a and b.
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    /// a to b
    #[cfg_attr(not(test), allow(dead_code))] // the tests read it
    pub n: Vec3,
    pub depth: f32,
    pub cp: Vec3,
    /// closing speed along n at the contact point (> 0 closing), m/s
    pub closing: f32,
    /// the impulse on b, N s (a takes minus it); zero when separating
    pub imp: Vec3,
    /// a's share of the push-out (b's is the rest, along +n)
    pub push_a: Vec3,
    pub dv_a: Vec3,
    pub dr_a: f32,
    pub dv_b: Vec3,
    pub dr_b: f32,
}

impl Obb {
    fn corners(&self) -> [Vec3; 4] {
        let (f, l) = (self.f * self.hl, self.l * self.hw);
        [self.c + f + l, self.c + f - l, self.c - f + l, self.c - f - l]
    }

    fn holds(&self, p: Vec3) -> bool {
        let d = p - self.c;
        d.dot(self.f).abs() <= self.hl && d.dot(self.l).abs() <= self.hw
    }
}

/// Where two overlapping boxes touch: the corners of each inside the other,
/// averaged (sat's point lies on a's centre line, which took the turn out
/// of an offset hit); sat's point when no corner is inside (edges across).
fn touch_point(a: &Obb, b: &Obb, fallback: Vec3) -> Vec3 {
    let (mut sum, mut n) = (Vec3::ZERO, 0.0);
    for p in a.corners().into_iter().filter(|p| b.holds(*p)).chain(b.corners().into_iter().filter(|p| a.holds(*p))) {
        sum += p;
        n += 1.0;
    }
    if n > 0.0 { Vec3::new(sum.x / n, fallback.y, sum.z / n) } else { fallback }
}

fn cross_y(r: Vec3, d: Vec3) -> f32 {
    r.z * d.x - r.x * d.z
}

fn clamp_len(v: Vec3, m: f32) -> Vec3 {
    if v.length() > m { v * (m / v.length()) } else { v }
}

/// a against b: push-out and a rigid-body impulse at the contact point
/// (both cars free, each with its yaw inertia), each car's change clamped.
pub fn resolve(a: &Body, b: &Body) -> Option<Contact> {
    let (oa, ob) = (a.obb(0.0), b.obb(0.0));
    let (n, depth, cp) = sat(&oa, &ob, a.pos.y)?;
    let cp = touch_point(&oa, &ob, cp);
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    let (ra, rb) = (flat(cp - a.pos), flat(cp - b.pos));
    let rel = b.point_vel(cp) - a.point_vel(cp);
    let vn = rel.dot(n);
    // the effective inverse mass along d at the contact point
    let k = |d: Vec3| 1.0 / a.mass + 1.0 / b.mass + cross_y(ra, d).powi(2) / a.iz + cross_y(rb, d).powi(2) / b.iz;
    let mut imp = Vec3::ZERO;
    if vn < 0.0 {
        let jn = -(1.0 + E) * vn / k(n);
        // friction against the sliding: b's tangential speed relative to a
        let vt = rel - n * vn;
        let t = vt.normalize_or_zero();
        let jt = (MU * jn).min(vt.length() / k(t).max(1e-6));
        imp = n * jn - t * jt;
    }
    let wa = b.mass / (a.mass + b.mass);
    Some(Contact {
        n,
        depth,
        cp,
        closing: -vn,
        imp,
        push_a: -n * depth * wa,
        dv_a: clamp_len(-imp / a.mass, MAX_DV),
        dr_a: (cross_y(ra, -imp) / a.iz).clamp(-MAX_DR, MAX_DR),
        dv_b: clamp_len(imp / b.mass, MAX_DV),
        dr_b: (cross_y(rb, imp) / b.iz).clamp(-MAX_DR, MAX_DR),
    })
}

/// What another player's hit does to our car (`me`): (dv, dr), or None for a
/// hit not to believe - not finite, from somewhere other than beside us,
/// or more than a car's worth of impulse. `sender` is where we have the
/// hitting car now.
pub fn hit_effect(me: &Body, sender: Option<&Body>, h: &Hit) -> Option<(Vec3, f32)> {
    if !(h.imp.is_finite() && h.cp.is_finite() && h.mass.is_finite()) || !(300.0..=5000.0).contains(&h.mass) {
        return None;
    }
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    // the point on (or near) our car, the sender near us too
    if flat(h.cp - me.pos).length() > 6.0 || (h.cp.y - me.pos.y).abs() > 3.0 {
        return None;
    }
    if sender.map_or(true, |s| flat(s.pos - me.pos).length() > 12.0) {
        return None;
    }
    let imp = flat(h.imp);
    // more than the two cars could trade at 60 m/s closing
    if imp.length() > 60.0 * me.mass.min(h.mass) * 1.2 {
        return None;
    }
    let r = flat(h.cp - me.pos);
    Some((clamp_len(imp / me.mass, MAX_DV), (cross_y(r, imp) / me.iz).clamp(-MAX_DR, MAX_DR)))
}

/// Why a car is a ghost (no contacts).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Ghost {
    /// found inside ours: until apart
    Overlap,
}

#[derive(Default)]
struct Peer {
    ghost: Option<Ghost>,
    /// seconds the ghost has been clear of us
    clear: f32,
    /// overlapping us last frame
    touching: bool,
    /// when (our seconds) we last resolved a contact with it ourselves
    own: Option<f64>,
    /// the changes we gave it that its states do not show yet, one per
    /// contact frame or hit (a long shove is many)
    corr: Vec<Corr>,
    /// impulse for it not yet sent: sum, last point, and when we last sent
    out: (Vec3, Vec3, f64),
    /// where we have it now (hit checks), and whether that is in the pit lane
    body: Option<Body>,
    pits: bool,
    seen: f64,
    /// log: an episode's start (our seconds), speed before, closing speed
    episode: Option<(f64, f32, f32)>,
}

/// A change given to another car: position and velocity offsets, turn
/// rate; kept until its states are stamped past `until` (its clock) or our
/// clock passes `wall`.
#[derive(Clone, Copy, Default)]
struct Corr {
    dp: Vec3,
    dv: Vec3,
    dr: f32,
    until: f64,
    wall: f64,
}

#[derive(Default, Debug, Clone, Copy)]
pub struct Stats {
    pub contacts: u32,
    pub hits_sent: u32,
    pub hits_applied: u32,
    pub hits_ignored: u32,
    pub ghosted: u32,
}

/// The local car against the others, frame by frame (render.rs; the
/// headless `test_run`).
pub struct Collider {
    pub on: bool,
    pits: bool,
    log: bool,
    near_log: bool,
    /// our seconds
    t: f64,
    peers: HashMap<u16, Peer>,
    pub stats: Stats,
    /// 0..1: a contact's strength this frame, fading (the pad's rumble)
    pub jolt: f32,
}

impl Default for Collider {
    fn default() -> Self {
        Self::new()
    }
}

impl Collider {
    pub fn new() -> Collider {
        let env = |k: &str| crate::envc::var(k).ok();
        Collider {
            on: env("EVOVIEW_MP_COLLIDE").map_or(true, |v| v != "0"),
            pits: env("EVOVIEW_MP_COLLIDE_PITS").map_or(false, |v| v == "1"),
            log: env("EVOVIEW_MP_COLLIDE_LOG").map_or(false, |v| v != "0"),
            near_log: env("EVOVIEW_MP_COLLIDE_LOG").map_or(false, |v| v == "2"),
            t: 0.0,
            peers: HashMap::new(),
            stats: Stats::default(),
            jolt: 0.0,
        }
    }

    /// One frame, after our car has stepped and `m.placed()` has handed out
    /// the opponent indices: hits from the others, then our car pushed out
    /// of each, the hits for them sent. `others[k]`: the car drawn at index
    /// k (its footprint and mass); `lane`: the track's pit lane.
    pub fn frame(&mut self, m: &Mp, me: &mut TrackDrive, others: &[&TrackDrive], lane: Option<&crate::pits::PitLane>, dt: f32) {
        self.jolt = (self.jolt - dt * 4.0).max(0.0);
        if !self.on {
            return;
        }
        self.t += dt as f64;
        let obs = m.obstacles();
        let in_pits = |p: Vec3| !self.pits && lane.map_or(false, |l| l.in_lane(p));
        let me_pits = in_pits(me.pos);
        let my_mass = me.mass_kg();
        let mut seen: Vec<u16> = Vec::new();
        // EVOVIEW_MP_COLLIDE_LOG=2: where we are, every second
        if self.near_log && (self.t - dt as f64).floor() != self.t.floor() {
            let near = obs.iter().flatten().map(|o| (o.id, o.state.pos.distance(me.pos))).min_by(|a, b| a.1.total_cmp(&b.1));
            println!("MPPOS t {:7.2}  us ({:.1}, {:.1}, {:.1}) {:.1} km/h; nearest {near:?}", self.t, me.pos.x, me.pos.y, me.pos.z, me.vel().length() * 3.6);
        }
        for (k, o) in obs.iter().enumerate() {
            let Some(o) = o else { continue };
            let other = others.get(k);
            let ghost_pits = in_pits(o.state.pos);
            let p = self.peers.entry(o.id).or_insert_with(|| Peer { ghost: Some(Ghost::Overlap), ..Default::default() });
            seen.push(o.id);
            p.seen = self.t;
            p.pits = ghost_pits;
            // the changes we gave it, until they show in its own states
            let t = self.t;
            p.corr.retain(|c| o.stamp < c.until && t <= c.wall);
            for c in p.corr.iter_mut() {
                c.dp += c.dv * dt;
            }
            let Some(mut b) = body_of(o, other.copied()) else {
                p.body = None;
                p.touching = false;
                continue;
            };
            for c in &p.corr {
                b.pos += c.dp;
                b.vel += c.dv;
                b.yaw_rate += c.dr;
            }
            b.yaw_rate = b.yaw_rate.clamp(-6.0, 6.0);
            p.body = Some(b);
            let mine = Body::of(me);
            // EVOVIEW_MP_COLLIDE_LOG=2: both boxes whenever it is near
            if self.near_log && mine.pos.distance(b.pos) < 7.0 {
                println!("MPNEAR t {:7.2}  us ({:.2}, {:.2}, {:.2}) yaw {:.3} fp {:?}; #{} ({:.2}, {:.2}, {:.2}) yaw {:.3} fp {:?} silent {:.2} ghost {:?} pits {me_pits}/{ghost_pits}",
                         self.t, mine.pos.x, mine.pos.y, mine.pos.z, mine.yaw, mine.fp, o.id, b.pos.x, b.pos.y, b.pos.z, b.yaw, b.fp, o.silent, p.ghost);
            }
            // ghosts: lagging, the pit lane, another level
            if o.silent > LAG_GHOST || (me_pits && ghost_pits) || (b.pos.y - (mine.pos.y + 0.4)).abs() > 2.0 {
                // back in play only once clear of us (a lagging car caught
                // up inside ours)
                if p.ghost.is_none() && (p.touching || sat(&mine.obb(0.3), &b.obb(0.3), 0.0).is_some()) {
                    p.ghost = Some(Ghost::Overlap);
                }
                p.touching = false;
                continue;
            }
            // we were just put back: a ghost to every car until the hold is
            // out and none overlaps us (carreset::ResetGhost)
            if me.reset_ghost.on() {
                if sat(&mine.obb(0.0), &b.obb(0.0), 0.0).is_some() {
                    me.reset_ghost.overlapping();
                }
                p.touching = false;
                continue;
            }
            if p.ghost.is_some() {
                if sat(&mine.obb(0.3), &b.obb(0.3), 0.0).is_some() {
                    p.clear = 0.0;
                } else {
                    p.clear += dt;
                    if p.clear > 0.3 {
                        p.ghost = None;
                        if self.log {
                            println!("MPCOLLIDE t {:7.2}  #{} solid again", self.t, o.id);
                        }
                    }
                }
                continue;
            }
            let Some(c) = resolve(&mine, &b) else {
                if p.touching {
                    p.touching = false;
                }
                if let Some((t0, v0, closing)) = p.episode.take() {
                    if self.log {
                        println!("MPCOLLIDE t {:7.2}  #{} apart after {:.2} s: {:.1} -> {:.1} km/h (closing was {:.1} km/h)",
                                 self.t, o.id, self.t - t0, v0 * 3.6, me.vel().length() * 3.6, closing * 3.6);
                    }
                }
                continue;
            };
            // deep inside at first touch: not a hit (a shared pit box, a
            // reset, a jump in its states) - a ghost until apart
            if !p.touching && c.depth > (c.closing.max(0.0) * dt * 2.0 + 0.3).max(0.5) {
                p.ghost = Some(Ghost::Overlap);
                p.clear = 0.0;
                self.stats.ghosted += 1;
                if self.log {
                    println!("MPCOLLIDE t {:7.2}  #{} found {:.2} m inside: ghosted until apart", self.t, o.id, c.depth);
                }
                continue;
            }
            let first = !p.touching;
            p.touching = true;
            p.own = Some(self.t);
            if first {
                self.stats.contacts += 1;
                p.episode = Some((self.t, mine.vel.length(), c.closing));
                if self.log {
                    println!("MPCOLLIDE t {:7.2}  #{} contact: closing {:.1} km/h, {:.2} m deep, us {:.1} km/h, it {:.1} km/h, dv {:.2} m/s dr {:+.2} rad/s",
                             self.t, o.id, c.closing * 3.6, c.depth, mine.vel.length() * 3.6, b.vel.length() * 3.6, c.dv_a.length(), c.dr_a);
                }
            }
            me.nudge(clamp_len(c.push_a, MAX_PUSH), c.dv_a, c.dr_a);
            if c.imp != Vec3::ZERO {
                // our damage from the contact we saw (src/damage.rs)
                me.impact(c.cp, -c.imp, c.closing * 3.6);
                self.jolt = self.jolt.max((c.closing / 8.0).clamp(0.0, 1.0));
                // what we gave it, carried until it shows (its answer: its own
                // contact at once, or our hit a trip later)
                add_corr(&mut p.corr, Corr { dp: Vec3::ZERO, dv: c.dv_b, dr: c.dr_b, until: o.now + 0.15, wall: self.t + 0.5 });
                p.out.0 += c.imp;
                p.out.1 = c.cp;
            }
        }
        // hits out: summed per car, at most every HIT_GAP
        let now_s = m.server_now();
        for (id, p) in self.peers.iter_mut() {
            if p.out.0 != Vec3::ZERO && self.t - p.out.2 >= HIT_GAP {
                if let Some(t) = now_s {
                    m.send_hit(Hit { from: 0, to: *id, t, imp: p.out.0, cp: p.out.1, mass: my_mass });
                    self.stats.hits_sent += 1;
                }
                p.out = (Vec3::ZERO, p.out.1, self.t);
            }
        }
        // hits in
        let hits = m.take_hits();
        if !hits.is_empty() {
            let mine = Body::of(me);
            for h in hits {
                let p = self.peers.get_mut(&h.from);
                let stale = now_s.map_or(true, |n| (n - h.t).abs() > 1.0);
                // we saw this contact ourselves: our own push stands
                let own = p.as_ref().and_then(|p| p.own).map_or(false, |t| self.t - t < OWN_WINDOW);
                let ghost = me.reset_ghost.on() || p.as_ref().map_or(true, |p| p.ghost.is_some() || (me_pits && p.pits));
                let eff = (!stale && !own && !ghost).then(|| hit_effect(&mine, p.as_ref().and_then(|p| p.body.as_ref()), &h)).flatten();
                match (eff, p) {
                    (Some((dv, dr)), Some(p)) => {
                        me.nudge(Vec3::ZERO, dv, dr);
                        // its hit as damage: the closing speed from our share
                        // of the impulse (dv = 1.1 x closing x its mass / both)
                        let share = h.mass / (h.mass + mine.mass).max(1.0);
                        me.impact(h.cp, dv, dv.length() * 3.6 / (1.1 * share).max(0.1));
                        self.stats.hits_applied += 1;
                        self.jolt = self.jolt.max((dv.length() / 4.0).clamp(0.0, 1.0));
                        // its side of it, until its states show it
                        add_corr(&mut p.corr, Corr { dp: Vec3::ZERO, dv: clamp_len(-h.imp / h.mass, MAX_DV), dr: 0.0,
                                                     until: h.t + 0.15, wall: self.t + 0.5 });
                        if self.log {
                            println!("MPCOLLIDE t {:7.2}  hit from #{}: dv {:.2} m/s dr {:+.2} rad/s", self.t, h.from, dv.length(), dr);
                        }
                    }
                    _ => {
                        self.stats.hits_ignored += 1;
                        if self.log {
                            println!("MPCOLLIDE t {:7.2}  hit from #{} ignored ({})", self.t, h.from,
                                     if own { "seen here too" } else if stale { "stale" } else if ghost { "ghost" } else { "implausible" });
                        }
                    }
                }
            }
        }
        // cars gone for 5 s are forgotten (a rejoin starts as a ghost)
        let t = self.t;
        self.peers.retain(|id, p| seen.contains(id) || t - p.seen < 5.0);
    }
}

fn add_corr(v: &mut Vec<Corr>, c: Corr) {
    if v.len() >= 120 {
        v.remove(0);
    }
    v.push(c);
}

/// The point `d` m along a closed line from its first point, and the
/// direction there.
pub fn along(line: &[Vec3], d: f32) -> (Vec3, Vec3) {
    let n = line.len();
    let len: f32 = (0..n).map(|i| line[i].distance(line[(i + 1) % n])).sum();
    let mut d = d.rem_euclid(len.max(1e-3));
    for i in 0..n {
        let (a, b) = (line[i], line[(i + 1) % n]);
        let s = a.distance(b);
        if d <= s || i == n - 1 {
            return (a.lerp(b, (d / s.max(1e-3)).clamp(0.0, 1.0)), (b - a).normalize_or_zero());
        }
        d -= s;
    }
    (line[0], Vec3::Z)
}

/// `--drive-test SECS` online (EVOVIEW_MP): our car on the racing-line
/// driver, in real time at 60 Hz (the others move in real time), sending
/// its state and colliding with the others as the frame loop does - no
/// window. EVOVIEW_MP_TEST_AT=m: start on the racing line m metres from its
/// start (else where the server put us); EVOVIEW_MP_TEST_VCAP=km/h: a speed
/// cap (0: stand still, braked). Logs contacts, the speed every 0.5 s and
/// the largest per-frame speed change, turn rate and climb.
pub fn test_run(m: &Mp, race: &mut crate::race::Race, td: &mut TrackDrive, mut drv: crate::trackdrive::LineDriver, secs: f32,
                lane: Option<&crate::pits::PitLane>) {
    let env = |k: &str| crate::envc::var(k).ok().and_then(|v| v.parse::<f32>().ok());
    if let Some(at) = env("EVOVIEW_MP_TEST_AT") {
        let (p, d) = along(&drv.line, at);
        if td.place_from(p, d.x.atan2(d.z), 3.0) {
            println!("mptest: on the line {at:.0} m in at ({:.1}, {:.1})", td.pos.x, td.pos.z);
        }
    }
    let vcap = env("EVOVIEW_MP_TEST_VCAP");
    if let Some(v) = vcap {
        drv.vcap = v / 3.6;
    }
    drv.snap(td.pos);
    let mut coll = Collider::new();
    coll.log = true;
    let dt = 1.0 / 60.0f32;
    let start = std::time::Instant::now();
    let (mut t, mut next) = (0.0f32, 0.0f32);
    let (mut dv_max, mut dr_max, mut vy_max) = (0.0f32, 0.0f32, 0.0f32);
    let mut prev = (td.vel(), td.yaw_rate(), td.pos.y);
    while t < secs {
        if let Some(e) = m.lost() {
            eprintln!("mptest: {e}");
            break;
        }
        let mut c = drv.controls(td, dt);
        if vcap == Some(0.0) {
            c = crate::trackdrive::Controls { brake: 1.0, handbrake: true, auto_box: true, ..Default::default() };
        }
        td.step(&c, dt);
        m.set_me(td.net_state());
        let placed = m.placed();
        for (k, a) in race.ai.iter_mut().enumerate() {
            match placed.get(k).copied().flatten() {
                Some(x) => a.td.set_net(&x.state, x.at.elapsed().as_secs_f32(), dt),
                None => a.td.pos = Vec3::new(0.0, -5000.0, 0.0),
            }
        }
        let others: Vec<&TrackDrive> = race.ai.iter().map(|a| &a.td).collect();
        coll.frame(m, td, &others, lane, dt);
        // what a frame did to us: speed, turn rate, climb
        let (v, r, y) = (td.vel(), td.yaw_rate(), td.pos.y);
        dv_max = dv_max.max((v - prev.0).length());
        dr_max = dr_max.max((r - prev.1).abs());
        vy_max = vy_max.max((y - prev.2) / dt);
        prev = (v, r, y);
        if t >= next {
            next += 0.5;
            let near = m.obstacles().iter().flatten().map(|o| {
                let b = body_of(o, None).map_or(o.state.pos, |b| b.pos);
                (o.id, Vec3::new(b.x - td.pos.x, 0.0, b.z - td.pos.z).length(), o.state.vel.length())
            }).min_by(|a, b| a.1.total_cmp(&b.1));
            println!("mptest t {t:5.1}: {:5.1} km/h turn {:+.2} rad/s at ({:.1}, {:.1}){}", v.length() * 3.6, r, td.pos.x, td.pos.z,
                     near.map_or(String::new(), |(id, d, s)| format!("; #{id} {d:.1} m away at {:.1} km/h", s * 3.6)));
        }
        t += dt;
        let ahead = std::time::Duration::from_secs_f32(t) .saturating_sub(start.elapsed());
        std::thread::sleep(ahead);
    }
    println!("mptest: {:?}; largest change in one frame: speed {dv_max:.2} m/s, turn rate {dr_max:.2} rad/s, climb {vy_max:.2} m/s",
             coll.stats);
}

/// A remote car as a Body: its state now, the footprint and mass of the
/// car drawn for it (a mid-size car's without). None: not believable.
fn body_of(o: &Obstacle, td: Option<&TrackDrive>) -> Option<Body> {
    let s = &o.state;
    if !(s.pos.is_finite() && s.vel.is_finite() && s.ypr.is_finite() && o.yaw_rate.is_finite())
        || s.vel.length() > 120.0 || s.pos.abs().max_element() > 1e5 {
        return None;
    }
    let (mass, wb, fp) = td.map_or((1300.0, 2.6, (0.95, 2.3, -2.2)), |td| (td.mass_kg(), td.a + td.b, td.footprint()));
    Some(Body { pos: s.pos, yaw: -s.ypr.x, vel: Vec3::new(s.vel.x, 0.0, s.vel.z), yaw_rate: o.yaw_rate, mass,
                iz: iz(mass, wb), fp })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(x: f32, z: f32, yaw: f32, v: Vec3) -> Body {
        Body { pos: Vec3::new(x, 0.0, z), yaw, vel: v, yaw_rate: 0.0, mass: 1300.0, iz: iz(1300.0, 2.6), fp: (0.95, 2.3, -2.2) }
    }

    /// apply a contact's changes to both, as each client would to its own car
    fn after(a: &Body, b: &Body, c: &Contact) -> (Body, Body) {
        let (mut a2, mut b2) = (*a, *b);
        a2.vel += c.dv_a;
        a2.yaw_rate += c.dr_a;
        b2.vel += c.dv_b;
        b2.yaw_rate += c.dr_b;
        (a2, b2)
    }

    #[test]
    fn boxes_overlap_and_part() {
        let a = car(0.0, 0.0, 0.0, Vec3::ZERO);
        // nose to tail, 0.2 m into each other: a's front at 2.3, b's rear at 2.1
        let b = car(0.0, 4.3, 0.0, Vec3::ZERO);
        let (n, d, cp) = sat(&a.obb(0.0), &b.obb(0.0), 0.0).unwrap();
        assert!((n - Vec3::Z).length() < 1e-5, "{n}");
        assert!((d - 0.2).abs() < 1e-4, "{d}");
        assert!((cp.z - 2.2).abs() < 1e-4, "{cp}");
        // side by side with 0.1 m between: apart
        assert!(sat(&a.obb(0.0), &car(2.0, 0.0, 0.0, Vec3::ZERO).obb(0.0), 0.0).is_none());
        // turned 90 degrees, its side across our nose
        let c = car(0.0, 3.0, std::f32::consts::FRAC_PI_2, Vec3::ZERO);
        let (n, d, _) = sat(&a.obb(0.0), &c.obb(0.0), 0.0).unwrap();
        assert!((n - Vec3::Z).length() < 1e-5 && (d - 0.25).abs() < 1e-3, "{n} {d}");
    }

    #[test]
    fn impulse_conserves_momentum() {
        // a rear-ends b at 10 m/s closing, a little to one side
        let a = car(0.0, 0.0, 0.0, Vec3::new(0.0, 0.0, 30.0));
        let mut b = car(0.4, 4.4, 0.0, Vec3::new(0.0, 0.0, 20.0));
        b.mass = 1600.0;
        b.iz = iz(1600.0, 2.8);
        let c = resolve(&a, &b).unwrap();
        assert!(c.closing > 9.9 && c.closing < 10.1, "{}", c.closing);
        let (a2, b2) = after(&a, &b, &c);
        let p0 = a.vel * a.mass + b.vel * b.mass;
        let p1 = a2.vel * a2.mass + b2.vel * b2.mass;
        assert!((p0 - p1).length() < 1e-2 * p0.length(), "{p0} {p1}");
        // closing becomes parting, at about the restitution
        let vn = (b2.vel - a2.vel).dot(c.n);
        assert!(vn > 0.0 && vn < 10.0 * E * 1.5, "{vn}");
        // the hit off b's centre line turns both
        assert!(c.dr_a.abs() > 0.01 && c.dr_b.abs() > 0.01, "{} {}", c.dr_a, c.dr_b);
        // angular momentum about the contact point is kept too
        let l = |x: &Body| x.iz * x.yaw_rate + x.mass * cross_y(x.pos - c.cp, x.vel);
        let (l0, l1) = (l(&a) + l(&b), l(&a2) + l(&b2));
        assert!((l0 - l1).abs() < 1e-4 * l(&a).abs().max(1.0), "{l0} {l1}");
    }

    #[test]
    fn separating_cars_only_push() {
        let a = car(0.0, 0.0, 0.0, Vec3::new(0.0, 0.0, 10.0));
        let b = car(0.0, 4.3, 0.0, Vec3::new(0.0, 0.0, 15.0));
        let c = resolve(&a, &b).unwrap();
        assert_eq!(c.imp, Vec3::ZERO);
        assert!(c.push_a.z < 0.0 && (c.push_a.length() - 0.1).abs() < 1e-3);
    }

    #[test]
    fn no_launch_on_a_huge_hit() {
        // 80 m/s head on, deep: every change stays clamped and flat
        let a = car(0.0, 0.0, 0.0, Vec3::new(0.0, 0.0, 40.0));
        let b = car(0.3, 3.5, std::f32::consts::PI, Vec3::new(0.0, 0.0, -40.0));
        let c = resolve(&a, &b).unwrap();
        assert!(c.dv_a.length() <= MAX_DV + 1e-3 && c.dv_b.length() <= MAX_DV + 1e-3);
        assert!(c.dr_a.abs() <= MAX_DR && c.dr_b.abs() <= MAX_DR);
        assert_eq!(c.dv_a.y, 0.0);
        assert_eq!(c.imp.y, 0.0);
    }

    #[test]
    fn a_tap_on_the_rear_corner_spins() {
        // our front right corner (+X is left) into its rear left corner at
        // 4 m/s: the touch between the two corners, and both cars turn right
        // (- turn rate): its left side pushed on, our right side held back
        let a = car(0.0, 0.0, 0.0, Vec3::new(0.0, 0.0, 24.0));
        let b = car(-1.5, 4.4, 0.0, Vec3::new(0.0, 0.0, 20.0));
        let c = resolve(&a, &b).unwrap();
        assert!((c.cp.x + 0.75).abs() < 1e-3 && (c.cp.z - 2.25).abs() < 1e-3, "{}", c.cp);
        assert!(c.dr_b < -0.05 && c.dr_a < -0.05, "{} {}", c.dr_a, c.dr_b);
        assert!(c.dv_b.z > 0.0 && c.dv_a.z < 0.0);
    }

    #[test]
    fn hit_checks() {
        let me = car(0.0, 0.0, 0.0, Vec3::ZERO);
        let them = car(0.0, -4.5, 0.0, Vec3::new(0.0, 0.0, 5.0));
        let h = Hit { from: 2, to: 1, t: 10.0, imp: Vec3::new(0.0, 0.0, 3000.0), cp: Vec3::new(0.0, 0.0, -2.2), mass: 1300.0 };
        let (dv, dr) = hit_effect(&me, Some(&them), &h).unwrap();
        assert!((dv.z - 3000.0 / 1300.0).abs() < 1e-4 && dr.abs() < 1e-4);
        // from a car we do not have near us, at a point far away, absurd, NaN
        assert!(hit_effect(&me, None, &h).is_none());
        assert!(hit_effect(&me, Some(&car(0.0, -40.0, 0.0, Vec3::ZERO)), &h).is_none());
        assert!(hit_effect(&me, Some(&them), &Hit { cp: Vec3::new(30.0, 0.0, 0.0), ..h }).is_none());
        assert!(hit_effect(&me, Some(&them), &Hit { imp: Vec3::new(0.0, 0.0, 1e7), ..h }).is_none());
        assert!(hit_effect(&me, Some(&them), &Hit { imp: Vec3::NAN, ..h }).is_none());
        assert!(hit_effect(&me, Some(&them), &Hit { mass: 50.0, ..h }).is_none());
        // a big one is clamped
        let (dv, _) = hit_effect(&me, Some(&them), &Hit { imp: Vec3::new(0.0, 0.0, 60000.0), ..h }).unwrap();
        assert!(dv.length() <= MAX_DV + 1e-3);
    }
}
