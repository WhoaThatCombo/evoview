//! The replay's auto director: which car to watch and from which camera,
//! so a replay left running follows the racing.
//!
//! In a race it watches the closest fight - the car with the smallest gap
//! to the one ahead, the front of the field counted more - and otherwise
//! (practice, qualifying) the car nearest another one on track. It stays on
//! a car for a while (DWELL) unless the car stops, and a contender has to
//! beat the current one by a margin. The camera goes round TV (most of the
//! time) and the car's own views; a new car always opens on TV.

use crate::replay::Replay;
use crate::replaytiming::Row;

/// Seconds on a car before another is considered.
const DWELL: f32 = 14.0;
/// Seconds on one car after which it sits out a turn: a long fight still
/// leaves room for the others (it comes back after the next car's dwell).
const STALE: f32 = 45.0;
/// A car slower than this (m/s) is not racing: parked, in the pits, gone.
const MOVING: f32 = 8.0;

/// The camera the director wants.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Shot {
    Tv,
    Chase,
    Onboard,
    Side,
}

pub struct Director {
    next_car: f32,
    next_cam: f32,
    last_t: f32,
    /// when the current car was picked
    since: f32,
    k: usize,
    pub shot: Shot,
}

impl Director {
    pub fn new() -> Director {
        Director { next_car: 0.0, next_cam: 0.0, last_t: 0.0, since: 0.0, k: 0, shot: Shot::Tv }
    }

    /// The car to watch at `t` (Some when it changes): `rows` in running
    /// order (replaytiming), `cur` the car watched now.
    pub fn car(&mut self, rows: &[Row], rep: &Replay, t: f32, cur: Option<usize>, race: bool) -> Option<usize> {
        // a seek (or the loop's wrap, or playing backwards) starts afresh
        if (t - self.last_t).abs() > 2.0 {
            self.next_car = t;
            self.next_cam = t;
            self.since = t;
        }
        self.last_t = t;
        let moving = |c: usize| rep.speed(c, t) > MOVING && rep.sample(c, t).map_or(false, |p| p.pos.length_squared() > 1.0);
        let cur_ok = cur.map_or(false, moving);
        if cur_ok && t < self.next_car {
            return None;
        }
        let pos_w = |p: usize| 1.0 + 3.0 / (p as f32 + 1.0);
        let mut best: Option<(f32, usize)> = None;
        let stale = t - self.since > STALE;
        let mut offer = |score: f32, c: usize| {
            let s = match (Some(c) == cur, stale) {
                (true, false) => score * 1.3,
                (true, true) => 0.0,
                _ => score,
            };
            if best.map_or(true, |b| s > b.0) {
                best = Some((s, c));
            }
        };
        if race {
            for (p, r) in rows.iter().enumerate().skip(1) {
                if r.down > 0 || !moving(r.car) || !moving(rows[p - 1].car) {
                    continue;
                }
                if let Some(iv) = r.interval {
                    offer(pos_w(p) / (iv.max(0.0) + 0.4), r.car);
                }
            }
        } else {
            let at: Vec<(usize, glam::Vec3)> = rows.iter().filter(|r| moving(r.car))
                .filter_map(|r| rep.sample(r.car, t).map(|s| (r.car, s.pos))).collect();
            for (p, &(c, x)) in at.iter().enumerate() {
                let d = at.iter().filter(|o| o.0 != c).map(|o| o.1.distance(x)).fold(f32::INFINITY, f32::min);
                if d.is_finite() {
                    offer(pos_w(p) * 10.0 / (d + 5.0), c);
                }
            }
        }
        // nothing close: the first car in the order that is running
        let pick = best.map(|b| b.1).or_else(|| rows.iter().map(|r| r.car).find(|&c| moving(c)))?;
        self.next_car = t + DWELL;
        if Some(pick) == cur {
            return None;
        }
        self.since = t;
        self.shot = Shot::Tv;
        self.next_cam = t + 9.0;
        Some(pick)
    }

    /// The camera at `t`: TV most of the time, the car's own views between.
    pub fn shot(&mut self, t: f32, has_tv: bool) -> Shot {
        if t >= self.next_cam {
            const WITH_TV: [Shot; 6] = [Shot::Tv, Shot::Onboard, Shot::Tv, Shot::Chase, Shot::Tv, Shot::Side];
            const NO_TV: [Shot; 3] = [Shot::Chase, Shot::Onboard, Shot::Side];
            self.k += 1;
            self.shot = if has_tv { WITH_TV[self.k % WITH_TV.len()] } else { NO_TV[self.k % NO_TV.len()] };
            self.next_cam = t + if self.shot == Shot::Tv { 10.0 } else { 6.0 };
        }
        if !has_tv && self.shot == Shot::Tv {
            self.shot = Shot::Chase;
        }
        self.shot
    }
}
