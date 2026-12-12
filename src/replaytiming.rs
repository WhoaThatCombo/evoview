//! Lap timing for a replay: every car's laps, its distance round the track
//! over time, and from those the running order, gaps and the lap clock at
//! any playhead.
//!
//! The replay records no timing, only motion, so each car's stream is run
//! through the same lap timer as the track drive (laps.rs: the finish line
//! is the centre spline's first point, S1 / S2 thirds of it) once, on a
//! worker, at 10 Hz. Track limits are not judged (the timer would need the
//! ground under each wheel): every lap counts.
//!
//! Distance round the track is unwrapped from the projection on the centre
//! spline (a car on the grid behind the line starts just below 0), so the
//! running order of a race is simply who is furthest. Practice and
//! qualifying go by best lap, like the game's board.

use crate::laps::{Lap, Timer, TimingTrack};
use crate::replay::Replay;

/// Seconds between timer steps / distance samples.
const STEP: f32 = 0.1;

pub struct CarLaps {
    /// each finished lap and the replay time it ended
    pub ends: Vec<(f32, Lap)>,
    /// distance round the track (m, unwrapped) every STEP from t = 0; NaN
    /// where the car is not on the track (not yet joined, gone)
    pub dist: Vec<f32>,
}

pub struct ReplayTiming {
    pub len: f32,
    pub cars: Vec<CarLaps>,
    /// a race: the order is who is furthest round (else the best lap)
    pub race: bool,
}

/// One car's row at a playhead.
#[derive(Clone, Debug)]
pub struct Row {
    pub car: usize,
    /// laps finished by now
    pub laps: u32,
    pub last: Option<f32>,
    pub best: Option<f32>,
    /// the lap being driven: seconds since the last line crossing
    pub running: Option<f32>,
    /// race: seconds behind the leader / the car ahead; else best-lap gap
    pub gap: Option<f32>,
    pub interval: Option<f32>,
    /// laps down on the leader (race)
    pub down: u32,
    pub dist: f32,
}

impl ReplayTiming {
    pub fn compute(rep: &Replay, pkg: &std::path::Path) -> Option<ReplayTiming> {
        let track = rep.track.as_deref()?;
        let tt = TimingTrack::load(pkg, track)?;
        let len = tt.len();
        let t0 = std::time::Instant::now();
        // A grid start: every car is near the line at t = 0 (the grid
        // stands behind it), so one just short of it is on lap 0 and the
        // ones past it have only just crossed. A recording that starts
        // mid-race has the cars spread round the lap, and nothing on disk
        // says who is a lap up: they are all taken as on the same lap.
        let starts: Vec<f32> = (0..rep.cars.len())
            .filter(|&ci| !rep.is_placeholder(ci))
            .filter_map(|ci| rep.sample(ci, 0.0).filter(|p| p.pos.length_squared() > 1.0))
            .map(|p| tt.rel(tt.center.project(p.pos, None).s))
            .collect();
        let grid = !starts.is_empty() && starts.iter().all(|&s| s > len - 600.0 || s < 100.0);
        let cars: Vec<CarLaps> = (0..rep.cars.len()).map(|ci| {
            let mut out = CarLaps { ends: Vec::new(), dist: Vec::new() };
            if rep.is_placeholder(ci) {
                return out;
            }
            let span = rep.cars[ci].n_matrix as f32 / rep.rate();
            let mut tm = Timer::default();
            tm.quiet = true;
            let mut hint = None;
            let mut prev: Option<(f32, f32)> = None; // (s, unwrapped)
            let mut last_pos: Option<glam::Vec3> = None;
            let mut k = 0usize;
            loop {
                let t = k as f32 * STEP;
                if t > span {
                    break;
                }
                k += 1;
                let Some(p) = rep.sample(ci, t) else {
                    out.dist.push(f32::NAN);
                    continue;
                };
                // parked at the origin: not in the session yet
                if p.pos.length_squared() < 1.0 {
                    out.dist.push(f32::NAN);
                    prev = None;
                    continue;
                }
                // a reset or a teleport to the pits: the lap is lost
                if last_pos.map_or(false, |l| l.distance(p.pos) > 60.0) {
                    tm.out_lap();
                }
                last_pos = Some(p.pos);
                if let Some(l) = tm.update(&tt, p.pos, false, false, STEP) {
                    out.ends.push((t, l));
                }
                let pr = tt.center.project(p.pos, hint);
                hint = Some(pr.seg);
                let s = tt.rel(pr.s);
                let d = match prev {
                    None => if grid && s > len * 0.5 { s - len } else { s },
                    Some((ps, pd)) => {
                        let mut ds = s - ps;
                        if ds > len * 0.5 { ds -= len } else if ds < -len * 0.5 { ds += len }
                        // a jump (the pits, a reset): no distance gained
                        if ds.abs() > 150.0 { pd } else { pd + ds }
                    }
                };
                prev = Some((s, d));
                out.dist.push(d);
            }
            out
        }).collect();
        let laps: usize = cars.iter().map(|c| c.ends.len()).sum();
        println!("replay timing: {} lap(s) over {} car(s) on {} ({:.0} m{}), {:.2} s",
                 laps, cars.iter().filter(|c| !c.dist.is_empty()).count(), track, len,
                 if grid { ", from the grid" } else { "" }, t0.elapsed().as_secs_f32());
        let race = rep.session.as_deref().map_or(false, |s| s.eq_ignore_ascii_case("race"));
        Some(ReplayTiming { len, cars, race })
    }

    /// A car's distance round at `t` (None: not on track then).
    pub fn dist_at(&self, ci: usize, t: f32) -> Option<f32> {
        let d = &self.cars.get(ci)?.dist;
        let x = t / STEP;
        let i = x.floor() as usize;
        let a = *d.get(i)?;
        let b = d.get(i + 1).copied().unwrap_or(a);
        if a.is_nan() {
            return None;
        }
        Some(if b.is_nan() { a } else { a + (b - a) * (x - i as f32) })
    }

    /// When the car first reached distance `d` (None: never, in its stream).
    fn time_at_dist(&self, ci: usize, d: f32) -> Option<f32> {
        let v = &self.cars.get(ci)?.dist;
        // distance only grows on the whole (a spin backs up a little): the
        // first sample at or past it
        let i = v.iter().position(|&x| !x.is_nan() && x >= d)?;
        if i == 0 {
            return None; // already past it when the recording starts
        }
        let (a, b) = (v[i - 1], v[i]);
        let f = if a.is_nan() || b <= a { 1.0 } else { (d - a) / (b - a) };
        Some((i as f32 - 1.0 + f) * STEP)
    }

    /// The lap ends of a car (replay times), for the timeline.
    pub fn lap_ends(&self, ci: usize) -> &[(f32, Lap)] {
        self.cars.get(ci).map_or(&[], |c| &c.ends[..])
    }

    /// Every car's row at `t`, in running order. `cars`: the replay cars to
    /// rank (those with a driver).
    pub fn rows(&self, cars: &[usize], t: f32) -> Vec<Row> {
        let mut rows: Vec<Row> = cars.iter().map(|&ci| {
            let ends = self.lap_ends(ci);
            let done = ends.partition_point(|e| e.0 <= t);
            let fin = &ends[..done];
            Row {
                car: ci,
                laps: done as u32,
                last: fin.last().map(|e| e.1.time),
                best: fin.iter().map(|e| e.1.time).reduce(f32::min),
                running: fin.last().map(|e| t - e.0),
                gap: None,
                interval: None,
                down: 0,
                dist: self.dist_at(ci, t).unwrap_or(f32::NEG_INFINITY),
            }
        }).collect();
        if self.race {
            rows.sort_by(|a, b| b.dist.total_cmp(&a.dist));
            // time behind: when the car ahead was where this one is now
            let lead = rows.first().map(|r| (r.car, r.dist));
            for i in 0..rows.len() {
                if !rows[i].dist.is_finite() {
                    continue;
                }
                let d = rows[i].dist;
                if let Some((lc, ld)) = lead {
                    rows[i].down = ((ld - d) / self.len).floor().max(0.0) as u32;
                    if i > 0 {
                        rows[i].gap = self.time_at_dist(lc, d).map(|tl| (t - tl).max(0.0));
                    }
                }
                if i > 0 {
                    let ahead = rows[i - 1].car;
                    rows[i].interval = self.time_at_dist(ahead, d).map(|ta| (t - ta).max(0.0));
                }
            }
        } else {
            rows.sort_by(|a, b| a.best.unwrap_or(f32::MAX).total_cmp(&b.best.unwrap_or(f32::MAX))
                .then(b.dist.total_cmp(&a.dist)));
            let lead = rows.first().and_then(|r| r.best);
            for i in 1..rows.len() {
                rows[i].gap = rows[i].best.zip(lead).map(|(a, b)| a - b);
                rows[i].interval = rows[i].best.zip(rows[i - 1].best).map(|(a, b)| a - b);
            }
        }
        rows
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laps::Lap;

    fn lap(n: u32, time: f32) -> Lap {
        Lap { n, time, sectors: [None; 3], valid: true, pit: false }
    }

    #[test]
    fn race_order_and_gaps() {
        // a 1000 m lap; car 0 at 50 m/s, car 1 at 40 m/s, from the line
        let mk = |v: f32| CarLaps {
            ends: (1..10).map(|k| (k as f32 * 1000.0 / v, lap(k, 1000.0 / v))).filter(|e| e.0 <= 100.0).collect(),
            dist: (0..=1000).map(|k| k as f32 * STEP * v).collect(),
        };
        let rt = ReplayTiming { len: 1000.0, cars: vec![mk(40.0), mk(50.0)], race: true };
        let rows = rt.rows(&[0, 1], 60.0);
        assert_eq!(rows[0].car, 1);
        assert_eq!(rows[0].laps, 3);
        assert_eq!(rows[1].laps, 2);
        // car 0 is at 2400 m; car 1 passed 2400 m at 48 s: 12 s behind
        assert!((rows[1].gap.unwrap() - 12.0).abs() < 0.05, "{:?}", rows[1].gap);
        assert_eq!(rows[1].down, 0);
        assert!((rows[0].running.unwrap() - 0.0).abs() < 0.01);
        assert!((rows[1].best.unwrap() - 25.0).abs() < 1e-3);
    }

    #[test]
    fn practice_goes_by_best_lap() {
        let a = CarLaps { ends: vec![(30.0, lap(1, 30.0)), (58.0, lap(2, 28.0))], dist: vec![0.0; 700] };
        let b = CarLaps { ends: vec![(29.0, lap(1, 29.0))], dist: vec![0.0; 700] };
        let rt = ReplayTiming { len: 1000.0, cars: vec![a, b], race: false };
        let r = rt.rows(&[0, 1], 40.0);
        assert_eq!(r[0].car, 1); // 29.0 against car 0's 30.0 so far
        let r = rt.rows(&[0, 1], 60.0);
        assert_eq!(r[0].car, 0); // 28.0 by now
        assert!((r[1].gap.unwrap() - 1.0).abs() < 1e-4);
    }
}
