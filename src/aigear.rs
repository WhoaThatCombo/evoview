//! The gears of the game's AI (20261209). A race car's box is not the car's own
//! auto-shifter: the driver (FUN_1424d7120) takes the gears off its race plan,
//! and the plan (FUN_142740970) picks them by what each would do for the car
//! (its table of the drivetrain, FUN_142701df0).

/// What the plan knows of the drivetrain.
pub struct Drive<'a> {
    /// the gears' ratios with the final drive, 1st first
    pub gears: Vec<f32>,
    /// kg, the driven wheels' radius (m), the engine's and the wheels' turning
    /// inertia (kg m^2, the wheels' all together)
    pub mass: f32,
    pub radius: f32,
    pub j_engine: f32,
    pub j_wheels: f32,
    /// N at rest and N / (m/s)^2 against it
    pub resist: [f32; 2],
    /// 0.99 of the limiter (+0x78)
    pub limit: f32,
    /// the revs it pulls away at (+0x7c, ailaunch.rs `launch_rpm`), below which the
    /// clutch slips and the engine has the torque it has there. ⚠ At most 0.7
    /// of the limiter: the T-180s, whose engines peak at 0.78 of it, never went down
    /// for a corner here, as the game's do
    pub low: f32,
    /// a change's time up and down, s (+0x194, +0x198)
    pub up: f32,
    pub down: f32,
    /// N m at full gas by rpm
    pub torque: &'a dyn Fn(f32) -> f32,
}

/// rad/s to rpm (DAT_14603e94c)
const RPM: f32 = 9.549296;
/// the plan's step in time, s (DAT_143481004)
const STEP: f32 = 0.1;

impl Drive<'_> {
    /// The engine's revs at `v` m/s in gear `g` (1 = 1st), FUN_1427367e0.
    pub fn rpm(&self, g: i32, v: f32) -> f32 {
        v / self.radius * self.gears[g as usize - 1] * RPM
    }

    /// The speed gear `g` ends at, FUN_1427332c0.
    fn top(&self, g: i32) -> f32 {
        self.limit / RPM / self.gears[g as usize - 1] * self.radius
    }

    /// m/s^2 flat out at `v` in gear `g` (out of gear: 0), FUN_142729500.
    fn accel(&self, g: i32, v: f32) -> f32 {
        let r = if g >= 1 && g <= self.gears.len() as i32 { self.gears[g as usize - 1] } else { 0.0 };
        let turning = (r * r * self.j_engine + self.j_wheels) / (self.radius * self.radius);
        let drive = if r > 0.0 && v < self.top(g) { (self.torque)(self.rpm(g, v).max(self.low)) * r / self.radius } else { 0.0 };
        (drive - self.resist[0] - self.resist[1] * v * v) / (self.mass + turning)
    }

    /// Does the next gear push harder, or is this one at its end?
    /// (FUN_142745e60, FUN_142745f40)
    pub fn wants_up(&self, g: i32, v: f32) -> bool {
        g < self.gears.len() as i32 && (v >= self.top(g) || self.accel(g + 1, v) > self.accel(g, v))
    }

    /// The gear that pushes hardest at `v`, FUN_14272a360.
    fn best(&self, v: f32) -> i32 {
        (1..=self.gears.len() as i32).fold((1, f32::MIN), |b, g| if self.accel(g, v) > b.1 { (g, self.accel(g, v)) } else { b }).0
    }

    /// Is the car faster for going down into `g` at `v`, before it has to
    /// change up again (5 s looked ahead)? `t` seconds without drive first, no
    /// more than `cap` m/s^2 by the tyres. FUN_1427333a0.
    fn pays(&self, g: i32, v: f32, mut t: f32, cap: f32) -> bool {
        let (mut lo, mut hi) = (v, v);
        for _ in 0..50 {
            if t <= 0.0 && self.wants_up(g, lo) {
                return lo + self.accel(0, lo) * self.up > hi + self.accel(g + 1, hi).min(cap) * self.up;
            }
            let a = self.accel(if t > 0.0 { 0 } else { g }, lo);
            t -= STEP;
            lo = (lo + a.min(cap) * STEP).max(0.0);
            hi = (hi + self.accel(g + 1, hi).min(cap) * STEP).max(0.0);
        }
        lo > hi
    }

    /// Is it faster to go down into `g` at `v`?
    fn worth(&self, g: i32, v: f32, t: f32, cap: f32) -> bool {
        g >= 1 && self.best(v) <= g && self.pays(g, v, t, cap)
    }

    /// +1, -1 or 0 off the brakes, in gear `g` at `v` m/s, the driven wheels
    /// turning at `wheels` m/s (with the engine's revs), `spins`: well ahead of the
    /// road.
    /// ⚠ Not ported: the plan's wait with a change up shortly before a corner.
    pub fn change(&self, g: i32, v: f32, wheels: f32, spins: bool, cap: f32) -> i32 {
        if g < 1 || self.gears.is_empty() {
            return 0;
        }
        // (a gear the road is far too slow for is not in the plan. ⚠ Ours: nor
        // with the wheels spinning more than an eighth ahead of it - evoview's
        // gas goes on and off there, and in 2nd at 55 km/h a 718 GT4 RS could
        // not shake it off)
        if self.wants_up(g, wheels) && (!spins || self.wants_up(g, v * 1.125)) {
            return 1;
        }
        // (⚠ Ours: nor back down at once, the tyres' slip between the two speeds)
        if g > 1 && self.rpm(g - 1, wheels) < self.limit * 0.93 && self.worth(g - 1, v, self.down, cap) { -1 } else { 0 }
    }

    /// The gear to leave a corner in that is taken at `v`, from `g`.
    fn after(&self, mut g: i32, v: f32, cap: f32) -> i32 {
        while g > 1 && self.worth(g - 1, v, 0.0, cap) {
            g -= 1;
        }
        g
    }
}

/// How early it goes down on the brakes: 1 as soon as the revs let it, 0 as late
/// as leaves the time. The game has it by the driver's skill (0 for the best,
/// FUN_1426fa7c0 / FUN_14270604c). ⚠ What eight of ten recorded ones did.
const EARLY: f32 = 0.75;

/// The changes down of one braking (FUN_142733730): spread between the place
/// the revs allow each and the last that leaves time for the rest.
#[derive(Clone, Copy, Debug)]
pub struct Down {
    /// metres braked, the gear waited for (0: none) and where its revs came
    /// right, and where the last change was
    at: f32,
    gear: i32,
    from: f32,
    last: f32,
    /// the speed the brakes went on at
    top: f32,
}

impl Down {
    /// Off the brakes.
    pub const OFF: Down = Down { at: 0.0, gear: 0, from: 0.0, last: f32::NEG_INFINITY, top: 0.0 };

    /// One step of `ds` metres on the brakes, in gear `g` at `v`, `to` m/s to
    /// be reached `dist` metres on. True: down now.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, d: &Drive, g: i32, v: f32, wheels: f32, to: f32, dist: f32, ds: f32, cap: f32) -> bool {
        self.at += ds;
        self.top = self.top.max(v);
        let left = g - d.after(g, to.min(v), cap);
        if g < 2 || left < 1 || d.rpm(g - 1, wheels.max(v)) >= d.limit {
            return false;
        }
        let room = (self.top * d.down).max(3.0);
        if self.gear != g - 1 {
            (self.gear, self.from) = (g - 1, self.at.max(self.last + room));
        }
        let late = (self.at + dist - room * left as f32).max(self.from);
        if self.at < late + (self.from - late) * EARLY {
            return false;
        }
        (self.gear, self.last) = (0, self.at);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::{Down, Drive};

    fn car(torque: &dyn Fn(f32) -> f32, up: f32) -> Drive<'_> {
        Drive { gears: [3.0f32, 2.0, 1.5, 1.2].map(|r| r * 4.0).to_vec(), mass: 1300.0, radius: 0.33, j_engine: 0.12, j_wheels: 4.0, resist: [150.0, 0.5], limit: 7920.0, low: 3000.0, up, down: 0.1, torque }
    }

    #[test]
    fn up_at_the_limit_down_before_it() {
        let flat = |_: f32| 400.0;
        let d = car(&flat, 0.05);
        let v = |g: i32, rpm: f32| rpm / d.rpm(g, 1.0);
        assert_eq!(d.change(2, v(2, 7900.0), v(2, 7900.0), true, 10.0), 0);
        assert_eq!(d.change(2, v(2, 7930.0), v(2, 7930.0), true, 10.0), 1);
        // down once the lower gear is worth its change back up
        let down = |d: &Drive| (4000..7920).rev().find(|&r| d.change(3, v(2, r as f32), v(2, r as f32), true, 10.0) == -1).unwrap_or(0);
        let quick = down(&d);
        assert!((6500..7900).contains(&quick), "{quick}");
        // a slow box waits longer
        let slow = down(&car(&flat, 0.3));
        assert!(slow + 300 < quick, "{slow} {quick}");
        // not up into a gear the road is too slow for, wheels spinning
        assert_eq!(d.change(1, 5.0, v(1, 8000.0), true, 10.0), 0);
        assert_eq!(d.change(1, v(1, 6500.0), v(1, 8000.0), true, 10.0), 0);
        assert_eq!(d.change(1, v(1, 7300.0), v(1, 8000.0), true, 10.0), 1);
        // top gear stays
        assert_eq!(d.change(4, 90.0, 90.0, true, 10.0), 0);
    }

    #[test]
    fn down_through_the_gears_on_the_brakes() {
        let flat = |_: f32| 400.0;
        let d = car(&flat, 0.05);
        // from 4th at 55 m/s to 15 m/s in 160 m at 8.75 m/s^2
        let (mut g, mut v, mut s, mut st, mut at) = (4, 55.0f32, 0.0f32, Down::OFF, Vec::new());
        while v > 15.0 {
            let ds = v * 0.01;
            if st.step(&d, g, v, v, 15.0, 160.0 - s, ds, 10.0) {
                g -= 1;
                assert!(d.rpm(g, v) < d.limit);
                at.push((s, d.rpm(g, v)));
            }
            s += ds;
            v -= 0.0875;
        }
        assert_eq!(g, 1, "{at:?}");
        // each soon after its revs came right, with room between
        assert!(at[0].1 > 7000.0 && at.windows(2).all(|w| w[1].0 - w[0].0 >= 5.5) && at[2].0 < 160.0 - 5.0, "{at:?}");
    }

    #[test]
    fn first_until_the_clutch_is_home() {
        // (no torque to speak of at walking pace: that is the clutch's work)
        let none_low = |r: f32| (r / 3000.0).min(1.0) * 400.0;
        let d = car(&none_low, 0.05);
        for kmh in [3.0f32, 10.0, 20.0, 30.0] {
            assert_eq!(d.change(1, kmh / 3.6, kmh / 3.6, true, 10.0), 0, "{kmh}");
        }
    }

    #[test]
    fn up_early_past_the_power() {
        let falls = |r: f32| if r < 5000.0 { 400.0 } else { 400.0 - (r - 5000.0) * 0.15 };
        let d = car(&falls, 0.05);
        let v = 7000.0 / d.rpm(1, 1.0);
        assert_eq!(d.change(1, v, v, true, 10.0), 1);
    }
}
