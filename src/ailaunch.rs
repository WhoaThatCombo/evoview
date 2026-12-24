//! The standing start of the game's AI (20261209): the revs it holds on the
//! grid (FUN_1424c5e70, stance 0x3e), the clutch it lets out by hand
//! (FUN_1424d4680) and the gas while it does (FUN_1424d06a0, +0xf4c / +0xf54).
//! Checked against recordings of the game's AI at Imola: the revs a car slips
//! its clutch at (E30 4592 to 4601 of its 4750, S2000 4800 of 4750, 917/30
//! 6050 of 6000, X-Bow 2830 of 3000) and the gas it gives there.

/// FUN_142a58200: a PID whose sum fades, with a half life of `hl` s, while its
/// output is outside `lo`..`hi`.
#[derive(Clone, Copy, Debug)]
struct Pid {
    kp: f32,
    ki: f32,
    hl: f32,
    i: f32,
}

impl Pid {
    fn step(&mut self, set: f32, meas: f32, dt: f32, lo: f32, hi: f32) -> f32 {
        let e = set - meas;
        let i = self.i + e * dt;
        let out = i * self.ki + e * self.kp;
        self.i = i;
        if out < lo || out > hi {
            self.i = i * (-std::f32::consts::LN_2 * dt / self.hl).exp();
        }
        out.max(lo).min(hi)
    }
}

/// The driven tyres' slip (1 = its peak) it lets them have
const SLIP: f32 = 1.2;

/// The revs it holds on the grid: 0.6 of the limiter and 0.15 x its push x its
/// boldness (half at least, ⚠ half taken here).
pub fn grid_rpm(limiter: f32, push: f32) -> f32 {
    limiter * (0.6 + 0.15 * 0.5 * push)
}

/// The gas toward them (+0xbfc: 0.0005 / 0.00005); `i` its sum.
pub fn grid_gas(i: &mut f32, set: f32, rpm: f32, dt: f32) -> f32 {
    let e = set - rpm;
    *i += e * dt;
    (e * 0.0005 + *i * 0.00005).clamp(0.0, 1.0)
}

/// The revs it pulls away at (the capabilities' +0x7c, from the engine's
/// +0x44c, FUN_14262e1c0): where its `torque` with the turbos' boost is highest
/// first. ⚠ Ours: from the `least` it turns at on - mods have a kick of 900 N m
/// at 1000 rpm to hold the idle at 2000.
pub fn launch_rpm(torque: &[(f32, f32)], least: f32) -> f32 {
    torque.iter().filter(|p| p.0 >= least).fold((0.0, 0.0), |b, &(r, t)| if t > b.1 { (r, t) } else { b }).0
}

/// One car's start, from the lights to the clutch home.
#[derive(Clone, Copy, Debug)]
pub struct Launch {
    /// the revs to pull away at; 0: the car works its own clutch (AutoClutch
    /// forcedOn, every paddle-shift GT) and only the gas is held back
    rpm: f32,
    base: f32,
    clutch: f32,
    slid: bool,
    home: bool,
    slip: Pid,
    gas: Pid,
    cap: f32,
    /// how much of a start it still is: 1 to 14 m/s, 0 from 36 on
    /// (FUN_1427050a0, the car's record +0x630)
    left: f32,
}

impl Launch {
    pub fn new(rpm: f32) -> Launch {
        Launch {
            rpm,
            base: 0.0,
            clutch: 0.0,
            slid: false,
            home: rpm <= 0.0,
            slip: Pid { kp: 0.5, ki: 2.0, hl: 0.3, i: 0.0 },
            gas: Pid { kp: 0.3, ki: 8.0, hl: 0.3, i: 0.0 },
            cap: 1.0,
            left: 1.0,
        }
    }

    /// The clutch by hand, 1 let out: `rpm` the engine's, `road` the revs the
    /// car's speed would give it in this gear, `first` in 1st, `slip` the driven
    /// tyres'. None: it is out, or the car's own.
    pub fn clutch(&mut self, rpm: f32, road: f32, first: bool, slip: f32, dt: f32) -> Option<f32> {
        if self.rpm <= 0.0 || (self.home && self.base >= 1.0) {
            return None;
        }
        if !self.home && (!first || self.rpm <= road) {
            self.home = true;
            self.base = self.clutch;
        }
        if self.home {
            self.base = (self.base + 3.0 * dt).min(1.0);
            return Some(self.base);
        }
        // no further out than the revs bear: open at 0.9 of them
        let most = ((rpm - 0.9 * self.rpm) / self.rpm / 0.1).clamp(0.0, 1.0);
        if !self.slid && slip > SLIP {
            self.slid = true;
            self.base = (self.base - 0.08).max(0.0);
        }
        let by = if self.slid {
            self.slip.step(SLIP, slip.clamp(1.1, 1.7), dt, -self.base, most - self.base)
        } else {
            self.base = most.min(self.base + 3.0 * dt);
            0.0
        };
        self.clutch = (self.base + by).min(most).clamp(0.0, 1.0);
        if self.clutch >= 1.0 {
            self.home = true;
            self.base = 1.0;
        }
        Some(self.clutch)
    }

    /// The most gas: the revs held where it pulls away while the clutch slips,
    /// and as the clutch `engaged` (0..1) comes home the driven tyres' slip.
    /// `v` m/s. None: the start is over.
    pub fn gas(&mut self, rpm: f32, slip: f32, engaged: f32, v: f32, dt: f32) -> Option<f32> {
        self.left = self.left.min(((36.0 - v) / 22.0).clamp(0.0, 1.0));
        let by = self.gas.step(SLIP, slip.clamp(0.2, 2.2), dt, -1.0, 0.0);
        if by >= 0.0 {
            self.gas.i = 0.0;
        }
        self.cap = 1.0 + by;
        let on = ((engaged - 0.9) / 0.1).clamp(0.0, 1.0);
        let mut cap = 1.0 + on * (self.cap - 1.0);
        if !self.home {
            cap = cap.min((1.0 - (rpm - self.rpm) / self.rpm / 0.1).clamp(0.0, 1.0));
        }
        (!self.home || self.left > 0.0 || self.cap < 1.0).then_some(cap)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_pulls_away_at_the_first_peak() {
        assert_eq!(launch_rpm(&[(0.0, 100.0), (4500.0, 210.0), (4750.0, 211.0), (5000.0, 210.0), (6500.0, 211.0)], 0.0), 4750.0);
        assert_eq!(launch_rpm(&[(1000.0, 900.0), (2000.0, 97.0), (6000.0, 129.0), (7000.0, 122.0)], 2000.0), 6000.0);
        assert_eq!(launch_rpm(&[], 0.0), 0.0);
    }

    #[test]
    fn the_clutch_holds_the_revs_it_can() {
        // an engine on full gas against a clutch that takes 1.6 of its torque
        let (mut l, mut rpm, mut road, dt) = (Launch::new(4750.0), 4900.0f32, 0.0f32, 0.003);
        let mut t = 0.0;
        while let Some(c) = l.clutch(rpm, road, true, 0.5, dt) {
            let gas = l.gas(rpm, 0.5, c, 10.0, dt).unwrap_or(1.0);
            let slip = if rpm > road + 1.0 { 1.6 * c } else { gas };
            rpm = (rpm + (gas - slip) * 9000.0 * dt).max(road);
            road += slip * 2200.0 * dt;
            t += dt;
            assert!(t < 5.0);
            if t > 0.5 && road < 4000.0 {
                assert!((4275.0..4900.0).contains(&rpm), "{rpm} at {t}");
            }
        }
        assert!(t > 1.0);
        assert!(l.gas(rpm, 0.5, 1.0, 20.0, dt).is_some());
        assert!(l.gas(rpm, 0.5, 1.0, 36.0, dt).is_none());
        // (not again when it slows)
        assert!(l.gas(rpm, 0.5, 1.0, 10.0, dt).is_none());
    }

    #[test]
    fn wheelspin_takes_the_clutch_back_and_the_gas_when_it_is_home() {
        let mut l = Launch::new(5000.0);
        for _ in 0..60 {
            l.clutch(5200.0, 0.0, true, 0.5, 0.003);
        }
        let a = l.clutch;
        for _ in 0..60 {
            l.clutch(5200.0, 0.0, true, 1.7, 0.003);
        }
        assert!(l.clutch < a - 0.1);
        let mut l = Launch::new(0.0);
        let g: Vec<f32> = (0..50).map(|_| l.gas(5000.0, 2.0, 1.0, 5.0, 0.003).unwrap()).collect();
        assert!(g[49] < 0.5);
        for _ in 0..400 {
            if l.gas(5000.0, 0.8, 1.0, 40.0, 0.003).is_none() {
                return;
            }
        }
        panic!("the start never ends");
    }

    #[test]
    fn the_grid_revs_settle() {
        let (mut i, mut rpm) = (0.0, 900.0f32);
        for _ in 0..4000 {
            let g = grid_gas(&mut i, 4800.0, rpm, 0.003);
            rpm += (g * 20000.0 - 4000.0) * 0.003;
        }
        assert!((4300.0..4850.0).contains(&rpm), "{rpm}");
        assert!((grid_rpm(8200.0, 0.8) / 8200.0 - 0.66).abs() < 1e-3);
    }
}
