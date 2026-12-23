//! The wheel of a car that corners sideways: one whose script steers all four
//! wheels and pushes it to the ground (the T-180s, carscript.rs). They go
//! round with the nose 15 to 45 degrees into the corner, so the game AI's
//! steering (aidrv.rs), an aim off the nose and a window on the front tyres'
//! slip, means nothing to them. Here the wheel asks for a sideways g on the
//! path, and the nose is only kept from going round.

use glam::Vec3;

const G: f32 = 9.81;

/// What they do on the pad: km/h, the g a tenth of the wheel settles at, the
/// most of the wheel they hold without going round, the g at that, and the g
/// of the brakes. ⚠ The Mach 6 and the Krysha, driven at each speed; the
/// others steer by like scripts and are taken to be the same.
pub const HELD: [[f32; 5]; 5] = [
    [0.0, 0.10, 0.90, 1.9, 2.4],
    [80.0, 0.88, 0.45, 2.13, 2.55],
    [160.0, 1.75, 0.28, 3.1, 2.75],
    [240.0, 2.4, 0.20, 4.25, 2.85],
    [320.0, 3.2, 0.20, 5.0, 3.0],
];

/// How late the path answers the wheel, s (on the pad it is two thirds there
/// after 0.4).
pub const LAG: f32 = 0.4;

fn held(i: usize, kmh: f32) -> f32 {
    let k = HELD.partition_point(|h| h[0] <= kmh).clamp(1, HELD.len() - 1);
    let (a, b) = (HELD[k - 1], HELD[k]);
    a[i] + (b[i] - a[i]) * ((kmh - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0)
}

fn env(i: usize, or: f32) -> f32 {
    // EVOVIEW_SLIDE_AI=<turn>,<brakes>,<pull>,<nose>,<slide>,<km/h>,<slow>,
    // <throttle>,<brakes in a corner>: trials
    crate::envc::var("EVOVIEW_SLIDE_AI").ok().and_then(|v| v.split(',').nth(i)?.parse().ok()).unwrap_or(or)
}

/// ⚠ OURS: the shares of the corner and of the brakes the speed is planned on,
/// and of the corner under 80 km/h.
pub fn planned(loose: bool) -> (f32, f32, f32) {
    let d = if loose { (0.5, 0.4, 0.4) } else { (0.72, 0.6, 0.72) };
    (env(0, d.0), env(1, d.1), env(6, d.2))
}

/// ⚠ OURS: the share of `planned` a road `width` m wide gets: all of it from
/// 9.5 m, five sixths up to 8.5 (the Nordschleife's 8.1, where at the full plan
/// 12 of 14 cars left the road in its narrow, bumpy corners; Monza, 9.9, is 5 %
/// slower at that, for nothing).
pub fn for_room(width: f32) -> f32 {
    5.0 / 6.0 + (width - 8.5).clamp(0.0, 1.0) / 6.0
}

/// ⚠ OURS: no faster than this, m/s. They hold the road at 400, but from 330
/// one or another of them loses its nose in Monza's Curva Grande. The Talon
/// stays on at Monza and Imola up to 220 (at 310 it left Monza in its second
/// minute); Spa and the Nordschleife throw it off all the same.
pub fn fastest(loose: bool) -> f32 {
    env(5, if loose { 220.0 } else { 310.0 }) / 3.6
}

/// How much of the wheel asks for `g` at `kmh`: in proportion at first, then
/// more and more of it, all it holds at the most it holds.
fn wheel_for(g: f32, kmh: f32) -> f32 {
    let (tenth, most, max) = (held(1, kmh).max(0.05), held(2, kmh), held(3, kmh));
    let x = (g.abs() / max).min(1.0);
    let line = (x * max / (10.0 * tenth)).min(most);
    let all = (max / (10.0 * tenth)).min(most);
    (line + (most - all) * x * x * x) * g.signum()
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Slide {
    last: Vec3,
    /// how fast the path turns, rad/s to the left
    turn: f32,
    beta: f32,
    /// the share of the most it holds that the corner has
    used: f32,
    /// it goes round by itself with the wheel on (the Talon): less of
    /// everything
    loose: bool,
}

/// The nose's angle as a share of the 35 degrees they slide at most.
fn beta_share(dir: Vec3, nose: Vec3) -> f32 {
    (dir.dot(nose).clamp(-1.0, 1.0).acos().to_degrees() / 35.0).min(1.0)
}

impl Slide {
    pub fn new(loose: bool) -> Slide {
        Slide { loose, ..Default::default() }
    }

    /// The most of the throttle and of the brakes beside the corner: what the
    /// tyres have left. (Their engines spin the wheels at any speed)
    pub fn pedals(&self) -> (f32, f32) {
        let left = (1.0 - self.used * self.used).max(0.0).sqrt();
        let (g, b) = if self.loose { (0.1, 0.2) } else { (0.25, 0.3) };
        let (g, b) = (env(7, g), env(8, b));
        (g + (1.0 - g) * left, b + (1.0 - b) * left)
    }

    /// Where the car is LAG from now and which way it goes there, as its path
    /// bends now.
    pub fn ahead(&mut self, at: Vec3, dir: Vec3, v: f32, dt: f32) -> (Vec3, Vec3) {
        if self.last != Vec3::ZERO && dt > 0.0 && v > 3.0 {
            let r = (self.last.cross(dir).y.clamp(-1.0, 1.0).asin() / dt).clamp(-3.0, 3.0);
            self.turn += (r - self.turn) * (dt / 0.06).min(1.0);
        } else {
            self.turn = 0.0;
        }
        self.last = dir;
        let turned = |a: f32| glam::Quat::from_rotation_y(a) * dir;
        let a = self.turn * LAG;
        (at + turned(0.5 * a) * v * LAG, turned(a))
    }

    /// The wheel, + to the left. `bend`: the line's there, 1/m to the left;
    /// `off` how far left of it the car will be, m, `away` how fast it goes
    /// further, m/s; `nose` where it points and `w` how fast that turns.
    #[allow(clippy::too_many_arguments)]
    pub fn wheel(&mut self, bend: f32, off: f32, away: f32, dir: Vec3, nose: Vec3, w: f32, v: f32, dt: f32) -> f32 {
        let kmh = v * 3.6;
        let max = held(3, kmh);
        // as a spring and its damper to the line, on top of the line's own bend
        let k = env(2, 1.5);
        let pull = -(k * k * off.clamp(-6.0, 6.0) + 2.0 * k * away);
        let g = ((v * v * bend + pull) / G).clamp(-max, max);
        let mut st = wheel_for(g, kmh);
        self.used += ((g.abs() / max).max(beta_share(dir, nose)) - self.used) * (dt / 0.15).min(1.0);
        // the nose: held back as it turns in faster than the path, and
        // brought back before it goes round
        let beta = dir.cross(nose).y.atan2(dir.dot(nose));
        let going = if dt > 0.0 { ((beta - self.beta) / dt).clamp(-4.0, 4.0) } else { 0.0 };
        self.beta = beta;
        if v > 8.0 {
            st -= env(3, 0.15) * (w - self.turn);
            let soon = beta + 0.25 * going;
            let over = soon.abs() - env(4, if self.loose { 20.0 } else { 28.0 }).to_radians();
            if over > 0.0 && soon * beta > 0.0 {
                st -= 1.7 * over * beta.signum();
            }
        }
        st.clamp(-0.9, 0.9)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_wheel_asks_for_the_corner() {
        assert_eq!((held(3, 80.0), held(3, 320.0), held(3, 500.0)), (2.13, 5.0, 5.0));
        assert!((wheel_for(0.88, 80.0) - 0.1).abs() < 0.02 && (wheel_for(9.0, 80.0) - 0.45).abs() < 1e-5);
        assert!((wheel_for(-9.0, 240.0) + 0.20).abs() < 1e-5);
        // on the line in a steady left turn the bend alone steers; off to the
        // left of it, to the right
        let v = 50.0;
        let (mut s, dt) = (Slide::default(), 1.0 / 60.0);
        let mut dir = Vec3::Z;
        for _ in 0..60 {
            s.ahead(Vec3::ZERO, dir, v, dt);
            dir = glam::Quat::from_rotation_y(0.3 * dt) * dir;
        }
        assert!((s.turn - 0.3).abs() < 0.01);
        let w = s.wheel(0.006, 0.0, 0.0, dir, dir, 0.3, v, dt);
        assert!((w - wheel_for(v * v * 0.006 / G, v * 3.6)).abs() < 0.01 && w > 0.05);
        assert!(s.wheel(0.0, 2.0, 0.0, dir, dir, s.turn, v, dt) < -0.02);
        // less of it on a narrow road
        assert!(for_room(9.9) == 1.0 && (for_room(8.1) - 5.0 / 6.0).abs() < 1e-6);
        // the nose 45 degrees round: brought back
        let nose = glam::Quat::from_rotation_y(0.8) * dir;
        s.beta = 0.8;
        assert!(s.wheel(0.006, 0.0, 0.0, dir, nose, 0.3, v, dt) < -0.2);
    }
}
