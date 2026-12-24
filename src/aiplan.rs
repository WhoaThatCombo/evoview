//! The race plan of the game's AI (20261209 FUN_142737200, per car from
//! FUN_1426f6a00): the path it steers along, a sideways offset from the
//! racing line over the next ten seconds, made anew every 0.1 s.
//! docs/AI_PARITY.md "The race plan" has the transcription.
//!
//! The new plan starts where the last one passes the car, not at the car
//! (it starts from the car only at first, or when the car has been two half
//! widths off for 0.665 s), and is the offset `q` along the line that makes
//!   sum w (q'' + k^2 q)^2 ds + sum q'^2 ds + sum c (q - last q)^2 ds
//! smallest inside the road and the gates the other cars put up: `k` the
//! line's curvature, so q'' + k^2 q is what the offset adds to it, and w =
//! (v^2 / a)^2 the share of the car's grip that costs. An offset therefore
//! stays as it is along a straight and mostly through a corner, until the road's
//! edge takes it (the line touches one in every corner); a car alone on it
//! has none and drives the racing line itself.

/// session +0x24: the plan's length in seconds of the car's speed, that
/// taken between 27.8 and 69.4 m/s
pub const HORIZON: f32 = 10.08;
/// DAT_146745c00: 100 ms from one plan to the next
pub const RENEW: f32 = 0.1;
/// G+0x90: the time ahead (s) that is the driver's own; how long a car may be
/// off its plan before it starts at the car
pub const AHEAD: f32 = 0.665;
/// G+0x108: the hold on the last plan
pub const HOLD: f32 = 2.25;
/// ⚠ the points' distance, m (the game's are the line's own points and some
/// between them; the finest near the car)
pub const STEP: f32 = 4.0;

/// ⚠ how fast a car moves aside for another one, m/s
const ASIDE: f32 = 2.5;

/// A stretch another car takes: from `x0` to `x1` m ahead the offset is `to`
/// or more to the `left` of it (else to the right).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gate {
    pub x0: f32,
    pub x1: f32,
    pub to: f32,
    pub left: bool,
}

impl Gate {
    /// Its bound at `x` m for a plan that starts at offset `y`, at `v` m/s: a
    /// start on the wrong side of it has the way it takes to move over.
    fn at(&self, x: f32, y: f32, v: f32) -> Option<f32> {
        if x < self.x0 || x > self.x1 {
            return None;
        }
        let d = if self.left { (self.to - y).max(0.0) } else { (self.to - y).min(0.0) };
        Some(if x * ASIDE < d.abs() * v { y + d.signum() * x * ASIDE / v } else { self.to })
    }
}

/// What the plan needs of the road at one point: the line's curvature
/// (1/m, + left), the room for the car's middle left (+) and right (-) of the
/// line, and the speed (m/s) and lateral grip (m/s^2) there.
#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub k: f32,
    pub lo: f32,
    pub hi: f32,
    pub v: f32,
    pub a: f32,
}

#[derive(Clone, Debug, Default)]
pub struct Plan {
    /// where on the line it starts, m, and the line's length
    s0: f32,
    len: f32,
    q: Vec<f32>,
    /// seconds since it was made, and seconds the car has been off it
    age: f32,
    off: f32,
    /// made anew this step
    pub fresh: bool,
}

impl Plan {
    pub fn is_empty(&self) -> bool {
        self.q.is_empty()
    }

    pub fn clear(&mut self) {
        *self = Plan::default();
    }

    /// Seconds since it was made.
    pub fn age(&self) -> f32 {
        self.age
    }

    /// Distance `d` along the line as metres from the plan's start.
    fn rel(&self, d: f32) -> f32 {
        let x = d - self.s0;
        x - (x / self.len.max(1.0)).round() * self.len
    }

    /// The offset from the line at distance `d`, m (+ left); its ends' beyond.
    pub fn offset(&self, d: f32) -> f32 {
        let Some(&last) = self.q.last() else { return 0.0 };
        let x = (self.rel(d) / STEP).max(0.0);
        let j = x as usize;
        if j + 1 >= self.q.len() { last } else { self.q[j] + (self.q[j + 1] - self.q[j]) * (x - j as f32) }
    }

    /// One step: `d` the car's place on the line of length `len`, `y` its
    /// offset and `dy` that's slope (m/m), `v` its speed, `hw` its half width.
    /// `road(d)` gives a point of the line. Renews the plan every 0.1 s.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, d: f32, len: f32, y: f32, dy: f32, v: f32, hw: f32, gates: &[Gate], dt: f32, road: impl Fn(f32) -> Node) {
        self.age += dt;
        self.fresh = false;
        if !self.is_empty() && self.age < RENEW - 1e-4 {
            return;
        }
        let n = ((HORIZON * v.clamp(27.78, 69.44)).min(len * 0.45) / STEP) as usize + 1;
        let held = !self.is_empty() && (0.0..(self.q.len() - 1) as f32 * STEP).contains(&self.rel(d));
        let mut start = (y, dy.clamp(-1.0, 1.0));
        let mut keep = held;
        if held {
            let (p, p1) = (self.offset(d), self.offset(d + 1.0));
            // two half widths off it, and still so in 0.665 s
            let e = y - p;
            let e2 = e + (start.1 - (p1 - p)) * (v * AHEAD).max(5.0);
            self.off = if e.abs() > 2.0 * hw && e2.abs() > 2.0 * hw { self.off + self.age } else { 0.0 };
            keep = self.off < AHEAD;
            if keep {
                start.0 = p;
            }
        }
        let xs = |j: usize| j as f32 * STEP;
        let nodes: Vec<Node> = (0..n).map(|j| {
            let mut r = road(d + xs(j));
            for g in gates {
                if let Some(b) = g.at(xs(j), start.0, v.max(5.0)) {
                    // never off the road for another car
                    let b = b.clamp(r.lo, r.hi);
                    if g.left { r.lo = b } else { r.hi = r.hi.min(b).max(r.lo) }
                }
            }
            r
        }).collect();
        // what it tries first: the last plan, the shortest way beyond it
        let q0: Vec<f32> = {
            let t = taut(&nodes, start.0);
            let end = if keep { (self.q.len() - 1) as f32 * STEP - self.rel(d) } else { -1.0 };
            (0..n).map(|j| if xs(j) <= end { self.offset(d + xs(j)).clamp(nodes[j].lo, nodes[j].hi) } else { t[j] }).collect()
        };
        let hold = if keep { (HOLD * self.age * v.max(5.0).powi(2)).recip() } else { 0.0 };
        self.q = solve(&nodes, start.0, &q0, hold, (v * AHEAD).max(5.0));
        if !keep {
            self.off = 0.0;
        }
        self.s0 = d;
        self.len = len;
        self.age = 0.0;
        self.fresh = true;
    }
}

/// FUN_142737200's first path: the string pulled tight through the road from
/// `y` on, along the line where nothing forces it.
fn taut(n: &[Node], y: f32) -> Vec<f32> {
    let mut v = vec![(0usize, y)];
    let (mut i, mut lo, mut hi) = (1, (f32::MIN, 0), (f32::MAX, 0));
    while i < n.len() {
        let (a, ya) = v[v.len() - 1];
        let dx = (i - a) as f32;
        let (l, h) = ((n[i].lo - ya) / dx, (n[i].hi - ya) / dx);
        let corner = if l > hi.0 { Some((hi.1, n[hi.1].hi)) } else if h < lo.0 { Some((lo.1, n[lo.1].lo)) } else { None };
        if let Some(c) = corner {
            v.push(c);
            i = c.0 + 1;
            (lo, hi) = ((f32::MIN, 0), (f32::MAX, 0));
            continue;
        }
        if l > lo.0 { lo = (l, i) }
        if h < hi.0 { hi = (h, i) }
        i += 1;
    }
    let (a, ya) = v[v.len() - 1];
    if a + 1 < n.len() {
        let e = n.len() - 1;
        v.push((e, (ya + 0f32.max(lo.0).min(hi.0) * (e - a) as f32).clamp(n[e].lo.min(n[e].hi), n[e].hi)));
    }
    let mut k = 0;
    (0..n.len()).map(|j| {
        while k + 2 < v.len() && v[k + 1].0 <= j { k += 1 }
        let Some(&(b, yb)) = v.get(k + 1) else { return y };
        let (a, ya) = v[k];
        ya + (yb - ya) * (j.max(a) - a) as f32 / (b - a).max(1) as f32
    }).collect()
}

/// FUN_1427245e0: the offsets with the least cost (see the top), the first
/// point given (what it bends by at the car costs nothing) and the last one held
/// at `q0`'s, inside each point's lo..hi. `hold`: the weight on `q0` from `from` m on.
fn solve(nodes: &[Node], start: f32, q0: &[f32], hold: f32, from: f32) -> Vec<f32> {
    let n = nodes.len();
    let h = STEP as f64;
    if n < 4 {
        return q0.to_vec();
    }
    // the symmetric five-band matrix (diagonal, next, one after) and right side
    let mut m = vec![[0.0f64; 3]; n];
    let mut b = vec![0.0f64; n];
    for i in 1..n - 1 {
        let (k, v) = (nodes[i].k as f64, nodes[i].v as f64);
        let w = (v * v / (nodes[i].a as f64).max(1.0)).powi(2) * h;
        let c = [1.0 / (h * h), k * k - 2.0 / (h * h), 1.0 / (h * h)];
        for r in 0..3 {
            for s in r..3 {
                m[i - 1 + r][s - r] += w * c[r] * c[s];
            }
        }
        if i as f32 * STEP >= from {
            m[i][0] += hold as f64 * h;
            b[i] += hold as f64 * h * q0[i] as f64;
        }
    }
    for i in 0..n - 1 {
        m[i][0] += 1.0 / h;
        m[i + 1][0] += 1.0 / h;
        m[i][1] -= 1.0 / h;
    }
    // -1 / 1: held at lo / hi, 2: given
    let mut on = vec![0i8; n];
    let mut q: Vec<f64> = q0.iter().map(|&x| x as f64).collect();
    q[0] = start as f64;
    (on[0], on[n - 1]) = (2, 2);
    for _ in 0..40 {
        for i in 0..n {
            match on[i] {
                -1 => q[i] = nodes[i].lo as f64,
                1 => q[i] = nodes[i].hi as f64,
                _ => {}
            }
        }
        band(&m, &b, &on, &mut q);
        let mut changed = false;
        for i in 1..n - 1 {
            let (lo, hi) = (nodes[i].lo as f64, nodes[i].hi as f64);
            let new = if on[i] == 0 {
                if q[i] < lo - 1e-4 { -1 } else if q[i] > hi + 1e-4 { 1 } else { 0 }
            } else {
                // still pressed against it?
                let at = |j: usize, k: usize| m[j][k] * q[j + k];
                let mut g = at(i, 0) - b[i];
                for k in 1..3 {
                    if i + k < n { g += at(i, k) }
                    if i >= k { g += m[i - k][k] * q[i - k] }
                }
                if g * on[i] as f64 > 0.0 { 0 } else { on[i] }
            };
            changed |= new != on[i];
            on[i] = new;
        }
        if !changed {
            break;
        }
    }
    (0..n).map(|i| if on[i] == 2 { q[i] as f32 } else { (q[i] as f32).clamp(nodes[i].lo, nodes[i].hi.max(nodes[i].lo)) }).collect()
}

/// Solves the five-band system for the points not held (`on` 0), the others
/// as they are in `q`.
fn band(m: &[[f64; 3]], b: &[f64], on: &[i8], q: &mut [f64]) {
    let n = m.len();
    let free = |i: usize| on[i] == 0;
    let (mut d, mut l1, mut l2, mut y) = (vec![1.0f64; n], vec![0.0f64; n], vec![0.0f64; n], vec![0.0f64; n]);
    for i in 0..n {
        if !free(i) {
            y[i] = 0.0;
            continue;
        }
        let mut r = b[i];
        for k in 1..3 {
            if i + k < n && !free(i + k) { r -= m[i][k] * q[i + k] }
            if i >= k && !free(i - k) { r -= m[i - k][k] * q[i - k] }
        }
        let a1 = if i >= 1 && free(i - 1) { m[i - 1][1] } else { 0.0 };
        let a2 = if i >= 2 && free(i - 2) { m[i - 2][2] } else { 0.0 };
        l2[i] = if i >= 2 { a2 / d[i - 2] } else { 0.0 };
        l1[i] = if i >= 1 { (a1 - if i >= 2 { l2[i] * l1[i - 1] * d[i - 2] } else { 0.0 }) / d[i - 1] } else { 0.0 };
        d[i] = m[i][0] - if i >= 1 { l1[i] * l1[i] * d[i - 1] } else { 0.0 } - if i >= 2 { l2[i] * l2[i] * d[i - 2] } else { 0.0 };
        y[i] = r - if i >= 1 { l1[i] * y[i - 1] } else { 0.0 } - if i >= 2 { l2[i] * y[i - 2] } else { 0.0 };
    }
    let mut x = vec![0.0f64; n];
    for i in (0..n).rev() {
        if free(i) {
            x[i] = y[i] / d[i] - if i + 1 < n { l1[i + 1] * x[i + 1] } else { 0.0 } - if i + 2 < n { l2[i + 2] * x[i + 2] } else { 0.0 };
            q[i] = x[i];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn road(k: impl Fn(f32) -> f32) -> impl Fn(f32) -> Node {
        move |d| Node { k: k(d), lo: -5.0, hi: 5.0, v: 50.0, a: 15.0 }
    }

    /// Driven along for `secs` at 50 m/s, the car on its plan.
    fn drive(p: &mut Plan, y0: f32, secs: f32, gates: &[Gate], k: impl Fn(f32) -> f32) -> Vec<f32> {
        let (mut d, mut y, dt) = (0.0f32, y0, 0.01f32);
        let mut out = vec![];
        for _ in 0..(secs / dt) as usize {
            p.step(d, 5000.0, y, 0.0, 50.0, 1.0, gates, dt, road(&k));
            d += 50.0 * dt;
            y = p.offset(d);
            out.push(y);
        }
        out
    }

    #[test]
    fn a_free_car_plans_the_line() {
        let q = drive(&mut Plan::default(), 0.0, 6.0, &[], |d| (d / 60.0).sin() / 100.0);
        assert!(q.iter().all(|y| y.abs() < 1e-4));
    }

    #[test]
    fn an_offset_stays_until_the_road_takes_it() {
        // a corner whose apex is at the line's left edge
        let road = |d: f32| {
            let c = d > 600.0 && d < 900.0;
            Node { k: if c { 1.0 / 120.0 } else { 0.0 }, lo: -5.0, hi: if (700.0..800.0).contains(&d) { 0.2 } else { 5.0 }, v: 50.0, a: 15.0 }
        };
        let (mut p, mut y, mut q) = (Plan::default(), 3.0, vec![]);
        for i in 0..1800 {
            let d = i as f32 * 0.5;
            p.step(d, 5000.0, y, 0.0, 50.0, 1.0, &[], 0.01, road);
            y = p.offset(d);
            q.push(y);
        }
        // along the straight little pulls it back
        assert!(q[100] > 2.5, "{}", q[100]);
        // the apex is met, and it does not go back out after
        assert!(q[1500] <= 0.201 && q[1500] > -1.0, "{}", q[1500]);
        assert!(q[1799] < 0.2, "{}", q[1799]);
        // no jump from one plan to the next
        assert!(q.windows(2).all(|w| (w[1] - w[0]).abs() < 0.05));
    }

    #[test]
    fn a_gate_is_kept_and_the_road_too() {
        let g = Gate { x0: 60.0, x1: 200.0, to: 2.5, left: true };
        let mut p = Plan::default();
        p.step(0.0, 5000.0, 0.0, 0.0, 50.0, 1.0, &[g], 0.01, road(|_| 0.0));
        assert!((100..200).all(|d| p.offset(d as f32) >= 2.49));
        assert!(p.offset(8.0) < 0.5);
        let g = Gate { to: 9.0, ..g };
        let mut p = Plan::default();
        p.step(0.0, 5000.0, 0.0, 0.0, 50.0, 1.0, &[g], 0.01, road(|_| 0.0));
        assert!((0..300).all(|d| p.offset(d as f32) <= 5.001));
    }

    #[test]
    fn it_starts_at_the_car_only_when_that_is_far_off_for_long() {
        let mut p = Plan::default();
        p.step(0.0, 5000.0, 0.0, 0.0, 50.0, 1.0, &[], 0.01, road(|_| 0.0));
        // 1 m off: the plan stays
        for i in 1..200 {
            p.step(i as f32 * 0.5, 5000.0, 1.0, 0.0, 50.0, 1.0, &[], 0.01, road(|_| 0.0));
        }
        assert!(p.offset(100.0).abs() < 1e-3);
        // 3 m off: after 0.665 s it starts there
        for i in 200..300 {
            p.step(i as f32 * 0.5, 5000.0, 3.0, 0.0, 50.0, 1.0, &[], 0.01, road(|_| 0.0));
        }
        assert!((p.offset(150.0) - 3.0).abs() < 0.05, "{}", p.offset(150.0));
    }
}
