//! CSP's second traction control: electronics.ini [TRACTION_CONTROL_2] and its
//! [TC_CONTROLLER_n] (12 cars in the library). It works beside AC1's own.
//!
//! What CSP's wiki says ("Cars - Traction Control"): each controller looks a
//! number up in a LUT or a 2D table; with MODIFY_SLIP_INPUT=1 it changes the
//! goal slip, else the cut. What the cars' tables say: the cut's number is
//! the share of the throttle left (SLIP_DIFF_RATIO 1 -> 1, 1.2 -> 0), and
//! that ratio is the slip over the goal; STEER is the wheel's degrees.
//!
//! ⚠ Guesses: SCALE multiplies as MULT does, and nothing is cut while the
//! slip is under the goal - a car whose GAS table ends at 0.5 would else have
//! half its throttle for good. YAW_RATE is taken in rad/s. The slip is the
//! tyre's, not one from wheel speeds (USE_WHEEL_SPEED_SLIP).

use super::ini::Ini;

/// What the controllers read, by `input`.
pub type Inputs = [f32; 10];

fn input(name: &str) -> Option<usize> {
    ["SLIP_DIFF_RATIO", "GAS", "STEER", "LATG", "LONG", "YAW_RATE", "SPEED", "SPEED_KMH", "GEAR", "BRAKE"]
        .iter().position(|n| name.trim().eq_ignore_ascii_case(n))
}

#[derive(Clone, Debug)]
struct Ctrl {
    goal: bool,
    add: bool,
    x: usize,
    y: usize,
    /// columns, rows (one for a plain LUT) and the values, row by row
    xs: Vec<f32>,
    ys: Vec<f32>,
    v: Vec<f32>,
}

/// Where `x` falls among `at`: the point before it and the share of the next.
fn place(at: &[f32], x: f32) -> (usize, usize, f32) {
    let k = at.partition_point(|a| *a <= x);
    if k == 0 {
        (0, 0, 0.0)
    } else if k >= at.len() {
        (at.len() - 1, at.len() - 1, 0.0)
    } else {
        (k - 1, k, (x - at[k - 1]) / (at[k] - at[k - 1]).max(1e-9))
    }
}

impl Ctrl {
    fn at(&self, i: &Inputs) -> f32 {
        let (x0, x1, fx) = place(&self.xs, i[self.x]);
        let (y0, y1, fy) = place(&self.ys, i[self.y]);
        let n = self.xs.len();
        let row = |y: usize| self.v[y * n + x0] * (1.0 - fx) + self.v[y * n + x1] * fx;
        row(y0) * (1.0 - fy) + row(y1) * fy
    }

    fn apply(&self, to: f32, i: &Inputs) -> f32 {
        if self.add { to + self.at(i) } else { to * self.at(i) }
    }
}

/// A .2dlut: a line of columns, then each row's own value and its numbers.
fn table(t: &str) -> Option<(Vec<f32>, Vec<f32>, Vec<f32>)> {
    let mut lines = t.lines().map(|l| l.split(';').next().unwrap_or("")
        .split(|c: char| c == '|' || c.is_whitespace()).filter_map(|w| w.parse::<f32>().ok()).collect::<Vec<_>>())
        .filter(|l| !l.is_empty());
    let xs = lines.next()?;
    let (mut ys, mut v) = (Vec::new(), Vec::new());
    for l in lines {
        if l.len() != xs.len() + 1 {
            return None;
        }
        ys.push(l[0]);
        v.extend_from_slice(&l[1..]);
    }
    let up = |a: &[f32]| a.windows(2).all(|w| w[0] < w[1]);
    (!ys.is_empty() && up(&xs) && up(&ys) && v.iter().all(|x| x.is_finite())).then_some((xs, ys, v))
}

#[derive(Clone, Debug)]
pub struct Tc2(Vec<Ctrl>);

impl Tc2 {
    /// `text` / `lut`: a file of the car's data. None: no such TC, off, or a
    /// controller evoview cannot read (all or nothing).
    pub fn load(el: &Ini, text: &dyn Fn(&str) -> Option<String>, lut: &dyn Fn(&str) -> Vec<(f32, f32)>) -> Option<Tc2> {
        if el.f32_or("TRACTION_CONTROL_2", "ACTIVE", 0.0) == 0.0 {
            return None;
        }
        let mut out = Vec::new();
        for s in (0..).map(|n| format!("TC_CONTROLLER_{n}")).take_while(|s| el.has(s)) {
            let goal = el.f32_or(&s, "MODIFY_SLIP_INPUT", 0.0) != 0.0;
            let how = |k: &str| el.str_or(&s, k, "").trim().eq_ignore_ascii_case("ADD");
            let one = el.str_or(&s, "LUT", "");
            if !one.trim().is_empty() {
                let l = lut(&one);
                let x = input(&el.str_or(&s, "INPUT", ""))?;
                if l.is_empty() {
                    return None;
                }
                out.push(Ctrl { goal, add: how("COMBINATOR"), x, y: x, xs: l.iter().map(|p| p.0).collect(), ys: vec![0.0], v: l.iter().map(|p| p.1).collect() });
            }
            let two = el.str_or(&s, "2DLUT", "");
            if !two.trim().is_empty() {
                let (xs, ys, v) = table(&text(two.trim())?)?;
                out.push(Ctrl { goal, add: how("COMBINATOR_2D"), x: input(&el.str_or(&s, "2D_INPUT_X", ""))?, y: input(&el.str_or(&s, "2D_INPUT_Y", ""))?, xs, ys, v });
            }
        }
        (!out.is_empty()).then_some(Tc2(out))
    }

    /// The share of the throttle left at `slip` (a ratio) with the goal
    /// `goal`; `i[0]` is filled in here.
    pub fn gas(&self, slip: f32, goal: f32, mut i: Inputs) -> f32 {
        let goal = self.0.iter().filter(|c| c.goal).fold(goal, |g, c| c.apply(g, &i));
        if goal <= 0.0 || slip <= goal {
            return 1.0;
        }
        i[0] = slip / goal;
        let mut cut = self.0.iter().filter(|c| !c.goal).peekable();
        // (the first ADDs to nothing; one that starts by scaling scales all)
        let from = if cut.peek().map_or(false, |c| c.add) { 0.0 } else { 1.0 };
        cut.fold(from, |g, c| c.apply(g, &i)).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goal_and_cut() {
        let el = Ini::parse(b"[TRACTION_CONTROL_2]\nACTIVE=1\n\
            [TC_CONTROLLER_0]\nMODIFY_SLIP_INPUT=1\n2DLUT=a.2dlut\n2D_INPUT_X=STEER\n2D_INPUT_Y=LATG\nCOMBINATOR_2D=MULT\n\
            [TC_CONTROLLER_1]\nMODIFY_SLIP_INPUT=0\nLUT=c.lut\nINPUT=SLIP_DIFF_RATIO\nCOMBINATOR=ADD\n\
            [TC_CONTROLLER_2]\nMODIFY_SLIP_INPUT=0\nLUT=g.lut\nINPUT=GAS\nCOMBINATOR=SCALE\n");
        let text = |n: &str| (n == "a.2dlut").then(|| "\t-90\t0\t90\n-1\t0.5\t1\t0.5\n1\t0.5\t1\t0.5\n".to_string());
        let lut = |n: &str| if n == "c.lut" { vec![(0.0, 1.0), (1.0, 1.0), (1.2, 0.0)] } else { vec![(0.0, 1.0), (1.0, 0.5)] };
        let t = Tc2::load(&el, &text, &lut).unwrap();
        let i = |gas: f32, steer: f32| { let mut i = [0.0; 10]; i[1] = gas; i[2] = steer; i };
        // under the goal nothing; 1.1 x it, half the cut, halved by the gas
        assert_eq!(t.gas(0.05, 0.1, i(1.0, 0.0)), 1.0);
        assert!((t.gas(0.11, 0.1, i(1.0, 0.0)) - 0.25).abs() < 1e-3);
        assert!((t.gas(0.11, 0.1, i(0.0, 0.0)) - 0.5).abs() < 1e-3);
        // at 45 deg of wheel the goal is 0.075
        assert_eq!(t.gas(0.07, 0.1, i(1.0, 45.0)), 1.0);
        assert_eq!(t.gas(0.095, 0.1, i(1.0, 45.0)), 0.0);
        // a table that cannot be read: none at all
        assert!(Tc2::load(&el, &|_| None, &lut).is_none());
    }
}
