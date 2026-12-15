//! Numeric cross-check of the racecraft port (racecraft.rs) against the
//! game's code (test only).
//!
//! The game side (20261209; docs/AI_PARITY.md "Racecraft"):
//!   - FUN_14279fbd0: d = b - a in spline fractions; > 0.5 (DAT_1434916f8)
//!     -> d - 1 (DAT_143491738), < -0.5 (DAT_143542b90) -> d + 1
//!     (DAT_143484ff8); x the spline's length for metres;
//!   - FUN_1427923b0: the body gap |d| x len - (my front + his rear) when he
//!     is ahead (snapshot +0x2c / +0x30), else (his front + my rear); the
//!     side test (G+0x1f5 = 1): (my hw + his hw) x min(0.98 (DAT_143513904),
//!     G+0x1fc 0.9) <= |lat - lat| (+0x34, +0x3c); alongside when the gap
//!     <= 0 and (that or alongside already), or alongside already, apart,
//!     and the gap < (0.2 (DAT_14348f5ec) when the driver value >= 0.5
//!     (FUN_14279ad40, DAT_14348100c), else 0.05 (DAT_14349a624)) x the
//!     front car's speed (+0x28); the horizon 1.2 (DAT_14349ac98) x v /
//!     max(mu x 9.81 (DAT_14357b868), 1), < 2.5 -> 2.5 (DAT_1434c85f4), >
//!     4.5 -> 4.5 (DAT_1460465f4); the reach FUN_14279f5f0 (max(v x 0.1
//!     (DAT_143481004), 5 (DAT_14349a694)) + closing) x 4 (DAT_1434b22bc),
//!     x 2 (DAT_14348102c) attacking, at least 20 (DAT_143481070);
//!   - FUN_14279bbb0: |lat_a - lat_b| - (hw_a + hw_b);
//!   - FUN_14279b510: (G+0x1dc 0.65 - G+0x1d8 0.3) x clamp01(value) + 0.3;
//!   - FUN_142793b50 / FUN_142791090: the gate (his hw + clearance + my hw)
//!     x side + his lateral, side = +1 unless my lateral < his.
//!
//! What is checked: each of those against an f64 transcription on a grid
//! of sample states, and `decide` on sample traffic: a lone car, a car
//! alongside either side, a slower car ahead with and without room beside
//! it, a car behind, a car out of reach, the alongside hysteresis.
//!
//! `cargo test --release aipassxc -- --include-ignored --nocapture`

use super::*;

fn close(a: f32, b: f64, what: &str) {
    let tol = 1e-5 * b.abs().max(1.0);
    assert!(((a as f64) - b).abs() <= tol, "{what}: port {a} game {b}");
}

fn g_wrap(a: f64, b: f64) -> f64 {
    let mut d = b - a;
    if 0.5 < d {
        d += -1.0;
    }
    if d < -0.5 {
        return d + 1.0;
    }
    d
}
fn g_reach(closing: f64, v: f64, att: bool) -> f64 {
    let r = ((v * 0.1f32 as f64).max(5.0) + closing) * 4.0;
    (r * if att { 2.0 } else { 1.0 }).max(20.0)
}
fn g_horizon(v: f64, mu: f64) -> f64 {
    let t = v * 1.2f32 as f64 / (mu * 9.81f32 as f64).max(1.0);
    if t < 2.5 { 2.5 } else if 4.5 < t { 4.5 } else { t }
}
fn g_clear(value: f64) -> f64 {
    (0.65f32 as f64 - 0.3f32 as f64) * value.clamp(0.0, 1.0) + 0.3f32 as f64
}

fn snap(s: f32, lat: f32, v: f32) -> Snap {
    Snap { pos: Vec3::new(lat, 0.0, s), s, v, lat, hw: 1.0, front: 2.4, rear: 2.2, mu: 1.4, edge_l: 6.0, edge_r: 6.0 }
}

#[test]
fn aipassxc_formulas() {
    let len = 4863.0f32;
    for &a in &[0.0f32, 10.0, 2400.0, 4800.0] {
        for &b in &[0.0f32, 5.0, 2431.0, 2432.0, 4850.0] {
            let g = g_wrap(a as f64 / len as f64, b as f64 / len as f64) * len as f64;
            close(wrap_ds(a, b, len), g, "wrap_ds");
        }
    }
    for &v in &[0.0f32, 12.0, 40.0, 50.0, 80.0] {
        for &c in &[0.0f32, 0.5, 3.0, 12.0] {
            for att in [false, true] {
                close(reach(c, v, att).max(ENGAGE_MIN), g_reach(c as f64, v as f64, att), "reach");
            }
        }
        for &mu in &[0.05f32, 0.76, 1.4, 2.2] {
            close(horizon(v, mu), g_horizon(v as f64, mu as f64), "horizon");
        }
    }
    for &x in &[-0.5f32, 0.0, 0.3, 0.5, 1.0, 1.7] {
        close(clearance(x), g_clear(x as f64), "clearance");
    }
    let (a, b) = (snap(100.0, 0.5, 40.0), snap(104.0, -1.2, 38.0));
    close(flank_gap(&a, &b), (0.5f64 - -1.2f64).abs() - 2.0, "flank_gap");
    // ahead: my front + his rear; behind: his front + my rear
    close(body_gap(4.0, &a, &b), 4.0 - (2.4 + 2.2), "body_gap ahead");
    close(body_gap(-4.0, &a, &b), 4.0 - (2.4 + 2.2), "body_gap behind");
    // apart across: 1.8 m >= 2 x 0.9
    assert!(side_clear(&snap(0.0, 0.0, 0.0), &snap(0.0, 1.8, 0.0)));
    assert!(!side_clear(&snap(0.0, 0.0, 0.0), &snap(0.0, 1.79, 0.0)));
    // alongside: overlap + apart; overlap + already; a small gap only when already
    assert!(alongside(-1.0, true, false, 40.0, 0.5));
    assert!(!alongside(-1.0, false, false, 40.0, 0.5));
    assert!(alongside(-1.0, false, true, 40.0, 0.5));
    assert!(alongside(7.9, true, true, 40.0, 0.5)); // 0.2 x 40 = 8 m
    assert!(!alongside(8.1, true, true, 40.0, 0.5));
    // below a driver value of 0.5: 0.05 x 40 = 2 m
    assert!(alongside(1.9, true, true, 40.0, 0.4));
    assert!(!alongside(2.1, true, true, 40.0, 0.4));
    assert!(!alongside(0.5, true, false, 40.0, 0.5));
    // the gate: my side of him by both half widths and the clearance
    let me = snap(0.0, 2.0, 30.0);
    let him = snap(1.0, -0.5, 30.0);
    close(gate(&me, &him, 1.0, 0.475), -0.5 + (1.0 + 0.475 + 1.0), "gate left");
    close(gate(&me, &him, -1.0, 0.475), -0.5 - (1.0 + 0.475 + 1.0), "gate right");
}

#[test]
fn aipassxc_decide() {
    let len = 4863.0f32;
    let clear = clearance(DRIVER_VALUE);
    let dt = 1.0 / 120.0;
    // a lone car: its own line, nothing ahead
    let mut recs = Vec::new();
    let o = decide(&[snap(100.0, 0.0, 40.0)], 0, 0.0, len, &mut recs, dt);
    assert_eq!(o.lat, 0.0);
    assert!(o.ahead.is_none());
    // a car alongside on my right (lat -) a little apart: gate keeps me left
    let cars = [snap(100.0, 0.3, 40.0), snap(101.0, -1.6, 40.0)];
    let mut recs = Vec::new();
    let o = decide(&cars, 0, 0.0, len, &mut recs, dt);
    assert_eq!(recs[1].class, Class::Alongside);
    assert!((o.lat - (-1.6 + 2.0 + clear)).abs() < 1e-5, "alongside gate {}", o.lat);
    // ... and on my left
    let cars = [snap(100.0, -0.3, 40.0), snap(99.0, 1.6, 40.0)];
    let mut recs = Vec::new();
    let o = decide(&cars, 0, 0.0, len, &mut recs, dt);
    assert!((o.lat - (1.6 - 2.0 - clear)).abs() < 1e-5, "alongside gate {}", o.lat);
    // the hysteresis: alongside already, now 3 m clear along at 40 m/s
    // (< 0.2 x 40) and apart across: still alongside
    let cars = [snap(100.0, 1.0, 40.0), snap(107.6, -1.0, 40.0)];
    let o = decide(&cars, 0, 0.0, len, &mut vec![Rec::default(), Rec { class: Class::Alongside, side: 1.0, ..Rec::default() }], dt);
    assert!(o.lat >= -1.0 + 2.0 + clear - 1e-5);
    // a slower car ahead on the line with the road wide: attack beside it
    let cars = [snap(100.0, 0.0, 45.0), snap(130.0, 0.0, 38.0)];
    let mut recs = Vec::new();
    let o = decide(&cars, 0, 0.0, len, &mut recs, dt);
    assert_eq!(recs[1].class, Class::Attack);
    assert!((o.lat.abs() - (2.0 + clear)).abs() < 1e-5, "attack offset {}", o.lat);
    // not yet clear of him: still slows to keep half the follow gap
    let (d, vb) = o.ahead.expect("attack: ahead");
    assert!((vb - 38.0).abs() < 1e-5 && (d - (30.0 - 4.6 - follow_gap(45.0) * 0.5)).abs() < 1e-4);
    // the same with no room beside him: follow at the follow gap
    let mut narrow = cars;
    for c in narrow.iter_mut() {
        c.edge_l = 1.2;
        c.edge_r = 1.2;
    }
    let mut recs = Vec::new();
    let o = decide(&narrow, 0, 0.0, len, &mut recs, dt);
    assert_eq!(recs[1].class, Class::Follow);
    let (d, _) = o.ahead.expect("follow: ahead");
    assert!((d - (30.0 - 4.6 - follow_gap(45.0))).abs() < 1e-4);
    assert!(o.lat.abs() <= 0.2 + 1e-5);
    // a car behind (faster): ignored
    let cars = [snap(100.0, 0.0, 40.0), snap(80.0, 0.0, 50.0)];
    let mut recs = Vec::new();
    let o = decide(&cars, 0, 0.0, len, &mut recs, dt);
    assert_eq!(recs[1].class, Class::Ignore);
    assert!(o.ahead.is_none() && o.lat == 0.0);
    // a car far ahead, barely slower: out of reach (reach (5 + 1) x 4 = 24 m)
    let cars = [snap(100.0, 0.0, 40.0), snap(160.0, 0.0, 39.0)];
    let mut recs = Vec::new();
    let o = decide(&cars, 0, 0.0, len, &mut recs, dt);
    assert_eq!(recs[1].class, Class::Ignore);
    assert!(o.ahead.is_none());
    // across the line: the car 10 m ahead past the start is ahead
    let cars = [snap(len - 5.0, 0.0, 40.0), snap(5.0, 0.0, 30.0)];
    let mut recs = Vec::new();
    decide(&cars, 0, 0.0, len, &mut recs, dt);
    assert_ne!(recs[1].class, Class::Ignore);
}
