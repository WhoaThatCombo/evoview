//! Numeric cross-check of the game AI port (aidrv.rs) against the game's
//! code (test only).
//!
//! The game side (20261209, the 20260907 twins in brackets; the whole
//! pipeline in docs/AI_PARITY.md):
//!   - the corner speed FUN_142b4f260 [FUN_14287d7e0]: sqrt(R x 9.806 x
//!     (tan(camber) + mu)), 0 when the sum is not positive; the lateral g
//!     used [FUN_14287d770]: (v^2 / R) / 9.806 - tan(camber);
//!   - the push scaling FUN_1424b66a0 [FUN_1424771c0]: v x sqrt(pow(push,
//!     1.7) x global +0x74 [+0x5c]); 20261209's ctor FUN_14255f800 writes
//!     0.95 there (20260907 FUN_1423cb310: 1.0);
//!   - the steering gain [FUN_1424776f0]: |1 / ((steer_lock / steerRatio) x
//!     0.028)|; the target [FUN_14226e440]: asin(x / sqrt(x^2 + z^2)) x
//!     that x global +0x70 [+0x54] (7.0); the PID [FUN_1427659e0]: err =
//!     set - measured, i += err dt, kp err + ki i + kd (err - prev) / dt;
//!     the steering [FUN_142278940] runs it (0, target) with kp 0.67 x
//!     steer_gain, kd 0.03; its slip window: lo / hi = ((a -+ 1.05 peak) x
//!     |ratio| / (0.028 W)) / steer_lock + prev, a the more loaded front
//!     tyre's slip angle in degrees (signed against the steer);
//!   - the radius [FUN_14233fa20]: spacing clamp01((R / (|offset x 0.45| +
//!     1) - 20) / 55) x 12 + 8 m, the circle through the points at -s, 0,
//!     +s: |P3 - P1| / (2 sin(pi - acos(cos))), 10000 in line;
//!   - the lateral g [FUN_1423b1f50]: <= 22.222223 m/s the low plateau,
//!     above (pow((v - 22.222223) / 100, 1.5) x (aero - 1) + 1) x low; with
//!     a lateral curve, curve(v) / 9.806 x 0.89;
//!   - the braking run [FUN_14226cc70]: steps 1 / 2 / 3 / 4 / 6 m below 10
//!     / 50 / 100 / 150 / 300 m; at each point the corner speed (R x +0x74,
//!     mu = lat g(v_sim) x grip x tyres_hint) pushed as above; the
//!     deceleration min(cap, sqrt(mu^2 - lat^2) / mu x brake g) x the
//!     brake multiplier (+0x20: pedals.brake_hint, else 0.7) plus grade x
//!     g, floored at 0; v -= dec x ds / v.
//!
//! What is checked: each of those against this file's own f64
//! transcription on a grid of sample states (relative 1e-4), the port's
//! steering target and braking run on synthetic lines (a straight into a
//! circle of known radius), and (ignored: needs the game's content.kspkg,
//! EVOVIEW_PKG overrides the path) Imola's line payloads and the six
//! parity cars' .aicardata: the payload count against the line's points,
//! the three-point radius against the payload's own, per car the corner
//! speeds the port plans.
//!
//! `cargo test --release aidrvxc -- --include-ignored --nocapture`

use super::*;

fn close(a: f32, b: f64, what: &str) {
    let tol = 1e-4 * b.abs().max(1.0);
    assert!(((a as f64) - b).abs() <= tol, "{what}: port {a} game {b}");
}

// the game's formulas, transcribed again in f64 from the decompile
fn g_corner(r: f64, mu: f64, cam: f64) -> f64 {
    let s = cam.tan() + mu;
    if s <= 0.0 { 0.0 } else { (r * 9.806 * s).sqrt() }
}
fn g_lat(r: f64, v: f64, cam: f64) -> f64 {
    ((v * v) / r) / 9.806 - cam.tan()
}
fn g_push(v: f64, push: f64, k: f64) -> f64 {
    (push.powf(1.7) * k).sqrt() * v
}
fn g_steer_k(lock: f64, ratio: f64) -> f64 {
    (1.0 / ((lock / ratio) * 0.028)).abs()
}
fn g_spacing(r: f64, off: f64) -> f64 {
    ((r / ((off * 0.45).abs() + 1.0) - 20.0) / 55.0).clamp(0.0, 1.0) * 12.0 + 8.0
}
/// [FUN_14233fa20]'s circle in f64, the same steps (ground plane)
fn g_circ(p1: Vec3, p2: Vec3, p3: Vec3) -> f64 {
    let (ax, az) = (p1.x as f64 - p2.x as f64, p1.z as f64 - p2.z as f64);
    let (bx, bz) = (p3.x as f64 - p2.x as f64, p3.z as f64 - p2.z as f64);
    let c = ((ax * bx + az * bz) / ((ax * ax + az * az).sqrt() * (bx * bx + bz * bz).sqrt())).clamp(-1.0, 1.0);
    let s = (std::f64::consts::PI - c.acos()).sin();
    let chord = ((p3.x as f64 - p1.x as f64).powi(2) + (p3.z as f64 - p1.z as f64).powi(2)).sqrt();
    if s.abs() < 1e-6 { 10000.0 } else { (chord / (2.0 * s)).min(10000.0) }
}
fn g_latg(lo: f64, hi: f64, v: f64) -> f64 {
    if v <= 22.222223 { lo } else { (((v - 22.222223) / 100.0).powf(1.5) * (hi / lo - 1.0) + 1.0) * lo }
}

#[test]
fn aidrvxc_formulas() {
    for &r in &[12.0f32, 31.7, 55.0, 120.0, 400.0, 2500.0] {
        for &mu in &[0.3f32, 0.76, 1.1, 1.5, 2.2] {
            for &cam in &[-0.085f32, -0.02, 0.0, 0.03, 0.085] {
                close(corner_speed(r, mu, cam), g_corner(r as f64, mu as f64, cam as f64), "corner_speed");
                for &v in &[5.0f32, 22.0, 41.7, 70.0] {
                    close(lat_used(r, v, cam), g_lat(r as f64, v as f64, cam as f64), "lat_used");
                }
            }
        }
        for &off in &[-3.0f32, 0.0, 1.5] {
            close(radius_spacing(r, off), g_spacing(r as f64, off as f64), "radius_spacing");
        }
    }
    // a camber steeper than the grip: no speed
    assert_eq!(corner_speed(50.0, 0.05, -0.2), 0.0);
    for &push in &[0.8f32, 0.9, 1.0] {
        for &k in &[0.95f32, 1.0] {
            close(push_speed(50.0, push, k), g_push(50.0, push as f64, k as f64), "push_speed");
        }
    }
    // the six parity cars' steer_lock / steerRatio (carphys)
    for &(lock, ratio) in &[(258.0f32, 13.0f32), (504.0, 15.0), (495.0, 15.5), (450.0, 14.0), (410.0, 12.0), (450.0, 14.1)] {
        let w = lock / ratio;
        close(steer_k(w), g_steer_k(lock as f64, ratio as f64), "steer_k");
        // the slip window with the game's own ingredients
        for &(a, pk, prev) in &[(2.0f32, 6.0f32, 0.1f32), (-4.0, 5.0, -0.3), (7.0, 6.5, 0.5)] {
            let (lo, hi) = slip_window(prev, a, pk, w);
            let ga = -(a as f64);
            let k = g_steer_k(lock as f64, ratio as f64) * (ratio as f64).abs();
            let glo = ((ga - pk as f64 * 1.05) * k) / lock as f64 + prev as f64;
            let ghi = ((ga + pk as f64 * 1.05) * k) / lock as f64 + prev as f64;
            close(lo, glo, "slip lo");
            close(hi, ghi, "slip hi");
            // at the peak (along the steer) the window allows no more steer
            let (_, hi) = slip_window(prev, pk * 1.05, pk, w);
            assert!((hi - prev).abs() < 1e-5);
        }
    }
    // the PID: a run of measurements against the game's loop
    let mut p = Pid { kp: 0.67 * 0.9, ki: 0.0, kd: 0.03, ..Default::default() };
    let (mut gi, mut gprev) = (0.0f64, 0.0f64);
    for (k, m) in [0.2f32, 0.35, 0.1, -0.4, -0.05, 0.0].iter().enumerate() {
        let dt = 0.009 + 0.001 * k as f32;
        let out = p.step(0.0, *m, dt);
        let err = 0.0 - *m as f64;
        gi += err * dt as f64;
        let g = 0.67 * 0.9 * err + 0.0 * gi + 0.03 * (err - gprev) / dt as f64;
        gprev = err;
        close(out, g, "pid");
    }
    // the lateral g's plateau path
    let c = CarAi { lat_lo: 0.7612, lat_hi: 0.7422, ..CarAi::fallback() };
    let c2 = CarAi { lat_lo: 1.2896, lat_hi: 1.5074, ..CarAi::fallback() };
    for &v in &[0.0f32, 10.0, 22.2, 22.3, 40.0, 77.5, 90.0] {
        close(c.lat_g(v), g_latg(0.7612, 0.7422, v as f64), "lat_g mx5");
        close(c2.lat_g(v), g_latg(1.2896, 1.5074, v as f64), "lat_g");
    }
    // the curve path: x 0.89, linear between points, flat past the ends
    let c3 = CarAi { lat_curve: vec![(20.0, 15.3452), (21.0, 15.3452), (22.0, 15.7296), (31.0, 17.9296)], ..CarAi::fallback() };
    close(c3.lat_g(10.0), 15.3452 / 9.806 * 0.89, "lat curve below");
    close(c3.lat_g(21.5), (15.3452 + 15.7296) / 2.0 / 9.806 * 0.89, "lat curve mid");
    close(c3.lat_g(50.0), 17.9296 / 9.806 * 0.89, "lat curve above");
    // three points on a circle of radius r: exactly r
    for &r in &[30.0f32, 100.0, 750.0] {
        for &sp in &[8.0f32, 14.0, 20.0] {
            let th = sp / r;
            let p = |a: f32| Vec3::new(r * a.cos(), 3.0, r * a.sin());
            // the angle is near pi: f32 (the game's float too) carries
            // ~1e-3 of the radius at 750 m / 8 m spacing
            let (a, b, c) = (p(-th), p(0.0), p(th));
            let got = circum_radius(a, b, c) as f64;
            assert!((got - g_circ(a, b, c)).abs() <= 2e-3 * r as f64, "circum_radius {got} vs {}", g_circ(a, b, c));
            assert!((got - r as f64).abs() <= 2e-3 * r as f64, "circum_radius {got} vs {r}");
        }
    }
    assert_eq!(circum_radius(Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0), Vec3::new(0.0, 5.0, 20.0)), 10000.0);
}

/// A line: `straight` m along +z, then a left-hand arc of radius `r`
/// (about 1 m between points).
fn line(straight: f32, r: f32, arc: f32) -> Vec<Vec3> {
    let mut v: Vec<Vec3> = (0..straight as usize).map(|k| Vec3::new(0.0, 0.0, k as f32)).collect();
    let n = (arc * r) as usize;
    for k in 0..n {
        let a = k as f32 / r;
        // centre at (r, 0, straight): turning toward +x (the car's left
        // when facing +z with left = +x)
        v.push(Vec3::new(r - r * a.cos(), 0.0, straight + r * a.sin()));
    }
    // and back to the start the long way (closes the loop)
    let end = *v.last().unwrap();
    for k in 1..400 {
        v.push(end.lerp(Vec3::new(-50.0, 0.0, -50.0), k as f32 / 400.0));
    }
    v
}

fn ai_on(line: &[Vec3], camber: f32, car: CarAi) -> GameAi {
    let n = line.len();
    let pay = Payload { radius: vec![100.0; n], camber: vec![camber; n], grade: vec![0.0; n], grip: vec![1.0; n], side_n: vec![99.0; n], side_m: vec![99.0; n], moved: false };
    let mut g = GameAi::new(car, pay);
    g.push = 1.0;
    g.index(line);
    g
}

#[test]
fn aidrvxc_target_speed() {
    let car = CarAi { lat_lo: 1.38, lat_hi: 1.5074, ..CarAi::fallback() };
    for &(r, cam) in &[(60.0f32, 0.0f32), (100.0, 0.05), (220.0, -0.03)] {
        let l = line(400.0, r, 2.0);
        let g = ai_on(&l, cam, car.clone());
        // mid-arc
        let d = 400.0 + r * 1.0;
        let rr = g.radius3(&l, d);
        assert!((rr - r).abs() < 0.01 * r, "radius {rr} vs {r}");
        // what the corner speed reads (the payload's 100 m with EVOVIEW_AI_PAY_RADIUS)
        let rr = g.radius(&l, d);
        let v = 30.0;
        let want = g_push(g_corner(rr as f64, car.lat_g(v) as f64, cam as f64), 1.0, speed_k() as f64);
        close(g.corner(&l, d, car.lat_g(v), false), want, "target speed");
        // the braking run's: R x +0x74 too
        let want = g_push(g_corner(rr as f64 * speed_k() as f64, car.lat_g(v) as f64, cam as f64), 1.0, speed_k() as f64);
        close(g.corner(&l, d, car.lat_g(v), true), want, "brake-run corner speed");
    }
    // the steering target: a point 20 m ahead, 2 m left; facing +z, left +x
    let t = steer_target(Vec3::ZERO, Vec3::Z, Vec3::X, Vec3::new(2.0, 0.0, 20.0), 19.846);
    close(t, (2.0f64 / (404.0f64).sqrt()).asin() * g_steer_k(258.0, 13.0) * 7.0, "steer target");
}

#[test]
fn aidrvxc_brake_run() {
    let car = CarAi { lat_lo: 1.2, lat_hi: 1.3, brake_g: 1.3, brake_mult: 0.7, ..CarAi::fallback() };
    let r = 50.0f32;
    let l = line(400.0, r, 2.5);
    let g = ai_on(&l, 0.0, car.clone());
    // the game's loop again, in f64, on the port's own radius / payload reads
    let run = |d0: f32, v: f32| -> Option<(f64, f64)> {
        let mut best: Option<(f64, f64)> = None;
        let (mut vs, mut d) = (v as f64, 0.0f64);
        let k = speed_k() as f64;
        while vs > 0.0 && d < 300.0 {
            let ds = if d < 10.0 { 1.0 } else if d < 50.0 { 2.0 } else if d < 100.0 { 3.0 } else if d < 150.0 { 4.0 } else { 6.0 };
            let rr = g.radius(&l, d0 + d as f32) as f64 * k;
            let mu = car.lat_g(vs as f32) as f64;
            let vc = g_push(g_corner(rr, mu, 0.0), 1.0, k);
            if vc < vs && best.map_or(true, |b| vc < b.0) {
                best = Some((vc, d));
            }
            let lat = g_lat(rr, vs, 0.0);
            // [FUN_1423b1740] without a curve: sqrt(push) x caps[7] (push x
            // 1.5, the loader's global +0xd4) x grip x acceleration_G_braking;
            // x 9.806 x the brake multiplier 0.7 (no brake_hint)
            let caps7 = if fixes().brake_scale { 1.5 } else { 1.0 };
            let dec = if mu <= lat { 0.0 } else { (mu * mu - lat * lat).sqrt() / mu * caps7 * car.brake_g as f64 * 9.806 * 0.7 };
            vs -= dec.max(0.0) * (ds / vs);
            d += ds;
        }
        best
    };
    for &(d0, v) in &[(150.0f32, 60.0f32), (250.0, 45.0), (300.0, 40.0), (380.0, 25.0)] {
        // the target speed check off (read past the run)
        let port = g.brake_run(&l, d0, v, 999.0, 1e6);
        let game = run(d0, v);
        match (port, game) {
            (Some(p), Some(q)) => {
                close(p.0, q.0, "brake target");
                close(p.1, q.1, "brake distance");
            }
            (None, None) => {}
            (p, q) => panic!("brake run at {d0} m, {v} m/s: port {p:?} game {q:?}"),
        }
    }
    // far enough back nothing is close: no target; right at the corner a
    // car well over its speed must brake
    // (from 50 m: the start of the loop has its own corner behind it)
    assert!(g.brake_run(&l, 50.0, 30.0, 999.0, 1e6).is_none());
    let b = g.brake_run(&l, 395.0, 40.0, 999.0, 1e6).expect("must brake");
    // (the slowest point can be past the arc: the test line closes with a
    // tighter kink; the run keeps the minimum, as the game's does)
    assert!(b.0 < 40.0, "{b:?}");
}

/// The capabilities' braking multipliers and the brake multiplier as the
/// 20261209 loader sets them (0x1424cb84d..0x1424cb99b).
#[test]
fn aidrvxc_brake_factors() {
    let f = fixes();
    // no hint: 0.7, never capped
    let c = CarAi { brake_mult: 0.7, hint: false, ..CarAi::fallback() };
    assert_eq!(c.brake_mult_eff(), 0.7);
    // a hint above 0.93 (the M4 GT3's 1.142) is capped; one below is kept
    let m4 = CarAi { brake_mult: 1.142, hint: true, brake_curve: vec![(26.0, 7.6), (60.0, 28.0)], ..CarAi::fallback() };
    assert_eq!(m4.brake_mult_eff(), if f.hint_cap { 0.93 } else { 1.142 });
    let low = CarAi { brake_mult: 0.8, hint: true, ..CarAi::fallback() };
    assert_eq!(low.brake_mult_eff(), 0.8);
    // caps[7]: push x 0.9 with the curve, push x 1.5 without; x sqrt(push) x grip
    for &(push, grip) in &[(1.0f32, 1.0f32), (0.9, 0.98), (0.8, 1.02)] {
        let want = |k: f64| if f.brake_scale { (push as f64).sqrt() * push as f64 * k * grip as f64 } else { 1.0 };
        close(m4.brake_k(push, grip), want(0.9), "caps[7] with a curve");
        close(c.brake_k(push, grip), want(1.5), "caps[7] without");
    }
    println!("brake factors: {f:?}; M4 GT3 at 53 m/s plans {:.2} g (curve {:.2} g)",
        m4.brake_decel(53.0) * m4.brake_k(1.0, 1.0) * m4.brake_mult_eff() / G, m4.brake_decel(53.0) / G);
}

/// The steering's aim curve [FUN_1423b26d0], as the decompile writes it
/// (f64): h00 = (2t^3 - 3t^2) + 1, h01 = 3t^2 - 2t^3, h10 = (t^3 - 2t^2) +
/// t, h11 = t^3 - t^2; tangents normalised x k x |P1 - P0| and x (1 / k)
/// x |P1 - P0|.
#[test]
fn aidrvxc_hermite() {
    let game = |p0: [f64; 3], p1: [f64; 3], t0: [f64; 3], t1: [f64; 3], t: f64, k: f64| -> [f64; 3] {
        let d = ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2) + (p1[2] - p0[2]).powi(2)).sqrt();
        let n0 = 1.0 / (t0[0] * t0[0] + t0[1] * t0[1] + t0[2] * t0[2]).sqrt();
        let n1 = 1.0 / (t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]).sqrt();
        let a = t * 3.0 * t;
        let b = (t + t) * t;
        let c = t * t * t;
        let h11 = c - t * t;
        let bt = b * t;
        let h01 = a - bt;
        let h00 = (bt - a) + 1.0;
        let h10 = (c - b) + t;
        let mut o = [0.0; 3];
        for i in 0..3 {
            o[i] = t0[i] * n0 * k * d * h10 + h00 * p0[i] + h01 * p1[i] + n1 * t1[i] * (1.0 / k) * d * h11;
        }
        o
    };
    let v = |a: [f64; 3]| Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32);
    let cases = [
        ([0.0, 0.0, 0.0], [0.0, 0.0, 20.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]),
        ([1.0, 0.5, -2.0], [8.0, 0.2, 17.0], [0.1, 0.0, 1.0], [0.6, 0.0, 0.8]),
        ([100.0, 3.0, 50.0], [90.0, 3.5, 75.0], [0.0, 0.0, 2.0], [-0.9, 0.05, 0.4]),
    ];
    for (p0, p1, t0, t1) in cases {
        let d = (v(p1) - v(p0)).length();
        let got = hermite(v(p0), v(p1), v(t0), v(t1), d, HERMITE_T, HERMITE_K);
        let want = game(p0, p1, t0, t1, HERMITE_T as f64, HERMITE_K as f64);
        for i in 0..3 {
            close(got[i], want[i], "hermite aim");
        }
        // the ends: t = 0 the car, t = 1 the line point
        assert!((hermite(v(p0), v(p1), v(t0), v(t1), d, 0.0, HERMITE_K) - v(p0)).length() < 1e-4);
        assert!((hermite(v(p0), v(p1), v(t0), v(t1), d, 1.0, HERMITE_K) - v(p1)).length() < 1e-3);
    }
    // straight ahead on a straight line: no sideways, and with the tangent
    // scales 0.45 / (1 / 0.45) the point at t = 0.666 is only 44.4 % of the
    // way (h01 + 0.45 h10 + h11 / 0.45 = 0.44407): the game steers at a
    // point well short of the look-ahead
    let a = hermite(Vec3::ZERO, Vec3::new(0.0, 0.0, 30.0), Vec3::Z, Vec3::Z, 30.0, HERMITE_T, HERMITE_K);
    assert!(a.x.abs() < 1e-4 && (a.z - 13.322).abs() < 0.01, "{a:?}");
}

/// The 20261209 drive's wheelspin cap (FUN_1424d06a0 0x1424d0944..
/// 0x1424d0c7c and 0x1424d271c..), transcribed again in f64: per wheel B =
/// tyre+0x3b0 x (v / max(10, v)), non-finite -> 0, min(1, max(0, B)); per
/// axle the load-weighted mean (max(0, Fz) weights; the larger when they
/// sum to <= 1); the smoothing old + k (new - old), k = 1 - exp(-dt / 0.02)
/// when old < new else 1 - exp(-dt / 0.08); the cap 1 - (s - 0.06) x 30
/// clamped 0..1 past s = 0.06.
#[test]
fn aidrvxc_slip_cap() {
    let game_axle = |fz: [f64; 2], b: [f64; 2], v: f64| -> f64 {
        let vf = v / v.max(10.0);
        let c = |x: f64| { let y = x * vf; if y.is_finite() { y.max(0.0).min(1.0) } else { 0.0 } };
        let (a, bb) = (fz[0].max(0.0), fz[1].max(0.0));
        let s = a + bb;
        if s <= 1.0 { c(b[0]).max(c(b[1])) } else { (a * c(b[0]) + bb * c(b[1])) / s }
    };
    let game_smooth = |old: f64, new: f64, dt: f64| -> f64 {
        let k = if old < new { 1.0 - (-dt / 0.02).exp() } else { 1.0 - (-dt / 0.08).exp() };
        k * (new - old) + old
    };
    let game_cap = |s: f64| -> f64 { if 0.0 < s - 0.06 { (1.0 - (s - 0.06) * 30.0).max(0.0).min(1.0) } else { 1.0 } };
    for &(fz, b, v) in &[([3000.0, 3500.0], [0.05, 0.12], 30.0), ([0.2, 0.3], [0.4, -0.1], 25.0), ([4000.0, 100.0], [-0.3, 2.0], 6.0), ([2500.0, 2500.0], [f64::NAN, 0.08], 40.0)] {
        let got = axle_slip([fz[0] as f32, fz[1] as f32], [b[0] as f32, b[1] as f32], v as f32);
        close(got, game_axle(fz, b, v), "axle slip");
    }
    for &(o, n, dt) in &[(0.0, 0.1, 1.0 / 120.0), (0.1, 0.0, 1.0 / 120.0), (0.05, 0.05, 0.01), (0.3, 0.02, 1.0 / 360.0)] {
        close(slip_smooth(o as f32, n as f32, dt as f32), game_smooth(o, n, dt), "slip smoothing");
    }
    for s in [0.0, 0.05, 0.06, 0.07, 0.08, 0.0933, 0.1, 0.5] {
        close(slip_gas_cap(s as f32), game_cap(s), "gas cap");
    }
    // 6 % slip ratio leaves the gas alone, 9.33 % shuts it
    assert_eq!(slip_gas_cap(0.06), 1.0);
    assert!(slip_gas_cap(0.0934) < 1e-3);
}

/// The 20261209 yaw-rate steering term (FUN_1424cc2a0), transcribed again
/// in f64: blend = clamp01((v - 10) / 10); W = lock / |ratio| (degrees),
/// off unless blend > 0 and W > 0; r_des = v x the plan curvature, or (|d|^2
/// > 1 and |v| > 1) (d . perp(v)) x 2 v / |d|^2; delta = (|front mid - rear
/// mid| / v + (0.017453 x +0xb58) / (max(0.1, +0xbdc) x 9.806) x v) x (r_des
/// - r), clamped to +-W x 0.017453; returned delta x 57.2958 / W x blend.
#[test]
fn aidrvxc_yaw_term() {
    let game = |v: f64, lat: f64, d2: f64, rp: f64, r: f64, wb: f64, fs: f64, lf: f64, w: f64| -> f64 {
        let blend = ((v - 10.0) / 10.0).max(0.0).min(1.0);
        if !(0.0 < blend && 0.0 < w) {
            return 0.0;
        }
        let mut rd = rp;
        if 1.0 < d2 && 1.0 < v {
            rd = (lat * (v + v)) / d2;
        }
        let lim = w * 0.017453;
        let mut d = (wb / v + ((0.017453 * fs) / (lf.max(0.1) * 9.806)) * v) * (rd - r);
        if d < -lim {
            d = -lim;
        }
        if lim < d {
            d = lim;
        }
        ((d * 57.2958) / w) * blend
    };
    for &(v, lat, d2, rp, r, wb, fs, lf, w) in &[
        (40.0, 2.0, 700.0, 0.1, 0.05, 2.6, 3.65, 1.0, 17.0),
        (15.0, -1.5, 120.0, -0.2, -0.1, 2.4, 1.87, 1.3, 30.0),
        (25.0, 0.5, 0.5, 0.08, 0.0, 2.5, 3.88, 0.05, 34.0),
        (60.0, 30.0, 900.0, 0.0, -0.5, 2.6, 2.35, 1.6, 31.9),
        (8.0, 3.0, 50.0, 0.3, 0.0, 2.5, 3.65, 1.0, 30.0),
    ] {
        let got = yaw_term(v as f32, lat as f32, d2 as f32, rp as f32, r as f32, wb as f32, fs as f32, lf as f32, w as f32);
        close(got, game(v, lat, d2, rp, r, wb, fs, lf, w), "yaw term");
    }
    // a car already turning at the arc's rate gets nothing; under 10 m/s
    // the term is off
    assert!(yaw_term(30.0, 2.0, 400.0, 0.0, 2.0 * 60.0 / 400.0, 2.6, 3.65, 1.0, 17.0).abs() < 1e-5);
    assert_eq!(yaw_term(9.9, 2.0, 400.0, 0.0, 0.0, 2.6, 3.65, 1.0, 17.0), 0.0);
}

/// The 20261209 steady-state steering term (FUN_1424c9e10), transcribed
/// again in f64 in the game's own signs (curvature against the angles):
/// alpha_f = clamp(0.017453 x +0xb58 / (max(0.1, +0xbdc) x 9.806) x v x v x
/// k, +-peak_f); likewise alpha_r (+0xb5c, smoothed into +0xbd8); x = alpha_r
/// - L k; out = ((x - alpha_f) x 57.2958 / W - (theta + d_f k + x) x K) x
/// clamp((v - 10) / 10, 0, 1), W = kp x lock / |ratio|. Ours takes the
/// angles + = left with the curvature, so the game's theta = -ours and its
/// output = -ours (its steer is -PID).
#[test]
fn aidrvxc_ss_term() {
    let game_slip = |grad: f64, lf: f64, v: f64, k: f64, peak: f64| -> f64 {
        let a = ((0.017453 * grad) / (lf.max(0.1) * 9.806)) * v * v * k;
        let lo = if -peak <= a { a } else { -peak };
        if a <= peak { lo } else { peak }
    };
    let game = |v: f64, k: f64, l: f64, df: f64, theta_g: f64, ar: f64, af: f64, lock: f64, kp: f64, kk: f64| -> f64 {
        let w = kp * lock;
        if !(1.0 < v && 0.0 < w) {
            return 0.0;
        }
        let x = ar - l * k;
        let first = ((x - af) * 57.2958) / w;
        let blend = ((v - 10.0) / 10.0).min(1.0).max(0.0);
        (first - (theta_g + df * k + x) * kk) * blend
    };
    for &(grad, lf, v, k, peak) in &[(3.65, 1.0, 30.0, 0.01, 0.15), (1.87, 1.4, 50.0, -0.004, 0.1), (3.88, 0.05, 20.0, 0.05, 0.12), (2.41, 1.0, 40.0, -0.03, 0.08)] {
        close(ss_slip(grad as f32, lf as f32, v as f32, k as f32, peak as f32), game_slip(grad, lf, v, k, peak), "ss slip angle");
    }
    for &(v, k, l, df, th, ar, af, lock, kp, kk) in &[
        (30.0, 0.01, 2.6, 1.2, 0.05, 0.02, 0.03, 17.0, 0.67, 14.7),
        (45.0, -0.004, 2.45, 1.0, -0.02, -0.01, -0.015, 30.0, 0.8, 8.3),
        (15.0, 0.03, 2.5, 1.3, 0.2, 0.04, 0.05, 34.0, 0.6, 7.4),
        (8.0, 0.03, 2.5, 1.3, 0.2, 0.04, 0.05, 34.0, 0.6, 7.4),
    ] {
        let ours = ss_term(v as f32, k as f32, l as f32, df as f32, th as f32, ar as f32, af as f32, lock as f32, kp as f32, kk as f32);
        let g = game(v, k, l, df, -th, ar, af, lock, kp, kk);
        assert!((ours as f64 + g).abs() <= 1e-4 * g.abs().max(1.0), "ss term: ours {ours} game {g}");
    }
}

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

#[test]
#[ignore]
fn aidrvxc_pkg() {
    let pkg = pkg_path();
    let pts = crate::trackdrive::racing_line(&pkg, "imola");
    let pay = Payload::load(&pkg, "imola").expect("imola payloads");
    println!("imola: {} line points, {} payloads", pts.len(), pay.radius.len());
    assert_eq!(pts.len(), pay.radius.len());
    let rmin = pay.radius.iter().cloned().fold(f32::MAX, f32::min);
    let cmax = pay.camber.iter().map(|c| c.abs()).fold(0.0f32, f32::max);
    println!("  payload radius min {rmin:.1} m, |camber| max {cmax:.3} rad, grip {:.2}..{:.2}",
        pay.grip.iter().cloned().fold(f32::MAX, f32::min), pay.grip.iter().cloned().fold(0.0f32, f32::max));
    let mut g = GameAi::new(CarAi::fallback(), pay.clone());
    g.index(&pts);
    // the three-point radius against the payload's own where the line turns
    let mut ratios: Vec<f32> = (0..pts.len()).step_by(5).filter(|&j| pay.radius[j] < 300.0)
        .map(|j| g.radius3(&pts, g.s[j]) / pay.radius[j]).collect();
    ratios.sort_by(|a, b| a.total_cmp(b));
    let med = ratios[ratios.len() / 2];
    println!("  three-point / payload radius (payload < 300 m, {} points): median {med:.3}, 10% {:.3}, 90% {:.3}",
        ratios.len(), ratios[ratios.len() / 10], ratios[ratios.len() * 9 / 10]);
    assert!((0.8..1.25).contains(&med));
    for car in ["ks_bmw_m4_gt3", "ks_mazda_mx5_na", "ks_ferrari_288_gto", "ks_porsche_718_cayman_gt4_cs_mr", "ks_alfa_romeo_giulia_gtam", "ks_porsche_992_gt3_rs"] {
        let c = CarAi::load(&pkg, car).unwrap_or_else(|| panic!("{car}: no .aicardata"));
        let g = GameAi::new(c.clone(), pay.clone());
        let row: Vec<String> = [30.0f32, 60.0, 120.0, 250.0].iter().map(|&r| {
            let v = push_speed(corner_speed(r, c.lat_g(25.0), 0.0), 1.0, speed_k());
            format!("R{r:.0} {:.0}", v * 3.6)
        }).collect();
        println!("  {car}: lat g {:.3}/{:.3} (curve {}), brake {:.2} g x {:.3}, steer gain {:.2}; planned km/h {}",
            c.lat_lo, c.lat_hi, !c.lat_curve.is_empty(), c.brake_decel(40.0) / G, c.brake_mult, c.steer_gain, row.join(", "));
        assert!(c.lat_lo > 0.3 && c.brake_decel(40.0) > 5.0);
        // steer.front_slip_deg_per_g / rear_slip_deg_per_g (AI +0xb58 /
        // +0xb5c), 3.65 / 2.41 when the file has none (288 GTO, 718)
        let want = match car {
            "ks_bmw_m4_gt3" => (1.87, 1.39),
            "ks_mazda_mx5_na" => (3.35, 2.48),
            "ks_alfa_romeo_giulia_gtam" => (3.88, 2.88),
            "ks_porsche_992_gt3_rs" => (2.35, 1.59),
            _ => (3.65, 2.41),
        };
        println!("    slip deg / g front {:.2} rear {:.2}", c.front_slip, c.rear_slip);
        assert!((c.front_slip - want.0).abs() < 1e-3 && (c.rear_slip - want.1).abs() < 1e-3, "{car}");
        drop(g);
    }
}
