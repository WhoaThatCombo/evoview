//! Numeric cross-check of where a wheel's drive and brake torque react
//! (tyre force mode 2), against the game's 20261209 code (test only).
//!
//! The game side:
//!   - the wheel's spin is a scalar per tyre (tyre+0x3b8; 20260907 +0x388),
//!     stepped with the patch's -Fx R, the brake max(handbrake, ABS x
//!     brake) x sign(w) and the drive torque (undriven FUN_1426273f0,
//!     driven through the driveline FUN_142547d40; 20260907 FUN_142375a50 /
//!     FUN_1422e6120). The brake torque goes on no body: the tyre's main
//!     step (FUN_142624350; 20260907 FUN_142372970) and its force step
//!     (FUN_14261ca80; 20260907 FUN_14236b450) call the suspension only for
//!     its frame (vt+8), the patch speed (vt+0x18, the hub body's point
//!     velocity at the contact), the load (vt+0x20 at the contact), the
//!     aligning moment (vt+0x28), the surface drag (vt+0x48 / body
//!     vt+0x160) and the road force's split (FUN_14261c810 -> vt+0xc8).
//!     So the brake's and the drive's reactions both reach the bodies only
//!     as the patch force's moment about the hub, Fx x R;
//!   - the split (FUN_14261c810; 20260907 FUN_14236b1e0) asks tyre+0xaa8
//!     (the mode: 2, set by the Car ctor at 0x14244b0b7 and never written
//!     again) and tyre+0x8d8 (driven; 20260907 +0x870, written only by the
//!     drivetrain init FUN_1422e3430 from the traction type - 20260907
//!     car+0x2498 / +0x36e0 / +0x4928 / +0x5b70). Driven: the moment's part
//!     about the wheel frame's x (the spin axis) on the chassis (susp+8,
//!     body vt+0x180 addTorque), the rest on the hub; undriven: all on the
//!     hub. Nothing there looks at the brake, the latch (tyre+0x3f8) or the
//!     wheel's speed, so a driven wheel's brake torque reacts on the
//!     chassis like its drive torque, as through an inboard brake;
//!   - the suspension's vt+0xc8 (DW FUN_1426a17a0, strut FUN_1426ab850):
//!     the force on the hub body at its centre (vt+0x160: 20260907 slot
//!     0x138 -> FUN_1425279d0, dBodyAddForceAtRelPos, with a zero offset),
//!     torque1 on the hub (vt+0x180: 20260907 slot 0x158 -> FUN_1425281f0,
//!     dBodyAddTorque), torque2 on the chassis when non-zero.
//!
//! evoview departs in one place (rigcar `m2_held_hub`): a driven wheel held
//! by its brake (spin exactly 0 at the step's start) keeps the whole moment
//! on its hub; EVOVIEW_M2_HELD=game gives the game's routing for it too.
//!
//! What is checked (needs the game's content.kspkg; EVOVIEW_PKG overrides
//! the path, EVOVIEW_XCHECK_CARS=a,b the cars):
//!   - mode2xc_routing: each car held on its brakes on restxc's 10 % slope
//!     (3 s), launched from rest on the flat pad (4 s, full throttle) and
//!     braked to a stop from 120 km/h, every corner step's split against
//!     the transcription (squatxc `game_split`, mode 2, the game's driven
//!     flag) fed the rig's own hub, frame, contact and force: every step
//!     but a held driven wheel's must match (1e-5 of |r| |F|), and with
//!     EVOVIEW_M2_HELD=game every step; a held driven wheel's must match
//!     the game's undriven split (all on the hub). Each step's torques must
//!     also add up to r x F (nothing made or lost by the split). Printed:
//!     how many steps were held, and the drive / brake moment the chassis
//!     took about the driven spin axes;
//!   - mode2xc_settle: the same cars held on restxc's bank, warp and slope
//!     for 6 s with the old routing (all on the hub), the game's and the
//!     default; asserts the default comes to rest by 3 s.
//!
//! `cargo test --release mode2xc -- --include-ignored --nocapture`

use super::squatxc::{d3, game_split};
use super::{flat_pad, pad_roll, Controls, RigCar, SplitRec, DT};
use glam::{DMat3, Vec3};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// FWD (Mini, Golf GTI Mk1 strut), RWD (M4 GT3, MX-5 NA), AWD (RS 3)
fn cars() -> Vec<String> {
    crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_else(|_| {
        ["ks_mini_jcs_1990", "ks_volkswagen_golf_gti_mk1", "ks_bmw_m4_gt3", "ks_mazda_mx5_na", "ks_audi_rs_3_sportback"].map(str::to_string).to_vec()
    })
}

/// one scenario's records against the game
#[derive(Default)]
struct Tally {
    n: usize,
    held: usize,
    /// worst |rig - game| / (|r| |F|) over the steps that must match
    worst: f64,
    /// a held driven wheel against the game's undriven split
    worst_held_hub: f64,
    /// worst |hub + chassis - r x F| / (|r| |F|)
    worst_sum: f64,
    /// sum over steps of the chassis' moment about the driven spin axes,
    /// and the game's (N m, mean per step)
    m_chassis: f64,
    m_chassis_game: f64,
}

fn tally(p: &crate::carphys::Physics, recs: &[SplitRec], held_hub: bool) -> Tally {
    let mut t = Tally::default();
    for r in recs {
        let ax = r.k / 2;
        // susp+0xa8: minus the car data's staticCamber, negated on the right
        // (the game's odd suspensions; evoview's even k), as squatxc
        let sc = p.align_design[ax].map_or(p.geo[ax].static_camber, |a| a.0).to_radians() as f64;
        let a = if r.k % 2 == 0 { sc } else { -sc };
        let rot = DMat3::from_cols(d3(r.rot.x_axis), d3(r.rot.y_axis), d3(r.rot.z_axis));
        let (hub, at, f, fl) = (d3(r.hub), d3(r.at), d3(r.f_road), d3(r.f_load));
        let load = (at - hub).cross(fl);
        let scale = ((at - hub).length() * (f.length() + fl.length())).max(1.0);
        let (gh, gc) = game_split(rot, a, hub, at, f, 2, r.game_driven);
        let e = ((d3(r.t_hub) - (gh + load)).length() + (d3(r.t_chassis) - gc).length()) / scale;
        let sum = (d3(r.t_hub) + d3(r.t_chassis) - (at - hub).cross(f + fl)).length() / scale;
        t.worst_sum = t.worst_sum.max(sum);
        t.n += 1;
        if r.game_driven {
            t.m_chassis += r.t_chassis.dot(r.spin) as f64;
            t.m_chassis_game += gc.dot(d3(r.spin));
        }
        if r.game_driven && r.held && held_hub {
            t.held += 1;
            let (uh, uc) = game_split(rot, a, hub, at, f, 2, false);
            let eh = ((d3(r.t_hub) - (uh + load)).length() + (d3(r.t_chassis) - uc).length()) / scale;
            t.worst_held_hub = t.worst_held_hub.max(eh);
        } else {
            if r.game_driven && r.held {
                t.held += 1;
            }
            t.worst = t.worst.max(e);
        }
    }
    t
}

fn rig(p: &crate::carphys::Physics, held_hub: bool) -> RigCar {
    let mut rc = super::restxc::new_rig(p);
    rc.hub_torque_old = false;
    rc.m2_held_hub = held_hub;
    rc
}

/// (name, records) of the three scenarios
fn scenarios(p: &crate::carphys::Physics, held_hub: bool) -> Vec<(&'static str, Vec<SplitRec>)> {
    let mut out = Vec::new();
    let mut acc = 0.0;
    // held on the slope
    {
        let g = super::restxc::grounds(p).into_iter().find(|(n, _)| *n == "slope").unwrap().1;
        let mut rc = rig(p, held_hub);
        rc.auto_box = false;
        super::restxc::place_on(&mut rc, "slope");
        rc.split_rec = Some(Vec::new());
        for _ in 0..(3.0 / DT) as usize {
            rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        out.push(("held on the slope", rc.split_rec.take().unwrap_or_default()));
    }
    let g = flat_pad();
    // launch
    {
        let mut rc = rig(p, held_hub);
        rc.auto_box = true;
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        for _ in 0..(1.0 / DT) as usize {
            rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        rc.split_rec = Some(Vec::new());
        for _ in 0..(4.0 / DT) as usize {
            rc.step(&Controls { throttle: 1.0, analog: true, ..Default::default() }, DT, &g, &mut acc);
        }
        out.push(("launch", rc.split_rec.take().unwrap_or_default()));
    }
    // stop from 120 km/h
    {
        let mut rc = rig(p, held_hub);
        rc.auto_box = true;
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        for _ in 0..(1.0 / DT) as usize {
            rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        pad_roll(&mut rc, 120.0 / 3.6, 0.0);
        rc.split_rec = Some(Vec::new());
        for _ in 0..(6.0 / DT) as usize {
            rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        out.push(("stop from 120 km/h", rc.split_rec.take().unwrap_or_default()));
    }
    out
}

#[test]
#[ignore]
fn mode2xc_routing() {
    let pkg = pkg_path();
    let mut bad = Vec::new();
    for car in cars() {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        for held_hub in [true, false] {
            for (name, recs) in scenarios(&p, held_hub) {
                let t = tally(&p, &recs, held_hub);
                // (diagnostic) EVOVIEW_M2XC_HELD=1: every 40th held step
                if crate::envc::var_os("EVOVIEW_M2XC_HELD").is_some() {
                    for (i, r) in recs.iter().enumerate().filter(|(_, r)| r.held && r.game_driven).step_by(40) {
                        println!("HELD {car} {name} step {} k {} brake {:.0} Fx R {:+.0}", i / 4, r.k, r.brake, r.fx);
                    }
                }
                let per = |x: f64| x / t.n.max(1) as f64 * 4.0;
                println!("MODE2XC {car} {} {name}: {} corner steps, {} held driven; vs the game worst {:.1e}{}, sum vs r x F {:.1e}; chassis moment about the driven spin axes {:+.1} N m a corner (game {:+.1})",
                    if held_hub { "default" } else { "M2_HELD=game" }, t.n, t.held, t.worst,
                    if held_hub && t.held > 0 { format!(", held on the hub vs the game's undriven split {:.1e}", t.worst_held_hub) } else { String::new() },
                    t.worst_sum, per(t.m_chassis), per(t.m_chassis_game));
                if t.n == 0 || t.worst > 1e-5 || t.worst_held_hub > 1e-5 || t.worst_sum > 1e-5 {
                    bad.push(format!("{car} {name} held_hub {held_hub}: {:e} / {:e} / {:e} over {}", t.worst, t.worst_held_hub, t.worst_sum, t.n));
                }
            }
        }
    }
    assert!(bad.is_empty(), "the rig's routing differs from the game's: {bad:?}");
}

/// held on its brakes for 6 s: (at rest from, peak |v| / |w| after 3 s)
fn settle(p: &crate::carphys::Physics, ground: &str, g: &crate::trackdrive::Ground, old: bool, held_hub: bool) -> (f32, f32) {
    let mut rc = super::restxc::new_rig(p);
    rc.hub_torque_old = old;
    rc.m2_held_hub = held_hub;
    rc.low_hold = true;
    rc.auto_box = false;
    super::restxc::place_on(&mut rc, ground);
    let mut acc = 0.0;
    let (mut t_rest, mut late) = (0.0f32, 0.0f32);
    for i in 0..(6.0 / DT).round() as usize {
        rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, g, &mut acc);
        let t = (i + 1) as f32 * DT;
        let (v, w) = (rc.v.length(), rc.w.length());
        if v >= 0.005 || w >= 0.005 {
            t_rest = t;
        }
        if t > 3.0 {
            late = late.max(v.max(w));
        }
    }
    (t_rest, late)
}

#[test]
#[ignore]
fn mode2xc_settle() {
    let pkg = pkg_path();
    let mut bad = Vec::new();
    for car in cars() {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        for (name, g) in super::restxc::grounds(&p) {
            let mut s = Vec::new();
            for (label, old, held_hub) in [("old", true, true), ("game", false, false), ("default", false, true)] {
                let (t, late) = settle(&p, name, &g, old, held_hub);
                s.push(format!("{label} at rest from {t:.2} s (peak after 3 s {late:.4})"));
                if label == "default" && t > 3.0 {
                    bad.push(format!("{car} {name}"));
                }
            }
            println!("MODE2XC settle {car} {name}: {}", s.join(" | "));
        }
    }
    assert!(bad.is_empty(), "not at rest by 3 s: {bad:?}");
}

#[test]
fn mode2xc_split_sum() {
    // the split only moves the moment between hub and chassis: their sum
    // is r x F whatever the flag
    let r = Vec3::new(0.01, -0.31, 0.03);
    let (f, fl) = (Vec3::new(2500.0, 30.0, -4100.0), Vec3::new(10.0, 3900.0, 5.0));
    let spin = Vec3::new(0.999, 0.0436, 0.0).normalize();
    for driven in [false, true] {
        let (th, tc) = super::hub_moment_split(r, f, fl, spin, driven);
        let e = (d3(th) + d3(tc) - d3(r).cross(d3(f + fl))).length();
        assert!(e < 1e-3, "{driven}: {e}");
    }
}
