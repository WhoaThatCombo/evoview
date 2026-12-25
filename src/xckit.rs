//! What the cross-checks against the game (the *xc.rs modules) share.

use crate::carphys::Physics;
use crate::proto::fields;
use crate::rigcar::RigCar;
use crate::trackdrive::Ground;
use glam::Vec3;

/// The game's package: EVOVIEW_PKG, or where it is on the PC this is made on.
pub fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// The package and its stock cars (EVOVIEW_XCHECK_CARS=a,b: only those).
pub fn fleet() -> (std::path::PathBuf, Vec<String>) {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    (pkg, cars)
}

/// A rig of the car with its wheels where the data has them, no aero.
pub fn new_rig(p: &Physics) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    RigCar::new(p, centres, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3])
}

/// A ground of 0.25 m triangles over 24 x 24 m around the origin at
/// height f(x, z) (one tagged surface).
pub fn ground_of(f: impl Fn(f32, f32) -> f32) -> Ground {
    let (n, s) = (96usize, 0.25f32);
    let mut c = crate::track::Collision { surfaces: vec!["xc_asphalt".into()], ..Default::default() };
    let o = -(n as f32) * s * 0.5;
    for j in 0..=n {
        for i in 0..=n {
            let (x, z) = (o + i as f32 * s, o + j as f32 * s);
            c.verts.push([x, f(x, z), z]);
        }
    }
    for j in 0..n {
        for i in 0..n {
            let a = (j * (n + 1) + i) as u32;
            let (b, d, e) = (a + 1, a + n as u32 + 1, a + n as u32 + 2);
            c.tris.push([a, d, b]);
            c.tris.push([b, d, e]);
            c.tri_surf.push(0);
            c.tri_surf.push(0);
        }
    }
    Ground::new(&c, &[])
}

/// FUN_142a2b2f0: the game's curve lookup in f32, clamped at both ends; an
/// empty curve reads 0
pub fn lut(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        return 0.0;
    }
    if !(c[0].0 < x) {
        return c[0].1;
    }
    for i in 1..c.len() {
        if x <= c[i].0 {
            return ((c[i].1 - c[i - 1].1) * (x - c[i - 1].0)) / (c[i].0 - c[i - 1].0) + c[i - 1].1;
        }
    }
    c[c.len() - 1].1
}

/// The last field `want` of the message at a..b; 0 without one.
pub fn getf(d: &[u8], a: usize, b: usize, want: u32) -> f32 {
    let mut v = 0.0;
    fields(d, a, b, |f, x| {
        if f == want {
            v = x.f32();
        }
    });
    v
}

/// `getf`, None without one.
pub fn getf_opt(d: &[u8], a: usize, b: usize, want: u32) -> Option<f32> {
    let mut v = None;
    fields(d, a, b, |f, x| {
        if f == want {
            v = Some(x.f32());
        }
    });
    v
}

/// The first sub-message `want`, and all of them.
pub fn sub1(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut out = None;
    fields(d, a, b, |f, x| {
        if f == want && out.is_none() {
            out = x.range();
        }
    });
    out
}

pub fn subs(d: &[u8], a: usize, b: usize, want: u32) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    fields(d, a, b, |f, x| {
        if f == want {
            if let Some(r) = x.range() {
                out.push(r);
            }
        }
    });
    out
}
