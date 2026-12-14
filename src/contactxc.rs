//! Numeric cross-check of the tyre's contact - rigcar.rs `tyre_probes`
//! (with Ground::ray) and `Probes::load`, and the two lines of the tyre
//! step around them (the soft ground's rate / damping, the hub-lean gate)
//! - against the game's 20261209 code, transcribed here from the
//! decompile (test only).
//!
//! The game side, by function:
//!   - the casts FUN_142622d10: per probe i the hub-frame point
//!     (width x 0.85 x 0.5 x (i - 1), 0, (1 - 2 [i == 1]) x R x 0.1)
//!     (DAT_146049ff0 0.85, DAT_1434916f8 0.5, DAT_143481014 1.0f,
//!     DAT_1434b22a0 0.1; R = tyre+0x478) through the hub matrix
//!     (FUN_142b378e0) to +0xb18; the ray from it - R x down (down =
//!     -(the matrix's y row), FUN_142b32560 / FUN_142b37a20) along down
//!     (RayCaster vtable 0x14605c9e8 +8) into +0xb58 (point, normal +0xb70,
//!     hit flag +0xb90, collider +0xb88); no hit: point = start + (r0 + R)
//!     down, normal = -down; the middle probe's hit sets the surface record
//!     tyre+0x6d8 (collider vtable +8). Then, on the record held at that
//!     moment: y -= sinHeight (1 + cos(z sinLength) sin(x sinLength)) (f32),
//!     granularity: y -= 0.6 (0.005 (1 + sin x cos z) + 0.005 (1 + cos 5.8z
//!     sin 5.8x) + 0.01 (1 + cos 11.4z sin 11.4x)) (DAT_146049f70 0.005,
//!     DAT_146049fe0 0.6, DAT_14604a03c 5.8f, DAT_14604a05c 11.4f,
//!     DAT_14603e910 0.01), road_noise / road_features: y +=
//!     FUN_142b4e520(x, z, noise, features) (trackdrive::road_noise, shared).
//!   - the loads FUN_1426236f0: the soft branch (record +0x40 set, damping
//!     +0x2c != 0, tyre +0x30 / +0x31 clear: rate x 0.75 DAT_14604a130,
//!     damping x 5 DAT_14604a138, R = (r0 - R) / 0.75 + r0 DAT_1434bf940);
//!     sidewall = r0 - rimRadius (f32); per probe the reach R + gain x
//!     lateral deflection / sidewall x (0.5, 0, -0.5) x width
//!     (DAT_1434916f8 / DAT_143542b90), tip = start + reach down, depth =
//!     (point - tip) . normal clamped to 0 .. sidewall (+0xb30), the
//!     probe's contact start + (reach - depth) down (+0xb38), rim =
//!     max(rimRadius - (reach - depth), 0) x 400000 (DAT_14604a050), F =
//!     max(depth x rate + rim + damper, 0) (+0xc00), the damper
//!     FUN_14261eaf0 on every probe unless the damping mode (+0xc4) is 2,
//!     then on the middle one alone, with the depth's change since the
//!     last step (the other buffer, tyre+0x1158 flips each step); rim > 0:
//!     +0xdf8 += rim / (depth x rate + rim) x F.
//!   - the damper FUN_14261eaf0: c = FUN_142620400(depth, v) x f, f = 3
//!     in mode 2 (DAT_143481030) else 1 (DAT_143484ff8); a = c dt / (f m),
//!     m the hub body's mass (vtable +0x98; 20 with no body, DAT_143594a98);
//!     c v (a + 1) / (a^2 + a + 1). FUN_142620400 itself is the carcass's
//!     own row (sctm::Carcass::damp_coef, shared here).
//!   - the combine FUN_142623d90: sum <= 10 (DAT_14349a668): no contact
//!     (+0x1168 = 0), normal / point = the means of the probes that hit
//!     (FUN_142435070 adds, FUN_1426161a0 divides), none: -down and the
//!     middle start + R down; else the F-weighted depth (+0xe30), normal
//!     (+0xe18, not renormalised) and the point start1 + (R - depth) down
//!     (+0xe00), +0x538 = depth2 - depth0, +0x540 = FUN_142621230((sum
//!     w^2 - 1/3) x 1.5) = 1 + that (DAT_146049fc0, DAT_143481020), and
//!     load / rim share / 3 (DAT_14604a110).
//!   - the main step FUN_142624350 after them: deflection = (load - rim
//!     share) / rate (depth with no rate), <= 0: no load; the load goes on
//!     the hub along the raw normal, and the force step runs, only while
//!     contact and the hub's up has world y > 0.35 (DAT_146049fd0).
//!
//! `cargo test --release contactxc` (synthetic tyres); `cargo test
//! --release contactxc -- --ignored --nocapture` runs every car's tyre
//! sizes from the game's content.kspkg (EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::{tyre_probes, DT};
use crate::sctm::Sctm;
use crate::track::{Collision, SurfaceDef};
use crate::trackdrive::Ground;
use glam::{DVec3, Vec3};

// ---------------------------------------------------------------- world

/// One surface record as the tyre holds it (FUN_141585f60's copy).
#[derive(Clone, Copy, Default)]
struct Rec {
    sin_h: f32,
    sin_l: f32,
    gran: f32,
    noise: f32,
    feat: f32,
    damping: f32,
    free_roam: bool,
}

/// The same triangles for both sides: the game's ray against them, and
/// evoview's Ground built from them.
struct World {
    tris: Vec<([DVec3; 3], u16)>,
    recs: Vec<Rec>,
    creases: std::cell::OnceCell<Vec<(DVec3, DVec3)>>,
}

impl World {
    fn new(recs: Vec<Rec>) -> World {
        World { tris: Vec::new(), recs, creases: Default::default() }
    }

    fn quad(&mut self, a: DVec3, b: DVec3, c: DVec3, d: DVec3, s: u16) {
        self.tris.push(([a, b, c], s));
        self.tris.push(([a, c, d], s));
    }

    /// a plane y = y0 + gx x + gz z over x0..x1, z0..z1
    fn plane(&mut self, x0: f64, x1: f64, z0: f64, z1: f64, y0: f64, gx: f64, gz: f64, s: u16) {
        let p = |x: f64, z: f64| DVec3::new(x, y0 + gx * x + gz * z, z);
        self.quad(p(x0, z0), p(x0, z1), p(x1, z1), p(x1, z0), s);
    }

    /// The game's RayCaster: the first triangle along o + t d, t >= 0
    /// (Moller-Trumbore), its normal facing the ray.
    fn cast(&self, o: DVec3, d: DVec3) -> Option<(DVec3, DVec3, u16)> {
        let mut best: Option<(f64, DVec3, u16)> = None;
        for &([a, b, c], s) in &self.tris {
            let (e1, e2) = (b - a, c - a);
            let pv = d.cross(e2);
            let det = e1.dot(pv);
            if det.abs() < 1e-14 {
                continue;
            }
            let inv = 1.0 / det;
            let tv = o - a;
            let u = tv.dot(pv) * inv;
            if !(-1e-9..=1.0 + 1e-9).contains(&u) {
                continue;
            }
            let qv = tv.cross(e1);
            let v = d.dot(qv) * inv;
            if v < -1e-9 || u + v > 1.0 + 1e-9 {
                continue;
            }
            let t = e2.dot(qv) * inv;
            if t >= 0.0 && best.map_or(true, |b| t < b.0) {
                let mut n = e1.cross(e2).normalize();
                if n.dot(d) > 0.0 {
                    n = -n;
                }
                best = Some((t, n, s));
            }
        }
        best.map(|(t, n, s)| (o + d * t, n, s))
    }

    /// Is (x, z) within `tol` m of a crease - an edge where the surface or
    /// the plane changes? There the triangle a probe takes is decided by
    /// rounding (f64 in the game's ray, f32 here): both sides are right.
    fn near_crease(&self, x: f64, z: f64, tol: f64) -> bool {
        self.creases.get_or_init(|| self.find_creases()).iter().any(|&(p, q)| {
            let (dx, dz) = (q.x - p.x, q.z - p.z);
            let l2 = dx * dx + dz * dz;
            let t = if l2 > 0.0 { (((x - p.x) * dx + (z - p.z) * dz) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let (ex, ez) = (p.x + t * dx - x, p.z + t * dz - z);
            ex * ex + ez * ez < tol * tol
        })
    }

    fn find_creases(&self) -> Vec<(DVec3, DVec3)> {
        let key = |p: DVec3| ((p.x * 1e6).round() as i64, (p.y * 1e6).round() as i64, (p.z * 1e6).round() as i64);
        let mut edges: std::collections::HashMap<((i64, i64, i64), (i64, i64, i64)), Vec<(DVec3, u16)>> = Default::default();
        for &([a, b, c], s) in &self.tris {
            let n = (b - a).cross(c - a).normalize();
            for (p, q) in [(a, b), (b, c), (c, a)] {
                let (kp, kq) = (key(p), key(q));
                let k = if kp < kq { (kp, kq) } else { (kq, kp) };
                edges.entry(k).or_default().push((n, s));
            }
        }
        let un = |k: (i64, i64, i64)| DVec3::new(k.0 as f64, k.1 as f64, k.2 as f64) * 1e-6;
        edges.iter().filter(|(_, sides)| !(sides.len() == 2 && sides[0].1 == sides[1].1 && (sides[0].0 - sides[1].0).length() < 1e-9))
            .map(|(&(kp, kq), _)| (un(kp), un(kq))).collect()
    }

    fn ground(&self) -> Ground {
        let mut c = Collision::default();
        c.surfaces = (0..self.recs.len()).map(|i| format!("s{i}")).collect();
        for (t, s) in &self.tris {
            let base = c.verts.len() as u32;
            for p in t {
                c.verts.push([p.x as f32, p.y as f32, p.z as f32]);
            }
            c.tris.push([base, base + 1, base + 2]);
            c.tri_surf.push(*s);
        }
        let defs: Vec<SurfaceDef> = self.recs.iter().enumerate().map(|(i, r)| SurfaceDef {
            id: format!("s{i}"), grip: 1.0, sin_height: r.sin_h, sin_length: r.sin_l, granularity: r.gran,
            road_noise: r.noise, road_features: r.feat, damping: r.damping, free_roam: r.free_roam, ..Default::default()
        }).collect();
        Ground::new(&c, &defs)
    }
}

// ---------------------------------------------------------------- the game

/// What the three functions read off the tyre object.
#[derive(Clone)]
struct GTyre {
    /// +0x38 width, +0x3c the data's radius, +0x74 rimRadius (f32)
    width: f32,
    r0: f32,
    rim: f32,
    /// +0xd4 lateralFlexDepthGain, +0x5a8 the carcass's lateral deflection
    gain: f32,
    lat: f64,
    /// +0x478 the loads' radius, +0x4d8 the radial rate, +0x4e0 damping
    r: f64,
    rate: f64,
    c0: f64,
    /// the hub body's mass (vtable +0x98)
    mass: f64,
    /// +0x6d8 the surface record (index)
    surf: Option<u16>,
    /// the other buffer's depths (+0xb30 / +0xc20 / +0xd10 of last step)
    prev: [f64; 3],
}

#[derive(Clone, Copy, Default, Debug)]
struct GProbe {
    start: DVec3,
    p: DVec3,
    n: DVec3,
    hit: bool,
    depth: f64,
    f: f64,
}

#[derive(Clone, Copy, Debug)]
struct GOut {
    probes: [GProbe; 3],
    /// +0x1168 after the combine and the hub-lean gate of the main step
    contact: bool,
    load: f64,
    defl: f64,
    depth: f64,
    n: DVec3,
    at: DVec3,
    imo: f64,
    conc: f64,
    soft: bool,
}

/// One tyre step's contact, the game's way. `m` the hub matrix's rows
/// (x, y, z, position); `coef(depth, v, c0, rate)` FUN_142620400.
fn game_step(t: &mut GTyre, w: &World, m: [DVec3; 4], dt: f64, mode: u32, coef: &dyn Fn(f64, f64, f64, f64) -> f64) -> GOut {
    let [mx, my, mz, pos] = m;
    let down = -my;
    let mut pr = [GProbe::default(); 3];
    // FUN_142622d10
    for i in 0..3 {
        let lx = t.width as f64 * 0.85 * 0.5 * (i as f64 - 1.0);
        let one = (i == 1) as i32 as f32;
        let lz = (1.0f32 - (one + one)) as f64 * t.r * 0.1;
        let start = pos + mx * lx + mz * lz;
        let o = start + down * -t.r;
        let g = &mut pr[i];
        g.start = start;
        match w.cast(o, down) {
            Some((p, n, s)) => {
                g.p = p;
                g.n = n;
                g.hit = true;
                if i == 1 {
                    t.surf = Some(s);
                }
            }
            None => {
                g.p = start + down * (t.r0 as f64 + t.r);
                g.n = -down;
            }
        }
        if let Some(s) = t.surf {
            let rec = w.recs[s as usize];
            let (x, z) = (g.p.x as f32, g.p.z as f32);
            if rec.sin_h != 0.0 {
                let c = (z * rec.sin_l).cos();
                let sn = (x * rec.sin_l).sin();
                g.p.y -= (c * sn * rec.sin_h + rec.sin_h) as f64;
            }
            if rec.gran != 0.0 {
                let (k5, k6, k3) = (0.005f64, 0.6f64, 0.01f64);
                let mut y = g.p.y - ((x.sin() * z.cos()) as f64 * k5 + k5) * k6;
                y -= (((z * 5.8f32).cos() * (x * 5.8f32).sin()) as f64 * k5 + k5) * k6;
                g.p.y = y - (((z * 11.4f32).cos() * (x * 11.4f32).sin()) as f64 * k3 + k3) * k6;
            }
            if rec.feat > 0.0 || rec.noise > 0.0 {
                g.p.y += crate::trackdrive::road_noise(x, z, rec.noise, rec.feat) as f64;
            }
        }
    }
    // FUN_1426236f0
    let (mut rate, mut c0, mut r) = (t.rate, t.c0, t.r);
    let mut soft = false;
    if let Some(s) = t.surf {
        let rec = w.recs[s as usize];
        if rec.free_roam && rec.damping != 0.0 {
            c0 *= 5.0;
            rate *= 0.75;
            r = (t.r0 as f64 - r) / 0.75 + t.r0 as f64;
            soft = true;
        }
    }
    let side = (t.r0 - t.rim) as f64;
    let lv = [t.width as f64 * 0.5, 0.0, t.width as f64 * -0.5];
    let k = (t.gain as f64 * t.lat) / side;
    let mut rim_share = 0.0;
    for i in 0..3 {
        let g = &mut pr[i];
        let reach = k * lv[i] + r;
        let tip = g.start + down * reach;
        let d = (g.p - tip).dot(g.n);
        let d = if d <= side { if 0.0 <= d { d } else { 0.0 } } else { side };
        g.depth = d;
        let rimf = (t.rim as f64 - (reach - d)).max(0.0) * 400000.0;
        let spring = d * rate + rimf;
        let fd = if mode != 2 || i == 1 {
            // FUN_14261eaf0
            let v = (d - t.prev[i]) / dt;
            let f = if mode == 2 { 3.0 } else { 1.0 };
            let c = coef(d, v, c0, rate) * f;
            let a = c * dt / (f * t.mass);
            let a1 = a + 1.0;
            c * v * a1 / (a * a + a1)
        } else {
            0.0
        };
        g.f = (spring + fd).max(0.0);
        if 0.0 < rimf {
            rim_share += rimf / spring * g.f;
        }
    }
    // FUN_142623d90
    let sum = pr[0].f + pr[1].f + pr[2].f;
    let mut out = GOut { probes: pr, contact: false, load: 0.0, defl: 0.0, depth: 0.0, n: DVec3::ZERO, at: DVec3::ZERO, imo: 0.0, conc: 1.0, soft };
    if sum <= 10.0 {
        let hits: Vec<&GProbe> = pr.iter().filter(|g| g.hit).collect();
        if hits.is_empty() {
            out.n = -down;
            out.at = pr[1].start + down * r;
        } else {
            out.n = hits.iter().map(|g| g.n).sum::<DVec3>() / hits.len() as f64;
            out.at = hits.iter().map(|g| g.p).sum::<DVec3>() / hits.len() as f64;
        }
    } else {
        let w = pr.map(|g| g.f / sum);
        out.depth = w[1] * pr[1].depth + w[0] * pr[0].depth + w[2] * pr[2].depth;
        out.n = pr[1].n * w[1] + pr[0].n * w[0] + pr[2].n * w[2];
        out.at = pr[1].start + down * (r - out.depth);
        out.imo = pr[2].depth - pr[0].depth;
        let x = ((w[1] * w[1] + w[0] * w[0] + w[2] * w[2]) - 1.0 / 3.0) * 1.5;
        out.conc = (x as f32 + 1.0f32) as f64;
        out.load = sum / 3.0;
        rim_share /= 3.0;
        out.contact = true;
        // FUN_142624350
        out.defl = if rate <= 0.0 { out.depth } else { (out.load - rim_share) / rate };
        if out.defl <= 0.0 {
            out.defl = 0.0;
            out.load = 0.0;
        }
        out.contact = out.defl > 0.0 && my.y > 0.35;
        // (leaned over the gate, the load is not applied)
        if !out.contact {
            out.load = 0.0;
        }
    }
    for i in 0..3 {
        t.prev[i] = pr[i].depth;
    }
    out
}

// ---------------------------------------------------------------- evoview

struct EOut {
    pen: [f32; 3],
    contact: bool,
    load: f32,
    defl: f32,
    depth: f32,
    n: Vec3,
    at: Vec3,
    imo: f32,
    conc: f32,
    soft: bool,
    probe_n: [Vec3; 3],
    probe_at: [Vec3; 3],
}

/// evoview's step for the same tyre: tyre_probes, the soft scaling the
/// tyre step applies (rigcar.rs, after tyre_probes), Probes::load and the
/// hub-lean gate.
#[allow(clippy::too_many_arguments)]
fn ev_step(g: &Ground, t: &Sctm, gt: &GTyre, m: [DVec3; 4], prev: &mut [f32; 3], last_surf: &mut u16, dt: f32, old: bool) -> EOut {
    let v = |d: DVec3| d.as_vec3();
    let axes = [v(m[0]), v(m[1]), v(m[2])];
    let side = gt.r0 - gt.rim;
    let tilt = (gt.gain as f64 * gt.lat / side as f64) as f32;
    let pb = tyre_probes(g, v(m[3]), axes, gt.r as f32, Some(gt.r0), gt.width, side, tilt, *last_surf, old);
    let (mut k_tot, mut c0) = (gt.rate as f32, gt.c0 as f32);
    if pb.soft {
        k_tot *= 0.75;
        c0 *= 5.0;
    }
    let p = pb.load(t, gt.rim, k_tot, c0, *prev, true, gt.mass as f32, dt);
    *prev = pb.pen;
    if pb.hit {
        *last_surf = pb.surf;
    }
    let up_ok = old || axes[1].y > 0.35;
    // depth the way the caller has it: R - dist
    let depth = if p.defl > 0.0 { pb.r - p.dist } else { 0.0 };
    EOut { pen: pb.pen, contact: p.defl > 0.0 && up_ok, load: if up_ok { p.fz } else { 0.0 }, defl: p.defl, depth, n: p.n_raw, at: p.at, imo: p.imo, conc: p.conc, soft: pb.soft, probe_n: pb.n, probe_at: pb.at }
}

// ---------------------------------------------------------------- cases

/// The hub matrix: yaw about y, then roll about the nose (camber), pitch
/// about the left axis; rows x (left), y (up), z (nose), position.
fn hub(pos: DVec3, yaw: f64, roll: f64, pitch: f64) -> [DVec3; 4] {
    let q = glam::DQuat::from_rotation_y(yaw) * glam::DQuat::from_rotation_x(pitch) * glam::DQuat::from_rotation_z(roll);
    [q * DVec3::X, q * DVec3::Y, q * DVec3::Z, pos]
}

struct Tyre {
    name: String,
    sctm: Sctm,
    width: f32,
    rim: f32,
}

#[derive(Default)]
struct Tally {
    cases: u64,
    bad: Vec<String>,
    worst: [f64; 6],
    /// cases where the game's ray hit a face steeper than the ground keeps
    /// (|n.y| < 0.35: walls, a kerb's vertical riser) - evoview's ground
    /// does not hold those (trackdrive::Ground::new), the walls take them
    steep: u64,
    /// cases with a probe within 1 mm of a crease (World::near_crease)
    edge: u64,
    /// cases with the hub leaned past the gate (up.y <= 0.35): nothing is
    /// applied, so only that is compared
    gated: u64,
}

const TOL_D: f64 = 2e-5;

fn compare(tag: &str, w: &World, up_y: f64, g: &GOut, e: &EOut, ta: &mut Tally) {
    ta.cases += 1;
    if g.probes.iter().any(|p| p.hit && p.n.y.abs() < 0.35) {
        ta.steep += 1;
        return;
    }
    if up_y <= 0.35 {
        ta.gated += 1;
        if g.contact || e.contact || e.load != 0.0 {
            ta.bad.push(format!("{tag}: past the gate, game contact {} ev contact {} load {}", g.contact, e.contact, e.load));
        }
        return;
    }
    let near_crease = || (0..3).any(|i| (g.probes[i].hit && w.near_crease(g.probes[i].p.x, g.probes[i].p.z, 1e-3))
                   || (e.pen[i] > 0.0 && w.near_crease(e.probe_at[i].x as f64, e.probe_at[i].z as f64, 1e-3)));
    let mut errs: Vec<String> = Vec::new();
    let mut worst = [0.0f64; 6];
    for i in 0..3 {
        let d = (g.probes[i].depth - e.pen[i] as f64).abs();
        worst[0] = worst[0].max(d);
        if d > TOL_D {
            errs.push(format!("depth{i} game {:.6} ev {:.6}", g.probes[i].depth, e.pen[i]));
        }
    }
    if g.contact != e.contact || g.soft != e.soft {
        errs.push(format!("contact game {} ev {} soft {} {}", g.contact, e.contact, g.soft, e.soft));
    }
    let dl = (g.load - e.load as f64).abs();
    let tl = 2.0 + 2e-4 * g.load.abs();
    worst[1] = worst[1].max(dl / tl);
    if dl > tl {
        errs.push(format!("load game {:.2} ev {:.2}", g.load, e.load));
    }
    if g.contact {
        // (the damper turns the f32 depths' rounding, ~1e-6 m, into
        // speeds over the 3 ms step: some 1e-5 m of a 10 cm deflection)
        let dd = (g.defl - e.defl as f64).abs();
        worst[2] = worst[2].max(dd);
        if dd > TOL_D + 3e-4 * g.defl.abs() {
            errs.push(format!("defl game {:.6} ev {:.6}", g.defl, e.defl));
        }
        let dp = (g.depth - e.depth as f64).abs();
        if dp > TOL_D {
            errs.push(format!("depth game {:.6} ev {:.6}", g.depth, e.depth));
        }
        let di = (g.imo - e.imo as f64).abs();
        if di > TOL_D {
            errs.push(format!("imo game {:.6} ev {:.6}", g.imo, e.imo));
        }
        let dc = (g.conc - e.conc as f64).abs();
        worst[5] = worst[5].max(dc);
        if dc > 1e-3 {
            errs.push(format!("conc game {:.5} ev {:.5}", g.conc, e.conc));
        }
    }
    let dn = (g.n - e.n.as_dvec3()).length();
    worst[3] = worst[3].max(dn);
    if dn > 1e-4 {
        errs.push(format!("normal game {:?} ev {:?}", g.n, e.n));
    }
    let da = (g.at - e.at.as_dvec3()).length();
    worst[4] = worst[4].max(da);
    if da > 1e-4 {
        errs.push(format!("point game {:?} ev {:?}", g.at, e.at));
    }
    if !errs.is_empty() && near_crease() {
        ta.edge += 1;
        return;
    }
    for (a, b) in ta.worst.iter_mut().zip(worst) {
        *a = a.max(b);
    }
    if !errs.is_empty() {
        ta.bad.push(format!("{tag}: {}", errs.join("; ")));
    }
}

/// The scenes. Surface records: 0 plain, 1 sinHeight ripple (Imola-grass
/// like), 2 granularity, 3 road_noise + road_features, 4 soft (damping,
/// is_free_roam).
fn scenes() -> Vec<(&'static str, World)> {
    let recs = vec![
        Rec::default(),
        Rec { sin_h: 0.03, sin_l: 0.4, ..Default::default() },
        Rec { gran: 1.0, ..Default::default() },
        Rec { noise: 1.0, feat: 1.0, ..Default::default() },
        Rec { damping: 0.1, free_roam: true, ..Default::default() },
    ];
    let mut out = Vec::new();
    for (name, s) in [("flat", 0u16), ("ripple", 1), ("granular", 2), ("noise", 3), ("soft", 4)] {
        let mut w = World::new(recs.clone());
        w.plane(-40.0, 40.0, -40.0, 40.0, 0.0, 0.0, 0.0, s);
        out.push((name, w));
    }
    // a ramp: 10 deg across, 6 deg along
    let mut w = World::new(recs.clone());
    w.plane(-40.0, 40.0, -40.0, 40.0, 0.0, 10f64.to_radians().tan(), 6f64.to_radians().tan(), 0);
    out.push(("ramp", w));
    // a kerb step 3 cm high from x = 0.06 m (under the hub's left probe
    // only, for a hub at x = 0 and yaw 0), its riser a vertical face
    let mut w = World::new(recs.clone());
    w.plane(-40.0, 0.06, -40.0, 40.0, 0.0, 0.0, 0.0, 0);
    w.plane(0.06, 40.0, -40.0, 40.0, 0.03, 0.0, 0.0, 2);
    w.quad(DVec3::new(0.06, 0.0, -40.0), DVec3::new(0.06, 0.0, 40.0), DVec3::new(0.06, 0.03, 40.0), DVec3::new(0.06, 0.03, -40.0), 2);
    out.push(("kerb", w));
    // a sloped kerb ridge: 12 cm wide, 25 deg faces, 2.5 cm high, under
    // the left probe
    let mut w = World::new(recs);
    let (x0, x1, x2, x3, h) = (0.03, 0.03 + 0.025 / 25f64.to_radians().tan(), 0.15 - 0.025 / 25f64.to_radians().tan(), 0.15, 0.025);
    w.plane(-40.0, x0, -40.0, 40.0, 0.0, 0.0, 0.0, 0);
    w.quad(DVec3::new(x0, 0.0, -40.0), DVec3::new(x0, 0.0, 40.0), DVec3::new(x1, h, 40.0), DVec3::new(x1, h, -40.0), 2);
    w.quad(DVec3::new(x1, h, -40.0), DVec3::new(x1, h, 40.0), DVec3::new(x2, h, 40.0), DVec3::new(x2, h, -40.0), 2);
    w.quad(DVec3::new(x2, h, -40.0), DVec3::new(x2, h, 40.0), DVec3::new(x3, 0.0, 40.0), DVec3::new(x3, 0.0, -40.0), 2);
    w.plane(x3, 40.0, -40.0, 40.0, 0.0, 0.0, 0.0, 0);
    out.push(("ridge", w));
    out
}

/// Every scene x hub pose x depth x lateral deflection x damping mode for
/// one tyre, two steps each (the second 1.5 mm deeper, so the damper
/// sees a speed). `last` the surface the tyre held before (exercises the
/// left probe's stale record).
fn run_tyre(ty: &Tyre, scenes: &[(&'static str, World, Ground)], ta: &mut Tally, old: bool) {
    let r0 = ty.sctm.radius;
    let side = r0 - ty.rim;
    // (yaw, roll, pitch) deg: straight, cambered +-4, rolled 10 + yawed
    // 30, pitched, leaned past the gate (up.y < 0.35)
    let poses: [(f64, f64, f64); 6] = [(0.0, 0.0, 0.0), (0.0, 4.0, 0.0), (0.0, -4.0, 0.0), (30.0, 10.0, 0.0), (-20.0, -6.0, 3.0), (0.0, 72.0, 0.0)];
    // middle probe depths (m): airborne, light, normal, deep, past the rim
    let depths = [-0.02, 0.001, 0.008, 0.02, side as f64 * 0.8, side as f64 + 0.015];
    for (name, w, g) in scenes {
        for (pi, &(yaw, roll, pitch)) in poses.iter().enumerate() {
            for &d in &depths {
                for &(lat, gain) in &[(0.0f64, 0.0f32), (0.015, ty.sctm.carcass.flex_depth_gain.max(0.4))] {
                    for mode in [ty.sctm.carcass.damping_mode, 0, 2] {
                        for (last, x0, z0) in [(0u16, 0.0f64, 0.0f64), (1, 3.7, -6.2)] {
                            let mut sc = ty.sctm;
                            sc.carcass.damping_mode = mode;
                            if mode == 2 && sc.carcass.damp_defl == 0.0 {
                                sc.carcass.damp_defl = 0.5;
                                sc.carcass.damp_thr = 0.4;
                                sc.carcass.damp_speed = 0.5;
                            }
                            let rate = sc.rate as f64 + sc.rate_prog as f64 * 0.01;
                            let r = r0 as f64 + 0.002;
                            let mut gt = GTyre { width: ty.width, r0, rim: ty.rim, gain, lat, r, rate, c0: sc.damping as f64, mass: 38.0, surf: Some(last), prev: [0.0; 3] };
                            // the probes' coefficient (FUN_142620400): the
                            // carcass's, as evoview's Probes::load reads it
                            let coef = |dep: f64, v: f64, c0: f64, rate: f64| {
                                sc.carcass.damp_coef(c0 as f32, dep as f32, v as f32, sc.fz0 / (rate as f32).max(1.0)) as f64
                            };
                            let (mut prev, mut ls) = ([0.0f32; 3], last);
                            for step in 0..2 {
                                // the hub so the middle probe's tip stands d
                                // (then d + 1.5 mm) under flat ground at y 0
                                let dd = d + step as f64 * 0.0015;
                                let m0 = hub(DVec3::ZERO, yaw.to_radians(), roll.to_radians(), pitch.to_radians());
                                let mid0 = m0[2] * (-0.1 * r);
                                let y = -(mid0.y) + (r - dd) * m0[1].y;
                                let pos = DVec3::new(x0, y + if *name == "ramp" { x0 * 10f64.to_radians().tan() + z0 * 6f64.to_radians().tan() } else { 0.0 }, z0);
                                let m = hub(pos, yaw.to_radians(), roll.to_radians(), pitch.to_radians());
                                let go = game_step(&mut gt, w, m, DT as f64, mode, &coef);
                                let eo = ev_step(g, &sc, &gt, m, &mut prev, &mut ls, DT, old);
                                let tag = format!("{} {name} pose{pi} d{:.3} lat{lat} mode{mode} last{last} step{step}", ty.name, dd);
                                if crate::envc::var("CONTACTXC_DEBUG").is_ok_and(|d| tag.contains(&d)) {
                                    for i in 0..3 {
                                        let gp = go.probes[i];
                                        println!("DBG {tag} probe {i}: game start {:?} hit {} p {:?} n {:?} depth {:.5} f {:.0} | ev depth {:.5} n {:?} at {:?}", gp.start, gp.hit, gp.p, gp.n, gp.depth, gp.f, eo.pen[i], eo.probe_n[i], eo.probe_at[i]);
                                    }
                                }
                                compare(&tag, w, m[1].y, &go, &eo, ta);
                            }
                        }
                    }
                }
            }
        }
    }
}

fn build_scenes() -> Vec<(&'static str, World, Ground)> {
    scenes().into_iter().map(|(n, w)| {
        let g = w.ground();
        (n, w, g)
    }).collect()
}

fn report(ta: &Tally, what: &str) {
    println!("CONTACTXC {what}: {} cases ({} with a ray on a face steeper than ground, {} differing with a probe within 1 mm of a crease; {} past the hub-lean gate, only the gate compared), {} with differences; worst |depth| {:.2e} m, load {:.3} of tolerance, defl {:.2e} m, normal {:.2e}, point {:.2e} m, conc {:.2e}",
             ta.cases, ta.steep, ta.edge, ta.gated, ta.bad.len(), ta.worst[0], ta.worst[1], ta.worst[2], ta.worst[3], ta.worst[4], ta.worst[5]);
    // the first few of each scene x pose
    let mut seen: std::collections::HashMap<String, usize> = Default::default();
    for b in &ta.bad {
        let key: String = b.split(' ').skip(1).take(2).collect::<Vec<_>>().join(" ");
        let n = seen.entry(key).or_default();
        *n += 1;
        if *n <= 3 {
            println!("  {b}");
        }
    }
    let mut keys: Vec<_> = seen.into_iter().collect();
    keys.sort();
    println!("  per scene / pose: {keys:?}");
}

/// Synthetic tyres (no game data needed): a road tyre, a GT3 slick and a
/// wide single-seater rear.
#[test]
fn contactxc_synthetic() {
    let base = crate::sctm::tests::tyre();
    let tyres = [("road", 0.31f32, 0.205f32, 0.2f32, 200_000f32), ("gt3", 0.35, 0.305, 0.24, 300_000.0), ("open", 0.36, 0.4, 0.23, 350_000.0)];
    let sc = build_scenes();
    let (mut ta, mut ta_old) = (Tally::default(), Tally::default());
    for (name, r0, w, rim, rate) in tyres {
        let mut s = base;
        s.radius = r0;
        s.rate = rate;
        s.damping = 900.0;
        s.carcass.flex_depth_gain = 0.4;
        let ty = Tyre { name: name.into(), sctm: s, width: w, rim };
        run_tyre(&ty, &sc, &mut ta, false);
        run_tyre(&ty, &sc, &mut ta_old, true);
    }
    // what the first port (EVOVIEW_PROBES_OLD=1) got wrong, for the record
    if crate::envc::var_os("CONTACTXC_OLD").is_some() {
        report(&ta_old, "synthetic, EVOVIEW_PROBES_OLD");
    } else {
        println!("CONTACTXC synthetic, EVOVIEW_PROBES_OLD: {} of {} cases differ", ta_old.bad.len(), ta_old.cases);
    }
    report(&ta, "synthetic");
    assert!(ta.bad.is_empty(), "{} cases differ", ta.bad.len());
}

/// Every car's tyre sizes, rates and carcass from content.kspkg.
#[test]
#[ignore]
fn contactxc_fleet() {
    let pkg = crate::envc::var("EVOVIEW_PKG").map(std::path::PathBuf::from)
        .unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into());
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let sc = build_scenes();
    let mut ta = Tally::default();
    let mut n_cars = 0;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let mut any = false;
        for ax in 0..2 {
            let (Some(s), Some(d)) = (p.tyres[ax].and_then(|t| t.sctm), p.thermal[ax].as_ref()) else { continue };
            any = true;
            let before = ta.bad.len();
            run_tyre(&Tyre { name: format!("{car}/{}", ["front", "rear"][ax]), sctm: s, width: d.width, rim: d.rim_radius }, &sc, &mut ta, false);
            println!("CONTACTXC {car} {}: R {:.3} width {:.3} rim {:.3} rate {:.0} mode {} gain {:.2} -> {} differing", ["front", "rear"][ax],
                     s.radius, d.width, d.rim_radius, s.rate, s.carcass.damping_mode, s.carcass.flex_depth_gain, ta.bad.len() - before);
        }
        n_cars += any as u32;
    }
    report(&ta, &format!("fleet ({n_cars} cars)"));
    assert!(n_cars > 0 && ta.bad.is_empty(), "{} cases differ", ta.bad.len());
}
