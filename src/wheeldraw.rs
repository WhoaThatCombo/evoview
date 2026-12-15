//! The player's car with a skeleton (render.rs drive mode 4: the car's rig,
//! carrig.rs, following the track drive) drawn with its wheels where the
//! physics has them. Its HUB_xx bones (and the rim, tyre, disc and caliper
//! under them) used to stand where the mesh has them, moved by a cosmetic
//! travel / kingpin-steer model (drive.rs Drive::inputs, carrig's
//! kinematics LUT) and spun at road speed, none of it from the physics.
//! Now each wheel is drawn as the cars drawn from the physics' hubs are
//! (TrackDrive::matrices: AI, multiplayer, traffic): its centre on the
//! physics hub - carried on by the frame's leftover time as the body is,
//! lifted so the unsquashed mesh tyre stands on the road, at the mesh's
//! offset across the chassis (RigCar::wheel_draw_offset), and along the
//! body's x and z by what puts it on the mesh's centre at the car's first
//! rest (the hub's scrub from its design point to its rest) - turned by the
//! change of the hub's frame against the chassis (RigCar::wheel_frames_rel:
//! steer, toe, camber and caster from the rods or the linkage) from where
//! it was at the car's first rest (the mesh is modelled at rest, and the
//! rods' hub frames at rest are off square by the static travel from the
//! design point: AE86 front 5.4 deg of camber, its axle 6.9 deg of pitch,
//! SF-25 rear 2.7 deg of pitch), and spun by the tyre's own spin angle. The calipers (SUSP_xx, under the hub) follow the
//! upright and do not spin; the look-at bones (arms, tie rods, dampers)
//! re-aim at the moved hub; a suspension clip's frame follows the drawn
//! travel. EVOVIEW_WHEEL_DRAW_COSMETIC=1: the cosmetic model, as before.

use crate::carrig::{Inputs, Rig};
use crate::trackdrive::{TrackDrive, WheelDraw};
use glam::{Mat3, Mat4, Quat, Vec3};

/// carrig's corner (LF RF LR RR) -> the rig car's (FR FL RR RL)
pub const RIG_OF: [usize; 4] = [1, 0, 3, 2];

/// EVOVIEW_WHEEL_DRAW_COSMETIC=1: the player's wheels from the cosmetic
/// travel / steer model, as before
pub fn cosmetic() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_WHEEL_DRAW_COSMETIC").is_ok_and(|v| v == "1"))
}

/// EVOVIEW_WHEEL_DRAW_REST=0 (diagnostic): no rest reference - each wheel
/// centre where TrackDrive::matrices puts it, each hub frame as it is
/// against the chassis (TrackDrive::wheel_draw)
pub fn no_rest() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_WHEEL_DRAW_REST").is_ok_and(|v| v == "0"))
}

/// The mesh-space transform carrying the wheel from where the mesh has it
/// to `d`, `p` being d.at in the drawn body's frame
fn frame(d: &WheelDraw, p: Vec3) -> Mat4 {
    Mat4::from_translation(p) * Mat4::from_scale(Vec3::new(1.0, d.squash, 1.0)) * Mat4::from_mat3(d.rot)
        * Mat4::from_translation(-d.centre)
}

/// Lay the track drive's wheels over the rig's (cosmetic) inputs: each
/// corner's wheel frame, its spin, and its travel (the suspension clips'
/// frame). `body`: the drawn body (TrackDrive::body_flat). Nothing with
/// EVOVIEW_WHEEL_DRAW_COSMETIC=1 or without the rig car.
pub fn apply(inp: &mut Inputs, rig: &Rig, td: &TrackDrive, body: Mat4) {
    if cosmetic() {
        return;
    }
    let Some(w) = td.wheel_draw() else { return };
    let inv = body.inverse();
    for c in &rig.corners {
        let d = &w[RIG_OF[c.idx]];
        let p = inv.transform_point3(d.at);
        inp.wheel_frames[c.idx] = Some(frame(d, p));
        inp.spin[c.idx] = d.spin;
        inp.travel[c.idx] = p.y - d.centre.y;
    }
}

/// The rotation angle of `m`'s rotation part, deg
fn angle_deg(m: Mat3) -> f32 {
    let q = Quat::from_mat3(&orthonormal(m));
    (2.0 * q.xyz().length().atan2(q.w.abs())).to_degrees()
}

/// `m` without scale or shear (Gram-Schmidt, x first)
fn orthonormal(m: Mat3) -> Mat3 {
    let x = m.x_axis.normalize_or_zero();
    let y = (m.y_axis - x * x.dot(m.y_axis)).normalize_or_zero();
    Mat3::from_cols(x, y, x.cross(y))
}

/// EVOVIEW_PRINT_WHEELS=1 over a --drive-test: the player's drawn wheels
/// (the rig's skinning matrices, as render.rs drive mode 4 makes them)
/// against the physics, every frame.
pub struct Check {
    drive: crate::drive::Drive,
    n: u32,
    /// worst over the run: wheel centre off its target (mm), the upright's
    /// rotation off the hub frame (deg), the spin off the tyre's (deg)
    pub err: [f32; 3],
    /// what the run exercised (rig corners): drawn travel from the mesh
    /// (min, max, mm), steer + toe (max |deg|), camber change (max |deg|)
    travel: [(f32, f32); 4],
    steer: [f32; 4],
    camber: [f32; 4],
    /// the drawn centre off the raw physics hub (rig corners; body frame,
    /// mm): across, up (the tyre lift), along - min and max
    off: [[(f32, f32); 3]; 4],
    /// wheel-frames whose tyre lift passed 30 mm, and the largest (t, mm,
    /// rig corner, the contact gap mm)
    lift30: u32,
    lift_top: (f32, f32, usize, f32),
    rest_done: bool,
    /// summed CPU seconds: apply (wheel_draw + the frames), the rig's pose
    cost: [f64; 2],
}

impl Check {
    pub fn new(rig: &Rig) -> Check {
        Check { drive: crate::drive::Drive::new(rig), n: 0, err: [0.0; 3], travel: [(f32::MAX, f32::MIN); 4], steer: [0.0; 4], camber: [0.0; 4], off: [[(f32::MAX, f32::MIN); 3]; 4], lift30: 0, lift_top: (0.0, 0.0, 0, 0.0), rest_done: false, cost: [0.0; 2] }
    }

    /// One frame (after td.step).
    pub fn frame(&mut self, rig: &Rig, td: &TrackDrive, dt: f32) {
        let Some(w) = td.wheel_draw() else { return };
        self.drive.follow(rig, &td.rig_feed(), false, dt);
        let body = td.body_flat();
        let cos = self.drive.inputs(rig);
        let mut inp = self.drive.inputs(rig);
        let t0 = std::time::Instant::now();
        if !cosmetic() {
            apply(&mut inp, rig, td, body);
        }
        let t1 = std::time::Instant::now();
        let skin = rig.pose(&inp);
        self.cost[0] += (t1 - t0).as_secs_f64();
        self.cost[1] += t1.elapsed().as_secs_f64();
        let inv = body.inverse();
        for c in &rig.corners {
            let Some(h) = c.hub else { continue };
            let d = &w[RIG_OF[c.idx]];
            let p = inv.transform_point3(d.at);
            // the hub's skinning matrix: what it does to the mesh (car
            // space, the body's lean in)
            let a = Mat4::from_cols_array(&skin[h]);
            let pos = (a.transform_point3(d.centre) - p).length() * 1000.0;
            let rot = angle_deg(Mat3::from_mat4(a).transpose() * d.rot);
            let mut spin = 0.0f32;
            if let Some(&(b, ax)) = c.spin.first() {
                // the wheel's skinning against the hub's: its spin about
                // its axle (the bone's own axis, in car space)
                let s = Mat4::from_cols_array(&skin[b]);
                let q = Quat::from_mat3(&orthonormal(Mat3::from_mat4(a.inverse() * s)));
                let axc = rig.bind_of(b).transform_vector3(ax).normalize_or_zero();
                let got = 2.0 * q.xyz().dot(axc).atan2(q.w);
                let e = (got - d.spin).rem_euclid(std::f32::consts::TAU);
                spin = e.min(std::f32::consts::TAU - e).to_degrees();
            }
            if !cosmetic() {
                self.err[0] = self.err[0].max(pos);
                self.err[1] = self.err[1].max(rot);
                self.err[2] = self.err[2].max(spin);
            }
            let k = RIG_OF[c.idx];
            let t = (p.y - d.centre.y) * 1000.0;
            self.travel[k] = (self.travel[k].0.min(t), self.travel[k].1.max(t));
            let f = d.rot * Vec3::Z;
            self.steer[k] = self.steer[k].max(f.x.atan2(f.z).to_degrees().abs());
            let x = d.rot * Vec3::X;
            self.camber[k] = self.camber[k].max(x.y.asin().to_degrees().abs());
            if let Some((rc, _)) = td.rig.as_ref() {
                // (the hub carried on by the leftover time as the body is)
                let o = d.at - (rc.hub(k) + td.pos - rc.origin());
                let lift = o.dot(rc.up()) * 1000.0;
                if lift > 30.0 {
                    self.lift30 += 1;
                    if lift > self.lift_top.1 {
                        self.lift_top = (self.n as f32 * dt, lift, k, rc.c[k].gap * 1000.0);
                    }
                }
                for (i, v) in [o.dot(rc.left()), o.dot(rc.up()), o.dot(rc.forward())].into_iter().enumerate() {
                    let m = &mut self.off[k][i];
                    *m = (m.0.min(v * 1000.0), m.1.max(v * 1000.0));
                }
            }
        }
        self.n += 1;
        if !self.rest_done {
            self.rest_done = true;
            self.rest(rig, td, &cos, &inp, &skin, "first frame");
        }
    }

    /// The first frame (the car at rest where it was put): the drawn wheels
    /// against the cosmetic model's (what main drew), per corner: the
    /// hub-carried points (the wheel centre, +-radius up and ahead,
    /// +-0.1 m along the axle) - the most any moved (mm) - and the
    /// upright's turn (deg).
    fn rest(&self, rig: &Rig, td: &TrackDrive, cos: &Inputs, inp: &Inputs, skin: &[[f32; 16]], when: &str) {
        let old = rig.pose(cos);
        let b = td.body_flat();
        for c in &rig.corners {
            let Some(h) = c.hub else { continue };
            let k = RIG_OF[c.idx];
            let r = td.rig.as_ref().map_or(0.3, |(rc, _)| rc.radius(k)).max(0.1);
            let at = |s: &[[f32; 16]]| b * Mat4::from_cols_array(&s[h]);
            let (a0, a1) = (at(&old), at(skin));
            let cen = td.wheel_draw().map_or(c.centre, |w| w[k].centre);
            let pts = [Vec3::ZERO, Vec3::Y * r, -Vec3::Y * r, Vec3::Z * r, -Vec3::Z * r, Vec3::X * 0.1, -Vec3::X * 0.1];
            let moved = pts.iter().map(|&o| (a1.transform_point3(cen + o) - a0.transform_point3(cen + o)).length()).fold(0.0f32, f32::max);
            // each against the mesh as modelled (the bind), body frame
            let off = |s: &[[f32; 16]]| {
                let m = Mat4::from_cols_array(&s[h]);
                ((m.transform_point3(cen) - cen) * 1000.0, angle_deg(Mat3::from_mat4(m)))
            };
            let ((o0, t0), (o1, t1)) = (off(&old), off(skin));
            println!("WHEELREST {when} {} (rig {k}): from the mesh (mm, deg; body frame) cosmetic ({:+.1} {:+.1} {:+.1}) {:.2} deg | physics ({:+.1} {:+.1} {:+.1}) {:.2} deg | points differ <= {:.2} mm, upright {:.3} deg; travel input {:+.1} mm",
                     crate::carrig::CORNERS[c.idx], o0.x, o0.y, o0.z, t0, o1.x, o1.y, o1.z, t1, moved * 1000.0,
                     angle_deg(Mat3::from_mat4(a0.inverse() * a1)), inp.travel[c.idx] * 1000.0);
            if let Some(w) = td.wheel_draw() {
                let (x, z) = (w[k].rot * Vec3::X, w[k].rot * Vec3::Z);
                let (xa, za) = (w[k].rot_abs * Vec3::X, w[k].rot_abs * Vec3::Z);
                println!("WHEELREST {when} {} hub frame: from its first rest yaw {:+.3} deg (+ left), x axis up {:+.3}, z axis up {:+.3}; vs the chassis yaw {:+.3}, x up {:+.3}, z up {:+.3}",
                         crate::carrig::CORNERS[c.idx], z.x.atan2(z.z).to_degrees(), x.y.asin().to_degrees(), z.y.asin().to_degrees(),
                         za.x.atan2(za.z).to_degrees(), xa.y.asin().to_degrees(), za.y.asin().to_degrees());
            }
        }
    }

    pub fn report(&self, rig: &Rig, td: &TrackDrive) {
        // the end of the run against the cosmetic model too (a parked run:
        // EVOVIEW_DRIVE_BRAKE=1 --drive-script weave)
        let cos = self.drive.inputs(rig);
        let mut inp = self.drive.inputs(rig);
        if !cosmetic() {
            apply(&mut inp, rig, td, td.body_flat());
        }
        self.rest(rig, td, &cos, &inp, &rig.pose(&inp), "end");
        println!("WHEELDRAW {} frames ({}): drawn vs physics target: centre <= {:.4} mm, upright <= {:.4} deg, spin <= {:.4} deg",
                 self.n, if cosmetic() { "EVOVIEW_WHEEL_DRAW_COSMETIC=1: not compared" } else { "physics" }, self.err[0], self.err[1], self.err[2]);
        let n = self.n.max(1) as f64;
        println!("WHEELDRAW cost a frame: apply {:.2} us, the rig's pose {:.2} us (CPU)", self.cost[0] / n * 1e6, self.cost[1] / n * 1e6);
        for k in 0..4 {
            println!("WHEELDRAW rig {k}: travel {:+.1}..{:+.1} mm, steer+toe <= {:.2} deg, camber change <= {:.2} deg",
                     self.travel[k].0, self.travel[k].1, self.steer[k], self.camber[k]);
        }
        // where the drawn wheel stood off the raw physics hub (the mesh's
        // offset, the scrub to the first rest, the tyre lift)
        println!("WHEELDRAW tyre lift (drawn centre over the physics hub) > 30 mm in {} wheel-frames of {}; the most {:.1} mm at t {:.2} s, rig {} (contact gap {:.1} mm)",
                 self.lift30, self.n * 4, self.lift_top.1, self.lift_top.0, self.lift_top.2, self.lift_top.3);
        for k in 0..4 {
            let o = &self.off[k];
            println!("WHEELDRAW rig {k}: drawn centre - physics hub (mm, body frame): across {:+.1}..{:+.1}, up {:+.1}..{:+.1}, along {:+.1}..{:+.1}",
                     o[0].0, o[0].1, o[1].0, o[1].1, o[2].0, o[2].1);
        }
    }
}

/// EVOVIEW_PRINT_WHEELS=1 (diagnostic): each drawn tyre's lowest point
/// against the road under its centre (mm along the road's normal, + over
/// the road, - sunk into it), drawn as TrackDrive::matrices draws it (AI,
/// multiplayer, traffic; an opponent's flexed in the world as shader.wgsl
/// tyre_flex_inst does it) and, with the rig, as the player's skeleton
/// draws it (TrackDrive::wheel_draw); with the corner's tyre mesh radius,
/// the physics tyre radius and the physics hub's height over its contact.
/// `who`: the lines' tag after WHEELGROUND ("" the player, "ai0 " ..).
/// `scales`: the car shading settings' flex scales (tyreflex::scales).
pub fn ground_report(car: &crate::asset::Car, td: &TrackDrive, who: &str, scales: [f32; 3]) {
    let (_, wm) = td.matrices();
    let wd = td.wheel_draw();
    let body = td.body_flat();
    let inv = body.inverse();
    // the body is drawn at the physics origin plus the slot's offset (the
    // largest tyre radius less the mesh wheel centres' mean height)
    let c = td.slot.centres;
    // the drawn tyres flexed (tyreflex.rs): each corner's (V, L) - the
    // player's rig (wheel_draw) or an opponent's (matrices)
    let flex = td.slot.flex.as_ref();
    let flex_on = td.slot.tyre_flex && flex.is_some();
    let flex_mat = td.flex_drawn() && flex.is_some();
    let vl = if flex_on || flex_mat { crate::tyreflex::corner_values(td, scales) } else { [None; 4] };
    if flex_on || flex_mat {
        let v = vl.map(|x| x.map_or(0.0, |x| x.0));
        let l = vl.map(|x| x.map_or(0.0, |x| x.1));
        println!("WHEELGROUND {who}tyre flex on ({}): V (LF RF LR RR) {:.3} {:.3} {:.3} {:.3}; L {:+.3} {:+.3} {:+.3} {:+.3}; bubble {:.2} scales {:.0} / {:.0}",
                 if flex_mat { "matrices" } else { "player rig" }, v[0], v[1], v[2], v[3], l[0], l[1], l[2], l[3], scales[0], scales[1], scales[2]);
    }
    // the car's turn: yaw rate (+ to the left), lateral acceleration (+ left)
    if let Some((rc, _)) = td.rig.as_ref() {
        let up = rc.up();
        let lat_g = rc.c.iter().map(|c| c.fy).sum::<f32>() / (td.mass_kg() * 9.81).max(1.0);
        println!("WHEELGROUND {who}turn: {:.0} km/h, yaw rate {:+.3} rad/s (+ left), tyre lateral force {:+.2} g (+ left)",
                 td.speed_kmh(), rc.w.dot(up), lat_g);
    }
    println!("WHEELGROUND {who}body offset {:+.4} m; mesh wheel centres y {:.4} {:.4} {:.4} {:.4}", td.slot.offset.y, c[0].y, c[1].y, c[2].y, c[3].y);
    for k in 0..4 {
        let tyres: Vec<&crate::asset::MeshEntry> = td.slot.wheels[k].iter()
            .filter_map(|&i| car.meshes.get(i))
            .filter(|m| m.name.starts_with("tyre_"))
            .collect();
        if tyres.is_empty() {
            println!("WHEELGROUND {who}{k}: no tyre mesh");
            continue;
        }
        // m: mesh -> world; the road probed under the drawn wheel centre.
        // `fl`: (body, the wheel's frame) - each vertex flexed in between
        // as shader.wgsl tyre_flex does it (the player's rig; tyreflex.rs) -
        // or (world, m) for the matrices path flexed in the world
        // (tyre_flex_inst). Back: the lowest point (mm over the road) and,
        // flexed, where the tread's bottom moved across the car (mm, + the
        // car's left) by L
        let low = |m: Mat4, centre: Vec3, fl: Option<(Mat4, Mat4)>| -> Option<(f32, f32)> {
            let c = m.transform_point3(centre);
            let h = td.ground.probe(c.x, c.z, c.y + 1.0)?;
            let p = Vec3::new(c.x, h.y, c.z);
            let mut lo = f32::MAX;
            let mut across = 0.0f32;
            for t in &tyres {
                let ci = crate::carrig::CORNERS.iter().position(|c| t.name == format!("tyre_{c}"));
                let fc = fl.zip(flex).zip(ci).and_then(|((fm, f), ci)| {
                    let c = f.corners[ci]?;
                    let (v, l) = vl[ci]?;
                    Some((fm, f, c, v, l))
                });
                if let Some(((fm, fr), _, c, _, l)) = fc {
                    let ax = fm.transform_vector3(fr.transform_vector3(c.axle)).normalize_or_zero();
                    across = ax.dot(body.transform_vector3(Vec3::X).normalize_or_zero()) * l / 100.0 * 1000.0;
                }
                let uvs = car.floats(t.uvs);
                for (i, v) in car.floats(t.positions).chunks_exact(3).enumerate() {
                    let q = Vec3::new(v[0], v[1], v[2]);
                    let w = match fc {
                        Some(((b, fr), f, c, vd, l)) => b.transform_point3(crate::tyreflex::flex_point(
                            &f.mask, fr.transform_point3(q), fr.transform_point3(c.centre), fr.transform_vector3(c.axle),
                            c.u_off, uvs.get(i * 2 + 1).copied().unwrap_or(0.5), vd, l, scales[0])),
                        None => m.transform_point3(q),
                    };
                    lo = lo.min((w - p).dot(h.n));
                }
            }
            Some((lo * 1000.0, across))
        };
        let mat = low(wm[k], td.slot.centres[k], flex_mat.then_some((Mat4::IDENTITY, wm[k])));
        let drawn = wd.as_ref().and_then(|w| {
            let d = &w[k];
            let fr = frame(d, inv.transform_point3(d.at));
            low(body * fr, d.centre, flex_on.then_some((body, fr)))
        });
        // flexed: the same wheel drawn rigid (what the flex has to make up)
        if flex_on || flex_mat {
            let rigid = if flex_mat {
                low(wm[k], td.slot.centres[k], None)
            } else {
                wd.as_ref().and_then(|w| low(body * frame(&w[k], inv.transform_point3(w[k].at)), w[k].centre, None))
            };
            let ci = RIG_OF[k];
            let (v, l) = vl[ci].unwrap_or((0.0, 0.0));
            let (fy, lf) = td.rig.as_ref().map_or((0.0, 0.0), |(rc, _)| (rc.c[k].fy, rc.lat_flex(k)));
            let flexed = if flex_mat { mat } else { drawn };
            println!("WHEELGROUND {who}{k} ({}): flexed {} vs rigid at the hub {} mm; flex V {:.3} (contact patch up {:.1} mm); L {:+.3}: tread bottom {} mm across (+ the car's left); tyre Fy {:+.0} N, carcass lateral {:+.1} mm (+ left)",
                     crate::carrig::CORNERS[ci], flexed.map_or("-".into(), |x| format!("{:+.1}", x.0)), rigid.map_or("-".into(), |x| format!("{:+.1}", x.0)), v, v * 10.0,
                     l, flexed.map_or("-".into(), |x| format!("{:+.1}", x.1)), fy, lf * 1000.0);
        }
        let (mat, drawn) = (mat.map(|x| x.0), drawn.map(|x| x.0));
        let (gap, r_phys) = td.rig.as_ref().map_or((f32::NAN, f32::NAN), |(rc, _)| (rc.c[k].gap, rc.radius(k)));
        // the physics' contact point against the collision mesh under it
        // (the contact probes take the surface's ripple off and add its
        // road noise, FUN_142622d10), and that noise + ripple term there
        let cp = td.rig.as_ref().and_then(|(rc, _)| {
            let c = rc.c[k].contact?;
            let h = td.ground.probe(c.x, c.z, c.y + 0.5)?;
            let dy = td.ground.road_noise(h.surf, c.x, c.z) - td.ground.ripple(h.surf, c.x, c.z);
            Some(((c - Vec3::new(c.x, h.y, c.z)).dot(h.n) * 1000.0, dy * 1000.0))
        });
        let f = |v: Option<f32>| v.map_or("-".to_string(), |v| format!("{v:+.1}"));
        println!("WHEELGROUND {who}{k}: drawn tyre bottom - road (mm): matrices {} | player rig {} ; physics contact - road {} (noise - ripple there {}) ; tyre mesh radius {:.4} (lift radius {:.4}), physics R {:.4}, hub over contact {:.4} (squash {:.1} mm)",
                 f(mat), f(drawn), f(cp.map(|c| c.0)), f(cp.map(|c| c.1)), td.slot.radii[k], td.slot.tyre_radius(k, r_phys), r_phys, gap, (r_phys - gap) * 1000.0);
    }
}
