//! Maps to begin with. Each is made with the same steps a person would take.

use super::ops::flat;
use super::project::{dir_of, right_of, yaw_of, Node, State};
use super::terrain::{hills, Brush, Stroke, Terrain};
use super::{Core, Sel};
use glam::{Vec2, Vec3};
use serde_json::json;
use std::path::PathBuf;
use std::sync::Arc;

/// (id, name, what it is)
pub const TEMPLATES: &[(&str, &str, &str)] = &[
    ("empty", "Empty field", "level grass, 1 km a side"),
    ("circuit", "Small circuit", "2 km with pits, grid and cameras"),
    ("touge", "Mountain road", "hairpins up a hill, start at the foot"),
    ("drift", "Drift lot", "a big paved yard with cones"),
    ("straight", "Straight", "1.4 km for top speed and drag"),
    ("island", "Island", "a coast road and villages to roam"),
];

/// A new map from a template (an id of TEMPLATES).
pub fn make(kind: &str, dir: PathBuf, id: &str, name: &str) -> Result<Core, String> {
    let s = State::blank(id, name, None);
    let mut c = match kind {
        "empty" | "new" | "" => {
            let mut s = s;
            s.terrain = Some(Terrain::flat(513, 513, 2.0, 0.0, 0));
            Core::new(dir, s)
        }
        "circuit" => circuit(dir, s),
        "touge" => touge(dir, s),
        "drift" => drift(dir, s),
        "straight" => straight(dir, s),
        "island" => island(dir, s),
        k => return Err(format!("no template {k:?} (there are: {})", TEMPLATES.iter().map(|t| t.0).collect::<Vec<_>>().join(", "))),
    };
    c.sel.clear();
    c.set_tool(super::Tool::Select);
    c.stop_drawing();
    // the beginning is not something to undo
    c.undo = super::undo::Undo::new(&c.s);
    c.saved = c.s.clone();
    c.said = None;
    Ok(c)
}

fn v(x: f32, z: f32) -> Vec3 {
    Vec3::new(x, 0.0, z)
}

/// A road through points on the land, its heights smoothed.
fn road(c: &mut Core, name: &str, preset: usize, pts: &[Vec3], closed: bool, smooth: usize) -> String {
    let p = &super::roads::PRESETS[preset];
    let mut r = p.road(name);
    r.id = c.s.free_id("r");
    r.closed = closed;
    r.nodes = pts.iter().map(|q| Node::at(Vec3::new(q.x, c.land(Vec3::new(q.x, 1.0e4, q.z)).unwrap_or(0.0) + q.y, q.z), p.width)).collect();
    let id = r.id.clone();
    Arc::make_mut(&mut c.s.roads).push(Arc::new(r));
    c.world.sync(&c.s);
    for _ in 0..smooth {
        c.smooth_road(&id);
    }
    id
}

fn set_layout(c: &mut Core, road: &str, closed: bool) {
    c.s.set_meta("layout", json!({"id": "main", "closed": closed, "racing_line": road}));
}

/// A thing beside a road at `s` metres, its front `out` metres from the
/// road's edge (negative: on the left; 0: over the middle), looking at it.
fn beside(c: &mut Core, road: &str, s: f32, out: f32, asset: &str, turn: f32) {
    let i = c.s.roads.iter().position(|r| r.id == road).unwrap();
    let Some(q) = c.world.curves[i].at(s) else { return };
    let was = std::mem::replace(&mut c.opts.asset, asset.into());
    let front = c.lib.get(asset).map_or(0.0, |(_, a)| if a.chain { a.hi.x } else { a.hi.z });
    let side = if out == 0.0 { 0.0 } else { out.signum() * (q.width * 0.5 + out.abs() + front) };
    let p = c.world.drop(q.at(side, 0.0));
    let yaw = yaw_of(q.right * if side > 0.0 { -1.0 } else { 1.0 }) + turn;
    c.place("prop", p, Some(yaw), 0.0);
    c.opts.asset = was;
}

fn on_road(c: &Core, road: &str, s: f32, side: f32) -> Vec3 {
    let i = c.s.roads.iter().position(|r| r.id == road).unwrap();
    c.world.curves[i].at(s).map_or(Vec3::ZERO, |q| q.at(side, 0.0))
}

/// A wood round `at`, keeping off the roads.
fn wood(c: &mut Core, at: Vec2, r: f32, per: f32, what: &[&str]) {
    let pts: Vec<Vec3> = (0..10).map(|i| {
        let a = i as f32 / 10.0 * std::f32::consts::TAU;
        let k = r * (0.8 + 0.25 * super::terrain::noise(a * 1.7 + at.x, at.y * 0.01, 5));
        c.world.drop(v(at.x + a.cos() * k, at.y + a.sin() * k) + Vec3::Y * 500.0)
    }).collect();
    c.opts.scatter = what.iter().filter(|a| c.lib.get(a).is_some()).map(|s| s.to_string()).collect();
    if c.opts.scatter.is_empty() {
        c.opts.scatter = vec![c.opts.asset.clone()];
    }
    c.opts.per_100m2 = per;
    c.place_points("scatter", &pts);
}

/// TV cameras every `every` metres, on the outside of the bend there.
fn cameras(c: &mut Core, road: &str, every: f32) {
    let i = c.s.roads.iter().position(|r| r.id == road).unwrap();
    let k = c.world.curves[i].clone();
    let n = (k.len / every).round().max(2.0) as usize;
    for j in 0..n {
        let s = (j as f32 + 0.5) * k.len / n as f32;
        let (Some(a), Some(b), Some(d)) = (k.at(s - 25.0), k.at(s), k.at(s + 25.0)) else { continue };
        let left = a.fwd.cross(d.fwd).y > 0.0;
        let side = b.width * 0.5 + 9.0;
        let p = c.world.drop(b.at(if left { side } else { -side }, 0.0) + Vec3::Y * 30.0);
        c.place("tv_camera", p, None, 0.0);
    }
}

fn circuit(dir: PathBuf, mut s: State) -> Core {
    let mut t = Terrain::flat(513, 513, 2.5, 0.0, 0);
    let (cell, x0, z0) = (t.cell, t.x0, t.z0);
    t.fill(|i, j| {
        let (x, z) = (x0 + i as f32 * cell, z0 + j as f32 * cell);
        // rolling, higher towards the edge
        let r = (x.hypot(z) / 640.0).powi(3);
        let h = hills(x, z, 420.0, 4, 11) * 11.0 + r * 22.0;
        (h, if hills(x, z, 90.0, 3, 5) > 0.28 { 1 } else { 0 })
    });
    s.terrain = Some(t);
    let mut c = Core::new(dir, s);
    let pts = [v(-60.0, -330.0), v(140.0, -335.0), v(290.0, -290.0), v(330.0, -160.0), v(230.0, -70.0), v(110.0, -95.0), v(40.0, -20.0), v(120.0, 90.0),
               v(290.0, 130.0), v(300.0, 270.0), v(150.0, 330.0), v(-20.0, 250.0), v(-90.0, 110.0), v(-210.0, 90.0), v(-330.0, 170.0), v(-400.0, 40.0), v(-370.0, -170.0), v(-270.0, -315.0)];
    let main = road(&mut c, "Circuit", 0, &pts, true, 5);
    set_layout(&mut c, &main, true);
    // the start on the straight, the pits beside it
    let i = c.s.roads.iter().position(|r| r.id == main).unwrap();
    let k = c.world.curves[i].clone();
    let line = on_road(&c, &main, 60.0, 0.0);
    c.place("start_line", line, None, 0.0);
    for f in [0.36, 0.69] {
        let p = on_road(&c, &main, 60.0 + k.len * f, 0.0);
        c.place("sector_line", p, None, 0.0);
    }
    c.opts.count = 12;
    c.opts.apart = 8.0;
    let p = on_road(&c, &main, 50.0, -2.5);
    c.place("grid_spot", p, None, 0.0);
    c.opts.count = 1;
    let p = on_road(&c, &main, k.len - 260.0, 0.0);
    c.place("hotlap_start", p, None, 0.0);
    // (the inside of the lap: this one goes round to the left)
    let lane = |s: f32, out: f32| { let q = k.at(s).unwrap(); q.at(-out, 0.0) };
    let n: Vec<Vec3> = vec![lane(k.len - 95.0, 0.0), lane(k.len - 45.0, 17.0), lane(5.0, 27.0), lane(75.0, 27.0), lane(140.0, 25.0), lane(185.0, 15.0), lane(230.0, 0.0)];
    let mut r = super::roads::preset("pit_lane").road("Pit lane");
    r.id = c.s.free_id("r");
    r.nodes = n.iter().map(|p| Node::at(*p, 11.0)).collect();
    let pit = r.id.clone();
    Arc::make_mut(&mut c.s.roads).push(Arc::new(r));
    c.world.sync(&c.s);
    let last = n.len() - 1;
    c.snap_node(&pit, last);
    c.snap_node(&pit, 0);
    c.commit("Pits");
    let pi = c.s.roads.iter().position(|r| r.id == pit).unwrap();
    let pk = c.world.curves[pi].clone();
    c.opts.count = 12;
    c.opts.apart = 9.0;
    let p = pk.at(68.0).unwrap().at(-2.5, 0.0);
    c.place("pit_spot", p, None, 0.0);
    c.opts.count = 1;
    let mut zone: Vec<Vec3> = (0..=9).map(|i| pk.at(45.0 + i as f32 * (pk.len - 90.0) / 9.0).unwrap().at(5.5, 0.0)).collect();
    zone.extend((0..=9).rev().map(|i| pk.at(45.0 + i as f32 * (pk.len - 90.0) / 9.0).unwrap().at(-5.5, 0.0)));
    c.place_points("pit_zone", &zone);
    for i in 0..13 {
        beside(&mut c, &pit, 64.0 + i as f32 * 9.0, -3.0, "garage", 0.0);
    }
    for i in 0..3 {
        beside(&mut c, &main, 10.0 + i as f32 * 26.0, 9.0, "grandstand", 0.0);
    }
    beside(&mut c, &main, 61.0, 0.0, "start_gantry", 90.0);
    for (s, a) in [(240.0, "board_100"), (290.0, "board_50")] {
        beside(&mut c, &main, s, 3.0, a, 90.0);
    }
    cameras(&mut c, &main, 230.0);
    for (x, z, r, p) in [(-150.0, -90.0, 95.0, 0.9), (200.0, -210.0, 55.0, 0.8), (430.0, 60.0, 85.0, 1.1), (60.0, 180.0, 45.0, 0.8), (-300.0, 340.0, 130.0, 1.0), (-520.0, -60.0, 80.0, 1.2), (460.0, -330.0, 100.0, 1.0)] {
        wood(&mut c, Vec2::new(x, z), r, p, &["tree_oak", "tree_beech", "bush"]);
    }
    c.opts.row_asset = "tyre_wall".into();
    c
}

fn touge(dir: PathBuf, mut s: State) -> Core {
    let mut t = Terrain::flat(769, 769, 2.5, 0.0, 0);
    let (cell, x0, z0) = (t.cell, t.x0, t.z0);
    // a mountain side rising to +z
    let side = |z: f32| ((z + 700.0) / 1400.0).clamp(0.0, 1.0);
    t.fill(|i, j| {
        let (x, z) = (x0 + i as f32 * cell, z0 + j as f32 * cell);
        let u = side(z + hills(x, z, 600.0, 2, 3) * 120.0);
        let h = 230.0 * u * u * (3.0 - 2.0 * u) + hills(x, z, 300.0, 5, 21) * (8.0 + 26.0 * u);
        (h, if hills(x, z, 60.0, 3, 9) > 0.35 { 5 } else { 8 })
    });
    s.terrain = Some(t);
    let mut c = Core::new(dir, s);
    // back and forth up the slope
    let mut pts = vec![v(-420.0, -680.0), v(-250.0, -620.0), v(-60.0, -640.0), v(130.0, -590.0)];
    let mut tight = Vec::new();
    let mut z = -520.0;
    let mut dir = 1.0f32;
    for i in 0..7 {
        let w = 300.0 - (i as f32 * 53.0).sin().abs() * 110.0;
        let bend = 26.0 * (i as f32 * 1.9).sin();
        pts.push(v(dir * w * 0.45, z + 12.0 + bend));
        tight.push(pts.len());
        pts.push(v(dir * (w + 60.0), z + 48.0));
        pts.push(v(dir * (w + 34.0), z + 92.0));
        pts.push(v(dir * w * 0.5, z + 112.0 - bend));
        pts.push(v(-dir * 20.0, z + 128.0 + bend * 0.5));
        z += 150.0;
        dir = -dir;
    }
    pts.push(v(dir * 210.0, z + 4.0));
    let main = road(&mut c, "Pass road", 2, &pts, false, 12);
    // the hill comes to the road, not the road to every bump of it
    c.s.edit_road(&main, |r| r.shape_terrain = 28.0);
    c.commit("Shape");
    set_layout(&mut c, &main, false);
    let len = c.world.curves[0].len;
    let p = on_road(&c, &main, 60.0, 0.0);
    c.place("start_line", p, None, 0.0);
    let p = on_road(&c, &main, len - 60.0, 0.0);
    c.place("finish_line", p, None, 0.0);
    for k in [1.0, 2.0] {
        let p = on_road(&c, &main, len * k / 3.0, 0.0);
        c.place("sector_line", p, None, 0.0);
    }
    c.opts.count = 6;
    let p = on_road(&c, &main, 50.0, -1.5);
    c.place("grid_spot", p, None, 0.0);
    c.opts.count = 1;
    let p = on_road(&c, &main, 20.0, 0.0);
    c.place("hotlap_start", p, None, 0.0);
    for (s, name) in [(12.0, "Foot of the pass"), (len - 25.0, "Summit")] {
        let p = on_road(&c, &main, s, 0.0);
        let id = c.place("freeroam_place", p, None, 0.0).remove(0);
        c.s.edit(&id, |o| o.set("name", name));
    }
    cameras(&mut c, &main, 420.0);
    for i in 0..tight.len() {
        let q = c.s.roads[0].nodes[tight[i]].pos;
        if let Some((k, u, _)) = c.world.curves[0].nearest(q) {
            let s = c.world.curves[0].lerp(k, u).s;
            let (a, b) = (c.world.curves[0].at(s - 12.0), c.world.curves[0].at(s + 12.0));
            let left = a.zip(b).is_some_and(|(a, b)| a.fwd.cross(b.fwd).y > 0.0);
            // outside of the bend, read by who drives up
            if let Some(q) = c.world.curves[0].at(s - 14.0) {
                let p = c.world.drop(q.at(if left { 5.6 } else { -5.6 }, 0.0));
                c.opts.asset = if left { "sign_bend_left" } else { "sign_bend_right" }.into();
                c.place("prop", p, Some(yaw_of(-q.fwd)), 0.0);
            }
        }
    }
    for i in 0..22 {
        let a = i as f32 * 2.399;
        let q = Vec2::new(a.sin() * (330.0 + 300.0 * (i as f32 * 0.7).cos().abs()), -700.0 + i as f32 * 66.0);
        wood(&mut c, q, 125.0, 0.9, &["tree_spruce", "tree_beech", "tree_pine"]);
    }
    c.opts.row_asset = "armco".into();
    c
}

fn drift(dir: PathBuf, mut s: State) -> Core {
    let mut t = Terrain::flat(257, 257, 2.0, 0.0, 0);
    let (cell, x0, z0) = (t.cell, t.x0, t.z0);
    t.fill(|i, j| {
        let (x, z) = (x0 + i as f32 * cell, z0 + j as f32 * cell);
        let out = ((x.abs() - 100.0).max(z.abs() - 70.0)).max(0.0);
        let k = (out / 90.0).min(1.0);
        (hills(x, z, 160.0, 4, 4) * 6.0 * k + k * k * 5.0, if out <= 0.0 { 6 } else if out < 8.0 { 3 } else { 0 })
    });
    s.terrain = Some(t);
    let mut c = Core::new(dir, s);
    let yard = [v(-103.0, -73.0), v(103.0, -73.0), v(103.0, 73.0), v(-103.0, 73.0)];
    for i in 0..4 {
        c.opts.row_asset = if i == 1 { "tyre_wall".into() } else { "concrete_barrier".into() };
        let (a, b) = (yard[i], yard[(i + 1) % 4]);
        // (a way in on one side)
        if i == 0 { c.place_points("line_of_props", &[a, v(-12.0, -73.0)]); c.place_points("line_of_props", &[v(12.0, -73.0), b]) } else { c.place_points("line_of_props", &[a, b]) };
    }
    c.opts.asset = "cone".into();
    for (cx, cz, r, n) in [(-50.0, 0.0, 14.0, 10), (45.0, 20.0, 11.0, 8), (45.0, -28.0, 9.0, 7)] {
        for i in 0..n {
            let a = i as f32 / n as f32 * std::f32::consts::TAU;
            c.place("prop", v(cx + a.cos() * r, cz + a.sin() * r), Some(0.0), 0.0);
        }
    }
    for x in [-104.5f32, 104.5] {
        for z in [-60.0, 0.0, 60.0] {
            let p = c.world.drop(v(x, z));
            c.opts.asset = "lamp".into();
            c.place("prop", p, Some(if x > 0.0 { -90.0 } else { 90.0 }), 0.0);
            c.place("light", c.world.drop(v(x - x.signum() * 2.0, z)) + Vec3::Y * 3.0, Some(0.0), 0.0);
        }
    }
    c.opts.asset = "grandstand".into();
    c.place("prop", c.world.drop(v(0.0, 82.0)), Some(180.0), 0.0);
    c.opts.count = 6;
    c.opts.apart = 5.0;
    c.place("pit_spot", v(-90.0, -62.0), Some(90.0), 0.0);
    c.opts.count = 1;
    c.place("hotlap_start", v(0.0, -60.0), Some(0.0), 0.0);
    c.place("freeroam_place", v(20.0, -60.0), Some(0.0), 0.0);
    for (x, z) in [(-200.0, 150.0), (190.0, 160.0), (180.0, -190.0), (-190.0, -180.0)] {
        wood(&mut c, Vec2::new(x, z), 55.0, 1.1, &["tree_oak", "bush"]);
    }
    c.opts.asset = "cone".into();
    c.opts.apart = 8.0;
    c
}

fn straight(dir: PathBuf, mut s: State) -> Core {
    let mut t = Terrain::flat(257, 769, 2.5, 0.0, 0);
    let (cell, x0, z0) = (t.cell, t.x0, t.z0);
    t.fill(|i, j| {
        let (x, z) = (x0 + i as f32 * cell, z0 + j as f32 * cell);
        let k = ((x.abs() - 45.0) / 150.0).clamp(0.0, 1.0);
        (hills(x, z, 260.0, 4, 8) * 14.0 * k, if hills(x, z, 70.0, 3, 5) > 0.3 { 1 } else { 0 })
    });
    s.terrain = Some(t);
    let mut c = Core::new(dir, s);
    let main = road(&mut c, "Straight", 0, &[v(0.0, -780.0), v(0.0, -300.0), v(0.0, 300.0), v(0.0, 780.0)], false, 0);
    c.s.edit_road(&main, |r| {
        r.nodes.iter_mut().for_each(|n| n.width = 18.0);
        (r.edge_left, r.edge_right) = ("wall".into(), "wall".into());
        r.markings = "one_way".into();
        r.lanes = (2, 0);
    });
    c.commit("Straight");
    set_layout(&mut c, &main, false);
    c.place("start_line", v(0.0, -640.0), None, 0.0);
    c.place("finish_line", v(0.0, -640.0 + 1000.0), None, 0.0);
    c.place("sector_line", v(0.0, -640.0 + 402.3), None, 0.0);
    for (i, x) in [4.5, -4.5].iter().enumerate() {
        let id = c.place("grid_spot", v(*x, -646.0), Some(0.0), 0.0).remove(0);
        c.s.edit(&id, |o| o.set("order", i));
    }
    c.place("hotlap_start", v(0.0, -720.0), Some(0.0), 0.0);
    c.opts.count = 6;
    c.place("pit_spot", v(4.5, -760.0), Some(0.0), 0.0);
    c.opts.count = 1;
    beside(&mut c, &main, 141.0, 0.0, "start_gantry", 90.0);
    for i in 0..2 {
        beside(&mut c, &main, 170.0 + i as f32 * 26.0, 6.0, "grandstand", 0.0);
    }
    cameras(&mut c, &main, 300.0);
    for z in [-500.0, -150.0, 200.0, 560.0] {
        for x in [-190.0, 200.0] {
            wood(&mut c, Vec2::new(x, z + x * 0.3), 75.0, 0.9, &["tree_oak", "tree_beech"]);
        }
    }
    c
}

fn island(dir: PathBuf, mut s: State) -> Core {
    let mut t = Terrain::flat(1025, 1025, 4.0, 0.0, 0);
    let (cell, x0, z0) = (t.cell, t.x0, t.z0);
    let coast = |x: f32, z: f32| -> f32 {
        let a = x.atan2(z);
        1450.0 + 210.0 * (a * 3.0 + 0.6).sin() + 90.0 * (a * 7.0).cos() - x.hypot(z)
    };
    t.fill(|i, j| {
        let (x, z) = (x0 + i as f32 * cell, z0 + j as f32 * cell);
        // metres in from the coast
        let d = coast(x, z);
        let h = if d < 0.0 { (d * 0.05).max(-14.0) } else {
            let in_ = (d / 900.0).min(1.0);
            (d * 0.045).min(7.0) + in_ * in_ * (105.0 + 75.0 * hills(x, z, 700.0, 5, 17)) + hills(x, z, 160.0, 3, 2) * 4.0 * in_
        };
        let k = if h < 2.6 { 4 } else if h > 100.0 && hills(x, z, 50.0, 3, 1) > 0.1 { 5 } else if hills(x, z, 240.0, 3, 6) > 0.25 { 1 } else { 0 };
        (h, k)
    });
    s.terrain = Some(t);
    s.set_meta("sea_level", json!(0.0));
    let mut c = Core::new(dir, s);
    // the coast road, 230 m in
    let n = 34;
    let pts: Vec<Vec3> = (0..n).map(|i| {
        let a = i as f32 / n as f32 * std::f32::consts::TAU;
        let r = coast(a.sin(), a.cos()) + 1.0 - 230.0 + 30.0 * (a * 9.0).sin();
        v(a.sin() * r, a.cos() * r)
    }).collect();
    let ring = road(&mut c, "Coast road", 1, &pts, true, 6);
    set_layout(&mut c, &ring, true);
    // over the hill
    let m = pts.len();
    let (a, b) = (pts[2], pts[2 + m / 2]);
    let over: Vec<Vec3> = (0..=9).map(|i| {
        let t = i as f32 / 9.0;
        let p = a.lerp(b, t);
        let side = right_of(b - a) * (t * std::f32::consts::PI * 3.0).sin() * 190.0 * (t * std::f32::consts::PI).sin();
        p + side
    }).collect();
    let mid = road(&mut c, "Hill road", 2, &over, false, 8);
    let last = c.s.road(&mid).unwrap().nodes.len() - 1;
    c.snap_node(&mid, 0);
    c.snap_node(&mid, last);
    c.s.edit_road(&mid, |r| r.shape_terrain = 24.0);
    c.commit("Hill road");
    let len = c.world.curves[0].len;
    let p = on_road(&c, &ring, 30.0, 0.0);
    c.place("start_line", p, None, 0.0);
    c.opts.count = 8;
    let p = on_road(&c, &ring, 20.0, -1.8);
    c.place("grid_spot", p, None, 0.0);
    c.opts.count = 1;
    let p = on_road(&c, &ring, len - 200.0, 0.0);
    c.place("hotlap_start", p, None, 0.0);
    // villages on the coast road
    for (k, (at, name)) in [(0.07, "North village"), (0.33, "Harbour"), (0.58, "South village"), (0.83, "Lighthouse bay")].iter().enumerate() {
        let s = at * len;
        for i in 0..9 {
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            let what = if (i + k) % 5 == 3 { "shed" } else { "house_a" };
            beside(&mut c, &ring, s + (i / 2) as f32 * 21.0, side * (6.0 + (i % 3) as f32 * 2.0), what, 0.0);
        }
        for i in 0..5 {
            beside(&mut c, &ring, s - 6.0 + i as f32 * 26.0, 1.5, "lamp", 0.0);
        }
        if k % 2 == 0 {
            beside(&mut c, &ring, s - 40.0, 5.0, "petrol_station", 0.0);
        }
        let p = on_road(&c, &ring, s - 14.0, 0.0);
        let id = c.place("freeroam_place", p, None, 0.0).remove(0);
        c.s.edit(&id, |o| {
            o.set("name", *name);
            if k % 2 == 0 { o.set("type", "gas") }
        });
    }
    let p = c.world.drop(c.s.road(&mid).unwrap().nodes[4].pos);
    let id = c.place("freeroam_place", p, None, 0.0).remove(0);
    c.s.edit(&id, |o| {
        o.set("name", "Hill top");
        o.set("type", "landmark");
    });
    for i in 0..18 {
        let a = i as f32 * 2.399;
        let r = 250.0 + (i as f32 / 18.0).sqrt() * 780.0;
        wood(&mut c, Vec2::new(a.sin() * r, a.cos() * r), 95.0, 0.7, if i % 3 == 0 { &["tree_spruce", "tree_beech"] } else { &["tree_oak", "tree_beech", "bush"] });
    }
    c
}

/// A view that shows the map well, for its picture: of many, the one with the
/// most road and things in it that no hill hides.
pub fn postcard(c: &Core) -> (Vec3, Vec3) {
    let lap = c.lap_line().map(|x| x.1);
    let mut road: Vec<Vec3> = c.world.curves.iter().flat_map(|k| k.s.iter().step_by(5).map(|s| s.pos)).collect();
    if let (true, Some(l)) = (road.is_empty(), &lap) {
        road = l.s.iter().step_by(5).map(|s| s.pos).collect();
    }
    let stands = |k: &str| matches!(k, "prop" | "parked_car" | "scatter" | "crowd" | "line_of_props");
    let things: Vec<Vec3> = c.s.objects.iter().filter(|o| stands(&o.kind)).map(|o| o.pos).collect();
    let mut focus: Vec<Vec3> = c.s.objects.iter().filter(|o| matches!(o.kind.as_str(), "start_line" | "freeroam_place")).take(3).map(|o| o.pos).collect();
    if let Some(l) = &lap {
        focus.extend((0..8).filter_map(|i| l.at(l.len * i as f32 / 8.0)).map(|s| s.pos));
    }
    let all = if road.is_empty() { &things } else { &road };
    if !all.is_empty() {
        focus.push(all.iter().sum::<Vec3>() / all.len() as f32);
    }
    // (up to 600 of each: a picture is chosen in a few milliseconds)
    let thin = |v: Vec<Vec3>| -> Vec<Vec3> { let k = (v.len() / 600).max(1); v.into_iter().step_by(k).collect() };
    let (road, things) = (thin(road), thin(things));
    let mut found: Vec<(f32, Vec3, Vec3)> = Vec::new();
    for at in &focus {
        for k in 0..12 {
            let f = dir_of(k as f32 * 30.0 + 7.0);
            for d in [70.0f32, 130.0, 240.0, 450.0, 800.0] {
                let mut eye = *at - f * d + Vec3::Y * d * 0.34;
                if let Some(y) = c.land(eye) {
                    eye.y = eye.y.max(y + 14.0);
                }
                let vp = glam::Mat4::perspective_infinite_rh(0.87, 16.0 / 9.0, 0.5) * glam::Mat4::look_at_rh(eye, *at, Vec3::Y);
                let mut seen = [[0u8; 24]; 14];
                let mut mark = |p: &Vec3, v: u8, reach: f32| {
                    let q = vp * p.extend(1.0);
                    if q.w > 5.0 && q.w < reach {
                        let (x, y) = ((q.x / q.w * 0.5 + 0.5) * 24.0, (0.5 - q.y / q.w * 0.5) * 14.0);
                        if x >= 0.0 && y >= 0.0 && x < 24.0 && y < 14.0 {
                            let s = &mut seen[y as usize][x as usize];
                            *s = (*s).max(v);
                        }
                    }
                };
                things.iter().for_each(|p| mark(p, 2, 450.0));
                road.iter().for_each(|p| mark(p, 3, 1500.0));
                let score = seen.iter().flatten().map(|s| *s as f32).sum::<f32>();
                found.push((score, eye, *at));
            }
        }
    }
    found.sort_by(|a, b| b.0.total_cmp(&a.0));
    // hidden behind a hill, or with a tree before the eye: the next one
    let best = found.iter().take(40).map(|(s, eye, at)| {
        let clear = (1..12).filter(|i| {
            let p = eye.lerp(*at, *i as f32 / 12.0);
            c.land(p).map_or(true, |y| y < p.y - 0.5)
        }).count() as f32 / 11.0;
        let tree = c.s.objects.iter().any(|w| w.kind == "scatter" && c.land(*eye).is_some_and(|y| eye.y - y < 24.0) && super::things::inside(&w.list("points"), eye.x, eye.z));
        (s * clear * if tree { 0.4 } else { 1.0 }, *eye, *at)
    }).max_by(|a, b| a.0.total_cmp(&b.0));
    match best {
        Some((s, eye, at)) if s > 0.0 => (eye, at),
        _ => first_view(c),
    }
}

/// Where the camera starts on a map: over its start, or its middle.
pub fn first_view(c: &Core) -> (Vec3, Vec3) {
    let start = c.s.objects.iter().find(|o| o.kind == "start_line").or_else(|| c.s.objects.iter().find(|o| matches!(o.kind.as_str(), "grid_spot" | "hotlap_start" | "pit_spot" | "freeroam_place")));
    if let Some(o) = start {
        let f = dir_of(c.heading(o.pos, o.yaw));
        let eye = o.pos - f * 44.0 + right_of(f) * 3.0 + Vec3::Y * 17.0;
        // in a wood it stands over the road, where no tree is
        if let Some((_, l)) = c.lap_line() {
            let wood = c.s.objects.iter().filter(|w| w.kind == "scatter").any(|w| {
                let p = w.list("points");
                (0..8).any(|k| { let q = eye + dir_of(k as f32 * 45.0) * 15.0; super::things::inside(&p, q.x, q.z) })
            });
            if let (true, Some((i, u, _))) = (wood, l.nearest(o.pos)) {
                let s = l.lerp(i, u).s;
                if let Some(q) = l.at(if l.closed { s - 40.0 } else { (s - 40.0).max(2.0) }) {
                    return (q.pos + Vec3::Y * 11.0, o.pos + f * 22.0);
                }
            }
        }
        return (eye, o.pos + f * 22.0);
    }
    if let Some((_, l)) = c.lap_line() {
        let s = l.s[0];
        return (s.pos - s.fwd * 45.0 + s.right * 14.0 + Vec3::Y * 20.0, s.pos + s.fwd * 25.0);
    }
    let m = c.world.drop(Vec3::Y * 2000.0);
    let m = if m.y > 1999.0 { Vec3::ZERO } else { m };
    (m + Vec3::new(0.0, 45.0, -90.0), m)
}

/// The ground under a stroke made level first (used by the tests).
#[allow(dead_code)]
pub fn level(t: &mut Terrain, at: Vec2, r: f32, y: f32) {
    for _ in 0..60 {
        t.stroke(&Stroke { brush: Brush::Flatten, at, radius: r, strength: 1.0, hard: 0.7, kind: 0, level: y, seed: 0 }, 0.05);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_template_is_a_map_that_can_be_driven() {
        for (id, name, _) in TEMPLATES {
            let d = super::super::project::tmp(&format!("tpl_{id}"));
            let t0 = std::time::Instant::now();
            let mut c = make(id, d.clone(), id, name).unwrap();
            let made = t0.elapsed();
            assert!(!c.unsaved());
            c.save().unwrap();
            let s = super::super::project::load(&d).unwrap();
            assert_eq!(s.to_json(), c.s.to_json(), "{id}: saved and read again is the same");
            // every place stands on the ground
            for o in c.s.objects.iter().filter(|o| super::super::kinds::kind(&o.kind).shape == super::super::kinds::Shape::Car) {
                let h = c.world.probe(o.pos.x, o.pos.z, o.pos.y + 2.0).unwrap_or_else(|| panic!("{id}: {} hangs in the air", o.id));
                assert!((h.p.y - o.pos.y).abs() < 0.35, "{id}: {} {} is {:.2} m off the ground", o.kind, o.id, o.pos.y - h.p.y);
            }
            // no ground through a road
            for (r, k) in c.s.roads.iter().zip(&c.world.curves) {
                let mut over: f32 = 0.0;
                let mut steep: f32 = 0.0;
                for (i, q) in k.s.iter().enumerate() {
                    for side in [-0.9, 0.0, 0.9] {
                        let p = q.at(side * q.width * 0.5, 0.0);
                        if let Some((y, ..)) = c.world.ground.as_ref().and_then(|g| g.sample(p.x, p.z)) {
                            over = over.max(y - p.y);
                        }
                    }
                    if i > 0 {
                        steep = steep.max((q.pos.y - k.s[i - 1].pos.y).abs() / flat(q.pos, k.s[i - 1].pos).max(0.1));
                    }
                }
                assert!(over < 0.05, "{id}: {}: ground {over:.2} m over the road", r.name);
                assert!(steep < 0.22, "{id}: {}: {:.0} % steep", r.name, steep * 100.0);
            }
            println!("{id}: {} things, {} roads, {made:.1?}", c.s.objects.len(), c.s.roads.len());
            std::fs::remove_dir_all(&d).unwrap();
        }
    }
}
