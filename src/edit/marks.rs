//! Paint on the road: arrows, zebra crossings, stop lines, parking bays.
//! Each is a flat shape made here for the width it is needed in; the ones a
//! map uses are written into its `assets\` folder, where the builder finds
//! them like any shape of a map maker's own. Their names say what they are:
//! `mark_zebra_70` is a zebra crossing for a road 7.0 m wide.

use super::library::{place, Asset};
use super::mesh::{mat, Mesh};
use super::ops::flat;
use super::project::{dir_of, yaw_of, Object, State};
use super::Core;
use glam::{Mat4, Vec2, Vec3};
use serde_json::json;
use std::path::Path;

/// (id, name, what it is)
pub const MARKS: &[(&str, &str, &str)] = &[
    ("arrow", "Arrow ahead", "in the lane you click"),
    ("left", "Arrow left", "in the lane you click"),
    ("right", "Arrow right", "in the lane you click"),
    ("stop", "Stop line", "across the lane you click"),
    ("yield", "Give way line", "across the lane you click"),
    ("zebra", "Zebra crossing", "over the whole road"),
    ("bays", "Parking bays", "a row of 6 beside the road, or where you click"),
    ("grid", "Grid box", "where a car starts the race"),
];

/// Over the tarmac: seen from far without flickering, not felt.
const UP: f32 = 0.014;
const WHITE: [f32; 3] = [0.62, 0.62, 0.60];

type Poly = Vec<Vec2>;

/// The pieces of a mark, x to the right and y ahead. Each is convex.
fn pieces(kind: &str, w: f32) -> Vec<Poly> {
    let rect = |x0: f32, y0: f32, x1: f32, y1: f32| vec![Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)];
    let v = |p: &[(f32, f32)]| p.iter().map(|p| Vec2::new(p.0, p.1)).collect::<Poly>();
    match kind {
        "arrow" => vec![rect(-0.09, -2.4, 0.09, 0.7), v(&[(-0.42, 0.7), (0.42, 0.7), (0.0, 2.4)])],
        "left" | "right" => {
            let k = if kind == "left" { -1.0 } else { 1.0 };
            let mut p = vec![rect(-0.09, -2.4, 0.09, 0.9), v(&[(-0.09, 0.9), (0.09, 0.9), (0.55, 1.45), (0.38, 1.6)]), v(&[(0.25, 1.75), (0.75, 1.25), (1.05, 2.1)])];
            p.iter_mut().flatten().for_each(|q| q.x *= k);
            if k < 0.0 {
                p.iter_mut().for_each(|q| q.reverse());
            }
            p
        }
        "stop" => vec![rect(-w * 0.5, -0.25, w * 0.5, 0.25)],
        "yield" => {
            let n = (w / 0.75).floor().max(1.0) as usize;
            (0..n).map(|i| { let x = (i as f32 + 0.5 - n as f32 * 0.5) * 0.75; v(&[(x - 0.25, 0.3), (x, -0.3), (x + 0.25, 0.3)]) }).collect()
        }
        "zebra" => {
            let n = ((w - 0.4) / 1.0).floor().max(1.0) as usize;
            (0..n).map(|i| { let x = i as f32 + 0.5 - n as f32 * 0.5; rect(x - 0.25, -2.0, x + 0.25, 2.0) }).collect()
        }
        // w: how many; 2.5 m each, 5 m deep, open towards the road (-y)
        "bays" => {
            let n = w.round().max(1.0);
            let mut p: Vec<Poly> = (0..=n as usize).map(|i| { let x = (i as f32 - n * 0.5) * 2.5; rect(x - 0.06, -2.5, x + 0.06, 2.5) }).collect();
            p.push(rect(-n * 1.25 - 0.06, 2.44, n * 1.25 + 0.06, 2.56));
            p
        }
        "grid" => vec![rect(-1.25, 2.4, 1.25, 2.55), rect(-1.25, 1.4, -1.13, 2.4), rect(1.13, 1.4, 1.25, 2.4)],
        _ => Vec::new(),
    }
}

/// A mark by its name: `mark_<kind>_<width in 10 cm>`.
fn named(id: &str) -> Option<(&str, f32)> {
    let (kind, w) = id.strip_prefix("mark_")?.rsplit_once('_')?;
    let w: f32 = w.parse::<u32>().ok().filter(|w| (1..=600).contains(w))? as f32 / 10.0;
    MARKS.iter().find(|m| m.0 == kind).map(|m| (m.0, w))
}

fn id_of(kind: &str, w: f32) -> String {
    format!("mark_{kind}_{:.0}", (w * 10.0).round().clamp(1.0, 600.0))
}

/// The shape: x to the right of the way it points... which is -x for a thing
/// looking along +z.
fn points(kind: &str, w: f32) -> Vec<Vec<Vec3>> {
    pieces(kind, w).into_iter().map(|p| p.into_iter().map(|q| Vec3::new(-q.x, UP, q.y)).collect()).collect()
}

pub fn asset(id: &str) -> Option<Asset> {
    let (kind, w) = named(id)?;
    let mut m = Mesh::default();
    for p in points(kind, w) {
        let i: Vec<u32> = p.iter().map(|q| m.push(*q, Vec3::Y, WHITE, mat::PLAIN, [0.0; 2], [0.0; 2])).collect();
        for k in 1..i.len() - 1 {
            // (seen from above)
            let up = (p[k] - p[0]).cross(p[k + 1] - p[0]).y > 0.0;
            m.i.extend(if up { [i[0], i[k], i[k + 1]] } else { [i[0], i[k + 1], i[k]] });
        }
    }
    let (lo, hi) = m.bounds();
    let name = MARKS.iter().find(|x| x.0 == kind)?.1;
    Some(Asset { id: id.into(), name: name.into(), group: "Road paint".into(), size: hi - lo, mesh: m, solid: false, spacing: 0.0, chain: false, wild: false, hits: Vec::new(), lo, hi, icon: Default::default() })
}

/// Its pieces, for showing it before it is painted.
pub fn outline(id: &str) -> Vec<Vec<Vec3>> {
    named(id).map_or(Vec::new(), |(k, w)| points(k, w))
}

/// The same for the builder: Wavefront text.
pub fn obj(id: &str) -> Option<String> {
    let (kind, w) = named(id)?;
    let mut t = String::from("# road paint, made by the track editor\nmtllib road_paint.mtl\nusemtl road_paint\nvn 0 1 0\n");
    let mut n = 1;
    for mut p in points(kind, w) {
        if (p[1] - p[0]).cross(p[2] - p[0]).y < 0.0 {
            p.reverse();
        }
        p.iter().for_each(|q| t += &format!("v {:.4} {:.4} {:.4}\n", q.x, q.y, q.z));
        t += &format!("f{}\n", (0..p.len()).map(|k| format!(" {}//1", n + k)).collect::<String>());
        n += p.len();
    }
    Some(t)
}

const MTL: &str = "newmtl road_paint\nKd 0.62 0.62 0.60\nNs 40\n";

/// Writes the shapes a map uses, and takes away the ones it no longer does.
pub fn write(s: &State, dir: &Path) -> std::io::Result<()> {
    let used: std::collections::BTreeSet<&str> = s.objects.iter().map(|o| o.s("asset")).filter(|a| named(a).is_some()).collect();
    let d = dir.join("assets");
    if let Ok(list) = std::fs::read_dir(&d) {
        for f in list.flatten() {
            let n = f.file_name().to_string_lossy().to_string();
            if n.strip_suffix(".obj").is_some_and(|n| named(n).is_some() && !used.contains(n)) {
                let _ = std::fs::remove_file(f.path());
            }
        }
    }
    if used.is_empty() {
        return Ok(());
    }
    std::fs::create_dir_all(&d)?;
    let put = |n: &str, t: &str| if std::fs::read(d.join(n)).ok().as_deref() == Some(t.as_bytes()) { Ok(()) } else { std::fs::write(d.join(n), t) };
    put("road_paint.mtl", MTL)?;
    used.into_iter().try_for_each(|id| put(&format!("{id}.obj"), &obj(id).unwrap_or_default()))
}

/// Pitch and roll that lay a thing turned to `yaw` flat on ground whose up is
/// `n`.
pub fn lean(yaw: f32, n: Vec3) -> (f32, f32) {
    let pitch = dir_of(yaw).dot(n).atan2(n.y);
    let m = place(Vec3::ZERO, yaw, pitch.to_degrees(), 0.0, 1.0);
    let (x, y) = (m.x_axis.truncate(), m.y_axis.truncate());
    (pitch.to_degrees(), f32::atan2(-n.dot(x), n.dot(y)).to_degrees())
}

impl Core {
    /// Shapes of the map's marks the library does not have yet.
    pub fn need_marks(&mut self) {
        let mut add: Vec<&str> = self.s.objects.iter().map(|o| o.s("asset")).filter(|a| a.starts_with("mark_") && self.lib.get(a).is_none()).collect();
        add.sort_unstable();
        add.dedup();
        let made: Vec<_> = add.into_iter().filter_map(asset).map(std::sync::Arc::new).collect();
        self.lib.assets.extend(made);
    }

    /// Where a mark goes when clicked at `at`: its shape, place and heading.
    pub fn mark_at(&self, kind: &str, at: Vec3, yaw: Option<f32>, else_yaw: f32) -> (String, Vec3, f32) {
        let road = self.world.curves.iter().enumerate().filter_map(|(i, c)| {
            let (k, u, side) = c.nearest(at)?;
            let q = c.lerp(k, u);
            let reach = q.width * 0.5 + if kind == "bays" { 9.0 } else { 0.5 };
            (side.abs() < reach && (q.pos.y - at.y).abs() < 4.0 && flat(q.pos, at) < reach + 0.5).then_some((side.abs(), i, q, side))
        }).min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, i, q, side)) = road.filter(|_| yaw.is_none()) else {
            let w = match kind { "zebra" => 7.0, "bays" => 6.0, "stop" | "yield" => 3.2, _ => 1.0 };
            return (id_of(kind, w), at, yaw.unwrap_or(else_yaw));
        };
        let r = &self.s.roads[i];
        // the lane clicked: they share the road evenly, inside its edge lines
        let (fwd, back) = (r.lanes.0, r.lanes.1);
        let n = (fwd + back).max(1) as f32;
        let lane = (q.width - 0.5) / n;
        let k = (((side + (q.width - 0.5) * 0.5) / lane).floor()).clamp(0.0, n - 1.0);
        let mid = (k + 0.5) * lane - (q.width - 0.5) * 0.5;
        // on the right of a two way road one drives along it (left where the
        // traffic keeps left)
        let left = self.s.meta.get("traffic").and_then(|t| t.get("side")).and_then(|v| v.as_str()) == Some("left");
        let along = if left { (k as u32) < fwd } else { k as u32 >= back };
        let f = if along { q.fwd } else { -q.fwd };
        match kind {
            "zebra" => (id_of(kind, q.width), q.at(0.0, 0.0), yaw_of(q.fwd)),
            "stop" | "yield" => (id_of(kind, lane - 0.15), q.at(mid, 0.0), yaw_of(f)),
            "bays" => {
                // on the side clicked, their open side to the road
                let s = side.signum();
                let p = q.at(s * (q.width * 0.5 + 2.7), 0.0);
                (id_of(kind, 6.0), p, yaw_of(q.right * s))
            }
            _ => (id_of(kind, 1.0), q.at(mid, 0.0), yaw_of(f)),
        }
    }

    /// Paints a mark there.
    pub fn mark(&mut self, kind: &str, at: Vec3, yaw: Option<f32>, else_yaw: f32) -> Option<String> {
        MARKS.iter().find(|m| m.0 == kind)?;
        let (id, p, yaw) = self.mark_at(kind, at, yaw, else_yaw);
        let h = self.world.probe(p.x, p.z, p.y + 2.0);
        let (p, n) = h.map_or((p, Vec3::Y), |h| (h.p, h.n));
        let (pitch, roll) = lean(yaw, n);
        let r = |v: f32| super::project::num((v * 100.0).round() / 100.0);
        let mut o = Object::new("prop", p, (yaw * 100.0).round() / 100.0);
        o.set("asset", json!(id));
        o.set("solid", json!(false));
        if pitch.abs() + roll.abs() > 0.02 {
            o.set("pitch", r(pitch));
            o.set("roll", r(roll));
        }
        let new = self.s.add(o);
        self.need_marks();
        self.commit(&format!("Paint: {}", MARKS.iter().find(|m| m.0 == kind)?.1.to_lowercase()));
        Some(new)
    }
}

/// Where and how a mark lies, for showing it before it is put down.
pub fn matrix(p: Vec3, yaw: f32, n: Vec3) -> Mat4 {
    let (pitch, roll) = lean(yaw, n);
    place(p, yaw, pitch, roll, 1.0)
}

#[cfg(test)]
mod tests {
    use super::super::project::right_of;
    use super::super::{project, script::run_all, templates};
    use super::*;

    #[test]
    fn it_lies_flat_on_a_slope() {
        for yaw in [0.0f32, 40.0, 135.0, -100.0] {
            for n in [Vec3::Y, Vec3::new(0.1, 1.0, 0.05), Vec3::new(-0.2, 1.0, 0.15)] {
                let n = n.normalize();
                let m = matrix(Vec3::ZERO, yaw, n);
                assert!(m.y_axis.truncate().distance(n) < 1e-3, "{yaw} {n}: {}", m.y_axis);
                assert!(m.z_axis.truncate().dot(dir_of(yaw)) > 0.95);
            }
        }
    }

    #[test]
    fn marks_find_their_lane_and_are_written() {
        let mut c = templates::make("empty", project::tmp("marks"), "m", "m").unwrap();
        run_all(&mut c, "road two_lane 0 -200 0 200").unwrap();
        // the road runs along +z: right is -x, there one drives along +z
        let at = |c: &Core, x: f32| c.world.drop(Vec3::new(x, 50.0, 20.0));
        let (p, q) = (at(&c, -1.5), at(&c, 1.5));
        let a = c.mark("arrow", p, None, 0.0).unwrap();
        let b = c.mark("stop", q, None, 0.0).unwrap();
        let (a, b) = (c.s.object(&a).unwrap().clone(), c.s.object(&b).unwrap().clone());
        assert!(a.pos.x < -1.2 && a.yaw.abs() < 3.0, "{a:?}");
        assert!(b.pos.x > 1.2 && (b.yaw.abs() - 180.0).abs() < 3.0, "{b:?}");
        let z = c.mark("zebra", p, None, 0.0).unwrap();
        assert_eq!(c.s.object(&z).unwrap().s("asset"), "mark_zebra_70");
        // an arrow to the left points to the left of the way driven
        let l = asset("mark_left_10").unwrap();
        assert!(l.hi.x > 0.9 && l.lo.x > -0.2, "left is +x of a thing looking along +z");
        assert!(right_of(Vec3::Z).x < 0.0);
        c.save().unwrap();
        let t = std::fs::read_to_string(c.dir.join("assets").join("mark_zebra_70.obj")).unwrap();
        assert!(t.matches("\nf ").count() == 6 && c.dir.join("assets").join("road_paint.mtl").is_file(), "{t}");
        // every face looks up
        for id in ["mark_arrow_10", "mark_left_10", "mark_right_10", "mark_stop_30", "mark_yield_30", "mark_bays_60", "mark_grid_10"] {
            let a = asset(id).unwrap();
            for t in a.mesh.i.chunks_exact(3) {
                let p = [0, 1, 2].map(|k| Vec3::from(a.mesh.v[t[k] as usize].p));
                assert!((p[1] - p[0]).cross(p[2] - p[0]).y > 0.0, "{id}");
            }
        }
        // read again it is all there; taken away, so are the files
        let d = Core::new(c.dir.clone(), project::load(&c.dir).unwrap());
        assert!(d.lib.get("mark_zebra_70").is_some() && d.lib.get("mark_arrow_10").is_some());
        run_all(&mut c, "undo").unwrap();
        c.save().unwrap();
        assert!(!c.dir.join("assets").join("mark_zebra_70.obj").exists() && c.dir.join("assets").join("mark_arrow_10.obj").exists());
        assert!(asset("mark_zebra_9999").is_none() && asset("mark_..\\x_10").is_none());
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
