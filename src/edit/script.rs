//! The editor by name, a command a line: what --edit-script runs and what
//! the tests are written in. The window's own commands (cam, shot, mouse,
//! key, wait, test) are in view.rs; everything here works without one.
//!
//!     place <kind> <x> <z> [yaw]          at the ground there
//!     points <kind> <x> <z> <x> <z> ...   an area, a row, a DRS zone
//!     road <preset> <x> <z> ... [close]   clicked point by point
//!     along <road> left|right <metres>    a row of things beside a road
//!     select all | none | kind <k> | node <road> <n> | point <id> <n> | <id> ...
//!     move <dx> <dz> [dy]   turn <deg>   ground   delete   duplicate
//!     copy   paste <x> <z>   set <field> <json or text>
//!     brush <raise|lower|smooth|flatten|noise|paint> <x> <z> [seconds]
//!     ramp <x> <z> <x> <z>
//!     insert <road> <x> <z>   split <road> <n>   close|join|smooth|bank|reverse <road>
//!     opt <name> <value>   tool <name>   bring [kinds]
//!     mark <kind> <x> <z> [yaw]   piece <tee|cross|round> <x> <z>   putset <n> <x> <z> [yaw]
//!     pits <x> <z> <x> <z>   rails <road>   kerb <road> <n>   strew <x> <z>   align | even | sameway
//!     land <file> [side n] [low n] [high n] ...   osm <file> [reach n] ...   settle [country]
//!     undo [n]   redo [n]   save   reload   print <id>
//!     expect <n> <kind | things | roads | joins | removed | picked>
//!     expect_saved   the file read again is the same map

use super::kinds::KINDS;
use super::terrain::{Brush, Stroke};
use super::{roads, Core, Sel, Tool};
use glam::{Vec2, Vec3};
use serde_json::Value;

pub fn brush_of(n: &str) -> Option<Brush> {
    Some(match n {
        "raise" => Brush::Raise,
        "lower" => Brush::Lower,
        "smooth" => Brush::Smooth,
        "flatten" => Brush::Flatten,
        "noise" => Brush::Noise,
        "paint" => Brush::Paint,
        _ => return None,
    })
}

pub fn tool_of(n: &str) -> Option<Tool> {
    Some(match n {
        "select" => Tool::Select,
        "road" => Tool::Road,
        "ramp" => Tool::Ramp,
        "strew" => Tool::Strew,
        "pits" => Tool::Pits,
        n if n.starts_with("mark_") => Tool::Mark(super::marks::MARKS.iter().position(|m| m.0 == &n[5..])?),
        n if n.starts_with("piece_") => Tool::Piece(super::roadwork::PIECES.iter().position(|m| m.0 == &n[6..])?),
        n if n.starts_with("set_") => Tool::Set(n[4..].parse().ok()?),
        n => match brush_of(n) {
            Some(b) => Tool::Brush(b),
            None => Tool::Place(KINDS.iter().position(|k| k.id == n)?),
        },
    })
}

/// Runs one command; the answer is for the log. None: not one of these.
pub fn run(c: &mut Core, line: &str) -> Option<Result<String, String>> {
    let w: Vec<&str> = line.split_whitespace().collect();
    c.undo.note(&c.sel);
    let Some((&cmd, a)) = w.split_first() else { return Some(Ok(String::new())) };
    let f = |i: usize| -> Result<f32, String> { a.get(i).ok_or(format!("{cmd}: a number is missing"))?.parse::<f32>().map_err(|_| format!("{cmd}: {:?} is not a number", a[i])) };
    let nums = |from: usize| -> Vec<f32> { a.iter().skip(from).filter_map(|x| x.parse().ok()).collect() };
    let at = |c: &Core, x: f32, z: f32| c.world.drop(Vec3::new(x, 1.0e5, z));
    let mut go = || -> Result<String, String> {
        let first = || a.first().copied().ok_or(format!("{cmd}: of what?"));
        let road = |c: &Core| -> Result<String, String> {
            let r = first()?;
            c.s.road(r).map(|r| r.id.clone()).ok_or(format!("{cmd}: no road {r:?}"))
        };
        let need = |ok: bool, c: &Core| if ok { Ok(String::new()) } else { Err(c.said.as_ref().map_or("nothing happened".into(), |s| s.0.clone())) };
        Ok(match cmd {
            "place" => {
                let k = first()?;
                if !KINDS.iter().any(|x| x.id == k) {
                    return Err(format!("no kind {k:?}"));
                }
                let p = at(c, f(1)?, f(2)?);
                c.place(k, p, f(3).ok(), 0.0).join(" ")
            }
            "points" => {
                let p: Vec<Vec3> = nums(1).chunks_exact(2).map(|p| at(c, p[0], p[1])).collect();
                c.place_points(first()?, &p).ok_or(c.said.as_ref().map_or("not put down".into(), |s| s.0.clone()))?
            }
            "road" => {
                let p = roads::PRESETS.iter().position(|p| p.id == a.first().copied().unwrap_or("")).ok_or("road: which preset?")?;
                c.set_tool(Tool::Road);
                c.opts.preset = p;
                for q in nums(1).chunks_exact(2) {
                    let p = at(c, q[0], q[1]);
                    c.road_click(p);
                }
                let id = c.sel.first().map(|s| s.id().to_string()).ok_or("no road was made")?;
                if a.last() == Some(&"close") {
                    c.close_road(&id);
                }
                c.stop_drawing();
                id
            }
            "along" => {
                let r = road(c)?;
                let side = if a.get(1) == Some(&"left") { -1.0 } else { 1.0 };
                c.row_along(&r, side, f(2)?).ok_or("no row was made")?
            }
            "select" => {
                c.sel = match a {
                    ["all"] => c.s.objects.iter().map(|o| Sel::Object(o.id.clone())).chain(c.s.roads.iter().map(|r| Sel::Road(r.id.clone()))).collect(),
                    ["none"] => Vec::new(),
                    ["kind", k] => c.s.objects.iter().filter(|o| o.kind == *k).map(|o| Sel::Object(o.id.clone())).collect(),
                    ["node", r, n] => vec![Sel::Node(r.to_string(), n.parse().map_err(|_| "which node?")?)],
                    ["point", r, n] => vec![Sel::Point(r.to_string(), n.parse().map_err(|_| "which point?")?)],
                    ids => ids.iter().map(|i| {
                        if c.s.object(i).is_some() { Ok(Sel::Object(i.to_string())) } else if c.s.road(i).is_some() { Ok(Sel::Road(i.to_string())) } else { Err(format!("nothing is called {i:?}")) }
                    }).collect::<Result<_, _>>()?,
                };
                format!("{} picked", c.sel.len())
            }
            "move" => {
                let stick = c.opts.stick;
                c.move_by(Vec3::new(f(0)?, f(2).unwrap_or(0.0), f(1)?), stick);
                String::new()
            }
            "turn" => {
                c.turn_by(f(0)?);
                String::new()
            }
            "ground" => {
                c.to_ground();
                String::new()
            }
            "delete" => format!("{} deleted", c.delete()),
            "duplicate" => c.duplicate().join(" "),
            "copy" => format!("{} copied", c.copy()),
            "paste" => {
                let p = at(c, f(0)?, f(1)?);
                c.paste(p).join(" ")
            }
            "set" => {
                let t = a[1..].join(" ");
                let v: Value = serde_json::from_str(&t).unwrap_or(Value::String(t));
                let n = c.set_field(first()?, v);
                if n == 0 {
                    return Err(format!("nothing picked has {:?}", first()?));
                }
                c.commit(&format!("Set {}", first()?));
                format!("{n} set")
            }
            "brush" => {
                let b = brush_of(first()?).ok_or("which brush?")?;
                let p = Vec2::new(f(1)?, f(2)?);
                let o = c.opts.clone();
                let level = c.world.probe(p.x, p.y, 1e5).map_or(0.0, |h| h.p.y);
                let t = c.s.terrain.as_mut().ok_or("this map has no ground of its own")?;
                for _ in 0..(f(3).unwrap_or(1.0) * 60.0) as usize {
                    t.stroke(&Stroke { brush: b, at: p, radius: o.radius, strength: o.strength, hard: o.hard, kind: o.paint, level, seed: 1 }, 1.0 / 60.0);
                }
                c.commit("Shape the ground");
                String::new()
            }
            "ramp" => {
                let (p, q) = (at(c, f(0)?, f(1)?), at(c, f(2)?, f(3)?));
                let w = c.opts.ramp_width;
                c.s.terrain.as_mut().ok_or("this map has no ground of its own")?.ramp(p, q, w, w * 0.8);
                c.commit("Ramp");
                String::new()
            }
            "insert" => {
                let r = road(c)?;
                let p = at(c, f(1)?, f(2)?);
                let n = c.insert_node(&r, p).ok_or("not on the road")?;
                c.commit("Add a road point");
                n.to_string()
            }
            "split" => {
                let r = road(c)?;
                let n = f(1)? as usize;
                c.split_road(&r, n).ok_or("not cut")?
            }
            "close" => { let r = road(c)?; c.close_road(&r); need(c.s.road(&r).unwrap().closed, c)? }
            "join" => { let r = road(c)?; let n = c.join_crossings(&r); need(n > 0, c)?; n.to_string() }
            "smoothroad" => { let r = road(c)?; c.smooth_road(&r); String::new() }
            "bank" => { let r = road(c)?; c.bank_road(&r, 8.0); String::new() }
            "reverse" => { let r = road(c)?; c.reverse_road(&r); String::new() }
            "opt" => {
                let t = a[1..].join(" ");
                let n = t.parse::<f32>();
                let num = || n.clone().map_err(|_| format!("opt {}: {t:?} is not a number", a[0]));
                match first()? {
                    "radius" => c.opts.radius = num()?,
                    "strength" => c.opts.strength = num()?,
                    "hard" => c.opts.hard = num()?,
                    "paint" => c.opts.paint = num()? as u8,
                    "preset" => c.opts.preset = roads::PRESETS.iter().position(|p| p.id == t).ok_or(format!("no road preset {t:?}"))?,
                    "asset" => c.opts.asset = t,
                    "row" => c.opts.row_asset = t,
                    "every" => c.opts.row_every = num()?,
                    "scatter" => c.opts.scatter = t.split(' ').map(str::to_string).collect(),
                    "density" => c.opts.per_100m2 = num()?,
                    "count" => c.opts.count = num()? as u32,
                    "apart" => c.opts.apart = num()?,
                    "model" => c.opts.model = t,
                    "pose" => c.opts.pose = t,
                    "animal" => c.opts.animal = t,
                    "herd" => c.opts.herd = t,
                    "snap" => c.opts.snap = t != "0" && t != "off",
                    "line" => c.opts.line = t != "0" && t != "off",
                    "stick" => c.opts.stick = t != "0" && t != "off",
                    "ramp_width" => c.opts.ramp_width = num()?,
                    k => return Err(format!("no option {k:?}")),
                }
                String::new()
            }
            "tool" => {
                c.set_tool(tool_of(first()?).ok_or(format!("no tool {:?}", a[0]))?);
                String::new()
            }
            "bring" => format!("{} brought in", c.bring_in(a)),
            // mark <kind> <x> <z> [yaw]   piece <tee|cross|round> <x> <z> [yaw]
            // putset <number> <x> <z> [yaw]
            "mark" | "piece" | "putset" => {
                let (p, yaw) = (at(c, f(1)?, f(2)?), f(3).ok());
                let ok = match cmd {
                    "mark" => c.mark(first()?, p, yaw, 0.0).is_some(),
                    "piece" => c.piece(first()?, p, yaw.unwrap_or(0.0)),
                    _ => {
                        let set = c.sets.get(f(0)? as usize).cloned().ok_or("no such set")?;
                        let (p, y) = c.set_at(&set, p, yaw, 0.0);
                        !c.put_set(&set, p, y, &format!("Put down: {}", set.name)).is_empty()
                    }
                };
                if !ok {
                    return Err(c.said.take().map_or("nothing came of it".into(), |s| s.0));
                }
                String::new()
            }
            // pits <x> <z> <x> <z>   rails <road>   kerb <road> <n>
            // align | even | sameway   strew <x> <z> [calls]
            "pits" => { let (a, b) = (at(c, f(0)?, f(1)?), at(c, f(2)?, f(3)?)); if !c.pits_between(a, b) { return Err(c.said.take().map_or("no".into(), |s| s.0)); } String::new() }
            "rails" => format!("{} stretches", c.rail_drops(first()?)),
            // piece_is <road> <n> <bridge|tunnel|ground>   spans <road>
            "piece_is" => { let n = f(1)? as usize; let w = *a.get(2).ok_or("what?")?; c.set_piece(first()?, n, if w == "ground" { "" } else { w }); c.said.as_ref().map_or(String::new(), |s| s.0.clone()) }
            "houses" => format!("{} houses", c.auto_houses(first()?)),
            "spans" => format!("{:?} tunnels and bridges", c.auto_spans(first()?)),
            "kerb" => { let n = f(1)? as usize; if !c.kerb_here(first()?, n) { return Err(c.said.take().map_or("no".into(), |s| s.0)); } String::new() }
            "align" | "even" => { if !c.align(cmd == "even") { return Err("three things are needed".into()); } String::new() }
            "sameway" => { if !c.same_way() { return Err("two things are needed".into()); } String::new() }
            "strew" => {
                let (p, mut seed) = (at(c, f(0)?, f(1)?), 0x1234_5678_9abcu64);
                let (n, r) = (c.s.objects.len(), c.opts.radius);
                for _ in 0..f(2).unwrap_or(30.0) as usize {
                    c.strew(p, r, &mut seed);
                }
                c.commit("Strew things");
                format!("{} things", c.s.objects.len() - n)
            }
            // land <file> [side n] [across n] [low n] [high n] [times n]
            // [smooth 0..1] [turn 0..3] [east n] [south n] [size w h]
            "land" => {
                let p = std::path::Path::new(first()?);
                let opt = |k: &str| a.iter().position(|x| *x == k).and_then(|i| a.get(i + 1)).and_then(|v| v.parse::<f32>().ok());
                let size = a.iter().position(|x| *x == "size").and_then(|i| Some((a.get(i + 1)?.parse().ok()?, a.get(i + 2)?.parse().ok()?)));
                let h = super::land::read(p, size)?;
                let mut q = super::land::Fit::of(&h);
                for (k, v) in [("side", &mut q.side), ("across", &mut q.across), ("low", &mut q.low), ("high", &mut q.high), ("times", &mut q.steep), ("smooth", &mut q.smooth), ("east", &mut q.east), ("south", &mut q.south), ("grain", &mut q.grain)] {
                    if let Some(n) = opt(k) {
                        *v = n;
                    }
                }
                q.turn = opt("turn").unwrap_or(0.0) as u8;
                c.bring_land(&h, &q)?
            }
            // osm <file> [roads 0..2] [reach n] [houses 0] [woods 0] [water 0]
            "osm" => {
                let b = std::fs::read(first()?).map_err(|e| format!("osm: {e}"))?;
                let opt = |k: &str| a.iter().position(|x| *x == k).and_then(|i| a.get(i + 1)).and_then(|v| v.parse::<f32>().ok());
                let mut q = super::osm::Take::default();
                q.roads = opt("roads").unwrap_or(1.0) as u8;
                q.reach = opt("reach").unwrap_or(q.reach);
                (q.houses, q.woods, q.water) = (opt("houses") != Some(0.0), opt("woods") != Some(0.0), opt("water") != Some(0.0));
                c.bring_osm(&super::osm::read(&b)?, &q)?
            }
            // settle [country]: start places, the side of the road
            "settle" => c.settle(a.first().copied().unwrap_or(""))?,
            "print" => {
                let i = first()?;
                c.s.object(i).map(|o| o.to_json().to_string()).or_else(|| c.s.road(i).map(|r| r.to_json().to_string())).ok_or(format!("nothing is called {i:?}"))?
            }
            "undo" | "redo" => {
                for _ in 0..f(0).unwrap_or(1.0) as usize {
                    if !(if cmd == "undo" { c.undo() } else { c.redo() }) {
                        return Err(format!("nothing to {cmd}"));
                    }
                }
                c.said.as_ref().map_or(String::new(), |s| s.0.clone())
            }
            "save" => {
                c.save()?;
                c.dir.display().to_string()
            }
            "reload" => {
                let dir = c.dir.clone();
                let own = c.own.clone();
                let base = (c.world.base.clone(), c.world.guides.clone());
                *c = Core::new(dir.clone(), super::project::load(&dir)?);
                (c.world.base, c.world.guides) = base;
                c.own = own;
                String::new()
            }
            "expect" => {
                let n = f(0)? as usize;
                let what = *a.get(1).ok_or("expect: of what?")?;
                let have = match what {
                    "things" => c.s.objects.len(),
                    "roads" => c.s.roads.len(),
                    "joins" => c.s.junctions.len(),
                    "removed" => c.s.removed.len(),
                    "picked" => c.sel.len(),
                    k => c.s.objects.iter().filter(|o| o.kind == k).count(),
                };
                if have != n {
                    return Err(format!("{n} {what} expected, {have} there"));
                }
                format!("{have} {what}")
            }
            "expect_saved" => {
                let s = super::project::load(&c.dir)?;
                if s.to_json() != c.s.to_json() {
                    return Err("the file read again is another map".into());
                }
                if let (Some(a), Some(b)) = (&s.terrain, &c.s.terrain) {
                    if a.files() != b.files() {
                        return Err("the ground read again is another one".into());
                    }
                }
                "the same".into()
            }
            _ => return Err("\0".into()),
        })
    };
    match go() {
        Err(e) if e == "\0" => None,
        r => Some(r),
    }
}

/// Runs a whole script without a window; stops at the first problem.
#[cfg(test)]
pub fn run_all(c: &mut Core, text: &str) -> Result<(), String> {
    for (n, l) in text.lines().enumerate() {
        let l = l.split('#').next().unwrap_or("").trim();
        if l.is_empty() {
            continue;
        }
        match run(c, l) {
            Some(Ok(_)) => {}
            Some(Err(e)) => return Err(format!("line {}: {l}: {e}", n + 1)),
            None => return Err(format!("line {}: {l}: no such command", n + 1)),
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::super::templates;
    use super::*;

    fn core(name: &str, kind: &str) -> Core {
        templates::make(kind, super::super::project::tmp(name), name, name).unwrap()
    }

    fn done(c: Core) {
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn every_kind_is_put_down_undone_and_kept() {
        let mut c = core("kinds", "empty");
        let mut all = String::new();
        // (a crowd behind a fence is a crowd once it is there)
        let real = || KINDS.iter().filter(|k| k.id != "fence_crowd");
        for k in real() {
            use super::super::kinds::Shape::*;
            all += &match k.shape {
                Area => format!("points {} 0 0 60 0 60 40 0 40\n", k.id),
                Path => format!("points {} -100 0 -60 10 -20 0\n", k.id),
                Lines3 => format!("points {} 100 0 100 40 100 90\n", k.id),
                Flight => continue,
                _ => format!("place {} {} -50\n", k.id, all.len() as f32 * 0.3 - 200.0),
            };
        }
        run_all(&mut c, &all).unwrap();
        c.flyover_key(None, Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, 40.0);
        let id = c.sel[0].id().to_string();
        c.flyover_key(Some(&id), Vec3::new(50.0, 20.0, 0.0), Vec3::ZERO, 40.0);
        assert_eq!(c.s.object(&id).unwrap().x["keys"].as_array().unwrap().len(), 2);
        for k in real() {
            assert_eq!(c.s.objects.iter().filter(|o| o.kind == k.id).count(), 1, "{}", k.id);
        }
        let n = real().count();
        let full = c.s.to_json();
        run_all(&mut c, &format!("expect {n} things\nsave\nexpect_saved\nselect all\nmove 10 5\nturn 30\nexpect {n} picked\nundo 2")).unwrap();
        assert_eq!(c.s.to_json(), full, "moved, turned and undone: the same");
        run_all(&mut c, &format!("select all\ndelete\nexpect 0 things\nundo\nexpect {n} things\nundo {}\nexpect 0 things\nredo {}\nexpect {n} things", n + 1, n + 1)).unwrap();
        assert_eq!(c.s.to_json(), full, "undone to the start and done again: the same");
        run_all(&mut c, "redo\nexpect 0 things").unwrap();
        assert!(run_all(&mut c, "redo").is_err());
        done(c);
    }

    #[test]
    fn a_row_of_grid_places_follows_the_road() {
        let mut c = core("grid", "empty");
        run_all(&mut c, "road race 0 -200 0 200\nopt count 6\nplace grid_spot 3 100\nexpect 6 grid_spot").unwrap();
        let g: Vec<_> = c.s.objects.iter().cloned().collect();
        for (i, o) in g.iter().enumerate() {
            assert_eq!(o.f("order", -1.0) as usize, i);
            assert!((o.pos.z - (100.0 - 8.0 * i as f32)).abs() < 0.3, "{:?}", o.pos);
            assert!(o.yaw.abs() < 1.0);
            assert!((o.pos.x - if i % 2 == 0 { 3.0 } else { -3.0 }).abs() < 0.2, "{:?}", o.pos);
        }
        // one taken out: the numbers close up
        run_all(&mut c, "select o2\ndelete\nexpect 5 grid_spot").unwrap();
        let mut n: Vec<i64> = c.s.objects.iter().map(|o| o.f("order", -1.0) as i64).collect();
        n.sort();
        assert_eq!(n, [0, 1, 2, 3, 4]);
        // a start line as wide as the road
        run_all(&mut c, "opt count 1\nplace start_line 1 110\nplace start_line 1 120\nexpect 1 start_line").unwrap();
        let l = c.s.objects.iter().find(|o| o.kind == "start_line").unwrap();
        let (a, b) = (l.v("left").unwrap(), l.v("right").unwrap());
        assert!((a.x - 6.5).abs() < 0.05 && (b.x + 6.5).abs() < 0.05, "{a:?} {b:?}");
        done(c);
    }

    #[test]
    fn roads_join_and_stay_joined() {
        let mut c = core("roads", "empty");
        // a street, one that ends on it, one that crosses it
        run_all(&mut c, "road city 0 -200 0 200\nroad two_lane 150 0 3 1\nexpect 1 joins\nroad narrow -150 100 0 100 150 100").unwrap();
        // (the third ran onto the street and stopped there)
        assert_eq!(c.s.roads.len(), 3);
        run_all(&mut c, "expect 2 joins").unwrap();
        let j = c.s.junctions[0].clone();
        assert_eq!(j.ends.len(), 2);
        assert!(j.pos.length() < 1.5, "{:?}", j.pos);
        assert_eq!(c.s.road("r2").unwrap().nodes.last().unwrap().pos, c.s.road("r1").unwrap().nodes[1].pos);
        // a crossing in the middle, made afterwards
        c.stop_drawing();
        let mut r = roads::preset("gravel").road("x");
        r.id = "r9".into();
        r.nodes = vec![super::super::project::Node::at(Vec3::new(-100.0, 0.0, -120.0), 5.0), super::super::project::Node::at(Vec3::new(100.0, 0.0, -100.0), 5.0)];
        std::sync::Arc::make_mut(&mut c.s.roads).push(std::sync::Arc::new(r));
        c.commit("x");
        run_all(&mut c, "join r9\nexpect 3 joins\nsave\nexpect_saved\nreload\nexpect 3 joins").unwrap();
        let t = std::fs::read_to_string(c.dir.join("map.json")).unwrap();
        assert!(t.contains("\"through\""));
        // the road's point there taken out: the crossing is gone, the others stay
        let k = c.s.junctions[2].ends.iter().find(|e| e.0 == "r9").and_then(|e| super::super::ops::node_no(&e.1)).unwrap();
        run_all(&mut c, &format!("select node r9 {k}\ndelete\nexpect 2 joins\nundo\nexpect 3 joins\nselect r2\nmove 0 90\nexpect 2 joins")).unwrap();
        done(c);
    }

    #[test]
    fn a_loop_becomes_the_lap() {
        let mut c = core("loop", "empty");
        run_all(&mut c, "road race 0 0 200 0 200 200 0 200 0 0\nexpect 1 roads").unwrap();
        assert!(c.s.roads[0].closed);
        assert_eq!(c.s.roads[0].nodes.len(), 4);
        assert_eq!(c.s.meta["layout"]["racing_line"], "r1");
        run_all(&mut c, "place tv_camera 100 -20\nplace tv_camera 220 100\nplace tv_camera 100 220").unwrap();
        let cams: Vec<(f32, f32)> = c.s.objects.iter().map(|o| (o.f("from", -1.0), o.f("to", -1.0))).collect();
        assert_eq!(cams[0].1, cams[1].0);
        assert_eq!(cams[1].1, cams[2].0);
        assert_eq!(cams[2].1, cams[0].0);
        done(c);
    }

    #[test]
    fn copies_and_points() {
        let mut c = core("copies", "empty");
        run_all(&mut c, "place prop 10 10\nplace prop 20 10\nselect kind prop\ncopy\npaste 100 100\nexpect 4 prop\nduplicate\nexpect 6 prop\n\
                         points scatter 0 0 50 0 50 50 0 50\nselect point o7 2\nmove 20 20\nundo\nredo").unwrap();
        let p = c.s.object("o7").unwrap().list("points");
        assert_eq!((p[2].x, p[2].z), (70.0, 70.0));
        run_all(&mut c, "select point o7 2\ndelete\nexpect 1 scatter\nselect point o7 1\ndelete\nexpect 0 scatter").unwrap();
        run_all(&mut c, "select kind prop\ndelete\nundo").unwrap();
        assert_eq!(c.sel.len(), 6, "what was deleted is picked again");
        run_all(&mut c, "select kind prop\nset scale 2.5\nset solid false").unwrap();
        assert!(c.s.objects.iter().all(|o| o.f("scale", 0.0) == 2.5 && !o.b("solid", true)));
        done(c);
    }

    #[test]
    fn the_ground_is_shaped_and_undone() {
        let mut c = core("shape", "empty");
        run_all(&mut c, "opt radius 40\nopt strength 1\nbrush raise 0 0 2\nopt paint 6\nbrush paint 100 100 0.1").unwrap();
        let h = c.world.probe(0.0, 0.0, 1e4).unwrap().p.y;
        assert!(h > 5.0, "{h}");
        assert_eq!(c.s.terrain.as_ref().unwrap().sample(100.0, 100.0).unwrap().2, 6);
        run_all(&mut c, "place person 0 0\nselect kind person\nmove 200 0").unwrap();
        assert!(c.s.objects[0].pos.y.abs() < 1e-3, "it came down with the ground: {:?}", c.s.objects[0].pos);
        run_all(&mut c, "undo 4\nexpect 0 things").unwrap();
        assert_eq!(c.world.probe(0.0, 0.0, 1e4).unwrap().p.y, 0.0);
        run_all(&mut c, "redo 4\nsave\nexpect_saved").unwrap();
        done(c);
    }
}
