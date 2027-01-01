//! "Check my map": what would go wrong once it is built, in plain words, each
//! with the place to look at and, where there is one, the button that mends it.

use super::ops::{flat, node_no};
use super::project::Object;
use super::roads::Curve;
use super::things::inside;
use super::world::On;
use super::{kinds, Core, Sel};
use glam::{Vec2, Vec3};
use std::sync::Arc;

pub struct Finding {
    pub what: String,
    /// it will not work like that; else it is only worth a look
    pub bad: bool,
    pub at: Option<Vec3>,
    pub sel: Option<Sel>,
    /// what mends it: (the button, what it does in ui.rs)
    pub mend: Option<(&'static str, &'static str)>,
}

fn f(what: impl Into<String>, bad: bool) -> Finding {
    Finding { what: what.into(), bad, at: None, sel: None, mend: None }
}

impl Finding {
    fn of(mut self, s: Sel, at: Vec3) -> Finding {
        (self.sel, self.at) = (Some(s), Some(at));
        self
    }

    fn mend(mut self, name: &'static str, what: &'static str) -> Finding {
        self.mend = Some((name, what));
        self
    }
}

/// Where a road runs across itself on the same level.
fn crosses_itself(c: &Curve) -> Option<Vec3> {
    let p: Vec<Vec3> = c.s.iter().step_by(2).map(|s| s.pos).collect();
    let s: Vec<f32> = c.s.iter().step_by(2).map(|s| s.s).collect();
    let mut net: std::collections::HashMap<(i32, i32), Vec<usize>> = Default::default();
    let cell = |v: Vec3| ((v.x / 12.0).floor() as i32, (v.z / 12.0).floor() as i32);
    for i in 0..p.len().saturating_sub(1) {
        let k = cell(p[i]);
        for dz in -1..=1 {
            for dx in -1..=1 {
                for &j in net.get(&(k.0 + dx, k.1 + dz)).into_iter().flatten() {
                    let far = (s[i] - s[j]).abs();
                    let far = if c.closed { far.min(c.len - far) } else { far };
                    if far < 30.0 || (p[i].y - p[j].y).abs() > 3.0 {
                        continue;
                    }
                    let q = |v: Vec3| Vec2::new(v.x, v.z);
                    let (a, b, d, e) = (q(p[i]), q(p[i + 1]) - q(p[i]), q(p[j]), q(p[j + 1]) - q(p[j]));
                    let den = b.perp_dot(e);
                    if den.abs() < 1e-6 {
                        continue;
                    }
                    let (t, u) = ((d - a).perp_dot(e) / den, (d - a).perp_dot(b) / den);
                    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                        return Some(p[i]);
                    }
                }
            }
        }
        net.entry(k).or_default().push(i);
    }
    None
}

pub fn check(c: &Core) -> Vec<Finding> {
    let mut out = Vec::new();
    let s = &c.s;
    let w = &c.world;
    let own = |k: &str| c.own.iter().any(|o| o.objects.iter().any(|x| x.kind == k));
    let all = |k: &str| s.objects.iter().filter(|o| o.kind == k).cloned().collect::<Vec<_>>();
    let has = |k: &str| s.objects.iter().any(|o| o.kind == k) || own(k);
    let name = |o: &Object| kinds::label(o, &c.lib);
    let lap = c.lap_line();
    let yard = has("pit_spot") || has("hotlap_start") || has("freeroam_place");
    if s.meta_str("name").trim().is_empty() {
        out.push(f("The map has no name", true));
    }
    // ---- something to drive on, and how a lap goes
    match &lap {
        None if !yard => out.push(f("There is no road to drive on and no place to start from", true).mend("Draw a road", "tool_road")),
        None => {}
        Some((id, l)) => {
            let at = l.s[0].pos;
            let race = id.as_ref().and_then(|i| s.road(i)).map_or(true, |r| !r.traffic || r.markings == "race");
            if !has("start_line") {
                // (the builder does that)
                let what = if race { "Start line, sectors and grid are laid out by themselves. Set them up here if you want them elsewhere" } else { "A start line is laid out by itself. Set it up here if you want it elsewhere" };
                out.push(f(what, false).mend("Set up the start", "auto_start"));
            }
            if !l.closed && has("start_line") && !has("finish_line") {
                out.push(Finding { at: Some(l.s[l.s.len() - 1].pos), ..f("The finish line is laid out by itself, at the end of the road", false) }.mend("Set up the start", "auto_start"));
            }
            let on = |p: Vec3| l.nearest(p).map(|(k, u, side)| { let q = l.lerp(k, u); (q.s, side.abs() - q.width * 0.5, flat(q.pos, p) - side.abs()) });
            for k in ["start_line", "finish_line", "sector_line"] {
                for o in all(k) {
                    if on(o.pos).map_or(true, |q| q.1 > 3.0 || q.2 > 4.0) {
                        out.push(f(format!("{} is not on the road of the lap", name(&o)), true).of(Sel::Object(o.id.clone()), o.pos));
                    }
                }
            }
            let start = s.objects.iter().find(|o| o.kind == "start_line").and_then(|o| on(o.pos));
            for o in all("grid_spot") {
                let Some(q) = on(o.pos) else { continue };
                if q.1 > 2.0 {
                    out.push(f(format!("{} is beside the road", name(&o)), false).of(Sel::Object(o.id.clone()), o.pos));
                } else if let Some(st) = start {
                    let ahead = if l.closed { (q.0 - st.0 + l.len * 0.5).rem_euclid(l.len) - l.len * 0.5 } else { q.0 - st.0 };
                    if ahead > 1.0 && ahead < 200.0 {
                        out.push(f(format!("{} stands past the start line", name(&o)), true).of(Sel::Object(o.id.clone()), o.pos));
                    }
                }
            }
            if race && l.closed && !has("pit_spot") {
                out.push(Finding { at: Some(at), ..f("Pits and a pit lane are laid out by themselves where there is room. Draw them here if you want them elsewhere", false) }.mend("A pit lane", "auto_pits"));
            }
            if !has("tv_camera") {
                out.push(f("There are no TV cameras: replays only have the car's own", false).mend("Cameras round the lap", "auto_cams"));
            }
        }
    }
    // ---- pits
    let pits = all("pit_spot");
    if let (Some(p), false) = (pits.first(), has("pit_zone")) {
        if lap.is_some() {
            out.push(f("The pits have no pit lane area: no speed limit there", false).of(Sel::Object(p.id.clone()), p.pos));
        }
    }
    for z in all("pit_zone") {
        let p = z.list("points");
        let long = p.iter().flat_map(|a| p.iter().map(move |b| flat(*a, *b))).fold(0.0, f32::max);
        let inn = pits.iter().filter(|o| inside(&p, o.pos.x, o.pos.z)).count();
        if long < inn as f32 * 5.5 + 40.0 {
            out.push(f(format!("The pit lane is short: {long:.0} m for {inn} places"), false).of(Sel::Object(z.id.clone()), z.pos));
        }
        if let Some(o) = pits.iter().find(|o| !inside(&p, o.pos.x, o.pos.z)) {
            out.push(f(format!("{} is outside the pit lane area", name(o)), false).of(Sel::Object(o.id.clone()), o.pos));
        }
    }
    // ---- cars that would stand in each other, in the air, or off the map
    let cars: Vec<_> = s.objects.iter().filter(|o| matches!(o.kind.as_str(), "grid_spot" | "pit_spot" | "hotlap_start" | "freeroam_place" | "parked_car")).collect();
    let off = |p: Vec3| s.terrain.as_ref().is_some_and(|t| !t.inside(p.x, p.z));
    for (i, o) in cars.iter().enumerate() {
        if off(o.pos) {
            out.push(f(format!("{} is outside the map", name(o)), true).of(Sel::Object(o.id.clone()), o.pos));
            continue;
        }
        let under = w.probe(o.pos.x, o.pos.z, o.pos.y + 1.5);
        let gap = under.filter(|h| h.on != On::Nothing).map(|h| o.pos.y - h.p.y);
        match gap {
            Some(g) if g > 0.6 => out.push(f(format!("{} hangs {g:.1} m in the air", name(o)), true).of(Sel::Object(o.id.clone()), o.pos).mend("Set it down", "ground")),
            None => out.push(f(format!("{} is under the ground", name(o)), true).of(Sel::Object(o.id.clone()), o.pos).mend("Set it down", "ground")),
            _ => {}
        }
        if under.is_some_and(|h| h.n.y < 0.94) {
            out.push(f(format!("{} is on a steep slope: a car would roll away", name(o)), false).of(Sel::Object(o.id.clone()), o.pos));
        }
        if let Some(q) = cars[..i].iter().find(|q| q.kind == o.kind && flat(q.pos, o.pos) < if q.kind == "pit_spot" { 2.2 } else { 3.2 }) {
            out.push(f(format!("{} and {} are in each other", name(q), name(o)), true).of(Sel::Object(o.id.clone()), o.pos));
        }
    }
    // ---- roads
    for (i, r) in s.roads.iter().enumerate() {
        let Some(l) = w.curves.get(i).filter(|l| l.s.len() > 1) else {
            out.push(f(format!("{} has one point only", r.name), true).of(Sel::Road(r.id.clone()), r.nodes.first().map_or(Vec3::ZERO, |n| n.pos)));
            continue;
        };
        let me = |at: Vec3| (Sel::Road(r.id.clone()), at);
        if let Some(p) = crosses_itself(l) {
            let (a, b) = me(p);
            out.push(f(format!("{} runs across itself", r.name), true).of(a, b));
        }
        let lapped = lap.as_ref().is_some_and(|x| x.0.as_deref() == Some(r.id.as_str()));
        let least = if lapped { 4.0 } else { 2.8 };
        if let Some(q) = l.s.iter().min_by(|a, b| a.width.total_cmp(&b.width)).filter(|q| q.width < least) {
            let (a, b) = me(q.pos);
            out.push(f(format!("{} is only {:.1} m wide here", r.name, q.width), lapped).of(a, b));
        }
        // over 12 m or so: a single step says little
        let steep = (0..l.s.len()).step_by(3).filter_map(|k| {
            let a = &l.s[k];
            let b = l.s[k..].iter().find(|b| b.s - a.s >= 12.0)?;
            Some(((b.pos.y - a.pos.y).abs() / (b.s - a.s), a.pos))
        }).max_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((g, p)) = steep.filter(|x| x.0 > 0.22) {
            let (a, b) = me(p);
            out.push(f(format!("{} is very steep here: {:.0} %", r.name, g * 100.0), g > 0.35).of(a, b).mend("Even it out", "level_road"));
        }
        if let Some(q) = l.s.iter().max_by(|a, b| (a.curv.abs() * a.width).total_cmp(&(b.curv.abs() * b.width))).filter(|q| q.curv.abs() * q.width * 0.5 > 0.95) {
            if !r.nodes.iter().any(|n| n.tight && flat(n.pos, q.pos) < q.width * 2.5) {
                let (a, b) = me(q.pos);
                out.push(f(format!("{} bends tighter than it is wide", r.name), false).of(a, b));
            }
        }
        if let Some(n) = r.nodes.iter().find(|n| off(n.pos)) {
            let (a, b) = me(n.pos);
            out.push(f(format!("{} leaves the map", r.name), true).of(a, b));
        }
    }
    // ---- the water
    if let Some(wet) = &w.water {
        for (i, r) in s.roads.iter().enumerate() {
            let Some(l) = w.curves.get(i) else { continue };
            let under = l.s.iter().step_by(2).filter(|q| !w.spans[i].bored(q.s) && !w.spans[i].decks.iter().any(|d| q.s > d.0 && q.s < d.1))
                .find(|q| wet.highest(q.pos.x, q.pos.z, 1.5 + q.width * 0.5).is_some_and(|h| h.level > q.pos.y));
            if let Some(q) = under {
                out.push(f(format!("{} runs lower than the water beside it", r.name), true).of(Sel::Road(r.id.clone()), q.pos));
            }
        }
        for o in &cars {
            if wet.at(o.pos.x, o.pos.z).is_some_and(|q| q.depth > 0.0 && q.level > o.pos.y + 0.15) {
                out.push(f(format!("{} stands in the water", name(o)), true).of(Sel::Object(o.id.clone()), o.pos));
            }
        }
    }
    // ---- where a car would go over the edge
    if s.terrain.is_some() && w.curves.iter().map(|l| l.len).sum::<f32>() < 40_000.0 {
        for r in s.roads.iter().filter(|r| r.preset != "pit_lane") {
            let d = c.drops(&r.id);
            if let Some((q, deep)) = d.iter().max_by(|a, b| a.1.total_cmp(&b.1)) {
                let i = s.roads.iter().position(|x| x.id == r.id).unwrap();
                let at = w.curves[i].at((q.from + q.to) * 0.5).map_or(Vec3::ZERO, |s| s.pos);
                out.push(f(format!("{} goes down {deep:.0} m beside the road without a guard rail{}", r.name, if d.len() > 1 { format!(", at {} places", d.len()) } else { String::new() }), false).of(Sel::Road(r.id.clone()), at).mend("Put up rails", "rails"));
            }
        }
    }
    for o in s.objects.iter().filter(|o| o.kind == "sound" && !o.s("event").starts_with("event:/")) {
        out.push(f("A sound has nothing to play: choose one in its panel".to_string(), false).of(Sel::Object(o.id.clone()), o.pos));
    }
    let birds: Vec<&Arc<Object>> = s.objects.iter().filter(|o| o.kind == "figure" && matches!(o.s("what"), "bird" | "birds")).collect();
    if let Some(b) = birds.first() {
        out.push(f(if birds.len() == 1 { "A bird is left out when it is built: it would hang still in the air".to_string() } else { format!("{} birds are left out when it is built: they would hang still in the air", birds.len()) }, false).of(Sel::Object(b.id.clone()), b.pos));
    }
    // ---- things in the way of the lap
    if let Some((_, l)) = &lap {
        let mut n = 0;
        for o in s.objects.iter().filter(|o| o.kind == "prop" && o.b("solid", true)) {
            let Some((_, a)) = c.lib.get(o.s("asset")).filter(|(_, a)| !a.hits.is_empty()) else { continue };
            let (k, yaw) = (o.size(), o.yaw.to_radians());
            let hit = a.hits.iter().any(|(lo, hi)| {
                let m = (*lo + *hi) * 0.5 * k;
                let p = o.pos + Vec3::new(m.x * yaw.cos() + m.z * yaw.sin(), 0.0, m.z * yaw.cos() - m.x * yaw.sin());
                let half = (((hi.x - lo.x) * k.x).min((hi.z - lo.z) * k.z) * 0.5).min(6.0);
                l.nearest(p).is_some_and(|(i, u, side)| { let q = l.lerp(i, u); side.abs() < q.width * 0.5 - 0.9 + half * 0.6 && flat(q.pos, p) < q.width * 0.5 + half && (q.pos.y - p.y).abs() < 4.0 })
            });
            if hit {
                n += 1;
                if n <= 5 {
                    out.push(f(format!("{} stands on the road", name(o)), true).of(Sel::Object(o.id.clone()), o.pos));
                }
            }
        }
        if n > 5 {
            out.push(f(format!("... and {} more things stand on the road", n - 5), true));
        }
    }
    for o in s.objects.iter().filter(|o| !cars.iter().any(|q| q.id == o.id) && o.x.get("from_track").is_none() && o.kind != "scenery" && off(o.pos)).take(3) {
        out.push(f(format!("{} is outside the map", name(o)), false).of(Sel::Object(o.id.clone()), o.pos));
    }
    for j in s.junctions.iter() {
        let high = j.ends.iter().filter_map(|(id, e)| {
            let r = s.road(id)?;
            Some(match e.as_str() { Some("start") => r.nodes.first()?, Some("end") => r.nodes.last()?, _ => r.nodes.get(node_no(e)?)? }.pos.y)
        }).fold((f32::MAX, f32::MIN), |(a, b), y| (a.min(y), b.max(y)));
        if high.1 - high.0 > 0.4 {
            out.push(Finding { at: Some(j.pos), ..f(format!("Roads meet here at different heights: {:.1} m apart", high.1 - high.0), true) });
        }
    }
    // the worst first, each kind once more only as a number
    out.sort_by_key(|x| !x.bad);
    out
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates};
    use super::*;

    fn said(c: &Core) -> String {
        check(c).iter().map(|x| format!("{}{}\n", if x.bad { "! " } else { "" }, x.what)).collect()
    }

    #[test]
    fn the_templates_have_nothing_wrong() {
        for (t, ..) in templates::TEMPLATES.iter().filter(|t| t.0 != "empty") {
            let c = templates::make(t, project::tmp(&format!("check_{t}")), "a", "a").unwrap();
            let bad: Vec<String> = check(&c).into_iter().filter(|x| x.bad).map(|x| x.what).collect();
            assert!(bad.is_empty(), "{t}: {bad:?}");
            std::fs::remove_dir_all(&c.dir).unwrap();
        }
    }

    #[test]
    fn what_is_wrong_is_said() {
        let mut c = templates::make("empty", project::tmp("check"), "a", "a").unwrap();
        assert!(said(&c).contains("no road"));
        run_all(&mut c, "road race -200 -150 200 -150 300 0 200 150 -200 150 -300 0 close").unwrap();
        assert!(said(&c).contains("Start line, sectors and grid are laid out"));
        c.auto_start();
        assert!(!said(&c).contains("! "), "{}", said(&c));
        // an eight, a place in the air, one past the line, a house on the road
        run_all(&mut c, "road two_lane -100 -60 100 60 100 -60 -100 60\nplace hotlap_start 0 0\nmove 0 0 3\nplace grid_spot 0 40\nopt asset house_a\nplace prop 200 150").unwrap();
        let t = said(&c);
        assert!(t.contains("runs across itself") && t.contains("in the air") && t.contains("beside the road") && t.contains("stands on the road"), "{t}");
        // each says where
        assert!(check(&c).iter().filter(|x| x.what.contains("across itself")).all(|x| x.at.unwrap().length() < 40.0));
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
