//! The ground between the streets of a town. A height map of a town shows its
//! roofs too, and the streets are laid lower than that: what is left between
//! two of them would stand there as a cone. Here the streets say how high
//! the town lies, and the ground spans from one to the next.

use super::osm::Town;
use super::terrain::{Bed, Terrain, TILE, UNDER};
use glam::Vec2;

/// The height map is only trusted as a mean over so many metres to each side.
const BLUR: f32 = 14.0;
/// So far, metres, a street still has a say on the ground of a town.
const REACH: f32 = 80.0;
/// Times over the whole ground.
const TURNS: usize = 140;

/// A mean over `r` points to each side, along the rows and the columns.
fn blur(h: &mut [f32], nx: usize, nz: usize, r: usize) {
    for (n, m, step, next) in [(nz, nx, 1, nx), (nx, nz, nx, 1)] {
        let mut sum = vec![0.0f64; m + 1];
        for a in 0..n {
            let at = |b: usize| a * next + b * step;
            for b in 0..m {
                sum[b + 1] = sum[b] + h[at(b)] as f64;
            }
            for b in 0..m {
                let (lo, hi) = (b.saturating_sub(r), (b + r + 1).min(m));
                h[at(b)] = ((sum[hi] - sum[lo]) / (hi - lo) as f64) as f32;
            }
        }
    }
}

/// Levels the town's ground to its streets. `wet`: places that stay as they
/// are, `sea`: dry land does not sink under it.
pub fn level(t: &mut Terrain, town: &Town, bed: &Bed, wet: &dyn Fn(Vec2) -> bool, sea: Option<f32>) {
    let (nx, nz) = (t.nx, t.nz);
    if bed.tiles.len() != t.tiles.len() {
        return;
    }
    let at = |i: usize, j: usize| j * nx + i;
    // (how much of a town it is)
    let mut much = vec![0.0f32; nx * nz];
    for j in 0..nz {
        for i in 0..nx {
            let p = t.world(i, j);
            let s = town.much(p);
            if s > 0.0 && !wet(p) {
                much[at(i, j)] = s;
            }
        }
    }
    if much.iter().all(|m| *m == 0.0) {
        return;
    }
    let raw: Vec<f32> = (0..nx * nz).map(|k| t.h(k % nx, k / nx)).collect();
    let mut base = raw.clone();
    for _ in 0..2 {
        blur(&mut base, nx, nz, (BLUR / t.cell).round().max(1.0) as usize);
    }
    // what the streets differ from that: known under them, spread between
    let mut off = vec![0.0f32; nx * nz];
    let mut known = vec![false; nx * nz];
    for j in 0..nz {
        for i in 0..nx {
            let k = at(i, j);
            if let Some((y, m)) = bed.tiles[(j / TILE) * t.tx + i / TILE].as_ref().map(|b| b[(j % TILE) * TILE + i % TILE]) {
                if m > 0.999 {
                    (off[k], known[k]) = (y + UNDER - base[k], true);
                }
            }
        }
    }
    let list: Vec<(usize, f32)> = (1..nz - 1).flat_map(|j| (1..nx - 1).map(move |i| j * nx + i)).filter(|k| !known[*k] && much[*k] > 0.0)
        .map(|k| (k, 1.0 / (4.0 + (t.cell / (REACH * (0.25 + 0.75 * much[k]))).powi(2)))).collect();
    for turn in 0..TURNS {
        // (there and back, each new value a little further than it asks for)
        let mut one = |&(k, d): &(usize, f32)| {
            let v = (off[k - 1] + off[k + 1] + off[k - nx] + off[k + nx]) * d;
            off[k] += (v - off[k]) * 1.8;
        };
        if turn % 2 == 0 { list.iter().for_each(&mut one) } else { list.iter().rev().for_each(&mut one) }
    }
    let half = t.size() * 0.5 + Vec2::splat(t.cell);
    let mid = Vec2::new(t.x0, t.z0) + t.size() * 0.5;
    t.edit(mid - half, mid + half, |_, i, j, h, _| {
        let k = at(i, j);
        if much[k] > 0.0 {
            let mut y = raw[k] + (base[k] + off[k] - raw[k]) * much[k];
            if let Some(s) = sea.filter(|s| raw[k] > s + 0.5) {
                y = y.max(s + 0.5);
            }
            *h = (y * 100.0).round() / 100.0;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::edit::roads::Curve;
    use std::sync::Arc;

    /// Two streets on level 0, the roofs of the houses between them 12 m up,
    /// and a field far off that is no town.
    #[test]
    fn no_cone_is_left_between_two_streets() {
        let mut t = Terrain::flat(301, 301, 2.0, 0.0, 0);
        let roof = |p: Vec2| if p.x.abs() < 40.0 && p.y.abs() < 120.0 { 12.0 } else if p.x > 200.0 { 30.0 + 4.0 * (p.x * 0.1).sin() } else { 0.0 };
        let all = (Vec2::splat(-400.0), Vec2::splat(400.0));
        t.edit(all.0, all.1, |p, _, _, h, _| *h = roof(p));
        let houses: Vec<Vec<Vec2>> = (-12..=12).flat_map(|j| (-9..=9).map(move |i| Vec2::new(i as f32 * 12.0, j as f32 * 12.0))).map(|c| [(-4.0, -4.0), (4.0, -4.0), (4.0, 4.0), (-4.0, 4.0)].iter().map(|q| c + Vec2::new(q.0, q.1)).collect()).collect();
        let town = Town::of(&houses.iter().map(|h| &h[..]).collect::<Vec<_>>(), 300.0);
        let street = |x: f32, y: f32| {
            let nodes = (0..9).map(|k| crate::edit::project::Node::at(glam::Vec3::new(x, y, k as f32 * 30.0 - 120.0), 7.0)).collect::<Vec<_>>();
            (Arc::new(Curve::through(&nodes, false)), 8.0, crate::edit::spans::Spans::default())
        };
        let roads = [street(-30.0, 0.0), street(30.0, 3.0)];
        let bed = super::super::terrain::bed(&t, &roads);
        // as it was: a wall of ground beside the street
        let before = bed.lay(&t, None);
        assert!(before.sample(0.0, 0.0).unwrap().0 > 11.0);
        level(&mut t, &town, &bed, &|_| false, None);
        let after = bed.lay(&t, None);
        for x in -30..=30 {
            for z in [-60.0, -7.0, 0.0, 45.0] {
                let (h, n, _) = after.sample(x as f32, z).unwrap();
                assert!((-0.6..=4.5).contains(&h), "{h} at {x} {z}");
                assert!(n.y > 0.9, "{n} at {x} {z}");
            }
        }
        // (the field keeps every bump)
        for x in [210.0f32, 231.0, 260.0] {
            assert!((t.sample(x, 20.0).unwrap().0 - roof(Vec2::new(x, 20.0))).abs() < 0.2, "{x}");
        }
        // (and wet places stay)
        let mut w = Terrain::flat(301, 301, 2.0, 5.0, 0);
        level(&mut w, &town, &bed, &|_| true, None);
        assert!(w.same(&Terrain::flat(301, 301, 2.0, 5.0, 0)) || w.h(150, 150) == 5.0);
    }
}
