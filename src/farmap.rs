//! When the far shadow map is redrawn, and how much of it a frame.
//!
//! The far cascade (4 km at 1 m a texel) is redrawn each time the view has
//! moved a 250 m cell or the sun a step. On the Nurburgring that is 330,000
//! trees: 22 ms of GPU and 17 ms of culling in one frame, a visible jerk every
//! few seconds. Driving, a big redraw goes into a second map a slice of the
//! scenery's grid cells at a time, and the finished map takes the old one's
//! place in one go, a tenth of a second later: the same map as one drawn
//! whole. EVOVIEW_FAR_SLICE=0: whole, in one frame, as before.

use glam::{Mat4, Vec3};

/// Casters a frame may draw: about 2 ms of GPU on an RTX 4070.
const ROWS: u32 = 30_000;
const SLICES: u32 = 16;

#[derive(Clone, Copy)]
struct Drawn {
    vp: Mat4,
    focus: Vec3,
    sun: Vec3,
}

impl Drawn {
    /// Near enough that the old map does for a few frames more: within two
    /// cells, the sun within a degree.
    fn near(&self, o: &Drawn) -> bool {
        self.focus.distance(o.focus) < 2.0 * crate::render::SHADOW_FAR_SNAP && self.sun.dot(o.sun) > 0.99985
    }
}

/// What to draw this frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    None,
    Whole,
    /// slice `k` of `n` into the second map (the last: it takes over)
    Slice { k: u32, n: u32 },
}

/// Copy: put back as it was when a frame is given up.
#[derive(Clone, Copy, Default)]
pub struct FarMap {
    drawn: Option<Drawn>,
    job: Option<(Drawn, u32, u32)>,
    /// casters in the last map drawn
    rows: u32,
    now: Option<Drawn>,
}

impl FarMap {
    /// The map wanted now is `vp` round `focus`. `whole`: only in one go.
    pub fn step(&mut self, vp: Mat4, focus: Vec3, sun: Vec3, whole: bool) -> Step {
        let want = Drawn { vp, focus, sun };
        // (a half made map is finished before the next is begun)
        if let Some((d, k, n)) = self.job.filter(|j| !whole && j.0.near(&want)) {
            self.now = Some(d);
            self.job = (k + 1 < n).then_some((d, k + 1, n));
            if self.job.is_none() {
                self.drawn = Some(d);
            }
            return Step::Slice { k, n };
        }
        self.job = None;
        if self.drawn.map_or(false, |d| d.vp == vp) {
            return Step::None;
        }
        let n = self.rows.div_ceil(ROWS).clamp(1, SLICES);
        self.now = Some(want);
        if n > 1 && !whole && self.drawn.map_or(false, |d| d.near(&want)) {
            self.job = Some((want, 1, n));
            return Step::Slice { k: 0, n };
        }
        self.drawn = Some(want);
        Step::Whole
    }

    /// Casters drawn by this frame's step.
    pub fn count(&mut self, step: Step, rows: u32) {
        self.rows = if matches!(step, Step::Slice { k, .. } if k > 0) { self.rows + rows } else { rows };
    }

    /// The matrix of the map the frame reads.
    pub fn shown(&self) -> Option<Mat4> {
        self.drawn.map(|d| d.vp)
    }

    /// The matrix and centre of the map this frame draws into.
    pub fn drawing(&self) -> Option<(Mat4, Vec3)> {
        self.now.map(|d| (d.vp, d.focus))
    }

    pub fn redraw(&mut self) {
        *self = FarMap { rows: self.rows, ..Default::default() };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn big_maps_come_in_slices_and_take_over_at_the_last() {
        let vp = |i: i32| Mat4::from_translation(Vec3::X * i as f32);
        let at = |i: i32| Vec3::X * 250.0 * i as f32;
        let mut f = FarMap::default();
        // the first in one go, whatever its size; then nothing
        assert_eq!(f.step(vp(0), at(0), Vec3::Y, false), Step::Whole);
        f.count(Step::Whole, 70_000);
        assert_eq!(f.step(vp(0), at(0), Vec3::Y, false), Step::None);
        // the next cell: three slices, the old map read until the last
        for k in 0..3 {
            // (the view moves on meanwhile: this map is finished first)
            let s = f.step(vp(if k == 0 { 1 } else { 2 }), at(1), Vec3::Y, false);
            assert_eq!(s, Step::Slice { k, n: 3 });
            assert_eq!(f.drawing(), Some((vp(1), at(1))));
            assert_eq!(f.shown(), Some(vp(if k == 2 { 1 } else { 0 })));
            f.count(s, 1_000);
        }
        // a small one, a far jump, another sun, no slicing: in one go
        assert_eq!(f.step(vp(2), at(2), Vec3::Y, false), Step::Whole);
        f.count(Step::Whole, 70_000);
        assert_eq!(f.step(vp(9), at(9), Vec3::Y, false), Step::Whole);
        f.count(Step::Whole, 70_000);
        assert_eq!(f.step(vp(10), at(9), Vec3::X, false), Step::Whole);
        f.count(Step::Whole, 70_000);
        assert_eq!(f.step(vp(11), at(9), Vec3::X, true), Step::Whole);
    }
}
