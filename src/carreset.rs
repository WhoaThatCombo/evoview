//! What the game's reset wrapper does around Car::forcePosition, beyond the
//! placement itself (trackdrive::ground_frame / RigCar::place_q).
//!
//! The wrapper (20261209 FUN_142464000, 20260907 0x142222090; called by the
//! back-to-track / teleport paths, the pit teleport FUN_14247cd50 /
//! 0x1422393a0, the AI's pit-exit reset and two more):
//!   - each tyre's contact state (FUN_142621630 / FUN_14236fb50 with 0: the
//!     probe caches, load +0x398 = 0, the effective radius back to the
//!     data's, and the inflation +0x4a0 (Sept +0x458) back to 1 - a blown
//!     tyre is whole again; the temperatures and wear are kept),
//!   - the brakes (FUN_142534b90 / 0x1422d2c50): each disc's two
//!     temperatures to the PhysicsEngine's ambient (+0x3c0) and its pad and
//!     disc thickness back to the data's,
//!   - the drivetrain (FUN_1425476f0 / 0x1422e5b10): every shaft speed
//!     zeroed - the engine's +0x10 too - the driveline twist state
//!     (+0x1200..+0x1258) zeroed, the shift window back to full, no change
//!     running; then the engine reset (FUN_14262e5a0: ignition off, rpm 0,
//!     starter idle). 20261209 only: the wrapper saves the ignition first and
//!     puts it back, and when the engine was live (ignition on and rpm >
//!     EngineData minimum) holds the starter for 6 x its 0.3 s press
//!     (car+0x95bc = car+0x95b8 x 6, DAT_14349acac): the engine cranks back
//!     up by itself. 20260907 leaves it stopped.
//!   - gearbox index 1 at once (FUN_142547870(dt, 1, force) / 0x1422e5c90):
//!     neutral in the game's R / N / 1 numbering,
//!   - OnForcedPhysicsCarTeleport, car+0x9084 = 50,
//!   - car+0x92a8 (Sept +0x9420) = 10.0: the chassis boxes' 10 s hold
//!     (BoxGate below).
//! Car::forcePosition itself (20261209 FUN_14247ceb0) also puts the car in
//! collision mode 1 at its start (FUN_142463c40(car, 1)) and asks for the
//! mode it had (car+0x9638) back at its end with car+0x9640 = 2.0: the
//! ghost below (ResetGhost). 20260907 has no such hold.

/// EVOVIEW_RESET_GEAR_OLD=1: a reset leaves the car in first gear (evoview's
/// old reset), not neutral.
pub fn gear_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RESET_GEAR_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_RESET_PARTS_OLD=1: a reset keeps the brakes' temperatures and
/// wear and a blown tyre blown (evoview's old reset).
pub fn parts_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RESET_PARTS_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_RESET_ENGINE_OLD=1: a reset leaves the engine turning at idle
/// (evoview's old reset), not stopped and cranked back up.
pub fn engine_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RESET_ENGINE_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_BOX_GATE_OLD=1: the chassis boxes always collide (evoview's old
/// floor), no gate and no hold after a reset.
pub fn box_gate_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_BOX_GATE_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_RESET_GHOST_OLD=1: no car-to-car ghost after a reset.
pub fn ghost_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RESET_GHOST_OLD").is_ok_and(|v| v != "0"))
}

/// How long the wrapper keeps the chassis boxes off (car+0x92a8 = 10.0).
pub const BOX_HOLD: f32 = 10.0;
/// How recent a chassis contact keeps the boxes on (DAT_143485008 = 1000 ms
/// of the session clock).
pub const BOX_CONTACT: f32 = 1.0;
/// A tyre whose inflation is under this turns the boxes on (DAT_146035890).
pub const BOX_INFLATION: f32 = 0.4;

/// The chassis boxes' collide mask, as the car step keeps it (20261209
/// FUN_142479bb0 -> FUN_14245f0a0; 20260907 FUN_142236550 calls RigidBodyODE
/// vt+0x100 itself, FUN_14250eff0: dGeomSetCollideBits on every geom of the
/// chassis body's primitive list +0x30 - the CarData box colliders hung by
/// vt+0x108, not the collider mesh, which is on the trimesh list +0x18 and
/// takes the walls and other cars through the collision mode).
///
/// The boxes are made with collide mask 0x111 (Surface, objects, 0x100) and
/// keep it until the car step first changes it. Each step, unless the car is
/// on the forced flat plane:
///   - while the reset hold (car+0x92a8) runs: mask 0, the flag
///     (car+0x92a0) cleared, the hold counted down by dt;
///   - else the flag follows "more than two tyres with no load (tyre+0x398
///     <= 0), or any contact on the chassis body in the last 1000 ms (the
///     collision handler FUN_14246e4e0 / 0x14222c1f0 stamps car+0x7b00 /
///     +0x7f30 with the session clock on every one: walls, cars, objects and
///     the boxes' own), or a tyre's inflation (tyre+0x4a0) under 0.4"; when
///     it changes the mask becomes 1 (the track's Surface; 0x201 with
///     car+0x92e0 set) when on, 0 when off.
/// So after any reset, and from the first time the conditions clear, the
/// boxes touch nothing on a car standing on its four tyres: they are the
/// floor for a car that has lost its wheels, is on its roof or in a crash.
#[derive(Clone, Copy, Debug, Default)]
pub struct BoxGate {
    /// None: as built (mask 0x111, colliding); Some(on) once set
    state: Option<bool>,
    /// car+0x92a0
    flag: bool,
    /// the reset hold left, s
    hold: f32,
    /// the last chassis contact, car time (s)
    last_contact: Option<f32>,
}

impl BoxGate {
    /// A reset: the boxes off for BOX_HOLD s.
    pub fn reset(&mut self) {
        self.hold = BOX_HOLD;
    }

    /// Something touched the chassis body at car time `t`.
    pub fn contact(&mut self, t: f32) {
        self.last_contact = Some(t);
    }

    /// The car step at car time `t`: `unloaded` tyres with no load, `deflated`
    /// a tyre under BOX_INFLATION. Whether the boxes collide this step.
    pub fn step(&mut self, t: f32, dt: f32, unloaded: usize, deflated: bool) -> bool {
        if box_gate_old() {
            return true;
        }
        if self.hold > 0.0 {
            self.flag = false;
            self.state = Some(false);
            self.hold -= dt;
        } else {
            let recent = self.last_contact.is_some_and(|c| t - c < BOX_CONTACT);
            let want = unloaded > 2 || recent || deflated;
            if want != self.flag {
                self.flag = want;
                self.state = Some(want);
            }
        }
        self.state.unwrap_or(true)
    }

    /// The boxes' state for logs: None as built, else on / off; and the hold left.
    pub fn status(&self) -> (Option<bool>, f32) {
        (self.state, self.hold.max(0.0))
    }
}

/// How long a reset keeps the car in collision mode 1 at least (car+0x9640
/// = 2.0), unless it is faster than RESET_GHOST_KMH.
pub const GHOST_HOLD: f32 = 2.0;
/// car+0x8d94 (the car's speed, m/s) x 3.6 over DAT_143481068 = 15 ends the
/// hold early (FUN_14247b970: x DAT_143481054 = 3.6).
pub const GHOST_KMH: f32 = 15.0;

/// The car-to-car ghost after a reset (20261209 only). Car::forcePosition
/// puts the car in collision mode 1 (FUN_142463c40: the collider mesh's
/// category 0x40, collide mask 0x15e; the near callback 20260907
/// FUN_142518e80 turns a pair where neither side is the track (category &
/// 3) and one is a 0x40 / 0x80 ghost into an overlap report - no contact -
/// while the track's walls and Surface still collide) and asks for its old
/// mode back. The step's mode check (FUN_14247b970) runs every step: going
/// back to mode 0 waits while the 2 s hold runs (ended at once over 15
/// km/h) and while any car overlaps it (the overlap list car+0x9140 not
/// empty); mode 0 then clears the hold. 20260907's forcePosition has no
/// mode change (only the pit teleport 0x1422393a0 sets mode 1 around its
/// own call and puts the old mode back at once).
#[derive(Clone, Copy, Debug, Default)]
pub struct ResetGhost {
    /// Some(hold left) while ghosted
    left: Option<f32>,
    /// some car overlapped us since the last tick
    overlap: bool,
}

impl ResetGhost {
    pub fn reset(&mut self) {
        if !ghost_old() {
            self.left = Some(GHOST_HOLD);
            self.overlap = false;
        }
    }

    /// No contacts with other cars (or traffic) now.
    pub fn on(&self) -> bool {
        self.left.is_some()
    }

    /// A car overlaps ours while we are a ghost.
    pub fn overlapping(&mut self) {
        if self.left.is_some() {
            self.overlap = true;
        }
    }

    /// Once a frame: the hold counted down (ended over 15 km/h), back to
    /// solid once it is out and nothing overlapped since the last tick.
    pub fn tick(&mut self, dt: f32, speed: f32) {
        let Some(left) = self.left else { return };
        let left = if speed * 3.6 > GHOST_KMH { 0.0 } else { (left - dt).max(0.0) };
        self.left = if left <= 0.0 && !self.overlap { None } else { Some(left) };
        self.overlap = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The boxes' gate: as built on, the reset hold, the conditions.
    #[test]
    fn reset_box_gate() {
        if box_gate_old() {
            return;
        }
        let dt = 0.003;
        let mut g = BoxGate::default();
        // as built: on until the conditions first change it
        assert!(g.step(0.0, dt, 0, false));
        // a reset: off for 10 s even with three wheels in the air
        g.reset();
        let mut t = 0.0;
        while t < BOX_HOLD - 0.01 {
            assert!(!g.step(t, dt, 3, false), "t {t}");
            t += dt;
        }
        // standing on four tyres after the hold: off
        for _ in 0..10 {
            t += dt;
            assert!(!g.step(t, dt, 0, false));
        }
        // three tyres off the ground: on; back on four: off
        assert!(g.step(t, dt, 3, false));
        assert!(!g.step(t + dt, dt, 2, false));
        // a contact keeps them on for 1 s
        g.contact(t);
        assert!(g.step(t + 0.5, dt, 0, false));
        assert!(!g.step(t + 1.01, dt, 0, false));
        // a blown tyre
        assert!(g.step(t + 2.0, dt, 0, true));
        // a contact during the hold does not turn them on
        g.reset();
        g.contact(t + 2.0);
        assert!(!g.step(t + 2.0, dt, 4, true));
    }

    /// The reset ghost: 2 s, early over 15 km/h, held while overlapping.
    #[test]
    fn reset_ghost_hold() {
        if ghost_old() {
            return;
        }
        let dt = 1.0 / 60.0;
        let mut g = ResetGhost::default();
        assert!(!g.on());
        g.reset();
        let mut t = 0.0;
        while t < GHOST_HOLD - 0.05 {
            g.tick(dt, 0.0);
            assert!(g.on());
            t += dt;
        }
        for _ in 0..10 {
            g.tick(dt, 0.0);
        }
        assert!(!g.on());
        // over 15 km/h: solid at once
        g.reset();
        g.tick(dt, 5.0);
        assert!(!g.on());
        // still overlapping a car after the hold: a ghost until apart
        g.reset();
        for _ in 0..200 {
            g.overlapping();
            g.tick(dt, 0.0);
        }
        assert!(g.on());
        g.tick(dt, 0.0);
        assert!(!g.on());
    }
}
