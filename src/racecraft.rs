//! Racecraft for the race's opponents on the game's AI (aidrv.rs): what the
//! 20261209 AIDriverEvoNext does about the other cars, transcribed where it
//! was read, and evoview's own stand-ins (labelled) where the game's
//! corridor solver was too large to port. docs/AI_PARITY.md "Racecraft"
//! has the transcription with the addresses.
//!
//! The game (20261209): every car's session planner (FUN_1426f7850, per car
//! from FUN_1426f5380) takes a snapshot of every other car (FUN_1426fef20:
//! spline position, speed, half lengths front / rear, half width, lateral
//! offset from the line, two per-driver 0..1 values - one against a human,
//! one against the AI), classes each one (FUN_1427923b0: ignore / follow /
//! attack / alongside, "focClass(0ig,1fo,2at,3al)" in its debug dump),
//! turns the alongside cars into lateral gates on its corridor
//! (FUN_142793b50 -> FUN_142791090), prices passing on either side against
//! staying behind (the corridor solver FUN_1427a07b0: "aborted = staying
//! behind became cheaper", "side closed = no room beside him") and plans
//! the corridor's path and speed with the gates and the car ahead in it.
//! The steering then follows the corridor plan (FUN_1424d85d0).
//!
//! evoview: race.rs gives each game-AI car the stretches the others take
//! (`Out::gates`, for its plan, aiplan.rs; with EVOVIEW_AI_PLAN=0 one lateral
//! offset from the line, aidrv `GameAi::lat`) and a car-ahead target for the
//! braking run (`GameAi::ahead`), from `decide` below.
//!
//! Switch: EVOVIEW_AI_RACECRAFT=0 puts the game-AI cars back on race.rs's
//! own passing / following rules (`traffic_one`).

use glam::Vec3;

/// The settings object's racecraft values (20261209 ctor FUN_14255f800).
/// G+0x1d8 / +0x1dc: the flank clearance at a driver value of 0 / 1 (m).
pub const CLEAR_LO: f32 = 0.3;
pub const CLEAR_HI: f32 = 0.65;
/// G+0x1fc 0.9 (taken as min(0.98, it) in FUN_1427923b0): the share of the
/// two half widths the lateral offsets must be apart for "side by side".
pub const SIDE_SHARE: f32 = 0.9;
/// FUN_1427923b0: the alongside hysteresis, seconds of the front car's speed
/// (0.2 when the driver value >= 0.5 (FUN_14279ad40), else 0.05).
pub const HYST_HI: f32 = 0.2;
pub const HYST_LO: f32 = 0.05;
/// FUN_1427923b0: the time horizon 1.2 v / (mu x 9.81) clamped to 2.5..4.5 s
pub const HORIZON_K: f32 = 1.2;
pub const HORIZON_MIN: f32 = 2.5;
pub const HORIZON_MAX: f32 = 4.5;
/// FUN_1427923b0: a car ahead nearer than this (m) is always engaged
pub const ENGAGE_MIN: f32 = 20.0;
/// FUN_1427923b0: an engaged car that drifts out of reach stays engaged
/// for 0.5 s (G... DAT_14348100c, the record's +0x114 timer)
pub const ENGAGE_GRACE: f32 = 0.5;
/// The per-driver value the clearance and the hysteresis read (snapshot
/// +0x14 / +0x18, awareness +0x5bc / +0x5c0); its source was not traced -
/// evoview takes the middle.
pub const DRIVER_VALUE: f32 = 0.5;

/// What a car is to the one deciding ("focClass").
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Class {
    #[default]
    Ignore,
    Follow,
    Attack,
    Alongside,
}

/// One car's record of another (the game's 0x1d8-byte engagement record,
/// plan +0x768): its class, the side it keeps (alongside +0x88; attack
/// +0x1c: + = left of him here), the out-of-reach timer (+0x114).
#[derive(Clone, Copy, Debug, Default)]
pub struct Rec {
    pub class: Class,
    pub side: f32,
    pub grace: f32,
    /// seconds the attack has been on (evoview: a side is held at least
    /// `ATTACK_HOLD`)
    pub att_t: f32,
}

/// One car as the others see it (FUN_1426fef20's snapshot).
#[derive(Clone, Copy, Debug)]
pub struct Snap {
    pub pos: Vec3,
    /// metres along the line (0..len)
    pub s: f32,
    /// m/s, along the line
    pub v: f32,
    /// lateral offset from the line, m (+ left)
    pub lat: f32,
    pub hw: f32,
    /// front / rear half lengths, m (from the origin)
    pub front: f32,
    pub rear: f32,
    /// lateral grip, g (the snapshot's +0x40, FUN_142663d40)
    pub mu: f32,
    /// the room from the line to the track edge here, left / right, m
    pub edge_l: f32,
    pub edge_r: f32,
}

/// FUN_14279fbd0: the distance along a closed line from `a` to `b`, wrapped
/// to (-len/2, len/2] (the game in spline fractions: > 0.5 -> -1, < -0.5
/// -> +1).
pub fn wrap_ds(a: f32, b: f32, len: f32) -> f32 {
    let mut d = b - a;
    if d > 0.5 * len {
        d -= len;
    }
    if d < -0.5 * len {
        d += len;
    }
    d
}

/// FUN_1427923b0: the gap between the bodies along the line (m): |ds| less
/// the front car's rear half and the rear car's front half; <= 0 = they
/// overlap along the track.
pub fn body_gap(ds: f32, me: &Snap, b: &Snap) -> f32 {
    let along = if ds > 0.0 { me.front + b.rear } else { b.front + me.rear };
    ds.abs() - along
}

/// FUN_14279bbb0: the gap between the flanks across the line, m.
pub fn flank_gap(a: &Snap, b: &Snap) -> f32 {
    (a.lat - b.lat).abs() - (a.hw + b.hw)
}

/// FUN_1427923b0 (G+0x1f5 = 1): the lateral offsets apart by at least
/// min(0.98, G+0x1fc) of the two half widths.
pub fn side_clear(a: &Snap, b: &Snap) -> bool {
    (a.hw + b.hw) * SIDE_SHARE.min(0.98) <= (a.lat - b.lat).abs()
}

/// FUN_14279b510: the flank clearance a driver keeps, m: lerp(G+0x1d8,
/// G+0x1dc, clamp01(driver value)).
pub fn clearance(value: f32) -> f32 {
    CLEAR_LO + (CLEAR_HI - CLEAR_LO) * value.clamp(0.0, 1.0)
}

/// FUN_1427923b0: the time horizon, s: 1.2 v / max(mu x 9.81, 1) clamped to
/// 2.5..4.5.
pub fn horizon(v: f32, mu: f32) -> f32 {
    (v * HORIZON_K / (mu * 9.81).max(1.0)).clamp(HORIZON_MIN, HORIZON_MAX)
}

/// FUN_14279f5f0 x the attack doubling, at least 20 m (FUN_1427923b0): how
/// far ahead a car is engaged, (max(0.1 v, 5) + closing) x 4 m.
pub fn reach(closing: f32, v: f32, attacking: bool) -> f32 {
    ((v * 0.1).max(5.0) + closing) * 4.0 * if attacking { 2.0 } else { 1.0 }
}

/// FUN_1427923b0's alongside test: the bodies overlap along the line and
/// the offsets are apart (or it was alongside already); or, already
/// alongside, a gap under the hysteresis x the front car's speed with the
/// offsets apart.
pub fn alongside(gap: f32, clear: bool, was: bool, v_front: f32, value: f32) -> bool {
    if gap <= 0.0 {
        clear || was
    } else {
        let hyst = if !was { 0.0 } else if value >= 0.5 { HYST_HI * v_front } else { HYST_LO * v_front };
        clear && gap <= hyst
    }
}

/// FUN_142793b50 / FUN_142791090: the lateral gate an alongside car puts on
/// the corridor - my offset kept on my `side` of his by both half widths
/// and the clearance: his offset + side x (his hw + clearance + my hw).
pub fn gate(me: &Snap, b: &Snap, side: f32, clear: f32) -> f32 {
    b.lat + side * (b.hw + clear + me.hw)
}

/// FUN_14279bbe0 (evoview: the payload edges for FUN_1427a05d0): the room
/// beside car `b` on `side` (+1 left), from his flank to the track edge,
/// less any other car overlapping him along the line on that side.
pub fn room_beside(b: &Snap, side: f32, others: &[Snap], len: f32) -> f32 {
    let flank = b.lat + side * b.hw;
    let edge = if side > 0.0 { b.edge_l } else { -b.edge_r };
    let mut room = (edge - flank) * side;
    for o in others {
        if (o.pos - b.pos).length_squared() < 1e-6 {
            continue;
        }
        let ds = wrap_ds(b.s, o.s, len);
        let along = if ds < 0.0 { o.front + b.rear } else { b.front + o.rear };
        if ds.abs() < along && (o.lat - b.lat) * side > 0.0 {
            room = room.min(((o.lat - side * o.hw) - flank) * side);
        }
    }
    room
}

/// evoview: how long an attack keeps its side before it may switch (the
/// game re-decides in its corridor pricing; "re-decision" within a window
/// is counted as a flaw in its race metrics)
pub const ATTACK_HOLD: f32 = 1.5;
/// evoview: the bumper gap kept behind a followed car, m: 2 + 0.3 v (the
/// game's speed plan stops short of the car ahead's predicted place by a
/// required gap, "RequiredGap", whose value was not read)
pub fn follow_gap(v: f32) -> f32 {
    2.0 + 0.3 * v
}

/// The decision for car `k` this tick.
#[derive(Clone, Debug, Default)]
pub struct Out {
    /// the lateral offset wanted (m, + left)
    pub lat: f32,
    /// the car to slow for: (distance to the point to be at his speed by,
    /// his speed)
    pub ahead: Option<(f32, f32)>,
    /// the stretches ahead the other cars take, for the plan (aiplan.rs)
    pub gates: Vec<crate::aiplan::Gate>,
}

/// The stretch of my way car `b`, `ds` m on, is beside me, m from here, its
/// speed and mine kept, as far as the horizon `hz` s: from the bodies' first
/// overlap to their last.
pub fn beside(me: &Snap, b: &Snap, ds: f32, hz: f32) -> (f32, f32) {
    let (near, far) = (ds - me.front - b.rear, ds + b.front + me.rear);
    let dv = me.v - b.v;
    let t = |x: f32| if dv.abs() > 0.1 { x / dv } else if x > 0.0 { f32::INFINITY } else { 0.0 };
    let (t0, t1) = if dv >= 0.0 { (t(near), if dv > 0.1 { t(far) } else { f32::INFINITY }) } else { (0.0, t(near)) };
    let t0 = t0.clamp(0.0, hz);
    (t0 * me.v, t1.clamp(t0 + 0.5, t0.max(hz) + 0.5) * me.v)
}

/// One car's racecraft: classes every other car (FUN_1427923b0), attacks
/// a slower car ahead on the side with room (evoview's stand-in for the
/// corridor solver's pricing), keeps the alongside gates (FUN_142793b50),
/// and slows for the car it follows. `base`: the driver's own offset;
/// `cars[k]` is this car; `recs` its records of the others (resized here).
pub fn decide(cars: &[Snap], k: usize, base: f32, len: f32, recs: &mut Vec<Rec>, dt: f32) -> Out {
    recs.resize(cars.len(), Rec::default());
    let me = cars[k];
    let value = DRIVER_VALUE;
    let clear = clearance(value);
    let hz = horizon(me.v, me.mu);
    let mut want = base;
    let mut ahead: Option<(f32, f32)> = None;
    let mut gates: Vec<(f32, f32)> = Vec::new();
    let mut plan: Vec<crate::aiplan::Gate> = Vec::new();
    // the attacked car, if any: (index, gap)
    let mut target: Option<(usize, f32)> = None;
    for (b, o) in cars.iter().enumerate() {
        if b == k || (o.pos.y - me.pos.y).abs() > 4.0 {
            recs[b] = Rec::default();
            continue;
        }
        let r = &mut recs[b];
        let ds = wrap_ds(me.s, o.s, len);
        if ds.abs() > 400.0 {
            *r = Rec::default();
            continue;
        }
        let gap = body_gap(ds, &me, o);
        let was = r.class == Class::Alongside;
        let v_front = if ds > 0.0 { o.v } else { me.v };
        if alongside(gap, side_clear(&me, o), was, v_front, value) {
            // the side is kept from when it began (+0x88); + = I am left of him
            if !was || r.side == 0.0 {
                r.side = if me.lat >= o.lat { 1.0 } else { -1.0 };
            }
            r.class = Class::Alongside;
            r.grace = 0.0;
            let g = gate(&me, o, r.side, clear);
            gates.push((r.side, g));
            let x1 = beside(&me, o, ds, hz).1;
            plan.push(crate::aiplan::Gate { x0: 0.0, x1, to: g, left: r.side > 0.0 });
            continue;
        }
        if ds <= 0.0 {
            // behind: not this car's business (the game's record stays 0)
            *r = Rec::default();
            continue;
        }
        let closing = (me.v - o.v).max(0.0);
        let attacking = r.class == Class::Attack;
        let reach = reach(closing, me.v, attacking).max(ENGAGE_MIN);
        let t_catch = if closing > 0.1 { gap / closing } else { f32::INFINITY };
        let engaged = gap <= ENGAGE_MIN || (gap <= reach && t_catch <= (0.2 + hz) * if attacking { 2.0 } else { 1.0 });
        if !engaged {
            // out of reach: held for 0.5 s if it was engaged
            if r.class != Class::Ignore {
                r.grace += dt;
                if r.grace < ENGAGE_GRACE {
                    continue;
                }
            }
            *r = Rec::default();
            continue;
        }
        r.grace = 0.0;
        if r.class != Class::Attack {
            r.class = Class::Follow;
        }
        // in the way: the bodies would touch at my present offset
        let in_way = flank_gap(&me, o) < clear;
        if !in_way && r.class == Class::Follow {
            continue;
        }
        // evoview's pricing: attack when catching (or he is slower by 1
        // m/s) and there is a car's width and the clearance beside him
        let need = 2.0 * me.hw + clear;
        let faster = closing > 1.0;
        let pick = |side: f32| room_beside(o, side, cars, len) >= need;
        if r.class == Class::Attack {
            r.att_t += dt;
            if !pick(r.side) {
                // "side closed": the other side after the hold, else back
                if r.att_t > ATTACK_HOLD && faster && pick(-r.side) {
                    r.side = -r.side;
                    r.att_t = 0.0;
                } else {
                    *r = Rec { class: Class::Follow, ..Rec::default() };
                }
            } else if !faster && r.att_t > ATTACK_HOLD {
                // "aborted": staying behind is as good
                *r = Rec { class: Class::Follow, ..Rec::default() };
            }
        } else if faster {
            let mine = if me.lat >= o.lat { 1.0 } else { -1.0 };
            let side = if pick(mine) { Some(mine) } else if pick(-mine) { Some(-mine) } else { None };
            if let Some(sd) = side {
                *r = Rec { class: Class::Attack, side: sd, grace: 0.0, att_t: 0.0 };
            }
        }
        if r.class == Class::Attack {
            if target.map_or(true, |(_, g)| gap < g) {
                target = Some((b, gap));
            }
            // not beside him yet: no closer than the follow gap until the
            // flanks are clear
            if flank_gap(&me, o) < 0.0 {
                let d = gap - follow_gap(me.v) * 0.5;
                if ahead.map_or(true, |a| d < a.0) {
                    ahead = Some((d, o.v));
                }
            }
        } else {
            let d = gap - follow_gap(me.v);
            if ahead.map_or(true, |a| d < a.0) {
                ahead = Some((d, o.v));
            }
        }
    }
    if let Some((b, _)) = target {
        let o = &cars[b];
        want = gate(&me, o, recs[b].side, clear);
        let (x0, x1) = beside(&me, o, wrap_ds(me.s, o.s, len), hz);
        plan.push(crate::aiplan::Gate { x0, x1, to: want, left: recs[b].side > 0.0 });
    }
    // the alongside gates: my side of each
    for (side, g) in gates {
        want = if side > 0.0 { want.max(g) } else { want.min(g) };
    }
    // inside the track: the edges less my half width
    let (lo, hi) = (-(me.edge_r - me.hw).max(0.0), (me.edge_l - me.hw).max(0.0));
    Out { lat: want.clamp(lo, hi), ahead, gates: plan }
}

#[cfg(test)]
mod aipassxc;
