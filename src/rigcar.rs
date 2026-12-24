//! A per-wheel rigid-body car (EVOVIEW_RIGCAR=1), stepped the way AC EVO
//! steps its physics (L:/evoview_work/q/SPEC_PHYS.md):
//!
//! - the game's 333 Hz world step (dt 0.003), here split in two sub-steps;
//! - body: 6-DOF rigid body, gravity -9.806;
//! - each corner: a hub sliding along the body's up axis (an unsprung
//!   mass), held by the game's coilover (spring, helper, collar, bump stops,
//!   two-way damper; evophys.rs) and the anti-roll bars, on a tyre that is a
//!   radial spring + damper (TyresData rate / progressive_rate / damping);
//! - tyre forces from SCTM (sctm.rs) on each wheel's own slip angle, slip
//!   ratio and load;
//! - wheel spin from drive, brakes (evophys Brakes) and Fx, implicit in the
//!   tyre's slip stiffness so it stays stable at low speed;
//! - drivetrain: engine (power / coast curves, inertia) -> gearbox -> the
//!   game's diff (lock torque by type) between the driven wheels;
//! - aero: the lap sim's wings + body maps (front / rear downforce, drag).
//!
//! Simplifications against the game, each one a known gap: the suspension
//! moves along the body's up axis with motion ratio 1 (EVOVIEW_RIG_MR), not
//! the ODE wishbone links; tyre in-plane forces act on the body at the
//! contact patch (EVOVIEW_RIG_RC lifts that point: at the old 6 cm it cut
//! the load transfer ~12%), not through the linkage's own roll centres;
//! the clutch slips only to
//! launch; ODE's constraint solver is replaced by explicit forces - unless
//! EVOVIEW_RIG_ODE=1, which integrates the chassis and hubs as ODE bodies
//! on slider joints with the game's world settings (rigode.rs);
//! by default (or EVOVIEW_RIG_ODE=links) the double wishbones are built the
//! game's way, five DBall rods a corner (rigwish.rs); EVOVIEW_RIG_ODE=0 keeps
//! the explicit path.

use crate::carphys::Assists;
use crate::evophys::{Brakes, Coilover, Diff};
use crate::sctm::{Input, Sctm};
use crate::trackdrive::{Controls, Ground, Hit};
use glam::{Mat3, Quat, Vec2, Vec3};

const G: f32 = 9.806;
/// the game's physics step
pub const DT: f32 = 0.003;
/// our corners FR FL RR RL in the game's order FL FR RL RR
const GAME_IX: [usize; 4] = [1, 0, 3, 2];
/// tie-rod travel per radian of wheel angle without the rods (m; a ~0.12 m
/// steering arm)
const RACK_PER_RAD: f32 = 0.12;

fn env_t(k: &str, d: f32) -> f32 {
    crate::envc::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d)
}
const SUB: usize = 2;
/// Substeps per 3 ms game step: SUB, or EVOVIEW_RIG_SUB (an experiment).
/// The game runs its car step once and ODE's dWorldQuickStep once per 3 ms
/// physics step (20260907 FUN_1422a0c10: the cars' FUN_142235790, then
/// the core's vt+0x10 FUN_1425162d0 -> FUN_14252ba50; 20261209
/// FUN_1425025c0: FUN_142478b20, then FUN_1427d7080 -> FUN_1427eec30), so
/// EVOVIEW_RIG_SUB=1 is the game's stepping; the rig keeps 2 because at 1
/// nine brake-held runs no longer come to rest (restxc_settle; SF-25 on
/// the warp 0.094 m/s) - something evaluated per substep here is not yet
/// the game's at 3 ms (see docs/PHYSICS_PARITY.md, "Damper step limit
/// cycle at rest")
fn sub_n() -> usize {
    static V: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RIG_SUB").ok().and_then(|v| v.parse().ok()).filter(|&n: &usize| n >= 1).unwrap_or(SUB))
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Corner {
    /// spring compression from free length, m, and its rate
    pub x: f32,
    pub xv: f32,
    /// wheel spin, rad/s, and the wheel's turned angle (for rendering)
    pub omega: f32,
    pub angle: f32,
    /// tyre load, slip angle (rad), slip ratio, forces (N), aligning torque
    pub fz: f32,
    pub alpha: f32,
    pub sr: f32,
    pub fx: f32,
    pub fy: f32,
    pub mz: f32,
    /// the tyre's d torque / d spin at the last solve, N m s / rad (0 in
    /// the air)
    pub spin_g: f32,
    /// the torque the road and the brake put on the wheel at the last solve,
    /// N m (the game's tyre feedbackTorque, tyre+0x410 / +0x460 in the
    /// 20261209 build: -Fx R - brake - rolling resistance), and the wheel
    /// speed it was taken at (the driveline twist reads it)
    pub t_ground: f32,
    pub om_ground: f32,
    /// world wheel centre
    pub hub: Vec3,
    pub on_ground: bool,
    pub grip: f32,
    /// hub to the ground along its normal (contact), and that normal
    pub gap: f32,
    pub gn: Vec3,
    /// the relaxed slip state (tan of the slip angle, slip ratio) and the
    /// last solve's normalised slip, which shortens the relaxation length
    pub relax_ta: f32,
    pub relax_sr: f32,
    pub nd: f32,
    /// the collision surface under the patch
    pub surf: u16,
    /// the tyre's radial rate (N/m) and damping (N s/m) this step
    pub tyre_k: f32,
    pub tyre_c: f32,
    /// the carcass flex state: lateral, then longitudinal (deflection m,
    /// rate m/s); zero off the ground
    pub flex: [[f32; 2]; 2],
    /// the last solve's slip stiffnesses (lateral N per tan, longitudinal N
    /// per unit slip; sctm.rs Output c_y / c_x)
    pub slip_k: [f32; 2],
    /// the three contact probes' depths at the last step (m; the radial
    /// damper works on their change) and the tyre's deflection then
    pub pen: [f32; 3],
    pub defl: f32,
    /// the tyre's contact point on the ground (world; the last one found
    /// under the wheel - None before the first): the game's wheel+0x640
    /// (20260907) / +0x690 (20261209), which the aero heights stand on
    pub contact: Option<Vec3>,
    /// the spring side's force (spring, stops, bar) and the damper's rate
    /// this step (diagnostics: EVOVIEW_PAD_CIRCLE_DUMP)
    pub dbg_susp: [f32; 2],
    /// the game's lock latch (tyre+0x3f8) and the spin it last compared
    /// signs with (+0x9d8; a driven wheel's the spin the step started
    /// with): the explicit spin step only (`spin_game`)
    pub latch: bool,
    pub w_prev: f32,
}

pub struct RigCar {
    /// an AC1 car's CSP physics script (carscript.rs), its keys, and the
    /// steering it is given (-1 .. 1 of the lock, + left)
    pub script: Option<Box<crate::carscript::CarScript>>,
    pub script_keys: crate::carscript::Keys,
    script_steer: f32,
    /// the clutch pedal the driver holds (0 up)
    script_pedal: f32,
    /// what it did this step: wheel torques (N m) and steering angles (rad,
    /// + left), ours FR FL RR RL
    script_tq: [f32; 4],
    script_yaw: Option<[f32; 4]>,
    // state
    pub cg: Vec3,
    pub q: Quat,
    pub v: Vec3,
    pub w: Vec3,
    pub c: [Corner; 4],
    pub steer: f32,
    pub thr: f32,
    pub brk: f32,
    /// handbrake 0..1 (rear wheels, BrakesData handBrakeTorque)
    pub hb: f32,
    pub gear: i32,
    pub rpm: f32,
    /// engine torque this step, N m
    pub torque: f32,
    pub limiter_hit: bool,
    /// front tyres' aligning torque, N m (force feedback)
    pub mz_front: f32,
    /// the rack torque summed over the substeps since the last mz_mean()
    mz_sum: f32,
    mz_n: u32,
    // engine, clutch and box (SPEC_PHYS: clutch fn 0x1420e9cc0 / 0x1420e4570)
    /// crank speed, rad/s; false = stalled
    pub engine_w: f32,
    pub running: bool,
    crank: f32,
    stalled_for: f32,
    /// the game's ignition and starter (20261209 engine+0x46c on, +0x464
    /// ignition countdown, +0x450 starter state, +0x380 cranking, +0x381
    /// switched off by the starter; car+0x95bc the starter's hold timer)
    pub ign_on: bool,
    ign_timer: f32,
    st_state: u8,
    st_crank: bool,
    st_off: bool,
    st_hold: f32,
    /// clutch engagement 0..1 and whether it is locked
    pub clutch_e: f32,
    pub clutch_locked: bool,
    /// a change in progress: target gear, seconds left, upshift; the gear
    /// it left and the change's length (a DCT blends the two ratios)
    pub shift: Option<(i32, f32, bool)>,
    shift_from: i32,
    shift_len: f32,
    /// when the automatic box last went up a gear (rig time, s)
    auto_up_t: f32,
    cut_left: f32,
    /// seconds since the last downshift request that started the throttle
    /// blip (AutoBlip, 20260907 car+0x78e8: its event time +0x90 against
    /// the car's millisecond clock); with EVOVIEW_BLIP_OLD=1 seconds into
    /// the downshift's own blip, ended with that change
    blip_t: Option<f32>,
    /// EVOVIEW_BLIP_OLD=1: the blip plays only through the downshift that
    /// started it (evoview's first form)
    pub(crate) blip_old: bool,
    /// a bot drives (Controls::auto_box or the rig's auto_box, not the
    /// player's auto-gear assist): the game's AI driver assists, auto-blip
    /// on (AIDriverHybrid); EVOVIEW_BOT_BLIP=0: the player's assist only
    bot_now: bool,
    pub(crate) bot_blip: bool,
    /// the downshift protection's look-ahead (20261209 FUN_1425430d0):
    /// each wheel's spin at the last gearbox step and its change over the
    /// step since (rad/s, rad/s^2); EVOVIEW_DSP_OLD=1: today's revs only
    dsp_w: [f32; 4],
    dsp_dw: [f32; 4],
    pub(crate) dsp_old: bool,
    /// the clutch input (car+0x3e0, 1 engaged) after the auto-clutch
    pub clutch_in: f32,
    /// the box shifts itself regardless of the assists (tests); the
    /// player's auto-gear assist (car+0x7990, EVOVIEW_AUTO_SHIFT) and the
    /// autopilot's Controls::auto_box also do
    pub auto_box: bool,
    /// this car moves the track's surface water (rain::flow): the player's
    /// only - an AI car stepping it too would run the flow N times over
    pub water_flow: bool,
    /// whether this step's box ran automatic (the keyboard's brake-to-reverse)
    auto_now: bool,
    /// a gamepad's steering (padassist.rs): only stepped for Controls::pad
    pub pad_assist: crate::padassist::Assist,
    /// first paddle / H input switches an automatic box to manual
    pub manual: bool,
    /// the last H gate seen (engage on change only)
    h_prev: Option<i32>,
    /// a gear that would not go in (no clutch, revs far off)
    pub missed: bool,
    gb: crate::carphys::Gearbox,
    cl: crate::carphys::Clutch,
    /// the game's AutoClutch (car+0x7558, FUN_1423fc890): its clutch
    /// value (1 engaged), the shift profile playing (up, seconds in), and
    /// the player's EVO assists (auto clutch on changes, on start)
    ac_value: f32,
    ac_prof: Option<(bool, f32)>,
    pedal_mapped: bool,
    pub assists: Assists,
    acc_prev: Vec3,
    t: f32,
    next_log: f32,
    // constants
    mass: f32,
    /// the body's principal moments (the diagonal of i_full)
    inertia: Vec3,
    /// the body's inertia tensor about its centre of mass, body frame: off
    /// the rods the whole one (FuelTank::tensor, hub_tensor), on them the
    /// principal moments (the ODE bodies carry the rest)
    i_full: Mat3,
    /// body-frame (x left, y up, z forward) hub anchor at design ride, and
    /// the CG, relative to the mesh origin
    anchor: [Vec3; 4],
    cg_local: Vec3,
    /// The game's chassis body origin from this body's centre of mass (body
    /// frame): the points the game hangs on its chassis body - the aero
    /// points and wings, the pickups, the box colliders - are from there,
    /// and evoview's one body also carries the fuel and the corner bodies
    pub(crate) origin_off: Vec3,
    /// the springs' travel with the car at rest on its wheels
    x_static: [f32; 4],
    /// the travel with the hub on its anchor: 0 with the anchors at the
    /// data's design points (`design`), else x_static (the anchors are the
    /// car at rest)
    x_ref: [f32; 4],
    design: bool,
    /// the centre of mass over the ground at rest, and the body's pitch
    /// there (rad about x: nose down +)
    rest_h: f32,
    rest_pitch: f32,
    /// the body mesh's pitch on the chassis body (bodyMeshOffset), rad
    mesh_pitch: f32,
    /// per corner, the wheel mesh's x less the hub's design x (body frame,
    /// m): where the wheel is drawn from the physics hub (wheel_draw_offset)
    draw_dx: [f32; 4],
    coil: [Coilover; 2],
    arb: [f32; 2],
    /// the heave springs (SuspensionsData f17) per axle: a coilover on the
    /// axle's mean travel, its force on both hubs (EVOVIEW_NO_HEAVE=1: off)
    heave: [Option<Coilover>; 2],
    /// the flex bars (SuspensionsData f24 / f25) on trailing-arm axles
    /// (EVOVIEW_NO_FLEXBAR=1: off)
    flexbar: [Option<FlexBar>; 2],
    /// the chassis' twist off the rods (ExplTwist; None on the rods, whose
    /// second body is rigwish's)
    pub twist: Option<ExplTwist>,
    /// coilover motion ratio per axle (spring compression per m of wheel
    /// travel, carphys Geometry::motion_ratio); the corner state is wheel travel
    mr: [f32; 2],
    /// the active dampers' controller (RS 6, M8, Purosangue, G 63, AMG GT
    /// 63), in place of the coilovers' own dampers; EVOVIEW_NO_ACTIVE_DAMPER=1
    /// keeps the passive ones
    adamp: Option<crate::evophys::ActiveDampers>,
    /// its last forces, N on the coilover, FL FR RL RR (the pad test prints them)
    pub adamp_f: [f32; 4],
    /// their largest size since the car was built (the pad test prints it)
    pub adamp_pk: [f32; 4],
    /// EVOVIEW_SPIN_TRACE: each coilover's travel past its bump stop's free
    /// range (+, m) or past its droop stop's (-), 0 inside both (diagnostic)
    pub dbg_stop: [f32; 4],
    /// spring compression against wheel travel where the spring is not
    /// vertical at the hub (Geometry::spring, suspkin.rs); None: travel x mr
    spring_tab: [Option<Vec<(f32, f32)>>; 2],
    /// EVOVIEW_TOE_LOG: each hub's toe at the first logged substep, and
    /// whether a rear hub has gone 5 deg from it yet
    toe_ref: Option<[f32; 4]>,
    toe_hit: bool,
    tyre: [Option<Sctm>; 2],
    /// tyre temperatures (tyretherm.rs): each axle's data, each wheel's
    /// state; the air and road temperatures; whether the tyre model reads
    /// the temperature (EVOVIEW_TYRE_T_MODEL=1 - see tyretherm / SPEC_SCTM:
    /// at the decoded falloff a slick under ~114 C would keep 25 % sliding)
    therm_data: [Option<crate::tyretherm::Data>; 2],
    pub therm: [Option<crate::tyretherm::Tyre>; 4],
    air_t: f32,
    road_t: f32,
    env_old: bool,
    therm_model: bool,
    /// EVOVIEW_SCTM_GRIP_OUT: grip 1 into SCTM, the forces scaled after
    sctm_grip_out: bool,
    /// EVOVIEW_TYRE_SPEED3D=1: SCTM p[4] = the contact's 3-D speed (old)
    tyre_speed3d: bool,
    /// the tyre force step's low-speed hold below 2 m/s (FUN_14261ca80;
    /// EVOVIEW_TYRE_LOWSPEED_OLD=1: off, the slip model alone as before)
    pub(crate) low_hold: bool,
    /// the tyres' aligning moment acts on the car (EVOVIEW_TYRE_MZ=0: off)
    tyre_mz: bool,
    /// EVOVIEW_NO_RR=1: no rolling resistance on the wheels
    no_rr: bool,
    /// the tyres' relaxation lengths in use (EVOVIEW_NO_RELAX=1: instant slip)
    relax: bool,
    /// the radial rate stiffens with wheel spin, TyresData rate_speed_gain
    /// (EVOVIEW_NO_RATE_SPEED=1: off)
    rate_speed: bool,
    /// the radial rate changes with camber, TyresCamberData
    /// camberVerticalKRangeDeg / camberVerticalKGain (EVOVIEW_NO_CAMBER_K=1: off)
    camber_k: bool,
    /// the radial damper follows TyresData dampingMode
    /// (EVOVIEW_NO_TYRE_DAMP_MODE=1: the plain damping x rate, as before)
    damp_mode: bool,
    /// carcass flex between the patch and the hub, TyresData lateralFlexK /
    /// C, longitudinalFlexK / C: 1 static, as the 20261209 build runs it (it
    /// sizes the relaxation lengths); 2 the moving carcass mass of the
    /// 20260907 build (EVOVIEW_TYRE_FLEX=dyn); 0 off (EVOVIEW_NO_TYRE_FLEX=1:
    /// the data's relaxation lengths)
    flex: u8,
    /// when the last hard wall hit / TC cut was printed
    last_wall_log: f32,
    /// the game's three contact probes across the tread (tyre_probes;
    /// EVOVIEW_NO_TYRE_PROBES=1: one contact under the hub, tyre_envelope)
    probes: bool,
    /// the probes on the ODE rods' hub lean by the setup's static camber
    /// too (EVOVIEW_PROBE_HUB_CAMBER=old: the bare hub frame)
    probe_cb: bool,
    /// EVOVIEW_PROBES_OLD=1: the probes as first ported (tyre_probes' `old`;
    /// the load and the aligning moment along the unit normal, the tyre
    /// gated per probe instead of on the hub's lean)
    probes_old: bool,
    /// the tyre step's surface terms (road_noise / road_features, the
    /// surface damping's drag, the soft-ground branch); EVOVIEW_SURFACE_OLD=1
    /// leaves them out
    surface: bool,
    /// TyresData lateralFlexDepthGain: the carcass's lateral deflection
    /// tilts the probes' reach (EVOVIEW_NO_FLEX_DEPTH=1: off)
    flex_depth: bool,
    /// EVOVIEW_TYRE_CONTACT=old: the tyre stands on the centre triangle's
    /// plane (kerb ridges launched the car; see tyre_envelope)
    old_contact: bool,
    /// EVOVIEW_COLLIDE_LOG: contact events (collide.rs)
    pub ev: Option<Box<crate::collide::Events>>,
    /// EVOVIEW_SURF_STATS=1: per surface the tyre-steps on it, their load
    /// and the car's speed change, and the steps with no tyre down
    pub surf_stat: Option<Box<SurfStat>>,
    last_tc_log: f32,
    /// the yaw rate one step back (TC's yaw acceleration) and the step's
    /// oversteer measure (rad; TC and the auto-gear)
    tc_yaw_prev: f32,
    oversteer: f32,
    /// the FFB flat-spot thump's phase (getFFB car+0x920c) and gain
    /// (car+0x3b0 = PhysicsEngine, +0x418 = 0.05 from its ctor 0x142294130;
    /// EVOVIEW_FLATSPOT_FFB overrides)
    vib_phase: f32,
    vib_gain: f32,
    m_unsprung: [f32; 2],
    /// across up the hubs move with the body (EVOVIEW_RIG_HUBRIDE=0: off)
    hub_ride: bool,
    /// engine torque reaching the axle (EVOVIEW_RIG_DRIVE_EFF). 1: the
    /// game's M4 GT3 replays (full throttle, per gear and speed) match the
    /// power curve with no loss within ~3%; 0.9 was 10-16% short
    drive_eff: f32,
    /// static camber per axle, rad (BasicSuspensionData; no camber gain
    /// with travel yet)
    camber: [f32; 2],
    /// on the rods: each wheel's static camber, rad - its own setup entry
    /// (CarParams::align_wheel), else its axle's `camber`
    camber_w: [f32; 4],
    /// body height (CarData body box), for the roof / sides on the ground
    body_h: f32,
    /// the body's length (CarData body_box z), for the roll-over contacts
    body_len: f32,
    /// the car's ABS (None: none, or EVOVIEW_NO_ABS)
    pub abs: Option<crate::evophys::Abs>,
    pub tc: Option<crate::evophys::Tc>,
    /// the car's ESP (EVOVIEW_NO_ESP: off); its brake commands, game order
    pub esp: Option<crate::evophys::Esp>,
    esp_cmd: [f32; 4],
    /// the car's EDL (EVOVIEW_NO_EDL: off)
    pub edl: Option<crate::evophys::Edl>,
    /// the hybrid system (evophys::Ers); EVOVIEW_NO_ERS=1 off
    pub ers: Option<crate::evophys::Ers>,
    /// the launch control (evophys::LaunchCtl, FUN_14269ea90);
    /// EVOVIEW_NO_LAUNCH_CONTROL=1 off. `lc_cut` its engine cut left, s;
    /// `lc_gas` its gas multiplier this step (TC's place while launching);
    /// `peak_torque` the engine's full-throttle peak, N m (engine+0x444)
    pub lc: Option<crate::evophys::LaunchCtl>,
    lc_cut: f32,
    lc_gas: Option<f32>,
    peak_torque: f32,
    /// the AWD diffs and clutches (EVOVIEW_NO_AWD: the old single diff)
    pub awd: Option<crate::evophys::Awd>,
    /// the game's AWD shaft solver (awd_solve); EVOVIEW_AWD_OLD=1: the
    /// per-step couplings it replaced
    awd_new: bool,
    /// DrivetrainData f2 TractionType
    traction: u32,
    /// eLSD lock controllers front / centre / rear and their last output
    lock_ctrl: [Option<crate::evophys::DynCtrl>; 3],
    lock_max_between: bool,
    /// the driveline's twist (FUN_1422dff90); EVOVIEW_NO_TORSION=1 drops it
    pub torsion: Option<crate::evophys::Torsion>,
    /// the car data's box colliders (the floor on the ground,
    /// floor_ground()); EVOVIEW_NO_BOXES=1 drops them
    boxes: Vec<crate::carphys::BoxCollider>,
    /// the ground around the car as an ODE trimesh for the boxes
    /// (BoxMesh; None until the first step, and with EVOVIEW_FLOOR_SAMPLED=1)
    box_mesh: Option<Box<BoxMesh>>,
    /// floor contacts solved so far
    pub floor_hits: u32,
    /// floor contacts found so far (the collider's, before the solve)
    pub floor_contacts: u32,
    /// the last contacts for the car sound (carsound.rs Hits), numbered:
    /// written here, only read by the sound
    pub snd_contacts: std::collections::VecDeque<(u64, crate::carsound::Contact)>,
    pub snd_seq: u64,
    /// whether the boxes collide (the game's collide mask on them, set by
    /// the car step; carreset::BoxGate)
    pub box_gate: crate::carreset::BoxGate,
    /// the undertray's wear from those contacts (damage::Undertray: a
    /// counter - nothing in the game reads it back into the car)
    pub undertray: crate::damage::Undertray,
    pub lock_out: [Option<f32>; 3],
    /// each turbo's boost controller, stepped (EVOVIEW_TURBO_STATIC: the
    /// old static estimate)
    turbo_ctrl: Vec<Option<crate::evophys::DynCtrl>>,
    pub turbo_target: Vec<Option<f32>>,
    /// each turbo's wastegate controller (EngineData f26; None without
    /// one, or EVOVIEW_WASTEGATE_CTRL_OFF=1) and the live wastegate it
    /// writes (turbo+0x90; the data's until a controller steps)
    wg_ctrl: Vec<Option<crate::evophys::DynCtrl>>,
    pub wastegate: Vec<f32>,
    /// each turbo's spool filter (Turbo::step_lag) and the summed boost of
    /// the last step (engine+0x298)
    pub turbo_state: Vec<crate::carphys::TurboState>,
    pub turbo_boost: f32,
    /// the driver's switches (keys A / T while driving)
    pub abs_on: bool,
    pub tc_on: bool,
    tc_mult: f32,
    /// the FFB's road effects (kerb, bump, slip, ABS), per physics step,
    /// and the velocity a step ago for the bump channel's vertical g
    pub ffb_fx: crate::ffb::Effects,
    /// what the effects were stepped with last (a gamepad's rumble reads it)
    pub fx_in: crate::ffb::FxIn,
    fx_v: Vec3,
    ffb_fz: bool,
    /// camber change per metre of bump, rad (Geometry::camber_gain)
    camber_gain: [f32; 2],
    /// toe per axle, rad (setup TyreAlignment f3; + = toe-in)
    toe: [f32; 2],
    /// toe change per metre of bump (Geometry::toe_gain)
    toe_gain: [f32; 2],
    /// front hubs' steering axis in body axes, relative to the wheel centre
    /// (point, direction): geometry's left-wheel kingpin, x mirrored per side
    kingpin: [Option<(Vec3, Vec3)>; 2],
    /// the rim offset's shift of the front steering axis in hub axes, per
    /// front corner (Geometry::rim_offset; 0 with EVOVIEW_FFB_OLD=1): the
    /// links' rods are built at the data's points, so their axis moves here
    kp_shift: [Vec3; 2],
    /// the explicit rig's front steering axis the game's way (KpDef, per
    /// front corner, x mirrored per side): the chassis-side points ride the
    /// chassis, the hub's the hub (each suspension's vt+0xb0)
    kp_game: [Option<KpDef>; 2],
    /// EVOVIEW_FFB_AXIS_OLD=1 (or EVOVIEW_FFB_OLD=1): the explicit rig's
    /// axis fixed to the hub, its chassis-side points moving with the
    /// wheel's travel too, as before
    pub(crate) ffb_axis_old: bool,
    /// EVOVIEW_FFB_NRAW_OLD=1: the aligning moment taken along the unit
    /// contact normal, as before (the game: the probes' raw weighted one)
    pub(crate) ffb_nraw_old: bool,
    /// EVOVIEW_FFB_FLAT_OLD=1: the flat-spot thump as before (|wFR + wFL|,
    /// no blister term, a 4 pi period)
    pub(crate) ffb_flat_old: bool,
    /// what the rack is made of at each front tyre evaluation (ffbxc;
    /// EVOVIEW_FFBXC_DUMP=<file> records it for the FFB curves)
    pub(crate) rack_rec: Option<Vec<RackRec>>,
    /// a driven wheel's hub takes the whole moment of its road-plane force,
    /// as before (EVOVIEW_HUB_TORQUE_GAME=0; default: the game's split,
    /// `hub_moment_split`)
    pub(crate) hub_torque_old: bool,
    /// a held driven wheel keeps its moment on the hub (default;
    /// EVOVIEW_M2_HELD=game: the game's split for it too; `m2_held_hub`)
    pub(crate) m2_held_hub: bool,
    /// the wheel frame's turn about the hub's nose, radians per axle: the
    /// game's susp+0xa8 (20261209 FUN_1426ac6c0 / DW FUN_1426a2860: minus
    /// basic_data staticCamber; the setup's static_camber f5 overwrites it,
    /// FUN_142231810 -> Sept susp+0x98)
    pub(crate) frame_camber: [f32; 4],
    /// each rods / ODE corner's road-plane force split (squatxc), when Some
    pub(crate) split_rec: Option<Vec<SplitRec>>,
    /// each engine step's auto-blip inputs and result (blipxc), when Some
    pub(crate) blip_rec: Option<Vec<BlipRec>>,
    /// each step's driveline inputs to the live axle's torque reaction
    /// (axledriftxc), when Some: (engine torque, clutch engagement, the
    /// ratio without the final drive, gear, the torque handed to the rods)
    pub(crate) tr_rec: Option<Vec<(f32, f32, f32, i32, f32)>>,
    brakes: Brakes,
    /// each brake's disc and its temperature / wear, ours FR FL RR RL
    /// (EVOVIEW_BRAKE_HEAT=0: off); the session's wear rate
    pub brake_heat: [Option<(crate::evophys::BrakeDisc, crate::evophys::BrakeHeat)>; 4],
    brake_wear: f32,
    /// air density, kg/m^3: the game's 1.2922 - 0.0041 T - 0.0001333 alt
    /// (FUN_14229d2d0; the aero coefficients are built at 1.22)
    rho: f32,
    /// the engine's throttle after its map's curve and lag (engine +0x378),
    /// and a timed limiter's cut left, s (None: not cutting)
    thr_state: f32,
    lim_cut: Option<f32>,
    /// the other cars' wakes: they thin the air (EVOVIEW_SLIPSTREAM=0:
    /// off); `slip` the density factor last step
    pub wakes: Vec<Wake>,
    pub slip: f32,
    slipstream: bool,
    pub diff: Diff,
    front_share: f32,
    gears: Vec<f32>,
    reverse: f32,
    final_drive: f32,
    idle: f32,
    /// the revs a spawned / reset engine starts at: EngineData minimum, or
    /// with the game's idle (`idle_hold_old` off) where the engine settles
    /// by itself just above it (`idle_start_rpm`)
    idle_start: f32,
    /// EngineData f5 `minimum` as it is (`idle` floors it at 500 rpm)
    minimum: f32,
    /// the engine's peak power (W) as the game works it out at the load
    /// (engine+0x440, Physics::max_power)
    pmax: f32,
    /// the revs its AI pulls away at (ailaunch.rs)
    ai_low: f32,
    /// time into the current 3 ms physics step (the engine's state runs
    /// once per step, on its first substep)
    eng_phase: f32,
    /// a car of the game's AI: its tyres' sideways force x this, and no loss
    /// of grip with the slip's speed (tyre+0x880; aidrv.rs `ai_grip`). 0: a
    /// driver of flesh
    pub ai_grip: f32,
    /// this substep is the first of its 3 ms physics step
    first_sub: bool,
    limiter: f32,
    engine_inertia: f32,
    pub aero: [f32; 3],
    /// collision damage (src/damage.rs): zones, bent tie rods, aero, engine
    pub damage: crate::damage::Damage,
    /// DRS: the change to (front lift, rear lift, drag) with it open
    /// (lapsim::aero_full), and whether it is
    pub drs: Option<[f32; 3]>,
    pub drs_open: bool,
    /// the ERS front motors' torque this step, left / right
    ers_front: [f32; 2],
    /// the ERS's regen torque last step (controller input 32)
    ers_coast: f32,
    /// the setup's brake bias the EBB works from, and its torque multiplier
    ebb_base: f32,
    ebb_tm: f32,
    /// the H gate's valid shift window now (rpm): grinds shrink it
    pub shift_window_now: f32,
    /// the fuel on board (L), what it started with, and the chassis mass
    /// and inertia at that fuel (the burn takes kg off them)
    pub fuel_l: f32,
    fuel0: f32,
    mass_full: f32,
    inertia_full: Vec3,
    fuel_mass_set: f32,
    /// the fuel body's once-a-second re-mass (FuelTank); None: the tank's
    /// load-time mass and place only (EVOVIEW_FUEL_TANK_OLD=1, AC1 cars,
    /// EVOVIEW_FUEL_TANK=0, the EVOVIEW_RIG_ODE=1 rig)
    pub(crate) fuel_tank: Option<FuelTank>,
    /// the steer-brake controller's torque last step (+ RR, - RL)
    pub steer_brake_t: f32,
    /// rear-wheel steer (rad, ours: + as the fronts' +) from the 4WS
    /// controller, and its peaks for the pad print
    pub rear_steer: f32,
    pub rear_steer_pk: [f32; 2],
    four_ws: Option<crate::evophys::DynCtrl>,
    /// rear rack metres per radian when the rods aren't modelled (see
    /// four_ws_rear_rpr)
    rear_rpr: f32,
    /// a rear axle on the explicit integrator (no rods): its springs'
    /// attachRelativePos and the rear track, m; the springs and dampers
    /// act at that share of the half track (0x142428630) and the wheels
    /// lean with the axle's roll
    axle_x: Option<(f32, f32)>,
    /// an electric car's battery (EngineData f50)
    pub battery: Option<crate::evophys::Battery>,
    pub steer_brake_pk: [f32; 2],
    /// the body aero maps, sampled at the live ride heights (lapsim::AeroMaps;
    /// EVOVIEW_RIG_AERO_LIVE=0: at the setup's, see aero_static)
    pub aero_maps: Option<std::sync::Arc<crate::lapsim::AeroMaps>>,
    /// the last live (front, rear) aero heights, mm (diagnostics)
    pub aero_dbg: [f32; 2],
    /// each DownForceData point's eased lift coefficient (+0x8c) and its
    /// last pitch (+0xdc, read by its coupled point) (aero_game)
    aero_pt: Vec<[f32; 2]>,
    /// the wings' then the points' last heights over the contacts (m / mm)
    aero_hs: Vec<f32>,
    /// this step's aero, world frame (force, torque about the CG): the
    /// chassis' body, the rear points' body (two-body chassis)
    aero_hold: [(Vec3, Vec3); 2],
    /// (aeroxc) the points' eased lift set to its target
    pub aero_settle: bool,
    /// where this step's aero drag acts, CG-relative body frame, m: the
    /// drag-weighted mean of the DownForceData points and wings it comes
    /// from (lapsim::AeroMaps::drag_m0 plus the live changes; zero with
    /// EVOVIEW_AERO_DRAG_CG=1 or without aero maps)
    pub drag_arm: Vec3,
    /// each live wing's angle this step (deg; lapsim::LiveWing, set by its
    /// controllers, else its static angle) and its controllers' eased
    /// values (step_wings)
    pub wing_angle: Vec<f32>,
    wing_cur: Vec<Vec<f32>>,
    pub max_steer: f32,
    /// steering-wheel degrees per road-wheel degree (setup steer_ratio)
    pub steer_ratio: f32,
    /// height over the patch where the tyre's road-plane force goes into
    /// the body (EVOVIEW_RIG_RC; default 0, the patch, as the game's tyre)
    rc_height: f32,
    phys: crate::carphys::Physics,
    /// EVOVIEW_RIG_ODE=1: the bodies integrated by ODE (rigode.rs)
    ode: Option<Box<crate::rigode::OdeRig>>,
    /// the wishbones as ODE rods (rigwish.rs): the default, EVOVIEW_RIG_ODE=links
    links: Option<Box<crate::rigwish::Links>>,
    /// the front racks' road-wheel angle scale on the rods: the game slides
    /// each front tie rod by linearSteerRodRatio (0.003 when 0) x the steer
    /// in road-wheel degrees (FUN_14268cb40 -> the steer setter
    /// FUN_1426ad8b0), so the wheels turn by that over the rods' own metres
    /// per degree; 1 with EVOVIEW_RACK_GEOM=1 (the rack per radian taken
    /// from the rods: the commanded angle, as before)
    rack_gain: [f32; 2],
    /// Off the ODE rods (struts, multilinks, ... - rigwish::Links::new
    /// None): each wheel's yaw and camber from its linkage as the game's
    /// joints hold it (suspkin::KinTab over travel x rack, built from
    /// Geometry::kin) - the rack slides the tie rod by linearSteerRodRatio x
    /// the steer in road-wheel degrees plus the toe's toeOutLinear, as on
    /// the rods, and the wheel turns and leans by the geometry; the static
    /// camber the design's (static_camber, the setup's f5). None with
    /// EVOVIEW_KIN_TABLE=0 (the commanded angle + the setup's toe and
    /// camber with first-order bump gains, as before) and on an axle.
    kin: [Option<Box<crate::suspkin::KinTab>>; 4],
    /// per wheel: the toe's rack offset (m), the rack per steer radian
    /// (m, signed so a + steer turns the wheel to +x) and the static camber
    kin_toe_x: [f32; 4],
    kin_rack: [f32; 4],
    kin_camber: [f32; 2],
    /// the game's damping held over a game step (FUN_1426a99e0: the mean
    /// of three dt / 3 sub-steps, applied for the whole step), N on the
    /// coilover line per corner (FR FL RR RL) and per heave spring; the
    /// substep index within the game step (the first one computes it)
    damp_hold: [f32; 4],
    heave_hold: [f32; 2],
    /// the coilover's spring (with the bump stops' springs) at the wheel
    /// per corner, and each axle's anti-roll bar travel difference, held
    /// over a game step: FUN_1426a99e0 takes the spring once a step from
    /// its travel, and the car step (20260907 FUN_142236d40 ~line 7839961)
    /// runs the bars FUN_142406040 once a step. EVOVIEW_SPRING_SUBSTEP_OLD=1:
    /// both each 1.5 ms substep, as before
    spring_hold: [f32; 4],
    arb_hold: [f32; 2],
    sub_i: usize,
    /// substeps per 3 ms step (sub_n) and the spin step (spin_game), per
    /// car so a test can run both
    pub sub_n: usize,
    pub spin_game: bool,
    /// (onestepxc) every corner's tyre step, when Some
    pub tyre_rec: Option<Vec<TyreRec>>,
    /// the suspension step's two masses per axle: susp+0x398 (total mass x
    /// 0.5 x the axle's longitudinal_cg_location share - the hub) and
    /// +0x3a0 (the hub body)
    damp_mass: [(f32, f32); 2],
    /// The setup screen's dampers (the pad's static phase, EVOVIEW_PAD_SETUP_DAMP):
    /// on the forced flat plane every coilover's damper is linear at 2
    /// sqrt(k m_s), the spring's slope at its travel on susp+0x398 (see
    /// evophys `Damper::setup_c`)
    pub setup_damp: bool,
    /// the four tyres' road forces (world, summed) in the last substep
    f_tyres: Vec3,
}

/// A flex bar (SuspensionsData f24 / f25, ARBData stiffness) on a
/// trailing-arm axle. The game (FUN_1424063e0, Dec FUN_142697da0, stepped
/// for car+0x7c70 / +0x7dc0, Dec +0x7840 / +0x7990, from FUN_14221dcd0 /
/// FUN_14245f2d0) takes each hub body's up axis into the chassis frame, the
/// angle between them about the chassis' forward axis, theta = asin(z .
/// (up_left x up_right)), and pushes both hubs along the chassis' up by
/// stiffness x theta / 2 (the chassis the opposite at each hub). The hub
/// bodies' own tilt only: the static camber is put on the wheel's frame
/// after the body (FUN_14242abe0). A trailing arm's hub turns with its arm
/// about the hinge carHingeInt -> carHingeExt, so theta grows with the
/// sum of the two wheels' travel where the hinge is swept (R5, Abarth) and
/// stays 0 where it is square to the car (Junior).
#[derive(Clone, Copy, Debug)]
pub struct FlexBar {
    k: f32,
    /// the hinge's direction, left-wheel geometry (x inboard)
    a: Vec3,
    /// the wheel centre's rise per radian of the arm
    lever: f32,
    /// the wheel centre from the inner hinge point (data geometry)
    arm: Vec3,
}

/// EVOVIEW_FLEXBAR_LINEAR=1: the arm's angle as travel / lever (the
/// linearised arc), as before
fn flexbar_linear() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_FLEXBAR_LINEAR").is_some())
}

impl FlexBar {
    fn new(k: f32, g: &crate::carphys::Geometry) -> Option<FlexBar> {
        if k <= 0.0 || g.kind != crate::carphys::SuspKind::TrailingArm {
            return None;
        }
        let (i, e) = g.hinge?;
        let a = (e - i).normalize_or_zero();
        let lever = a.cross(-i).y;
        (a != Vec3::ZERO && lever.abs() > 0.02).then_some(FlexBar { k, a, lever, arm: -i })
    }

    /// The arm's angle that lifts the wheel centre by x along the chassis'
    /// up: on the arc about the hinge (Newton from the linear guess; the
    /// game's arm is an ODE body hinged there, Sept FUN_142428b90)
    fn angle(&self, x: f32) -> f32 {
        let mut phi = x / self.lever;
        if flexbar_linear() {
            return phi;
        }
        let (a, v) = (self.a, self.arm);
        // rise(phi) = (a x v).y sin phi + (a (a . v) - v).y (1 - cos phi)
        let (s1, s2) = (a.cross(v).y, (a * a.dot(v) - v).y);
        for _ in 0..6 {
            let (s, c) = phi.sin_cos();
            let f = s1 * s + s2 * (1.0 - c) - x;
            let d = s1 * c + s2 * s;
            if d.abs() < 1e-6 {
                break;
            }
            phi -= f / d;
        }
        phi
    }

    /// the hub's up axis at travel x (m, + bump), body frame, left side
    /// (body +x) or right
    fn up(&self, x: f32, left: bool) -> Vec3 {
        let u = Quat::from_axis_angle(self.a, self.angle(x)) * Vec3::Y;
        if left { Vec3::new(-u.x, u.y, u.z) } else { u }
    }

    /// the bar's push on each hub, N, + as a spring's (hub down, body up),
    /// from the left and right travel
    pub fn force(&self, x_left: f32, x_right: f32) -> f32 {
        let (ul, ur) = (self.up(x_left, true), self.up(x_right, false));
        let theta = Vec3::Z.dot(ul.cross(ur)).clamp(-1.0, 1.0).asin();
        -self.k * theta * 0.5
    }
}

/// The chassis' twist on the explicit integrator (the cars off the rods).
/// The game builds every car's chassis as two ODE bodies (rigwish::Torsion:
/// car ctor flag Dec +0x8aba, suspension build Dec FUN_14245f610): the main
/// one carries the front suspensions and the welded fuel body, the second
/// one the rear suspensions, rear anti-roll bar and flex bar; both centred
/// at the chassis origin, (1 - share) of the chassis' mass on the second
/// (Dec FUN_14247ebd0, share from suspension 0's / 2's design z), a hinge
/// (Dec 0x1427d4180) between them on the main body's forward axis when
/// GeneralCarData f14 > 0, and each car step (Dec 0x142479088) the hinge's
/// angle and rate x 57.29582595825195 x stiffness / damping as a
/// body-relative torque (0, 0, -T) on the main body, (0, 0, +T) on the
/// second. Here the rear corners hang on a rear frame turned by `phi`
/// about that axis (the hinge's one degree of freedom) and take their
/// forces there; the two bodies' z equations about the hinge axis,
/// I_f w_f' = tau_f + T, I_r (w_f' + phi'') = tau_r - T, with
/// T = 57.29582595825195 (k phi + c phi') (phi: the second body against
/// the main one, the game's hinge angle negated), the spring and damper
/// implicit. Gyroscopic coupling of the twist is left out.
/// EVOVIEW_EXPL_TORSION=0: one rigid chassis, as before.
/// The fuel tank as the game keeps it: a body of its own (a 0.5 m box at
/// the chassis origin + GeneralCarData tankPosition, welded to the main
/// chassis body; 20260907 0x14221e010, 20261209 car+0x358) whose mass the
/// car sets once a second (20261209 FUN_14247ebd0, 20260907 FUN_14223b220:
/// when the session clock is more than 1000 ms past the last update - the
/// chassis bodies to totalMass less the hubs (+ car+0x9218 / Dec +0x9088,
/// the server's ballast, 0 here), the tank to max(fuel L x kgPerLiter,
/// 0.1) kg). So the car's centre of mass and inertia follow the fuel.
/// On the rods (rigwish) the tank is that welded ODE body (Links::set_fuel);
/// off them the one body's centre of mass, mass and inertia are the
/// chassis + corner bodies + tank recomputed (composite), the body's frame
/// moved with its centre of mass. EVOVIEW_FUEL_TANK_OLD=1: the tank's
/// load-time mass at its place, the burn taking mass and inertia off in
/// proportion (as before).
#[derive(Clone, Copy, Debug)]
pub(crate) struct FuelTank {
    /// the chassis origin (mesh frame) and the tank from it (body frame)
    pub origin: Vec3,
    pub tank: Vec3,
    /// what the body carries besides the fuel, kg, and the corner bodies'
    /// first moment (kg m) and per-axis second moments (y^2 + z^2, x^2 +
    /// z^2, x^2 + y^2; kg m^2) about the origin (explicit integrator)
    pub m_rest: f32,
    pub s1: Vec3,
    pub s2: Vec3,
    /// the chassis box's own principal inertia (about the origin)
    pub i_box: Vec3,
    /// the tank's mass now (kg) and seconds since it was set
    pub kg: f32,
    timer: f32,
    /// the corner bodies' full second-moment tensor about the origin
    /// (their parallel axes and own boxes) and the hubs the explicit
    /// integrator turns with the body (mass, place from the origin, own
    /// box): see ExplInertia
    pub s2m: Mat3,
    pub hubs: [(f32, Vec3, Mat3); 4],
}

impl FuelTank {
    /// The body with `kg` in the tank: (centre of mass from the chassis
    /// origin, principal inertia about it). The products of inertia (the
    /// tank's y-z offset) are left out: evoview's chassis takes principal
    /// moments.
    pub fn composite(&self, kg: f32) -> (Vec3, Vec3) {
        let t2 = |d: Vec3| Vec3::new(d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y);
        let m = self.m_rest + kg;
        let c = (self.s1 + self.tank * kg) / m;
        let b = crate::rigwish::FUEL_BOX;
        let i = self.i_box + self.s2 + Vec3::splat(kg / 12.0 * 2.0 * b * b) + kg * t2(self.tank) - m * t2(c);
        (c, i)
    }

    /// The explicit integrator's whole tensor with `kg` in the tank: (centre
    /// of mass from the chassis origin, inertia about it, body frame) - the
    /// chassis box, the corner bodies and the tank as one rigid body with
    /// the products of inertia, plus the hubs it carries across its up
    /// (hub_tensor). EVOVIEW_EXPL_INERTIA_DIAG=1: the principal moments of
    /// `composite` (as before) plus the hubs' diagonal.
    pub fn tensor(&self, kg: f32) -> (Vec3, Mat3) {
        let (c, iv) = self.composite(kg);
        let i = if expl_inertia_diag() {
            Mat3::from_diagonal(iv)
        } else {
            let m = self.m_rest + kg;
            let b = crate::rigwish::FUEL_BOX;
            Mat3::from_diagonal(self.i_box) + self.s2m + Mat3::from_diagonal(Vec3::splat(kg / 12.0 * 2.0 * b * b)) + pa_tensor(kg, self.tank) - pa_tensor(m, c)
        };
        (c, i + hub_tensor(&self.hubs, c))
    }
}

/// The parallel-axis tensor of a point mass `m` at `d` from the reference:
/// m (|d|^2 E - d d^T).
pub(crate) fn pa_tensor(m: f32, d: Vec3) -> Mat3 {
    (Mat3::IDENTITY * d.length_squared() - Mat3::from_cols(d * d.x, d * d.y, d * d.z)) * m
}

/// The hubs' share of the explicit integrator's body inertia about its
/// centre of mass `c` (body frame). The game's hubs are ODE bodies of their
/// own (each suspension's ctor: setMassBox(hub mass, 0.2, 0.6, 0.6),
/// 20260907 FUN_14240fae0 .. / 20261209 0x1426a0dcb ..) held to the
/// chassis by the linkage, so the chassis drags them round when it yaws.
/// The explicit integrator's hubs slide on the body's up only: across up
/// they move with it (the linear sum already takes them: hub_ride), so
/// for the rotation they are point masses held in the body's x and z, free
/// along y - the kinetic energy m/2 ((w x r)_x^2 + (w x r)_z^2) - plus
/// their own boxes (turned with the body). EVOVIEW_EXPL_HUB_INERTIA=0:
/// none (as before); EVOVIEW_EXPL_INERTIA_DIAG=1: the diagonal only.
pub(crate) fn hub_tensor(hubs: &[(f32, Vec3, Mat3); 4], c: Vec3) -> Mat3 {
    if !expl_hub_inertia_on() {
        return Mat3::ZERO;
    }
    let mut i = Mat3::ZERO;
    for &(m, at, own) in hubs {
        let r = at - c;
        i += own + Mat3::from_cols(Vec3::new(r.y * r.y, -r.x * r.y, 0.0), Vec3::new(-r.x * r.y, r.x * r.x + r.z * r.z, -r.y * r.z), Vec3::new(0.0, -r.y * r.z, r.y * r.y)) * m;
    }
    if expl_inertia_diag() {
        Mat3::from_diagonal(Vec3::new(i.x_axis.x, i.y_axis.y, i.z_axis.z))
    } else {
        i
    }
}

/// An ODE box's inertia (dMassSetBoxTotal, 20260907 FUN_14252e180): m / 12
/// (ly^2 + lz^2, lx^2 + lz^2, lx^2 + ly^2), in the box's frame.
pub(crate) fn box_tensor(m: f32, s: Vec3) -> Mat3 {
    Mat3::from_diagonal(Vec3::new(s.y * s.y + s.z * s.z, s.x * s.x + s.z * s.z, s.x * s.x + s.y * s.y) * (m / 12.0))
}

/// Where the game's strut body sits and its inertia there (body frame,
/// from the hub's design point `hub`): SuspensionStrut's placement
/// (20260907 FUN_14241cbe0, from the build FUN_14241af50; the strut
/// multilink's alike) turns the body (car+0x4e8, setMassBox(0.2 hubMass,
/// 0.05, 0.5, 0.2) in the ctor FUN_142419fd0 / 20261209 0x1426ab180) so its
/// y runs along the strut, from the top mount (carStrut on the chassis) to
/// tyreStrut on the hub, and puts it 0.5 x susp+0x538 (0.2, set in the
/// ctor) = 0.1 m down that line from the top mount. `slider`: (carStrut,
/// tyreStrut) as the data has them (rigwish's mirror on x when hub.x > 0).
pub(crate) fn strut_body(m: f32, hub: Vec3, slider: (Vec3, Vec3)) -> (Vec3, Mat3) {
    let mir = |q: Vec3| if hub.x > 0.0 { Vec3::new(-q.x, q.y, q.z) } else { q };
    let (top, bot) = (hub + mir(slider.0), hub + mir(slider.1));
    let u = (bot - top).normalize_or(Vec3::NEG_Y);
    let ex = (Vec3::X - u * u.x).normalize_or(Vec3::X);
    let r = Mat3::from_cols(ex, u, ex.cross(u));
    (top + u * 0.1, r * box_tensor(m, Vec3::new(0.05, 0.5, 0.2)) * r.transpose())
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ExplTwist {
    /// N m / deg, N m s / deg
    pub k: f32,
    pub c: f32,
    /// the main body's share of the chassis
    pub share: f32,
    /// each body's moment of inertia about the hinge axis, kg m^2
    pub i_f: f32,
    pub i_r: f32,
    /// the hinge point (the chassis origin) from the centre of mass, body
    /// frame
    pub h: Vec3,
    /// the twist (rad) and its rate
    pub phi: f32,
    pub rate: f32,
}

/// EVOVIEW_EXPL_TORSION=0: the explicit integrator's chassis rigid
pub fn expl_torsion_on() -> bool {
    crate::envc::var("EVOVIEW_EXPL_TORSION").map_or(true, |v| v != "0")
}

/// the game's degrees-per-radian factor in the torsion step
pub const TORSION_DEG: f32 = 57.29582595825195;

/// The heave spring's force on each hub of the axle, + as a spring's: the
/// game (FUN_1423f7fe0 after each step, Dec FUN_142689f70) measures the
/// mean of the two hubs' heights in the chassis frame against the left
/// design point (susp+0x428, Dec +0x540) and their mean speed along the
/// chassis' up, sets the collar to the mean of the wheels' collars when
/// either wheel has a spring (susp+0x238 / +0x268, Dec +0x240 / +0x260;
/// Dec also the mean of the ride-height solve's offset +0x268, 0 for a
/// stock car), and the suspension step (FUN_142418da0, Dec FUN_1426a99e0)
/// runs the full coilover (FUN_1423f7970: spring, helper, stops, damper,
/// sub-stepped with the wheels') and puts spring + damping on BOTH hubs
/// (FUN_1423f7d40 / Dec FUN_142689d10 called per wheel with side i & 1),
/// the chassis taking it at each design point.
fn heave_force(h: &Coilover, wheel: &Coilover, x: f32, v: f32) -> (f32, f32) {
    let mut h = *h;
    if wheel.k != 0.0 {
        h.collar = wheel.collar;
    }
    h.force(x, v)
}

/// The suspension step's damping over one game step `dt` (FUN_1426a99e0,
/// the passive branch): an axle's two coilovers from their travel and
/// speed `st` and its heave spring from `hv`, three sub-steps of dt / 3:
/// each coilover's damping F (FUN_1426895a0), the heave's added to both,
/// v += (F / m_s - F / m_h) dt / 3, x += v dt / 3, the heave's travel and
/// speed then the mean of its two; returns the mean F of each coilover and
/// of the heave spring.
fn damp_step_mean(c: &Coilover, heave: Option<&Coilover>, mut st: [(f32, f32); 2], mut hv: (f32, f32), ms: f32, mh: f32, dt: f32) -> ([f32; 2], f32) {
    let h = dt / 3.0;
    let (mut sum, mut hsum) = ([0.0f32; 2], 0.0f32);
    for _ in 0..3 {
        let dh = heave.map_or(0.0, |hc| heave_force(hc, c, hv.0, hv.1).1);
        hsum += dh;
        for (i, s) in st.iter_mut().enumerate() {
            let d = c.force(s.0, s.1).1;
            sum[i] += d;
            let f = d + dh;
            s.1 += (f / ms - f / mh) * h;
            s.0 += s.1 * h;
        }
        hv = (0.5 * (st[0].0 + st[1].0), 0.5 * (st[0].1 + st[1].1));
    }
    ([sum[0] / 3.0, sum[1] / 3.0], hsum / 3.0)
}

/// EVOVIEW_DAMP_SUBSTEP_OLD=1: the damper as a rate at each substep's
/// speed, not the game's three-sub-step mean held over the step
/// EVOVIEW_SPRING_SUBSTEP_OLD=1: the spring and the bars each substep
/// the least stop depth that makes a contact (20261209 DAT_1434b15e4,
/// 20260907 the literal 0.0001)
pub const STOP_MIN: f32 = 9.999999747378752e-05;

/// EVOVIEW_TOE_LOG=t0,t1 (diagnostic): the per-substep hub log's window, s
fn toe_log() -> Option<(f32, f32)> {
    static V: std::sync::OnceLock<Option<(f32, f32)>> = std::sync::OnceLock::new();
    *V.get_or_init(|| {
        let v = crate::envc::var("EVOVIEW_TOE_LOG").ok()?;
        let mut it = v.split(',').map(|s| s.trim().parse::<f32>().ok());
        Some((it.next().flatten().unwrap_or(0.0), it.next().flatten().unwrap_or(f32::MAX)))
    })
}

fn spring_substep_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_SPRING_SUBSTEP_OLD").is_some())
}

fn damp_substep_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_DAMP_SUBSTEP_OLD").is_some())
}

/// EVOVIEW_RACK_GEOM=1: the front racks per radian from the rods (the
/// commanded road-wheel angle), not linearSteerRodRatio per degree
fn rack_geom() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_RACK_GEOM").is_some())
}

/// Where an engine idles by itself: the game's engine makes no power at or
/// under EngineData minimum (-0.05 x rpm, FUN_14262f160) and above it holds
/// its idle on the coast curve's positive part (the torque with no gas), so
/// it settles where that curve comes down through zero above `minimum`.
/// A spawn or reset starts it there (at `minimum` itself it would die on
/// the first step); with no positive coast above `minimum` (nothing holds
/// an idle) 1.1 x minimum. EVOVIEW_IDLE_HOLD_OLD=1: `minimum`, as before.
pub fn idle_start_rpm(p: &crate::carphys::Physics) -> f32 {
    if idle_hold_old() || start_old() || p.coast.is_empty() {
        return p.idle_rpm.max(500.0);
    }
    let idle = p.idle_rpm.max(0.0);
    let lim = p.limiter_rpm.max(3000.0);
    let mut r = idle + 10.0;
    let mut found = None;
    while r < lim {
        if rate_curve(&p.coast, r) <= 0.0 {
            found = Some(r);
            break;
        }
        r += 10.0;
    }
    match found {
        Some(r) if r > idle + 10.0 => r - 10.0,
        _ => p.idle_rpm.max(500.0) * 1.1,
    }
}

fn rate_curve(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        return 0.0;
    }
    if x <= c[0].0 {
        return c[0].1;
    }
    for w in c.windows(2) {
        if x <= w[1].0 {
            let t = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-6);
            return w[0].1 + (w[1].1 - w[0].1) * t;
        }
    }
    c[c.len() - 1].1
}

impl RigCar {
    /// `centres`: the four wheel centres in mesh space (0 FR, 1 FL, 2 RR,
    /// 3 RL; +X left, +Z forward); `cg_h`: CG height above the ground.
    /// The CG's height over the car's ground origin at rest.
    pub fn cg_height(&self) -> f32 {
        self.rest_h
    }

    pub fn new(p: &crate::carphys::Physics, centres: [Vec3; 4], cg_h: f32, max_steer: f32, front_share: f32, aero: [f32; 3]) -> RigCar {
        // The game's AWD solver: where the box output sits among the wheels.
        // A FourWD's (2) centre diff holds the plain mean of the two axles,
        // or, epicyclic (types 3 / 4, the only ones whose front_share the
        // loader FUN_1422e1160 reads), share x front + (1 - share) x rear;
        // an AWD (3) / AWDF (4) has it rigid with the rear / front pair.
        let awd_new = p.awd.is_some() && p.traction >= 2 && p.traction <= 4
            && crate::envc::var_os("EVOVIEW_NO_AWD").is_none() && crate::envc::var_os("EVOVIEW_AWD_OLD").is_none();
        let front_share = match (awd_new, p.traction, p.awd.as_ref()) {
            (true, 2, Some(a)) => a.epicyclic().map_or(0.5, |_| a.front_share),
            (true, 3, _) => 0.0,
            (true, 4, _) => 1.0,
            _ => front_share,
        };
        let mass = p.mass.max(400.0);
        let mesh_centres = centres;
        let centres = game_track_centres(p, centres);
        if p.ac1.is_none() {
            // (hubtrack's fleet table: the wheel meshes against the game's
            // design points)
            let mz = 0.5 * (mesh_centres[0].z + mesh_centres[1].z) - 0.5 * (mesh_centres[2].z + mesh_centres[3].z);
            println!("RIG hub track: mesh x FR FL RR RL {:.4} {:.4} {:.4} {:.4} z {:.4} {:.4} {:.4} {:.4} | rig x {:.4} {:.4} {:.4} {:.4} | data track {:.4} / {:.4} wheelbase {:.4} (mesh {:.4}) cg {:.4} | {:?} / {:?} rim {:.4} / {:.4}",
                mesh_centres[0].x, mesh_centres[1].x, mesh_centres[2].x, mesh_centres[3].x, mesh_centres[0].z, mesh_centres[1].z, mesh_centres[2].z, mesh_centres[3].z,
                centres[0].x, centres[1].x, centres[2].x, centres[3].x, p.track[0], p.track[1], p.wheelbase, mz, p.cg_front, p.geo[0].kind, p.geo[1].kind, p.geo[0].rim_offset, p.geo[1].rim_offset);
        }
        let zf = (centres[0].z + centres[1].z) * 0.5;
        let zr = (centres[2].z + centres[3].z) * 0.5;
        let wb = (zf - zr).abs().max(1.0);
        // the centre of mass at longitudinal_cg_location of the wheelbase,
        // as the data has it: the game hangs the hubs' design points from it
        // with no clamp (20260907 FUN_1424123d0: front z (1 - it) x
        // wheelbase, rear -it x wheelbase); the data's own
        // range check (carphys) keeps 0.2..0.8. EVOVIEW_CG_CLAMP_OLD=1:
        // clamped to 0.3..0.7, as before (moved the 935's and the 911 GT2
        // RS Clubsport's 0.285 37 mm back)
        let cgf = if cg_clamp_old() { p.cg_front.clamp(0.3, 0.7) } else { p.cg_front.clamp(0.2, 0.8) };
        // the CG height: the suspension's base_y is the wheel centre against
        // the CG (Kunos' BASEY), so h = tyre radius - base_y (M4 0.43 m,
        // F2004 0.27); the caller's guess only without the data
        let radius = [0, 1].map(|ax| p.tyres[ax].and_then(|t| t.sctm).map_or(0.33, |t| t.radius));
        // an AC1 car: its own (BASEY 0 front and rear is real data there -
        // the 312T's hubs sit level with its CG - not "no data")
        let cg_h = if let Some(x) = p.ac1.as_ref() {
            x.cg_h
        } else if p.base_y.iter().any(|b| *b != 0.0) {
            (0.5 * ((radius[0] - p.base_y[0]) + (radius[1] - p.base_y[1]))).clamp(0.15, 0.8)
        } else {
            cg_h
        };
        let cg_local = Vec3::new(0.0, cg_h, zr + wb * cgf);
        let bx = if p.body_box.min_element() > 0.1 { p.body_box } else { Vec3::new(1.9, 1.2, 4.5) };
        // The chassis is a solid box of body_box_sizes: the builder and the
        // once-a-second re-mass (20260907 0x14221e010 / FUN_14223b220,
        // 20261209 FUN_14245f610 / FUN_14247ebd0) set each chassis body with
        // RigidBodyODE vt+0x50 (20260907 FUN_14250f0e0, 20261209
        // FUN_1427cf590): dMassSetZero, dMassSetBoxTotal(mass, x, y, z)
        // (FUN_14252e180: m / 12 (y^2 + z^2, x^2 + z^2, x^2 + y^2)),
        // dBodySetMass - no scale on it, the sizes the data's (car+0x9120
        // as read by FUN_142228810). EVOVIEW_BOX_INERTIA_OLD=1: 0.8 of it,
        // evoview's old guess ("a solid box is too lazy in yaw").
        let kbox = if box_inertia_old() { 0.8 } else { 1.0 };
        // The fuel is its own body (20260907: built in FUN_14221e010 ->
        // car+0x370, placed at the chassis origin + GeneralCarData f4
        // tankPosition (car+0x91f0) and welded to the chassis with a fixed
        // joint (car+0x380); FUN_14223b220 / 20261209 FUN_14247ebd0 re-mass
        // it every second as a 0.5 m box of max(fuel L x kgPerLiter, 0.1)
        // kg). The chassis box carries totalMass less the hubs, no fuel. So
        // the fuel pulls the centre of mass toward the tank (M4 GT3 0.75 m
        // behind, MX-5 NA 1.0 m) and adds its offset to the inertia.
        // EVOVIEW_FUEL_TANK=0: the fuel inside the chassis box at its centre
        // of mass, as before.
        let m_fuel = if fuel_tank_on() && p.mass_dry > 0.0 { (p.mass - p.mass_dry).clamp(0.0, 0.5 * mass) } else { 0.0 };
        let mut inertia = Vec3::new(
            (mass - m_fuel) / 12.0 * (bx.y * bx.y + bx.z * bx.z) * kbox,
            (mass - m_fuel) / 12.0 * (bx.x * bx.x + bx.z * bx.z) * kbox,
            (mass - m_fuel) / 12.0 * (bx.x * bx.x + bx.y * bx.y) * kbox,
        );
        // the chassis box alone (the two chassis bodies' split, rigwish)
        let mut inertia_box = inertia;
        let mr_env: Option<f32> = crate::envc::var("EVOVIEW_RIG_MR").ok().and_then(|v| v.parse().ok());
        let mr = [0, 1].map(|ax| mr_env.unwrap_or_else(|| p.geo[ax].motion_ratio()));
        // On the explicit integrator a double wishbone coilover's spring
        // runs on the linkage's travel per hub travel (Geometry::
        // dw_coil_table, as the game's coilover step 20260907 FUN_1424362e0
        // measures it), not motion_ratio()'s first-order rate at the lower
        // ball joint (M4 GT3 / M2 CS Racing front 0.760 against 0.731 at
        // rest: an 8 % stiffer wheel rate; 992 GT3 RS 0.668 against 0.637,
        // 10 %). The rods rig moves its own links. EVOVIEW_DWCOIL_MR_OLD=1:
        // motion_ratio() as before
        let on_rods = crate::rigwish::Links::enabled() && crate::rigwish::Links::layouts_ok([&p.geo[0], &p.geo[1]]);
        let spring_tab = [0, 1].map(|ax| {
            // (on the rods the strut's and new multilink's coilover is
            // measured on its own line: rigwish Spring::Hub / Arm)
            p.geo[ax].spring.clone().filter(|_| !on_rods)
                .or_else(|| if on_rods || dwcoil_mr_old() || p.ac1.is_some() { None } else { p.geo[ax].dw_coil_table() })
                .filter(|_| mr_env.is_none())
        });
        // (spring compression, its rate against the wheel) at wheel travel x
        let comp = |ax: usize, x: f32| spring_tab[ax].as_deref().map_or((x * mr[ax], mr[ax]), |t| crate::suspkin::comp_at(t, x));
        let tyre = [p.tyres[0].and_then(|t| t.sctm), p.tyres[1].and_then(|t| t.sctm)];
        // The game's hub body weighs BasicSuspensionData hubMass (20 kg when
        // the data has none) times a share by type (the suspensions' builds,
        // 20260907): double wishbone FUN_14240fae0 and new multilink
        // FUN_142432b10 all of it; strut FUN_142419fd0 and strut multilink
        // FUN_142421550 0.8, the other 0.2 a strut body slid along the hub
        // and balled to the chassis (FUN_14241af50: joints at susp+0x318 /
        // +0x320), so the chassis carries it; axle FUN_142428b90 0.75 (its
        // 0.25 body is left out here). The chassis weighs the car's
        // totalMass less the hub bodies (FUN_14221f460: car+0x4a0 - sum of
        // susp vt+0x98, the hub body's mass, + car+0x9218, set on the
        // chassis every second by FUN_14223b220). The tyre's TyresData mass
        // is no body's - only the carcass flex uses it.
        // EVOVIEW_RIDE_HUB_OLD=1 (or EVOVIEW_RIDE_OLD=1): as before, tyre +
        // hubMass (25 kg without data) on the hub, the body the rest - the
        // springs carried the tyres' weight less
        //
        // The trailing arm (ctor 0x142428b90) splits hubMass 0.75 on the hub,
        // 0.25 on its arm body (which the chassis carries: the chassis loses
        // only the hub's, vt+0x98 0x14242afa0); the axle's two wheels share
        // ONE body of AxleSuspensionData f5 hubMass (box track x 0.2 x 0.5,
        // ctor 0x142425e50), half of it per side (vt+0x98 0x142428210);
        // BasicSuspensionData's hubMass is not read for it.
        // EVOVIEW_REAR_LAYOUT_OLD=1: as before (the axle 0.75 x hubMass,
        // the trailing arm all of it on the hub)
        // (AC1's suspensions share their HUB_MASS out the same way, and its
        // chassis box and fuel tank are the same bodies: acs.exe
        // Car::calcBodyMass, updateBodyMass, SuspensionStrut's 0.8 / 0.2)
        let hub_old = hub_mass_old();
        let layout_old = crate::carphys::rear_layout_old();
        let hub_share = |ax: usize| match p.geo[ax].kind {
            crate::carphys::SuspKind::Strut => 0.8,
            crate::carphys::SuspKind::Axle if layout_old => 0.75,
            crate::carphys::SuspKind::TrailingArm if !layout_old => 0.75,
            _ => 1.0,
        };
        let axle_mass = |ax: usize| match p.geo[ax].layout.as_deref() {
            Some(crate::carphys::Layout::Axle { mass, .. }) if *mass > 0.0 => Some(*mass),
            _ => None,
        };
        let hub_data = |ax: usize| if p.geo[ax].hub_mass > 0.0 { p.geo[ax].hub_mass } else if hub_old { 25.0 } else { 20.0 };
        let m_unsprung = [0, 1].map(|ax| if hub_old { axle_mass(ax).map_or(hub_data(ax), |m| 0.5 * m) + tyre[ax].map_or(12.0, |t| t.mass) } else { axle_mass(ax).map_or(hub_data(ax) * hub_share(ax), |m| 0.5 * m) });
        // the strut bodies and the trailing arms hang on the chassis
        let m_strut: f32 = if hub_old { 0.0 } else { [0, 1].iter().map(|&ax| match p.geo[ax].kind {
            crate::carphys::SuspKind::Strut => 2.0 * 0.2 * hub_data(ax),
            crate::carphys::SuspKind::TrailingArm if !layout_old => 2.0 * 0.25 * hub_data(ax),
            _ => 0.0,
        }).sum() };
        let camber = [0, 1].map(|ax| p.align[ax].map_or(p.geo[ax].static_camber, |a| a.0).to_radians());
        let toe = [0, 1].map(|ax| p.align[ax].map_or(0.0, |a| a.1).to_radians());
        let coil = p.coilover;
        // the heave springs: the game builds them only when all four
        // suspensions are double wishbones (FUN_142229670, Dec FUN_14246b720:
        // "IGNORING HEAVE SPRING BECAUSE SUSPENSION {} IS NOT DOUBLE
        // WISHBONE", a cast to the plain Suspension class); the front entry's
        // flag gates both axles (FUN_142418da0 reads heave+8 of the front)
        let dw = p.geo.iter().all(|g| g.kind == crate::carphys::SuspKind::DoubleWishbone && g.coil.is_none());
        let heave = if crate::envc::var_os("EVOVIEW_NO_HEAVE").is_none() && dw && p.heave[0].is_some() {
            p.heave
        } else {
            [None; 2]
        };
        if p.heave[0].is_some() && heave[0].is_none() && crate::envc::var_os("EVOVIEW_NO_HEAVE").is_none() {
            println!("RIG heave springs ignored: the suspensions are not all double wishbones");
        }
        let flexbar = [0, 1].map(|ax| FlexBar::new(p.flexbar[ax], &p.geo[ax]).filter(|_| crate::envc::var_os("EVOVIEW_NO_FLEXBAR").is_none() && p.ac1.is_none()));
        // the data's mass is the whole car: the body carries it less the hubs
        // The box's mass is the chassis bodies' (FUN_142460d60: totalMass
        // less the hub bodies), not the whole car's: the hubs are bodies
        // of their own (EVOVIEW_BOX_INERTIA_OLD=1: the whole car less the
        // fuel, as before)
        if !box_inertia_old() && !hub_old {
            let m_ch = mass - m_fuel - 2.0 * (m_unsprung[0] + m_unsprung[1]);
            inertia = Vec3::new(m_ch / 12.0 * (bx.y * bx.y + bx.z * bx.z), m_ch / 12.0 * (bx.x * bx.x + bx.z * bx.z), m_ch / 12.0 * (bx.x * bx.x + bx.y * bx.y));
            inertia_box = inertia;
        }
        let mass = mass - 2.0 * (m_unsprung[0] + m_unsprung[1]) + m_strut;
        // Where the chassis carries the strut bodies and the trailing arms.
        // The game's are bodies at the corners: the strut body (0.2 hubMass)
        // slides on the hub between its points (20260907 FUN_14241af50),
        // the trailing arm (0.25) hangs on the body at the wheel
        // (FUN_142428b90). Only the explicit
        // integrator folds them into the chassis (the rods make the arms
        // bodies of their own, and a car with a strut is never on the rods),
        // so its centre of mass moves toward the corners by their share: a
        // shift like the tank's, with the parallel axes on the inertia.
        // EVOVIEW_STRUT_MASS_CG=1: at the chassis' centre of mass, as before
        // (the 935's and the 964's fronts 1 % of the weight light)
        // (a strut car on the rods - EVOVIEW_RODS_ALL - has its strut
        // bodies as ODE bodies of their own)
        let explicit = !crate::rigwish::Links::enabled() || (p.geo.iter().any(|g| g.kind == crate::carphys::SuspKind::Strut) && !on_rods);
        // (the corner bodies' first and second moments about the chassis
        // origin, for the tank's re-mass: FuelTank)
        let (mut s1, mut s2, mut s2m) = (Vec3::ZERO, Vec3::ZERO, Mat3::ZERO);
        let corner_shift = if explicit && !hub_old && m_strut > 0.0 && !strut_mass_cg_old() {
            let extra = [0, 1].map(|ax| match p.geo[ax].kind {
                crate::carphys::SuspKind::Strut => 0.2 * hub_data(ax),
                crate::carphys::SuspKind::TrailingArm if !layout_old => 0.25 * hub_data(ax),
                _ => 0.0,
            });
            let mut sum = Vec3::ZERO;
            for k in 0..4 {
                let ax = k / 2;
                let hub = Vec3::new(centres[k].x - cg_local.x, p.base_y[ax], centres[k].z - cg_local.z);
                // the strut body 0.1 m below its top mount, turned along
                // the strut (strut_body); the trailing arm at the wheel
                // with its own box (0.2, 0.6, 0.6: the ctor's, FUN_142428b90)
                let slider = match p.geo[ax].kin.as_deref() {
                    Some(crate::suspkin::Def::Rods(l)) => l.slider,
                    _ => None,
                };
                let (d, own) = match (p.geo[ax].kind, slider) {
                    _ if strut_body_at_hub() || extra[ax] == 0.0 => (hub, Mat3::ZERO),
                    (crate::carphys::SuspKind::Strut, Some(sl)) => strut_body(extra[ax], hub, sl),
                    (crate::carphys::SuspKind::Strut, None) => (hub, Mat3::ZERO),
                    _ => (hub, box_tensor(extra[ax], Vec3::new(0.2, 0.6, 0.6))),
                };
                let own_d = Vec3::new(own.x_axis.x, own.y_axis.y, own.z_axis.z);
                sum += d * extra[ax];
                inertia += extra[ax] * Vec3::new(d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y) + own_d;
                s2 += extra[ax] * Vec3::new(d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y) + own_d;
                s2m += pa_tensor(extra[ax], d) + own;
            }
            s1 = sum;
            let sh = sum / mass;
            inertia -= mass * Vec3::new(sh.y * sh.y + sh.z * sh.z, sh.x * sh.x + sh.z * sh.z, sh.x * sh.x + sh.y * sh.y);
            sh
        } else {
            Vec3::ZERO
        };
        // the tank welded on: the chassis + fuel's centre of mass moves
        // m_fuel / mass of the way to it; each body's own box about its
        // centre plus the offsets (the parallel axes; the y-z product of
        // inertia is left out, evoview's chassis takes principal moments)
        let tank_shift = if m_fuel > 0.0 { p.tank * (m_fuel / mass) } else { Vec3::ZERO };
        if m_fuel > 0.0 {
            let d = p.tank;
            let mu = (mass - m_fuel) * m_fuel / mass;
            inertia += Vec3::splat(m_fuel / 24.0) + mu * Vec3::new(d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y);
        }
        // the tank re-massed once a second (FuelTank): the same body at
        // load, its inertia from the one composite formula (the old sum
        // above leaves out the corner bodies' and tank's cross term)
        let tank_live = fuel_tank_on() && !fuel_tank_old() && p.mass_dry > 0.0 && !crate::rigode::OdeRig::enabled();
        let mut fuel_tank = tank_live.then(|| FuelTank { origin: Vec3::ZERO, tank: p.tank, m_rest: mass - m_fuel, s1, s2, i_box: inertia_box, kg: m_fuel, timer: 0.0, s2m, hubs: [(0.0, Vec3::ZERO, Mat3::ZERO); 4] });
        if let Some(ft) = fuel_tank.as_ref() {
            inertia = ft.composite(m_fuel).1;
        }
        // the front's share of the sprung weight with the tank (and the
        // corner bodies) in
        let cgf_w = (cgf + (tank_shift.z + corner_shift.z) / wb).clamp(0.2, 0.8);
        // static compression: spring force = the corner's sprung weight
        let mut x_static = [0.0; 4];
        // EVOVIEW_RODS_START=table: on the rods the guess takes the
        // linkage's own spring table (the strut's / multilink's line, the
        // wishbone coilover's) where there is one, not motion_ratio()
        let tab_xs = [0, 1].map(|ax| {
            (on_rods && rods_start() == RodsStart::Table && mr_env.is_none())
                .then(|| p.geo[ax].spring.clone().or_else(|| p.geo[ax].dw_coil_table()))
                .flatten()
        });
        let comp_xs = |ax: usize, x: f32| tab_xs[ax].as_deref().map_or_else(|| comp(ax, x), |t| crate::suspkin::comp_at(t, x));
        for k in 0..4 {
            let ax = k / 2;
            let share = if ax == 0 { cgf_w } else { 1.0 - cgf_w };
            let load = mass * share * 0.5 * G;
            let (mut lo, mut hi) = (-0.3f32, 0.5f32);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                let (c, m) = comp_xs(ax, mid);
                let extra = heave[ax].map_or(0.0, |h| heave_force(&h, &coil[ax], mid, 0.0).0)
                    + flexbar[ax].map_or(0.0, |f| f.force(mid, mid));
                if coil[ax].force(c, 0.0).0 * m + extra < load {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            x_static[k] = 0.5 * (lo + hi);
            // (an AC1 car its springs cannot carry stands on its solid stops)
            if p.ac1.is_some() && coil[ax].stop_up.length == 0.0 {
                x_static[k] = x_static[k].min(coil[ax].stop_up.range);
            }
        }
        // Where the car stands. The game hangs each hub's design point from
        // the centre of mass at (+-track / 2, base_y, the wheelbase's split)
        // (FUN_1424123d0 / FUN_14242b210, susp+0x420) and counts the
        // coilover's travel from its length there (FUN_142410eb0 /
        // FUN_142433870, susp+0x590), with the collar inside the spring
        // (FUN_1423f7540) - so the collars set the ride height, and the car
        // rests x_static off the design points (296 GT3: 47 / 89 mm of
        // droop), nose up or down as the two axles differ. The wheels' mesh
        // centres are not that: the mesh hangs on the body by bodyMeshOffset.
        if heave.iter().any(|h| h.is_some()) || flexbar.iter().any(|f| f.is_some()) {
            println!("RIG heave springs {:?} N/m, flex bars {:?}; at rest per hub: heave {:?} N, flex bar {:?} N, travel {:?} m",
                heave.map(|h| h.map(|h| h.k)), flexbar.map(|f| f.map(|f| (f.k, f.a, f.lever))),
                [0, 1].map(|ax| heave[ax].map(|h| heave_force(&h, &coil[ax], x_static[ax * 2], 0.0).0)),
                [0, 1].map(|ax| flexbar[ax].map(|f| f.force(x_static[ax * 2], x_static[ax * 2]))), [x_static[0], x_static[2]]);
        }
        let design = crate::carphys::design_ride() && p.ac1.is_none() && p.base_y.iter().any(|b| *b != 0.0);
        let (mut centres, mut cg_local, mut x_ref) = (centres, cg_local, x_static);
        let (mut rest_h, mut rest_pitch, mut mesh_pitch) = (cg_h, 0.0, 0.0);
        if design {
            // the centre of mass over each axle's ground: the loaded radius,
            // the hub's design height, the spring's travel
            let h = [0, 1].map(|ax| {
                let share = if ax == 0 { cgf_w } else { 1.0 - cgf_w };
                let load = (mass * share * 0.5 + m_unsprung[ax]) * G;
                radius[ax] - load / tyre[ax].map_or(250_000.0, |t| t.rate).max(50_000.0) - p.base_y[ax] - x_static[ax * 2]
            });
            rest_h = (h[1] + (h[0] - h[1]) * cgf).clamp(0.1, 1.2);
            rest_pitch = -((h[0] - h[1]) / wb).atan();
            if let Some((pos, pitch)) = p.mesh_offset.filter(|m| m.0.y < -0.05) {
                cg_local.y = -pos.y;
                mesh_pitch = pitch;
            } else {
                cg_local.y = rest_h;
            }
            for k in 0..4 {
                centres[k].y = cg_local.y + p.base_y[k / 2];
            }
            x_ref = [0.0; 4];
        }
        // an AC1 car: its anchors ARE the design points (the hub reference
        // points at CG height + BASEY, AC1 Suspension::loadINI) and its springs
        // count travel from there (Suspension::step: dy from the reference
        // point + ROD_LENGTH), so the car settles x_static off them - the GT3
        // cars 40-74 mm down, the 312T 16-27 mm up. Hung at rest on them
        // (x_ref = x_static) every AC1 car rode at its design height: GT3s 4-7
        // cm high, the 312T low and with the wrong rake.
        // EVOVIEW_AC1_REST_ANCHORS=1: as before.
        if p.ac1.is_some() && crate::envc::var("EVOVIEW_AC1_REST_ANCHORS").map_or(true, |v| v != "1") {
            x_ref = [0.0; 4];
            // set down as it rests: each axle's hubs, x_static off the
            // anchors, on their loaded radius. At its design height a car
            // whose springs hold it high started with its wheels in the
            // ground (the Proto Mach 4's 88 mm: thrown 2 m up), a low one
            // dropped onto them
            let up = [0, 1].map(|ax| {
                let share = if ax == 0 { cgf_w } else { 1.0 - cgf_w };
                let load = (mass * share * 0.5 + m_unsprung[ax]) * G;
                radius[ax] - load / tyre[ax].map_or(250_000.0, |t| t.rate).max(50_000.0) - centres[ax * 2].y - x_static[ax * 2]
            });
            if up.iter().all(|u| u.abs() < 0.5) {
                rest_h += up[1] + (up[0] - up[1]) * cgf;
                rest_pitch = -((up[0] - up[1]) / wb).atan();
            }
        }
        // the design points hang from the chassis origin; the body's centre
        // of mass is the chassis + tank one
        let origin_local = cg_local;
        if let Some(ft) = fuel_tank.as_mut() {
            ft.origin = origin_local;
        }
        cg_local += tank_shift + corner_shift;
        rest_h += tank_shift.y + corner_shift.y;
        if corner_shift != Vec3::ZERO {
            println!("RIG corner bodies: strut / trailing arm mass at the corners -> centre of mass moved {corner_shift:?} m");
        }
        // the game's chassis body origin (its own centre of mass, without
        // the fuel body or the corner bodies) from this body's centre of mass
        let mut origin_off = if chassis_origin_old() { Vec3::ZERO } else { -(tank_shift + corner_shift) };
        if m_fuel > 0.0 {
            println!("RIG fuel tank: {m_fuel:.1} kg at {:?} -> centre of mass moved {:?} m, inertia {inertia:?}", p.tank, tank_shift);
        }
        if crate::envc::is_set!("EVOVIEW_RIG_DBG") {
            let kw: Vec<String> = (10..=80).step_by(5).map(|r| {
                let rpm = r as f32 * 100.0;
                format!("{rpm:.0}:{:.0}Nm/{:.0}kW", p.engine_torque(rpm, 1.0).unwrap_or(0.0), p.engine_torque(rpm, 1.0).unwrap_or(0.0) * rpm * 0.10472e-3)
            }).collect();
            eprintln!("RIGCOIL front {:?} rear {:?} diff {:?}", p.coil[0], p.coil[1], p.diff);
            eprintln!("RIGENGINE peak {:?} limiter {} power_mult {} gears {:?} final {} curve {}", p.peak_torque(), p.limiter_rpm, p.power_mult, p.gears, p.final_drive, kw.join(" "));
            eprintln!("RIGGEO front low {:?} up {:?} strut {:?} kingpin {:?} | rear low {:?}", p.geo[0].low, p.geo[0].up, p.geo[0].strut_top, p.geo[0].kingpin(), p.geo[1].low);
            eprintln!("RIGINFO toe_gain {:?} deg/10cm camber_gain {:?} deg/10cm base_y {:?} radius {:?} camber {camber:?} unsprung {m_unsprung:?} mass {mass:.0} cgf {cgf:.3} cg_h {cg_h:.2} inertia {inertia:?} arb {:?} mr {mr:?} geo {:?} x_static {x_static:?} anchors {centres:?}", [p.geo[0].toe_gain().to_degrees() * 0.1, p.geo[1].toe_gain().to_degrees() * 0.1], [p.geo[0].camber_gain().to_degrees() * 0.1, p.geo[1].camber_gain().to_degrees() * 0.1], p.base_y, [tyre[0].map(|t| t.radius), tyre[1].map(|t| t.radius)], [p.coil[0].arb, p.coil[1].arb], [(p.geo[0].kind, p.geo[0].coil.is_some(), p.geo[0].low.is_some()), (p.geo[1].kind, p.geo[1].coil.is_some(), p.geo[1].low.is_some())]);
        }
        let gears = if p.gears.is_empty() { vec![3.2, 2.1, 1.5, 1.2, 1.0, 0.85] } else { p.gears.clone() };
        let mut links = crate::rigwish::Links::enabled()
            .then(|| {
                // with the live tank the fuel is a welded body of its own
                // and the main body sits at the chassis origin
                let l = match fuel_tank {
                    Some(_) => crate::rigwish::Links::new(mass, inertia, m_unsprung, [&p.geo[0], &p.geo[1]], &centres, origin_local + corner_shift, x_ref, mr, radius, p.chassis_torsion, -corner_shift, m_fuel, inertia_box, Some(p.tank)),
                    None => crate::rigwish::Links::new(mass, inertia, m_unsprung, [&p.geo[0], &p.geo[1]], &centres, cg_local, x_ref, mr, radius, p.chassis_torsion, -(tank_shift + corner_shift), m_fuel, inertia_box, None),
                };
                if l.is_none() {
                    println!("RIG links: not double wishbones front and rear ({:?} / {:?}, rear points {}): the explicit integrator", p.geo[0].kind, p.geo[1].kind, match p.geo[1].layout.as_deref() {
                        Some(crate::carphys::Layout::MultiLink(r)) => format!("{} rods", r.len()),
                        Some(crate::carphys::Layout::Axle { links, .. }) => format!("{} axle rods", links.len()),
                        Some(crate::carphys::Layout::Trailing { .. }) => "trailing arm".into(),
                        None => "none".into(),
                    });
                }
                l.map(Box::new)
            })
            .flatten();
        // on the rods from the design points the hub takes what the game
        // gives it there - static_camber, and toe_out_linear on the tie
        // rod (FUN_142231810 -> susp+0x98 / +0xa0, FUN_142413050) - and
        // the linkage brings them to the setup's camber and toe at ride
        // height. (Without the rods: the setup's own, at rest, with the
        // geometry's first-order gains about it.)
        let links_none = links.is_none();
        // on the rods with the live tank the rig's body is the main chassis
        // body: its centre is the chassis origin (the fuel body carries the
        // tank's mass and place)
        if !links_none && fuel_tank.is_some() {
            cg_local -= tank_shift;
            rest_h -= tank_shift.y;
            origin_off = if chassis_origin_old() { Vec3::ZERO } else { -corner_shift };
        }
        // Off the rods the one body turns with the whole tensor: the chassis
        // box, the corner bodies and the tank with their products of
        // inertia (FuelTank::tensor), and the hubs it carries across its up
        // (hub_tensor): the game's hub bodies at the design points with
        // their own boxes (0.2, 0.6, 0.6), the axle one body of
        // AxleSuspensionData hubMass at the axle's middle, a box of (track,
        // 0.2, 0.5) (20260907 FUN_142425930: setMassBox(hubMass, 2 x half
        // track, 0.2, 0.5)). On the rods the hubs are bodies of their own
        // and the rig's tensor stays the principal moments (the ODE bodies
        // carry the rest).
        let hubs: [(f32, Vec3, Mat3); 4] = if links_none && !hub_old {
            let at = |k: usize| Vec3::new(centres[k].x - origin_local.x, p.base_y[k / 2], centres[k].z - origin_local.z);
            let axle = matches!(p.geo[1].layout.as_deref(), Some(crate::carphys::Layout::Axle { .. })) && !layout_old;
            std::array::from_fn(|k| {
                let m = m_unsprung[k / 2];
                match k {
                    2 if axle => {
                        let track = (centres[2].x - centres[3].x).abs();
                        (2.0 * m, 0.5 * (at(2) + at(3)), box_tensor(2.0 * m, Vec3::new(track, 0.2, 0.5)))
                    }
                    3 if axle => (0.0, at(3), Mat3::ZERO),
                    _ => (m, at(k), box_tensor(m, Vec3::new(0.2, 0.6, 0.6))),
                }
            })
        } else {
            [(0.0, Vec3::ZERO, Mat3::ZERO); 4]
        };
        if let Some(ft) = fuel_tank.as_mut().filter(|_| links_none) {
            ft.hubs = hubs;
        }
        let i_full = match fuel_tank.as_ref() {
            _ if !links_none => Mat3::from_diagonal(inertia),
            Some(ft) => ft.tensor(m_fuel).1,
            None => Mat3::from_diagonal(inertia) + hub_tensor(&hubs, tank_shift + corner_shift),
        };
        if links_none {
            inertia = Vec3::new(i_full.x_axis.x, i_full.y_axis.y, i_full.z_axis.z);
        }
        // off the rods: the chassis' twist (ExplTwist) - the main body's
        // share from the design points' z against the chassis origin, the
        // second body's roll inertia (1 - share) of the chassis box plus
        // the rear corner bodies (struts 0.2, trailing arms 0.25 hubMass)
        // about the hinge axis; the main one the rest (fuel in)
        let twist = (links_none && p.ac1.is_none() && p.chassis_torsion.0 > 0.0 && expl_torsion_on() && crate::envc::var("EVOVIEW_RIG_ODE").map_or(true, |v| v != "1")).then(|| {
            let h = -(tank_shift + corner_shift);
            let o = cg_local + h;
            let (zf, zr) = ((centres[0] - o).z, (centres[2] - o).z);
            let rr = -zr / zf;
            let share = if rr.is_finite() && rr > 0.0 { rr / (rr + 1.0) } else { 0.5 };
            let corner = match p.geo[1].kind {
                crate::carphys::SuspKind::Strut if !hub_old => 0.2 * hub_data(1),
                crate::carphys::SuspKind::TrailingArm if !hub_old && !layout_old => 0.25 * hub_data(1),
                _ => 0.0,
            };
            let i_r = (1.0 - share) * inertia_box.z + (2..4).map(|k| {
                let d = Vec3::new(centres[k].x - o.x, p.base_y[1] + cg_local.y - o.y, 0.0);
                corner * (d.x * d.x + d.y * d.y)
            }).sum::<f32>();
            let i_f = (inertia.z - i_r).max(0.1 * inertia.z);
            ExplTwist { k: p.chassis_torsion.0, c: p.chassis_torsion.1, share, i_f, i_r, h, phi: 0.0, rate: 0.0 }
        });
        let (kin, kin_toe_x, kin_rack, kin_camber) = kin_tables(p, &centres, cg_local, [0, 1, 2, 3].map(|k| x_static[k] - x_ref[k]), links_none && design);
        let (camber, toe) = match links.as_mut().filter(|_| design || p.ac1.is_some()) {
            Some(l) => {
                // EVOVIEW_TOE_LIN_ADD="front,rear" (m, diagnostic): added to
                // each axle's toe_out_linear on the rods
                let add: Vec<f32> = crate::envc::var("EVOVIEW_TOE_LIN_ADD").ok().map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect()).unwrap_or_default();
                // each wheel its own toe_out_linear (the game's setup apply
                // writes susp+0xa0 per suspension; EVOVIEW_ALIGN_PER_WHEEL=0:
                // the axle's left wheel's, as before)
                l.set_toe_linear([0usize, 1, 2, 3].map(|k| p.align_wheel[k].or(p.align_design[k / 2]).map_or(p.geo[k / 2].toe_out_linear, |a| a.1) + add.get(k / 2).copied().unwrap_or(0.0)));
                ([0, 1].map(|ax| p.align_design[ax].map_or(p.geo[ax].static_camber, |a| a.0).to_radians()), [0.0; 2])
            }
            None => (camber, toe),
        };
        if let Some(l) = links.as_mut().filter(|_| p.ac1.is_some()) {
            l.set_rest([&p.geo[0], &p.geo[1]], [0, 1, 2, 3].map(|k| x_static[k] - x_ref[k]));
        }
        let on_rods = links.is_some() && design;
        let camber_w = [0usize, 1, 2, 3].map(|k| match p.align_wheel[k] {
            Some(a) if on_rods => a.0.to_radians(),
            _ => camber[k / 2],
        });
        RigCar {
            cg: Vec3::ZERO,
            q: Quat::IDENTITY,
            v: Vec3::ZERO,
            w: Vec3::ZERO,
            c: [Corner { grip: 1.0, ..Default::default() }; 4],
            steer: 0.0,
            thr: 0.0,
            brk: 0.0,
            hb: 0.0,
            gear: 1,
            rpm: idle_start_rpm(p),
            torque: 0.0,
            limiter_hit: false,
            mz_front: 0.0,
            mz_sum: 0.0,
            mz_n: 0,
            engine_w: idle_start_rpm(p) * std::f32::consts::TAU / 60.0,
            running: true,
            crank: 0.0,
            stalled_for: 0.0,
            ign_on: true,
            ign_timer: -1.0,
            st_state: 0,
            st_crank: false,
            st_off: false,
            st_hold: 0.0,
            clutch_e: 1.0,
            clutch_locked: false,
            shift: None,
            shift_from: 1,
            auto_up_t: -10.0,
            shift_len: 0.0,
            cut_left: 0.0,
            blip_t: None,
            blip_old: env_on("EVOVIEW_BLIP_OLD"),
            bot_now: false,
            bot_blip: crate::envc::var("EVOVIEW_BOT_BLIP").map_or(true, |v| v != "0"),
            dsp_w: [0.0; 4],
            dsp_dw: [0.0; 4],
            dsp_old: env_on("EVOVIEW_DSP_OLD"),
            clutch_in: 1.0,
            auto_box: false,
            water_flow: true,
            auto_now: false,
            pad_assist: crate::padassist::Assist::new(crate::padassist::Params::from_env()),
            manual: crate::envc::var_os("EVOVIEW_MANUAL").is_some(),
            h_prev: None,
            missed: false,
            gb: p.gearbox.clone(),
            cl: p.clutch.clone(),
            ac_value: 0.0,
            ac_prof: None,
            pedal_mapped: false,
            assists: Assists::read(),
            acc_prev: Vec3::ZERO,
            t: 0.0,
            next_log: 0.0,
            mass,
            inertia,
            i_full,
            anchor: centres,
            cg_local,
            origin_off,
            x_static,
            x_ref,
            design,
            rest_h,
            rest_pitch,
            mesh_pitch,
            draw_dx: if wheel_draw_physics() { [0.0; 4] } else { [0, 1, 2, 3].map(|k| mesh_centres[k].x - centres[k].x) },
            coil,
            // (their travel counts from the design points: an AC1 car's always does)
            heave: if design || p.ac1.is_some() { heave } else { [None; 2] },
            flexbar,
            twist,
            // EVOVIEW_RIG_ARB_SCALE="front,rear": diagnostic multipliers
            arb: {
                let s: Vec<f32> = crate::envc::var("EVOVIEW_RIG_ARB_SCALE").ok().map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect()).unwrap_or_default();
                [p.coil[0].arb * s.first().copied().unwrap_or(1.0), p.coil[1].arb * s.get(1).copied().unwrap_or(1.0)]
            },
            mr,
            adamp: p.active_dampers.filter(|_| crate::envc::var_os("EVOVIEW_NO_ACTIVE_DAMPER").is_none()),
            adamp_f: [0.0; 4],
            adamp_pk: [0.0; 4],
            dbg_stop: [0.0; 4],
            spring_tab,
            toe_ref: None,
            toe_hit: false,
            tyre,
            therm_data: p.thermal.clone(),
            // EVOVIEW_NO_TYRE_T=1: no thermal model (grip as at temperature)
            therm: [0, 1, 2, 3].map(|k| p.thermal[k / 2].as_ref().filter(|_| crate::envc::var_os("EVOVIEW_NO_TYRE_T").is_none()).map(|d| {
                // the tyre init (FUN_142620920) starts them at the air, then
                // setCompound (FUN_142622250) at the blanket's (`start_t`)
                let air = env_t("EVOVIEW_AIR_T", if crate::envc::var_os("EVOVIEW_ENV_T_OLD").is_some() { 25.0 } else { 26.0 });
                let t0 = crate::envc::var("EVOVIEW_TYRE_T0").ok().and_then(|v| v.parse().ok())
                    .unwrap_or(d.start_t(air));
                let mut t = crate::tyretherm::Tyre::new(d, t0, air);
                // the setup's pressure, else the compound's reference
                // (EVOVIEW_SETUP_PRESSURE=0: the reference only)
                if let Some(psi) = p.pressure[k / 2].filter(|_| crate::envc::var("EVOVIEW_SETUP_PRESSURE").map_or(true, |v| v != "0")) {
                    t.set_pressure(psi);
                }
                // EVOVIEW_TYRE_BLOWN=k: start with wheel k (0 FR 1 FL 2 RR 3 RL) blown
                t.blown = crate::envc::var("EVOVIEW_TYRE_BLOWN").ok().and_then(|v| v.parse::<usize>().ok()) == Some(k);
                t
            })),
            // the PhysicsEngine ctor's defaults (20261209 FUN_1424f4eb0):
            // ambient +0x3c0 = 26 C, road +0x3c8 = 30 C (20260907 0x142294130:
            // 26 / 32); EVOVIEW_ENV_T_OLD=1: evoview's old 25 C, road = air + 8
            air_t: env_t("EVOVIEW_AIR_T", if crate::envc::var_os("EVOVIEW_ENV_T_OLD").is_some() { 25.0 } else { 26.0 }),
            env_old: crate::envc::var_os("EVOVIEW_ENV_T_OLD").is_some(),
            road_t: env_t("EVOVIEW_ROAD_T", f32::NAN),
            // EVOVIEW_TYRE_T_MODEL=1: the falloff runs on the thermal model's
            // tread temperature (the game's p[14]). Safe for slicks now (their
            // muTSensitivity is 0 in the game - no temperature effect); road
            // tyres (0.025 / 70 C) lose sliding grip when cold, and the MX-5
            // NA on a pad-cool set spins at the limit with it. Off until it
            // is judged on the wheel.
            therm_model: crate::envc::var("EVOVIEW_TYRE_T_MODEL").map_or(false, |v| v != "0"),
            sctm_grip_out: crate::envc::var_os("EVOVIEW_SCTM_GRIP_OUT").is_some(),
            tyre_speed3d: crate::envc::var_os("EVOVIEW_TYRE_SPEED3D").is_some(),
            low_hold: crate::envc::var("EVOVIEW_TYRE_LOWSPEED_OLD").map_or(true, |v| v == "0"),
            tyre_mz: crate::envc::var("EVOVIEW_TYRE_MZ").map_or(true, |v| v != "0"),
            no_rr: crate::envc::var_os("EVOVIEW_NO_RR").is_some(),
            relax: crate::envc::var_os("EVOVIEW_NO_RELAX").is_none(),
            rate_speed: crate::envc::var_os("EVOVIEW_NO_RATE_SPEED").is_none(),
            camber_k: crate::envc::var_os("EVOVIEW_NO_CAMBER_K").is_none(),
            damp_mode: crate::envc::var_os("EVOVIEW_NO_TYRE_DAMP_MODE").is_none(),
            flex: if crate::envc::var_os("EVOVIEW_NO_TYRE_FLEX").is_some() { 0 } else if crate::envc::var("EVOVIEW_TYRE_FLEX").is_ok_and(|v| v == "dyn") { 2 } else { 1 },
            last_wall_log: -1.0,
            ev: crate::collide::Events::from_env(),
            surf_stat: crate::envc::var_os("EVOVIEW_SURF_STATS").map(|_| Default::default()),
            old_contact: crate::envc::var("EVOVIEW_TYRE_CONTACT").as_deref() == Ok("old"),
            probes: crate::envc::var_os("EVOVIEW_NO_TYRE_PROBES").is_none() && crate::envc::var("EVOVIEW_TYRE_CONTACT").as_deref() != Ok("old"),
            probe_cb: crate::envc::var("EVOVIEW_PROBE_HUB_CAMBER").as_deref() != Ok("old"),
            probes_old: crate::envc::var_os("EVOVIEW_PROBES_OLD").is_some(),
            surface: crate::envc::var_os("EVOVIEW_SURFACE_OLD").is_none(),
            flex_depth: crate::envc::var_os("EVOVIEW_NO_FLEX_DEPTH").is_none(),
            last_tc_log: -1.0,
            tc_yaw_prev: 0.0,
            oversteer: 0.0,
            vib_phase: 0.0,
            vib_gain: env_t("EVOVIEW_FLATSPOT_FFB", 0.05),
            m_unsprung,
            hub_ride: crate::envc::var("EVOVIEW_RIG_HUBRIDE").map_or(true, |v| v != "0"),
            drive_eff: env_t("EVOVIEW_RIG_DRIVE_EFF", 1.0),
            camber_w,
            camber,
            toe,
            toe_gain: [0, 1].map(|ax| if crate::envc::var_os("EVOVIEW_RIG_NOBUMPSTEER").is_some() { 0.0 } else { p.geo[ax].toe_gain().clamp(-0.5, 0.5) }),
            body_h: bx.y.clamp(0.9, 1.8),
            body_len: bx.z.clamp(3.0, 6.0),
            abs: p.abs.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_ABS").is_none()).map(|mut a| {
                a.old = crate::envc::var_os("EVOVIEW_ABS_OLD").is_some();
                a
            }),
            tc: p.tc.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_TC").is_none()),
            esp: p.esp.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_ESP").is_none()),
            esp_cmd: [0.0; 4],
            edl: p.edl.filter(|_| crate::envc::var_os("EVOVIEW_NO_EDL").is_none()),
            ers: p.ers.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_ERS").is_none()),
            lc: p.launch.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_LAUNCH_CONTROL").is_none()),
            lc_cut: 0.0,
            lc_gas: None,
            peak_torque: p.peak_torque().map_or(0.0, |t| t.1),
            awd: p.awd.clone().filter(|_| p.traction >= 2 && crate::envc::var_os("EVOVIEW_NO_AWD").is_none()),
            awd_new,
            traction: p.traction,
            lock_ctrl: if crate::envc::var_os("EVOVIEW_NO_ELSD").is_none() { p.lock_ctrl.clone() } else { [None, None, None] },
            lock_max_between: p.lock_max_between,
            torsion: p.torsion.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_TORSION").is_none()),
            boxes: if crate::envc::var_os("EVOVIEW_NO_BOXES").is_none() { p.box_colliders.clone() } else { Vec::new() },
            floor_hits: 0,
            floor_contacts: 0,
            snd_contacts: std::collections::VecDeque::new(),
            snd_seq: 0,
            box_gate: Default::default(),
            box_mesh: None,
            undertray: crate::damage::Undertray::new(if p.mass_dry > 0.0 { p.mass_dry } else { p.mass }),
            lock_out: [None; 3],
            turbo_ctrl: p.turbos.iter().map(|t| Some(t.dyn_ctrl.clone()).filter(|c| !c.is_empty() && crate::envc::var_os("EVOVIEW_TURBO_STATIC").is_none())).collect(),
            turbo_target: vec![None; p.turbos.len()],
            wg_ctrl: p.turbos.iter().map(|t| Some(t.wg_ctrl.clone()).filter(|c| !c.is_empty() && crate::envc::var("EVOVIEW_WASTEGATE_CTRL_OFF").map_or(true, |v| v == "0"))).collect(),
            wastegate: p.turbos.iter().map(|t| t.wastegate).collect(),
            turbo_state: vec![Default::default(); p.turbos.len()],
            turbo_boost: 0.0,
            abs_on: true,
            ffb_fx: Default::default(),
            fx_in: Default::default(),
            fx_v: Vec3::ZERO,
            tc_on: true,
            tc_mult: 1.0,
            ffb_fz: crate::envc::var_os("EVOVIEW_FFB_FZ").is_some(),
            camber_gain: [0, 1].map(|ax| if crate::envc::var_os("EVOVIEW_RIG_NOCAMBER").is_some() { 0.0 } else { p.geo[ax].camber_gain() }),
            kingpin: {
                // geometry x is inboard: the left wheel's inboard is -x here
                // the axis the game takes the rack torque about (Geometry::ffb_axis)
                let kp = p.geo[0].ffb_axis();
                [0usize, 1].map(|k| kp.map(|(b, d)| {
                    let m = if k == 1 { -1.0 } else { 1.0 };
                    (Vec3::new(b.x * m, b.y, b.z), Vec3::new(d.x * m, d.y, d.z))
                }))
            },
            kp_shift: {
                let rim = if crate::envc::var("EVOVIEW_FFB_OLD").map_or(false, |v| v == "1") || p.geo[0].rim_applied { 0.0 } else { p.geo[0].rim_offset };
                [Vec3::new(-rim, 0.0, 0.0), Vec3::new(rim, 0.0, 0.0)]
            },
            kp_game: {
                let d = KpDef::of(&p.geo[0]);
                [d, d.map(|d| d.mirrored())]
            },
            ffb_axis_old: ["EVOVIEW_FFB_AXIS_OLD", "EVOVIEW_FFB_OLD"].iter().any(|k| crate::envc::var(k).map_or(false, |v| v == "1")),
            ffb_nraw_old: crate::envc::var("EVOVIEW_FFB_NRAW_OLD").map_or(false, |v| v == "1"),
            ffb_flat_old: crate::envc::var("EVOVIEW_FFB_FLAT_OLD").map_or(false, |v| v == "1"),
            rack_rec: crate::envc::var_os("EVOVIEW_FFBXC_DUMP").map(|_| Vec::new()),
            hub_torque_old: hub_torque_old(),
            m2_held_hub: m2_held_hub(),
            frame_camber: [0usize, 1, 2, 3].map(|k| p.align_wheel[k].or(p.align_design[k / 2]).map_or(p.geo[k / 2].static_camber, |a| a.0).to_radians()),
            split_rec: None,
            blip_rec: None,
            tr_rec: None,
            brake_heat: {
                let air = env_t("EVOVIEW_AIR_T", 25.0);
                let on = crate::envc::var("EVOVIEW_BRAKE_HEAT").map_or(true, |v| v != "0");
                // ours FR FL RR RL <- the game's FL FR RL RR
                [1usize, 0, 3, 2].map(|gi| {
                    let d = p.brakes.discs[gi / 2].clone().unwrap_or_default();
                    let duct = p.brakes.ducts.get(gi).copied();
                    on.then(|| { let h = crate::evophys::BrakeHeat::new(&d, air, duct); (d, h) })
                })
            },
            brake_wear: env_t("EVOVIEW_BRAKE_WEAR", 1.0),
            // the air's density (FUN_1424fe590): 1.2922 - 0.0041 x ambient -
            // 0.0001333 x altitude, at the PhysicsEngine's 26 C ambient
            // (EVOVIEW_ENV_T_OLD=1 or EVOVIEW_RHO_OLD=1: evoview's old 25 C)
            rho: 1.2922 - 0.0041 * env_t("EVOVIEW_AIR_T", if crate::envc::var_os("EVOVIEW_ENV_T_OLD").is_some() || crate::envc::var_os("EVOVIEW_RHO_OLD").is_some() { 25.0 } else { 26.0 }) - 0.0001333 * env_t("EVOVIEW_ALT", 0.0),
            thr_state: 0.0,
            lim_cut: None,
            wakes: Vec::new(),
            slip: 1.0,
            slipstream: crate::envc::var("EVOVIEW_SLIPSTREAM").map_or(true, |v| v != "0"),
            brakes: {
                let mut b = p.brakes.clone();
                b.ebb_old = crate::envc::var_os("EVOVIEW_EBB_OLD").is_some();
                if let Some(l) = p.limits.bias.as_ref().filter(|l| l.max > l.min && l.max > 0.0) {
                    b.bias_lim = (l.min * 0.01, l.max * 0.01);
                }
                b
            },
            diff: p.diff,
            front_share,
            gears,
            reverse: if p.reverse != 0.0 { p.reverse.abs() } else { 3.2 },
            final_drive: if p.final_drive > 0.0 { p.final_drive } else { 3.9 },
            idle: p.idle_rpm.max(500.0),
            idle_start: idle_start_rpm(p),
            // (AC1's engine cannot stall: under MINIMUM it always pushes,
            // cardata's coast hump. EVO's rule killed three stock cars on
            // the spot, their high idle dragged down by the clutch's bite)
            minimum: if p.ac1.is_some() || p.electric { -1.0 } else { p.idle_rpm.max(0.0) },
            limiter: p.limiter_rpm.max(3000.0),
            pmax: p.max_power(),
            ai_low: crate::ailaunch::launch_rpm(&p.full_torques(), idle_start_rpm(p)),
            eng_phase: 0.0,
            ai_grip: 0.0,
            first_sub: true,
            engine_inertia: if p.engine_inertia > 0.0 { p.engine_inertia } else { 0.15 },
            aero,
            aero_maps: None,
            aero_dbg: [f32::NAN; 2],
            aero_pt: Vec::new(),
            aero_hs: Vec::new(),
            aero_hold: [(Vec3::ZERO, Vec3::ZERO); 2],
            aero_settle: false,
            drag_arm: Vec3::ZERO,
            wing_angle: Vec::new(),
            wing_cur: Vec::new(),
            max_steer,
            steer_ratio: if p.steer_ratio.abs() > 1.0 { p.steer_ratio.abs() } else { 15.0 },
            rc_height: crate::envc::var("EVOVIEW_RIG_RC").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0),
            drs: None,
            drs_open: false,
            ers_front: [0.0; 2],
            ers_coast: 0.0,
            ebb_base: p.brakes.front_bias,
            ebb_tm: 1.0,
            shift_window_now: if p.gearbox.shift_window > 0.0 { p.gearbox.shift_window } else { 500.0 },
            fuel_l: p.fuel_l,
            fuel0: p.fuel_l,
            mass_full: mass,
            inertia_full: inertia,
            fuel_mass_set: p.fuel_l,
            fuel_tank,
            steer_brake_t: 0.0,
            rear_steer: 0.0,
            script: p.script.as_ref().and_then(|s| match crate::carscript::CarScript::new(s) {
                Ok(c) => {
                    println!("car script: {}'s own physics script runs{}", s.folder, if c.steers() { ", steering each wheel (hold T: afterburner, J: jump jacks)" } else { " (hold T: afterburner)" });
                    Some(Box::new(c))
                }
                Err(e) => {
                    println!("car script: {}'s physics script could not start: {e}", s.folder);
                    None
                }
            }),
            script_keys: Default::default(),
            script_steer: 0.0,
            script_pedal: 0.0,
            script_tq: [0.0; 4],
            script_yaw: None,
            rear_steer_pk: [0.0; 2],
            four_ws: p.four_ws.clone().filter(|_| crate::envc::var_os("EVOVIEW_NO_4WS").is_none()),
            rear_rpr: four_ws_rear_rpr(p),
            axle_x: match p.geo[1].layout.as_deref() {
                Some(crate::carphys::Layout::Axle { attach, .. }) if links_none && p.geo[1].kind == crate::carphys::SuspKind::Axle => Some((*attach, (centres[2].x - centres[3].x).abs().max(0.1))),
                _ => None,
            },
            battery: p.battery.clone().filter(|_| p.electric && crate::envc::var_os("EVOVIEW_NO_BATTERY").is_none()),
            steer_brake_pk: [0.0; 2],
            damage: crate::damage::Damage::new(p.susp_damage, p.mass.to_bits() ^ (crate::envc::var("EVOVIEW_DAMAGE_SEED").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(0x5eed))),
            phys: p.clone(),
            ode: crate::rigode::OdeRig::enabled().then(|| Box::new(crate::rigode::OdeRig::new(mass, inertia, m_unsprung, &centres, cg_local))),
            rack_gain: [0usize, 1].map(|k| match links.as_ref() {
                Some(l) if !rack_geom() && l.rack_per_rad(k).abs() > 1e-5 => {
                    let rod = if p.rod_ratio == 0.0 { 0.003 } else { p.rod_ratio.abs() };
                    rod * 57.29578 / l.rack_per_rad(k).abs()
                }
                _ => 1.0,
            }),
            kin,
            kin_toe_x,
            kin_rack,
            kin_camber,
            damp_hold: [0.0; 4],
            heave_hold: [0.0; 2],
            spring_hold: [0.0; 4],
            arb_hold: [0.0; 2],
            sub_i: 0,
            sub_n: sub_n(),
            spin_game: spin_game(),
            tyre_rec: None,
            damp_mass: [0, 1].map(|ax| {
                let share = if ax == 0 { p.cg_front } else { 1.0 - p.cg_front };
                let total = p.mass.max(400.0);
                ((total * 0.5 * share - m_unsprung[ax]).max(1.0), m_unsprung[ax].max(1.0))
            }),
            links,
            setup_damp: false,
            f_tyres: Vec3::ZERO,
        }
    }

    fn rot(&self) -> Mat3 {
        Mat3::from_quat(self.q)
    }

    /// mesh origin in the world (what the renderer places)
    pub fn origin(&self) -> Vec3 {
        self.cg - self.rot() * self.cg_local
    }

    /// The ride as the replays record it (diagnostic only; the replay's
    /// frame holds the body's position - the centre of mass - its rotation
    /// and the four wheel centres in world space): the centre of mass's
    /// height over the wheel-centre plane, the body's height over each
    /// axle's wheel-centre line at that axle (h0 +- pitch x the axle's
    /// distance from the centre of mass), the body's pitch over the
    /// wheel-centre line (the chassis body's and the mesh's, which hangs at
    /// bodyMeshOffset) and its roll over the wheel-centre plane (right side
    /// up), the aero map heights, the axle loads and the wheel centres'
    /// height (front / rear means; mm, deg, N).
    pub fn ride_diag_full(&self) -> [f32; 12] {
        let c = &self.c;
        let (fm, rm) = ((c[0].hub + c[1].hub) * 0.5, (c[2].hub + c[3].hub) * 0.5);
        let wb = (fm - rm).length().max(0.1);
        let fwd = (fm - rm) / wb;
        // FR - FL: toward the car's right
        let side = c[0].hub - c[1].hub;
        let trk = side.length().max(0.1);
        let mut up = fwd.cross(side).normalize_or_zero();
        if up.y < 0.0 {
            up = -up;
        }
        let h0 = (self.cg - (fm + rm) * 0.5).dot(up);
        let xb = (self.cg - rm).dot(fwd);
        let wp = fwd.y.clamp(-1.0, 1.0).asin();
        let body = (self.rot() * Vec3::Z).y.clamp(-1.0, 1.0).asin() - wp;
        let mesh = self.forward().y.clamp(-1.0, 1.0).asin() - wp;
        let roll = (-self.left().y).clamp(-1.0, 1.0).asin() - (side.y / trk).clamp(-1.0, 1.0).asin();
        [h0 * 1e3, (h0 + body * (wb - xb)) * 1e3, (h0 - body * xb) * 1e3, body.to_degrees(), mesh.to_degrees(), roll.to_degrees(),
         self.aero_dbg[0], self.aero_dbg[1], c[0].fz + c[1].fz, c[2].fz + c[3].fz, fm.y * 1e3, rm.y * 1e3]
    }

    /// Each corner's coilover (diagnostic): wheel travel mm, coilover
    /// compression mm, motion ratio, the spring's and the bump stops' force
    /// at the wheel (N), the stops' ranges (mm of compression)
    pub fn coil_diag(&self) -> String {
        (0..4).map(|k| {
            let ax = k / 2;
            let x = self.c[k].x;
            let (cx, m) = self.spring_tab[ax].as_deref().map_or((x * self.mr[ax], self.mr[ax]), |t| crate::suspkin::comp_at(t, x));
            let co = self.coil[ax];
            let mut bare = co;
            bare.stop_up.force = 0.0;
            bare.stop_down.force = 0.0;
            let (sp, _) = co.force(cx, 0.0);
            let (sb, _) = bare.force(cx, 0.0);
            format!("k{k} x {:.1} c {:.1} mr {:.3} spring {:.0} stops {:.0} (up at {:.1}, down at {:.1})", x * 1e3, cx * 1e3, m, sb * m, (sp - sb) * m, co.stop_up.range * 1e3, -co.stop_down.range * 1e3)
        }).collect::<Vec<_>>().join(" | ")
    }

    /// The body mesh's axes: the chassis body's, pitched by bodyMeshOffset.
    pub fn forward(&self) -> Vec3 {
        let (s, c) = self.mesh_pitch.sin_cos();
        self.rot() * Vec3::new(0.0, -s, c)
    }

    pub fn up(&self) -> Vec3 {
        let (s, c) = self.mesh_pitch.sin_cos();
        self.rot() * Vec3::new(0.0, c, s)
    }

    pub fn left(&self) -> Vec3 {
        self.rot() * Vec3::X
    }

    /// Where corner k's wheel is drawn from its physics hub (world): the
    /// hub's design point is at the data's +-track / 2 (game_track_centres)
    /// while the wheel mesh keeps its own x, and how the game draws a wheel
    /// whose hub sits off its mesh is not known - so the drawn wheel keeps
    /// the mesh's offset across the chassis (it stands where it did before
    /// the hubs moved). EVOVIEW_WHEEL_DRAW_PHYSICS=1: zero, the wheel drawn
    /// on the physics hub.
    pub fn wheel_draw_offset(&self, k: usize) -> Vec3 {
        self.left() * self.draw_dx[k]
    }

    /// Each corner's wheel frame without its spin (x the axle toward the
    /// car's left, y up, z forward), against the chassis body (drawing:
    /// the player's wheel bones, wheeldraw.rs). On the rods the hub body's
    /// own (Links::kin rot: the steer and toe from the tie rods, the camber
    /// and caster the joints give through travel, the axle's roll; at the
    /// design point it is the chassis'); off them the steer + toe the tyre
    /// step uses (steer_of) and the camber's change from the setup's
    /// static (as wheel_pose: the linkage table's, else the first-order
    /// gain and the axle's roll), top outboard +.
    pub fn wheel_frames_rel(&self) -> [Mat3; 4] {
        if let Some(l) = self.links.as_ref() {
            let rt = self.rot().transpose();
            let kin = l.kin();
            return [0usize, 1, 2, 3].map(|k| rt * kin[k].rot);
        }
        [0usize, 1, 2, 3].map(|k| {
            let ax = k / 2;
            let yaw = self.steer_of(k);
            let dcb = match self.kin_pose(k, self.c[k].x - self.x_ref[k]) {
                Some((_, cb)) => cb - self.kin_camber[ax],
                None => {
                    let x = self.c[k].x - self.x_static[k];
                    let roll = match self.axle_x.filter(|_| k >= 2) {
                        Some((_, track)) => ((self.c[k].x - self.c[5 - k].x) / track).atan(),
                        None => 0.0,
                    };
                    self.camber_gain[ax] * x - roll
                }
            };
            // top outboard: toward -x on a right wheel (k even), +x on a left
            let side = if k % 2 == 1 { -1.0 } else { 1.0 };
            Mat3::from_rotation_y(yaw) * Mat3::from_rotation_z(side * dcb)
        })
    }

    /// Put the mesh origin at `origin` (on the ground) facing `yaw`, at rest
    /// on its static ride.
    pub fn place(&mut self, origin: Vec3, yaw: f32) {
        self.place_q(origin, Quat::from_rotation_y(yaw));
    }

    /// `place` with the body's axes `ground` (its yaw and the ground's
    /// tilt: trackdrive::ground_frame, after the game's Car::forcePosition)
    /// instead of level: the static ride is taken square to that ground.
    pub fn place_q(&mut self, origin: Vec3, ground: Quat) {
        self.q = ground;
        self.cg = origin + self.rot() * Vec3::new(self.cg_local.x, self.rest_h, self.cg_local.z);
        self.q = self.q * Quat::from_rotation_x(self.rest_pitch);
        self.v = Vec3::ZERO;
        self.w = Vec3::ZERO;
        self.acc_prev = Vec3::ZERO;
        self.wing_cur.clear();
        self.fx_v = Vec3::ZERO;
        self.tc_yaw_prev = 0.0;
        for k in 0..4 {
            self.c[k].x = self.x_static[k];
            self.c[k].xv = 0.0;
            self.c[k].omega = 0.0;
            self.c[k].relax_ta = 0.0;
            self.c[k].relax_sr = 0.0;
            self.c[k].nd = 0.0;
            self.c[k].contact = None;
        }
        self.gear = 1;
        // a reset also ends any change in progress, engine back at idle
        self.shift = None;
        self.cut_left = 0.0;
        self.blip_t = None;
        self.dsp_w = [0.0; 4];
        self.dsp_dw = [0.0; 4];
        // the auto-clutch starts open, as on the grid
        self.ac_value = 0.0;
        self.ac_prof = None;
        self.h_prev = None;
        self.missed = false;
        // back to the pits / a reset: repaired
        self.damage.reset();
        self.shift_window_now = if self.gb.shift_window > 0.0 { self.gb.shift_window } else { 500.0 };
        self.undertray.reset();
        if let Some(s) = self.script.as_mut() {
            s.restart();
        }
        (self.script_steer, self.script_tq, self.script_yaw) = (0.0, [0.0; 4], None);
        self.drs_open = false;
        self.aero_pt.clear();
        self.aero_hs.clear();
        self.running = true;
        self.crank = 0.0;
        self.ign_on = true;
        self.ign_timer = -1.0;
        self.st_state = 0;
        self.st_crank = false;
        self.st_off = false;
        self.st_hold = 0.0;
        self.engine_w = self.idle_start * std::f32::consts::TAU / 60.0;
        if let Some(t) = self.twist.as_mut() {
            t.phi = 0.0;
            t.rate = 0.0;
        }
        let (cg, q) = (self.cg, self.q);
        let design_start = self.design && rods_start() == RodsStart::Design;
        if let Some(l) = self.links.as_mut() {
            if design_start {
                // the game's set-down (Car::forcePosition, 20261209
                // FUN_14247ceb0): the body square to the ground (its axes
                // from the corner hits, no rest pitch), every hub back at
                // its design point in the body (vt+0x50, the strut's
                // FUN_14241af50 -> FUN_14241cbe0; the joints as built), and
                // the body raised along its up by max over the axles of
                // (radius - the hub's design height), FUN_142693790: the
                // tyres at the reference geometry, the lowest just touching
                let q = ground;
                l.reset(cg, q, [0.0; 4]);
                let up = q * Vec3::Y;
                let kin = l.kin();
                let low = (0..4).map(|k| (kin[k].hub - origin).dot(up) - self.tyre[k / 2].map_or(0.0, |t| t.radius)).fold(f32::INFINITY, f32::min);
                let cg = cg - up * low;
                l.reset(cg, q, [0.0; 4]);
                self.cg = cg;
                self.q = q;
                for k in 0..4 {
                    self.c[k].x = self.x_ref[k];
                }
            } else {
                l.reset(cg, q, [0, 1, 2, 3].map(|k| self.x_static[k] - self.x_ref[k]));
            }
        }
    }

    /// Whether the engine is live (the game's: ignition on and rpm over
    /// EngineData minimum) - read before a reset (reset_wrapper).
    pub fn engine_live(&self) -> bool {
        self.ign_on && self.engine_w * 60.0 / std::f32::consts::TAU > self.minimum
    }

    /// Another car or a traffic car touched the body (TrackDrive::nudge):
    /// a chassis contact for the boxes' gate.
    pub fn chassis_contact(&mut self) {
        self.box_gate.contact(self.t);
    }

    /// The rest of the game's reset wrapper after the placement (see
    /// carreset.rs; 20261209 FUN_142464000, 20260907 0x142222090):
    /// TrackDrive::place_from calls it after place_q on every placement.
    /// `live`: engine_live() before the reset; None at the car's first
    /// placement, which keeps evoview's spawn with the engine at idle.
    pub fn reset_wrapper(&mut self, live: Option<bool>) {
        // gearbox index 1 at once: neutral (EVOVIEW_RESET_GEAR_OLD=1: first)
        if !crate::carreset::gear_old() {
            self.gear = 0;
        }
        if !crate::carreset::parts_old() {
            // the discs to the ambient, pads and discs as new (FUN_142534b90)
            let air = self.air_t;
            for (d, h) in self.brake_heat.iter_mut().flatten() {
                h.t = air;
                h.core = air;
                h.pad = d.pad_mm as f64;
                h.disc = d.disc_mm as f64;
            }
            // each tyre's inflation back to 1 (FUN_142621630: +0x4a0)
            for th in self.therm.iter_mut().flatten() {
                th.blown = false;
            }
        }
        // the drivetrain's speeds zeroed and the engine reset, the ignition
        // put back; a live engine gets the starter held 6 x 0.3 s (20261209)
        if let Some(live) = live.filter(|_| !crate::carreset::engine_old()) {
            // the driveline's twist state zeroed with the shaft speeds
            if let Some(t) = self.torsion.as_mut() {
                t.reset();
            }
            self.engine_w = 0.0;
            self.running = false;
            self.stalled_for = 0.0;
            self.ign_timer = -1.0;
            self.st_state = 0;
            self.st_crank = false;
            self.st_off = false;
            self.st_hold = if live { 0.3 * 6.0 } else { 0.0 };
        }
        // the chassis boxes off for 10 s (car+0x92a8)
        self.box_gate.reset();
    }

    /// After `place`: rolling straight ahead at `v` m/s, wheels turning with
    /// the road, in the highest gear that keeps the engine over 40 % of the
    /// limiter, clutch in (a rolling start).
    pub fn roll(&mut self, v: f32) {
        self.v = self.forward() * v;
        for k in 0..4 {
            self.c[k].omega = v / self.radius(k).max(0.1);
        }
        let road_w = v / self.radius(2).max(0.1);
        let mut g = 1;
        for (i, r) in self.gears.iter().enumerate() {
            if road_w * r * self.final_drive * 60.0 / std::f32::consts::TAU > self.limiter * 0.4 {
                g = i as i32 + 1;
            }
        }
        self.gear = g;
        self.engine_w = (road_w * self.ratio()).max(self.idle_start * std::f32::consts::TAU / 60.0);
        self.ac_value = 1.0;
    }

    /// A race start for the game's AI (ailaunch.rs): the revs it pulls away
    /// at, 0 for a car that works its own clutch.
    pub fn ai_launch_rpm(&self) -> f32 {
        if self.cl.auto_forced { 0.0 } else { self.ai_low }
    }

    /// The engine's revs with the clutch home at this speed in this gear.
    pub fn ai_road_rpm(&self) -> f32 {
        let k = if self.driven()[2] > 0.0 { 2 } else { 0 };
        self.speed().abs() / self.radius(k).max(0.1) * self.ratio().abs() * 60.0 / std::f32::consts::TAU
    }

    /// The engine's torque at these revs and this gas once the turbos have
    /// spooled, with the boost their controllers ask for (a 488 GTB's data has
    /// room for three times the boost it is let have).
    fn full_torque(&self, rpm: f32, gas: f32) -> Option<f32> {
        self.phys.engine_torque_with(rpm, gas, &self.turbo_target)
    }

    /// What the driven tyres can push with at `v` m/s, m/s^2: their grip x
    /// their load, with the downforce there and the weight that goes to them.
    fn traction(&self, v: f32) -> f32 {
        let (m, wb) = (self.mass, self.phys.wheelbase.max(0.5));
        let q = self.rho * self.slip / 1.22 * v * v;
        let cg = self.phys.cg_front;
        let (mut push, mut back) = (0.0f32, 1.0f32);
        for ax in 0..2 {
            let share = self.driven()[2 * ax] * 2.0;
            let Some(t) = self.tyre[ax].as_ref().filter(|_| share > 0.0) else { continue };
            let fz = m * 9.81 * if ax == 0 { cg } else { 1.0 - cg } + self.aero[ax].max(0.0) * q;
            let mu = t.d_x(fz * 0.5);
            push += mu * fz / m;
            back -= mu * self.rest_h / wb * if ax == 0 { -1.0 } else { 1.0 };
        }
        push / back.clamp(0.4, 1.6)
    }

    /// What the game's AI does with the gears now (aigear.rs): `brake` the
    /// speed it brakes to and how far on that is. None: a car without an engine
    /// curve or gears.
    pub fn ai_gear(&self, brake: Option<(f32, f32)>, st: &mut crate::aigear::Down, dt: f32) -> Option<i32> {
        if self.gear < 1 || self.shift.is_some() {
            return Some(0);
        }
        let v = self.speed().abs();
        let r = self.ai_drive(|d| d.radius)?;
        // (by the engine's revs too once the clutch has them: on its limiter an
        // engine cuts in and out, and the wheels stay a hair under 0.99 of it -
        // the R8 LMS GT2 sat in 2nd for good. The driveline's twist can hold it a
        // seventh ahead of them: so did the 718 GT4s)
        let (w, eng) = (self.driven_omega().abs(), self.engine_w / self.ratio().abs().max(1e-3));
        let wheels = if self.clutch_locked { w.max(eng) } else { w } * r;
        let cap = self.traction(v);
        self.ai_drive(|d| match brake {
            Some((to, dist)) => -(st.step(d, self.gear, v, wheels, to, dist, v * dt, cap) as i32),
            None => {
                *st = crate::aigear::Down::OFF;
                d.change(self.gear, v, wheels, w * r > v * 1.125, cap)
            }
        })
    }

    /// The gas that has the driven tyres push with `share` of what they can under
    /// the load they have now - no more than they have left beside what they hold
    /// sideways now, in a slide little - at these revs in this gear; 1 while the
    /// clutch slips. Looked for as `ai_hold_throttle` does: a turbo gives half its
    /// torque at 0.8 gas.
    pub fn ai_tyre_gas(&self, share: f32) -> f32 {
        // (motors on the front wheels take their part by the gas: an R18's give
        // a tenth at 0.7)
        let motors = self.ers.as_ref().is_some_and(|e| !e.front.is_empty());
        if self.clutch_e < 0.99 || self.shift.is_some() || self.gear < 1 || motors {
            return 1.0;
        }
        let k = if self.driven()[2] > 0.0 { 2 } else { 0 };
        let (g, r) = (self.ratio().abs(), self.radius(k).max(0.1));
        let sh = self.driven();
        let (mut grip, mut side) = (0.0f32, 0.0f32);
        for k in (0..4).filter(|&k| sh[k] > 0.0) {
            grip += self.tyre_mu(k).unwrap_or(0.0) * self.c[k].fz.max(0.0);
            side += self.c[k].fy.abs();
        }
        let share = share.min((1.0 - (side / grip.max(1.0)).powi(2)).max(0.0).sqrt());
        // (N at the driven wheels, with what turns the engine itself up)
        let turning = g * g * (self.engine_inertia + self.cl.inertia) / (r * r);
        let most = share * grip * (1.0 + turning / self.mass);
        let force = |gas: f32| self.full_torque(self.rpm, gas).unwrap_or(0.0) * g / r;
        if force(1.0) <= most {
            return 1.0;
        }
        let (mut lo, mut hi) = (0.0f32, 1.0f32);
        for _ in 0..6 {
            let t = (lo + hi) * 0.5;
            if force(t) < most { lo = t } else { hi = t }
        }
        hi
    }

    /// The game AI's table of the drivetrain (aigear.rs). None: a car without an
    /// engine curve or gears.
    fn ai_drive<T>(&self, f: impl FnOnce(&crate::aigear::Drive) -> T) -> Option<T> {
        self.full_torque(self.limiter, 1.0)?;
        let k = if self.driven()[2] > 0.0 { 2 } else { 0 };
        let r = self.radius(k).max(0.1);
        let time = |ms: f32, none: f32| if ms > 0.0 { ms * 0.001 } else { none };
        let d = crate::aigear::Drive {
            gears: self.gears.iter().map(|g| (g * self.final_drive).abs().max(1e-3)).collect(),
            mass: self.mass,
            radius: r,
            j_engine: self.engine_inertia + self.cl.inertia,
            j_wheels: 2.0 * [0, 1].map(|ax| self.tyre[ax].map_or(1.0, |t| t.inertia)).iter().sum::<f32>(),
            resist: [0.012 * self.mass * 9.81, self.aero[2] * self.rho * self.slip / 1.22],
            limit: self.limiter * 0.99,
            low: self.ai_low.min(self.limiter * 0.7),
            up: time(self.gb.up_time, 0.1),
            down: time(self.gb.dn_time, 0.15),
            torque: &|rpm| self.full_torque(rpm.max(self.idle_start), 1.0).unwrap_or(0.0),
        };
        Some(f(&d))
    }

    fn ratio(&self) -> f32 {
        match self.gear {
            0 => 0.0,
            g if g < 0 => -self.reverse * self.final_drive,
            g => self.gears[(g as usize - 1).min(self.gears.len() - 1)] * self.final_drive,
        }
    }

    /// What the force feedback chain reads each step (ffb::In): the front
    /// wheels' spin and |velocity| (EVOVIEW_FFB_SPEED_OLD=1: |the forward
    /// speed|, as the curves fed before).
    pub fn ffb_in(&self, s: &crate::ffb::Settings) -> crate::ffb::In {
        let fwd = self.v.dot(self.forward()) * 3.6;
        crate::ffb::In {
            rack: self.mz_front,
            steer: self.steer,
            lock: self.max_steer,
            omega_front: self.c[0].omega + self.c[1].omega,
            v_fwd_kmh: fwd,
            v_kmh: if s.speed_old { fwd.abs() } else { self.v.length() * 3.6 },
            ff_mult: if self.phys.ff_mult > 0.0 { self.phys.ff_mult } else { 1.0 },
            gamma: if self.phys.ff_gamma > 0.0 { self.phys.ff_gamma } else { 1.0 },
            over: self.script.as_ref().and_then(|s| s.push.ffb),
        }
    }

    /// The rack torque averaged over every substep since the last call (the
    /// game feeds FFB each 3 ms step; a frame-rate reader of the last
    /// substep alone got a noisy sample of it).
    pub fn mz_mean(&mut self) -> f32 {
        let m = if self.mz_n > 0 { self.mz_sum / self.mz_n as f32 } else { self.mz_front };
        self.mz_sum = 0.0;
        self.mz_n = 0;
        m
    }

    /// A blown wheel k's vertical squash for drawing: the hub rides at the
    /// rim radius, so the wheel mesh (rim and tyre in one) is flattened
    /// about the hub until its bottom meets the road. None when intact.
    pub fn blown_squash(&self, k: usize) -> Option<f32> {
        let d = self.therm_data[k / 2].as_ref()?;
        let th = self.therm[k].as_ref()?;
        (th.blown && d.radius > 0.0).then(|| (d.rim_radius / d.radius).clamp(0.4, 1.0))
    }

    /// The tyres' pressures, psi, in the dash's order FL FR RL RR (ours is
    /// FR FL RR RL); None without the thermal model.
    pub fn tyre_psi(&self) -> Option<[f32; 4]> {
        let p = |k: usize| Some(self.therm[k].as_ref()?.pressure(self.therm_data[k / 2].as_ref()?));
        Some([p(1)?, p(0)?, p(3)?, p(2)?])
    }

    /// What the car's own lamps and dash screens show.
    pub fn tell(&self) -> crate::fxstate::Tell {
        // (the rig's wheels are FR FL RR RL, the dash's LF RF LR RR)
        const LF: [usize; 4] = [1, 0, 3, 2];
        let g = self.rot().inverse() * self.acc_prev / 9.81;
        let f = self.forward();
        let boost_max: f32 = self.phys.turbos.iter().map(|t| t.max_boost.min(t.wastegate.max(0.01))).sum();
        // the full-throttle curve's best power
        let peak = self.phys.torque.iter().map(|(n, t)| n * t / 7127.0).fold(0.0, f32::max);
        let all = |v: [Option<f32>; 4]| Some([v[0]?, v[1]?, v[2]?, v[3]?]);
        crate::fxstate::Tell {
            engine_live: self.engine_live(),
            ignition: self.ign_on,
            has_abs: self.abs.is_some(),
            has_tc: self.tc.is_some(),
            abs_act: self.abs_on && self.abs.as_ref().map_or(false, |a| a.active),
            tc_act: self.tc_on && self.tc_cut() < 0.999,
            abs_off: self.abs.as_ref().map_or(false, |a| !self.abs_on || a.level == 0),
            tc_off: self.tc.as_ref().map_or(false, |t| !self.tc_on || t.level == 0),
            launch: self.sound_engine().2,
            handbrake: self.hb > 0.05,
            fuel_l: self.fuel_l,
            drs: self.drs.is_some(),
            drs_open: self.drs_open,
            slip: LF.map(|k| if self.c[k].on_ground { self.c[k].sr } else { 0.0 }),
            rpm_limit: self.limiter_rpm(),
            fuel_start: self.fuel0,
            fuel_max: 0.0,
            torque: self.torque.max(0.0),
            torque_max: self.peak_torque,
            bhp_max: peak * if peak > 0.0 { (self.peak_torque / self.phys.torque.iter().map(|t| t.1).fold(1.0, f32::max)).max(1.0) } else { 0.0 },
            water_c: None,
            perf_mode: self.phys.perf_mode,
            gears: self.phys.gears.len(),
            g: [g.x, g.y, g.z],
            boost: self.turbo_boost,
            boost_max,
            steer_deg: -(self.steer.to_degrees() * self.steer_ratio),
            steer: if self.max_steer > 0.0 { -self.steer / self.max_steer } else { 0.0 },
            compass: f.x.atan2(-f.z).to_degrees().rem_euclid(360.0),
            km: 0.0,
            tyre_c: all(LF.map(|k| self.therm[k].as_ref().map(|t| t.core as f32))),
            disc_c: all(LF.map(|k| self.brake_heat[k].as_ref().map(|h| h.1.t as f32))),
            ers_charge: self.ers.as_ref().map_or(0.0, |e| if e.capacity > 0.0 { e.charge / e.capacity } else { e.charge }.clamp(0.0, 1.0)),
            ers_power: self.ers.as_ref().map_or(0.0, |e| if self.ers_coast.abs() > 1.0 { -1.0 } else { e.out.clamp(0.0, 1.0) }),
        }
    }

    /// TC's throttle multiplier this step (1 = no cut).
    pub fn tc_cut(&self) -> f32 {
        self.tc_mult
    }

    /// Each wheel's share of the drive (FR FL RR RL).
    pub fn drive_share(&self) -> [f32; 4] {
        self.driven()
    }

    /// Front share of the brake torque, 0..1 (the setup's front_bias).
    pub fn brake_bias(&self) -> f32 {
        self.ebb_base
    }

    /// Live: the next physics step brakes with it (aids.rs).
    pub fn set_brake_bias(&mut self, f: f32) {
        self.brakes.front_bias = f.clamp(0.0, 1.0);
        self.ebb_base = self.brakes.front_bias;
    }

    /// Each wheel's brake torque at full pedal, N m (the game AI's lock
    /// pedal, aidrv.rs).
    pub fn brake_torques_full(&self) -> [f32; 4] {
        self.brakes.torques(1.0, 0.0)
    }

    /// The ABS as the game's AI asks for it: on (fitted and not at level 0),
    /// working now.
    pub fn ai_abs(&self) -> (bool, bool) {
        self.abs.as_ref().filter(|a| self.abs_on && a.level != 0).map_or((false, false), |a| (true, a.active))
    }

    /// The game AI's traction ratio [FUN_142403f50]: the drive force at
    /// full throttle in the present gear and rpm ([FUN_1424049c0]: engine
    /// torque x (1 + boost) x the total ratio / the driven wheel's radius)
    /// over the driven tyres' grip (sum of D(Fz) Fz); 1 when either is 0.
    pub fn ai_traction_ratio(&self) -> f32 {
        let Some(t) = self.full_torque(self.rpm, 1.0) else { return 1.0 };
        let sh = self.driven();
        let k = if sh[2] > 0.0 { 2 } else { 0 };
        let f = t * self.ratio().abs() / self.radius(k).max(0.1);
        let grip: f32 = (0..4).filter(|&k| sh[k] > 0.0).map(|k| self.tyre_mu(k).unwrap_or(0.0) * self.c[k].fz.max(0.0)).sum();
        if f > 0.0 && grip > 0.0 { f / grip } else { 1.0 }
    }

    /// The game AI's hold throttle (20261209 FUN_142693250, 20260907
    /// [FUN_1424018a0]): five bisection steps on 0..1 for the throttle whose
    /// drive force in the present gear and rpm (FUN_1426963b0: engine
    /// torque x the total ratio / the driven wheel's radius) reaches the
    /// resistance - here the static aero drag at the present speed (the
    /// game's resistance figure FUN_14253a800(car+0x1b08) x 9.806 was not
    /// traced further).
    pub fn ai_hold_throttle(&self) -> f32 {
        let drag = self.aero[2] * self.rho * self.slip / 1.22 * self.v.length_squared();
        let sh = self.driven();
        let k = if sh[2] > 0.0 { 2 } else { 0 };
        let (g, r) = (self.ratio().abs(), self.radius(k).max(0.1));
        let (mut lo, mut hi) = (0.0f32, 1.0f32);
        for _ in 0..5 {
            let t = (lo + hi) * 0.5;
            let f = self.full_torque(self.rpm, t).unwrap_or(0.0) * g / r;
            if f < drag {
                lo = t;
            } else {
                hi = t;
            }
        }
        (lo + hi) * 0.5
    }

    /// Each wheel's share of the drive torque (front_share split evenly
    /// per axle): the game AI's driven-axle test (aidrv.rs).
    pub fn drive_shares(&self) -> [f32; 4] {
        self.driven()
    }

    /// Corner k's tyre peak friction at its present load, D(Fz) = K Fz^ls /
    /// Fz (the game AI's lock pedal reads the tyre's, FUN_14236e570); None
    /// without a tyre model.
    pub fn tyre_mu(&self, k: usize) -> Option<f32> {
        let t = self.tyre[k / 2].as_ref()?;
        let fz = self.c[k].fz;
        (fz > 0.0).then(|| t.d_y(fz))
    }

    /// The car's setup limits (.carsetuplimits), for the cockpit aids.
    pub fn limits(&self) -> &crate::aids::Limits {
        &self.phys.limits
    }

    /// The CarData path the car was read from.
    pub fn source(&self) -> &str {
        &self.phys.source
    }

    pub fn speed(&self) -> f32 {
        self.v.dot(self.forward())
    }

    /// AC's wheels LF RF LR RR in our order
    const AC: [usize; 4] = [1, 0, 3, 2];

    /// The car as a CSP script sees it (carscript.rs): `offset` the model's
    /// origin from the CG, `steers` a car whose script turns its wheels,
    /// `ground` the road under it as a plane.
    pub fn csp_state(&self, offset: [f32; 3], steers: bool, ground: Option<([f32; 3], f32)>) -> crate::carscript::State {
        let r = self.rot();
        let (side, up, look) = (r * Vec3::X, r * Vec3::Y, r * Vec3::Z);
        let rt = r.transpose();
        crate::carscript::State {
            gas: self.thr,
            brake: self.brk,
            clutch: 1.0 - self.script_pedal,
            handbrake: self.hb,
            steer: if steers { -self.script_steer } else if self.max_steer > 0.0 { -self.steer / self.max_steer } else { 0.0 },
            rpm: self.rpm,
            gear: self.gear,
            pos: (self.cg + r * Vec3::from(offset)).to_array(),
            side: side.to_array(),
            up: up.to_array(),
            look: look.to_array(),
            v_local: (rt * self.v).to_array(),
            v_world: self.v.to_array(),
            w_local: (rt * self.w).to_array(),
            g: (rt * (self.acc_prev + Vec3::Y * G) / G).to_array(),
            ground,
            wheels: Self::AC.map(|k| {
                let c = &self.c[k];
                if c.on_ground { [c.omega, c.alpha, c.nd, c.fz, c.t_ground, -c.fx] } else { [c.omega, 0.0, 0.0, 0.0, 0.0, 0.0] }
            }),
        }
    }

    /// A 3 ms step of the car's CSP physics script (carscript.rs): the car's
    /// state in, its forces into this step's held ones (`aero_hold`), its
    /// wheel torques and steering kept for the substeps.
    fn script_step(&mut self, ground: &Ground) {
        let Some(mut sc) = self.script.take() else { return };
        let r = self.rot();
        // the ground under the car, as a plane (jump jacks, ride height)
        let g = ground.probe(self.cg.x, self.cg.z, self.cg.y + 0.5)
            .map(|h| (h.n.to_array(), h.n.dot(Vec3::new(self.cg.x, h.y, self.cg.z))));
        let st = self.csp_state(sc.offset(), sc.steers(), g);
        match sc.step(&st, &self.script_keys, DT) {
            Ok(()) => {
                let p = &sc.push;
                self.aero_hold[0].0 += r * Vec3::from(p.f);
                self.aero_hold[0].1 += r * Vec3::from(p.m);
                for (i, k) in Self::AC.into_iter().enumerate() {
                    self.script_tq[k] = p.wheel[i];
                }
                self.script_yaw = p.angles.map(|a| [-a[1], -a[0], -a[3], -a[2]]);
                self.script = Some(sc);
            }
            Err(e) => {
                println!("car script stopped: {e} - the car goes on without it");
                (self.script_tq, self.script_yaw) = ([0.0; 4], None);
            }
        }
    }

    /// Advance by `dt` (any frame time): whole 3 ms steps, each in SUB parts.
    pub fn step(&mut self, ctl: &Controls, dt: f32, ground: &Ground, acc: &mut f32) {
        // the track's water runs downhill around the car (rain::flow)
        let top = self.cg.y + 3.0;
        if self.water_flow {
            crate::rain::flow(self.cg.x, self.cg.z, dt.min(0.1), |x, z| ground.probe(x, z, top).map(|h| h.y));
        }
        *acc += dt.min(0.1);
        while *acc >= DT {
            *acc -= DT;
            self.controls(ctl, DT);
            self.t += DT;
            // the tank's re-mass, once a second (FuelTank)
            if let Some(ft) = self.fuel_tank.as_mut() {
                ft.timer += DT;
                if ft.timer > 1.0 {
                    ft.timer = 0.0;
                    self.fuel_remass();
                }
            }
            if crate::envc::is_set!("EVOVIEW_RIG_LOG") && self.t >= self.next_log {
                self.next_log = self.t + crate::envc::var("EVOVIEW_RIG_LOG").ok().and_then(|v| v.parse().ok()).unwrap_or(0.1f32);
                let c = &self.c;
                if crate::envc::var_os("EVOVIEW_RIG_POSE").is_some() {
                    let (f, o) = (self.forward(), self.origin());
                    let inv = self.rot().inverse();
                    println!("RIGPOSE pitch {:+.3} deg (+ nose up) origin y {:.4} hubs (body frame z, y) {:?}", f.y.asin().to_degrees(), o.y,
                        (0..4).map(|k| { let l = inv * (self.hub(k) - o); format!("({:.3}, {:.4})", l.z, l.y) }).collect::<Vec<_>>());
                }
                println!("RIG t {:6.2} v {:5.1} thr {:.2} brk {:.2} st {:+.3} g {} rpm {:.0} run {} ce {:.2}{} sh {:?} r {:+.2} | {}", self.t, self.speed() * 3.6, self.thr, self.brk, self.steer, self.gear, self.engine_w * 60.0 / std::f32::consts::TAU, self.running, self.clutch_e, if self.clutch_locked { "L" } else { "" }, self.shift.map(|s| s.0),
                    self.w.dot(self.up()),
                    (0..4).map(|k| format!("[fz {:5.0} a {:+5.1} sr {:+.2} fx {:+5.0} fy {:+5.0} x {:+.3} g {:.2}]", c[k].fz, c[k].alpha.to_degrees(), c[k].sr, c[k].fx, c[k].fy, c[k].x, c[k].grip)).collect::<Vec<_>>().join(" "));
            }
            // EVOVIEW_TYRE_LOG=1: the tyres' temperatures once a second
            if crate::envc::is_set!("EVOVIEW_TYRE_LOG") && (self.t / 1.0).floor() != ((self.t - DT) / 1.0).floor() {
                let d = &self.therm_data;
                println!("TYRES t {:5.0} v {:5.1} | {}", self.t, self.speed() * 3.6, (0..4).filter_map(|k| {
                    let (dd, th) = (d[k / 2].as_ref()?, self.therm[k].as_ref()?);
                    Some(format!("[surf {:5.1} core {:5.1} prac {:5.1} p {:4.1} flat {:.3} tread {:.3} grain {:.2} grip {:.3}]", th.mean(), th.core, th.practical(dd, 0.0), th.pressure(dd), th.flat, th.tread_at(dd, 0.0), th.grain, th.grip(dd, 0.0)))
                }).collect::<Vec<_>>().join(" "));
            }
            // ABS at its own rate on the wheels' slip (game order FL FR RL
            // RR; ours FR FL RR RL)
            if let Some(abs) = self.abs.as_mut().filter(|_| self.abs_on) {
                let g = [1usize, 0, 3, 2];
                let v = self.v.length();
                abs.step(DT, v, self.brk, g.map(|k| self.c[k].sr), g.map(|k| self.c[k].alpha));
            }
            // ESP (the game's player car): yaw against the steering. Ours
            // steer / yaw are + turning left; the game's + turning right.
            if self.esp.is_some() {
                let up = self.up();
                let yaw = self.w.dot(up);
                let vd = if self.v.length() > 0.5 { self.v.normalize() } else { self.forward() };
                // each wheel's lever for a braking force along -v (game FL FR RL RR = ours 1 0 3 2)
                let arm = [1usize, 0, 3, 2].map(|k| ((self.c[k].hub - self.cg).cross(vd)).dot(up).abs());
                let rear_slip = self.c[2].sr + self.c[3].sr;
                let steer_n = if self.max_steer > 0.0 { self.steer / self.max_steer } else { 0.0 };
                // the ESP spreads by the brake system's base bias (+0, the
                // setup's; FUN_142631e30), not the EBB's live one
                // (EVOVIEW_BRAKE_PATH_OLD=1: the live one)
                let bias = if crate::envc::is_set!("EVOVIEW_BRAKE_PATH_OLD") { self.brakes.front_bias } else { self.ebb_base };
                let kmh = self.speed() * 3.6;
                if let Some(esp) = self.esp.as_mut() {
                    self.esp_cmd = esp.step(DT, kmh, -steer_n, -yaw, rear_slip, arm, bias);
                }
            }
            // TC on the driven wheels' worst spin and their slip angle
            // (skipped while the launch control launches: its gas multiplier
            // stands in, car step 0x14247ae64)
            let sh = self.driven();
            // the car step's oversteer measure, |a_RL + a_RR| - |a_FL +
            // a_FR| (rad; fed to TC and the auto-gear), and the yaw
            // acceleration's size from the body's angular velocity one step
            // back (car+0x9450 Sept / Dec car step 0x14247a350)
            let oversteer = (self.c[2].alpha + self.c[3].alpha).abs() - (self.c[0].alpha + self.c[1].alpha).abs();
            self.oversteer = oversteer;
            let yaw_now = self.w.y;
            let yaw_acc = ((yaw_now - self.tc_yaw_prev) / DT).abs();
            self.tc_yaw_prev = yaw_now;
            if self.lc.as_ref().map_or(false, |l| l.state == 2) {
                self.tc_mult = self.lc_gas.unwrap_or(1.0);
            } else if let Some(tc) = self.tc.as_mut().filter(|_| self.tc_on) {
                let (sr, al) = tc_wheel_inputs(self.phys.traction, sh, self.c.map(|c| c.sr), self.c.map(|c| c.alpha), tc_awd_all());
                let v = self.v.length();
                self.tc_mult = tc.step(DT, v, sr, al, self.thr, oversteer, yaw_acc);
                if let Some(t2) = self.phys.tc2.as_ref().filter(|_| tc.level > 0 && v >= tc.min_speed) {
                    let a = self.q.inverse() * self.acc_prev / 9.81;
                    let goal = tc.levels.get(tc.level).map_or(0.0, |l| l[0]);
                    let i = [0.0, self.thr, -self.steer.to_degrees() * self.steer_ratio, a.x, a.z, -yaw_now,
                             v * 3.6, v * 3.6, self.gear as f32, self.brk];
                    self.tc_mult = self.tc_mult.min(t2.gas(sr, goal, i));
                }
                // say when TC takes power (it cuts harder as the rear's
                // slip angle grows: power oversteer is where it bites)
                if self.tc_mult < 0.9 && self.thr > 0.1 && self.t - self.last_tc_log > 1.0 {
                    self.last_tc_log = self.t;
                    println!("TC cutting to {:.0}% (slip ratio {:.2}, slip angle {:.1} deg) - T turns it off", self.tc_mult * 100.0, sr, al.to_degrees());
                }
            } else {
                self.tc_mult = 1.0;
            }
            let keep = (self.cg, self.q, self.c);
            // the aero step (FUN_14253c350), once a 3 ms step as the game
            // runs it: the wing controllers, then the wings' and points'
            // forces, held over the substeps (the game's relative forces go
            // into ODE once a step). EVOVIEW_AERO_XC_OLD=1: both each substep
            if !crate::lapsim::aero_xc_old() {
                self.step_wings();
                self.aero_hold = self.aero_game();
            }
            self.script_step(ground);
            let ns = self.sub_n;
            for si in 0..ns {
                if let Some(st) = self.surf_stat.as_mut() {
                    st.v_prev = self.v.length();
                }
                self.sub_i = si;
                self.substep(ground, DT / ns as f32);
                // the car's speed change over the substep, a quarter to each
                // tyre on the ground's surface
                if let Some(st) = self.surf_stat.as_mut() {
                    let dv = (self.v.length() - st.v_prev) as f64 / 4.0;
                    for c in self.c.iter().filter(|c| c.on_ground) {
                        st.by_surf.entry(c.surf).or_default().3 += dv;
                    }
                }
            }
            if let Some(st) = self.surf_stat.as_mut() {
                if self.v.length() > 30.0 / 3.6 && !self.c.iter().any(|c| c.on_ground) {
                    st.air_steps += 1;
                    st.air_run += DT;
                    st.air_max = st.air_max.max(st.air_run);
                } else {
                    st.air_run = 0.0;
                }
                st.vy_max = st.vy_max.max(self.v.y);
            }
            if let Some(mut ev) = self.ev.take() {
                ev.step(self, ground);
                self.ev = Some(ev);
            }
            // never let one bad step poison the car: back to the last good
            // state, at rest. Before the road effects, and everything that
            // carries a value step to step with it: the effects' distance,
            // the rack torque sum and the links' hubs stayed NaN for good
            // (the wheel limp, the car frozen until a pit reset)
            if !(self.cg.is_finite() && self.v.is_finite() && self.w.is_finite() && self.q.is_finite()) {
                (self.cg, self.q, self.c) = keep;
                self.v = Vec3::ZERO;
                self.w = Vec3::ZERO;
                for c in self.c.iter_mut() {
                    c.xv = 0.0;
                    c.omega = 0.0;
                }
                self.acc_prev = Vec3::ZERO;
                self.fx_v = Vec3::ZERO;
                self.mz_sum = 0.0;
                self.mz_n = 0;
                self.mz_front = 0.0;
                self.ffb_fx = Default::default();
                let rest = [0, 1, 2, 3].map(|k| self.x_static[k] - self.x_ref[k]);
                if let Some(l) = self.links.as_mut() {
                    l.reset(self.cg, self.q, rest);
                }
            }
            // the FFB's road effects at the game's rate (fn 0x14222d4f0):
            // the strongest kerb and the most slip under a loaded tyre
            let up_g = ((self.v - self.fx_v) / DT / 9.806).dot(self.up());
            self.fx_v = self.v;
            let abs = self.abs_on && self.abs.as_ref().map_or(false, |a| a.active);
            let tyres = self.c.map(|c| (c.fz, ground.vibration(c.surf), c.nd));
            let fi = crate::ffb::FxIn::from_tyres(self.v.length(), up_g, abs, &tyres);
            self.ffb_fx.step(&fi, DT);
            self.fx_in = fi;
        }
    }

    fn controls(&mut self, c: &Controls, dt: f32) {
        let idle = Controls::default();
        let c = if crate::envc::is_set!("EVOVIEW_RIG_IDLE") { &idle } else { c };
        let approach = |v: &mut f32, t: f32, rate: f32| *v += (t - *v).clamp(-rate * dt, rate * dt);
        self.hb = c.handbrake_v.unwrap_or(if c.handbrake { 1.0 } else { 0.0 });
        if !c.pad {
            self.pad_assist.rest();
        }
        if c.analog {
            // pedals are pedals: no keyboard ramp
            self.thr = c.throttle;
            self.brk = c.brake;
        } else {
            approach(&mut self.thr, c.throttle, 8.0);
            approach(&mut self.brk, c.brake, 10.0);
        }
        if self.script.as_ref().is_some_and(|s| s.steers()) {
            // the script steers the wheels; it gets the steering wheel itself
            let t = c.wheel_deg.map_or(c.steer, |w| w / self.phys.steer_lock_deg.max(1.0)).clamp(-1.0, 1.0);
            if c.analog || c.wheel_deg.is_some() {
                self.script_steer = t;
            } else {
                approach(&mut self.script_steer, t, if t == 0.0 { 4.0 } else { 1.8 });
            }
            self.steer = self.script_steer * self.max_steer;
        } else if let Some(wd) = c.wheel_deg {
            // the wheel turns the road wheels through the car's own ratio
            self.steer = (wd / self.steer_ratio).to_radians().clamp(-self.max_steer, self.max_steer);
        } else if c.pad && (c.analog || self.pad_assist.p.on) {
            // a stick (or the arrow keys; those keep their own path with
            // EVOVIEW_PAD_ASSIST=0) asks for front slip, not for an angle
            // (padassist.rs)
            let k = self.pad_kin();
            self.steer = self.pad_assist.step(c.steer, &k, dt);
        } else if c.analog {
            self.steer = c.steer * self.max_steer;
        } else {
            let vx = self.speed().abs();
            let speed_k = (1.0 / (1.0 + (vx / 25.0).powi(2))).max(0.25);
            approach(&mut self.steer, c.steer * self.max_steer * speed_k, 2.5);
        }
        self.gearbox(c, dt);
        self.launch_control(c, dt);
    }

    /// The launch control's step (evophys::LaunchCtl): after the inputs
    /// and the auto-clutch, ahead of TC and the engine, as the car step
    /// calls it. HOLD_RPM opens the clutch; in LAUNCH the auto-clutch
    /// stands aside (FUN_14268e8d0 returns early on state 2, its value
    /// left at 1), so the clutch is the launch control's or the driver's.
    fn launch_control(&mut self, c: &Controls, dt: f32) {
        let Some(mut lc) = self.lc.take() else { return };
        let sh = self.driven();
        let (mut sr, mut n) = (0.0f32, 0);
        for k in 0..4 {
            if sh[k] > 0.0 {
                sr += self.c[k].sr;
                n += 1;
            }
        }
        let inp = crate::evophys::LcIn {
            gear: self.gear,
            pit_limiter: false,
            throttle: self.thr,
            brake: self.brk,
            steer: if self.max_steer > 0.0 { self.steer / self.max_steer } else { 0.0 },
            kmh: self.v.length() * 3.6,
            rpm: self.engine_w * 60.0 / std::f32::consts::TAU,
            ratio: self.ratio(),
            radius: self.radius(2),
            slip: if n > 0 { sr / n as f32 } else { 0.0 },
            // the engine's full-throttle torque at these revs (engine+0x290:
            // the 'on' side of its throttle mix, so not zero in the cut)
            torque: self.phys.engine_torque(self.engine_w * 60.0 / std::f32::consts::TAU, 1.0).unwrap_or(0.0),
            peak_torque: self.peak_torque,
            has_ers: self.ers.is_some(),
            dt,
        };
        let o = lc.step(&inp);
        if o.cut {
            self.lc_cut = lc.cut_steps as f32 * DT;
        }
        self.lc_gas = o.gas;
        if let Some(e) = self.ers.as_mut() {
            e.lc_override = o.ers;
        }
        let x = match lc.state {
            1 => Some(o.clutch.unwrap_or(0.0)),
            2 => {
                self.ac_value = 1.0;
                Some(o.clutch.unwrap_or_else(|| c.clutch.map_or(1.0, |p| 1.0 - p.clamp(0.0, 1.0))))
            }
            _ => None,
        };
        if let Some(x) = x {
            self.clutch_in = x;
            self.clutch_e = self.clutch_curve(x);
        }
        self.lc = Some(lc);
    }

    /// clutch engagement for a clutch input (1 engaged): the data's curve,
    /// else the game's default shape
    fn clutch_curve(&self, x: f32) -> f32 {
        if self.cl.curve.is_empty() {
            let x = x.clamp(0.0, 1.0);
            x.powf((std::f32::consts::PI * x).cos() * 0.7 + 1.3)
        } else {
            (rate_curve(&self.cl.curve, x * 100.0) * 0.01).clamp(0.0, 1.0)
        }
    }

    fn gear_ratio(&self, g: i32) -> f32 {
        match g {
            0 => 0.0,
            g if g < 0 => -self.reverse * self.final_drive,
            g => self.gears[(g as usize - 1).min(self.gears.len() - 1)] * self.final_drive,
        }
    }

    /// Ask for gear `to` with the paddles / sequential lever (FUN_1422e1a10
    /// up, FUN_1422e1510 down): the box sits in neutral for the change's
    /// time (gear_up_time / gear_dn_time, 100 / 150 ms when 0) - a DCT
    /// blends the ratios instead; an upshift cuts the gas for
    /// auto_cut_off_time. Refuses a downshift that would over-rev (the
    /// DownshiftProtection: every non-H box unless its data turns it off,
    /// H boxes never), neutral from 1st above 2 km/h with lockN, and
    /// reverse while rolling forward.
    fn request(&mut self, to: i32) {
        let to = to.clamp(-1, self.gears.len() as i32);
        if to == self.gear || self.shift.is_some() {
            return;
        }
        let up = to > self.gear;
        let protect = !self.gb.shifter && (!self.gb.protect_msg || self.gb.protect);
        if !up && to > 0 && protect {
            if self.dsp_old {
                let rpm = (self.driven_omega() * self.gear_ratio(to)).abs() * 60.0 / std::f32::consts::TAU;
                if rpm > self.limiter + self.gb.protect_overrev.max(0.0) {
                    return;
                }
            } else if self.dsp_refuses(to) {
                return;
            }
        }
        if to < 0 && self.speed() > 2.0 {
            return;
        }
        if to == 0 && self.gear == 1 && self.gb.lock_n && self.speed().abs() * 3.6 > 2.0 {
            return;
        }
        let t = if up {
            if self.gb.up_time > 0.0 { self.gb.up_time } else { 100.0 }
        } else if self.gb.dn_time > 0.0 {
            self.gb.dn_time
        } else {
            150.0
        } * 0.001;
        self.shift = Some((to, t, up));
        self.shift_from = self.gear;
        self.shift_len = t;
        self.gear_event(up);
        if up {
            self.cut_left = self.gb.cut_time.max(0.0) * 0.001;
        } else if self.clutch_in > 0.1 {
            // AutoBlip's OnGearRequestEvent (20261209 FUN_14268f0b0): a
            // downshift with the clutch above 0.1 sets the blip's clock
            self.blip_t = Some(0.0);
        }
    }

    /// The downshift protection's refusal (`game_dsp_rpm`, 20261209
    /// FUN_1425430d0): the lower gear's revs at the end of the change, on
    /// the driven pair's spin projected along its deceleration, past the
    /// limiter + the data's overrev (both ints in the game).
    fn dsp_refuses(&self, to: i32) -> bool {
        let (a, b) = if self.front_share >= 0.999 { (0, 1) } else { (2, 3) };
        let t = if self.gb.dn_time > 0.0 { self.gb.dn_time } else { 150.0 } * 0.001;
        let rpm = game_dsp_rpm([self.c[a].omega, self.c[b].omega], [self.dsp_dw[a], self.dsp_dw[b]], t, self.gear_ratio(to));
        rpm > (self.limiter as i32 + self.gb.protect_overrev as i32) as f32
    }

    /// Whether the auto-blip works for this car now: the box electronic, or
    /// the player's assist (car+0x78e8) - a bot driving the car has the
    /// game AI driver's, which is on (AIDriverHybrid, 20260907 FUN_142261c30
    /// sets car+0x78e8 = 1; so does every assist preset but PRO)
    fn blip_assist(&self) -> bool {
        self.assists.blip || (self.bot_now && self.bot_blip)
    }

    /// Whether the automatic box shifts as the game's auto-gear assist does
    /// (the car has AutoShifterData with an up rpm); EVOVIEW_AUTOSHIFT_OLD=1
    /// keeps evoview's own limiter-based shift points.
    fn game_autoshift(&self) -> bool {
        self.gb.autoshifter && self.gb.as_up > 0.0 && !crate::envc::is_set!("EVOVIEW_AUTOSHIFT_OLD")
    }

    /// The game's auto-gear assist, one step (Sept fn 0x1424054d0, Dec
    /// 0x142696ec0, object car+0x7990 Sept / +0x7560 Dec; init 0x142405490 /
    /// 0x142696e80). Shift points are road speeds: the speed at which the
    /// engine would turn `up` rpm in this gear on the rear tyre's radius x
    /// 0.95 (fn 0x1422e5c70). With the box idle and the clutch in (> 0.99):
    /// up when faster than that, on gas > 0.2, below top gear, the gas-cut
    /// timer run out, the driven axle's normalised slip at most
    /// slipThreshold (or under 5 m/s) and not oversteering (the step's
    /// |a_RL + a_RR| - |a_FL + a_FR| at most 5 deg, or under 5 m/s); the
    /// timer is then set to gasCutoffTime, which the box's own
    /// auto_cut_off_time replaces when the car has one (fn 0x1422e1a10).
    /// Down from 2nd and up, clutch > 0.85, not oversteering, timer run
    /// out, when slower than the speed of (this ratio / the next lower) x up
    /// - margin rpm, i.e. margin below where an upshift into this gear
    /// lands. Under 2 m/s off the gas (< 0.1) it drops a gear a step down
    /// to 1st. evoview keeps its own reverse / neutral handling around it.
    fn auto_gear_game(&mut self) {
        let gi = self.gear + 1; // the game's index: 0 R, 1 N, 2 1st
        let n = self.gears.len() as i32 + 2;
        let v = self.speed().abs();
        let gas = self.thr;
        let clutch = self.clutch_in;
        let up = self.gb.as_up;
        let r = self.tyre[1].map_or(0.33, |t| t.radius) * 0.95;
        let ratio = self.gear_ratio(self.gear).abs().max(1e-6);
        let to_v = |rpm: f32| rpm / ratio * r * std::f32::consts::TAU / 60.0;
        // the driven axle's normalised slip (fn 0x142402620: the fronts on
        // a front-driven car, else the rears)
        let nd = if self.front_share >= 0.999 { self.c[0].nd.max(self.c[1].nd) } else { self.c[2].nd.max(self.c[3].nd) };
        let spin = nd > self.gb.as_slip && v > 5.0;
        let oversteering = self.oversteer.to_degrees() > 5.0 && v > 5.0;
        let mut went_up = false;
        // (diagnostic) EVOVIEW_AUTOGEAR_LOG=1: why it holds a gear at the
        // limiter, once a second there
        if crate::envc::is_set!("EVOVIEW_AUTOGEAR_LOG") && self.rpm > self.limiter * 0.97 && (self.t / 1.0).floor() != ((self.t - DT) / 1.0).floor() {
            println!("AUTOGEAR t {:.2} gear {} v {v:.1} up at {:.1} gas {gas:.2} clutch {clutch:.3} oversteer {:.1} deg cut {:.3} slip {nd:.3} (max {:.3}) shift {:?}", self.t, self.gear, to_v(up), self.oversteer.to_degrees(), self.cut_left, self.gb.as_slip, self.shift.map(|s| s.0));
        }
        if clutch > 0.99 {
            // an AC1 car also by its revs, as AC1 does, once the clutch has
            // them: the GT-R's fronts (AWD2) spun the engine to its limiter a
            // hair under the road speed and it sat in 1st. (A slipping
            // clutch's revs say nothing: the T-180s hunted 1 - 2 - 1 on them)
            let revs = self.phys.source.starts_with("ac1:") && self.rpm > up * 0.98
                && (self.driven_omega() * ratio * 60.0 / std::f32::consts::TAU / self.rpm.max(1.0) - 1.0).abs() < 0.08
                // (nor into a gear the road is far too slow for: an F1 car
                // spinning its wheels was in 8th at 80 km/h)
                && self.gears.get(self.gear as usize).is_some_and(|n| v > to_v(up) * 0.35 * self.gears[self.gear as usize - 1] / n.max(1e-3));
            if gi < n - 1 && gas > 0.2 && !oversteering && self.cut_left <= 0.0 && (to_v(up) < v && !spin || revs && v > 5.0) {
                self.request(self.gear + 1);
                if self.shift.is_some() {
                    self.auto_up_t = self.t;
                    went_up = true;
                    if self.gb.cut_time == 0.0 {
                        self.cut_left = self.gb.as_gas_cut;
                    }
                }
            }
            if !went_up && gi >= 3 && clutch > 0.85 && !oversteering && self.cut_left <= 0.0 {
                let down = ((self.gears[self.gear as usize - 1] / self.gears[self.gear as usize - 2]) * up - self.gb.as_margin) as i32 as f32;
                // (AC1's box goes down by the engine's revs: by the road's
                // alone, cars that spin their tyres in 2nd - the drift cars -
                // went 1-2-1 at 35 km/h for good. And not in the second after
                // going up on the gas: the clutch is still biting)
                let ac1_holds = self.phys.source.starts_with("ac1:") && gas > 0.5 && (self.rpm > down || self.t - self.auto_up_t < 1.0);
                if v < to_v(down) && !ac1_holds {
                    self.request(self.gear - 1);
                }
            }
        }
        if !went_up && self.shift.is_none() && v < 2.0 && gas < 0.1 && self.cut_left <= 0.0 && gi > 2 {
            self.request(self.gear - 1);
        }
    }

    /// Whether the car clutches through gear changes by itself: an H-gate
    /// car follows the player's auto-clutch assist, any other the car's own
    /// useOnChanges (the assist only overrides when is_shifter_supported,
    /// car+0x1068 - str__Creating player car controller / assists apply).
    /// Stopped under EngineData minimum: the starter would crank it. A
    /// driver bot's cue - pressing with the revs above it would switch the
    /// engine off (`starter`, state 3).
    pub fn needs_starter(&self) -> bool {
        !self.running && self.engine_w * 60.0 / std::f32::consts::TAU <= self.min_rpm()
    }

    /// The revs at or under which the engine makes no power: EngineData
    /// `minimum` as the data has it (the game, FUN_14262f160); with
    /// EVOVIEW_IDLE_HOLD_OLD=1 / EVOVIEW_START_OLD=1 evoview's idle (the
    /// same, floored at 500 rpm)
    fn min_rpm(&self) -> f32 {
        if idle_hold_old() || start_old() { self.idle } else { self.minimum }
    }

    /// A crash killed the engine and EVOVIEW_ENGINE_DEAD_OLD=1 keeps it off.
    fn dead_stops(&self) -> bool {
        self.damage.engine_dead && engine_dead_old()
    }

    /// The ignition switch, as the game's (20261209 FUN_14262e850, 20260907
    /// FUN_14237ce50): off at once; on, the engine is live (engine+0x46c)
    /// after EngineData ignitionTimeS (the countdown at +0x464, run at the
    /// end of the engine step). The game calls it from its realtime
    /// controller (the car state's ignition) and the AI driver alone.
    pub fn ignition(&mut self, on: bool) {
        if !on {
            self.ign_on = false;
            self.ign_timer = -1.0;
        } else if self.ign_timer < 0.0 {
            self.ign_timer = self.phys.ignition_time;
        }
    }

    /// The starter button, as the game's. A press (the car's request flag,
    /// car+0x95c0) holds the starter for 0.3 s (car+0x95b8; 20260907
    /// car+0x9730 = 0.3 in the car's ctor): 20261209 FUN_142478b20 counts it
    /// down and passes "held" to the engine's starter state machine
    /// FUN_14262f7f0 (20260907 FUN_14237dce0) every step:
    ///   live = ignition on and rpm > EngineData minimum
    ///   0 idle:     held -> cranking (+0x380); to 3 if live, else 1
    ///   1 cranking: held -> keep cranking; released -> 2 if live, else 0
    ///   2 started:  held -> 4, switched off (+0x381); live -> 0 and the
    ///               ignition countdown cancelled
    ///   3 pressed while live -> 4, switched off
    ///   4 off:      switched off until the revs are under 350 rpm, then 0
    /// So a press with the engine running switches it off. The engine step
    /// (20261209 FUN_14262f160, 20260907 FUN_14237cf20) then gives, below
    /// `minimum` with the ignition on, the starter's torque (EngineData f20,
    /// engine+0x1e0) while cranking and -0.05 x rpm otherwise; ignition off
    /// or switched off: -0.01 x rpm. The engine is live again as soon as the
    /// revs pass `minimum` - there is no other start condition, and nothing
    /// restarts the player's engine by itself (the AI driver's flag
    /// engine+0x382 cranks whenever it is under `minimum`, AIDriverEvo
    /// ctor 20261209 FUN_1424c2110).
    fn starter(&mut self, press: bool, dt: f32) {
        if press {
            self.st_hold = 0.3;
        }
        if self.st_hold > 0.0 {
            self.st_hold -= dt;
        }
        let held = self.st_hold > 0.0;
        let rpm = self.engine_w * 60.0 / std::f32::consts::TAU;
        let live = self.ign_on && rpm > self.min_rpm();
        self.st_crank = false;
        self.st_off = false;
        match self.st_state {
            0 => {
                if held {
                    self.st_crank = true;
                    self.st_state = if live { 3 } else { 1 };
                }
            }
            1 => {
                if held {
                    self.st_crank = true;
                } else {
                    self.st_state = if live { 2 } else { 0 };
                }
            }
            2 => {
                if held {
                    self.st_state = 4;
                    self.st_off = true;
                } else if live {
                    self.st_state = 0;
                    self.ign_timer = -1.0;
                }
            }
            3 => {
                self.st_state = 4;
                self.st_off = true;
            }
            _ => {
                self.st_off = true;
                if rpm < 350.0 {
                    self.st_state = 0;
                }
            }
        }
        // switched off, or the ignition off: no power from this step on
        if self.running && (!self.ign_on || self.st_off) {
            self.running = false;
            self.stalled_for = 0.0;
        }
    }

    fn changes_auto(&self, pedal: bool) -> bool {
        if self.gb.shifter { self.assists.clutch_changes || (!pedal && kb_clutch()) } else { self.cl.auto_on_changes }
    }

    /// OnGearRequestEvent (FUN_1423fc650): with the auto-clutch working
    /// changes and the clutch engaged, play the direction's profile.
    fn gear_event(&mut self, up: bool) {
        let prof = if up { &self.cl.up_profile } else { &self.cl.down_profile };
        if self.changes_auto(self.pedal_mapped) && self.ac_value > 0.01 && !prof.is_empty() {
            self.ac_prof = Some((up, 0.0));
        }
    }

    fn gearbox(&mut self, c: &Controls, dt: f32) {
        if c.shift_up || c.shift_down || c.h_gear.map_or(false, |g| g != 0) {
            self.manual = true;
        }
        // the DRS shuts on the brakes, an AC1 car's in a fast turn too
        let limit = self.aero_maps.as_ref().map_or(0.0, |m| m.drs_g);
        if self.drs_open && (c.brake > 0.05 || (limit > 0.0 && self.ctrl_inputs().0[3].abs() > limit)) {
            self.drs_open = false;
        }
        // EVOVIEW_DRS=1 (captures): open above 120 km/h on the gas, no key
        static HOLD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if !self.drs_open && self.drs.is_some() && c.throttle > 0.9 && self.speed() > 33.0 && *HOLD.get_or_init(|| crate::envc::var("EVOVIEW_DRS").is_ok_and(|v| v == "1")) {
            self.drs_open = true;
        }
        if start_old() {
            if c.starter && !self.running && !self.dead_stops() {
                self.crank = 1.0;
            }
        } else {
            self.starter(c.starter, dt);
        }
        // a change in progress
        if let Some((to, t, up)) = self.shift {
            let t = t - dt;
            if t <= 0.0 {
                self.gear = to;
                self.shift = None;
            } else {
                self.shift = Some((to, t, up));
            }
        }
        self.cut_left = (self.cut_left - dt).max(0.0);
        // the blip profile's x is in ms, as is the car clock the game times
        // it on (its length tracks gear_dn_time). The game's clock runs on
        // past the change (`game_blip`); EVOVIEW_BLIP_OLD=1 ends it with
        // the change
        if let Some(t) = self.blip_t {
            let end = self.gb.blip.last().map_or(0.0, |p| p.0) * 0.001;
            self.blip_t = if self.blip_old {
                (self.shift.is_some() && t + dt <= end).then_some(t + dt)
            } else {
                (t + dt < end).then_some(t + dt)
            };
        }
        // the driven pair's spin and its change over the last step, for
        // the downshift protection (the drivetrain keeps the previous
        // step's spin per wheel, 20260907 FUN_1422e7c20)
        for k in 0..4 {
            self.dsp_dw[k] = (self.c[k].omega - self.dsp_w[k]) / dt.max(1e-6);
            self.dsp_w[k] = self.c[k].omega;
        }
        let vx = self.speed();
        // the gear is the player's unless the auto-gear assist is on (Josh's
        // is off); the autopilot shifts for itself, as the game's AI does
        let automatic = (self.auto_box || self.assists.gear || c.auto_box) && !self.manual;
        self.auto_now = automatic;
        self.bot_now = self.auto_box || c.auto_box;
        // an H lever only on a car that has a gate (is_shifter_supported,
        // FUN_142405a40); any other takes the paddles
        match (automatic, c.h_gear.filter(|_| self.gb.shifter)) {
            // H-pattern (FUN_1422e5c90, every step): neutral always goes in;
            // a gear goes in unless clutch engagement x the rpm gap across
            // it x (1 + (gas - 1) x controls_window_gain) reaches
            // valid_shift_rpm_window - it then stays where it was (neutral,
            // the lever having passed through it) until the clutch or the
            // revs let it in. No gear event: no clutch profile, no blip.
            (false, Some(g)) => {
                let g = g.clamp(-1, self.gears.len() as i32);
                self.h_prev = Some(g);
                if self.shift.is_some() {
                    // a paddle change in progress finishes first
                } else if g == 0 {
                    self.gear = 0;
                    self.missed = false;
                } else if g != self.gear {
                    let w_in = self.driven_omega() * self.gear_ratio(g);
                    let gap = (self.engine_w - w_in).abs() * self.clutch_e;
                    let need = gap * (1.0 + (self.thr - 1.0) * self.gb.window_gain) * 60.0 / std::f32::consts::TAU;
                    let window = self.shift_window_now;
                    if need < window {
                        self.gear = g;
                        self.missed = false;
                    } else {
                        self.missed = true;
                        // the grind wears the box: the window shrinks (the
                        // game's world+0x3b8 damage rate: evoview's)
                        if window > 0.0 && self.damage.rate > 0.0 && crate::envc::var_os("EVOVIEW_NO_GEAR_DAMAGE").is_none() {
                            self.shift_window_now = (window - self.gb.damage_window * 0.003 * self.damage.rate).max(0.0);
                        }
                    }
                } else {
                    self.missed = false;
                }
            }
            // paddles (sequential)
            (false, None) => {
                if c.shift_up {
                    self.request(self.gear + 1);
                }
                if c.shift_down {
                    self.request(self.gear - 1);
                }
            }
            // automatic (the auto-gear assist, EVOVIEW_AUTO_SHIFT, autopilot)
            (true, _) => {
                if vx.abs() < 0.5 && c.brake > 0.5 && c.throttle < 0.1 && self.gear > 0 {
                    self.gear = -1;
                }
                if self.gear < 0 && c.throttle > 0.1 && vx > -0.5 {
                    self.gear = 1;
                }
                if self.gear == 0 && self.shift.is_none() {
                    self.gear = 1;
                }
                if let Some(k) = c.ai_gear.filter(|_| self.gear > 0) {
                    if k != 0 && (k > 0 || self.gear > 1) {
                        self.request(self.gear + k);
                    }
                } else if self.gear > 0 && self.shift.is_none() && self.game_autoshift() {
                    self.auto_gear_game();
                } else if self.gear > 0 && self.shift.is_none() {
                    let wheel = self.driven_omega().abs() * 60.0 / std::f32::consts::TAU;
                    // up on the wheel side's revs (a free-revving engine with
                    // the clutch open must not count); down only once the
                    // current gear bogs - a spinning launch otherwise shifts
                    // 1-2-1 forever, the clutch open through every change
                    let road = (self.speed().abs() / self.tyre[1].map_or(0.33, |t| t.radius).max(0.1)) * 60.0 / std::f32::consts::TAU;
                    // (the box input's revs: with a twisting driveline the
                    // wheels swing about them, and the hop after a clutch
                    // dump read as the limiter - up at 17 km/h, 1-2-1 again)
                    let twist = self.torsion.as_ref().map_or(0.0, |t| t.root()) * 60.0 / std::f32::consts::TAU;
                    let cur = (wheel * self.gear_ratio(self.gear).abs() + twist).max(road * self.gear_ratio(self.gear).abs());
                    if cur > self.limiter * 0.95 && (self.gear as usize) < self.gears.len() {
                        self.request(self.gear + 1);
                        self.auto_up_t = self.t;
                    } else if self.gear > 1 {
                        let down = self.gears[self.gear as usize - 2] * self.final_drive;
                        if road * down < self.limiter * 0.6 && cur < (self.idle * 1.3).max(self.limiter * 0.25) {
                            self.request(self.gear - 1);
                        } else if self.speed().abs() > 8.0 && !crate::trackdrive::downshift_old()
                            // (nor in the second after going up on the gas:
                            // a twisting driveline's wheels swing below the
                            // road's revs as the clutch bites, and the box
                            // went 1-2-1 at 42 km/h for good - 288 GTO)
                            && !(self.torsion.is_some() && c.throttle > 0.5 && self.t - self.auto_up_t < 1.0)
                            && cur * self.gear_ratio(self.gear - 1) / self.gear_ratio(self.gear).max(1e-3) < self.limiter * crate::trackdrive::downshift_at()
                            && cur < self.limiter * 0.7 {
                            // rolling: down once the lower gear is back under
                            // 80 % of the limiter (up at 95 %), as a driver.
                            // Measured on the same revs as the upshift (the
                            // tyre's data radius read low, so 1-2-1 hunted)
                            // would - not only when the engine bogs. Keyed
                            // on the road speed (no wheelspin), above 29 km/h
                            // (a spinning launch would shift 1-2-1); and not
                            // with the wheels spinning up the revs (a
                            // downshift then snaps the rear round)
                            self.request(self.gear - 1);
                        }
                    }
                }
            }
        }
        // the clutch: the driver's pedal, or the game's auto-clutch
        // (decoded: L:/evoview_work/q/SPEC_AUTOCLUTCH.md)
        let pedal = c.clutch.map(|p| 1.0 - p.clamp(0.0, 1.0));
        self.script_pedal = c.clutch.map_or(0.0, |p| p.clamp(0.0, 1.0));
        self.script_keys = c.script;
        self.pedal_mapped = pedal.is_some();
        let rpm = self.engine_w * 60.0 / std::f32::consts::TAU;
        let kmh = self.speed().abs() * 3.6;
        let mut auto: Option<f32> = None;
        // a shift profile, only while rolling (FUN_1423fcc70)
        if let Some((up, t)) = self.ac_prof {
            let prof = if up { &self.cl.up_profile } else { &self.cl.down_profile };
            if kmh > 5.0 {
                let v = rate_curve(prof, t).clamp(0.0, 1.0);
                let end = prof.last().map_or(0.0, |p| p.0);
                self.ac_prof = (t + dt <= end).then_some((up, t + dt));
                self.ac_value = v;
                auto = Some(v);
            } else {
                self.ac_prof = None;
            }
        }
        // launches (FUN_1423fc890): on when the car forces it, the player's
        // auto-clutch-on-start assist is on, or nothing is mapped to a clutch
        // (evoview: also with no clutch mapped at all, as the game's player
        // controller starts out - +0x13c4 - unless EVOVIEW_KB_CLUTCH=0)
        let launch = self.cl.auto_forced || self.assists.clutch_start || (pedal.is_none() && kb_clutch());
        if auto.is_none() && launch {
            let lo = self.cl.auto_hold_rpm.filter(|_| self.gear > 1).unwrap_or(self.cl.auto_min_rpm);
            let hi = self.cl.auto_max_rpm.max(lo + 1.0);
            // the window in R / 1st, the anti-stall in the other gears
            // (`auto_clutch_rpm`)
            self.ac_value = auto_clutch_rpm(self.ac_value, self.gear, rpm, kmh, self.thr, lo, hi, dt, autoclutch_rate_old());
            // open while held on the brakes at a standstill - unless the
            // automatic box is in reverse, where the brake key is the gas
            // (it held the clutch open: no car could back out of a wall)
            if self.brk > 0.2 && kmh < 5.0 && !(self.gear < 0 && self.auto_now) {
                self.ac_value = 0.0;
            }
            self.ac_value = self.ac_value.clamp(0.0, 1.0);
            auto = Some(self.ac_value);
        } else if auto.is_none() {
            self.ac_value = pedal.unwrap_or(1.0);
        }
        // the auto-clutch writes car+0x3e0 over the pedal: on a forcedOn car
        // (every DCT / GT paddle car) the pedal does nothing at all
        let x = match (auto, pedal) {
            (Some(a), Some(p)) if pedal_dips() => a.min(p),
            (Some(a), _) => a,
            (None, Some(p)) => p,
            (None, None) => 1.0,
        };
        // (the T-180s' script opens it while the car slides backwards)
        let mut x = x.min(self.script.as_ref().map_or(1.0, |s| s.push.clutch));
        self.ai_grip = c.ai_grip;
        if let Some(p) = c.launch {
            self.ac_value = p;
            x = p;
        }
        if c.hold {
            // (the auto-clutch closes from open when the lights go out)
            self.ac_value = 0.0;
            x = 0.0;
        }
        self.clutch_in = x;
        self.clutch_e = self.clutch_curve(x);
    }

    /// The dynamic controllers' inputs (CtrlInputs), from this step's state.
    fn ctrl_inputs(&self) -> crate::evophys::CtrlInputs {
        let mut i = [0.0f32; 33];
        let r = self.rot();
        let a = r.inverse() * self.acc_prev / 9.81;
        let deg = 57.29578f32;
        let sa = |k: usize| self.c[k].alpha.abs() * deg;
        let sr = |k: usize| self.c[k].sr.abs();
        let w = |k: usize| self.c[k].omega.abs();
        i[1] = self.brk;
        i[2] = self.thr;
        i[3] = a.x;
        i[4] = a.z;
        // the steer inputs in the game's sign, + turning right (the car's
        // steer input car+0x3dc that FUN_1422386b0 copies to the inputs
        // block; ours is + left). The AWD cars' steer_left_clutch curves
        // close the left clutch for + steer: torque to the outer wheel
        let ss = if ctrl_steer_old() { 1.0 } else { -1.0 };
        i[5] = ss * if self.max_steer > 0.0 { self.steer / self.max_steer } else { 0.0 };
        // the car's speed whatever way it goes: car+0x8d94 = |v|, set in the
        // car step (20261209 0x14247c0da), read by the getter 0x142467ec0.
        // (Its forward part, as before, fell to 0 in a slide: active aero
        // and rear steer went to their standstill settings)
        i[6] = self.v.length() * 3.6;
        i[7] = self.gear as f32;
        i[10] = (sa(0) + sa(1)) * 0.5;
        i[11] = (sa(2) + sa(3)) * 0.5;
        i[12] = sa(0).max(sa(1));
        i[13] = sa(2).max(sa(3));
        i[14] = i[11] - i[10];
        let wf = (w(0) + w(1)) * 0.5;
        i[15] = if wf != 0.0 { (w(2) + w(3)) * 0.5 / wf } else { 0.0 };
        i[16] = ss * self.steer * deg * self.steer_ratio;
        i[18] = self.rpm;
        i[19] = ss * self.steer * deg;
        let (fl, fr) = (self.c[1].fz + self.c[3].fz, self.c[0].fz + self.c[2].fz);
        if fl + fr > 0.0 {
            i[20] = fl / (fl + fr);
            i[21] = fr / (fl + fr);
        }
        i[22] = (self.c[2].x + self.c[3].x) * 500.0;
        i[23] = self.c[3].x * 1000.0;
        i[24] = self.c[2].x * 1000.0;
        i[25] = (sr(0) + sr(1)) * 0.5;
        i[26] = (sr(2) + sr(3)) * 0.5;
        i[27] = sr(0).max(sr(1));
        i[28] = sr(2).max(sr(3));
        // 31: the ERS battery's charge fraction (the ERS's double at +0x78)
        i[31] = self.ers.as_ref().map_or(0.0, |e| e.soc());
        // 32 ErsCoastTorque: the regen torque last step (N m; the 296's
        // EBB curve is symmetric about 0, so its sign does not matter)
        i[32] = self.ers_coast;
        crate::evophys::CtrlInputs(i)
    }

    fn driven(&self) -> [f32; 4] {
        let f = self.front_share;
        [f * 0.5, f * 0.5, (1.0 - f) * 0.5, (1.0 - f) * 0.5]
    }

    fn driven_omega(&self) -> f32 {
        // the shares sum to 1: the drive-weighted mean wheel speed
        let s = self.driven();
        (0..4).map(|k| self.c[k].omega * s[k]).sum::<f32>()
    }

    /// What holds the engine back, in a few words (the library sweep's log).
    pub fn engine_note(&self) -> String {
        format!("gas {:.2} engine {:.2} tc {:.2} cut {:.2} limiter {:?} boost {:.2}", self.thr, self.thr_state, self.tc_mult, self.cut_left, self.lim_cut, self.turbo_boost)
    }

    /// The engine's 3 ms state (FUN_14262e920): the map's response to the
    /// gas and its lag, the limiter's cut, the TC's multiplier and the
    /// launch control's cut, all into the throttle state
    fn engine_state(&mut self, pedal: f32, rpm: f32, dt: f32) {
        let (target, rate_up, rate_dn) = match self.phys.maps.get(self.phys.map_ix) {
            Some(m) => (m.response(pedal, rpm, self.limiter), m.rate_up, m.rate_dn),
            None => (pedal, 1e9, 1e9),
        };
        let k = (dt * if target <= self.thr_state { rate_dn } else { rate_up }).clamp(0.0, 1.0);
        self.thr_state += k * (target - self.thr_state);
        if self.limiter > 0.0 && rpm > self.limiter {
            self.lim_cut = Some(self.phys.limiter_steps() as f32 * DT);
        }
        if let Some(left) = self.lim_cut {
            self.thr_state = 0.0;
            if self.phys.limiter_hysteretic {
                if rpm <= self.limiter - self.phys.limiter_hysteresis {
                    self.lim_cut = None;
                }
            } else {
                let l = left - dt;
                self.lim_cut = if l > 1e-6 { Some(l) } else { None };
            }
        }
        // EVOVIEW_TC_LAG_OLD=1: the TC's multiplier on the throttle only,
        // the lag state left as it was
        if !tc_lag_old() {
            self.thr_state *= self.tc_mult;
        }
        // the launch control's cut (the engine's counter at +0x374: the
        // throttle state zeroed while it runs down)
        if self.lc_cut > 1e-6 {
            self.thr_state = 0.0;
            self.lc_cut -= dt;
        }
    }

    /// The engine for one step (the game's drivetrain engine call
    /// FUN_14254b190 -> engine step FUN_14262e920 -> ICE step FUN_14262f160):
    /// the throttle from the pedal, the torque at the crank. Returns the
    /// torque and the throttle the torque was made at.
    fn engine_step(&mut self, drive_in: f32, rpm: f32, dt: f32) -> (f32, f32) {
        // throttle: the driver's, cut for an upshift, blipped for a downshift,
        // plus the idle hold below idle. Below idle the torque is read at
        // idle: the 296 GT3's map is 0 at half idle, and an engine bogged
        // there sat frozen at full throttle with the clutch open
        // the engine's own throttle (FUN_14237cf20): the map's response
        // curve, its lag, then the limiter - a timed one cuts for
        // limiterCycles 3 ms steps, a hysteretic one until the revs fall
        // hysteresis_RPM below it
        let kmh = self.speed().abs() * 3.6;
        // the game's input gas (the drivetrain's engine call FUN_14254b190):
        // the car's gas - the auto-blip (FUN_14268f300) has already raised it
        // to its profile - cut to gas_cut_off_level while the upshift cut
        // runs above 5 km/h. Both go through the map and its lag below.
        // EVOVIEW_GAS_PIPE_OLD=1: both on the lagged throttle, as before
        let pipe = !gas_pipe_old();
        let blip = if self.blip_old {
            match (self.shift, self.blip_t) {
                (Some((to, _, false)), Some(t)) if to > 0 && kmh >= 5.0 && (self.gb.blip_electronic || self.assists.blip) && !self.gb.blip.is_empty() =>
                    Some(rate_curve(&self.gb.blip, t * 1000.0).clamp(0.0, 1.0)),
                _ => None,
            }
        } else {
            // the game's step (`game_blip`) as a raise of the gas: 0 = none
            let b = game_blip(0.0, kmh, self.shift.map(|s| s.0), self.blip_assist(), self.gb.blip_electronic, self.blip_t.map(|t| t * 1000.0), &self.gb.blip);
            (b > 0.0).then_some(b)
        };
        if self.blip_rec.is_some() {
            let rec = BlipRec { kmh, change_to: self.shift.map(|s| s.0), since_ms: self.blip_t.map(|t| t * 1000.0), assist: self.blip_assist(), gas: drive_in.clamp(0.0, 1.0), blip };
            self.blip_rec.as_mut().unwrap().push(rec);
        }
        let cut = (self.cut_left > 0.0 && kmh > 5.0).then(|| self.gb.gas_cut.max(0.0));
        let mut pedal = drive_in.clamp(0.0, 1.0);
        if pipe {
            if let Some(b) = blip {
                pedal = pedal.max(b);
            }
            // (at 5 km/h or under the cut leaves no gas at all)
            if self.cut_left > 0.0 {
                pedal = cut.map_or(0.0, |c| pedal.min(c));
            }
        }
        // the engine step FUN_14262e920: the map's response (FUN_14262c690,
        // against the limiter as the int the data has), its lag, then the
        // limiter - a timed one cuts for (1000 / limiterCycles) / 3 steps
        // (50 with none; the loader FUN_14262cea0, 20260907 FUN_14237b590),
        // a hysteretic one until the revs fall hysteresis_RPM below it; then
        // the gas multiplier the TC wrote (engine+0x438) goes into the lag
        // state itself
        //
        // The game runs all of this - the map, the lag, the limiter, the TC's
        // multiplier, the turbos' controllers and spool (fixed dt 0.003 in
        // FUN_14262f5a0) - once per 3 ms physics step; the rig's 1.5 ms
        // substeps ran it twice, which made each lag (k = dt x rate,
        // clamped to 1) and each controller filter (k = 0.003 x rate per
        // call) differ and applied the TC cut twice. Here it runs on the
        // first substep of each 3 ms with the game's step and holds between;
        // the torque is still worked out every substep from the revs.
        // EVOVIEW_ENGINE_SUBSTEP_OLD=1: every substep with its own dt
        self.first_sub = self.eng_phase <= 1e-6;
        let tick = engine_substep_old() || self.first_sub;
        let gdt = if engine_substep_old() { dt } else { DT };
        self.eng_phase += dt;
        if self.eng_phase >= DT - 1e-6 {
            self.eng_phase = 0.0;
        }
        if tick {
            self.engine_state(pedal, rpm, gdt);
        }
        let mut throttle = if tc_lag_old() { self.thr_state * self.tc_mult } else { self.thr_state };
        if !pipe {
            // the upshift cut (gas_cut_off_level) above 5 km/h
            if let Some(c) = cut {
                throttle = throttle.min(c);
            }
            // the downshift blip (FUN_1423fd2c0): gas = max(gas, profile(t))
            // while the change runs, above 5 km/h, into a gear; an electronic
            // box always, any other only with the auto-blip assist
            if let Some(b) = blip {
                throttle = throttle.max(b);
            }
        }
        // the coast curve as the data has it (FUN_14237cf20 reads it at the
        // crank's rpm and adds coast x (1 - gas)): positive below the
        // engine's idle on nearly every car - that is what holds its idle,
        // the zero crossing (E46 CSL: +80 N m at 200 rpm, 0 near 930, with
        // the power curve 0 at its 500 rpm minimum). evoview took -|coast|
        // and held the idle with a throttle of its own, which on the E46
        // read power(500) = 0 and sat at 375 rpm forever, full throttle or
        // not. EVOVIEW_COAST_ABS=1: the old -|coast| and idle hold
        let coast_signed = !self.phys.coast.is_empty() && !coast_abs();
        let coast_up = coast_signed && rate_curve(&self.phys.coast, rpm) > 0.0;
        // (the game's engine makes no power under `minimum` - see below -
        // so it has nothing to hold an idle with there)
        let game_idle = !idle_hold_old() && !start_old();
        if self.running && rpm < self.idle && !coast_up && !game_idle {
            // up to full well below idle: capped at 0.35, an engine whose
            // friction outweighs 35 % at idle (Mustang GT3) sat at the stall
            // threshold, 'running' at 240 rpm, forever
            // (clutch open only: a dumped clutch still stalls)
            let cap = if self.clutch_e < 0.3 { 1.0 } else { 0.35 };
            throttle = throttle.max(((self.idle - rpm) / (0.25 * self.idle)).clamp(0.0, cap));
        }
        self.limiter_hit = self.lim_cut.is_some();
        if tick && self.turbo_ctrl.iter().any(|c| c.is_some()) {
            let inp = self.ctrl_inputs();
            for (i, c) in self.turbo_ctrl.iter_mut().enumerate() {
                self.turbo_target[i] = c.as_mut().map(|c| c.step(&inp));
            }
        }
        // the wastegate controllers, in the same loop in the game
        // (FUN_14237da90: an entry flagged wastegate writes turbo+0x90)
        if tick && self.wg_ctrl.iter().any(|c| c.is_some()) {
            let inp = self.ctrl_inputs();
            for (i, c) in self.wg_ctrl.iter_mut().enumerate() {
                if let Some(c) = c.as_mut() {
                    self.wastegate[i] = c.step(&inp);
                }
            }
        }
        if self.fuel_l <= 0.0 && self.fuel0 > 0.0 {
            throttle = 0.0;
        }
        // the turbos spool through their lag filters every step, with the
        // engine's gas (0 while it is off) and rpm (FUN_14237da90 ->
        // FUN_1424b1200); the torque reads the filtered boost.
        // EVOVIEW_TURBO_LAG_OLD=1: the old instantaneous boost
        let lag = !crate::carphys::turbo_lag_old() && !self.phys.turbos.is_empty();
        if lag && tick {
            let dt = gdt;
            let gas = if self.running { throttle } else { 0.0 };
            let mut sum = 0.0;
            for (i, t) in self.phys.turbos.iter().enumerate() {
                let mb = match self.turbo_target.get(i).copied().flatten() {
                    Some(x) => x.max(0.0),
                    None => t.static_target(rpm, gas),
                };
                sum += t.step_lag(&mut self.turbo_state[i], gas, rpm, dt, mb, self.wastegate[i]);
            }
            self.turbo_boost = self.script.as_ref().and_then(|s| s.push.boost).unwrap_or(sum);
        }
        let on = if !self.running {
            0.0
        } else if lag {
            self.phys.engine_torque_boost(rpm.max(self.min_rpm()), throttle, self.turbo_boost).unwrap_or(400.0 * throttle)
        } else {
            self.phys.engine_torque_with(rpm.max(self.min_rpm()), throttle, &self.turbo_target).unwrap_or(400.0 * throttle)
        };
        // a script's engine torque stands in for the curve (carscript.rs)
        let on = match self.script.as_ref().filter(|_| self.running).map(|s| (s.push.engine, s.push.extra)) {
            Some((e, extra)) => e.unwrap_or(on) + extra,
            None => on,
        };
        // the ERS: deploy torque on top of the engine's, regen with its coast
        let (ers_deploy, ers_regen) = if self.ers.is_some() {
            let inp = self.ctrl_inputs();
            let (fw, load) = (0.5 * (self.c[0].omega + self.c[1].omega), [self.c[1].fz, self.c[0].fz]);
            let (idle, lim, gear, ew) = (self.idle, self.limiter, self.gear, self.engine_w);
            let run = self.running;
            let e = self.ers.as_mut().unwrap();
            let r = e.step(&inp, dt, rpm, ew, idle, gear >= 1 && run, throttle, lim, fw, load);
            self.ers_front = e.front_torque;
            self.ers_coast = r.1 * (1.0 - throttle);
            r
        } else {
            (0.0, 0.0)
        };
        let coast = if self.phys.coast.is_empty() {
            -40.0 * rpm / self.limiter
        } else if coast_signed {
            rate_curve(&self.phys.coast, rpm)
        } else {
            -rate_curve(&self.phys.coast, rpm).abs()
        };
        // a power-based map (types 1 / 2) asks for a share of the engine's
        // peak power rather than of its torque (FUN_14262c3f0 /
        // FUN_14262c490 from the ICE step FUN_14262f160)
        let map = self.phys.maps.get(self.phys.map_ix).filter(|m| (m.kind == 1 || m.kind == 2) && !crate::carphys::map_types_old());
        let mut te = if self.limiter_hit {
            coast
        } else if let (Some(m), true) = (map, self.running) {
            let full = if lag {
                self.phys.engine_torque_boost(rpm.max(self.min_rpm()), 1.0, self.turbo_boost).unwrap_or(400.0)
            } else {
                self.phys.engine_torque_with(rpm.max(self.min_rpm()), 1.0, &self.turbo_target).unwrap_or(400.0)
            };
            m.torque(rpm, throttle, full, coast, self.pmax) + ers_regen * (1.0 - throttle)
        } else {
            on + (coast + ers_regen) * (1.0 - throttle)
        };
        if !self.running {
            te = if start_old() {
                // evoview's old: a dead engine drags at 1.5 x |coast|,
                // whatever the coast curve's sign, and cranks at 120 N m
                -coast.abs() * 1.5 + if self.crank > 0.0 { 120.0 } else { 0.0 }
            } else if !self.ign_on || self.st_off {
                // the game: ignition off or switched off by the starter
                -0.01 * rpm
            } else if self.st_crank && rpm <= self.min_rpm() {
                // cranking under EngineData minimum: the starter's torque
                self.phys.starter_torque
            } else {
                -0.05 * rpm
            };
        } else if game_idle && rpm <= self.minimum {
            // running, at or under EngineData minimum: the ICE step (20261209
            // FUN_14262f160) zeroes the coast and sets both curves' torque
            // to -0.05 x rpm (the starter's while cranking) whatever the
            // map, gas or limiter - the engine has no idle of its own there
            te = if self.st_crank { self.phys.starter_torque } else { -0.05 * rpm };
        }
        // x air density / 1.2102 (the engine's input +8: the session's air,
        // not the slipstream's)
        te *= self.rho / 1.2102;
        // A crash's dead engine (lifeLeft <= 0, src/damage.rs) is not
        // switched off: the engine step (20261209 FUN_14262e920) sets a
        // power loss of 0.3 (engine+0x460) and blends the torque 70 % of the
        // way from the dead drag d = -0.01 x rpm: (1 - 0.3) x (T - d) + d.
        // (20260907 FUN_14237cf20 set engine+0x364 = 0.5 instead: half.)
        if self.damage.engine_dead && !engine_dead_old() {
            let d = -0.01 * rpm;
            te = 0.7 * (te - d) + d;
        }
        // the ignition countdown, at the end of the engine step
        if self.ign_timer > 0.0 {
            self.ign_timer -= dt;
            if self.ign_timer < 0.0 {
                self.ign_on = true;
                self.ign_timer = -1.0;
            }
        }
        te += ers_deploy;
        // an electric car's pack (the engine step, ~line 8025458 Sept):
        // P = rpm x 2pi/60 x torque / 1000 kW, / 0.8 drawn when driving,
        // x 0.8 put back under regen; the torque scales by what the pack
        // gives over what was asked. EVOVIEW_NO_BATTERY=1 off.
        if let Some(b) = self.battery.as_mut().filter(|_| self.running) {
            let p = rpm * std::f32::consts::TAU / 60.0 * te / 1000.0;
            let p = if p <= 0.0 { p * 0.8 } else { p / 0.8 };
            let v = self.v.length();
            let got = b.step(dt, p, self.air_t, v);
            if p != 0.0 {
                te *= got / p;
            }
        }
        self.torque = te;
        if self.battery.is_none() {
            self.burn_fuel(rpm, te, dt);
        }
        (te, throttle)
    }

    fn substep(&mut self, ground: &Ground, dt: f32) {
        let r = self.rot();
        let (fw, up) = (r * Vec3::Z, r * Vec3::Y);
        // the keyboard's automatic reverses on the brake key; a driver who
        // picked R (paddles, H gate) uses the pedals as they are
        let reversing = self.gear < 0 && self.auto_now;
        let (drive_in, brake_in) = if reversing { (self.brk, self.thr) } else { (self.thr, self.brk) };

        // ---- engine, clutch, box (the game's clutch: slip torque
        // -dw / (|dw| + 4) x max_torque x e; locked once e = 1 and the two
        // sides are within 10 %)
        let tau = std::f32::consts::TAU;
        // mid-change: neutral, or a DCT's blend of the two ratios
        // (FUN_1422e7c20, has_dual_clutch: (1 - f) old + f new). The game
        // (20261209 FUN_142549860) blends only out of a forward gear (gear
        // index >= 2) and into a gear: from neutral or reverse, or into
        // neutral, the box sits in neutral until the change is done
        // (EVOVIEW_DCT_BLEND_OLD=1: blend every change)
        let ratio = match self.shift {
            Some((to, left, _)) if self.gb.dual_clutch && !dct_neutral() && (dct_blend_old() || (self.shift_from >= 1 && to != 0)) => {
                let f = (1.0 - left / self.shift_len.max(1e-4)).clamp(0.0, 1.0);
                (1.0 - f) * self.gear_ratio(self.shift_from) + f * self.gear_ratio(to)
            }
            Some(_) => 0.0,
            None => self.ratio(),
        };
        let w_in = self.driven_omega() * ratio;
        let rpm = self.engine_w * 60.0 / tau;
        let (te, throttle) = self.engine_step(drive_in, rpm, dt);
        let ie_eng = self.engine_inertia + self.cl.inertia;
        let e = self.clutch_e;
        // the box input's speed: the wheels' through the ratio, plus what the
        // driveline's twist has put on the engine's side
        if let Some(t) = self.torsion.as_mut() {
            t.set_gear(ratio / self.final_drive);
        }
        let w_in = w_in + self.torsion.as_ref().map_or(0.0, |t| t.root());
        let locked_now = ratio != 0.0 && e >= 1.0 && (w_in - self.engine_w).abs() <= 0.1 * self.engine_w.abs().max(1.0);
        // ---- driveline torsion (FUN_1422dff90, called ahead of the rigid
        // update): out of gear the state is zeroed; a DCT's blend holds it
        // (drivetrain +0x9b8 < 1); else one step, driven by the engine's
        // torque (locked) or the clutch's slip torque, and by the driven
        // wheels' ground torque. The game also skips it while the launch
        // control launches (state 2: FUN_142541b80 returns before the step,
        // the twist held), and stiffens the damping to 0.9 for 0.15 s after
        // the TC cut (or the pit limiter / another aid, none here).
        let w_in = match self.torsion.take() {
            Some(mut t) => {
                let w = if ratio == 0.0 {
                    t.reset();
                    self.driven_omega() * ratio
                } else if self.shift.is_some() || (self.lc.as_ref().map_or(false, |l| l.state == 2) && !lc_torsion()) || (!twist_substep_old() && !self.first_sub) {
                    // (the game steps the twist once per 3 ms physics step;
                    // on the rig's second 1.5 ms substep it holds.
                    // EVOVIEW_TWIST_SUBSTEP_OLD=1: a step every substep)
                    w_in
                } else {
                    let dw = self.engine_w - w_in;
                    let old = torsion_old();
                    // the clutch's slip torque into the box (FUN_1422e1b80
                    // is the engine's side of it; the 20261209 build's
                    // FUN_142541b80 negates it - the 20260907 one did not,
                    // and drove the twist backwards while the clutch slips;
                    // EVOVIEW_TORSION_OLD=1 keeps that)
                    let slip = dw / (dw.abs() + 4.0) * self.cl.max_torque * e;
                    let t_in = if locked_now { te } else if old { -slip } else { slip };
                    let sh = self.driven();
                    let (mut t_w, mut i_w) = (0.0f64, if self.gb.inertia > 0.0 { self.gb.inertia } else { 0.01 } as f64);
                    let mut tyre_g = 0.0f64;
                    for k in 0..4 {
                        if sh[k] > 0.0 {
                            tyre_g += self.c[k].spin_g as f64;
                            t_w += if old {
                                -(self.c[k].fx * self.radius(k)) as f64
                            } else {
                                // the game's: each driven tyre's feedbackTorque
                                // (-Fx R, the brake, the rolling resistance),
                                // solved at the start of the step - here the
                                // last solve's, moved along its slope to the
                                // wheel's spin now
                                (self.c[k].t_ground - self.c[k].spin_g * (self.c[k].omega - self.c[k].om_ground)) as f64
                            };
                            i_w += self.tyre[k / 2].map_or(1.0, |t| t.inertia) as f64;
                        }
                    }
                    let fin = self.final_drive;
                    // (EVOVIEW_TORSION_IMPLICIT=1: their answer to the
                    // wheel-side change taken inside the step, as first ported)
                    let implicit = if old { !explicit_torsion() } else { implicit_torsion() };
                    let tyre_g = if implicit { tyre_g } else { 0.0 };
                    let tdt = if twist_substep_old() { dt } else { DT };
                    let (_, d_wheel) = t.step(tdt as f64, self.tc_mult <= 0.98, t_in, t_w, i_w, ie_eng as f64, ratio / fin, fin, tyre_g, old);
                    for k in 0..4 {
                        if sh[k] > 0.0 {
                            self.c[k].omega += d_wheel as f32;
                        }
                    }
                    if crate::envc::is_set!("EVOVIEW_TORSION_DBG") {
                        eprintln!("TORSION t {:.3} locked {locked_now} e {e:.2} thr {throttle:.2} te {te:.0} t_in {t_in:.0} t_w {t_w:.0} gear {:.2} x {:+.2} deg v {:+.2} d_wheel {:+.3} off {:+.1} rpm, engine {:.0} rpm box in {:.0} rpm",
                                  self.t, ratio / fin, t.x.to_degrees(), t.v, d_wheel, t.offset * 9.5493, self.engine_w * 9.5493, w_in * 9.5493);
                    }
                    self.driven_omega() * ratio + t.root()
                };
                self.torsion = Some(t);
                w
            }
            None => w_in,
        };
        let (t_gear, ie) = if locked_now {
            // rigid: the engine turns with the wheels, its inertia reflected
            self.engine_w = w_in;
            (te, ie_eng * ratio * ratio)
        } else if ratio == 0.0 || e <= 0.0 {
            self.engine_w = (self.engine_w + dt * te / ie_eng).max(0.0);
            (0.0, 0.0)
        } else {
            // slipping, implicit in the clutch's slope
            let dw = self.engine_w - w_in;
            let tc = dw / (dw.abs() + 4.0) * -self.cl.max_torque * e;
            let k = self.cl.max_torque * e * 4.0 / (dw.abs() + 4.0).powi(2);
            self.engine_w = (self.engine_w + dt * (te + tc) / (ie_eng + dt * k)).max(0.0);
            (-tc, 0.0)
        };
        self.clutch_locked = locked_now;
        // stall below ~30 % of idle; the starter brings it back, or by itself
        // after a second with the clutch in or in neutral
        let rpm = self.engine_w * 60.0 / tau;
        // (the game's engine is live only above EngineData minimum; under it
        // it makes -0.05 x rpm. EVOVIEW_IDLE_HOLD_OLD=1: running down to
        // 0.3 x minimum on evoview's idle hold)
        let stalls = if idle_hold_old() || start_old() { rpm < self.idle * 0.3 } else { rpm <= self.minimum };
        if self.running && stalls {
            self.running = false;
            self.stalled_for = 0.0;
        }
        // The game has no stall latch: its engine (20260907 FUN_14237cf20)
        // stays switched on - only the ignition (FUN_14237ce50, called from
        // RealtimePhysicsEngineController alone) turns it off - and below
        // EngineData `minimum` it only stops making power (-0.05 x rpm).
        // So the revs coming back through a locked or slipping clutch bring
        // the power straight back (a bump start). Latched, a one-step dip
        // - a DCT finishing a change under driveline twist reads its
        // engine-side angle from the new ratio for one step (FUN_1422dff90)
        // and the box input dips below zero - kept a GT2 RS's engine dead
        // for 6 s mid-launch. EVOVIEW_STALL_LATCH=1: the old latch.
        if start_old() {
            if !self.running && !stall_latch() && !self.dead_stops() && self.crank <= 0.0 && rpm > self.idle * 0.4 {
                self.running = true;
            }
            if !self.running {
                self.stalled_for += dt;
                if self.crank <= 0.0 && self.stalled_for > 1.0 && (self.clutch_e < 0.3 || self.gear == 0) && !self.dead_stops() {
                    self.crank = 1.0;
                }
                if self.crank > 0.0 {
                    self.crank -= dt;
                    if rpm > self.idle * 0.4 || self.crank <= 0.0 {
                        self.running = true;
                        self.engine_w = self.engine_w.max(self.idle * 0.7 * tau / 60.0);
                        self.crank = 0.0;
                    }
                }
            }
        } else {
            // the game's engine is live whenever the ignition is on, the
            // starter has not switched it off and the revs are over
            // EngineData minimum - cranked there or pushed there (see
            // `starter`); with EVOVIEW_STALL_LATCH=1 only on the starter
            if !self.running && self.ign_on && !self.st_off && !self.dead_stops() && rpm > self.min_rpm() && (!stall_latch() || self.st_crank) {
                self.running = true;
            }
            if !self.running {
                self.stalled_for += dt;
            }
        }
        self.rpm = rpm.min(self.limiter);
        let t_axle = t_gear * ratio * self.drive_eff;
        // the axle's torque reaction takes the game's gearbox output: the
        // clutch's engagement x the engine's torque x the ratio
        // (FUN_142547d40: car+0x11f8 x +0x728 x +0x111c, the gearbox's
        // ratio without the final drive: +0x2e0 = +0x111c x +0x4)
        let t_box = te * e * ratio / self.final_drive.max(1e-3);
        if let Some(r) = self.tr_rec.as_mut() {
            r.push((te, e, ratio / self.final_drive.max(1e-3), self.gear, t_box));
        }

        // ---- per corner: hub, tyre contact, forces
        // with ODE the world's gravity pulls the chassis and the hubs
        // the wishbones' state: the hubs where the rods hold them, the
        // spring travel from the linkage
        let kin = self.links.as_mut().map(|l| {
            l.sync(self.cg, self.q, self.v, self.w);
            l.kin()
        });
        if let Some(kin) = kin.as_ref() {
            // EVOVIEW_RIG_LINKLOG=1: each hub's yaw / camber in the chassis
            // frame (deg) against the asked steer, every 0.25 s
            if crate::envc::is_set!("EVOVIEW_RIG_LINKLOG") && (self.t / 0.25).floor() != ((self.t - dt) / 0.25).floor() {
                let rt = Mat3::from_quat(self.q).transpose();
                let a: Vec<String> = kin.iter().map(|kn| {
                    let (f, l) = (rt * (kn.rot * Vec3::Z), rt * (kn.rot * Vec3::X));
                    format!("yaw {:+.2} cam {:+.2}", f.x.atan2(f.z).to_degrees(), l.y.asin().to_degrees())
                }).collect();
                println!("LINK t {:.2} steer {:+.2} | {}", self.t, self.steer.to_degrees(), a.join(" | "));
            }
            // EVOVIEW_TOE_LOG=t0,t1 (diagnostic): each substep from t0 to
            // t1 s every hub's toe and camber in its chassis body's frame
            // (deg, + toe-in), wheel travel and coilover compression (mm),
            // which bump / droop stop is on, and its joints (joint_diag);
            // and once, the first substep any rear hub is more than 5 deg
            // of toe from its toe at the first logged substep
            if let Some((t0, t1)) = toe_log() {
                if let Some(l) = self.links.as_ref() {
                    let rt = Mat3::from_quat(self.q).transpose();
                    let toe_cam = |k: usize| {
                        let (f, s) = (rt * (kin[k].rot * Vec3::Z), rt * (kin[k].rot * Vec3::X));
                        // ours FR FL RR RL: the right wheels' (x < 0) toe-in is + yaw
                        let side = if k % 2 == 0 { 1.0 } else { -1.0 };
                        (side * f.x.atan2(f.z).to_degrees(), side * s.y.asin().to_degrees())
                    };
                    if self.toe_ref.is_none() {
                        self.toe_ref = Some([0, 1, 2, 3].map(|k| toe_cam(k).0));
                    }
                    let r0 = self.toe_ref.unwrap();
                    for k in 2..4 {
                        let d = toe_cam(k).0 - r0[k];
                        if d.abs() > 5.0 && !self.toe_hit {
                            self.toe_hit = true;
                            println!("TOE5 first at t {:.4}: corner {k} toe {:+.2} deg (from {:+.2}), travel {:+.1} mm, v {:.1} km/h", self.t, r0[k] + d, r0[k], kin[k].travel * 1e3, self.speed() * 3.6);
                        }
                    }
                    if self.t >= t0 && self.t <= t1 {
                        let a: Vec<String> = (0..4).map(|k| {
                            let ax = k / 2;
                            let (cx, _) = self.spring_tab[ax].as_deref().map_or((kin[k].travel * self.mr[ax], self.mr[ax]), |t| crate::suspkin::comp_at(t, kin[k].travel));
                            let co = &self.coil[ax];
                            let st = if cx > co.stop_up.range { "B" } else if cx < -co.stop_down.range { "D" } else { "-" };
                            let (tc, cm) = toe_cam(k);
                            let (we, wi, te, lev, off, ang, gap) = l.joint_diag(k, kin[k].kp);
                            format!("[toe {:+6.2} cam {:+6.2} x {:+6.1} c {:+6.1}{} fz {:5.0} fy {:+5.0} rod {:+.2}#{} tie {:+.2} lev {:+.2} sl {:.2}/{:.2} ball {:.2}]",
                                tc, cm, kin[k].travel * 1e3, cx * 1e3, st, self.c[k].fz, self.c[k].fy, we, if wi == usize::MAX { 9 } else { wi }, te, lev, off, ang, gap)
                        }).collect();
                        println!("TOE t {:.4} v {:5.1} st {:+.2} | {}", self.t, self.speed() * 3.6, self.steer.to_degrees(), a.join(" "));
                    }
                }
            }
            for k in 0..4 {
                self.c[k].x = kin[k].travel;
                self.c[k].xv = kin[k].rate;
            }
        }
        let ode_on = self.ode.is_some() || kin.is_some();
        let mut f_body = if ode_on { Vec3::ZERO } else { Vec3::new(0.0, -self.mass * G, 0.0) };
        let mut t_body = Vec3::ZERO;
        // the rods' rear axle: what goes into the chassis' second body
        // (rigwish::Torsion; about the CG like f_body / t_body)
        let (mut f_rear, mut t_rear) = (Vec3::ZERO, Vec3::ZERO);
        let two_bodies = self.links.as_ref().is_some_and(|l| l.torsion_params().is_some());
        // ODE: each hub's own force and torque (about the hub)
        let mut f_hub = [Vec3::ZERO; 4];
        let mut t_hub = [Vec3::ZERO; 4];
        let apply = |f_body: &mut Vec3, t_body: &mut Vec3, f: Vec3, at: Vec3, cg: Vec3| {
            *f_body += f;
            *t_body += (at - cg).cross(f);
        };
        let o = self.cg - r * self.cg_local;
        // off the rods, the chassis' second body (ExplTwist): its frame
        // turned by phi about the forward axis through the chassis origin -
        // (rotation, its matrix, the mesh origin as it sees it, its spin,
        // the velocity it gives the centre of mass' point)
        let rear_frame = self.twist.filter(|_| !ode_on).map(|t| {
            let qr = self.q * Quat::from_rotation_z(t.phi);
            let rr = Mat3::from_quat(qr);
            let hw = self.cg + r * t.h;
            let o_r = hw - rr * (self.cg_local + t.h);
            let w_r = self.w + r * Vec3::Z * t.rate;
            let v_r = self.v + self.w.cross(hw - self.cg) + w_r.cross(self.cg - hw);
            (qr, rr, o_r, w_r, v_r)
        });
        // aero (aero_game, held from step; EVOVIEW_AERO_XC_OLD=1: the old
        // aero_wrench here)
        let [a0, a1] = if crate::lapsim::aero_xc_old() {
            self.step_wings();
            [self.aero_wrench(), (Vec3::ZERO, Vec3::ZERO)]
        } else {
            self.aero_hold
        };
        f_body += a0.0;
        t_body += a0.1;
        if two_bodies || rear_frame.is_some() {
            f_rear += a1.0;
            t_rear += a1.1;
        } else {
            f_body += a1.0;
            t_body += a1.1;
        }

        // The controllers below (DynCtrl: a fixed 0.003 s filter per call)
        // run once per 3 ms step, as the game's car step runs them (the
        // rear steer FUN_1423fab20, the steer brake FUN_1422d3410, the
        // brakes' EBB in FUN_142535110, the eLSD in the drivetrain step);
        // on the rig's later substeps their outputs hold.
        // EVOVIEW_CTRL_SUBSTEP_OLD=1: every substep (filtered twice as fast)
        let ctrl_tick = self.sub_i == 0 || ctrl_substep_old();
        // the EBB moves the front share from the setup's (ebb_base)
        if ctrl_tick && self.brakes.ebb_mode != 0 && crate::envc::var_os("EVOVIEW_NO_EBB").is_none() {
            let inp = self.ctrl_inputs();
            let (ff, ft) = (self.c[0].fz + self.c[1].fz, self.c.iter().map(|c| c.fz).sum::<f32>());
            let kmh = self.speed().abs() * 3.6;
            let base = self.ebb_base;
            let (b, tm) = self.brakes.ebb(base, kmh, ff, ft, &inp);
            self.brakes.front_bias = b;
            self.ebb_tm = tm;
        }
        // rear-wheel steering (FUN_1423fab20): the fronts' racks take
        // -linearSteerRodRatio x the steer, the rears' the 4WS controller's
        // output as it is, both in rack metres; the steer setter
        // (FUN_1424360e0) moves the tie rod's body end by it along the
        // car's x (+ left, as ours), so the angle is output / our rack
        // travel per radian (the controllers see the game's + right
        // steer). Without the rods the rears' rack is a guess
        // (four_ws_rear_rpr) that puts the 992 / Temerario curves out of
        // phase at low speed and in phase at high, as sold.
        // EVOVIEW_CTRL_STEER_OLD=1: our + left steer in, -output out (the
        // same on curves odd in steer; a latG curve - the RX-7's - mirrored)
        if ctrl_tick && self.four_ws.is_some() {
            let inp = self.ctrl_inputs();
            let v = self.four_ws.as_mut().unwrap().step(&inp);
            let rpr = self.links.as_ref().map_or(self.kin[2].as_ref().map_or(self.rear_rpr, |t| t.rpr), |l| l.rack_per_rad(2));
            let v = if ctrl_steer_old() { -v } else { v };
            self.rear_steer = if rpr.abs() > 1e-3 { v / rpr } else { 0.0 };
            self.rear_steer_pk = [self.rear_steer_pk[0].min(self.rear_steer), self.rear_steer_pk[1].max(self.rear_steer)];
        }
        // brake torque vectoring (BrakesData f9 steerBrakeController,
        // FUN_1422d3410): >= 0 on the game's RR (ours 2), < 0 its RL (ours 3)
        let mut steer_brake = None;
        if !ctrl_tick && self.brakes.steer_brake.is_some() && crate::envc::var_os("EVOVIEW_NO_STEER_BRAKE").is_none() {
            steer_brake = Some(self.steer_brake_t);
        } else if self.brakes.steer_brake.is_some() && crate::envc::var_os("EVOVIEW_NO_STEER_BRAKE").is_none() {
            let inp = self.ctrl_inputs();
            let v = self.brakes.steer_brake.as_mut().unwrap().step(&inp);
            steer_brake = Some(v);
            self.steer_brake_t = v;
            self.steer_brake_pk = [self.steer_brake_pk[0].min(v), self.steer_brake_pk[1].max(v)];
        }
        // EDL on the driven pair (rears; fronts on a front-driven car)
        let edl = self.edl.map(|edl| {
            let sh = self.driven();
            let pair = if sh[2] + sh[3] > 0.0 { [2usize, 3] } else { [0, 1] };
            (pair, edl.step(self.speed() * 3.6, [self.c[pair[0]].omega, self.c[pair[1]].omega], self.torque > 0.0))
        });
        // the brake step (FUN_142535110: the pedal's torque at wheel+0x1c40,
        // the handbrake's apart at +0x1c48), EDL, ESP (each wheel braked as
        // by a pedal at its command, max with the driver's), the discs
        // (FUN_142535de0: wear, then the pad's grip follows the disc's
        // temperature and the disc heats with the friction power and cools
        // by air, rain, radiation and its core), then the wheel's
        // max(handbrake, ABS x it): Brakes::wheel_torques.
        // EVOVIEW_BRAKE_PATH_OLD=1: evoview's order and sums before the
        // brake cross-check; with it EVOVIEW_BRAKE_HEAT_SEPT=1 sums the
        // handbrake in from the start (faded and heating together).
        let wet_now = crate::rain::track_wetness();
        let bin = crate::evophys::BrakeIn {
            pedal: brake_in,
            hb: self.hb,
            kmh: self.speed() * 3.6,
            air: self.air_t,
            dt,
            wear: self.brake_wear,
            omega: [0, 1, 2, 3].map(|k| self.c[k].omega),
            wet: [0, 1, 2, 3].map(|k| if self.c[k].on_ground { wet_now } else { 0.0 }),
            ebb_tm: self.ebb_tm,
            abs: self.abs.as_ref().filter(|_| self.abs_on).map(|a| a.mult),
            steer_brake,
            esp: self.esp.is_some().then_some(self.esp_cmd),
            edl,
            hb_sept: crate::envc::is_set!("EVOVIEW_BRAKE_HEAT_SEPT"),
        };
        let brakes = self.brakes.wheel_torques(&mut self.brake_heat, &bin, crate::envc::is_set!("EVOVIEW_BRAKE_PATH_OLD"));
        // spring side (coil + helper + bump stops, then the ARB) and the
        // damper as a linear coefficient at the current speed, solved
        // implicitly with the hub below
        let mut susp = [0.0f32; 4];
        let mut c_eff = [0.0f32; 4];
        // Active dampers (FUN_1426a99e0, the branch on car+0x6930): the
        // controller's four forces from each hub's speed against the
        // chassis along the chassis' up (suspension status +0x10, written
        // by e.g. FUN_1426c2c40) and the chassis' angular velocity in its
        // own frame (RigidBodyODE slot 0xd8): z is the roll rate, x the
        // pitch rate. The suspension then pushes its coilover with spring +
        // this force (slot 0xe0), where a passive car has spring + the
        // damper's and the bump stops' damping.
        let active = self.adamp.map(|ad| {
            let mut v = [0.0f32; 4];
            for k in 0..4 {
                v[GAME_IX[k]] = match kin.as_ref() {
                    Some(kk) => (kk[k].v - (self.v + self.w.cross(kk[k].hub - self.cg))).dot(up),
                    None => self.c[k].xv,
                };
            }
            let wl = r.transpose() * self.w;
            (ad.forces(v, wl.z, wl.x), ad.rates(v, wl.z, wl.x))
        });
        if let Some((f, _)) = active {
            self.adamp_f = f;
            for i in 0..4 {
                self.adamp_pk[i] = self.adamp_pk[i].max(f[i].abs());
            }
        }
        // a rear axle without the rods: its springs and dampers see the
        // attach points' travel (mean + attach x half the difference)
        let mut xin = [0, 1, 2, 3].map(|k| (self.c[k].x, self.c[k].xv));
        // each corner's coilover travel, speed and motion ratio
        let mut cl = [(0.0f32, 0.0f32, 1.0f32); 4];
        let damp_held = active.is_none() && !damp_substep_old();
        let spring_held = !spring_substep_old();
        let axle_x = self.axle_x.filter(|_| active.is_none());
        if let Some((a, _)) = axle_x {
            let (l, r) = (xin[3], xin[2]);
            let at = |p: (f32, f32), o: (f32, f32)| (0.5 * (p.0 + o.0) + a * 0.5 * (p.0 - o.0), 0.5 * (p.1 + o.1) + a * 0.5 * (p.1 - o.1));
            xin[3] = at(l, r);
            xin[2] = at(r, l);
        }
        // the solid ends of the bump / droop stops (Links::set_stops): the
        // coilover's travel past range + length, at its point on the hub
        // along its line (EVOVIEW_STOP_CONTACT=0: none)
        let mut stops = [(0usize, Vec3::ZERO, Vec3::ZERO, 0.0f32); 8];
        let mut n_stops = 0;
        // the setup screen's dampers (setup_damp): each step the coilover's
        // spring slope k = |F(x + 0.005, v + 0.01) - F(x, v)| / 0.005 and c
        // = 2 sqrt(k m_s) (20260907 FUN_1423f7970, called by the suspension
        // step FUN_142418da0 for every coilover; 20261209 FUN_142689c60),
        // the damper then -c v (FUN_1423f6210 / FUN_142686c40 with
        // coil+0x118 set). evoview's coilover is the axle's: k at the mean
        // of its two wheels' travel (the same at rest)
        for ax in 0..2 {
            let c = self.setup_damp.then(|| {
                let x = 0.5 * (xin[ax * 2].0 + xin[ax * 2 + 1].0);
                let v = 0.5 * (xin[ax * 2].1 + xin[ax * 2 + 1].1);
                let (cx, m) = self.spring_tab[ax].as_deref().map_or((x * self.mr[ax], self.mr[ax]), |t| crate::suspkin::comp_at(t, x));
                let mut co = self.coil[ax];
                co.damper.setup_c = Some(0.0);
                let k = ((co.force(cx + 0.005, v * m + 0.01).0 - co.force(cx, v * m).0) / 0.005).abs();
                2.0 * (k * self.damp_mass[ax].0).sqrt()
            });
            self.coil[ax].damper.setup_c = c;
        }
        for k in 0..4 {
            let ax = k / 2;
            let (x_k, xv_k) = xin[k];
            let (cx, m) = self.spring_tab[ax].as_deref().map_or((x_k * self.mr[ax], self.mr[ax]), |t| crate::suspkin::comp_at(t, x_k));
            let (sp, dmp) = self.coil[ax].force(cx, xv_k * m);
            {
                let co = &self.coil[ax];
                self.dbg_stop[k] = if cx > co.stop_up.range { cx - co.stop_up.range } else if cx < -co.stop_down.range { cx + co.stop_down.range } else { 0.0 };
            }
            if let Some(kn) = kin.as_ref().map(|kk| kk[k]).filter(|_| crate::rigwish::Links::stop_contact()) {
                let (up, down) = self.coil[ax].stop_depths(cx);
                if up > STOP_MIN {
                    stops[n_stops] = (k, kn.bottom, kn.axis, up);
                    n_stops += 1;
                }
                if down > STOP_MIN {
                    stops[n_stops] = (k, kn.bottom, -kn.axis, down);
                    n_stops += 1;
                }
            }
            // the spring at the wheel, once a game step
            let spm = if spring_held {
                if self.sub_i == 0 {
                    self.spring_hold[k] = sp * m;
                }
                self.spring_hold[k]
            } else {
                sp * m
            };
            if let Some((f, dfdv)) = active {
                // the controller's force replaces the damper and the bump
                // stops' damping (the game keeps only [0], spring + stop
                // springs, of FUN_1426892f0 and adds the controller's), on
                // the coilover line: x m at the wheel. The rig carries the
                // damper as a rate on the corner's own speed (c_eff, implicit
                // on the plain-strut path): the controller's slope against
                // this wheel's speed, the rest of its force with the springs
                let (fw, xv) = (f[GAME_IX[k]] * m, self.c[k].xv);
                let c = dfdv[GAME_IX[k]] * m;
                susp[k] = spm + fw - c * xv;
                c_eff[k] = c;
                continue;
            }
            let v = xv_k * m;
            cl[k] = (cx, v, m);
            if damp_held {
                // the damping comes from the step's hold, below
                susp[k] = spm;
                continue;
            }
            let d = &self.coil[ax].damper;
            let stop_d = dmp + d.force(v);
            susp[k] = spm + stop_d * m;
            c_eff[k] = if v.abs() > 1e-4 { (d.force(v) / v).abs() } else { d.setup_c.unwrap_or(d.slow_bump.max(d.slow_rebound)) } * m * m;
        }
        if let Some(l) = self.links.as_mut() {
            l.set_stops(&stops[..n_stops]);
        }
        // The game's damping (FUN_1426a99e0, passive cars): once per game
        // step, from each coilover's travel and speed, three sub-steps of dt
        // / 3 - the damping part (FUN_1426895a0: damper + the stops'
        // damping) F at each, the heave spring's (on the mean of its two
        // wheels) added to its wheels' F, then v += (F / susp+0x398 - F /
        // susp+0x3a0) dt / 3, x += v dt / 3 - and the mean of the three
        // F pushes the coilover (with the spring) for the whole step, the
        // heave its mean on both hubs. EVOVIEW_DAMP_SUBSTEP_OLD=1: the
        // damper as a rate at each substep's speed (c_eff), as before
        if damp_held {
            if self.sub_i == 0 {
                for ax in 0..2 {
                    let (rk, lk) = (ax * 2, ax * 2 + 1);
                    let (ms, mh) = self.damp_mass[ax];
                    let heave = self.heave[ax];
                    let hv = (0.5 * (self.c[lk].x + self.c[rk].x), 0.5 * (self.c[lk].xv + self.c[rk].xv));
                    let (sum, hsum) = damp_step_mean(&self.coil[ax], heave.as_ref(), [(cl[rk].0, cl[rk].1), (cl[lk].0, cl[lk].1)], hv, ms, mh, DT);
                    self.damp_hold[rk] = sum[0];
                    self.damp_hold[lk] = sum[1];
                    self.heave_hold[ax] = hsum;
                }
            }
            for k in 0..4 {
                susp[k] += self.damp_hold[k] * cl[k].2;
            }
        }
        // ... and their forces reach the wheels through the rigid axle: a
        // force at one attach point is (1 + a) / 2 of it at its own wheel
        // and (1 - a) / 2 at the other (same total, same moment)
        if let Some((a, _)) = axle_x {
            let (p, q) = (0.5 * (1.0 + a), 0.5 * (1.0 - a));
            let (s, c) = ([susp[2], susp[3]], [c_eff[2], c_eff[3]]);
            for (i, k) in [2usize, 3].into_iter().enumerate() {
                let (o, ko) = (1 - i, 5 - k);
                susp[k] = p * s[i] + q * s[o] + p * q * (c[i] + c[o]) * self.c[ko].xv;
                c_eff[k] = p * p * c[i] + q * q * c[o];
            }
        }
        // ARB on the compression difference, pushing like the springs; on
        // the axle (the rods' rig) on the wheel centres' heights, applied
        // there (the bar step FUN_142406040 reads each suspension's wheel
        // frame, vt+0x8, which on the axle is the axle's end, not the
        // spring's point)
        let mut arb_wheel = [0.0f32; 4];
        for ax in 0..2 {
            let (rk, lk) = (ax * 2, ax * 2 + 1);
            // (the travel difference once a game step: spring_hold)
            let mut held = |d: f32| {
                if spring_held {
                    if self.sub_i == 0 {
                        self.arb_hold[ax] = d;
                    }
                    self.arb_hold[ax]
                } else {
                    d
                }
            };
            if let Some(kk) = kin.as_ref().filter(|kk| kk[lk].arb_wheel) {
                let d = held(kk[lk].wheel_x - kk[rk].wheel_x);
                arb_wheel[lk] = self.arb[ax] * d;
                arb_wheel[rk] = -self.arb[ax] * d;
                continue;
            }
            let d = held(self.c[lk].x - self.c[rk].x);
            susp[lk] += self.arb[ax] * d;
            susp[rk] -= self.arb[ax] * d;
        }
        for k in 0..4 {
            self.c[k].dbg_susp = [susp[k], c_eff[k]];
        }
        // the heave springs on both hubs from the axle's mean travel (the
        // damper's slope on each wheel's own speed rides in c_eff, half
        // each); the flex bars from the hubs' relative tilt
        for ax in 0..2 {
            let (rk, lk) = (ax * 2, ax * 2 + 1);
            if let Some(h) = self.heave[ax] {
                let (x, v) = (0.5 * (self.c[lk].x + self.c[rk].x), 0.5 * (self.c[lk].xv + self.c[rk].xv));
                let (sp, dmp) = heave_force(&h, &self.coil[ax], x, v);
                if damp_held {
                    for k in [lk, rk] {
                        susp[k] += sp + self.heave_hold[ax];
                    }
                } else {
                    let c2 = 0.5 * if v.abs() > 1e-4 { (h.damper.force(v) / v).abs() } else { h.damper.slow_bump.max(h.damper.slow_rebound) };
                    for k in [lk, rk] {
                        susp[k] += sp + dmp - c2 * self.c[k].xv;
                        c_eff[k] += c2;
                    }
                }
            }
            if let Some(f) = self.flexbar[ax] {
                let fb = f.force(self.c[lk].x - self.x_ref[lk], self.c[rk].x - self.x_ref[rk]);
                susp[lk] += fb;
                susp[rk] += fb;
            }
        }

        let shares = self.driven();
        // the 2WD driven pair's differential mode on the wheels' own
        // inertia (axle_pair): each driven wheel's spin worked out a second
        // time without the engine's share, and the speeds the step started at
        let pair_new = !axle_diff_old() && self.awd.is_none();
        // the game's explicit spin step (spin_game)
        let game_spin = self.spin_game;
        let mut om_tyre = [0.0f32; 4];
        // which wheels the brake held at a standstill this step (the game's
        // lock latch, tyre+0x3f8)
        let mut held = [false; 4];
        let om_start: [f32; 4] = std::array::from_fn(|k| self.c[k].omega);
        let mut t_drive = [0.0f32; 4];
        for k in 0..4 {
            t_drive[k] = t_axle * shares[k];
        }
        // the game's AWD solver takes the wheels' torques and moves all four
        // together after the loop (awd_solve)
        let awd_new = self.awd_new;
        let mut spin = [Spin::default(); 4];
        // the ERS's front motors (left, right) on our FL / FR
        t_drive[1] += self.ers_front[0];
        t_drive[0] += self.ers_front[1];
        for k in 0..4 {
            t_drive[k] += self.script_tq[k];
        }
        let mut mz_front = 0.0;
        self.f_tyres = Vec3::ZERO;
        // the car's speed, for the blankets' 10 km/h (FUN_142626df0)
        let v_car = self.v.length();
        // the main body's sums and state while the rear corners take the
        // second body's (ExplTwist)
        let mut front_hold = (Vec3::ZERO, Vec3::ZERO, self.q, self.v, self.w);
        for k in 0..4 {
            if let (2, Some((qr, _, _, wr, vr))) = (k, rear_frame) {
                front_hold = (f_body, t_body, self.q, self.v, self.w);
                (f_body, t_body) = (Vec3::ZERO, Vec3::ZERO);
                (self.q, self.v, self.w) = (qr, vr, wr);
            }
            let (r, fw, up, o) = match rear_frame {
                Some((_, rr, o_r, _, _)) if k >= 2 => (rr, rr * Vec3::Z, rr * Vec3::Y, o_r),
                _ => (r, fw, up, o),
            };
            let ax = k / 2;
            let kn = kin.as_ref().map(|kk| kk[k]);
            let anchor_w = kn.map_or(o + r * self.anchor[k], |kn| kn.href);
            let rel = self.c[k].x - self.x_ref[k];
            let hub = kn.map_or(anchor_w + up * rel, |kn| kn.hub);
            self.c[k].hub = hub;
            let hub_v = kn.map_or(self.v + self.w.cross(hub - self.cg) + up * self.c[k].xv, |kn| kn.v);
            let Some(mut t) = self.tyre[ax] else { continue };
            // EVOVIEW_HUB_LOG: each hub in the body frame once the car has
            // settled - where a body-swapped model's wheels must sit
            static HUB_N: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
            if crate::envc::is_set!("EVOVIEW_HUB_LOG") && self.t >= 3.0
                && HUB_N.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 4 {
                let l = r.inverse() * (hub - o);
                eprintln!("HUB k {k} body ({:.3}, {:.3}, {:.3}) radius {:.3}", l.x, l.y, l.z, t.radius);
            }
            let r0 = t.radius;
            // the radius grows with wheel speed (radiusRaiseK): the
            // 20261209 radius getter FUN_142620580 adds k w^2 / 250 (k =
            // radiusRaiseK x 0.001); the 20260907 one (FUN_14236ead0) k |w|.
            // EVOVIEW_RADIUS_RAISE_SEPT=1: the September form
            let w = self.c[k].omega;
            t.radius += if crate::envc::is_set!("EVOVIEW_RADIUS_RAISE_SEPT") { t.radius_raise * w.abs() } else { t.radius_raise * w * w / 250.0 };
            // a blown tyre rolls on its rim (the game's radius getter lerps
            // to rimRadius as the tyre's +0x458 goes to 0)
            if let (Some(d), Some(th)) = (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
                if th.blown {
                    t.radius = d.rim_radius;
                }
            }
            // a tyre only touches ground under the car: rolled over, the
            // ground beneath the hub is above the wheel and the roof takes it
            let hit = if self.probes { None } else { ground.probe(hub.x, hub.z, hub.y + 0.5).filter(|h| h.n.dot(up) > 0.25) };
            if !self.probes && crate::envc::is_set!("EVOVIEW_RIG_DBG") {
                match hit {
                    None => eprintln!("PROBE t {:.3} k {k} none at ({:.2} {:.2} {:.2})", self.t, hub.x, hub.y, hub.z),
                    Some(h) if (hub.y - h.y) > t.radius + 0.03 => eprintln!("PROBE t {:.3} k {k} gap {:.3} hub y {:.3} ground {:.3} n {:?}", self.t, hub.y - h.y - t.radius, hub.y, h.y, h.n),
                    _ => {}
                }
            }
            let mut f_hub_u = susp[k] * -1.0 - self.m_unsprung[ax] * G * up.y;
            let was_on = self.c[k].on_ground;
            self.c[k].on_ground = false;
            let mut flex = std::mem::take(&mut self.c[k].flex);
            self.c[k].fz = 0.0;
            // the wheel's camber to the body: static + the linkage's
            // gain with bump; then the body's roll to the ground
            // tilts both tops toward the low side (the tyre frame's
            // lateral axis is the car's left: a top leaning inward
            // is + on the right, - on the left)
            // the rods tilt the hub itself: then only the static camber
            let kp = if kn.is_none() { self.kin_pose(k, self.c[k].x - self.x_ref[k]) } else { None };
            let cb = match kp {
                Some((_, cb)) => cb,
                None => if kn.is_some() { self.camber_w[k] } else { self.camber[ax] + self.camber_gain[ax] * (self.c[k].x - self.x_static[k]) },
            };
            // a rear axle: both wheels square to it, so each leans in as
            // it rises against the other
            let cb = cb - match self.axle_x.filter(|_| k >= 2 && kn.is_none()) {
                Some((_, track)) => ((self.c[k].x - self.c[5 - k].x) / track).atan(),
                None => 0.0,
            };
            let lat = kn.map_or(r * Vec3::X, |kn| kn.rot * Vec3::X);
            // the wheel frame's spin axis (the game's suspension vt+8: the
            // hub body turned by its static camber about its nose)
            let spin_ax = match kn {
                Some(kn) => {
                    let fc = self.frame_camber[k];
                    let (sc, cc) = (if k % 2 == 1 { fc } else { -fc }).sin_cos();
                    kn.rot * Vec3::X * cc - kn.rot * Vec3::Y * sc
                }
                None => lat,
            };
            let camber_to = |n: Vec3| if k % 2 == 1 { cb } else { -cb } - lat.dot(n).clamp(-1.0, 1.0).asin();
            // the game's contact: three probes across the tread
            let pc = if self.probes {
                // the hub's own axes: its left, up and nose
                let axes = match kn {
                    // the rods' hub stands at the hard points' own camber;
                    // the setup's static camber is `cb` on top of it (as
                    // camber_to and link_camber add it). The game's hub is
                    // the one the setup tilted, so the probes lean by cb too
                    // - without it a 296 GT3 rear (hard points +3.6 deg, cb
                    // -6.1) stood on its outer shoulder at rest, p[16] ~1.3
                    // on the loaded tyre. EVOVIEW_PROBE_HUB_CAMBER=old: the
                    // bare hub frame, as before
                    Some(kn) if self.probe_cb => {
                        let (l, mut u, mut nz) = (kn.rot * Vec3::X, kn.rot * Vec3::Y, kn.rot * Vec3::Z);
                        // (diagnostic) EVOVIEW_AXLE_PROBE_DEPITCH=1: an axle
                        // wheel's probes square to the chassis' forward
                        // about the spin axis, not pitched with the axle
                        if crate::envc::is_set!("EVOVIEW_AXLE_PROBE_DEPITCH") && self.links.as_ref().is_some_and(|l| l.on_axle(k)) {
                            nz = (fw - l * l.dot(fw)).normalize_or_zero();
                            u = nz.cross(l);
                        }
                        let (sc, cc) = (if k % 2 == 1 { cb } else { -cb }).sin_cos();
                        [l * cc - u * sc, u * cc + l * sc, nz]
                    }
                    Some(kn) => [kn.rot * Vec3::X, kn.rot * Vec3::Y, kn.rot * Vec3::Z],
                    None => {
                        let nose = Quat::from_axis_angle(up, self.steer_of(k)) * fw;
                        let left = up.cross(nose).normalize_or_zero();
                        let (sc, cc) = (if k % 2 == 1 { cb } else { -cb }).sin_cos();
                        [left * cc - up * sc, up * cc + left * sc, nose]
                    }
                };
                let (width, rim) = self.therm_data[ax].as_ref().map_or((0.6 * r0, 0.65 * r0), |d| (d.width, d.rim_radius));
                // lateralFlexDepthGain (FUN_1426236f0): the carcass's lateral
                // deflection (tyre+0x5a8 - the static carcass's: the last
                // step's lateral force over lateralFlexK + the radial rate,
                // FUN_142622ab0; the moving one's own state) leans the
                // tread: per metre across, gain x deflection / the
                // sidewall's height. The shoulder the force comes from
                // reaches deeper.
                let side = (r0 - rim).max(0.01);
                let lat_defl = match self.flex {
                    _ if !self.flex_depth || !was_on => 0.0,
                    1 => {
                        let kk = t.carcass.lat_flex_k + self.c[k].tyre_k;
                        if kk > 0.0 { self.c[k].fy / kk } else { 0.0 }
                    }
                    2 => flex[0][0],
                    _ => 0.0,
                };
                let tilt = t.carcass.flex_depth_gain * lat_defl / side;
                let g = tyre_probes(ground, hub, axes, t.radius, self.surface.then_some(r0), width, side, tilt, self.c[k].surf, self.probes_old);
                // the rate at the last step's deflection and the camber to
                // the middle probe's ground (the game: the last step's)
                let (mut k_tot, mut c0) = self.tyre_rates(k, &t, camber_to(g.n[1]), self.c[k].defl);
                // soft ground (FUN_1426236f0: the surface's damping set and
                // its +0x40 flag): the radial rate x 0.75 and the damping
                // x 5 - tyre+0x4d8 / +0x4e0, which everything after the
                // loads reads (the deflection, the carcass's lengths)
                if g.soft {
                    k_tot *= 0.75;
                    c0 *= 5.0;
                }
                let mut p = g.load(&t, rim, k_tot, c0, self.c[k].pen, self.damp_mode, self.m_unsprung[ax], dt);
                self.c[k].pen = g.pen;
                // the tyre's main step (FUN_142624350) puts the load on the
                // hub, and runs the force step, only while the hub's up has a
                // world y over 0.35 (DAT_146049fd0); leaned further over the
                // tyre gives nothing (its slip and force state zeroed)
                self.c[k].defl = p.defl;
                if !self.probes_old && axes[1].y <= 0.35 {
                    p.fz = 0.0;
                    p.defl = 0.0;
                }
                Some(p)
            } else {
                None
            };
            // without them (EVOVIEW_NO_TYRE_PROBES=1) the tyre's envelope over
            // what it rolls on (tyre_envelope); EVOVIEW_TYRE_CONTACT=old: the
            // centre triangle's own plane
            let env = if self.old_contact || self.probes { None } else { hit.and_then(|h| tyre_envelope(ground, hub, fw, up, self.steer_of(k), t.radius, h)) };
            let hit = match (pc.as_ref(), env) {
                (Some(p), _) => p.hit.then_some(Hit { y: p.at.y, n: p.n, surf: p.surf }),
                (None, Some((_, n, s))) => hit.map(|h| Hit { n, surf: s, ..h }),
                (None, None) if self.old_contact => hit,
                // nothing low enough under the tyre to stand on
                (None, None) => None,
            };
            if let Some(h) = hit {
                let n = h.n;
                let dist = match env {
                    _ if pc.is_some() => pc.as_ref().map_or(0.0, |p| p.dist),
                    Some((gy, n, _)) => (hub.y - gy) * n.y,
                    None => {
                        // the tyre envelops what it rolls over: the ground height is
                        // the mean of five samples along the patch (+-0.25 m), so a
                        // kerb face ramps in instead of landing as one step
                        let mut gy = 0.0;
                        let mut nh = 0.0;
                        for d in [-0.25f32, -0.12, 0.0, 0.12, 0.25] {
                            let q = hub + fw * d;
                            if let Some(hq) = ground.probe(q.x, q.z, hub.y + 0.5) {
                                // the sample's height under the hub along its plane
                                gy += hq.y + ground.bump(hq.surf, q.x, q.z) - d * fw.y;
                                nh += 1.0;
                            }
                        }
                        let gp = Vec3::new(hub.x, if nh > 0.0 { gy / nh } else { h.y }, hub.z);
                        (hub - gp).dot(n)
                    }
                };
                // with the probes: the tyre's deflection off its load, 0 when
                // they carry none
                let defl = pc.as_ref().map_or(t.radius - dist, |p| p.defl);
                self.c[k].gap = dist;
                self.c[k].gn = n;
                self.c[k].surf = h.surf;
                self.c[k].contact = Some(pc.as_ref().map_or(hub - n * dist, |p| p.at));
                if defl > 0.0 {
                    self.c[k].on_ground = true;
                    let ddot = -hub_v.dot(n);
                    let camber = camber_to(n);
                    let (k_tot, c0) = pc.as_ref().map_or_else(|| self.tyre_rates(k, &t, camber, defl), |p| (p.k_tot, p.c0));
                    self.c[k].tyre_c = c0;
                    self.c[k].tyre_k = k_tot;
                    let fz = match pc.as_ref() {
                        Some(p) => p.fz,
                        None => {
                            let fd = if self.damp_mode {
                                t.carcass.damp_force(c0, defl, ddot, t.fz0 / k_tot.max(1.0), self.m_unsprung[ax], dt)
                            } else {
                                t.damping * ddot
                            };
                            (k_tot * defl + fd).max(0.0)
                        }
                    };
                    // what the tread's rows are weighted by: the outer
                    // probes' depth difference (m, tyre+0x538), the camber
                    // without them; and how unevenly the probes carry
                    let imo = pc.as_ref().map_or(camber, |p| p.imo);
                    let conc = pc.as_ref().map_or(1.0, |p| p.conc);
                    // wheel heading in the ground plane
                    // toe-in turns each wheel's nose toward the car's middle:
                    // the left (+x) wheel to the right
                    let toe_k = self.toe[ax] + self.toe_gain[ax] * (self.c[k].x - self.x_static[k]);
                    let toe = if k % 2 == 1 { -toe_k } else { toe_k };
                    // + a bent tie rod's (src/damage.rs); off the rods with
                    // a linkage table, the table's yaw
                    let steer = match kp {
                        Some((yaw, _)) => yaw,
                        None if self.script_yaw.is_some() => self.script_yaw.unwrap()[k],
                        None => (if ax == 0 { self.steer } else { self.rear_steer }) + toe
                            + self.damage.toe(GAME_IX[k], self.links.as_ref().map_or(RACK_PER_RAD, |l| l.rack_per_rad(k))),
                    };
                    // with the rods the hub's own nose: steer, toe and bump
                    // steer are the linkage's
                    let heading = kn.map_or(Quat::from_axis_angle(up, steer) * fw, |kn| kn.rot * Vec3::Z);
                    let wf = (heading - n * heading.dot(n)).normalize_or_zero();
                    let wl = n.cross(wf);
                    // (the probes: under the middle one, which sits 0.1 R
                    // behind the axle)
                    let contact = pc.as_ref().map_or(hub - n * dist, |p| p.at);
                    let vc = kn.map_or(self.v + self.w.cross(contact - self.cg), |kn| {
                        // (diagnostic) EVOVIEW_M2_DIAG=vc: a mode-2 driven
                        // hub's spin-axis rate taken from the chassis
                        let wv = if m2_diag_vc() && shares[k] > 0.0 && !self.hub_torque_old { kn.w - spin_ax * spin_ax.dot(kn.w - self.w) } else { kn.w };
                        kn.v + wv.cross(contact - kn.hub)
                    });
                    let (vl, vt) = (vc.dot(wf), vc.dot(wl));
                    // the rolling radius the slip and the tyre's torque on
                    // the wheel use (tyre+0x470, set in the tyre's main step
                    // FUN_142624350, read by the force step FUN_14261ca80):
                    // R - min(0.09 d + 0.00436, d), d the deflection; the
                    // 20260907 build (FUN_142372970, tyre+0x420) R - 0.2 d.
                    // EVOVIEW_EFF_RADIUS=sept: that; =old: R - 0.3 d, what
                    // evoview had
                    let re = match crate::envc::once!("EVOVIEW_EFF_RADIUS", Option<String>, |v| v).as_deref() {
                        Some("sept") => t.radius - defl * 0.2,
                        Some("old") => t.radius - defl * 0.3,
                        _ => t.radius - (defl * 0.09 + 0.00436).min(defl.max(0.0)),
                    }
                    .max(0.1);
                    let den = vl.abs().max(2.0);
                    // Relaxation (the game's tyre step, FUN_14287d580): the
                    // slip angle's tangent and the slip ratio follow the
                    // instant slip over the rolled length L - twice the data's
                    // at small slip, the data's from the grip peak on:
                    //   s <- e^(-dt|v|/L) (p/|v| + s) - p/|v|   (|v| > 0)
                    //   s <- s - p dt / L                       (rolling stopped)
                    // with p the slip velocity, so it settles at -p/|v|.
                    // Without it (EVOVIEW_NO_RELAX=1) the slip is instant on a
                    // 2 m/s floor.
                    //
                    // The 20261209 build (FUN_14261ca80, its carcass switch
                    // DAT_14673e218 = 1) takes L off the carcass instead of
                    // the data's relaxationLength: the last step's slip
                    // stiffness over the carcass's, at least 5 cm -
                    //   Ly = max(Cy / (lateralFlexK + radial rate), 0.05)
                    //   Lx = max(Cx / (longitudinalFlexK + radial rate), 0.05)
                    // (the data's lengths only until there is a stiffness).
                    let mut rec = TyreRec { t: self.t, sub: self.sub_i, k, on_ground: true, driven: shares[k] > 0.0, w0: self.c[k].omega, ta0: self.c[k].relax_ta, sr0: self.c[k].relax_sr,
                        latch0: self.c[k].latch, w_prev0: self.c[k].w_prev, vl, vt, re, fz, k_rad: self.c[k].tyre_k, brake: brakes[k], drive: t_drive[k], dt, ..Default::default() };
                    let flex_k = (self.flex == 1).then(|| (t.carcass.lat_flex_k + self.c[k].tyre_k, t.carcass.lon_flex_k + self.c[k].tyre_k));
                    let relaxed = (self.relax && (flex_k.is_some() || (t.relax_x > 0.0 && t.relax_y > 0.0))).then(|| {
                        let kn = self.c[k].nd.clamp(0.0, 1.0);
                        let (ly, lx) = match flex_k {
                            Some((ky, kx)) => {
                                let [cy, cx] = self.c[k].slip_k;
                                let l = |c: f32, k: f32, data: f32| if c > 0.0 && k > 0.0 { (c / k).max(0.05) } else { data.max(0.05) };
                                (l(cy, ky, t.relax_y), l(cx, kx, t.relax_x))
                            }
                            None => (t.relax_y * (2.0 - kn), t.relax_x * (2.0 - kn)),
                        };
                        let v = vl.abs();
                        let step = |l: f32, p: f32, prev: f32| if v > 1e-4 {
                            let q = p / v;
                            (-dt * v / l).exp() * (q + prev) - q
                        } else {
                            prev - p * dt / l
                        };
                        let ta = step(ly, vt, self.c[k].relax_ta).clamp(-57.0, 57.0);
                        let s = step(lx, -(self.c[k].omega * re - vl), self.c[k].relax_sr).clamp(-3.0, 3.0);
                        self.c[k].relax_ta = ta;
                        self.c[k].relax_sr = s;
                        // d(slip ratio) / d(omega) this step, for the implicit spin
                        let dsr = if v > 1e-4 { re * (1.0 - (-dt * v / lx).exp()) / v } else { re * dt / lx };
                        (ta.atan(), s, dsr, lx, ly)
                    });
                    if let Some(r) = relaxed {
                        (rec.lx, rec.ly) = (r.3, r.4);
                    }
                    let alpha = relaxed.map_or((-vt).atan2(den), |r| r.0);
                    // water under the patch: the tyre model's wet input, and
                    // the rain washing out the rubbered line's grip bonus
                    let wet = crate::rain::patch_wetness(contact.x, contact.z);
                    crate::rain::dry_patch(contact.x, contact.z, vl, dt);
                    let surf_grip = ground.grip_wet(h.surf, wet);
                    let mut grip = surf_grip * crate::rain::rubber_grip(wet);
                    // sand (surface_type 4): the 20260907 rolling resistance
                    // x10; the 20261209 force step FUN_14261ca80 has no such
                    // factor (`tyretherm::Data::rr_dec`)
                    let rr_dec = self.therm_data[ax].as_ref().is_some_and(|d| d.rr_dec);
                    let rr_k = if ground.kind(h.surf) == 4 && !rr_dec { 10.0 } else { 1.0 };
                    // the compound's thermal performance curve
                    let mut temp = f32::NAN;
                    let mut core_temp = f32::NAN;
                    let grain = self.therm[k].as_ref().map_or(0.0, |th| th.grain);
                    let blister = self.therm[k].as_ref().map_or(0.0, |th| th.blister);
                    let pressure = match (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
                        (Some(d), Some(th)) => th.pressure_ratio(d),
                        _ => 0.0,
                    };
                    if let (Some(d), Some(th)) = (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
                        grip *= th.grip(d, imo);
                        if self.therm_model {
                            temp = th.model_temp(d, imo);
                        }
                        core_temp = th.core as f32;
                    }
                    // SCTM's grip input p[5] is the whole chain, as the tyre
                    // step builds it (FUN_14236b450: thermal / pressure / wear
                    // x surface grip tyre+0xa78 x the dynamic track's rubber
                    // term): it scales the peak AND the slip stiffness divides
                    // by gripSlipFactor x (grip - 1) + 1 - a tyre below its
                    // grip peaks at a smaller slip angle; on grass (M4: factor
                    // 5, grip 0.55) that goes negative and the tyre is past
                    // its peak from the first degree, as in the game.
                    // EVOVIEW_SCTM_GRIP_OUT=1: the old way (grip 1 into the
                    // model, the forces scaled after).
                    let grip_out = self.sctm_grip_out;
                    let ai_grip = self.ai_grip;
                    // p[4], the speed the falloff's slip speed and the
                    // trail's fade-in read: the tyre step writes
                    // sqrt(vlong^2 + vlat^2) of the contact in the tyre's
                    // plane (20261209 FUN_14261ca80 -> tyre+0xa78, from
                    // +0x6d0 / +0x6c0; 20260907 FUN_14236b450 +0xa30), not
                    // the 3-D speed with the normal part.
                    // EVOVIEW_TYRE_SPEED3D=1: the 3-D speed (old)
                    let tyre_speed = if self.tyre_speed3d { vc.length() } else { (vl * vl + vt * vt).sqrt() };
                    let solve = |sr: f32| {
                        let g_in = if grip_out { 1.0 } else { grip };
                        let mut o = t.solve(&Input { fz, alpha, sr, camber, speed: tyre_speed, grip: g_in, wet, temp, core_temp, grain, wear: blister, pressure, conc, ai: ai_grip > 1.0, ..Default::default() });
                        if grip_out {
                            o.fx *= grip;
                            o.fy *= grip;
                            o.mz *= grip;
                        }
                        o
                    };
                    let sr = relaxed.map_or(((self.c[k].omega * re - vl) / den).clamp(-3.0, 3.0), |r| r.1);
                    let mut o0 = solve(sr);
                    if ai_grip > 1.0 {
                        o0.fy *= ai_grip;
                        o0.c_y *= ai_grip;
                    }
                    (rec.fx_m, rec.fy_m, rec.dx, rec.dy) = (o0.fx, o0.fy, o0.dx, o0.dy);
                    if crate::envc::is_set!("EVOVIEW_RIG_DBG") && o0.fy.abs() > 3000.0 && alpha.abs() < 0.01 {
                        eprintln!("DBG k {k} fz {fz:.0} alpha {alpha:.5} sr {sr:.4} speed {:.2} grip {grip:.2} -> fx {:.0} fy {:.0}", vc.length(), o0.fx, o0.fy);
                    }
                    // slip stiffness for the implicit spin update
                    let ds = 0.002;
                    let kx = ((solve(sr + ds).fx - o0.fx) / ds).abs();
                    // The low-speed hold (20261209 FUN_14261ca80 right after
                    // the model, 20260907 str__TYRE_GENERATED_NAN_FORCE_14236b450
                    // the same): below 2 m/s of the patch's speed along the
                    // wheel (|tyre+0x6d0|) the model's forces are blended,
                    // b = clamp(0.3 + 0.5 x 0.7 |v|, 0, 1), with a viscous
                    // friction 0.035 x the radial rate (tyre+0x4d8) x the slip
                    // velocity - along the wheel w R - v (+0x6c8), across it
                    // the patch's sideways speed (+0x6c0) - each held within
                    // the model's peak x the load (out[7] Dx, out[6] Dy x
                    // +0x398): F = b F_model + (1 - b) F_viscous. At rest
                    // that is 70 % a damper on the patch, which is what holds
                    // a braked car still on a slope; the slip stiffnesses
                    // (+0x590 / +0x598) are taken before it.
                    // (EVOVIEW_TYRE_LOWSPEED_OLD=1: the model alone)
                    let mut g_visc = None;
                    if self.low_hold && vl.abs() < 2.0 {
                        let b = (vl.abs() * 0.5 * 0.7 + 0.3).clamp(0.0, 1.0);
                        let kd = self.c[k].tyre_k * 0.035;
                        let (lx, ly) = (o0.dx * fz, o0.dy * fz);
                        let vx = kd * (self.c[k].omega * re - vl);
                        let vy = kd * vt;
                        o0.fx = b * o0.fx + (1.0 - b) * vx.clamp(-lx, lx);
                        o0.fy = b * o0.fy - (1.0 - b) * vy.clamp(-ly, ly);
                        // d(F) / d(w) of the viscous part, for the implicit spin
                        g_visc = Some((b, if vx.abs() < lx { kd * re * re } else { 0.0 }));
                    }
                    self.c[k].fz = fz;
                    if let Some(st) = self.surf_stat.as_mut() {
                        let e = st.by_surf.entry(h.surf).or_default();
                        e.0 += 1;
                        e.1 += fz as f64;
                        e.2 = e.2.max(fz);
                        let at = st.at.entry(h.surf).or_default();
                        if at.len() < 12 && at.iter().all(|q: &Vec3| q.distance(hub) > 30.0) {
                            at.push(hub);
                        }
                    }
                    self.c[k].alpha = alpha;
                    self.c[k].sr = sr;
                    self.c[k].fx = o0.fx;
                    self.c[k].fy = o0.fy;
                    self.c[k].slip_k = [o0.c_y, o0.c_x];
                    self.c[k].mz = o0.mz;
                    self.c[k].grip = grip;
                    self.c[k].nd = o0.nd_slip;
                    // the friction work and rolling into the tread
                    if let (Some(d), Some(th)) = (self.therm_data[ax].as_ref(), self.therm[k].as_mut()) {
                        let v_slip = Vec2::new(self.c[k].omega * re - vl, vt).length();
                        let road = if !self.road_t.is_nan() { self.road_t } else if self.env_old { self.air_t + 8.0 * (1.0 - wet.min(1.0)) } else { 30.0 };
                        // (its load low-pass is per 3 ms step: once a step;
                        // EVOVIEW_CTRL_SUBSTEP_OLD=1 every substep)
                        if self.sub_i == 0 || ctrl_substep_old() {
                            th.rr_update(d, fz, self.c[k].omega);
                        }
                        // the friction heat reads D_y(Fz) x the surface's
                        // grip (FUN_142626af0), the old way the whole grip
                        let soft = matches!(ground.kind(h.surf), 3 | 4);
                        th.heat(d, fz, t.d_y(fz), surf_grip, grip, v_slip, self.c[k].omega, imo, road, rr_k, soft);
                        th.wear(d, fz * conc, v_slip, vc.length(), alpha, o0.nd_slip, camber, imo, surf_grip, dt);
                    }
                    // the carcass between patch and rim as a moving mass
                    // (FUN_1423752f0; in the 20261209 build FUN_142626e50,
                    // behind the switch that build ships turned to the
                    // static carcass above - EVOVIEW_TYRE_FLEX=dyn): the hub
                    // gets the patch forces through a sprung, damped mass;
                    // the wheel's spin below takes the patch's own Fx
                    let (hub_fx, hub_fy) = if self.flex == 2 && t.mass > 0.0 {
                        let cc = &t.carcass;
                        let k_tot = self.c[k].tyre_k;
                        let c0 = self.c[k].tyre_c;
                        let fy = crate::sctm::Carcass::flex_step(&mut flex[0], o0.fy, t.mass, cc.lat_flex_c * c0, cc.lat_flex_k + k_tot, dt);
                        let fx = crate::sctm::Carcass::flex_step(&mut flex[1], o0.fx, t.mass, cc.lon_flex_c * c0, cc.lon_flex_k + k_tot, dt);
                        self.c[k].flex = flex;
                        (fx, fy)
                    } else {
                        (o0.fx, o0.fy)
                    };
                    // the load along the probes' weighted normal as the game
                    // has it (not renormalised: |n| < 1 where they disagree)
                    let nf = pc.as_ref().map_or(n, |p| p.n_raw);
                    let f = nf * fz + wf * hub_fx + wl * hub_fy;
                    self.f_tyres += wf * hub_fx + wl * hub_fy;
                    if ax == 0 {
                        // what the rack feels: the tyre's whole force about the
                        // hub's steering axis (caster trail, scrub, kingpin
                        // inclination) plus its aligning moment; the plain Mz
                        // without the geometry
                        let kp = match (kn, self.kingpin[k]) {
                            // the rods' steering axis, lower ball up to the upper
                            (Some(kn), _) => Some((kn.kp.0 + kn.rot * self.kp_shift[k], kn.kp.1)),
                            // the explicit rig: the game's points on their
                            // bodies - the hub's at the hub, the chassis'
                            // at the wheel's design point on the chassis
                            // (KpDef); EVOVIEW_FFB_AXIS_OLD=1: all at the hub
                            (None, Some((pt, dir))) => match self.kp_game[k].filter(|_| !self.ffb_axis_old) {
                                Some(def) => def.axis(hub, r, anchor_w, r),
                                None => Some((hub + r * pt, (r * dir).normalize_or_zero())),
                            },
                            _ => None,
                        };
                        // the game's (tyre force step 20261209 FUN_14261ca80
                        // -> the suspension's vt+0x20 addForceAtPos flag 1,
                        // e.g. DW 0x1426a1500): only the road-plane force
                        // Fx + Fy at the contact (EVOVIEW_FFB_FZ=1 puts the
                        // load back), and vt+0x28 addTorque(Mz x the normal
                        // the tyre hands on, tyre+0x6a8: the probes' raw
                        // weighted one; EVOVIEW_FFB_NRAW_OLD=1: the unit one)
                        let fs = if self.ffb_fz { f } else { wf * hub_fx + wl * hub_fy };
                        let nm = if self.ffb_nraw_old { n } else { nf };
                        let contrib = match kp {
                            Some((a, kd)) => (contact - a).cross(fs).dot(kd) + o0.mz * kd.dot(nm),
                            None => o0.mz,
                        };
                        mz_front += contrib;
                        if let Some(rec) = self.rack_rec.as_mut() {
                            rec.push(RackRec { t: self.t, k, links: kn.is_some(), p: contact, f: fs, mz: o0.mz, n, n_raw: nf, hub, hub_rot: kn.map_or(r, |kn| kn.rot), base: anchor_w, body_rot: r, steer: self.steer, axis: kp, contrib });
                        }
                    }
                    // the part along the hub's slide goes to the hub; the rest
                    // straight into the body at the roll centre
                    if ode_on {
                        // all of it on the hub; the slider hands the
                        // off-axis part to the chassis
                        // (the rods: at the patch itself, no roll centre)
                        let at = if kn.is_some() { contact } else { contact + n * self.rc_height };
                        f_hub[k] += f;
                        // The game's Car ctor sets car+0x8af8 = 2 (20261209
                        // 0x14244b0b7; 20260907 car+0x8cf0 = 2 at
                        // 0x14220a03b, never written again) and the tyre
                        // copies it (tyre+0xaa8, init FUN_142620920). With
                        // it the tyre force step (FUN_14261ca80 ->
                        // FUN_14261c810; 20260907 FUN_14236b450 ->
                        // FUN_14236b1e0) hands the road-plane force
                        // (Fx + Fy, not the load) to the suspension's
                        // vt+0xc8 (DW FUN_1426a17a0, strut FUN_1426ab850,
                        // axle FUN_1426b7ad0, new multilink FUN_1426befa0:
                        // all alike) as a force at the hub body's centre
                        // plus its moment about it (in the wheel frame, vt+8:
                        // the hub turned by its static camber): on a driven
                        // wheel (tyre+0x8d8, 20260907 +0x870) the moment's
                        // part about the frame's x - the spin axis - goes on
                        // the CHASSIS (susp+8, addTorque vt+0x180), the rest
                        // on the hub; an undriven wheel's hub takes it all
                        // (the force at the contact). So a driven wheel's
                        // Fx x R is reacted inboard, as through a drive
                        // shaft, and never reaches the linkage.
                        // The default (EVOVIEW_HUB_TORQUE_GAME=0: all on
                        // the hub, as before). One departure: a driven wheel
                        // its brake holds at a standstill (braked, spin
                        // exactly 0 at the step's start, the car at 1 m/s
                        // or less) keeps the moment on its hub, as an undriven
                        // one does (EVOVIEW_M2_HELD=game: the game's
                        // routing for it too; see m2_held_hub)
                        let f_road = wf * hub_fx + wl * hub_fy;
                        let held = brakes[k] > 0.0 && self.c[k].omega == 0.0 && v_car <= 1.0;
                        let held_hub = self.m2_held_hub && held;
                        let driven = shares[k] > 0.0 && !self.hub_torque_old && !held_hub;
                        let (th, tc) = hub_moment_split(at - hub, f_road, nf * fz, spin_ax, driven);
                        t_hub[k] += th;
                        if k >= 2 && two_bodies {
                            t_rear += tc;
                        } else {
                            t_body += tc;
                        }
                        if let Some(rec) = self.split_rec.as_mut() {
                            rec.push(SplitRec { k, hub, rot: kn.map_or(r, |kn| kn.rot), spin: spin_ax, at, f_road, f_load: nf * fz, driven, game_driven: shares[k] > 0.0, held, brake: brakes[k], fx: o0.fx * re, t_hub: th, t_chassis: tc });
                        }
                    } else {
                        let along = f.dot(up);
                        f_hub_u += along;
                        let rest = f - up * along;
                        apply(&mut f_body, &mut t_body, rest, contact + n * self.rc_height, self.cg);
                        // The game's tyre puts its load on the hub body at
                        // the contact (tyre step 20261209 FUN_142624350:
                        // hub slot 0x20, addForceAtPos, load x normal at the
                        // probes' point), which trails the axle by 0.1 R and
                        // sits off it with the camber; the linkage hands
                        // that moment to the chassis. Here the hub only
                        // slides along up through the hub's point, so the
                        // part along up enters the body there through the
                        // spring - its moment about that line goes on the
                        // body as a couple (all a rigid slider passes on).
                        // Without it the explicit cars stood 1.1-1.5 % of
                        // their weight rearward of their data (M4 GT3 47.0
                        // % front against 48.2 with its hubs and contacts).
                        // EVOVIEW_EXPL_PATCH_OLD=1: no couple, as before
                        if !expl_patch_old() {
                            // EVOVIEW_EXPL_PATCH_AXIS=lon / lat (diagnostic):
                            // only the contact's offset along the hub's
                            // forward / sideways axis (the pitch / roll part)
                            let d = match expl_patch_axis() {
                                1 => fw * fw.dot(contact - hub),
                                2 => {
                                    let s = up.cross(fw);
                                    s * s.dot(contact - hub)
                                }
                                _ => contact - hub,
                            };
                            t_body += d.cross(up * along);
                        }
                    }
                    // the aligning moment on the car: the tyre step adds the
                    // model's raw Mz (out[2]) about the contact normal to
                    // the hub (20260907 str__TYRE_GENERATED_NAN_FORCE
                    // 0x14236b450 -> hub vt+0x28 addTorque(Mz n); 20261209
                    // FUN_14261ca80 the same) - the steering takes the part
                    // about its axis (the rack, above), the chassis the
                    // rest. mzTweakMult (TyresModelData f15, 0.6) scales
                    // only a stored copy (tyre+0x3a0 / +0x3e8 = f15 x Mz)
                    // that no physics or FFB code reads.
                    // EVOVIEW_TYRE_MZ=0: no aligning moment on the car
                    if self.tyre_mz {
                        if ode_on {
                            t_hub[k] += nf * o0.mz;
                        } else {
                            t_body += nf * o0.mz;
                        }
                    }
                    // the surface's damping (FUN_142624350 after the force
                    // step; 20260907: the same, on car+0x360): each tyre
                    // touching it drags the chassis body (tyre+0xa98) by
                    // -damping x its mass x its velocity, at its centre
                    let sd = if self.surface { ground.damping(h.surf) } else { 0.0 };
                    if sd > 0.0 {
                        f_body -= self.v * (sd * self.mass);
                        // and on soft ground (the record's +0x40 flag; tyre+0x32
                        // clear) the hub too, by -2 damping x its mass x its
                        // velocity, and the chassis's spin by -100 damping
                        // |w| w x the chassis's mass (20261209 only)
                        if ground.soft(h.surf) {
                            let fh = hub_v * (-2.0 * sd * self.m_unsprung[ax]);
                            if ode_on {
                                f_hub[k] += fh;
                            } else {
                                let along = fh.dot(up);
                                f_hub_u += along;
                                apply(&mut f_body, &mut t_body, fh - up * along, hub, self.cg);
                            }
                            t_body += self.w * (-100.0 * sd * self.w.length() * self.mass);
                        }
                    }

                    // wheel spin: drive - Fx R - brake, implicit in kx
                    let iw = t.inertia + ie * shares[k] * if shares[k] > 0.0 { 1.0 } else { 0.0 };
                    let g = kx * re * relaxed.map_or(re / den, |r| r.2);
                    let g = g_visc.map_or(g, |(b, gv)| b * g + (1.0 - b) * gv);
                    self.c[k].spin_g = g;
                    if awd_new {
                        let rr = match (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
                            (Some(d), Some(th)) if !self.no_rr => th.rr_torque(d, fz, self.c[k].omega) * rr_k,
                            _ => 0.0,
                        };
                        spin[k] = Spin { tau: -o0.fx * re, g: if game_spin { 0.0 } else { g }, brake: brakes[k] + rr, flat: Some((sr, vl.abs(), fz, surf_grip)) };
                    }
                    let mut om;
                    if game_spin {
                        // the game's explicit step (spin_game): the feedback
                        // torque at the spin the step started with
                        let w0 = self.c[k].omega;
                        let rr = match (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
                            (Some(d), Some(th)) if !self.no_rr => th.rr_torque(d, fz, w0) * rr_k,
                            _ => 0.0,
                        };
                        let t_fb = -o0.fx * re - (brakes[k] + rr) * sgn0(w0);
                        rec.rr = rr;
                        // FUN_1426274f0: the latch holds while the brake
                        // holds the patch's torque and the wheel is slow -
                        // on an undriven wheel only: its keep test also asks
                        // tyre+0x8d8 (driven) == 0, so a driven wheel's latch
                        // is cleared every step and set again only by a sign
                        // change (EVOVIEW_DRIVEN_LATCH_OLD=1: kept as an
                        // undriven wheel's)
                        let driven = pair_new && shares[k] > 0.0;
                        if self.c[k].latch && (!((o0.fx * re).abs() <= brakes[k] && w0.abs() < 1.0) || (driven && !driven_latch_old())) {
                            self.c[k].latch = false;
                        }
                        om = w0 + dt / iw * (t_drive[k] + t_fb);
                        if pair_new && shares[k] > 0.0 {
                            // a driven wheel: latched when its spin has
                            // changed sign since the last step with the
                            // patch under 1 m/s; never zeroed alone
                            if sgn0(w0) != sgn0(self.c[k].w_prev) && tyre_speed < 1.0 {
                                self.c[k].latch = true;
                            }
                            self.c[k].w_prev = w0;
                            om_tyre[k] = w0 + dt / t.inertia * (t_drive[k] + t_fb);
                        } else {
                            // FUN_1426273f0: a sign change over the step
                            // latches and zeroes the wheel
                            if sgn0(om) != sgn0(self.c[k].w_prev) {
                                self.c[k].latch = true;
                            }
                            self.c[k].w_prev = om;
                            if self.c[k].latch {
                                om = 0.0;
                            }
                        }
                        held[k] = self.c[k].latch;
                        self.c[k].t_ground = t_fb;
                    } else {
                        om = self.c[k].omega + dt / iw * (t_drive[k] - o0.fx * re) / (1.0 + dt * g / iw);
                        // rolling resistance (the tyre's own, tyre+0x400; x10 in
                        // sand) stops the wheel like a brake does
                        let rr = match (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
                            (Some(d), Some(th)) if !self.no_rr => th.rr_torque(d, fz, om) * rr_k,
                            _ => 0.0,
                        };
                        rec.rr = rr;
                        let tb = (brakes[k] + rr) * dt / iw;
                        let om_free = om;
                        om = if om.abs() <= tb { 0.0 } else { om - om.signum() * tb };
                        held[k] = om == 0.0;
                        if pair_new && shares[k] > 0.0 {
                            // the same step on the tyre's inertia alone
                            let it = t.inertia;
                            let o = self.c[k].omega + dt / it * (t_drive[k] - o0.fx * re) / (1.0 + dt * g / it);
                            let tb = (brakes[k] + rr) * dt / it;
                            om_tyre[k] = if o.abs() <= tb { 0.0 } else { o - o.signum() * tb };
                        }
                        // what the road and the brake put on the wheel: the
                        // patch's Fx at the spin it was solved at, and the brake
                        // and rolling torque as applied (a held wheel's brake
                        // only as much as it took to hold it)
                        self.c[k].t_ground = -o0.fx * re + (om - om_free) * iw / dt;
                    }
                    self.c[k].om_ground = self.c[k].omega;
                    if let Some(v) = self.tyre_rec.as_mut() {
                        (rec.fx, rec.fy, rec.ta1, rec.sr1, rec.w1, rec.latch1, rec.t_fb, rec.iw) = (o0.fx, o0.fy, self.c[k].relax_ta, self.c[k].relax_sr, om, self.c[k].latch, self.c[k].t_ground, iw);
                        v.push(rec);
                    }
                    if !awd_new {
                        self.c[k].omega = om;
                        if let (Some(d), Some(th)) = (self.therm_data[ax].as_ref(), self.therm[k].as_mut()) {
                            th.flat_spot(d, om, sr, vl.abs(), fz, surf_grip, dt);
                        }
                    }
                    // the model's out[8], stored at the end of the step
                    // (the rolling resistance above read the last one)
                    if let Some(th) = self.therm[k].as_mut() {
                        th.slip_sum = o0.slip_sum;
                    }
                }
            }
            if let (Some(d), Some(th)) = (self.therm_data[ax].as_ref(), self.therm[k].as_mut()) {
                let wet = if self.c[k].on_ground { crate::rain::track_wetness() } else { 0.0 };
                if let Some((bd, bh)) = self.brake_heat[k].as_ref() {
                    th.brake_heat(d, bh.radiation(bd, self.air_t), dt);
                }
                th.step(d, dt, self.c[k].omega, self.air_t, wet);
                th.blanket(d, v_car);
            }
            if !self.c[k].on_ground {
                // off the ground the patch lets go of its slip
                self.c[k].relax_ta = 0.0;
                self.c[k].relax_sr = 0.0;
                self.c[k].spin_g = 0.0;
                let iw = t.inertia;
                let mut om;
                if game_spin {
                    // the same explicit step with no patch force
                    let w0 = self.c[k].omega;
                    let t_fb = -brakes[k] * sgn0(w0);
                    let driven = pair_new && shares[k] > 0.0;
                    if self.c[k].latch && (w0.abs() >= 1.0 || (driven && !driven_latch_old())) {
                        self.c[k].latch = false;
                    }
                    om = w0 + dt / iw * (t_drive[k] + t_fb);
                    if driven {
                        // (off the ground the patch's speed reads 0: a sign
                        // change latches, FUN_142624350's driven branch)
                        if sgn0(w0) != sgn0(self.c[k].w_prev) && !driven_latch_old() {
                            self.c[k].latch = true;
                        }
                        self.c[k].w_prev = w0;
                    } else {
                        if sgn0(om) != sgn0(self.c[k].w_prev) {
                            self.c[k].latch = true;
                        }
                        self.c[k].w_prev = om;
                        if self.c[k].latch {
                            om = 0.0;
                        }
                    }
                    held[k] = self.c[k].latch;
                    self.c[k].t_ground = t_fb;
                } else {
                    let tb = brakes[k] * dt / iw;
                    om = self.c[k].omega + dt / iw * t_drive[k];
                    let om_free = om;
                    om = if om.abs() <= tb { 0.0 } else { om - om.signum() * tb };
                    self.c[k].t_ground = (om - om_free) * iw / dt;
                }
                om_tyre[k] = om;
                self.c[k].om_ground = self.c[k].omega;
                if awd_new {
                    spin[k] = Spin { brake: brakes[k], ..Default::default() };
                } else {
                    self.c[k].omega = om;
                }
            }
            // hub along the body's up: its own forces minus the anchor's
            // acceleration (the frame it slides in), damper implicit
            // the hub's own velocity along the strut, against the anchor's
            // (body translation + rotation): damper implicit between them
            if let Some(kn) = kn {
                // the spring on its own line (susp holds the spring and the
                // stops; the main damper is c_eff, as on the explicit path);
                // the hub takes its share at the ball, the arm's body pivot
                // the rest
                let fs = (susp[k] + c_eff[k] * self.c[k].xv) * kn.per_wheel;
                let fh = -kn.axis * fs * kn.hub_share;
                f_hub[k] += fh;
                t_hub[k] += (kn.bottom - hub).cross(fh);
                // the rear coilovers push on the rear axle's body
                let (fb, tb) = if k >= 2 && two_bodies { (&mut f_rear, &mut t_rear) } else { (&mut f_body, &mut t_body) };
                apply(fb, tb, kn.axis * fs, kn.top, self.cg);
                // the anti-roll bar at the wheel centres, along the up of
                // the body the corner hangs on (FUN_142697a20; on a strut or
                // coilover corner kn.axis is the spring's line, which
                // EVOVIEW_ARB_AXIS_OLD=1 keeps)
                // (the chassis' share at the wheel centre, as the game's
                // bar pushes it; EVOVIEW_ARB_COIL_OLD=1: at the hub's
                // reference point)
                if arb_wheel[k] != 0.0 {
                    let dir = crate::rigwish::Links::arb_dir(&kn);
                    f_hub[k] -= dir * arb_wheel[k];
                    let at = if crate::rigwish::Links::arb_coil_old() { kn.href } else { hub };
                    apply(fb, tb, dir * arb_wheel[k], at, self.cg);
                }
                if kn.hub_share < 1.0 {
                    apply(fb, tb, -kn.axis * fs * (1.0 - kn.hub_share), kn.pivot, self.cg);
                }
                self.c[k].angle += self.c[k].omega * dt;
                continue;
            }
            if ode_on {
                // spring and stops (susp) plus the main damper (c xv)
                // between hub and chassis, as the explicit path's body sees
                let fs = susp[k] + c_eff[k] * self.c[k].xv;
                f_hub[k] -= up * fs;
                apply(&mut f_body, &mut t_body, up * fs, anchor_w, self.cg);
                self.c[k].angle += self.c[k].omega * dt;
                continue;
            }
            let mu = self.m_unsprung[ax];
            let va = (self.v + self.w.cross(anchor_w - self.cg)).dot(up);
            let u = va + self.c[k].xv;
            let c = c_eff[k];
            let u_new = (u + dt / mu * (f_hub_u + c * va)) / (1.0 + dt * c / mu);
            let xv = u_new - va;
            self.c[k].xv = xv;
            self.c[k].x += xv * dt;
            self.c[k].angle += self.c[k].omega * dt;
            // the body feels spring + damper at the anchor (equal, opposite)
            apply(&mut f_body, &mut t_body, up * (susp[k] + c * xv), anchor_w, self.cg);
        }
        if rear_frame.is_some() {
            f_rear += f_body;
            t_rear += t_body;
            (f_body, t_body, self.q, self.v, self.w) = front_hold;
        }
        // Flat spots (and blisters) thump the rack once a wheel turn
        // (getFFB 0x142467ef0, flat_spot_rack)
        let flat = self.therm[0].as_ref().map_or(0.0, |t| t.flat).max(self.therm[1].as_ref().map_or(0.0, |t| t.flat));
        let blister = self.therm.iter().flatten().map(|t| t.blister).fold(0.0f32, f32::max);
        mz_front -= flat_spot_rack(&mut self.vib_phase, [self.c[0].omega, self.c[1].omega], flat, blister, self.vib_gain, [self.c[0].fz, self.c[1].fz], dt, self.ffb_flat_old);
        self.mz_front = mz_front;
        self.mz_sum += mz_front;
        self.mz_n += 1;
        // eLSD lock controllers (FUN_1422e9300)
        if ctrl_tick && self.lock_ctrl.iter().any(|c| c.is_some()) {
            let inp = self.ctrl_inputs();
            for i in 0..3 {
                self.lock_out[i] = self.lock_ctrl[i].as_mut().map(|c| c.step(&inp));
            }
        }
        let (lock_out, maxb) = (self.lock_out, self.lock_max_between);
        // max_between_lsd_and_elsd: the controller's lock or the LSD ramp's,
        // whichever is more; the Dec build (FUN_14254af60) takes the coast
        // ramp as |T| x coast (the Sept FUN_1422e9300's coast x T is
        // negative, so it never won). EVOVIEW_LOCK_SEPT=1: the Sept form.
        let sept = crate::envc::is_set!("EVOVIEW_LOCK_SEPT");
        let elsd = move |i: usize, df: &crate::evophys::Diff, t_in: f32, mech: f32| -> f32 {
            match lock_out[i] {
                Some(c) if maxb && !sept => c.max(if t_in > 0.0 { df.power * t_in } else { (df.coast * t_in).abs() }),
                Some(c) if maxb => c.max(if t_in > 0.0 { df.power } else { df.coast } * t_in),
                Some(c) => c,
                None => mech,
            }
        };
        if awd_new {
            // the ERS's front motors (left, right) on our FL / FR
            spin[1].tau += self.ers_front[0];
            spin[0].tau += self.ers_front[1];
            self.awd_solve(&spin, t_axle, ie, dt);
        }
        // AWD: the data's front / centre / rear diffs and its clutches
        // (EVOVIEW_AWD_OLD=1; awd_solve otherwise)
        if self.awd.is_some() && !awd_new {
            let inp = self.ctrl_inputs();
            let iw: [f32; 4] = std::array::from_fn(|k| self.tyre[k / 2].map_or(1.0, |t| t.inertia) + ie * shares[k]);
            let fx: [f32; 4] = std::array::from_fn(|k| self.c[k].fx);
            let fs = self.front_share;
            let awd = self.awd.as_mut().unwrap();
            // each wheel pair through its axle's diff (ours FR FL RR RL)
            for (ax, df) in [(0usize, awd.front), (1, awd.rear)] {
                if let Some(df) = df {
                    let share = if ax == 0 { fs } else { 1.0 - fs };
                    let (r, l) = (ax * 2, ax * 2 + 1);
                    let lock = elsd(ax * 2, &df, t_axle * share, df.lock(t_axle * share, fx[l], fx[r])) * diff_scale();
                    couple(&mut self.c, &[l], &[r], &iw, lock * 0.5, dt);
                }
            }
            if let Some(df) = awd.centre {
                let lock = elsd(1, &df, t_axle, df.lock(t_axle, fx[0] + fx[1], fx[2] + fx[3]));
                couple(&mut self.c, &[0, 1], &[2, 3], &iw, lock * 0.5, dt);
            }
            for c in &mut awd.clutches {
                c.lock = (c.preload + if c.ctrl.is_empty() { 0.0 } else { c.ctrl.step(&inp) }).max(0.0);
                // the clutch joins its side to the box: the driven axle
                let driven: &[usize] = if fs >= 0.5 { &[0, 1] } else { &[2, 3] };
                let side: &[usize] = match c.pos {
                    1 => if fs >= 0.5 { &[2, 3] } else { &[0, 1] },
                    2 => &[3],
                    3 => &[2],
                    _ => continue,
                };
                if side.iter().any(|k| driven.contains(k)) {
                    continue;
                }
                couple(&mut self.c, driven, side, &iw, c.lock, dt);
            }
        }
        // the diff: equalise the driven pair within its lock
        let (lk, rk) = if self.front_share >= 1.0 { (1, 0) } else { (3, 2) };
        if let Some(tl) = self.tyre[lk / 2].filter(|_| self.awd.is_none()) {
            let tl_inertia = tl.inertia;
            let iw = tl.inertia + ie * 0.5;
            let dw = self.c[lk].omega - self.c[rk].omega;
            // a Torsen reads the two tyres' feedback torque (FUN_1422e6120
            // hands FUN_1422e7180 tyre+0x410, 20261209 +0x460: -Fx R, the
            // brake and the rolling resistance, N m); EVOVIEW_TORSEN_FX=1
            // the old Fx in newtons
            let (tl, tr) = if crate::evophys::torsen_fx() { (self.c[lk].fx, self.c[rk].fx) } else { (self.c[lk].t_ground, self.c[rk].t_ground) };
            // the ramp LSD's plate mu reads the thermal curve at last step's
            // temperature and the rpm curve at this |dw| (FUN_1422e7180
            // case 0); the plates then heat with lock x |dw| and cool in
            // the air stream (Diff::heat; EVOVIEW_DIFF_THERMAL_OFF=1: the
            // data's mu, no heat)
            if pair_new {
                // the game's form (20261209 FUN_142548dc0 -> FUN_14254b0f0):
                // the lock and its plate mu at the speed difference the step
                // started with
                let d0 = om_start[lk] - om_start[rk];
                let lock = elsd(if lk < 2 { 0 } else { 2 }, &self.diff, t_axle, self.diff.lock_dw(t_axle, tl, tr, d0)) * diff_scale();
                if self.diff.kind == crate::evophys::DiffKind::Lsd && crate::evophys::diff_thermal_on() {
                    let sp = self.speed().abs();
                    self.diff.heat(lock, d0, sp, self.air_t, dt);
                }
                let m = 0.5 * (self.c[lk].omega + self.c[rk].omega);
                let (wl, wr) = axle_pair(self.diff.kind, lock, m, om_tyre[lk] - om_tyre[rk], d0, tl, tr, tl_inertia, dt);
                self.c[lk].omega = wl;
                self.c[rk].omega = wr;
                // After the diff the game checks the driven pair (20261209
                // FUN_1425464e0, 20260907 FUN_1422e4930, both called from the
                // driveline step right after the diff): with both wheels
                // latched by their brakes, the torque into the axle (the
                // clutch's slip torque with the engine let go, drivetrain
                // +0x2d8 set) no more than the two brakes hold
                // (max(handbrake, ABS x brake) each) and the car at 1 m/s or
                // less (car+0x8f2c), it zeroes the box input and both wheel
                // shafts; with the engine coupled it leaves them. Without it
                // the diff's lock, taken at the speed difference the step
                // started with, kicks the held pair apart each step and back
                // the next - a limit cycle at the step rate once one 3 ms
                // kick passes the diff's 0.1 rad/s snap band (the Dallaras at
                // EVOVIEW_RIG_SUB=1). EVOVIEW_PAIR_HOLD_OLD=1: no zeroing.
                if held[lk] && held[rk] && !pair_hold_old() {
                    if self.v.length() <= 1.0 && t_axle.abs() <= brakes[lk] + brakes[rk] {
                        if !locked_now {
                            self.c[lk].omega = 0.0;
                            self.c[rk].omega = 0.0;
                            if let Some(t) = self.torsion.as_mut() {
                                t.offset = 0.0;
                            }
                        }
                    } else if game_spin {
                        // (the explicit step's latches: let go)
                        self.c[lk].latch = false;
                        self.c[rk].latch = false;
                    }
                }
            } else {
                let lock = elsd(if lk < 2 { 0 } else { 2 }, &self.diff, t_axle, self.diff.lock_dw(t_axle, tl, tr, dw)) * diff_scale();
                if self.diff.kind == crate::evophys::DiffKind::Lsd && crate::evophys::diff_thermal_on() {
                    let sp = self.speed().abs();
                    self.diff.heat(lock, dw, sp, self.air_t, dt);
                }
                let (wl, wr) = axle_pair_old(lock, self.c[lk].omega, self.c[rk].omega, iw, dt);
                self.c[lk].omega = wl;
                self.c[rk].omega = wr;
            }
        }

        if !crate::envc::is_set!("EVOVIEW_RIG_NOWALLS") {
            self.walls(ground);
        }
        self.floor_ground(ground, dt);
        self.body_ground(ground);

        if let Some(mut l) = self.links.take() {
            // the rack: steer on the fronts, the setup's toe on all four
            // (toe-in turns a left wheel's nose right)
            let ang = [0usize, 1, 2, 3].map(|k| if k < 2 { self.steer * self.rack_gain[k] } else { self.rear_steer } + if k % 2 == 1 { -self.toe[k / 2] } else { self.toe[k / 2] }
                + self.damage.toe(GAME_IX[k], l.rack_per_rad(k)));
            l.set_wheel_angles(ang);
            l.set_drive_torque(t_box);
            // walls() and body_ground() moved the chassis and changed its
            // velocity: hand that to the rods' world before it steps, or
            // the step integrates the old state and the push-out is lost
            // (the car drove through barriers)
            l.sync(self.cg, self.q, self.v, self.w);
            let (cg, q, v, w) = l.step([f_body, f_rear], [t_body, t_rear], &f_hub, &t_hub, dt);
            self.links = Some(l);
            self.acc_prev = (v - self.v) / dt;
            (self.cg, self.q, self.v, self.w) = (cg, q, v, w);
            return;
        }
        if let Some(mut ode) = self.ode.take() {
            let frame = crate::rigode::Frame {
                cg: self.cg,
                q: self.q,
                v: self.v,
                w: self.w,
                cg_local: self.cg_local,
                anchor: &self.anchor,
                x_static: &self.x_ref,
                x: self.c.map(|c| c.x),
                xv: self.c.map(|c| c.xv),
                f_body,
                t_body,
                f_hub,
                t_hub,
            };
            let (cg, q, v, w, hubs) = ode.step(&frame, dt);
            self.ode = Some(ode);
            self.acc_prev = (v - self.v) / dt;
            (self.cg, self.q, self.v, self.w) = (cg, q, v, w);
            for k in 0..4 {
                self.c[k].x = hubs[k].x;
                self.c[k].xv = hubs[k].xv;
            }
            return;
        }
        // the chassis' twist (ExplTwist): the hinge's degree of freedom,
        // then the main body's spin about the hinge axis from its own
        // torque and the twist's
        if let Some(mut tw) = self.twist.filter(|_| rear_frame.is_some()) {
            let zb = r * Vec3::Z;
            let hw = self.cg + r * tw.h;
            let grav = Vec3::new(0.0, -self.mass * G, 0.0);
            let tau_f = zb.dot(t_body + (self.cg - hw).cross(f_body - grav));
            let tau_r = zb.dot(t_rear + (self.cg - hw).cross(f_rear));
            let (kk, cc) = (tw.k * TORSION_DEG, tw.c * TORSION_DEG);
            let inv = 1.0 / tw.i_f + 1.0 / tw.i_r;
            let a0 = tau_r / tw.i_r - tau_f / tw.i_f;
            let rate = (tw.rate + dt * (a0 - inv * kk * tw.phi)) / (1.0 + dt * inv * (cc + dt * kk));
            let phi = tw.phi + dt * rate;
            let tq = kk * phi + cc * rate;
            f_body += f_rear;
            t_body += t_rear;
            let tz = zb.dot(t_body);
            t_body += zb * (self.inertia.z * (tau_f + tq) / tw.i_f - tz);
            (tw.phi, tw.rate) = (phi, rate);
            self.twist = Some(tw);
        }
        // ---- body integration (semi-implicit Euler)
        // The hubs slide only along up, so across up they move with the
        // body: forces there accelerate body + hubs, and the hubs' weight
        // across up (on a slope) pulls too. Without this the tyres pushed
        // only the sprung mass - ~13% free grip, traction and braking
        // against the ODE modes, whose hubs are bodies.
        // EVOVIEW_RIG_HUBRIDE=0: the old body-only sum.
        let acc = if self.hub_ride {
            let up = self.up();
            let mu = 2.0 * (self.m_unsprung[0] + self.m_unsprung[1]);
            let g = Vec3::new(0.0, -G, 0.0);
            let (fa, ga) = (up * f_body.dot(up), up * g.dot(up));
            fa / self.mass + (f_body - fa + (g - ga) * mu) / (self.mass + mu)
        } else {
            f_body / self.mass
        };
        self.v += acc * dt;
        self.acc_prev = acc;
        self.cg += self.v * dt;
        let i_world = r * self.i_full * r.transpose();
        let gyro = self.w.cross(i_world * self.w);
        self.w += i_world.inverse() * (t_body - gyro) * dt;
        let wq = Quat::from_xyzw(self.w.x, self.w.y, self.w.z, 0.0);
        self.q = (self.q + wq * self.q * (0.5 * dt)).normalize();
    }
}

/// The ground a tyre of radius `r` at `hub` stands on: (height under the
/// hub, normal, surface). ⚠ The single triangle under the hub is not it:
/// kerbs are modelled with ridges (Imola's KERB faces lean 50 deg), and the
/// hub's distance to that steep plane read as 13-14 cm of tyre squash with
/// the force thrown 50 deg sideways (EVOVIEW_COLLIDE_LOG: ~90 NJUMP / PEN
/// events a lap at Imola). The game casts per wheel against the mesh
/// (OPCODE ray colliders); here the tyre is a disc in its own plane:
/// - the ground is sampled along the wheel's heading at d = -0.95 r ..
///   0.95 r and joined into a polyline; the contact is the point of it
///   that reaches deepest into the disc (on each segment the maximum of
///   h(d) + sqrt(r^2 - d^2) has a closed form), so a step ahead ramps in
///   continuously as the wheel rolls onto it and the gaps between ridges
///   are bridged;
/// - the normal runs from that contact point to the hub - the plane's own
///   normal on a slope, tilted back against a step's edge - plus the
///   camber from two samples across the tread; limited to 30 / 20 deg, so
///   a ridge face never throws the car sideways;
/// - anything above the hub is not ground (the body's walls take it).
pub fn tyre_envelope(ground: &Ground, hub: Vec3, fw: Vec3, up: Vec3, steer: f32, r: f32, centre: Hit) -> Option<(f32, Vec3, u16)> {
    let heading = Quat::from_axis_angle(up, steer) * fw;
    let fh = Vec3::new(heading.x, 0.0, heading.z).normalize_or_zero();
    if fh == Vec3::ZERO {
        return None;
    }
    let lh = Vec3::new(fh.z, 0.0, -fh.x);
    let top = hub.y + 0.02;
    // the geometry only: the surface's sinHeight bumps (grass, sand) go on
    // the height under the hub below - in the samples they tilted the
    // normal +-11 deg at ~90 Hz across grass at speed
    let h_at = |q: Vec3| ground.probe(q.x, q.z, top).map(|h| (h.y, h.surf));
    const N: usize = 11;
    let mut pts: [Option<(f32, f32, u16)>; N] = [None; N];
    for (i, p) in pts.iter_mut().enumerate() {
        let d = r * 0.95 * (2.0 * i as f32 / (N - 1) as f32 - 1.0);
        *p = h_at(hub + fh * d).map(|(y, s)| (d, y, s));
    }
    // deepest point of the polyline into the disc: lift = h(d) + sqrt(r^2 - d^2)
    let mut best: Option<(f32, f32, f32, u16)> = None; // lift, d, h, surface
    let mut consider = |d: f32, h: f32, s: u16| {
        let lift = h + (r * r - d * d).max(0.0).sqrt();
        if best.map_or(true, |b| lift > b.0) {
            best = Some((lift, d, h, s));
        }
    };
    for i in 0..N {
        let Some((d0, h0, s0)) = pts[i] else { continue };
        consider(d0, h0, s0);
        let Some((d1, h1, s1)) = pts.get(i + 1).copied().flatten() else { continue };
        let m = (h1 - h0) / (d1 - d0);
        let d = (r * m / (1.0 + m * m).sqrt()).clamp(d0, d1);
        consider(d, h0 + m * (d - d0), if d - d0 < d1 - d { s0 } else { s1 });
    }
    let (_, d, h, surf) = best?;
    // contact -> hub, in the wheel's plane
    let (dx, dy) = (-d, hub.y - h);
    let dist = (dx * dx + dy * dy).sqrt();
    let lim = 0.58; // tan 30 deg
    let slope_f = if dy > 1e-4 { (-dx / dy).clamp(-lim, lim) } else { 0.0 };
    let w = 0.12;
    let slope_l = match (h_at(hub + lh * w), h_at(hub - lh * w)) {
        (Some(a), Some(b)) => (a.0 - b.0) / (2.0 * w),
        // one side off an edge: the centre triangle's camber
        _ => if centre.n.y > 0.5 { -centre.n.dot(lh) / centre.n.y } else { 0.0 },
    };
    // across the tread at most 20 deg: straddling a kerb's edge the two
    // samples see its whole height over 24 cm
    let nrm = (Vec3::Y - fh * slope_f - lh * slope_l.clamp(-0.36, 0.36)).normalize();
    // as a height under the hub, for the caller's (hub.y - gy) n.y
    Some((hub.y - dist / nrm.y + ground.bump(surf, hub.x, hub.z), nrm, surf))
}

/// The game's tyre contact (20261209: FUN_142622d10 casts, FUN_1426236f0
/// loads, FUN_142623d90 combines; FUN_1423722b0 & co in 20260907): three
/// probes across the tread, each a ray down the hub's own up axis.
///
/// In the hub's frame (x its left, y up, z its nose) the probes start at
///   x = 0.85 x width / 2 x (-1, 0, +1),  z = 0.1 R x (+1, -1, +1)
/// - the outer two ahead of the axle, the middle one behind it - and the
/// ray runs from R above that point down the hub's -y (Ground::ray: the
/// first ground on it - the triangle under it and the ray's point on its
/// plane). A probe's depth is how far its tip (R_i down the ray; R_i = R
/// but for the carcass's tilt, `tilt` per metre across) stands under the
/// plane it hit:
///   depth = (hit - tip) . normal,  clamped to 0 .. the sidewall's height
/// after the surface's ripple and road noise moved the hit's height
/// (Ground::ripple / road_noise at the hit's x, z, on the record the tyre
/// holds at that moment: the left probe is cast before the middle one
/// picks this step's surface, so it reads the last step's). No hit:
/// depth 0, normal = the hub's up. Every probe counts whatever its
/// ground's normal; the whole tyre stands down when the hub's up has a
/// world y of 0.35 or less (FUN_142624350: the caller).
///
/// `old` (EVOVIEW_PROBES_OLD=1): as first ported - the ground straight
/// under each tip, nothing above the probe's start (+2 cm), a ground the
/// hub's up meets at over 75 deg ignored, the ripple at the tip on the
/// middle probe's surface for all three.
pub fn tyre_probes(ground: &Ground, hub: Vec3, axes: [Vec3; 3], r: f32, r0: Option<f32>, width: f32, sidewall: f32, tilt: f32, last_surf: u16, old: bool) -> Probes {
    let [left, up, nose] = axes;
    let mut p = Probes { pen: [0.0; 3], n: [up; 3], at: [hub; 3], hits: [false; 3], reach: [r; 3], hit: false, soft: false, surf: last_surf,
                         mid: hub - nose * (0.1 * r), down: -up, r, sidewall, old };
    let mut hits: [Option<(Hit, Vec3, Vec3)>; 3] = [None; 3];
    // the surface record each probe's ripple reads
    let mut rec = [last_surf; 3];
    for i in 0..3 {
        let s = i as f32 - 1.0;
        let o = hub + left * (0.425 * width * s) + nose * (if i == 1 { -0.1 } else { 0.1 } * r);
        let tip = o - up * (r - tilt * 0.5 * width * s);
        if old {
            // (a ground the hub's up points away from is not under the tyre:
            // rolled over, the roof takes it)
            hits[i] = ground.probe(tip.x, tip.z, o.y + 0.02).filter(|h| h.n.dot(up) > 0.25).map(|h| (h, o, Vec3::new(tip.x, h.y, tip.z)));
        } else {
            // from R above the start, down the hub's -y
            hits[i] = ground.ray(o + up * r, -up, 0.0).map(|(q, h)| (h, o, q));
            if i == 1 {
                if let Some((h, _, _)) = hits[1] {
                    rec[1] = h.surf;
                    rec[2] = h.surf;
                }
            }
        }
    }
    // the surface is the middle probe's (the last one's while it has none)
    if let Some((h, _, _)) = hits[1] {
        p.surf = h.surf;
        if old {
            rec = [h.surf; 3];
        }
    }
    // soft ground (FUN_1426236f0, after the casts: `r0` the data's radius,
    // tyre+0x3c; None with EVOVIEW_SURFACE_OLD=1): the loads' radius,
    // tyre+0x478, becomes r0 + (r0 - R) / 0.75 - the wheel speed's growth
    // turned into a sinking. The contact point and the depths are off it.
    if let Some(r0) = r0.filter(|_| ground.soft(p.surf)) {
        p.soft = true;
        p.r = r0 + (r0 - r) / 0.75;
    }
    for i in 0..3 {
        p.reach[i] = p.r - tilt * 0.5 * width * (i as f32 - 1.0);
        let Some((h, o, q)) = hits[i] else { continue };
        let tip = o - up * p.reach[i];
        p.hit = true;
        p.hits[i] = true;
        p.n[i] = h.n;
        // the hit's height less the ripple, plus road_noise / road_features
        // (the same step, FUN_142b4e520)
        let (x, z) = if old { (tip.x, tip.z) } else { (q.x, q.z) };
        let dy = ground.road_noise(rec[i], x, z) - ground.ripple(rec[i], x, z);
        p.at[i] = Vec3::new(q.x, q.y + dy, q.z);
        p.pen[i] = if old { (h.y + dy - tip.y) * h.n.y } else { (p.at[i] - tip).dot(h.n) }.clamp(0.0, sidewall);
    }
    p
}

/// What tyre_probes found: per probe (the hub's right, middle, left) its
/// depth, the ground's normal and how far its tip reaches.
pub struct Probes {
    pub pen: [f32; 3],
    pub n: [Vec3; 3],
    /// where each ray hit (moved by the ripple), and whether it did
    at: [Vec3; 3],
    hits: [bool; 3],
    reach: [f32; 3],
    /// any probe has ground under it
    pub hit: bool,
    /// on soft ground: the loads' radius is moved, and the caller scales
    /// the rate x 0.75 and the damping x 5
    pub soft: bool,
    pub surf: u16,
    /// the middle probe's start and the rays' direction
    mid: Vec3,
    down: Vec3,
    r: f32,
    sidewall: f32,
    /// EVOVIEW_PROBES_OLD=1 (tyre_probes)
    old: bool,
}

/// EVOVIEW_SURF_STATS (see RigCar::surf_stat).
#[derive(Default)]
pub struct SurfStat {
    /// per surface: tyre-steps, load sum (N), peak load (N), the car's
    /// speed change over those steps / 4 (m/s)
    pub by_surf: std::collections::BTreeMap<u16, (u64, f64, f32, f64)>,
    /// per surface: where the hubs touched it (30 m apart, the first 12)
    pub at: std::collections::BTreeMap<u16, Vec<Vec3>>,
    /// steps above 30 km/h with no tyre down, the longest such run (s), the
    /// body's highest upward speed (m/s)
    pub air_steps: u64,
    pub air_run: f32,
    pub air_max: f32,
    pub vy_max: f32,
    pub v_prev: f32,
}

/// The three probes as one contact.
pub struct Patch {
    pub hit: bool,
    /// the contact's normal, unit length
    pub n: Vec3,
    /// as the game hands it on (FUN_142623d90 -> tyre+0x6a8): the probes'
    /// load-weighted mean of their normals, not renormalised - the load
    /// (FUN_142624350) and the aligning moment (FUN_14261ca80) go along it
    pub n_raw: Vec3,
    pub surf: u16,
    /// hub to the ground along the ray (R - the depth), the contact point
    pub dist: f32,
    pub at: Vec3,
    /// the tyre's load (N) and its deflection (m; 0: no contact)
    pub fz: f32,
    pub defl: f32,
    /// left probe's depth - the right one's, m (tyre+0x538)
    pub imo: f32,
    /// 1 + 1.5 (sum of the load shares squared - 1/3) (tyre+0x540)
    pub conc: f32,
    pub k_tot: f32,
    pub c0: f32,
}

impl Probes {
    /// The probes' forces and what they add up to (FUN_1426236f0,
    /// FUN_142623d90). Each probe carries
    ///   F_i = max(depth_i x rate + rim + damper, 0)
    /// rim = 400 kN/m x what the tip's depth leaves under the rim radius.
    /// The damper: see below - on the middle probe alone for every stock
    /// compound, so a kerb under one shoulder is sprung but not damped.
    /// The tyre's load is their mean; with F_i / sum as weights the depth
    /// and the normal are the probes' weighted means, the contact point
    /// lies R - depth down the middle probe's ray, and the deflection is
    /// (load - the rim's share) / rate. A sum of 10 N or less is no
    /// contact. `prev`: the depths a step ago.
    pub fn load(&self, t: &Sctm, rim: f32, k_tot: f32, c0: f32, prev: [f32; 3], damp_mode: bool, m: f32, dt: f32) -> Patch {
        let ref_defl = t.fz0 / k_tot.max(1.0);
        let mut f = [0.0f32; 3];
        let mut on_rim = 0.0;
        for i in 0..3 {
            let pen = self.pen[i];
            let b = (rim - (self.reach[i] - pen)).max(0.0) * 400000.0;
            let spring = pen * k_tot + b;
            let v = (pen - prev[i]) / dt;
            // the damper works on the depth's change over the step. The
            // hysteretic mode (2) has one, on the middle probe, at 3 c on
            // 3 x the hub's mass (FUN_14261eaf0: the same a = c dt / m);
            // the simple mode one of c on every probe
            let fd = if !damp_mode {
                t.damping * v
            } else if t.carcass.damping_mode != 2 {
                t.carcass.damp_force(c0, pen, v, ref_defl, m, dt)
            } else if i == 1 {
                3.0 * t.carcass.damp_force(c0, pen, v, ref_defl, m, dt)
            } else {
                0.0
            };
            f[i] = (spring + fd).max(0.0);
            if b > 0.0 {
                on_rim += b / spring * f[i];
            }
        }
        let sum = f[0] + f[1] + f[2];
        let mut p = Patch { hit: self.hit, n: (self.n[0] + self.n[1] + self.n[2]).normalize_or_zero(), n_raw: Vec3::ZERO, surf: self.surf, dist: self.r,
                            at: self.mid + self.down * self.r, fz: 0.0, defl: 0.0, imo: self.pen[2] - self.pen[0], conc: 1.0, k_tot, c0 };
        // no load (FUN_142623d90, sum <= 10 N): the mean of the probes that
        // hit - their points and normals - or, none hitting, R down the
        // middle ray and the hub's up
        if !self.old {
            let k = self.hits.iter().filter(|&&h| h).count();
            if k > 0 {
                let (mut n, mut at) = (Vec3::ZERO, Vec3::ZERO);
                for i in (0..3).filter(|&i| self.hits[i]) {
                    n += self.n[i];
                    at += self.at[i];
                }
                p.n_raw = n / k as f32;
                p.n = p.n_raw.normalize_or_zero();
                p.at = at / k as f32;
            } else {
                p.n_raw = -self.down;
                p.n = p.n_raw;
            }
        } else {
            p.n_raw = p.n;
        }
        if sum > 10.0 {
            let w = f.map(|x| x / sum);
            let depth = w[0] * self.pen[0] + w[1] * self.pen[1] + w[2] * self.pen[2];
            let n = self.n[0] * w[0] + self.n[1] * w[1] + self.n[2] * w[2];
            p.n = n.normalize_or_zero();
            p.n_raw = if self.old { p.n } else { n };
            p.dist = self.r - depth;
            p.at = self.mid + self.down * p.dist;
            p.fz = sum / 3.0;
            p.defl = if k_tot > 0.0 { ((sum - on_rim) / 3.0 / k_tot).max(1e-6) } else { depth.max(1e-6) };
            p.conc = 1.0 + 1.5 * (w[0] * w[0] + w[1] * w[1] + w[2] * w[2] - 1.0 / 3.0);
        }
        p
    }
}

impl RigCar {
    /// Wheel `k`'s radial rate (N/m) and damping (N s/m) at `camber` (rad,
    /// to the ground) and deflection `defl` (m).
    fn tyre_rates(&self, k: usize, t: &Sctm, camber: f32, defl: f32) -> (f32, f32) {
        let ax = k / 2;
        // the radial rate (FUN_14236e6d0 / FUN_14261ffd0): the
        // data's, softer leaned over (camberVerticalK), moved by
        // the pressure and the carcass temperature
        let cam_k = if self.camber_k { t.carcass.camber_rate(camber) } else { 1.0 };
        let rate = match (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
            (Some(d), Some(th)) => th.spring_rate(d, t.rate, cam_k),
            _ => t.rate * cam_k,
        };
        // and with the wheel's spin (FUN_14261ffd0: the whole
        // rate x (1 + rate_speed_gain |w|); the progressive
        // term is added after)
        let rate = if self.rate_speed { rate * t.carcass.speed_rate(self.c[k].omega) } else { rate };
        let k_tot = rate + t.rate_prog * defl;
        // the tyre's own damping (+ verticalDampK per degree of
        // carcass), through the compound's damping mode
        let c0 = t.damping + match (self.therm_data[ax].as_ref(), self.therm[k].as_ref()) {
            (Some(d), Some(th)) => d.v_damp_k * th.core as f32,
            _ => 0.0,
        };
        (k_tot, c0)
    }
}

/// EVOVIEW_TORSION_OLD=1: the driveline twist as first ported (the
/// 20260907 build's clutch sign, Fx R alone as the tyres' torque taken
/// implicitly, a DCT's engine-side angle carried across its change).
pub fn torsion_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_TORSION_OLD").is_some())
}

/// EVOVIEW_TORSION_IMPLICIT=1: the twist takes the tyres' answer to its
/// wheel-side change inside the step (Torsion::step's tyre_g), not
/// explicitly as the game.
fn implicit_torsion() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_TORSION_IMPLICIT").is_some())
}

/// EVOVIEW_LC_TORSION=1: the driveline torsion keeps stepping while the
/// launch control launches (the game holds it)
fn lc_torsion() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_LC_TORSION").is_some())
}

/// EVOVIEW_FLOOR_SAMPLED=1: the box colliders' bottoms sampled 3 x 3 against
/// the ground, as before, not ODE's box-trimesh collider (BoxMesh)
pub fn floor_sampled() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_FLOOR_SAMPLED").is_some())
}

/// The box colliders against the track the game's way: ODE's box-trimesh
/// collider (dCollideBTL, collision_trimesh_box.cpp - the port in
/// ode/collision.rs collide_box_trimesh, OPCODE's OBB query picking the
/// triangles), at most 4 contacts a box (the game's dCollide flags). The
/// track here is the ground triangles within BOX_MESH_R of the car (the
/// tagged ones - the game's physics surfaces; the untagged drawn meshes
/// only where none is tagged), each turned to face up, rebuilt into one
/// trimesh when the car has moved BOX_MESH_MOVE.
pub struct BoxMesh {
    w: crate::ode::World,
    mesh: Option<crate::ode::collision::GeomId>,
    geoms: Vec<crate::ode::collision::GeomId>,
    at: Vec3,
    /// rebuilds so far
    pub builds: u32,
}

const BOX_MESH_R: f32 = 8.0;
const BOX_MESH_MOVE: f32 = 3.0;

impl BoxMesh {
    pub fn new(boxes: &[crate::carphys::BoxCollider]) -> BoxMesh {
        let mut w = crate::ode::World::new();
        let geoms = boxes.iter().map(|b| w.create_box(None, b.size.x as f64, b.size.y as f64, b.size.z as f64)).collect();
        BoxMesh { w, mesh: None, geoms, at: Vec3::splat(f32::MAX), builds: 0 }
    }

    /// the trimesh around `at` (world), rebuilt when the car has moved
    pub fn update(&mut self, ground: &Ground, at: Vec3) {
        let moved = Vec2::new(at.x - self.at.x, at.z - self.at.z).length();
        if self.mesh.is_some() && moved < BOX_MESH_MOVE {
            return;
        }
        if let Some(m) = self.mesh.take() {
            self.w.geom_destroy(m);
        }
        self.at = at;
        let r = BOX_MESH_R;
        let tris = ground.tris_near(at.x - r, at.z - r, at.x + r, at.z + r);
        let any_tagged = tris.iter().any(|t| t.1);
        let (mut v, mut t): (Vec<[f64; 3]>, Vec<[u32; 3]>) = (Vec::new(), Vec::new());
        for (mut c, tagged) in tris {
            if any_tagged && !tagged {
                continue;
            }
            if (c[1] - c[0]).cross(c[2] - c[0]).y < 0.0 {
                c.swap(1, 2);
            }
            let i = v.len() as u32;
            v.extend(c.iter().map(|p| [p.x as f64, p.y as f64, p.z as f64]));
            t.push([i, i + 1, i + 2]);
        }
        if !t.is_empty() {
            self.mesh = Some(self.w.create_trimesh(None, crate::ode::collision::TriMeshData::build(v, t)));
        }
        self.builds += 1;
    }

    /// Box `i` (world centre, rotation) against the trimesh: each contact's
    /// (point, normal out of the track into the box, depth).
    pub fn contacts(&mut self, i: usize, centre: Vec3, rot: Mat3) -> Vec<(Vec3, Vec3, f32)> {
        let Some(mesh) = self.mesh else { return Vec::new() };
        let g = self.geoms[i];
        self.w.geom_set_position(g, centre.x as f64, centre.y as f64, centre.z as f64);
        let mut m = [0.0f64; 12];
        for row in 0..3 {
            for col in 0..3 {
                m[row * 4 + col] = rot.col(col)[row] as f64;
            }
        }
        self.w.geom_set_rotation(g, &m);
        // (trimesh, box): ODE's normal points out of the box toward the
        // mesh; turned around to push the box out
        self.w.collide(mesh, g, 4).iter().map(|c| {
            (Vec3::new(c.pos[0] as f32, c.pos[1] as f32, c.pos[2] as f32), -Vec3::new(c.normal[0] as f32, c.normal[1] as f32, c.normal[2] as f32), c.depth as f32)
        }).collect()
    }
}

/// EVOVIEW_TORSION_OLD=1 EVOVIEW_TORSION_EXPLICIT=1: the first port with the
/// game's explicit tyre feedback.
fn explicit_torsion() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_TORSION_EXPLICIT").is_some())
}

impl RigCar {
    /// The bottom faces of the car data's box colliders, sampled 3 x 3:
    /// (box, world point). The boxes hang on the chassis body, their centres
    /// from its centre of mass, turned about the car's X by their pitch
    /// (FUN_14250cd30: y' = y cos - z sin, z' = y sin + z cos).
    /// Box collider i's world centre and rotation (the chassis' turned
    /// about X by its pitch), as floor_points places it.
    pub fn box_pose(&self, i: usize) -> (Vec3, Mat3) {
        let r = self.rot();
        let b = &self.boxes[i];
        (self.cg + r * (b.center + self.origin_off), r * Mat3::from_rotation_x(b.pitch))
    }

    fn floor_points(&self) -> Vec<(usize, Vec3)> {
        let r = self.rot();
        let mut out = Vec::with_capacity(self.boxes.len() * 9);
        for (i, b) in self.boxes.iter().enumerate() {
            let (s, c) = b.pitch.sin_cos();
            let h = b.size * 0.5;
            for sx in [-1.0f32, 0.0, 1.0] {
                for sz in [-1.0f32, 0.0, 1.0] {
                    let (y, z) = (-h.y, sz * h.z);
                    out.push((i, self.cg + r * (b.center + self.origin_off + Vec3::new(sx * h.x, y * c - z * s, y * s + z * c))));
                }
            }
        }
        out
    }

    /// The game's ride heights, m (front, rear): its two pickup points - at
    /// x 0, pickupFrontHeight / pickupRearHeight from the centre of mass, the
    /// axle's z (car+0x91c0 / +0x91d8) - over the ground (FUN_14221fe20 ->
    /// FUN_142403910: over the planes through the tyres' contacts; here over
    /// the ground under the point). None without the data.
    /// The heights the game's ride-height solve (FUN_1424144e0 / Dec
    /// FUN_1426a4eb0) holds against the setup's targets, m, (front, rear):
    /// with DownForceData points, point i's height over the contacts (the
    /// aero step's, FUN_1422da640: with exactly four points the pairs
    /// averaged), front = points 0 / 1, rear = 2 / 3; None without points
    /// (the solve then reads the pickup points, ride_heights).
    pub fn solve_heights(&self) -> Option<[f32; 2]> {
        let pts = &self.phys.aero_pts;
        if pts.len() < 4 {
            return None;
        }
        let (Some(c0), Some(c1), Some(c2), Some(c3)) = (self.c[1].contact, self.c[0].contact, self.c[3].contact, self.c[2].contact) else { return None };
        let cp = [c0, c1, c2, c3];
        let h = [0, 1, 2, 3].map(|i| self.over_contacts(&cp, pts[i]));
        Some([0.5 * (h[0]? + h[1]?), 0.5 * (h[2]? + h[3]?)])
    }

    /// The pickups' heights over the contacts' plane (as solve_heights reads
    /// the aero points), metres: front, rear.
    pub fn pickup_over_contacts(&self) -> Option<[f32; 2]> {
        if self.phys.pickup_h == [0.0; 2] {
            return None;
        }
        let (Some(c0), Some(c1), Some(c2), Some(c3)) = (self.c[1].contact, self.c[0].contact, self.c[3].contact, self.c[2].contact) else { return None };
        let cp = [c0, c1, c2, c3];
        let mut out = [0.0; 2];
        for ax in 0..2 {
            let z = 0.5 * (self.anchor[ax * 2].z + self.anchor[ax * 2 + 1].z) - self.cg_local.z;
            out[ax] = self.over_contacts(&cp, Vec3::new(0.0, self.phys.pickup_h[ax], z - self.origin_off.z))?;
        }
        Some(out)
    }

    pub fn ride_heights(&self, ground: &Ground) -> Option<[f32; 2]> {
        if self.phys.pickup_h == [0.0; 2] {
            return None;
        }
        let r = self.rot();
        let mut out = [0.0; 2];
        for ax in 0..2 {
            let z = 0.5 * (self.anchor[ax * 2].z + self.anchor[ax * 2 + 1].z) - self.cg_local.z;
            // (x 0 and the pickup's height from the chassis body origin)
            let p = self.cg + r * Vec3::new(self.origin_off.x, self.phys.pickup_h[ax] + self.origin_off.y, z);
            let g = ground.probe(p.x, p.z, p.y + 0.5)?;
            out[ax] = (p.y - g.y) * g.n.y;
        }
        Some(out)
    }

    /// Each wheel's camber against the body, degrees (top inboard -), where
    /// the rods hold the hub; None without them.
    pub fn link_camber(&self) -> Option<[f32; 4]> {
        let kin = self.links.as_ref()?.kin();
        let r = self.rot();
        Some([0usize, 1, 2, 3].map(|k| {
            let roll = (kin[k].rot * Vec3::X).dot(r * Vec3::Y).clamp(-1.0, 1.0).asin();
            (if k % 2 == 1 { self.camber_w[k] } else { -self.camber_w[k] } - roll).to_degrees() * if k % 2 == 1 { 1.0 } else { -1.0 }
        }))
    }

    /// The least gap between the floor boxes and the ground (m; negative:
    /// in it). None without boxes.
    pub fn floor_clearance(&self, ground: &Ground) -> Option<f32> {
        self.floor_points().iter().filter_map(|&(_, p)| ground.probe(p.x, p.z, p.y + 0.5).map(|g| (p.y - g.y) * g.n.y)).reduce(f32::min)
    }

    /// The floor on the ground. The game hangs the car data's box colliders
    /// on the chassis (FUN_142408080 -> RigidBodyODE slot 0x108, category 4,
    /// collides with 0x111: the track's Surface category, objects - not its
    /// walls, which the collider mesh takes, mask 0x11e). Its contact
    /// callback (FUN_142514b50) treats a box on the track mesh apart from
    /// every other pair: only where the contact normal is within 41 degrees
    /// of the car's up (body-frame y >= 0.75), friction 0.1, no bounce,
    /// soft ERP 0.6 / CFM 1e-4, at most 4 contacts a box - and no collision
    /// damage (FUN_14222c1f0 leaves contacts with the surface out).
    /// Here: the box bottoms sampled against the ground under them, the 4
    /// deepest a box, each one of ODE's soft contact rows solved by itself.
    ///
    /// The boxes hang from the centre of mass, so they are where the game's
    /// are only with the car standing where the game's does (RigCar::new,
    /// `design`): with the wheels' mesh centres as its rest the 296 GT3's
    /// plank was 33 mm under the road.
    fn floor_ground(&mut self, ground: &Ground, dt: f32) {
        if self.boxes.is_empty() {
            return;
        }
        // the car step's collide mask on the boxes (carreset::BoxGate,
        // 20261209 FUN_142479bb0): off after a reset and whenever the car
        // stands on its tyres; EVOVIEW_BOX_GATE_OLD=1: always on
        let unloaded = self.c.iter().filter(|c| c.fz <= 0.0).count();
        let deflated = self.therm.iter().flatten().any(|th| th.blown);
        if !self.box_gate.step(self.t, dt, unloaded, deflated) {
            return;
        }
        const ERP: f32 = 0.6;
        const CFM: f32 = 1e-4;
        const MU: f32 = 0.1;
        let r = self.rot();
        let rt = r.transpose();
        let i_inv = (r * self.i_full * rt).inverse();
        let pts = self.floor_points();
        let mass_all = self.mass + 2.0 * (self.m_unsprung[0] + self.m_unsprung[1]);
        let mut hits: Vec<(f32, Vec3, Vec3)> = Vec::new();
        if !floor_sampled() {
            let mut bm = self.box_mesh.take().unwrap_or_else(|| Box::new(BoxMesh::new(&self.boxes)));
            bm.update(ground, self.cg);
            self.box_mesh = Some(bm);
        }
        for i in 0..self.boxes.len() {
            hits.clear();
            let thick = self.boxes[i].size.y;
            let (c, rot) = self.box_pose(i);
            if let Some(bm) = self.box_mesh.as_mut() {
                // the game's: the collider's contacts where the normal is
                // within 41 deg of the car's up (FUN_142514b50)
                for (p, n, d) in bm.contacts(i, c, rot) {
                    if d > 0.0 && (rt * n).y >= 0.75 {
                        hits.push((d, p, n));
                    }
                }
            }
            for &(_, p) in pts.iter().filter(|q| q.0 == i && self.box_mesh.is_none()) {
                let Some(g) = ground.probe(p.x, p.z, p.y + thick.max(0.05)) else { continue };
                let pen = (g.y - p.y) * g.n.y;
                // deeper than the box is thick: a surface over the box (a
                // ledge beside the car), not one its bottom sits on
                if pen <= 0.0 || pen > thick || (rt * g.n).y < 0.75 {
                    continue;
                }
                hits.push((pen, p, g.n));
            }
            hits.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
            hits.truncate(4);
            self.floor_contacts += hits.len() as u32;
            if !hits.is_empty() {
                self.box_gate.contact(self.t);
            }
            for &(pen, p, n) in hits.iter() {
                let arm = p - self.cg;
                let vp = self.v + self.w.cross(arm);
                let vn = vp.dot(n);
                let rn = arm.cross(n);
                let k = 1.0 / self.mass + rn.dot(i_inv * rn);
                let vt = vp - n * vn;
                // the game books every contact the collider makes
                let at = rt * arm;
                self.undertray.contact(at.x, at.z, vt.length(), vn, mass_all, dt);
                // (the car sound's bottoming: a floor contact closing in)
                if vn < 0.0 {
                    self.snd_contact(crate::carsound::Contact { group: 1, body: false, at: p.to_array(), n: n.to_array(), kmh: -vn * 3.6 });
                }
                // J v' = erp depth / h - cfm lambda, lambda >= 0
                let j = (ERP * pen / dt - vn) / (k + CFM / dt);
                if j <= 0.0 {
                    continue;
                }
                let t = vt.normalize_or_zero();
                let rtan = arm.cross(t);
                let jt = (vt.length() / (1.0 / self.mass + rtan.dot(i_inv * rtan))).min(MU * j);
                let imp = n * j - t * jt;
                self.v += imp / self.mass;
                self.w += i_inv * arm.cross(imp);
                self.floor_hits += 1;
                if crate::envc::is_set!("EVOVIEW_RIG_DBG") {
                    eprintln!("FLOOR t {:.3} box {i} at ({:.1} {:.2} {:.1}) pen {:.3} vn {vn:+.2} push {:.0} N", self.t, p.x, p.y, p.z, pen, j / dt);
                }
            }
        }
    }
}

impl RigCar {
    /// Barriers: the body as three circles along its length; an
    /// overlapping wall pushes it out and takes a rigid-body impulse at the
    /// contact (restitution 0.15, friction 0.3).
    /// The body itself on the ground (rolled over, on its side): points on
    /// the upper body and roof pushed out along the ground normal with an
    /// impulse and sliding friction. The lower body is left to the tyres so
    /// kerbs and bumps never catch it.
    fn body_ground(&mut self, ground: &Ground) {
        let r = self.rot();
        let (fw, up) = (r * Vec3::Z, r * Vec3::Y);
        // upright, the tyres carry the car: the body points then only find
        // surfaces over it - a pit wall's flat top 0.9 m up, under which a
        // car rubbing the wall had its corner - and lifted it onto the wall
        if up.y > 0.7 {
            return;
        }
        let lat = r * Vec3::X;
        let o = self.cg - r * self.cg_local;
        let hw = self.anchor.iter().map(|c| c.x.abs()).fold(0.6f32, f32::max) + 0.05;
        // the whole length, overhangs and wing included: from the axles
        // +-0.5 m the nose, tail and wing of a car on its roof sank
        // through the road
        let af = self.anchor.iter().map(|c| c.z).fold(f32::MIN, f32::max);
        let ar = self.anchor.iter().map(|c| c.z).fold(f32::MAX, f32::min);
        let mid = 0.5 * (af + ar);
        let half = (0.5 * self.body_len).max(0.5 * (af - ar) + 0.5);
        let (zf, zr) = (mid + half, mid - half);
        let i_world = r * self.i_full * r.transpose();
        let i_inv = i_world.inverse();
        let h = self.body_h;
        // the deepest point's push-out, once: summed over the 25 points a
        // car beside Laguna's earth banks went up 1.4 m in one step
        let mut out = (0.0f32, Vec3::Y);
        for z in [zf, zf - 0.25 * (zf - zr), 0.5 * (zf + zr), zr + 0.25 * (zf - zr), zr] {
            for (x, y) in [(-hw, 0.5), (hw, 0.5), (-hw * 0.8, h), (hw * 0.8, h), (0.0, h)] {
                let p = o + fw * z + lat * x + up * y;
                let Some(g) = ground.probe(p.x, p.z, p.y + 1.5) else { continue };
                let pen = (g.y - p.y) * g.n.y;
                // over half a metre under a surface is not sinking into it
                // (a body sinks a few cm a step): it is a bank or barrier top
                // beside the car, and walls() deals with those
                if pen <= 0.0 || pen > 0.5 {
                    continue;
                }
                let n = g.n;
                if pen > 0.05 && crate::envc::is_set!("EVOVIEW_RIG_DBG") {
                    eprintln!("BODYGROUND t {:.3} point ({x:+.2} {y:.2} {z:+.2}) at ({:.1} {:.2} {:.1}) ground y {:.2} n {:?} pen {pen:.2} surf {}", self.t, p.x, p.y, p.z, g.y, g.n, ground.surf_name(g.surf));
                }
                if pen > out.0 {
                    out = (pen, n);
                }
                self.box_gate.contact(self.t);
                let arm = p - self.cg;
                let vp = self.v + self.w.cross(arm);
                let vn = vp.dot(n);
                if vn >= 0.0 {
                    continue;
                }
                let rn = arm.cross(n);
                let j = -1.2 * vn / (1.0 / self.mass + rn.dot(i_inv * rn));
                let vt = vp - n * vn;
                let t = vt.normalize_or_zero();
                let rt = arm.cross(t);
                let jt = (vt.length() / (1.0 / self.mass + rt.dot(i_inv * rt))).min(0.5 * j);
                let imp = n * j - t * jt;
                self.v += imp / self.mass;
                self.w += i_inv * arm.cross(imp);
            }
        }
        self.cg += out.1 * out.0.min(0.2);
    }

    fn walls(&mut self, ground: &Ground) {
        let r = self.rot();
        let (fw, up) = (r * Vec3::Z, r * Vec3::Y);
        let o = self.cg - r * self.cg_local;
        let half_w = self.anchor.iter().map(|c| c.x.abs()).fold(0.6f32, f32::max) + 0.12;
        let zf = self.anchor.iter().map(|c| c.z).fold(f32::MIN, f32::max) + 0.55;
        let zr = self.anchor.iter().map(|c| c.z).fold(f32::MAX, f32::min) - 0.55;
        let i_world = r * self.i_full * r.transpose();
        let i_inv = i_world.inverse();
        let mut hits = Vec::new();
        let mut hard = None;
        for z in [zf - half_w, 0.5 * (zf + zr), zr + half_w] {
            let c = o + fw * z + up * 0.3;
            hits.clear();
            ground.walls_near(c, half_w, o.y + 0.15, o.y + 1.2, &mut hits);
            for &(q, d, wi) in hits.iter() {
                let n = Vec3::new(c.x - q.x, 0.0, c.z - q.z);
                let n = if d > 1e-4 { n / d } else { -fw };
                if crate::envc::is_set!("EVOVIEW_RIG_DBG") {
                    eprintln!("WALL t {:.3} z {z:.2} c ({:.1} {:.1} {:.1}) q ({:.1} {:.1} {:.1}) d {d:.3} n {n:?} v {:.1}", self.t, c.x, c.y, c.z, q.x, q.y, q.z, self.speed());
                }
                self.cg += n * (half_w - d);
                // a chassis contact (carreset::BoxGate)
                self.box_gate.contact(self.t);
                let arm = Vec3::new(q.x, c.y, q.z) - self.cg;
                let vp = self.v + self.w.cross(arm);
                let vn = vp.dot(n);
                if vn >= 0.0 {
                    continue;
                }
                // (the car sound's hits and scrapes: a track contact)
                self.snd_contact(crate::carsound::Contact { group: 2, body: true, at: [q.x, c.y, q.z], n: n.to_array(), kmh: -vn * 3.6 });
                if let Some(ev) = self.ev.as_mut() {
                    ev.wall(self.t, ground, wi, Vec3::new(q.x, c.y, q.z), n, vn, self.v.length() * 3.6);
                }
                // the hardest of this step's wall contacts goes to damage
                if hard.map_or(true, |h: (Vec3, Vec3, f32)| -vn * 3.6 > h.2) {
                    hard = Some((Vec3::new(q.x, c.y, q.z), n, -vn * 3.6));
                }
                // a hard hit: say where and what (finding invisible walls)
                if vn < -2.0 && self.t - self.last_wall_log > 0.5 {
                    self.last_wall_log = self.t;
                    if let Some((src, w)) = ground.wall_name_near(c, half_w, o.y + 0.15, o.y + 1.2) {
                        println!("WALL HIT t {:.1} at ({:.1}, {:.1}, {:.1}) {:.1} m/s into it, {:.0} km/h: {src} segment ({:.1},{:.1})-({:.1},{:.1}) y {:.2}..{:.2}",
                            self.t, c.x, c.y, c.z, -vn, self.speed() * 3.6, w[0], w[1], w[2], w[3], w[4], w[5]);
                    }
                }
                let rn = arm.cross(n);
                let k = 1.0 / self.mass + rn.dot(i_inv * rn);
                let j = -1.15 * vn / k;
                let vt = vp - n * vn;
                let t = vt.normalize_or_zero();
                let rt = arm.cross(t);
                let jt = (vt.length() / (1.0 / self.mass + rt.dot(i_inv * rt))).min(0.3 * j);
                let imp = n * j - t * jt;
                self.v += imp / self.mass;
                self.w += i_inv * arm.cross(imp);
            }
        }
        if let Some((cp, n, kmh)) = hard {
            self.impact(cp, n, kmh);
        }
    }

    /// Each wheel's travel from rest (mm), camber (deg, top outboard +)
    /// and toe less the steer (deg, toe-in +) against the body: the rods'
    /// hubs, else the setup's with the first-order gains (and the axle's
    /// roll). For the pad's camber / toe through travel.
    pub fn wheel_pose(&self) -> [(f32, f32, f32); 4] {
        let r = self.rot();
        let kin = self.links.as_ref().map(|l| l.kin());
        let lc = self.link_camber();
        [0usize, 1, 2, 3].map(|k| {
            let ax = k / 2;
            let x = self.c[k].x - self.x_static[k];
            let steer = if ax == 0 { self.steer } else { self.rear_steer };
            let side = if k % 2 == 1 { -1.0 } else { 1.0 };
            match (&kin, lc) {
                (Some(kk), Some(c)) => {
                    let f = r.transpose() * (kk[k].rot * Vec3::Z);
                    (x * 1000.0, c[k], (side * f.x.atan2(f.z) - side * steer).to_degrees())
                }
                _ if self.kin[k].is_some() => {
                    let (yaw, cb) = self.kin_pose(k, self.c[k].x - self.x_ref[k]).unwrap();
                    (x * 1000.0, cb.to_degrees(), (side * yaw - side * steer).to_degrees())
                }
                _ => {
                    let roll = match self.axle_x.filter(|_| k >= 2) {
                        Some((_, track)) => ((self.c[k].x - self.c[5 - k].x) / track).atan(),
                        None => 0.0,
                    };
                    let cb = self.camber[ax] + self.camber_gain[ax] * x - roll;
                    (x * 1000.0, cb.to_degrees(), (self.toe[ax] + self.toe_gain[ax] * x).to_degrees())
                }
            }
        })
    }

    /// Off the rods, corner k's yaw (rad, + to +x) and camber (rad, as
    /// `camber`: the setup's sign, mirrored per side where it is used) from
    /// its linkage table at travel `y` from the design point (RigCar::kin;
    /// the hub sits c.x - x_ref off it)
    fn kin_pose(&self, k: usize, y: f32) -> Option<(f32, f32)> {
        let t = self.kin[k].as_deref()?;
        let ax = k / 2;
        let rpr = t.rpr;
        let cmd = if ax == 0 { self.steer * self.kin_rack[k] } else { self.rear_steer * rpr };
        let s = cmd + self.kin_toe_x[k] + self.damage.toe(GAME_IX[k], rpr) * rpr;
        let (yaw, roll) = t.at(y, s);
        // link_camber's: a left wheel (odd) leans its top out as its lateral
        // axis dips
        Some((yaw, self.kin_camber[ax] + if k % 2 == 1 { -roll } else { roll }))
    }

    /// corner k's road-wheel steer + toe, as the tyre step turns it
    fn steer_of(&self, k: usize) -> f32 {
        if let Some((yaw, _)) = self.kin_pose(k, self.c[k].x - self.x_ref[k]) {
            return yaw;
        }
        if let Some(y) = self.script_yaw {
            return y[k];
        }
        let ax = k / 2;
        let toe_k = self.toe[ax] + self.toe_gain[ax] * (self.c[k].x - self.x_static[k]);
        let toe = if k % 2 == 1 { -toe_k } else { toe_k };
        (if ax == 0 { self.steer } else { self.rear_steer }) + toe + self.damage.toe(GAME_IX[k], self.links.as_ref().map_or(RACK_PER_RAD, |l| l.rack_per_rad(k)))
    }

    /// The DRS key: open / shut (a car without DRS says so)
    /// Fuel burn as the car step (line ~7839150 in the Sept decompile):
    /// L -= rate x |rpm x 0.1407| x map consumptionMult x engine torque
    /// (> 0 only) x dt x 0.001 / kgPerLiter / 32000. Empty: no throttle.
    /// The chassis loses the mass (and inertia in proportion) every 0.1 L.
    /// EVOVIEW_FUEL_RATE scales it (the session's fuel rate, 1);
    /// EVOVIEW_NO_FUEL_BURN=1 off.
    fn burn_fuel(&mut self, rpm: f32, torque: f32, dt: f32) {
        if self.fuel0 <= 0.0 || torque <= 0.0 || self.fuel_l <= 0.0 {
            return;
        }
        static RATE: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
        let rate = *RATE.get_or_init(|| {
            if crate::envc::var_os("EVOVIEW_NO_FUEL_BURN").is_some() {
                0.0
            } else {
                crate::envc::var("EVOVIEW_FUEL_RATE").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0)
            }
        });
        if rate == 0.0 {
            return;
        }
        let cm = self.phys.maps.get(self.phys.map_ix).map_or(1.0, |m| if m.consumption > 0.0 { m.consumption } else { 1.0 });
        let kpl = self.phys.kg_per_l.max(0.3);
        let burn = rate as f64 * (rpm as f64 * 0.1407).abs() * cm as f64 * torque as f64 * dt as f64 * 0.001 / kpl as f64 / 32000.0;
        self.fuel_l = (self.fuel_l as f64 - burn).max(0.0) as f32;
        if self.fuel_tank.is_none() && self.fuel_mass_set - self.fuel_l >= 0.1 {
            self.refuel(0.0);
        }
    }

    pub fn drs_key(&mut self) {
        if self.drs.is_none() {
            println!("drive: this car has no DRS");
            return;
        }
        self.drs_open = !self.drs_open;
        println!("drive: DRS {}", if self.drs_open { "open" } else { "shut" });
    }

    /// A contact at `cp` (world), normal `n`, closing at `kmh` along it:
    /// the game's damage zones (src/damage.rs).
    pub fn impact(&mut self, cp: Vec3, n: Vec3, kmh: f32) {
        let r = self.rot();
        let (fw, side) = (r * Vec3::Z, r * Vec3::X);
        let at = cp - self.cg;
        // our corner 1 is front-left
        let left = at.dot(side) * self.anchor[1].x.signum() > 0.0;
        if self.damage.hit(kmh, n.normalize_or_zero().dot(fw), at.dot(fw) > 0.0, left) {
            if self.dead_stops() {
                self.running = false;
                self.crank = 0.0;
            }
            let z = self.damage.zones;
            println!("damage: {kmh:.0} km/h hit, zones front {:.1} rear {:.1} left {:.1} right {:.1} centre {:.1}, tie rods {:?} mm, aero {:?}",
                     z[0], z[1], z[2], z[3], z[4], self.damage.susp_dmg.map(|x| (x * 1000.0 * 10.0).round() / 10.0), self.damage.aero_delta);
        }
    }

    pub fn t(&self) -> f32 {
        self.t
    }

    /// The front tyres' peak slip angle as they stand, rad.
    pub fn front_peak_slip(&self) -> f32 {
        self.axle_peak_slip(0)
    }

    /// An axle's (0 front, 1 rear) peak slip angle as its tyres stand, rad:
    /// each tyre's own (its load and the grip under it, sctm.rs peak_tan),
    /// weighted by load. Off the road the model's peak collapses (grass:
    /// past it from the first degree) - not below 0.6 of the nominal one,
    /// so a pad can still steer there.
    pub fn axle_peak_slip(&self, ax: usize) -> f32 {
        let Some(t) = self.tyre[ax].as_ref() else { return 8f32.to_radians() };
        let floor = t.tan_peak * 0.6;
        let (mut sum, mut w) = (0.0, 0.0);
        for c in &self.c[ax * 2..ax * 2 + 2] {
            if c.fz > 0.0 {
                sum += t.peak_tan(c.fz, c.grip).max(floor) * c.fz;
                w += c.fz;
            }
        }
        let tan = if w > 0.0 { sum / w } else { t.tan_peak };
        if tan.is_finite() { tan.atan().clamp(0.035, 0.35) } else { 8f32.to_radians() }
    }

    /// What the pad's steering reads from the car (padassist.rs).
    pub fn pad_kin(&self) -> crate::padassist::Kin {
        let zf = (self.anchor[0].z + self.anchor[1].z) * 0.5;
        let zr = (self.anchor[2].z + self.anchor[3].z) * 0.5;
        crate::padassist::Kin {
            vx: self.v.dot(self.forward()),
            vy: self.v.dot(self.left()),
            r: self.w.dot(self.up()),
            a: zf - self.cg_local.z,
            b: self.cg_local.z - zr,
            lock: self.max_steer,
            peak: self.axle_peak_slip(0),
            peak_r: self.axle_peak_slip(1),
            brake: self.brk,
        }
    }

    /// corner k's tyre radius (0 without a tyre model)
    pub fn radius(&self, k: usize) -> f32 {
        self.tyre[k / 2].map_or(0.0, |t| t.radius)
    }

    /// mesh-space hub of corner k at this moment (for wheel matrices)
    pub fn hub(&self, k: usize) -> Vec3 {
        self.c[k].hub
    }

    /// corner k's carcass lateral deflection (m, + along the car's left, as
    /// the force): what the game hands its tyre shader's lateral term
    /// (tyreflex.rs). The shipped static carcass's (20261209 FUN_142622ab0:
    /// tyre+0x5a8 = the last step's lateral force over lateralFlexK + the
    /// radial rate, as the step's own depth gain reads it); the moving
    /// carcass's state with EVOVIEW_TYRE_FLEX=dyn (FUN_142626e50 /
    /// 20260907 tyre+0x550); 0 off the ground or with EVOVIEW_NO_TYRE_FLEX.
    /// Read only: drawing.
    pub fn lat_flex(&self, k: usize) -> f32 {
        let c = &self.c[k];
        if !c.on_ground {
            return 0.0;
        }
        match self.flex {
            1 => {
                let kk = self.tyre[k / 2].as_ref().map_or(0.0, |t| t.carcass.lat_flex_k) + c.tyre_k;
                if kk > 0.0 { c.fy / kk } else { 0.0 }
            }
            2 => c.flex[0][0],
            _ => 0.0,
        }
    }
}

// ---- pit stop / garage changes: pits.rs `apply` is the only caller ----
impl RigCar {
    /// The sprung (body) mass, kg.
    pub fn body_mass(&self) -> f32 {
        self.mass
    }

    /// Fuel in or out (L): the body's mass and inertia follow the tank
    /// (it sits near the CG; its offset is not modelled), the ODE chassis
    /// too.
    pub fn refuel(&mut self, l: f32) {
        self.fuel_l = (self.fuel_l + l).max(0.0);
        self.fuel_mass_set = self.fuel_l;
        // the live tank takes it at its next once-a-second update
        if self.fuel_tank.is_some() {
            return;
        }
        let m = (self.mass_full - (self.fuel0 - self.fuel_l) * self.phys.kg_per_l.max(0.3)).max(100.0);
        self.inertia = self.inertia_full * (m / self.mass_full);
        self.i_full = Mat3::from_diagonal(self.inertia);
        self.mass = m;
        if let Some(l) = self.links.as_mut() {
            l.set_mass(m, self.inertia);
        }
    }

    /// The tank's update (FuelTank; 20261209 FUN_14247ebd0): its mass to
    /// max(fuel L x kgPerLiter, 0.1) kg - on the rods the welded fuel
    /// body's, off them the one body's centre of mass, mass and inertia,
    /// its frame moved with the centre of mass (the mesh origin, the hubs'
    /// anchors and the chassis origin stay where they are).
    pub(crate) fn fuel_remass(&mut self) {
        let Some(mut ft) = self.fuel_tank else { return };
        let kg = (self.fuel_l * self.phys.kg_per_l).max(crate::rigwish::FUEL_MIN);
        ft.kg = kg;
        let (c, i) = ft.composite(kg);
        let i_full = if self.links.is_some() { Mat3::from_diagonal(i) } else { ft.tensor(kg).1 };
        let i = Vec3::new(i_full.x_axis.x, i_full.y_axis.y, i_full.z_axis.z);
        match self.links.as_mut().filter(|l| l.fuel_body().is_some()) {
            Some(l) => l.set_fuel(kg),
            _ => {
                let delta = ft.origin + c - self.cg_local;
                let dw = self.rot() * delta;
                self.cg += dw;
                self.v += self.w.cross(dw);
                self.cg_local += delta;
                self.rest_h += delta.y;
                if !chassis_origin_old() {
                    self.origin_off -= delta;
                }
                if let Some(t) = self.twist.as_mut() {
                    t.h -= delta;
                    t.i_f = (i.z - t.i_r).max(0.1 * i.z);
                }
            }
        }
        self.mass = ft.m_rest + kg;
        self.i_full = i_full;
        self.inertia = i;
        self.fuel_tank = Some(ft);
        if crate::envc::var_os("EVOVIEW_FUEL_LOG").is_some() {
            let (cm, m) = self.chassis_cm();
            println!("FUEL t {:.1} fuel {:.2} L {kg:.2} kg | chassis {m:.1} kg, centre of mass from the chassis origin {:+.1} {:+.1} {:+.1} mm, inertia {:.0} {:.0} {:.0} kg m^2", self.t, self.fuel_l, cm.x * 1000.0, cm.y * 1000.0, cm.z * 1000.0, i.x, i.y, i.z);
        }
    }

    /// (tests, pits) the tank set to `l` litres and re-massed now
    pub(crate) fn set_fuel_now(&mut self, l: f32) {
        self.fuel_l = l.max(0.0);
        self.fuel_mass_set = self.fuel_l;
        self.fuel_remass();
    }

    /// The chassis' centre of mass (body frame, from the game's chassis
    /// origin) and mass: on the rods the main, second and fuel bodies, off
    /// them the one body (with the corner bodies it carries).
    pub(crate) fn chassis_cm(&self) -> (Vec3, f32) {
        match (self.links.as_ref(), self.fuel_tank.as_ref()) {
            (Some(l), Some(_)) if l.fuel_body().is_some() => {
                let (m, p) = l.chassis_centre();
                (self.rot().transpose() * (p - self.cg) - self.origin_off, m)
            }
            (_, Some(ft)) => (self.cg_local - ft.origin, self.mass),
            _ => (-self.origin_off, self.mass),
        }
    }

    /// Fresh tyres on axle 0 front / 1 rear: the compound's grip model and
    /// thermal data, both wheels new (full tread, no flat spot, not blown)
    /// at the blanket temperature (else the air), set to `psi` [right, left].
    pub fn fit_tyres(&mut self, axle: usize, sctm: Option<Sctm>, data: Option<crate::tyretherm::Data>, psi: [f32; 2]) {
        if sctm.is_some() {
            self.tyre[axle] = sctm;
        }
        if data.is_some() {
            self.therm_data[axle] = data;
        }
        for (i, k) in [axle * 2, axle * 2 + 1].into_iter().enumerate() {
            self.therm[k] = self.therm_data[axle].as_ref().map(|d| {
                let mut t = crate::tyretherm::Tyre::new(d, d.start_t(self.air_t), self.air_t);
                if psi[i] > 0.0 && d.ideal_p > 0.0 {
                    t.set_pressure(psi[i]);
                }
                t
            });
            self.c[k].relax_ta = 0.0;
            self.c[k].relax_sr = 0.0;
        }
    }

    /// Tread left per wheel (ours: FR FL RR RL), mm, the three rows' mean.
    pub fn tread_mm(&self) -> Option<[f32; 4]> {
        let t = |k: usize| self.therm[k].as_ref().map(|t| t.tread.iter().sum::<f32>() / 3.0);
        Some([t(0)?, t(1)?, t(2)?, t(3)?])
    }

    /// A new tyre's tread, mm, per axle.
    pub fn tread_new(&self) -> [f32; 2] {
        [0, 1].map(|ax| self.therm_data[ax].as_ref().map_or(0.0, |d| d.tread_mm))
    }

    /// Anti-roll bar rates per axle (the setup's units, N/m).
    pub fn limiter_rpm(&self) -> f32 {
        self.limiter
    }

    /// What the car sound reads of the engine (carsound.rs): the engine's
    /// own gas after its lag and the limiter's cut (the game's engine+0x37c,
    /// 20260907 FUN_14237cf20, which the car-state copy takes to +0x754 for
    /// the audio's throttle), whether the TC and the launch control are
    /// cutting, and whether the ignition is on.
    pub fn sound_engine(&self) -> (f32, bool, bool, bool) {
        (self.thr_state, self.tc_mult < 0.999, self.lc_cut > 1e-6, self.ign_on)
    }

    /// What the car sound reads of the driveline (read only): the twist's
    /// torque on the engine side (drivetrain +0x1250, FUN_1422dff90; 0
    /// without a torsion) and the gearbox output shaft's speed, rad/s
    /// (|FUN_1422e1cf0|, shaft 1: the driven wheels' mean spin).
    pub fn sound_driveline(&self) -> (f32, f32) {
        (self.torsion.as_ref().map_or(0.0, |t| t.torque as f32), self.driven_omega().abs())
    }

    /// The start flags the car sound reads (read only; 20260907
    /// FUN_142223700 into state+0x2c0): the starter cranking (engine
    /// +0x380), the engine live, the ignition on.
    pub fn sound_start(&self) -> (bool, bool, bool) {
        (self.st_crank, self.engine_live(), self.ign_on)
    }

    /// One contact for the car sound: kept with a number (the last 64).
    pub fn snd_contact(&mut self, c: crate::carsound::Contact) {
        self.snd_seq += 1;
        if self.snd_contacts.len() >= 64 {
            self.snd_contacts.pop_front();
        }
        self.snd_contacts.push_back((self.snd_seq, c));
    }

    pub fn arb(&self) -> [f32; 2] {
        self.arb
    }

    pub fn set_arb(&mut self, axle: usize, v: f32) {
        self.arb[axle.min(1)] = v.max(0.0);
    }
}

/// A flat 4 x 4 km asphalt pad (50 m quads), for `pad_test`.
pub fn flat_pad() -> Ground {
    let (n, s) = (80usize, 50.0f32);
    let mut c = crate::track::Collision { surfaces: vec!["pad_asphalt".into()], ..Default::default() };
    let o = -(n as f32) * s * 0.5;
    for j in 0..=n {
        for i in 0..=n {
            c.verts.push([o + i as f32 * s, 0.0, o + j as f32 * s]);
        }
    }
    for j in 0..n {
        for i in 0..n {
            let a = (j * (n + 1) + i) as u32;
            let (b, d, e) = (a + 1, a + n as u32 + 1, a + n as u32 + 2);
            c.tris.push([a, d, b]);
            c.tris.push([b, d, e]);
            c.tri_surf.push(0);
            c.tri_surf.push(0);
        }
    }
    Ground::new(&c, &[])
}

impl RigCar {
    /// The air's hold now: (downforce, drag) N and the front axle's share of
    /// the downforce (the sweep's figures)
    pub fn air_now(&self) -> (f32, f32, f32) {
        let r = self.rot().transpose();
        let f = r * (self.aero_hold[0].0 + self.aero_hold[1].0);
        let m = r * (self.aero_hold[0].1 + self.aero_hold[1].1);
        (-f.y, -f.z, if f.y.abs() > 1.0 { (m.x / -f.y) / self.phys.wheelbase.max(0.5) + self.phys.cg_front } else { 0.0 })
    }

    /// The aero forces this substep, world frame: (force, torque about the
    /// centre of mass). The lift on the axle lines, the drag at drag_arm.
    fn aero_wrench(&mut self) -> (Vec3, Vec3) {
        let r = self.rot();
        let (fw, up) = (r * Vec3::Z, r * Vec3::Y);
        let (mut f_body, mut t_body) = (Vec3::ZERO, Vec3::ZERO);
        let apply = |f_body: &mut Vec3, t_body: &mut Vec3, f: Vec3, at: Vec3, cg: Vec3| {
            *f_body += f;
            *t_body += (at - cg).cross(f);
        };
        let vsq = self.v.length_squared();
        let zf = (self.anchor[0].z + self.anchor[1].z) * 0.5;
        let zr = (self.anchor[2].z + self.anchor[3].z) * 0.5;
        let o = self.cg - r * self.cg_local;
        let ka = self.live_aero();
        // the air: density at this temperature, thinned in another car's
        // wake (Car step FUN_14223afb0, 20261209 FUN_14247e960): the
        // lowest of 1 - wake over the other cars' wakes, density x (0.75 +
        // 0.25 x it) (car+0x9210 = 1, its only value)
        let m = if self.slipstream { wake_factor(&self.wakes, self.cg) } else { 1.0 };
        self.slip = 0.75 + 0.25 * m;
        let ka = ka.map(|k| k * self.rho * self.slip / 1.22);
        // the lift: the game's points and wings (FUN_1423f8710 / FUN_14268a6e0,
        // the wing lift FUN_1423c1890 / FUN_14266b0a0) take it as
        // -lift x (vy^2 + vz^2) x (v / |v| x the body's x axis), v the
        // body-frame velocity: square to the air in the body's y-z plane,
        // not along the body's up (a nose-up body's up leans back, which
        // gave a forward push of lift x sin pitch), and x cos^3 of the
        // sideslip. EVOVIEW_AERO_LIFT_BODYUP=1: along the body's -up, x |v|^2
        let ldir = if lift_bodyup() {
            -up * vsq
        } else {
            let vb = r.transpose() * self.v;
            -self.v.normalize_or_zero().cross(r * Vec3::X) * (vb.y * vb.y + vb.z * vb.z)
        };
        apply(&mut f_body, &mut t_body, ldir * ka[0], o + fw * zf, self.cg);
        apply(&mut f_body, &mut t_body, ldir * ka[1], o + fw * zr, self.cg);
        // the drag, at the points and wings it comes from (drag_arm; the
        // game: each DownForceData point's at the point, FUN_1423f85b0 /
        // FUN_14268a580, each wing's at the wing). The DRS's and damage's
        // share acts at the same point.
        apply(&mut f_body, &mut t_body, -self.v.normalize_or_zero() * ka[2] * vsq, self.cg + r * self.drag_arm, self.cg);
        (f_body, t_body)
    }

    /// The game's aero step FUN_14253c350 (20261209; FUN_1422da770
    /// 20260907): each wing and fin (the wing step FUN_14266b6f0, lift
    /// FUN_14266b0a0, drag FUN_14266acf0) and each DownForceData point
    /// (FUN_14268af10: lift coefficient FUN_14268ac20, drag coefficient
    /// FUN_14268a9b0, drag FUN_14268a580, lift FUN_14268a6e0) at its own
    /// position, with the air's velocity there and its height over the
    /// tyres' contacts, the force added at that position (body vt+0x158).
    /// World frame (force, torque about the CG) for the chassis' body and
    /// the rear points' (points 2+ go on the second body of a two-body
    /// chassis). Without the CarData's aero: aero_wrench.
    fn aero_game(&mut self) -> [(Vec3, Vec3); 2] {
        let Some(m) = self.aero_maps.clone() else {
            return [self.aero_wrench(), (Vec3::ZERO, Vec3::ZERO)];
        };
        let r = self.rot();
        let rt = r.transpose();
        // the air: as aero_wrench (density at this temperature, thinned in a wake)
        let wake = if self.slipstream { wake_factor(&self.wakes, self.cg) } else { 1.0 };
        self.slip = 0.75 + 0.25 * wake;
        let rho = self.rho * self.slip;
        let (v, w) = (self.v, self.w);
        // (p from the game's chassis body origin)
        let off = self.origin_off;
        let vb_at = move |p: Vec3| rt * (v + w.cross(r * (p + off)));
        // the game's wheels FL FR RL RR <- ours FR FL RR RL; a missing
        // contact (or one a teleport left behind) keeps the last heights
        let cp = match (self.c[1].contact, self.c[0].contact, self.c[3].contact, self.c[2].contact) {
            (Some(a), Some(b), Some(c), Some(d)) if [a, b, c, d].iter().all(|c| (*c - self.cg).length() <= 5.0) => Some([a, b, c, d]),
            _ => None,
        };
        let (nw, np) = (m.wings.len(), if m.body { m.pts.len() } else { 0 });
        if self.aero_hs.len() != nw + np {
            self.aero_hs = m.wings.iter().map(|w| w.h0).chain((0..np).map(|i| m.h0[if i < 2 { 0 } else { 1 }])).collect();
        }
        let z = &self.damage.zones;
        let zones = [z[0], z[1], z[2], z[3]];
        let mut out = [(Vec3::ZERO, Vec3::ZERO); 2];
        for (i, w) in m.wings.iter().enumerate() {
            // EVOVIEW_RIG_AERO_LIVE=0 (diagnostic): every height stays at the
            // setup's (h0), the maps read as if the car never moved
            if w.has_gh() && !aero_static() {
                if let Some(h) = cp.as_ref().and_then(|cp| self.over_contacts(cp, w.pos)) {
                    self.aero_hs[i] = h;
                }
            }
            // the DRS (FUN_14268c700): mode 0 scales the angle (+0x2c4),
            // mode 1 sets it (and stops the controllers, step_wings)
            let (mut angle, mut drs) = (self.wing_angle.get(i).copied().unwrap_or(w.a0), 1.0);
            if let (true, Some((mode, effect, a))) = (self.drs_open, w.drs) {
                match mode {
                    0 => drs = effect,
                    1 => angle = a,
                    _ => {}
                }
            }
            let cool = m.wcool[crate::lapsim::wing_wheel(w.pos)];
            let (l, d) = w.forces(vb_at(w.pos), rho, self.aero_hs[i], angle, drs, &zones, true, cool);
            if aero_game_log() {
                eprintln!("AEROGAME t {:.3} wing {} angle {angle:.2} drs {drs} h {:.4} lift {l:.2?} drag {d:.2?}", self.t, w.name, self.aero_hs[i]);
            }
            out[0].0 += l + d;
            out[0].1 += (w.pos + off).cross(l + d);
        }
        if np > 0 {
            // heights, mm, less 4 x the standing water at the point's wheel;
            // with four points each pair averaged
            let wet = crate::rain::track_wetness() > 0.0;
            if let Some(cp) = cp.as_ref().filter(|_| !aero_static()) {
                for i in 0..np {
                    if let Some(h) = self.over_contacts(cp, m.pts[i]) {
                        let water = if wet && i < 4 { crate::rain::patch_wetness(cp[i].x, cp[i].z).clamp(0.0, 1.0) } else { 0.0 };
                        self.aero_hs[nw + i] = ((h * 1000.0) as f64 - 4.0 * water as f64) as f32;
                    }
                }
            }
            let mut h: Vec<f32> = self.aero_hs[nw..].to_vec();
            if np == 4 {
                h[0] = (h[1] + h[0]) * 0.5;
                h[1] = h[0];
                h[2] = (h[3] + h[2]) * 0.5;
                h[3] = h[2];
            }
            // EVOVIEW_AERO_DH="df,dr" (diagnostic): mm added to the front /
            // rear points' map heights (the maps read at another ride)
            if let Some(dh) = aero_dh() {
                for (i, hi) in h.iter_mut().enumerate() {
                    *hi += if i < np.div_ceil(2) && np > 1 { dh[0] } else { dh[1] };
                }
            }
            self.aero_dbg = [h[0], h[if np > 2 { 2 } else { np - 1 }]];
            if self.aero_pt.len() != np {
                self.aero_pt = vec![[0.0; 2]; np];
            }
            for i in 0..np {
                // the coupled point (FUN_14253a610: 0-2, 1-3)
                let pi = [2usize, 3, 0, 1].get(i).copied().unwrap_or(0).min(np - 1);
                let vb = vb_at(m.pts[i]);
                if vb.z == 0.0 {
                    self.aero_pt[i][1] = 0.0;
                    continue;
                }
                let deg = |a: f32| ((a as f64 / vb.z as f64).atan() * 57.29578018188477) as f32;
                let (yaw, pitch) = (deg(vb.x), deg(vb.y));
                self.aero_pt[i][1] = pitch;
                let (t, g) = (&m.terms[i], m.gains[i]);
                let own = pitch + m.angle[i];
                let par = self.aero_pt[pi][1] + m.angle[pi];
                let front = i < 2;
                // the front points read the front map at (partner h, own h),
                // the rear the rear map at (own h, partner h)
                let (mx, my) = if front { (h[pi], h[i]) } else { (h[i], h[pi]) };
                let (fa, ra) = if front { (own, par) } else { (par, own) };
                let mut cl = m.map_xy(if front { 0 } else { 1 }, mx, my) * 0.5;
                cl = (ra * t.lpr + fa * t.lpf) * 0.5 + cl;
                cl *= crate::lapsim::yaw_factor(g[2], yaw);
                cl *= g[0];
                let mut cd = (ra * t.dpr + fa * t.dpf) * 0.5 + m.map_xy(2, mx, my) * 0.25 + m.cool.get(i).copied().unwrap_or(0.0) * t.dpct * 0.5;
                if let Some(Some((dcl, dcd))) = m.pdmg.get(i) {
                    cl *= 1.0 - crate::lapsim::dmg_factor(&zones, dcl);
                    cd *= crate::lapsim::dmg_factor(&zones, dcd) + 1.0;
                }
                cd *= g[1];
                let v2 = vb.length_squared();
                let vh = vb / v2.sqrt();
                let drag = -vh * (v2 * cd * rho * 0.5);
                // the lift's ease: k = |v in the y-z plane| x 0.6 x 0.003
                let q = vb.z * vb.z + vb.y * vb.y;
                let k = (q.sqrt() * 0.6 * 0.003).clamp(0.0, 1.0);
                let e = &mut self.aero_pt[i][0];
                *e = if self.aero_settle || ease_old() { cl } else { k * (cl - *e) + *e };
                let lift = -vh.cross(Vec3::X) * (*e * q * rho * 0.5);
                if aero_game_log() {
                    eprintln!("AEROGAME t {:.3} point {i} h {:.2} / {:.2} cl {cl:.4} eased {:.4} cd {cd:.4} lift {lift:.2?} drag {drag:.2?}", self.t, h[i], h[pi], self.aero_pt[i][0]);
                }
                let b = if i >= 2 { 1 } else { 0 };
                out[b].0 += lift + drag;
                out[b].1 += (m.pts[i] + off).cross(lift + drag);
            }
        }
        out.map(|(f, t)| (r * f, r * t))
    }

    /// The angle each wing is at, deg, the DRS in it (what AC1's
    /// Wing::getCurrentModifiedAngle gives its animations).
    pub fn wings_now(&self) -> Vec<f32> {
        let Some(m) = self.aero_maps.as_ref() else { return Vec::new() };
        m.wings.iter().enumerate().map(|(i, w)| {
            let a = self.wing_angle.get(i).copied().unwrap_or(w.base);
            match w.drs {
                Some((0, effect, _)) if self.drs_open => a * effect,
                Some((1, _, angle)) if self.drs_open => angle,
                _ => a,
            }
        }).collect()
    }

    /// The aero for this step: the static figures plus the body maps'
    /// change at the live ride heights (aero_heights).
    fn live_aero(&mut self) -> [f32; 3] {
        let mut a = self.live_aero_undamaged();
        if let (true, Some(o)) = (self.drs_open, self.drs) {
            for i in 0..3 {
                a[i] += o[i];
            }
        }
        let d = self.damage.aero_delta;
        [(a[0] + d[0]).max(0.0), (a[1] + d[1]).max(0.0), (a[2] + d[2]).max(0.0)]
    }

    fn live_aero_undamaged(&mut self) -> [f32; 3] {
        let Some(m) = self.aero_maps.clone() else {
            self.drag_arm = Vec3::ZERO;
            return self.aero;
        };
        // the drag's moment arm (see drag_arm): the static sum, plus each
        // live change at its source below
        let mut dm = m.drag_m0;
        let arm = |dm: Vec3, d: f32| if crate::lapsim::drag_at_cg() || d.abs() < 1e-6 { Vec3::ZERO } else { dm / d };
        self.drag_arm = arm(dm, self.aero[2]);
        if aero_static() {
            return self.aero;
        }
        // the game's wheels FL FR RL RR <- ours FR FL RR RL
        let (Some(c0), Some(c1), Some(c2), Some(c3)) = (self.c[1].contact, self.c[0].contact, self.c[3].contact, self.c[2].contact) else { return self.aero };
        let cp = [c0, c1, c2, c3];
        // (a contact left behind by a teleport the step hasn't caught up with)
        if cp.iter().any(|c| (*c - self.cg).length() > 5.0) {
            return self.aero;
        }
        let mut a = self.aero;
        if m.pts.len() >= 4 {
            if let Some([fh, rh]) = self.aero_heights(&cp, &m.pts) {
                let (yaw, pitch) = self.aero_yaw(&m.pts);
                let d = m.delta(fh, rh, &yaw, &pitch);
                self.aero_dbg = [fh, rh];
                for i in 0..3 {
                    a[i] += d[i];
                }
                dm += m.pts_mean() * d[2];
            }
        }
        static LOG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        let log = *LOG.get_or_init(|| crate::envc::var_os("EVOVIEW_AERO_LOG").is_some());
        let live = crate::lapsim::wing_live();
        for (i, w) in m.wings.iter().enumerate() {
            // (a wing without height curves never reads its height)
            let h = if w.has_gh() { self.over_contacts(&cp, w.pos) } else { Some(f32::NAN) };
            if let Some(h) = h {
                // the wing step (lapsim::LiveWing): its angle plus the pitch
                // of the air at it, the lift times the yaw factor; nothing
                // live below |vz| 1 m/s (the game has no wing force there)
                let (mut aoa, mut yf) = (w.a0, 1.0);
                if live {
                    let ang = self.wing_angle.get(i).copied().unwrap_or(w.a0);
                    aoa = ang;
                    let r = self.rot();
                    let vb = r.transpose() * (self.v + self.w.cross(r * w.pos));
                    if vb.z.abs() > 1.0 {
                        aoa = ang + (vb.y as f64 / vb.z as f64).atan().to_degrees() as f32;
                        yf = crate::lapsim::yaw_factor(w.yaw_gain, (vb.x as f64 / vb.z as f64).atan().to_degrees() as f32);
                    }
                }
                let d = w.delta(h, aoa, yf);
                dm += w.pos * d[2];
                // EVOVIEW_AERO_LOG=1: each wing's live height and change, every 0.25 s
                if log && (self.t * 4.0).fract() < DT * 4.0 {
                    eprintln!("AEROLOG t {:.2} v {:.0} wing at {:?}: h {:.1} mm, d {:?} | contacts {:?}", self.t, self.speed() * 3.6, w.pos, h * 1000.0, d, cp.map(|c| (c - self.cg).to_array()));
                }
                for i in 0..3 {
                    a[i] += d[i];
                }
            }
        }
        self.drag_arm = arm(dm, a[2]);
        a.map(|x| x.max(0.0))
    }

    /// Each aero point's yaw angle, degrees: FUN_1423f8f40 (20260907) takes
    /// the point's velocity (the body's velocity at the point, plus a wind
    /// term - none here), turns it into the body frame and stores atan(x /
    /// z) x 57.29578 at +0xa8 (0 when z is 0), which the lift's yaw factor
    /// reads (lapsim::yaw_factor). atan, not atan2: reversing reads as small.
    /// The second list is each point's pitch, atan(y / z) the same way
    /// (+0xd8), which the angle terms add to the point's angle.
    fn aero_yaw(&self, pts: &[Vec3]) -> (Vec<f32>, Vec<f32>) {
        let r = self.rot();
        let rt = r.transpose();
        let at = |a: f32, z: f32| if z == 0.0 { 0.0 } else { (a as f64 / z as f64).atan().to_degrees() as f32 };
        pts.iter()
            .map(|&p| {
                let v = rt * (self.v + self.w.cross(r * p));
                (at(v.x, v.z), at(v.y, v.z))
            })
            .unzip()
    }

    /// The wings' controllers, once a step before the aero (the aero step
    /// FUN_1422da770 20260907 / FUN_14253c350 20261209 runs FUN_1423c21c0 /
    /// FUN_14266b9e0 on each wing first; lapsim::WingCtrl). Inputs as the
    /// game's FUN_1424b0440: brake, gas, lateral / longitudinal g of the
    /// body-frame velocity change, steer, km/h, rear travel mm.
    fn step_wings(&mut self) {
        let Some(m) = self.aero_maps.clone() else { return };
        // (a DRS that sets the angle stops the wing's controllers, FUN_14253c350)
        let drs_set = |w: &crate::lapsim::LiveWing| self.drs_open && !crate::lapsim::aero_xc_old() && matches!(w.drs, Some((1, _, _)));
        if self.wing_cur.len() != m.wings.len() {
            self.wing_cur = m.wings.iter().map(|w| vec![0.0; w.ctrls.len()]).collect();
            self.wing_angle = m.wings.iter().map(|w| w.a0).collect();
        }
        if !crate::lapsim::wing_live() || m.wings.iter().all(|w| w.ctrls.is_empty()) {
            return;
        }
        let ci = self.ctrl_inputs().0;
        // WingControllerData.Input: 1 Brake 2 Gas 3 LatG 4 LonG 5 Steer 6
        // Speed 7 SusTravelLR 8 SusTravelRR
        let inp = [0.0, ci[1], ci[2], ci[3], ci[4], ci[5], ci[6], ci[23], ci[24]];
        for (i, w) in m.wings.iter().enumerate() {
            if !w.ctrls.is_empty() && !drs_set(w) {
                self.wing_angle[i] = w.ctrl_angle(&mut self.wing_cur[i], &inp);
            }
        }
        // EVOVIEW_WING_LOG=1: the controlled wings' angles every 0.1 s
        static LOG: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if *LOG.get_or_init(|| crate::envc::var_os("EVOVIEW_WING_LOG").is_some()) && (self.t * 10.0).fract() < DT * 10.0 {
            let a: Vec<String> = m.wings.iter().zip(&self.wing_angle).filter(|(w, _)| !w.ctrls.is_empty()).map(|(w, a)| format!("{} {a:.2}", w.name)).collect();
            println!("WINGLOG t {:.2} kmh {:.1} brake {:.2} gas {:.2} latg {:+.2} long {:+.2} steer {:+.2} | {}", self.t, inp[6], inp[1], inp[2], inp[3], inp[4], inp[5], a.join(" | "));
        }
    }

    /// A body-frame point's (CG-relative) height over the tyres' contact
    /// points, m: FUN_142403910 (20260907) / FUN_1426952c0 (20261209) - the
    /// point's world position dropped along world -y onto two planes, one
    /// through the FL, FR, RL contacts and one through FL, FR, RR (`cp`, the
    /// game's wheel order), and the two heights averaged.
    fn over_contacts(&self, cp: &[Vec3; 4], local: Vec3) -> Option<f32> {
        // (local: from the game's chassis body origin)
        let p = self.cg + self.rot() * (local + self.origin_off);
        let plane_y = |a: Vec3, b: Vec3, c: Vec3| -> Option<f32> {
            let n = (b - a).cross(c - a);
            (n.y.abs() > 1e-9).then(|| a.y - (n.x * (p.x - a.x) + n.z * (p.z - a.z)) / n.y)
        };
        let (ya, yb) = (plane_y(cp[0], cp[1], cp[2])?, plane_y(cp[0], cp[1], cp[3])?);
        Some(0.5 * ((p.y - ya) + (p.y - yb)))
    }

    /// The heights the game reads the body maps at, mm: (front pair, rear
    /// pair). Aero step FUN_1422da640 (20260907) / FUN_14253c350
    /// (20261209), every step, per DownForceData point i:
    ///   h_i = 1000 x over_contacts(position f1) - 4 x water_i      (mm)
    /// with the position transformed by the chassis body (CG-relative: the
    /// body frame's origin is the centre of mass) and water_i wheel i's
    /// standing water at its contact (wheel+0x490: the track water map's
    /// second channel clamped 0..1, FUN_14236b1e0; skipped by a wheel flag
    /// in 20261209; here the patch's wetness, 0 on a dry track). With
    /// exactly four points the pairs are averaged (0 with 1, 2 with 3), and
    /// each point reads its map at its coupled point's height too (0-2,
    /// 1-3, FUN_1422d8a30): so both maps see (the rear pair's height, the
    /// front pair's). No filtering.
    fn aero_heights(&self, cp: &[Vec3; 4], pts: &[Vec3]) -> Option<[f32; 2]> {
        let wet = crate::rain::track_wetness() > 0.0;
        let mut h = [0.0f32; 4];
        for i in 0..4 {
            let water = if wet { crate::rain::patch_wetness(cp[i].x, cp[i].z).clamp(0.0, 1.0) } else { 0.0 };
            h[i] = 1000.0 * self.over_contacts(cp, pts[i])? - 4.0 * water;
        }
        Some([0.5 * (h[0] + h[1]), 0.5 * (h[2] + h[3])])
    }
}

/// EVOVIEW_AERO_DH="df,dr": a diagnostic, mm added to the body maps' front /
/// rear heights (aero_game); unset = none
fn aero_dh() -> Option<[f32; 2]> {
    static V: std::sync::OnceLock<Option<[f32; 2]>> = std::sync::OnceLock::new();
    *V.get_or_init(|| {
        let v: Vec<f32> = crate::envc::var("EVOVIEW_AERO_DH").ok()?.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        (v.len() == 2).then(|| [v[0], v[1]])
    })
}

/// EVOVIEW_EXPL_PATCH_AXIS=lon / lat: a diagnostic keeping only the pitch
/// part (contact ahead of / behind the hub) or the roll part (contact
/// outboard of it) of the explicit couple; unset = the whole couple.
fn expl_patch_axis() -> u8 {
    static V: std::sync::OnceLock<u8> = std::sync::OnceLock::new();
    *V.get_or_init(|| match crate::envc::var("EVOVIEW_EXPL_PATCH_AXIS").as_deref() {
        Ok("lon") => 1,
        Ok("lat") => 2,
        _ => 0,
    })
}

/// EVOVIEW_DWCOIL_MR_OLD=1: the explicit integrator's double wishbone
/// coilover on motion_ratio() (the lower ball joint's first-order rate), not
/// the linkage's travel per hub travel
fn dwcoil_mr_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_DWCOIL_MR_OLD").is_some())
}

/// EVOVIEW_EXPL_PATCH_OLD=1: the explicit integrator's tyre load enters the
/// body at the hub's slide line with no moment from where the contact sits.
fn expl_patch_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_EXPL_PATCH_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_HUB_MESH_TRACK=1: each independent hub's design point sideways
/// where the wheel mesh has its centre, as before (not the data's +-track /
/// 2).
pub fn hub_mesh_track() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_HUB_MESH_TRACK").is_ok_and(|v| v == "1"))
}

/// The wheel centres the rig hangs its hubs' design points on, in the mesh
/// frame (0 FR at -x, 1 FL, 2 RR, 3 RL). Every independent layout's ctor
/// places its design point from the same table (20260907 double wishbone
/// FUN_1424123d0, strut FUN_14241c290, strut multilink FUN_142423e40,
/// trailing arm FUN_14242b210, old multilink FUN_142420410, new multilink
/// FUN_1424308f0, wishbone coilover FUN_142435430; 20261209 strut
/// FUN_1426accb0, new multilink FUN_1426c0d10 the same): suspension i at
/// (+-SuspensionsData track_front / 2 for i < 2, +-track_rear / 2 for the
/// rear, base_y front / rear, (1 - cg) x wheelbase front, -cg x wheelbase
/// rear) from the centre of mass, +x for the even index, -x for the odd -
/// whatever the wheel meshes say. The pickups hang off that point: each
/// is the data's point (less rimOffset in x on the five layouts that take
/// it), x negated when the design point's x is > 0, in the hub body put
/// at the design point (FUN_142420ef0 / FUN_1424134f0) - rigwish's
/// `pt`. So only the x of the design point moves here; the axle places
/// its own (rigwish, EVOVIEW_AXLE_MESH_TRACK) and keeps the mesh's here,
/// and AC1 cars and EVOVIEW_RIG_DESIGN=0 keep the mesh's as before.
/// (The z stays the mesh's wheelbase split: see PHYSICS_PARITY.md.)
fn game_track_centres(p: &crate::carphys::Physics, mut c: [Vec3; 4]) -> [Vec3; 4] {
    let design = crate::carphys::design_ride() && p.ac1.is_none() && p.base_y.iter().any(|b| *b != 0.0);
    if hub_mesh_track() || !design {
        return c;
    }
    for k in 0..4 {
        let ax = k / 2;
        let axle = p.geo[ax].kind == crate::carphys::SuspKind::Axle && matches!(p.geo[ax].layout.as_deref(), Some(crate::carphys::Layout::Axle { .. }));
        let t = p.track[ax];
        // (a track of 0 is the game's too: the Morgan's one rear wheel on
        // the centre line; taken only when the meshes agree, so a car
        // without the field keeps its meshes')
        let on_line = t >= 0.0 && mesh_on_line(c, ax);
        if axle || !(t > 0.3 || on_line) {
            continue;
        }
        // the side the mesh has the wheel on (FR, RR at -x)
        let s = if c[k].x != 0.0 { c[k].x.signum() } else if k % 2 == 0 { -1.0 } else { 1.0 };
        c[k].x = s * 0.5 * t;
    }
    c
}

/// EVOVIEW_WHEEL_DRAW_PHYSICS=1: each wheel drawn on its physics hub, not
/// at the mesh's offset from it (RigCar::wheel_draw_offset)
pub fn wheel_draw_physics() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_WHEEL_DRAW_PHYSICS").is_ok_and(|v| v == "1"))
}

/// both of the axle's wheel meshes within 0.15 m of the centre line
fn mesh_on_line(c: [Vec3; 4], ax: usize) -> bool {
    c[2 * ax].x.abs() < 0.15 && c[2 * ax + 1].x.abs() < 0.15
}

/// EVOVIEW_CG_CLAMP_OLD=1: longitudinal_cg_location clamped to 0.3..0.7.
fn cg_clamp_old() -> bool {
    crate::envc::var("EVOVIEW_CG_CLAMP_OLD").is_ok_and(|v| v != "0")
}

/// EVOVIEW_STRUT_MASS_CG=1: the explicit integrator's strut bodies and
/// trailing arms at the chassis' centre of mass.
fn strut_mass_cg_old() -> bool {
    crate::envc::var("EVOVIEW_STRUT_MASS_CG").is_ok_and(|v| v != "0")
}

/// EVOVIEW_BOX_INERTIA_OLD=1: the chassis box's inertia 0.8 of the solid
/// box of body_box_sizes (evoview's old guess); the game's is the solid
/// box (setMassBox -> dMassSetBoxTotal, see RigCar::new)
pub(crate) fn box_inertia_old() -> bool {
    crate::envc::var("EVOVIEW_BOX_INERTIA_OLD").is_ok_and(|v| v != "0")
}

/// EVOVIEW_EXPL_INERTIA_DIAG=1: the explicit integrator's body inertia as
/// its principal moments only (no products of inertia), as before
pub(crate) fn expl_inertia_diag() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_EXPL_INERTIA_DIAG").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_EXPL_HUB_INERTIA=0: the explicit integrator's body turns
/// without its hubs (hub_tensor), as before
pub(crate) fn expl_hub_inertia_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_EXPL_HUB_INERTIA").map_or(true, |v| v != "0"))
}

/// EVOVIEW_STRUT_BODY_AT_HUB=1: the explicit integrator's strut bodies
/// at the hubs, without their own boxes (as before); the game's hang 0.1 m
/// below the top mounts (strut_body)
pub(crate) fn strut_body_at_hub() -> bool {
    crate::envc::var("EVOVIEW_STRUT_BODY_AT_HUB").is_ok_and(|v| v != "0")
}

/// How a car on the ODE rods is set down (EVOVIEW_RODS_START). The
/// default stays the old start: the game's set-down (=design) drops the
/// car from its design travel, which only changes the scrub the low-speed
/// hold locks at a standstill (rolling ride heights agree within 0.1 mm
/// fleet-wide) and leaves three stiff cars (R8 LMS GT3 Evo 2, 296 GT3,
/// Mini JCS) still rocking on restxc's warped ground after 3 s.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) enum RodsStart {
    /// as before: the hubs lifted straight up by x_static, solved with the
    /// constant motion_ratio(), the body at its static ride (=old / 0)
    Old,
    /// the hubs as before, x_static solved with the linkage's own spring
    /// table (=table)
    Table,
    /// the game's set-down (Car::forcePosition, 20261209 FUN_14247ceb0 /
    /// 20260907 0x142239590): body square to the ground, every hub at its
    /// design point (suspension vt+0x50: the strut's FUN_14241af50 ->
    /// FUN_14241cbe0), raised until the lowest tyre just touches (=design)
    Design,
}

pub(crate) fn rods_start() -> RodsStart {
    static V: std::sync::OnceLock<RodsStart> = std::sync::OnceLock::new();
    *V.get_or_init(|| match crate::envc::var("EVOVIEW_RODS_START").as_deref() {
        Ok("old") | Ok("0") => RodsStart::Old,
        Ok("table") => RodsStart::Table,
        Ok("design") => RodsStart::Design,
        _ => RodsStart::Old,
    })
}

/// EVOVIEW_CHASSIS_ORIGIN_OLD=1: the chassis-hung points (aero points,
/// wings, pickups, box colliders) from evoview's body's centre of mass
/// (fuel and corner bodies in), not the game's chassis body origin.
fn chassis_origin_old() -> bool {
    crate::envc::var("EVOVIEW_CHASSIS_ORIGIN_OLD").is_ok_and(|v| v != "0")
}

/// EVOVIEW_FUEL_TANK_OLD=1: the tank's mass and place at load only, the
/// burn taking mass and inertia off the body in proportion (no re-mass of
/// the tank: the centre of mass stays at the load-time fuel)
fn fuel_tank_old() -> bool {
    crate::envc::var("EVOVIEW_FUEL_TANK_OLD").is_ok_and(|v| v != "0")
}

/// EVOVIEW_FUEL_TANK=0: the fuel at the chassis' centre of mass, inside its
/// box (no tank body).
fn fuel_tank_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_FUEL_TANK").map_or(true, |v| v != "0"))
}

fn hub_mass_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::carphys::ride_old() || crate::envc::var("EVOVIEW_RIDE_HUB_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_AERO_LIFT_BODYUP=1: the aero lift along the body's -up axis x
/// |v|^2 (evoview's old way), not square to the air (see the aero in step)
fn lift_bodyup() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AERO_LIFT_BODYUP").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_AERO_EASE_OLD=1: the points' lift at its target each step, no
/// ease (+0x8c, FUN_14268a6e0)
fn ease_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AERO_EASE_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_AERO_GAME_LOG=1: each wing's and point's forces every step (aero_game)
fn aero_game_log() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_AERO_GAME_LOG").is_some())
}

/// EVOVIEW_RIG_AERO_LIVE=0 (diagnostic): the wings' and body maps' heights
/// held at the setup's (h0) in the aero step (aero_game), and in the old
/// path (EVOVIEW_AERO_XC_OLD=1) the static figures. The game reads them at
/// the live heights over the contacts every step (FUN_14253c350).
fn aero_static() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RIG_AERO_LIVE").is_ok_and(|v| v == "0"))
}

/// EVOVIEW_START_OLD=1: evoview's old starter - one press cranks for up
/// to a second with 120 N m (less 1.5 x |coast|) until 0.4 x idle, the
/// engine restarts by itself a second after a stall with the clutch in or
/// in neutral, a stalled engine drags at 1.5 x |coast| and the revs coming
/// back above 0.4 x idle restart it. The game's (default): see `starter`.
pub fn start_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_START_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_ENGINE_DEAD_OLD=1: an engine killed by a crash (src/damage.rs)
/// stops for good, evoview's old behaviour. The game's (default) keeps it
/// running on 70 % (see `dead_engine`).
fn engine_dead_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_ENGINE_DEAD_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_STALL_LATCH=1: a stalled engine stays off until the starter (or
/// the automatic restart a second later with the clutch in), whatever the
/// revs do - evoview's old behaviour; the game's comes back with the revs.
fn stall_latch() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_STALL_LATCH").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_COAST_ABS=1: the coast curve as a drag only (-|coast|) with
/// evoview's own idle-hold throttle, as before the signed coast
/// EVOVIEW_GAS_PIPE_OLD=1: the upshift cut and the downshift blip act on
/// the lagged throttle (evoview's first form), not on the gas going into
/// the throttle map and its lag (the game, FUN_14254b190)
fn gas_pipe_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_GAS_PIPE_OLD").is_ok_and(|v| v != "0"))
}

/// an env switch that is on when set to anything but 0
fn env_on(k: &str) -> bool {
    crate::envc::var(k).is_ok_and(|v| v != "0")
}

/// The game's auto-blip, one step (AutoBlip: 20261209 FUN_14268f300,
/// 20260907 FUN_1423fd2c0; init 20261209 FUN_14268ef80 / 20260907
/// FUN_1423fcf40, gear event 20261209 FUN_14268f0b0 / 20260907
/// FUN_1423fd070). Returns the car's gas after it.
///
/// The object sits in the car (20260907 car+0x78e8): +0 the player's
/// auto-blip assist (CarAssistsValues f8; the player controller sets it to
/// 1 when it is made, the assists command then to the preset's value, the
/// AI driver to 1), +0x10 the profile (AutoBlipData f1, x in ms), +0x98
/// isElectronic (f2), +0xa0 the profile's last x, +0x90 the clock (the
/// car's millisecond clock, 20260907 *(car+0x3b0)+0x80) at the last
/// downshift request (OnGearRequestEvent kind 2) made with the clutch
/// (car+0x3e0 / Dec +0x3c8) above 0.1. Each step, unless the car is held
/// (car+0x90a4) or slower than 5 km/h (car+0x8f2c x 3.6): with a change
/// running (gearbox+0x1170) into a forward gear (target index +0x1188 > 1)
/// and the assist on or the box electronic, t = now - event; while 0 <= t
/// < the last x: gas = clamp01(max(profile(t), gas)). Nothing ties the
/// blip to the change that started it: any change running inside that
/// window is blipped.
///
/// `change_to`: the gear the running change goes into (None: no change);
/// `since_ms`: ms since the last such downshift request (None: none yet).
pub(crate) fn game_blip(gas: f32, kmh: f32, change_to: Option<i32>, assist: bool, electronic: bool, since_ms: Option<f32>, profile: &[(f32, f32)]) -> f32 {
    let (Some(to), Some(t)) = (change_to, since_ms) else { return gas };
    let end = profile.last().map_or(0.0, |p| p.0);
    if kmh < 5.0 || to < 1 || !(assist || electronic) || profile.is_empty() || !(0.0..end).contains(&t) {
        return gas;
    }
    rate_curve(profile, t).max(gas).clamp(0.0, 1.0)
}

/// The game's downshift protection (DownshiftProtectionData; 20261209
/// FUN_1425430d0, 20260907 FUN_1422e1510): with it active (+0xeb8: the
/// data's isActive, or with no data any box without an H gate) a
/// downshift from a forward gear into a geared one is refused when the
/// revs the lower gear would give AT THE END OF THE CHANGE pass the
/// limiter + overrev: each of the two driven wheels' spin (drivetrain
/// wheel records +0x130, indices +0x2a8 / +0x2ac: the fronts on a
/// front-driven car, else the rears) plus the down time (+0x1198, s) x its
/// deceleration over the last step (min(0, (w - w_prev) / 0.003)), the
/// mean of the two x the lower gear's ratio x the final drive -> rpm. A
/// wheel speeding up counts as steady; one slowing (braking, locking) is
/// projected slower. Returns the predicted rpm.
pub(crate) fn game_dsp_rpm(w: [f32; 2], dw: [f32; 2], dn_time: f32, ratio_with_final: f32) -> f32 {
    let p = |k: usize| w[k] + dn_time * dw[k].min(0.0);
    ((p(0) + p(1)) * 0.5 * ratio_with_final).abs() * 60.0 / std::f32::consts::TAU
}

/// The TC's wheel inputs as the 20261209 car step gathers them
/// (FUN_14247a350, 0x14247a6e8..0x14247aa4c, after each tyre's step): the
/// largest slip ratio (signed, from 0: braking slips never count) and the
/// largest |slip angle| over the wheels it reads. A 2WD car (DrivetrainData
/// tractionType 0 RWD / 1 FWD, drivetrain+0x1150) reads the wheels whose
/// driven flag (tyre+0x8d8, set by the drivetrain init per traction type:
/// 20260907 FUN_1422e3430) is on; every AWD type (2 FourWD, 3 AWD, 4 AWDF)
/// reads the two rears only. The 20260907 car step (FUN_142236d40) read all
/// driven wheels, as evoview did. Wheels here 0 / 1 front, 2 / 3 rear;
/// `driven` evoview's drive shares (the old path's test).
/// `all` (EVOVIEW_TC_AWD_ALL=1): every driven wheel, the old behaviour.
pub(crate) fn tc_wheel_inputs(traction: u32, driven: [f32; 4], sr: [f32; 4], alpha: [f32; 4], all: bool) -> (f32, f32) {
    let (mut s, mut a) = (0.0f32, 0.0f32);
    for k in 0..4 {
        let reads = if all {
            driven[k] > 0.0
        } else {
            match traction {
                0 => k >= 2,
                1 => k < 2,
                _ => k >= 2,
            }
        };
        if reads {
            s = s.max(sr[k]);
            a = a.max(alpha[k].abs());
        }
    }
    (s, a)
}

/// EVOVIEW_TC_AWD_ALL=1: the TC reads every driven wheel on an AWD car
/// (the 20260907 build; evoview before), not the 20261209's two rears
fn tc_awd_all() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TC_AWD_ALL").is_ok_and(|v| v != "0"))
}

/// The AutoClutch's rpm logic, 20261209 FUN_14268e8d0 (20260907
/// FUN_1423fc890), past its early exits (a shift profile playing, launch
/// control launching, car+0xe00 == 1, neither launch nor forcedOn): `value`
/// the object's clutch (+0x1a0, 1 engaged), `gear` evoview's (-1 R, 0 N, 1
/// 1st; the game's index car+0x1834 is 0 R, 1 N, 2 1st), `rpm` the engine's
/// (drivetrain+0x10 rad/s), `lo` / `hi` AutoClutchData min_rpms / max_rpms,
/// rate 1 / s (+8, the init's 1.0). Returns the new value before the
/// brake-at-a-standstill test.
///   R / 1st: inside the window the value IS (rpm - lo) / (hi - lo) at once;
///     over it the value closes at the rate; under lo it is 0 at once.
///   N: 1 at once with gas > 0.2 under 5 km/h, 0 at once without; rolling
///     it closes at the rate.
///   Other gears: closes at the rate; under lo it is 0 at once (the
///     anti-stall: a spin or a stop in gear never drags the engine down).
/// `old` (EVOVIEW_AUTOCLUTCH_RATE_OLD=1): evoview's earlier reading, the
/// window and the anti-stall also eased at 1 / s - a car spinning in 4th
/// still had the clutch half in 0.5 s later and stalled.
pub(crate) fn auto_clutch_rpm(value: f32, gear: i32, rpm: f32, kmh: f32, gas: f32, lo: f32, hi: f32, dt: f32, old: bool) -> f32 {
    let mut v = value;
    let target = if old {
        match gear {
            -1 | 1 => ((rpm - lo) / (hi - lo)).clamp(0.0, 1.0),
            0 if kmh < 5.0 => {
                let t = if gas > 0.2 { 1.0 } else { 0.0 };
                v = t;
                t
            }
            0 => 1.0,
            _ => if rpm < lo { 0.0 } else { 1.0 },
        }
    } else {
        match gear {
            -1 | 1 => {
                let mut t = 1.0;
                if lo <= rpm && rpm <= hi {
                    t = (rpm - lo) / (hi - lo);
                    v = t;
                }
                if hi < rpm {
                    t = 1.0;
                }
                if rpm < lo {
                    v = 0.0;
                    t = 0.0;
                }
                t
            }
            0 => {
                if kmh < 5.0 {
                    if gas <= 0.2 {
                        v = 0.0;
                        0.0
                    } else {
                        v = 1.0;
                        1.0
                    }
                } else {
                    1.0
                }
            }
            _ => {
                if rpm < lo {
                    v = 0.0;
                    0.0
                } else {
                    1.0
                }
            }
        }
    };
    let step = dt;
    if step <= (target - v).abs() {
        if target <= v { v - step } else { v + step }
    } else {
        target
    }
}

/// EVOVIEW_AUTOCLUTCH_RATE_OLD=1: see `auto_clutch_rpm`
fn autoclutch_rate_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AUTOCLUTCH_RATE_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_TC_LAG_OLD=1: the TC's gas multiplier scales the throttle only;
/// the game (FUN_14262e920) multiplies the lag state itself, so a cut is
/// given back at the map's lag_up rate
fn tc_lag_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TC_LAG_OLD").is_ok_and(|v| v != "0"))
}

fn coast_abs() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_COAST_ABS").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_IDLE_HOLD_OLD=1: evoview's own idle below EngineData `minimum` -
/// the torque read at `minimum`, an idle-hold throttle where the coast
/// curve is not positive, and a running engine only stalling under 0.3 x
/// `minimum`. The game (default; ICE step 20261209 FUN_14262f160, 20260907
/// FUN_14237cf20): at or under `minimum` the engine makes -0.05 x rpm (the
/// starter's torque while cranking), and it is live only above `minimum`.
pub fn idle_hold_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_IDLE_HOLD_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_PAD_SETUP_DAMP=0: the pad's static phase on the data's dampers,
/// not the setup screen's (see RigCar::setup_damp)
fn pad_setup_damp() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_PAD_SETUP_DAMP").map_or(true, |v| v != "0"))
}

/// `EVOVIEW_RIG_PAD=1 --drive-test N`: the car's numbers on a flat pad -
/// static loads, 0-100 / 0-200, 200-0 braking, steady-state cornering.
pub fn pad_test(rc: &mut RigCar) {
    let g = flat_pad();
    rc.auto_box = true;
    // the final state's tuning parts the car was assembled with (tuning.rs)
    for n in rc.phys.notes.iter().filter(|n| n.starts_with("tuning")) {
        println!("PAD {n}");
    }
    // EVOVIEW_GRIP_WET=0..1: the track's wetness for the run
    if crate::rain::track_wetness() > 0.0 {
        crate::rain::set_weather(1.0, 1.0);
        println!("PAD wet {}: tyres {:?}", crate::rain::track_wetness(), rc.phys.notes.iter().find(|n| n.starts_with("tyres")));
    }
    let mut acc = 0.0;
    let run = |rc: &mut RigCar, acc: &mut f32, c: Controls, secs: f32| {
        let n = (secs / DT) as usize;
        for _ in 0..n {
            rc.step(&c, DT, &g, acc);
        }
    };
    for n in rc.phys.notes.iter().filter(|n| n.contains("turbo level")) {
        println!("PAD {n}");
    }
    // EVOVIEW_PAD_START="x,z,yaw_deg": where the launch starts (default
    // 0,-1800,0: along +z); a diagnostic for the launch drift's seed
    let start: Vec<f32> = crate::envc::var("EVOVIEW_PAD_START").ok()
        .map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect()).filter(|v: &Vec<f32>| v.len() == 3)
        .unwrap_or_else(|| vec![0.0, -1800.0, 0.0]);
    let yaw0 = start[2].to_radians();
    rc.place(Vec3::new(start[0], 0.0, start[1]), yaw0);
    // 2 s at rest; over the second the body's acceleration (rms, g: a body
    // that chatters on its rods shows here)
    // the static phase as the game's setup screen holds the car (the
    // stock setups' collars and alignment were solved there): every
    // coilover's damper linear at 2 sqrt(k m_s) (RigCar::setup_damp).
    // EVOVIEW_PAD_SETUP_DAMP=0: the data's dampers, as before
    rc.setup_damp = pad_setup_damp();
    let mut rest = [0.0f64; 3];
    let n_rest = (2.0 / DT) as usize;
    for i in 0..n_rest {
        rc.step(&Controls::default(), DT, &g, &mut acc);
        if i >= n_rest / 2 {
            let a = rc.rot().inverse() * rc.acc_prev / G;
            rest[0] += (a.x * a.x) as f64;
            rest[1] += (a.y * a.y) as f64;
            rest[2] += (a.z * a.z) as f64;
        }
    }
    let rest = rest.map(|v| (v / (n_rest - n_rest / 2) as f64).sqrt());
    println!("PAD at rest: body acceleration rms {:.4} / {:.4} / {:.4} g (across / vertical / along)", rest[0], rest[1], rest[2]);
    let fz: Vec<String> = rc.c.iter().map(|c| format!("{:.0}", c.fz)).collect();
    let tot: f32 = rc.c.iter().map(|c| c.fz).sum();
    println!("PAD static: corner loads FR FL RR RL {} N (sum {:.0} = {:.0} kg), travel {:?}, body y {:.3}",
        fz.join(" "), tot, tot / G, rc.c.iter().map(|c| (c.x * 1000.0).round() / 1000.0).collect::<Vec<_>>(), rc.origin().y);
    // EVOVIEW_PAD_STATIC_DBG=1: each corner's forces and where the wheel
    // centre and the contact sit against the centre of mass (body frame)
    if crate::envc::var_os("EVOVIEW_PAD_STATIC_DBG").is_some() {
        let rt = rc.rot().transpose();
        for (k, c) in rc.c.iter().enumerate() {
            let hub = rt * (c.hub - rc.cg);
            let ct = c.contact.map(|p| rt * (p - rc.cg));
            println!("PAD static corner {k}: fz {:.0} fx {:+.0} fy {:+.0} | hub {:+.4} {:+.4} {:+.4} | contact {:?}", c.fz, c.fx, c.fy, hub.x, hub.y, hub.z, ct);
        }
        // every body's mass and centre (body frame, from the chassis'
        // centre of mass): the rods' bodies, or the chassis and the hubs
        // on the explicit path
        let bodies = match rc.links.as_ref() {
            Some(l) => l.bodies(),
            None => std::iter::once((rc.mass, rc.cg)).chain(rc.c.iter().enumerate().map(|(k, c)| (rc.m_unsprung[k / 2], c.hub))).collect(),
        };
        for (m, p) in bodies {
            let p = rt * (p - rc.cg);
            println!("PAD static body: {m:.2} kg at {:+.4} {:+.4} {:+.4}", p.x, p.y, p.z);
        }
        let (fw, up) = (rc.rot() * Vec3::Z, rc.rot() * Vec3::Y);
        println!("PAD static tilt: pitch {:+.4} roll {:+.4}", fw.y.asin().to_degrees(), (rc.rot() * Vec3::X).y.asin().to_degrees());
        let kind = |ax: usize| format!("{:?}{}", rc.phys.geo[ax].kind, if rc.phys.geo[ax].coil.is_some() { "+coil" } else { "" });
        println!("PAD static susp: {} / {} {} up {:.3}", kind(0), kind(1), if rc.links.is_some() { "rods" } else { "explicit" }, up.y);
        println!("PAD static align: setup (camber, toe-in) {:?} / {:?}, design (static_camber, toe_out_linear) {:?} / {:?}", rc.phys.align[0], rc.phys.align[1], rc.phys.align_design[0], rc.phys.align_design[1]);
    }
    match rc.links.as_ref().map(|l| (l.torsion_params(), l.twist())) {
        Some((Some((k, c, s)), tw)) => println!("PAD chassis torsion: {k:.0} N m/deg, damping {c:.0} N m s/deg, main body {:.1} % of the mass, twist at rest {:+.4} deg", s * 100.0, tw.map_or(0.0, |t| t.0)),
        Some((None, _)) => println!("PAD chassis torsion: rigid (GeneralCarData f14 {:.0}, EVOVIEW_RIG_TORSION {:?})", rc.phys.chassis_torsion.0, crate::envc::var("EVOVIEW_RIG_TORSION").ok()),
        None => match rc.twist {
            Some(t) => println!("PAD chassis torsion: {:.0} N m/deg, damping {:.0} N m s/deg, main body {:.1} % of the chassis, roll inertia main / second {:.1} / {:.1} kg m^2, twist at rest {:+.4} deg (explicit integrator)", t.k, t.c, t.share * 100.0, t.i_f, t.i_r, -t.phi.to_degrees()),
            None => println!("PAD chassis torsion: rigid (no rods: the explicit / slider integrator; GeneralCarData f14 {:.0}, EVOVIEW_EXPL_TORSION {:?})", rc.phys.chassis_torsion.0, crate::envc::var("EVOVIEW_EXPL_TORSION").ok()),
        },
    }
    if let Some(h) = rc.ride_heights(&g) {
        let tg = rc.phys.ride_h.map(|v| v.map_or("-".to_string(), |v| format!("{:.0}", v * 1000.0)));
        println!("PAD ride: {:.1} / {:.1} mm at the pickup points (the setup's target {} / {} mm), body {:+.2} deg nose up, centre of mass {:.3} m up{}, camber at rest {}",
            h[0] * 1000.0, h[1] * 1000.0, tg[0], tg[1], (rc.rot() * Vec3::Z).y.asin().to_degrees(), rc.cg.y,
            if rc.design { "" } else { " (EVOVIEW_RIG_DESIGN=0)" },
            rc.link_camber().map_or("-".to_string(), |c| format!("{:.2} / {:.2} deg (the setup's {:.2} / {:.2})", c[0], c[2],
                rc.phys.align[0].map_or(f32::NAN, |a| a.0), rc.phys.align[1].map_or(f32::NAN, |a| a.0))));
    }
    println!("PAD wheels at rest FR FL RR RL (travel mm, camber deg, toe-in deg): {}", fmt_pose(rc.wheel_pose()));
    // the pickups' heights over the tyres' contact plane (the game measures
    // both the pickups, FUN_142461750 -> FUN_142403910, and the aero points
    // over the contacts) and each contact's height over the ground
    if let Some(h) = rc.pickup_over_contacts() {
        let cy: Vec<String> = rc.c.iter().map(|c| c.contact.map_or("-".into(), |p| format!("{:+.1}", (p.y - g.probe(p.x, p.z, p.y + 0.5).map_or(0.0, |q| q.y)) * 1000.0))).collect();
        println!("PAD ride over contacts: {:.1} / {:.1} mm at the pickups; contacts over the ground FR FL RR RL {} mm; coilover past a stop's range FR FL RR RL {:?} mm", h[0] * 1000.0, h[1] * 1000.0, cy.join(" "), rc.dbg_stop.map(|v| (v * 10000.0).round() / 10.0));
    }
    // what the setup's target heights are: the aero points' heights when
    // the car has them, else the pickups' (solve_heights)
    if let Some(h) = rc.solve_heights() {
        println!("PAD solve: {:.1} / {:.1} mm at the {} aero points (the game's ride-height solve reads these, not the pickups)", h[0] * 1000.0, h[1] * 1000.0, rc.phys.aero_pts.len());
    }
    if let Some(gap) = rc.floor_clearance(&g) {
        println!("PAD floor: {} box collider(s), least gap to the ground at rest {:.3} m", rc.boxes.len(), gap);
    }
    // the setup screen's dampers end with the static phase (the game's car
    // on track drives on the data's)
    rc.setup_damp = false;
    // EVOVIEW_PAD_STATIC_ROLL=<m/s>: then let the car roll from that speed
    // (no throttle) for 3 s and print the loads, the tyres' side forces and
    // the heights over its last 0.5 s - the side forces the settle locked
    // into the patches at a standstill relax once the wheels turn
    // (diagnostics)
    if let Some(vr) = crate::envc::var("EVOVIEW_PAD_STATIC_ROLL").ok().and_then(|v| v.parse::<f32>().ok()) {
        let f = (rc.rot() * Vec3::Z * Vec3::new(1.0, 0.0, 1.0)).normalize_or_zero();
        rc.v = f * vr;
        for k in 0..4 {
            let r = rc.tyre[k / 2].map_or(0.33, |t| t.radius);
            rc.c[k].omega = vr / r;
        }
        let n = (3.0 / DT) as usize;
        let (mut fz, mut fy, mut ride, mut solve, mut cnt) = ([0.0f32; 4], [0.0f32; 4], [0.0f32; 2], [0.0f32; 2], 0.0f32);
        for i in 0..n {
            rc.step(&Controls::default(), DT, &g, &mut acc);
            if i >= n - (0.5 / DT) as usize {
                for k in 0..4 {
                    fz[k] += rc.c[k].fz;
                    fy[k] += rc.c[k].fy;
                }
                let h = rc.ride_heights(&g).unwrap_or([f32::NAN; 2]);
                let s = rc.solve_heights().unwrap_or([f32::NAN; 2]);
                for a in 0..2 {
                    ride[a] += h[a];
                    solve[a] += s[a];
                }
                cnt += 1.0;
            }
        }
        let tot: f32 = fz.iter().sum();
        println!("PAD roll: {:.1} m/s after 3 s from {vr:.1}: loads FR FL RR RL {:.0} {:.0} {:.0} {:.0} N ({:.2} % front), side force / load {:+.2} {:+.2} {:+.2} {:+.2}, ride {:.1} / {:.1} mm at the pickups, solve {:.1} / {:.1} mm",
            rc.v.length(), fz[0] / cnt, fz[1] / cnt, fz[2] / cnt, fz[3] / cnt, 100.0 * (fz[0] + fz[1]) / tot,
            fy[0] / fz[0], fy[1] / fz[1], fy[2] / fz[2], fy[3] / fz[3], ride[0] / cnt * 1000.0, ride[1] / cnt * 1000.0, solve[0] / cnt * 1000.0, solve[1] / cnt * 1000.0);
        println!("PAD roll wheels FR FL RR RL (travel mm, camber deg, toe-in deg): {}", fmt_pose(rc.wheel_pose()));
    }
    // EVOVIEW_PAD_STATIC=1: the car at rest only
    if crate::envc::var_os("EVOVIEW_PAD_STATIC").is_some() {
        return;
    }
    // EVOVIEW_PAD_COLDSTART=1: ignition off, then a cold start at rest
    if crate::envc::var_os("EVOVIEW_PAD_COLDSTART").is_some() {
        pad_cold_start(rc, &g, &mut acc);
        return;
    }
    // EVOVIEW_PAD_OVERREV=1: a forced money-shift into 1st
    if crate::envc::var_os("EVOVIEW_PAD_OVERREV").is_some() {
        pad_overrev(rc, &g, &mut acc);
        return;
    }
    // EVOVIEW_PAD_CIRCLE_ONLY=1: straight to the closed-loop circles
    if crate::envc::var_os("EVOVIEW_PAD_CIRCLE_ONLY").is_some() {
        pad_circles(rc, &g, &mut acc);
        return;
    }
    // EVOVIEW_PAD_DAMAGE=n,kmh: n hits at kmh into the nose and n into the
    // left side before the run (src/damage.rs)
    if let Some((n, kmh)) = crate::envc::var("EVOVIEW_PAD_DAMAGE").ok().and_then(|v| {
        let (a, b) = v.split_once(',')?;
        Some((a.parse::<u32>().ok()?, b.parse::<f32>().ok()?))
    }) {
        let r = rc.rot();
        let (fw, side) = (r * Vec3::Z, r * Vec3::X * rc.anchor[1].x.signum());
        for _ in 0..n {
            let cg = rc.cg;
            rc.impact(cg + fw * 2.3, -fw, kmh);
            rc.impact(cg + side * 1.0 + fw * 0.8, -side, kmh);
        }
        println!("PAD damage: zones {:?} tie rods {:?} m toe {:?} rad aero delta {:?} of {:?}, engine dead {}",
                 rc.damage.zones, rc.damage.susp_dmg, [0, 1, 2, 3].map(|k| rc.steer_of(k)), rc.damage.aero_delta, rc.aero, rc.damage.engine_dead);
    }
    // EVOVIEW_PAD_DRS=1: the launch and top speed with the DRS open
    if crate::envc::var_os("EVOVIEW_PAD_DRS").is_some() {
        rc.drs_key();
    }
    // EVOVIEW_PAD_LC=1: a launch-control start - brake and throttle held
    // together for 2 s (HOLD_RPM on a car with one), then the brake let go;
    // the times count from the release
    if crate::envc::var_os("EVOVIEW_PAD_LC").is_some() {
        let hold = Controls { throttle: 1.0, brake: 1.0, ..Default::default() };
        run(rc, &mut acc, hold, 2.0);
        println!("PAD launch control: {} (state {}), {:.0} rpm held, clutch {:.2}{}",
                 if rc.lc.is_some() { "present" } else { "none / off" }, rc.lc.as_ref().map_or(0, |l| l.state), rc.rpm, rc.clutch_in,
                 rc.lc.as_ref().map_or(String::new(), |l| format!(" (rpm_limiter {:.0}, {}, slip {:.2}, gain {:.2}, to {:.0} km/h)", l.rpm, if l.use_clutch { "clutch" } else { "gas" }, l.slip_target, l.gain, l.speed_kmh)));
    }
    // launch
    let x0 = rc.origin();
    let full = Controls { throttle: 1.0, ..Default::default() };
    let (mut t, mut t100, mut t200) = (0.0f32, None, None);
    while t < 40.0 && t200.is_none() {
        run(rc, &mut acc, full, 0.05);
        if crate::envc::var_os("EVOVIEW_PAD_TRACE").is_some() {
            println!("PADTRACE t {t:.2} {:.1} km/h gear {} rpm {:.0} omega R {:.1} {:.1} (v/r {:.1}) Fx R {:.0} {:.0} Fz R {:.0} {:.0}", rc.speed() * 3.6, rc.gear, rc.rpm, rc.c[2].omega, rc.c[3].omega, rc.speed() / 0.2888, rc.c[2].fx, rc.c[3].fx, rc.c[2].fz, rc.c[3].fz);
            let fw = rc.forward();
            let l0 = Vec3::new(yaw0.cos(), 0.0, -yaw0.sin());
            println!("PADTRACE   side {:+.4} m heading {:+.4} deg yaw rate {:+.5} rad/s vside {:+.4} | Fz F {:.0} {:.0} | Fy {:+.0} {:+.0} {:+.0} {:+.0} | alpha {:+.3} {:+.3} {:+.3} {:+.3} deg | roll {:+.4} deg",
                     (rc.origin() - x0).dot(l0), fw.dot(l0).atan2(fw.dot(Vec3::new(yaw0.sin(), 0.0, yaw0.cos()))).to_degrees(), rc.w.y, rc.v.dot(rc.left()), rc.c[0].fz, rc.c[1].fz,
                     rc.c[0].fy, rc.c[1].fy, rc.c[2].fy, rc.c[3].fy, rc.c[0].alpha.to_degrees(), rc.c[1].alpha.to_degrees(), rc.c[2].alpha.to_degrees(), rc.c[3].alpha.to_degrees(),
                     (rc.rot() * Vec3::X).y.asin().to_degrees());
            if !rc.phys.turbos.is_empty() {
                println!("PADTRACE   boost {:.3} spool {:?} wastegate {:?}", rc.turbo_boost, rc.turbo_state.iter().map(|s| (s.spool * 1000.0).round() / 1000.0).collect::<Vec<_>>(),
                         rc.wastegate.iter().map(|w| (w * 1000.0).round() / 1000.0).collect::<Vec<_>>());
            }
            if rc.diff.mu_temp.n + rc.diff.mu_rpm.n > 0 {
                println!("PADTRACE   diff plates {:.1} C, mu {:.4} at |dw| {:.2} rad/s", rc.diff.temp, rc.diff.mu(rc.c[2].omega - rc.c[3].omega), (rc.c[2].omega - rc.c[3].omega).abs());
            }
            println!("PADTRACE   engine thr state {:.3} torque {:.0} N m, limiter {:.0} cut {:?}, running {}, shift {:?}",
                     rc.thr_state, rc.torque, rc.limiter, rc.lim_cut, rc.running, rc.shift);
            if rc.gb.autoshifter && rc.gear > 0 {
                let up_v = rc.gb.as_up / rc.gear_ratio(rc.gear).abs().max(1e-6) * rc.tyre[1].map_or(0.33, |t| t.radius) * 0.95 * std::f32::consts::TAU / 60.0;
                println!("PADTRACE   autoshift up at {:.1} km/h, gas {:.2} clutch {:.2} timer {:.3} s, nd F {:.2} {:.2} R {:.2} {:.2} (slip gate {:.2}), oversteer {:+.1} deg",
                         up_v * 3.6, rc.thr, rc.clutch_in, rc.cut_left, rc.c[0].nd, rc.c[1].nd, rc.c[2].nd, rc.c[3].nd, rc.gb.as_slip, rc.oversteer.to_degrees());
            }
            if let Some(tw) = rc.torsion.as_ref() {
                println!("PADTRACE   twist {:+.3} deg rate {:+.2} rad/s engine side {:+.1} rpm", tw.x.to_degrees(), tw.v, tw.offset * 60.0 / std::f64::consts::TAU);
            }
            if let Some(l) = rc.lc.as_ref() {
                println!("PADTRACE   lc state {} clutch {:.3} e {:.3} gas x {:.2} sr R {:+.3} {:+.3} cut {:.3}", l.state, rc.clutch_in, rc.clutch_e, rc.tc_mult, rc.c[2].sr, rc.c[3].sr, rc.lc_cut);
            }
            if let Some(e) = rc.ers.as_ref() {
                println!("PADTRACE   ers out {:.2} front {:.2} torque {:.0} front {:?} soc {:.3}", e.out, e.out_front, e.torque, e.front_torque, e.soc());
            }
            // a live axle: its yaw (rear steer, + = its nose to the car's
            // left), roll (+ = left end up) and pitch against the main body,
            // the torque reaction on the chassis' z and the rear wheels
            if let Some(l) = rc.links.as_ref().filter(|l| l.on_axle(2)) {
                let (_, qa) = l.corner_hub_pose(2);
                let rel = Mat3::from_quat(rc.q.inverse() * qa);
                let (x, z) = (rel * Vec3::X, rel * Vec3::Z);
                println!("PADTRACE   axle yaw {:+.4} roll {:+.4} pitch {:+.4} deg | reaction {:+.0} N m | Fx RR RL {:+.0} {:+.0} Fz RR RL {:.0} {:.0} omega {:.2} {:.2} | drift L {:+.3} m/s",
                         (-x.z).atan2(x.x).to_degrees(), x.y.asin().to_degrees(), z.y.asin().to_degrees(), l.torque_reaction_now().unwrap_or(0.0),
                         rc.c[2].fx, rc.c[3].fx, rc.c[2].fz, rc.c[3].fz, rc.c[2].omega, rc.c[3].omega,
                         rc.v.dot(Vec3::new(yaw0.cos(), 0.0, -yaw0.sin())));
            }
        }
        t += 0.05;
        let kmh = rc.speed() * 3.6;
        if t100.is_none() && kmh >= 100.0 {
            t100 = Some(t);
        }
        if kmh >= 200.0 {
            t200 = Some(t);
        }
    }
    if let Some(tw) = rc.torsion.as_ref() {
        println!("PAD torsion after the launch: {:.0} N m/rad, damping {:.3}{}, peak twist {:.2} deg, peak engine-side offset {:.0} rpm",
                 tw.stiffness, tw.damping, if tw.non_linear { format!(", x{} past {:.1} deg", tw.stiffness_mult, tw.max_torsion.to_degrees()) } else { String::new() },
                 tw.peak.0.to_degrees(), tw.peak.1 * 60.0 / std::f64::consts::TAU);
    }
    if let Some(e) = rc.ers.as_ref() {
        println!("PAD ers after the launch: battery {:.0}% ({:.0} of {:.0} kJ), output {:.2} front {:.2} ({} pts), crank torque {:.0} N m, front {:?}",
                 e.soc() * 100.0, e.charge / 1000.0, e.capacity / 1000.0, e.out, e.out_front, e.front_lut.len(), e.torque, e.front_torque);
    }
    let off = rc.origin() - x0;
    let fw0 = Vec3::new(yaw0.sin(), 0.0, yaw0.cos());
    let fw1 = rc.forward();
    // signed: + to the car's left at the start (+x for a car facing +z)
    let left0 = Vec3::new(fw0.z, 0.0, -fw0.x);
    println!("PAD launch drift: {:.2} m sideways over {:.0} m (signed {:+.2} m to the left, heading {:+.2} deg)", (off - fw0 * off.dot(fw0)).length(), off.dot(fw0),
             off.dot(left0), (fw1.dot(left0)).atan2(fw1.dot(fw0)).to_degrees());
    if let Some(l) = rc.links.as_ref() {
        println!("PAD rack per rad FR FL RR RL: {:?}", [0, 1, 2, 3].map(|k| l.rack_per_rad(k)));
    }
    if let Some(b) = rc.battery.as_ref() {
        println!("PAD battery: {:.3} of {:.1} kWh used by the end of the launch, pack {:.1} C", b.capacity - b.charge, b.capacity, b.temp);
    }
    let (cm, cm_m) = rc.chassis_cm();
    println!("PAD fuel: {:.2} of {:.1} L burnt by the end of the launch ({:.1} s); chassis {cm_m:.1} kg, centre of mass from the chassis origin {:+.1} {:+.1} {:+.1} mm ({})", rc.fuel0 - rc.fuel_l, rc.fuel0, rc.t, cm.x * 1e3, cm.y * 1e3, cm.z * 1e3,
        rc.fuel_tank.map_or("load-time tank".to_string(), |f| format!("tank {:.2} kg live", f.kg)));
    if rc.diff.mu_temp.n + rc.diff.mu_rpm.n > 0 {
        println!("PAD diff plates after the launch: {:.1} C (thermal mu x {:.3})", rc.diff.temp, if rc.diff.mu_temp.n > 0 { rc.diff.mu_temp.at(rc.diff.temp) } else { 1.0 });
    }
    println!("PAD launch: 0-100 {:?} s, 0-200 {:?} s (gear {}, {:.0} rpm; TC {})", t100, t200, rc.gear, rc.rpm, rc.tc.as_ref().map_or("none".to_string(), |t| format!("level {} of {}, {:?}, cut {:.3}{}", t.level, t.levels.len(), t.levels.get(t.level), t.levels.get(t.level).map_or(0.0, |l| t.cut_level(l)), if t.has_tc2 { format!(" (TC2 {})", t.tc2) } else { String::new() })));
    // EVOVIEW_PAD_LAUNCH_ONLY=1: stop after the launch
    if crate::envc::var_os("EVOVIEW_PAD_LAUNCH_ONLY").is_some() {
        return;
    }
    // EVOVIEW_PAD_TOP=1: on to top speed (60 s flat out)
    if crate::envc::var_os("EVOVIEW_PAD_TOP").is_some() {
        // a speed trap 3.5 km from the start (the pad ends at 2 km)
        let mut top = 0.0f32;
        for _ in 0..1200 {
            run(rc, &mut acc, full, 0.05);
            top = rc.speed() * 3.6;
            if rc.origin().z > 1700.0 {
                break;
            }
        }
        println!("PAD speed trap {top:.1} km/h at {:.0} m (DRS {}, aero {:?})", rc.origin().z + 1800.0, if rc.drs_open { "open" } else { "shut" }, rc.live_aero());
    }
    // EVOVIEW_PAD_COAST=1: a coast-down in neutral from 150 km/h at the
    // pad's start (drag and the tyres' rolling resistance only), then stop
    if crate::envc::var_os("EVOVIEW_PAD_COAST").is_some() {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        rc.v = rc.forward() * (150.0 / 3.6);
        for k in 0..4 {
            rc.c[k].omega = 150.0 / 3.6 / rc.radius(k).max(0.2);
        }
        rc.gear = 0;
        run(rc, &mut acc, Controls::default(), 0.5);
        let (v0, p0) = (rc.speed() * 3.6, rc.origin());
        let mut marks = Vec::new();
        let mut t = 0.0;
        while t < 40.0 && rc.speed() * 3.6 > 30.0 {
            run(rc, &mut acc, Controls::default(), 0.05);
            t += 0.05;
            if [10.0f32, 20.0, 30.0].iter().any(|m| (t - m).abs() < 0.025) {
                marks.push(format!("{t:.0} s {:.1} km/h", rc.speed() * 3.6));
            }
        }
        println!("PAD coast-down from {v0:.1} km/h in neutral: {} ; to {:.0} km/h in {t:.1} s over {:.0} m", marks.join(", "), rc.speed() * 3.6, (rc.origin() - p0).length());
        return;
    }
    // brake from here to a stop, straight
    let p0 = rc.origin();
    let v0 = rc.speed() * 3.6;
    let brake = Controls { brake: 1.0, ..Default::default() };
    let mut tb = 0.0;
    let mut peak = 0.0f32;
    // mean deceleration per 40 km/h band (to set against replay data)
    let mut bands = [(0.0f32, 0u32); 6];
    while rc.speed() > 0.5 && tb < 20.0 {
        let v = rc.speed();
        run(rc, &mut acc, brake, 0.05);
        let dec = (v - rc.speed()) / 0.05 / G;
        peak = peak.max(dec);
        let b = ((v * 3.6 / 40.0) as usize).min(5);
        bands[b].0 += dec;
        bands[b].1 += 1;
        tb += 0.05;
    }
    println!("PAD braking bands (km/h: mean g): {}", bands.iter().enumerate().filter(|(_, b)| b.1 > 0)
        .map(|(i, b)| format!("{}-{}: {:.2}", i * 40, i * 40 + 40, b.0 / b.1 as f32)).collect::<Vec<_>>().join(", "));
    if let Some(e) = rc.ers.as_ref() {
        println!("PAD ers after the stop: battery {:.0}%, output {:.2}", e.soc() * 100.0, e.out);
    }
    println!("PAD braking: {:.0} km/h -> 0 in {:.1} m, {:.2} s, peak {:.2} g ({})", v0, (rc.origin() - p0).length(), tb, peak,
        rc.abs.as_ref().map_or("no ABS".to_string(), |a| format!("ABS level {} of {}", a.level, a.levels.len())));
    if rc.adamp.is_some() {
        println!("PAD active dampers' peak force FL FR RL RR through the launch and the stop: {:?} N", rc.adamp_pk.map(|f| f.round()));
    }
    if !rc.boxes.is_empty() {
        println!("PAD floor contacts through the launch and the stop: {}; undertray wear FR FL RR RL {:?} %, health {:?}", rc.floor_hits,
            rc.undertray.wear.map(|w| (w * 1000.0).round() / 1000.0), rc.undertray.health);
    }
    if rc.brake_heat.iter().any(|b| b.is_some()) {
        println!("PAD brakes after the stop FR FL RR RL: disc {:?} C, core {:?} C, pad grip {:?}, pad {:?} mm",
            rc.brake_heat.iter().map(|b| b.as_ref().map_or(0.0, |(_, h)| h.t.round())).collect::<Vec<_>>(),
            rc.brake_heat.iter().map(|b| b.as_ref().map_or(0.0, |(_, h)| h.core.round())).collect::<Vec<_>>(),
            rc.brake_heat.iter().map(|b| b.as_ref().map_or(1.0, |(d, h)| (d.perf_at(h.t) * 1000.0).round() / 1000.0)).collect::<Vec<_>>(),
            rc.brake_heat.iter().map(|b| b.as_ref().map_or(0.0, |(_, h)| (h.pad * 1000.0).round() / 1000.0)).collect::<Vec<_>>());
    }
    // EVOVIEW_PAD_FADE=1: ten full stops 200 -> 60 km/h in neutral, each
    // followed by 20 s at 150 km/h off the pedals (the discs cool in the
    // air): each stop's distance and time, the discs and the pads' grip
    if crate::envc::var_os("EVOVIEW_PAD_FADE").is_some() {
        let gear0 = rc.gear;
        let set_speed = |rc: &mut RigCar, kmh: f32| {
            rc.v = rc.forward() * (kmh / 3.6);
            for k in 0..4 {
                rc.c[k].omega = kmh / 3.6 / rc.radius(k).max(0.2);
            }
        };
        for n in 1..=10 {
            rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
            set_speed(rc, 200.0);
            rc.gear = 0;
            let p0 = rc.origin();
            let mut t = 0.0;
            while rc.speed() * 3.6 > 60.0 && t < 10.0 {
                run(rc, &mut acc, brake, 0.01);
                t += 0.01;
            }
            let fmt = |rc: &RigCar| {
                (rc.brake_heat.iter().map(|b| b.as_ref().map_or(0.0, |(_, h)| h.t.round())).collect::<Vec<_>>(),
                 rc.brake_heat.iter().map(|b| b.as_ref().map_or(1.0, |(d, h)| (d.perf_at(h.t) * 1000.0).round() / 1000.0)).collect::<Vec<_>>())
            };
            let (disc, grip) = fmt(rc);
            println!("PAD fade stop {n}: 200 -> 60 km/h in {:.1} m, {:.2} s; discs FR FL RR RL {disc:?} C, pad grip {grip:?}", (rc.origin() - p0).length(), t);
            rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
            for _ in 0..40 {
                set_speed(rc, 150.0);
                run(rc, &mut acc, Controls::default(), 0.5);
            }
            let (disc, _) = fmt(rc);
            println!("PAD fade cool {n}: 20 s at 150 km/h -> discs {disc:?} C");
        }
        rc.gear = gear0;
    }
    // skidpad: hold a speed with throttle, fixed steer
    for (kmh, steer) in [(80.0f32, 0.15f32), (80.0, 0.3), (120.0, 0.1), (160.0, 0.06)] {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        rc.v = rc.forward() * (kmh / 3.6);
        for c in rc.c.iter_mut() {
            c.omega = kmh / 3.6 / 0.34;
        }
        // (3rd, or the top gear of a shorter box: a one-speed EV)
        rc.gear = 3.min(rc.gears.len() as i32);
        let mut ay = 0.0;
        let mut beta = 0.0;
        let mut mz = 0.0;
        for i in 0..200 {
            let err = kmh / 3.6 - rc.speed();
            let thr = (err * 0.5).clamp(0.0, 1.0);
            let c = Controls { throttle: thr, brake: (-err * 0.3).clamp(0.0, 1.0), steer: steer / rc.max_steer.max(1e-3), analog: true, handbrake: false, ..Default::default() };
            run(rc, &mut acc, c, 0.05);
            if crate::envc::var_os("EVOVIEW_PAD_TRACE").is_some() && i % 4 == 0 {
                println!("SKIDTRACE {kmh:.0}/{:.1} t {:.1} {:.1} km/h gear {} rpm {:.0} thr {thr:.2} ce {:.2} beta {:+.1} omega R {:.1} {:.1} Fx R {:.0} {:.0}", steer.to_degrees(), i as f32 * 0.05, rc.speed() * 3.6, rc.gear, rc.rpm, rc.clutch_e, rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees(), rc.c[2].omega, rc.c[3].omega, rc.c[2].fx, rc.c[3].fx);
            }
            if i >= 150 {
                ay += rc.speed() * rc.w.dot(rc.up()) / G / 50.0;
                beta += rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees() / 50.0;
                mz += rc.mz_front / 50.0;
            }
        }
        let ffm = if rc.phys.ff_mult > 0.0 { rc.phys.ff_mult } else { 1.0 };
        println!("PAD ffb {kmh:.0} km/h steer {:.1} deg: rack torque {mz:+.0} N m -> device {:+.2} (ffMult {ffm})", steer.to_degrees(), mz * 0.9 * ffm * 0.001);
        println!("PAD skidpad {kmh:.0} km/h, road-wheel steer {:.1} deg: lateral {:.2} g, body slip {:+.1} deg, speed now {:.0} km/h, loads {:?}, steer brake peaks RL {:.0} / RR {:.0} N m",
            steer.to_degrees(), ay, beta, rc.speed() * 3.6, rc.c.iter().map(|c| c.fz.round()).collect::<Vec<_>>(), -rc.steer_brake_pk[0], rc.steer_brake_pk[1]);
        rc.steer_brake_pk = [0.0; 2];
        println!("PAD wheels {kmh:.0} km/h FR FL RR RL (travel mm, camber deg, toe-in deg): {}", fmt_pose(rc.wheel_pose()));
        if rc.adamp.is_some() {
            println!("PAD skidpad active dampers FL FR RL RR: {:?} N", rc.adamp_f.map(|f| f.round()));
        }
        if rc.four_ws.is_some() {
            println!("PAD skidpad rear steer {:+.2} .. {:+.2} deg (front {:+.2} deg)", rc.rear_steer_pk[0].to_degrees(), rc.rear_steer_pk[1].to_degrees(), rc.steer.to_degrees());
            rc.rear_steer_pk = [0.0; 2];
        }
    }
    // the same four steps from a clean rolling start (pad_roll): the lines
    // above keep their old start (engine at idle, clutch open, 3rd forced,
    // wheels at v / 0.34) so they stay comparable with earlier runs; those
    // 80 / 120 km/h steps are power-on tests on a no-TC RWD car
    for (kmh, steer) in [(80.0f32, 0.15f32), (80.0, 0.3), (120.0, 0.1), (160.0, 0.06)] {
        pad_settle(rc, &g, Vec3::new(0.0, 0.0, -1800.0), 0.0);
        pad_roll(rc, kmh / 3.6, 0.0);
        let (gear0, rpm0) = (rc.gear, rc.engine_w * 60.0 / std::f32::consts::TAU);
        let (mut ay, mut beta) = (0.0, 0.0);
        for i in 0..200 {
            let err = kmh / 3.6 - rc.speed();
            let thr = (err * 0.5).clamp(0.0, 1.0);
            let c = Controls { throttle: thr, brake: (-err * 0.3).clamp(0.0, 1.0), steer: steer / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
            run(rc, &mut acc, c, 0.05);
            if i >= 150 {
                ay += rc.speed() * rc.w.dot(rc.up()) / G / 50.0;
                beta += rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees() / 50.0;
            }
        }
        println!("PAD skidpad clean {kmh:.0} km/h, road-wheel steer {:.1} deg: lateral {:.2} g, body slip {:+.1} deg, speed now {:.0} km/h, gear {gear0} at {rpm0:.0} rpm -> {} (clutch closed from the start)",
            steer.to_degrees(), ay, beta, rc.speed() * 3.6, rc.gear);
    }
    pad_circles(rc, &g, &mut acc);
}

/// The closed-loop circles (pad_circle); EVOVIEW_PAD_CIRCLE=0 skips them,
/// EVOVIEW_PAD_CIRCLE_R="50,150": the radii, m
/// The engine at rest in neutral: the ignition off until it stops, then on
/// and a driver on the starter - a press as soon as the ignition is live
/// and again every 0.5 s while it has not caught (`press`), or the button
/// held throughout (`hold`). Times from the ignition switched on.
fn pad_cold_start(rc: &mut RigCar, g: &Ground, acc: &mut f32) {
    // in neutral on the handbrake, the auto box off
    rc.auto_box = false;
    rc.gear = 0;
    let c = Controls { handbrake: true, h_gear: Some(0), ..Default::default() };
    let rpm = |rc: &RigCar| rc.engine_w * 60.0 / std::f32::consts::TAU;
    for _ in 0..(1.0 / DT) as usize {
        rc.step(&c, DT, g, acc);
    }
    let idle0 = rpm(rc);
    println!("PAD cold start: {} - starter {:.0} N m, ignition {:.2} s, engine inertia {:.3} kg m^2, minimum {:.0} rpm, running at {:.0} rpm, gear {} clutch {:.2}",
             rc.phys.screen_name, rc.phys.starter_torque, rc.phys.ignition_time, rc.phys.engine_inertia, rc.idle, idle0, rc.gear, rc.clutch_e);
    for hold in [false, true] {
        rc.ignition(false);
        rc.running = false;
        let mut t = 0.0;
        while rpm(rc) > 1.0 && t < 20.0 {
            rc.step(&c, DT, g, acc);
            t += DT;
        }
        let spin_down = t;
        rc.engine_w = 0.0;
        rc.ignition(true);
        let (mut t, mut last, mut presses) = (0.0f32, -10.0f32, 0);
        let (mut t_live, mut t_catch, mut peak) = (None, None, 0.0f32);
        let mut trace = Vec::new();
        while t < 6.0 {
            let live = rc.ign_on || crate::envc::var_os("EVOVIEW_START_OLD").is_some();
            let press = !rc.running && live && (hold || t - last >= 0.5);
            if press && (!hold || presses == 0) {
                last = t;
                presses += 1;
            }
            rc.step(&Controls { starter: press, ..c }, DT, g, acc);
            t += DT;
            if t_live.is_none() && rc.ign_on {
                t_live = Some(t);
            }
            if t_catch.is_none() && rc.running {
                t_catch = Some(t);
            }
            peak = peak.max(rpm(rc));
            trace.push((t, rpm(rc)));
        }
        let fin = rpm(rc);
        // settled: within 2 % of the final revs from then on
        let t_idle = trace.iter().rev().take_while(|(_, r)| (r - fin).abs() <= 0.02 * fin.max(1.0)).last().map(|p| p.0);
        let at = |x: f32| trace.iter().find(|p| p.0 >= x).map_or(0.0, |p| p.1);
        println!("PAD cold start ({}): stopped in {spin_down:.2} s; ignition live at {:?} s, caught at {:?} s after {presses} press(es), settled {:.0} rpm at {:?} s (peak {peak:.0}); rpm at 0.1/0.2/0.3/0.5/1/2 s {:.0}/{:.0}/{:.0}/{:.0}/{:.0}/{:.0}",
                 if hold { "hold" } else { "press" }, t_live.map(|x| (x * 1000.0).round() / 1000.0), t_catch.map(|x| (x * 1000.0).round() / 1000.0), fin,
                 t_idle.map(|x| (x * 100.0).round() / 100.0), at(0.1), at(0.2), at(0.3), at(0.5), at(1.0), at(2.0));
    }
    // the starter pressed with the engine running: switched off
    for _ in 0..(1.0 / DT) as usize {
        rc.step(&c, DT, g, acc);
    }
    let r0 = rpm(rc);
    rc.step(&Controls { starter: true, ..c }, DT, g, acc);
    let mut t = 0.0;
    while t < 3.0 {
        rc.step(&c, DT, g, acc);
        t += DT;
    }
    println!("PAD starter pressed while running at {r0:.0} rpm: after 3 s {:.0} rpm, running {}", rpm(rc), rc.running);
}

/// A money-shift: full throttle to 150 km/h on the auto box, then 1st forced
/// in (the box's protection bypassed), clutch shut, 1 s off the throttle.
fn pad_overrev(rc: &mut RigCar, g: &Ground, acc: &mut f32) {
    let mut t = 0.0;
    while rc.speed() * 3.6 < 150.0 && t < 40.0 {
        rc.step(&Controls { throttle: 1.0, ..Default::default() }, DT, g, acc);
        t += DT;
    }
    let (kmh, from) = (rc.speed() * 3.6, rc.gear);
    rc.auto_box = false;
    rc.shift = None;
    rc.gear = 1;
    let mut peak = 0.0f32;
    for _ in 0..(1.0 / DT) as usize {
        rc.step(&Controls::default(), DT, g, acc);
        peak = peak.max(rc.engine_w * 60.0 / std::f32::consts::TAU);
    }
    println!("PAD over-rev: {} forced from gear {from} into 1st at {kmh:.0} km/h: engine peak {peak:.0} rpm (limiter {:.0}), {:.0} km/h after 1 s, running {}, engine dead {}, damage {:?}",
             rc.phys.screen_name, rc.limiter, rc.speed() * 3.6, rc.running, rc.damage.engine_dead, rc.damage.zones);
}

fn pad_circles(rc: &mut RigCar, g: &Ground, acc: &mut f32) {
    if crate::envc::var("EVOVIEW_PAD_CIRCLE").is_ok_and(|v| v == "0") {
        return;
    }
    let radii: Vec<f32> = crate::envc::var("EVOVIEW_PAD_CIRCLE_R").ok()
        .map(|s| s.split(',').filter_map(|x| x.trim().parse().ok()).collect())
        .unwrap_or_else(|| vec![50.0, 150.0]);
    for r in radii {
        pad_circle(rc, g, acc, r);
    }
}

/// The car at rest at `origin`, held on the brakes for 0.5 s so the tyres
/// find their contacts and loads (the start of every clean pad step).
fn pad_settle(rc: &mut RigCar, g: &Ground, origin: Vec3, yaw: f32) {
    rc.place(origin, yaw);
    let mut acc = 0.0;
    for _ in 0..(0.5 / DT) as usize {
        rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, g, &mut acc);
    }
}

/// A clean rolling start for the pad tests: the car at `v` m/s along its
/// nose yawing at `wy` rad/s, each wheel turning at its own road speed over
/// its own loaded radius (the tyre step's re = R - 0.3 x deflection), the
/// box in the highest gear the automatic box would hold at that speed (up
/// at 95 % of the limiter; down under 70 % once the gear below is under
/// 80 % - gearbox()), the engine at the wheels' revs through it, the
/// clutch closed and the driveline's twist at rest. Nothing is left to
/// sync on the first step, so no clutch dump and no shift.
fn pad_roll(rc: &mut RigCar, v: f32, wy: f32) {
    let r = rc.rot();
    let (fw, up) = (rc.forward(), rc.up());
    rc.v = fw * v;
    rc.w = up * wy;
    for k in 0..4 {
        let t = rc.tyre[k / 2].map_or(0.33, |t| t.radius);
        let defl = if rc.c[k].defl > 1e-6 { rc.c[k].defl } else { (t - rc.c[k].gap).max(0.0) };
        let re = (t - defl * 0.3).max(0.1);
        let vk = (rc.v + rc.w.cross(r * (rc.anchor[k] - rc.cg_local))).dot(fw);
        rc.c[k].omega = vk / re;
        rc.c[k].relax_ta = 0.0;
        rc.c[k].relax_sr = 0.0;
    }
    let wheel = rc.driven_omega();
    let lim = rc.limiter;
    let rpm = |g: i32| wheel * rc.gear_ratio(g) * 60.0 / std::f32::consts::TAU;
    let n = rc.gears.len() as i32;
    let hold = |g: i32| rpm(g) < lim * 0.95 && (rpm(g) >= lim * 0.7 || (g > 1 && rpm(g - 1) >= lim * 0.8));
    rc.gear = (1..=n).rev().find(|&g| hold(g))
        .or_else(|| (1..=n).find(|&g| rpm(g) < lim * 0.95))
        .unwrap_or(n);
    rc.engine_w = (wheel * rc.ratio()).max(rc.idle_start * std::f32::consts::TAU / 60.0);
    rc.shift = None;
    rc.cut_left = 0.0;
    rc.blip_t = None;
    rc.dsp_w = std::array::from_fn(|k| rc.c[k].omega);
    rc.dsp_dw = [0.0; 4];
    rc.ac_prof = None;
    rc.ac_value = 1.0;
    rc.auto_up_t = rc.t - 10.0;
    rc.running = true;
    if let Some(tw) = rc.torsion.as_mut() {
        tw.reset();
    }
}

/// One 1 s window of the circle run (means over it).
#[derive(Clone, Copy)]
struct CircleS { ay: f32, ay_acc: f32, steer: f32, beta: f32, af: f32, ar: f32, d: f32, kmh: f32, gear: i32, dfz: [f32; 2], twist: f32, chat: [f32; 2], ride: [f32; 12] }

/// What one circle run found: the best steady window (means, |radius
/// error| max, time), when and why it ended, the top speed reached (km/h)
/// and the road speed per driven-wheel rad/s at the start.
struct CircleOut { best: Option<(CircleS, f32, f32)>, t: f32, why: &'static str, top_kmh: f32, v_per_w: f32 }

/// `PAD circle`: the closed-loop skidpad. The car drives a circle of
/// `radius` m (its centre of mass on it) turning left, a steering loop
/// holding the radius and a throttle loop holding a speed that rises at
/// EVOVIEW_PAD_CIRCLE_RATE g/s of v^2/R (default 0.02) from 0.35 g (waiting
/// while the car is over 1 m/s short of it), until
/// the car can no longer hold the circle. The best 1 s window in which it
/// held the radius (within max(1 m, 1.5 % R)), a steady body slip (range
/// < 2 deg) and one gear, steer short of the lock, with the most v^2/R
/// (the tangential speed over the radius the car is actually on; smooth,
/// where a chattering body - RX-7 FD - makes the accelerometer noisy) is
/// the limit: lateral g from v^2/R and from the accelerometer (the centre
/// of mass's acceleration across the body, a check), road-wheel steer,
/// body slip and the axles' mean slip angles (|front| - |rear| > 0:
/// understeer at the limit).
///
/// Two runs: the first with the automatic box; its upshift at the limit
/// (the cut and the clutch profile) can spin a car that would have held
/// on, so the second holds one gear throughout - the lowest whose 95 % of
/// the limiter covers 1.15 x the first run's top speed - and that is the
/// `PAD circle` figure (the first is printed as `(auto box)`). A held run
/// that reaches the limiter with the road speed's revs under 90 % of it
/// ends as wheelspin (the car already past its limit, the throttle loop
/// flat out - the 190E Evo II); one whose road speed did run the gear out
/// goes again a gear up.
/// EVOVIEW_PAD_CIRCLE_TRACE=1 prints the loop every 0.5 s.
fn pad_circle(rc: &mut RigCar, g: &Ground, acc: &mut f32, radius: f32) {
    let line = |o: &CircleOut, tag: &str| match o.best {
        Some((m, dmax, tb)) => println!("PAD circle R={radius:.0} m{tag}: max {:.2} g at {:.0} km/h, steer {:.2} deg, beta {:+.2} deg, slip F/R {:+.2} / {:+.2} deg (F-R {:+.2}), accelerometer {:.2} g, gear {}, radius {:+.2} m off (max {:.2}), load transfer F/R {:.0} / {:.0} N (front {:.1} %), chassis twist {:+.3} deg (at {tb:.0} s; ended at {:.0} s: {}), chatter (rms in 0.05 s) {:.3} g across / {:.3} g vertical",
            m.ay, m.kmh, m.steer, m.beta, m.af, m.ar, m.af.abs() - m.ar.abs(), m.ay_acc, m.gear, m.d, dmax, m.dfz[0], m.dfz[1], 100.0 * m.dfz[0] / (m.dfz[0] + m.dfz[1]).max(1.0), m.twist, o.t, o.why, m.chat[0], m.chat[1]),
        None => println!("PAD circle R={radius:.0} m{tag}: never steady ({} at {:.0} s)", o.why, o.t),
    };
    // EVOVIEW_PAD_RIDE=1: the ride over the best window, as the replays
    // record it (RigCar::ride_diag)
    let ride_line = |o: &CircleOut, tag: &str| if let (Some((m, _, _)), true) = (o.best, crate::envc::var_os("EVOVIEW_PAD_RIDE").is_some()) {
        println!("PAD ride at the circle R={radius:.0} m{tag}: {:.0} km/h {:.2} g {}", m.kmh, m.ay, ride_fmt(&m.ride));
    };
    // the tyres as the circle finds them (the launch and the skidpads
    // before it heat and wear them)
    let tyres: Vec<String> = (0..4).filter_map(|k| {
        let (d, th) = (rc.therm_data[k / 2].as_ref()?, rc.therm[k].as_ref()?);
        Some(format!("{:.0} C {:.2} mm grip {:.3}", th.core, th.tread.iter().sum::<f32>() / 3.0, th.grip(d, 0.0)))
    }).collect();
    println!("PAD circle R={radius:.0} m tyres at the start FR FL RR RL (core, tread, thermal x pressure x wear grip): {}", tyres.join(" | "));
    let auto = circle_run(rc, g, acc, radius, None);
    line(&auto, " (auto box)");
    // the held gear: the lowest that reaches 1.15 x the top speed under 95 %
    // of the limiter
    let w_top = auto.top_kmh / 3.6 * 1.15 / auto.v_per_w.max(1e-3);
    let n = rc.gears.len() as i32;
    let gear = (1..=n).find(|&k| w_top * rc.gear_ratio(k) * 60.0 / std::f32::consts::TAU < rc.limiter * 0.95).unwrap_or(n);
    println!("PAD circle R={radius:.0} m held gear {gear}: auto top {:.1} km/h x 1.15, {:.4} m per driven rad/s at the start, {:.0} rpm there (limiter {:.0})",
             auto.top_kmh, auto.v_per_w, w_top * rc.gear_ratio(gear) * 60.0 / std::f32::consts::TAU, rc.limiter);
    let mut held = circle_run(rc, g, acc, radius, Some(gear));
    // the held gear ran out of revs while the car still held the circle:
    // once more a gear up (EVOVIEW_PAD_CIRCLE_END_OLD=1: not)
    if held.why == LIMITER && gear < n && !circle_end_old() {
        line(&held, &format!(" (held gear {gear}, ran out of revs)"));
        held = circle_run(rc, g, acc, radius, Some(gear + 1));
    }
    line(&held, "");
    ride_line(&held, "");
    if rc.diff.mu_temp.n + rc.diff.mu_rpm.n > 0 {
        println!("PAD diff plates after circle R={radius:.0} m: {:.1} C", rc.diff.temp);
    }
}

const LIMITER: &str = "at the limiter in the held gear";

/// RigCar::ride_diag_full as one line
fn ride_fmt(r: &[f32; 12]) -> String {
    format!("| h0 {:.1} mm, body over the wheel lines F {:.1} R {:.1} mm | pitch over the wheel line {:+.3} deg (mesh {:+.3}), roll over the wheel plane {:+.3} deg | map h F {:.1} R {:.1} mm | Fz F {:.0} R {:.0} N | wheel centres F {:.1} R {:.1} mm",
            r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11])
}

/// EVOVIEW_PAD_CIRCLE_END_OLD=1: every held-gear run that reaches 97 % of
/// the limiter ends "at the limiter", wheelspin or not, and no retry a
/// gear up (as the circle first was)
fn circle_end_old() -> bool {
    crate::envc::var_os("EVOVIEW_PAD_CIRCLE_END_OLD").is_some()
}

/// One circle run (pad_circle); `hold`: a gear held throughout (the
/// automatic box off) rather than the automatic box.
fn circle_run(rc: &mut RigCar, g: &Ground, acc: &mut f32, radius: f32, hold: Option<i32>) -> CircleOut {
    let tol = (radius * 0.015).max(1.0);
    let rate = crate::envc::var("EVOVIEW_PAD_CIRCLE_RATE").ok().and_then(|v| v.parse::<f32>().ok()).filter(|v| *v > 0.0).unwrap_or(0.02);
    let trace = crate::envc::var_os("EVOVIEW_PAD_CIRCLE_TRACE").is_some();
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    pad_settle(rc, g, Vec3::new(-radius, 0.0, 0.0), 0.0);
    let centre = flat(rc.cg) + flat(rc.left()).normalize_or_zero() * radius;
    let wheelbase = (rc.anchor[0].z - rc.anchor[2].z).abs().max(1.0);
    let mut a0 = 0.35f32;
    let mut v0 = (a0 * G * radius).sqrt();
    pad_roll(rc, v0, v0 / radius);
    let v_per_w = v0 / rc.driven_omega().max(1e-3);
    // start fast enough for the engine to pull in the gear it starts in:
    // 1.2 x the auto-clutch's lower revs or idle (below them the clutch
    // opens), in 1st past its upper revs (it engages across the window)
    let gear = hold.unwrap_or(rc.gear);
    let rpm_min = rc.cl.auto_min_rpm.max(rc.idle) * 1.2;
    let rpm_min = if gear == 1 { rpm_min.max(rc.cl.auto_max_rpm * 1.05) } else { rpm_min };
    let rpm0 = v0 / v_per_w * rc.gear_ratio(gear) * 60.0 / std::f32::consts::TAU;
    if rpm0 < rpm_min && rpm_min < rc.limiter * 0.8 {
        v0 *= rpm_min / rpm0.max(1.0);
        a0 = v0 * v0 / (G * radius);
        pad_settle(rc, g, Vec3::new(-radius, 0.0, 0.0), 0.0);
        pad_roll(rc, v0, v0 / radius);
    }
    if let Some(gh) = hold {
        rc.gear = gh;
        rc.engine_w = (rc.driven_omega() * rc.ratio()).max(rc.idle_start * std::f32::consts::TAU / 60.0);
        rc.auto_box = false;
    }
    // the steering loop: curvature asked of the path (1/R, plus the radius
    // and the course errors through a 0.5 rad/s critically damped loop),
    // the road wheels integrating the yaw-rate curvature's shortfall
    let mut steer = (wheelbase / radius).min(rc.max_steer);
    let (mut thr_i, mut t) = (0.1f32, 0.0f32);
    // 1 s windows of samples every 0.05 s
    let mut win: std::collections::VecDeque<CircleS> = std::collections::VecDeque::new();
    let mut best: Option<(CircleS, f32, f32)> = None;
    let (mut sat_t, mut slow_t, mut slow_v, mut top) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
    // the ramp waits while the car is more than 1 m/s short of it (flat
    // out on a slow car), so the end is the grip's, not the ramp's
    let mut a_t = a0;
    let mut why = "time";
    let n_sub = (0.05 / DT).round() as usize;
    let mut k = 0usize;
    // the accelerometer over each 0.05 s (across and vertical, g): sums
    // and sums of squares of every substep's. EVOVIEW_PAD_ACC_POINT=1: the
    // one substep at the sample, as before (aliases a chattering body)
    let acc_point = crate::envc::var_os("EVOVIEW_PAD_ACC_POINT").is_some();
    let mut acc_s = [0.0f64; 4];
    // EVOVIEW_PAD_CIRCLE_TMAX: a shorter run (s; diagnostics)
    let t_max = crate::envc::var("EVOVIEW_PAD_CIRCLE_TMAX").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(200.0);
    while t < t_max {
        let v_t = (a_t * G * radius).sqrt();
        if v_t - rc.speed() < 1.0 {
            a_t += rate * DT;
        }
        let p = flat(rc.cg) - centre;
        let dist = p.length().max(1e-3);
        let out = p / dist;
        let d = dist - radius;
        let vh = flat(rc.v);
        let vs = vh.length().max(0.1);
        // the course's angle off the tangent, + outward
        let psi = (vh / vs).dot(out).clamp(-1.0, 1.0).asin();
        let wn = 0.5f32;
        let kappa_t = 1.0 / radius + (2.0 * wn / vs) * psi + (wn * wn / (vs * vs)) * d;
        let kappa = rc.w.dot(Vec3::Y) / vs;
        let ki = 4.0 * wheelbase;
        steer = (steer + ki * (kappa_t - kappa) * DT).clamp(-rc.max_steer, rc.max_steer);
        let err = v_t - rc.speed();
        thr_i = (thr_i + 0.15 * err * DT).clamp(0.0, 1.0);
        let thr = (thr_i + 0.4 * err).clamp(0.0, 1.0);
        let brk = ((-err - 1.0) * 0.3).clamp(0.0, 1.0);
        let c = Controls { throttle: thr, brake: brk, steer: steer / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        rc.step(&c, DT, g, acc);
        t += DT;
        k += 1;
        // EVOVIEW_PAD_CIRCLE_DUMP=t0: every substep for 0.15 s from t0 s
        // (the body's acceleration and each corner's loads and slips)
        if let Some(t0) = crate::envc::var("EVOVIEW_PAD_CIRCLE_DUMP").ok().and_then(|v| v.parse::<f32>().ok()) {
            if t >= t0 && t < t0 + 0.15 && hold.is_none() {
                let cs: Vec<String> = rc.c.iter().map(|c| format!("{:.0} {:+.0} {:+.0} x{:.4} xv{:+.3} a{:+.2} sr{:+.3} s{:.0} c{:.0} d{:.4}", c.fz, c.fy, c.fx, c.x, c.xv, c.alpha.to_degrees(), c.sr, c.dbg_susp[0], c.dbg_susp[1], c.defl)).collect();
                println!("CDUMP {t:.3} acc {:+.3} {:+.3} {:+.3} w {:+.4} {:+.4} {:+.4} | {}", rc.acc_prev.dot(rc.left()) / G, rc.acc_prev.dot(rc.up()) / G, rc.acc_prev.dot(rc.forward()) / G,
                         rc.w.x, rc.w.y, rc.w.z, cs.join(" | "));
            }
        }
        {
            let (a, v) = ((rc.acc_prev.dot(rc.left()) / G) as f64, (rc.acc_prev.dot(rc.up()) / G) as f64);
            acc_s[0] += a;
            acc_s[1] += a * a;
            acc_s[2] += v;
            acc_s[3] += v * v;
        }
        if k % n_sub != 0 {
            continue;
        }
        let ns = n_sub as f64;
        let (am, vm) = (acc_s[0] / ns, acc_s[2] / ns);
        let chat = [(acc_s[1] / ns - am * am).max(0.0).sqrt() as f32, (acc_s[3] / ns - vm * vm).max(0.0).sqrt() as f32];
        acc_s = [0.0; 4];
        top = top.max(rc.speed() * 3.6);
        let beta = rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees();
        // the tangential speed over the radius the car is on (the
        // nominal R reads high once it drifts wide)
        let vt = (vh - out * vh.dot(out)).length();
        let s = CircleS {
            ay: vt * vt / dist / G,
            ay_acc: if acc_point { rc.acc_prev.dot(rc.left()) / G } else { am as f32 },
            steer: rc.steer.to_degrees(),
            beta,
            af: ((rc.c[0].alpha + rc.c[1].alpha) * 0.5).to_degrees(),
            ar: ((rc.c[2].alpha + rc.c[3].alpha) * 0.5).to_degrees(),
            d,
            kmh: rc.speed() * 3.6,
            gear: rc.gear,
            // each axle's load transfer (outer - inner, N) and the chassis'
            // twist (deg)
            dfz: [(rc.c[0].fz - rc.c[1].fz).abs(), (rc.c[2].fz - rc.c[3].fz).abs()],
            twist: rc.links.as_ref().and_then(|l| l.twist()).map_or(rc.twist.map_or(0.0, |t| -t.phi.to_degrees()), |t| t.0),
            chat,
            ride: rc.ride_diag_full(),
        };
        if trace && k % (n_sub * 10) == 0 {
            println!("CIRCLETRACE R {radius:.0}{} t {t:.1} target {:.0} km/h at {a_t:.2} g | {:.1} km/h gear {} rpm {:.0} thr {thr:.2} brk {brk:.2} | d {d:+.2} m psi {:+.2} deg kappa {kappa:.4} / {kappa_t:.4} steer {:.2} deg beta {beta:+.1} | ay {:.2} acc {:.2} g alpha F {:+.1} R {:+.1} chatter {:.3} / {:.3} g",
                if hold.is_some() { " held" } else { "" }, v_t * 3.6, s.kmh, rc.gear, rc.rpm, psi.to_degrees(), s.steer, s.ay, s.ay_acc, s.af, s.ar, s.chat[0], s.chat[1]);
            // EVOVIEW_PAD_CIRCLE_TYRES=1 (diagnostic): each tyre's load, side
            // force, peak friction D(Fz), grip chain, use of D x grip, slip
            // angle and core temperature, and the aero loads / map heights
            if crate::envc::var_os("EVOVIEW_PAD_CIRCLE_TYRES").is_some() {
                let u: Vec<String> = (0..4).map(|k| {
                    let c = &rc.c[k];
                    let dy = rc.tyre[k / 2].as_ref().map_or(f32::NAN, |t| t.d_y(c.fz));
                    let core = rc.therm[k].as_ref().map_or(f64::NAN, |th| th.core);
                    format!("k{k} fz {:.0} fy {:.0} fx {:.0} D {:.3} grip {:.3} util {:.2} a {:+.2} T {:.0} x {:.1} mm", c.fz, c.fy, c.fx, dy, c.grip,
                        (c.fy * c.fy + c.fx * c.fx).sqrt() / (dy * c.fz * c.grip).max(1.0), c.alpha.to_degrees(), core, c.x * 1e3)
                }).collect();
                let rt = rc.rot().transpose();
                let (af, at) = (rt * (rc.aero_hold[0].0 + rc.aero_hold[1].0), rt * (rc.aero_hold[0].1 + rc.aero_hold[1].1));
                println!("CIRCLETYRES R {radius:.0}{} t {t:.1} {:.1} km/h ay {:.2} | {} | aero down {:.0} drag {:.0} N pitch {:+.0} N m at map {:.1} / {:.1} mm",
                    if hold.is_some() { " held" } else { "" }, s.kmh, s.ay, u.join(" | "), -af.y, af.z, at.x, rc.aero_dbg[0], rc.aero_dbg[1]);
            }
        }
        win.push_back(s);
        if win.len() > 20 {
            win.pop_front();
        }
        sat_t = if steer.abs() >= rc.max_steer * 0.99 { sat_t + 0.05 } else { 0.0 };
        // flat out and gaining under 1 km/h in 5 s: out of power
        if err > 1.0 && thr >= 0.99 {
            if slow_t == 0.0 {
                slow_v = rc.speed();
            }
            slow_t += 0.05;
        } else {
            slow_t = 0.0;
        }
        if win.len() == 20 {
            let n = win.len() as f32;
            let m = win.iter().fold(CircleS { ay: 0.0, ay_acc: 0.0, steer: 0.0, beta: 0.0, af: 0.0, ar: 0.0, d: 0.0, kmh: 0.0, gear: s.gear, dfz: [0.0; 2], twist: 0.0, chat: [0.0; 2], ride: [0.0; 12] }, |a, w| CircleS {
                ay: a.ay + w.ay / n, ay_acc: a.ay_acc + w.ay_acc / n, steer: a.steer + w.steer / n, beta: a.beta + w.beta / n,
                af: a.af + w.af / n, ar: a.ar + w.ar / n, d: a.d + w.d / n, kmh: a.kmh + w.kmh / n, gear: a.gear,
                dfz: [a.dfz[0] + w.dfz[0] / n, a.dfz[1] + w.dfz[1] / n], twist: a.twist + w.twist / n,
                chat: [a.chat[0] + w.chat[0] / n, a.chat[1] + w.chat[1] / n],
                ride: std::array::from_fn(|i| a.ride[i] + w.ride[i] / n),
            });
            let dmax = win.iter().map(|w| w.d.abs()).fold(0.0, f32::max);
            let (blo, bhi) = win.iter().fold((f32::MAX, f32::MIN), |(lo, hi), w| (lo.min(w.beta), hi.max(w.beta)));
            let steady = dmax < tol && bhi - blo < 2.0 && win.iter().all(|w| w.gear == s.gear && w.steer.abs() < rc.max_steer.to_degrees() * 0.98);
            if steady && best.is_none_or(|b| m.ay > b.0.ay) {
                best = Some((m, dmax, t));
            }
        }
        // the end: off the circle, sideways, at the lock or out of power
        if beta.abs() > 25.0 {
            why = "spins (body slip past 25 deg)";
            break;
        }
        if d > 4.0 * tol {
            why = "pushes wide (off the circle outward)";
            break;
        }
        if d < -4.0 * tol {
            why = "tightens in (off the circle inward)";
            break;
        }
        if sat_t > 2.0 {
            why = "steer at the lock for 2 s";
            break;
        }
        if slow_t > 5.0 {
            if rc.speed() - slow_v < 1.0 / 3.6 {
                why = "flat out and not gaining speed (power / drag limit)";
                break;
            }
            slow_t = 0.0;
        }
        if hold.is_some() && rc.rpm >= rc.limiter * 0.97 {
            // the revs the road speed asks of the gear: well short of the
            // limiter, the driven wheels spun up to it (the car past its
            // limit, the throttle loop flat out) - not the gear running out
            let road = rc.speed() / v_per_w.max(1e-3) * rc.gear_ratio(rc.gear) * 60.0 / std::f32::consts::TAU;
            why = if !circle_end_old() && road < rc.limiter * 0.9 { "wheelspin up to the limiter (past the limit, flat out)" } else { LIMITER };
            break;
        }
        if !rc.v.is_finite() {
            why = "non-finite state";
            break;
        }
    }
    rc.auto_box = true;
    CircleOut { best, t, why, top_kmh: top, v_per_w }
}

/// `EVOVIEW_RIG_PAD=1 EVOVIEW_RIG_FFB=1 --drive-test 1`: the wheel force
/// on the flat pad, both chains fed every 3 ms step as the game does - the
/// game's (ffb.rs with the player's EVO settings) and the pre-audit one
/// (EVOVIEW_FFB_LEGACY). Steady corners over speed x road-wheel angle, a
/// steering step at speed (where the rate damping acts) and parked.
pub fn ffb_table(rc: &mut RigCar) {
    let g = flat_pad();
    let mut acc = 0.0;
    let game = crate::ffb::Settings { boost: 1.0, ..crate::ffb::Settings::from_env() };
    crate::envc::set_var("EVOVIEW_FFB_LEGACY", "1");
    let old = crate::ffb::Settings { boost: 1.0, ..crate::ffb::Settings::from_env() };
    crate::envc::remove_var("EVOVIEW_FFB_LEGACY");
    let ffm = if rc.phys.ff_mult > 0.0 { rc.phys.ff_mult } else { 1.0 };
    let gam = if rc.phys.ff_gamma > 0.0 { rc.phys.ff_gamma } else { 1.0 };
    println!("FFB car gamma {gam} (SteerControlsData f5; the old chain ignored it)");
    println!("FFB ffMult {ffm} (device per rack N m {:.6}), max steer {:.1} deg, steer ratio {:.1}", 0.9 * ffm * 0.001, rc.max_steer.to_degrees(), rc.steer_ratio);
    println!("FFB game chain {game:?}");
    println!("FFB old chain  {old:?}");
    // one run: hold kmh with throttle, steer road-wheel `deg` (a ramp of
    // `ramp` s); returns per-step (t, ay g, rack N m, game Out, old Out)
    let run = |rc: &mut RigCar, acc: &mut f32, kmh: f32, deg: f32, ramp: f32, secs: f32| {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        rc.v = rc.forward() * (kmh / 3.6);
        for c in rc.c.iter_mut() {
            c.omega = kmh / 3.6 / 0.34;
        }
        rc.gear = if kmh < 1.0 { 1 } else { 3 };
        let (mut fg, mut fo) = (crate::ffb::Ffb::default(), crate::ffb::Ffb::default());
        let mut rows = Vec::new();
        let n = (secs / DT) as usize;
        for i in 0..n {
            let t = i as f32 * DT;
            let err = kmh / 3.6 - rc.speed();
            let st = deg.to_radians() * if ramp > 0.0 { (t / ramp).min(1.0) } else { 1.0 };
            let (thr, brk) = if kmh < 1.0 { (0.0, 1.0) } else { ((err * 0.5).clamp(0.0, 1.0), (-err * 0.3).clamp(0.0, 1.0)) };
            let c = Controls { throttle: thr, brake: brk, steer: st / rc.max_steer.max(1e-3), analog: true, handbrake: false, ..Default::default() };
            rc.step(&c, DT, &g, acc);
            let og = fg.step(&game, &rc.ffb_in(&game), DT);
            let oo = fo.step(&old, &crate::ffb::In { gamma: 1.0, ..rc.ffb_in(&old) }, DT);
            rows.push((t, rc.speed() * rc.w.dot(rc.up()) / G, rc.mz_front, og, oo));
        }
        rows
    };
    println!("FFB steady corners (last 2 s mean; force = DirectInput / 10000, 1.0 = the wheel's peak):");
    println!("FFB  km/h  road deg  lat g   rack N m   game force  old force   game damper  old damper");
    for kmh in [60.0f32, 100.0, 160.0, 220.0] {
        for deg in [0.5f32, 1.0, 2.0, 3.0, 4.5, 6.0] {
            let rows = run(rc, &mut acc, kmh, deg, 0.3, 8.0);
            let tail = &rows[rows.len() - (2.0 / DT) as usize..];
            let k = tail.len() as f32;
            let m = |f: &dyn Fn(&(f32, f32, f32, crate::ffb::Out, crate::ffb::Out)) -> f32| tail.iter().map(f).sum::<f32>() / k;
            println!("FFB  {kmh:4.0}  {deg:8.1}  {:5.2}  {:9.0}  {:+10.3}  {:+9.3}  {:11.3}  {:10.3}{}",
                m(&|r| r.1), m(&|r| r.2), m(&|r| r.3.raw), m(&|r| r.4.raw), m(&|r| r.3.damper), m(&|r| r.4.damper),
                if m(&|r| r.3.raw).abs() > 1.0 { "  CLIPS" } else { "" });
        }
    }
    println!("FFB steering step at 160 km/h, 0 -> 3 deg road wheel in 0.1 s (where the rate damping acts):");
    println!("FFB     t   rack N m   game force  old force");
    let rows = run(rc, &mut acc, 160.0, 3.0, 0.1, 1.0);
    for r in rows.iter().step_by((0.025 / DT) as usize).take(16) {
        println!("FFB  {:5.3}  {:9.0}  {:+10.3}  {:+9.3}", r.0, r.2, r.3.raw, r.4.raw);
    }
    println!("FFB parked (brake held), steer held:");
    for deg in [2.0f32, 5.0, 10.0] {
        let rows = run(rc, &mut acc, 0.0, deg, 0.3, 3.0);
        let r = rows.last().unwrap();
        println!("FFB  parked {deg:4.1} deg: rack {:6.0} N m  game force {:+.3} damper {:.3}  old force {:+.3} damper {:.3}", r.2, r.3.raw, r.3.damper, r.4.raw, r.4.damper);
    }
}

/// `EVOVIEW_RIG_PAD=1 EVOVIEW_RIG_FFB=curves --drive-test 1`: the wheel
/// force (the game's chain with the player's settings, fed every 3 ms step)
/// against steer angle and speed: a slow steer sweep at a held speed through
/// the front tyres' peak slip (the aligning torque's build-up, peak and
/// drop-off), a slalom, a power slide (rear out) and backing up. Run once
/// with EVOVIEW_FFB_OLD=1 for the before curves.
pub fn ffb_curves(rc: &mut RigCar) {
    let g = flat_pad();
    let mut acc = 0.0;
    let set = crate::ffb::Settings { boost: 1.0, ..crate::ffb::Settings::from_env() };
    let ffm = if rc.phys.ff_mult > 0.0 { rc.phys.ff_mult } else { 1.0 };
    let gam = if rc.phys.ff_gamma > 0.0 { rc.phys.ff_gamma } else { 1.0 };
    let geo = &rc.phys.geo[0];
    println!("FFBC car {} | front {:?} rim offset {:.3} m | axis old {:?} game {:?}", rc.phys.screen_name, geo.kind, geo.rim_offset, geo.kingpin(), geo.ffb_axis());
    println!("FFBC ffMult {ffm} gamma {gam}, device per rack N m {:.6}, max steer {:.1} deg, ratio {:.1}, settings gain {:.2} damping {:.4} min damper {:.2} damper gain {:.2} ({}){}{}{}{}",
        0.9 * ffm * 0.001, rc.max_steer.to_degrees(), rc.steer_ratio, set.gain, set.rate_damping, set.min_damper, set.damper_gain, set.source,
        if set.old { " EVOVIEW_FFB_OLD" } else { "" }, if set.damp_old { " DAMP_OLD" } else { "" },
        if set.slew_old { " SLEW" } else { "" }, if set.speed_old { " SPEED_OLD" } else { "" });
    // full scale: getFFB's out = (rack + damping) x 0.9 x ffMult x 0.001
    // (gamma 1), x ffb_gain in setFF, DirectInput 10000 = the wheel's peak
    println!("FFBC full scale at gain {:.2}: rack {:.0} N m (1 / (0.9 x ffMult x 0.001 x gain))", set.gain, 1.0 / (0.9 * ffm * 0.001 * set.gain.max(1e-3)));
    let place = |rc: &mut RigCar, kmh: f32, gear: i32| {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        rc.v = rc.forward() * (kmh / 3.6);
        for c in rc.c.iter_mut() {
            c.omega = kmh / 3.6 / 0.34;
        }
        rc.gear = gear;
    };
    // one 3 ms step: controls, then the chain; the forward speed signed
    let step = |rc: &mut RigCar, acc: &mut f32, f: &mut crate::ffb::Ffb, c: &Controls| -> crate::ffb::Out {
        rc.step(c, DT, &g, acc);
        f.step(&set, &rc.ffb_in(&set), DT)
    };
    let hold = |rc: &RigCar, kmh: f32| {
        let err = kmh / 3.6 - rc.speed();
        ((err * 0.5).clamp(0.0, 1.0), (-err * 0.3).clamp(0.0, 1.0))
    };
    let alpha_f = |rc: &RigCar| (rc.c[0].alpha.abs() + rc.c[1].alpha.abs()).to_degrees() * 0.5;
    // 1. the sweep: road wheel 0 -> 10 deg over 20 s, speed held
    for kmh in [60.0f32, 120.0] {
        place(rc, kmh, if kmh < 90.0 { 2 } else { 3 });
        let mut f = crate::ffb::Ffb::default();
        println!("FFBC sweep {kmh:.0} km/h: road-wheel deg | front slip deg | lat g | rack N m | force (1 = the wheel's peak) | damper");
        let n = (20.0 / DT) as usize;
        let mut next = 0.25f32;
        let mut pk = (0.0f32, 0.0f32);
        let mut clip = f32::NAN;
        for i in 0..n {
            let deg = 10.0 * i as f32 / n as f32;
            let (thr, brk) = hold(rc, kmh);
            let c = Controls { throttle: thr, brake: brk, steer: deg.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
            let o = step(rc, &mut acc, &mut f, &c);
            if o.raw.abs() > pk.1.abs() {
                pk = (deg, o.raw);
            }
            if clip.is_nan() && o.raw.abs() >= 1.0 {
                clip = deg;
            }
            if deg >= next {
                next += if deg < 2.0 { 0.25 } else { 0.5 };
                println!("FFBC   {deg:5.2} | {:5.2} | {:5.2} | {:+7.0} | {:+7.3} | {:.3}", alpha_f(rc), rc.speed() * rc.w.dot(rc.up()) / G, rc.mz_front, o.raw, o.damper);
            }
        }
        println!("FFBC sweep {kmh:.0} km/h peak force {:+.3} at {:.2} deg road wheel; at the end {:.0} km/h; at full scale from {}", pk.1, pk.0, rc.speed() * 3.6,
            if clip.is_nan() { "never".to_string() } else { format!("{clip:.2} deg") });
    }
    // 2. slalom: +-3 deg road wheel at 0.5 Hz, 100 km/h
    place(rc, 100.0, 3);
    let mut f = crate::ffb::Ffb::default();
    let set0 = crate::ffb::Settings { rate_damping: 0.0, ..set };
    let mut f0 = crate::ffb::Ffb::default();
    println!("FFBC slalom 100 km/h, +-3 deg at 0.5 Hz: t | road deg | front slip deg | yaw deg/s | rack N m | force | of it the rate damping");
    let n = (8.0 / DT) as usize;
    for i in 0..n {
        let t = i as f32 * DT;
        let deg = 3.0 * (std::f32::consts::TAU * 0.5 * t).sin();
        let (thr, brk) = hold(rc, 100.0);
        let c = Controls { throttle: thr, brake: brk, steer: deg.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        let o = step(rc, &mut acc, &mut f, &c);
        let o0 = f0.step(&set0, &rc.ffb_in(&set0), DT);
        if t >= 4.0 && i % ((0.1 / DT) as usize) == 0 {
            println!("FFBC   {t:4.1} | {deg:+5.2} | {:+5.2} | {:+6.1} | {:+7.0} | {:+7.3} | {:+.4}", (rc.c[0].alpha + rc.c[1].alpha).to_degrees() * 0.5, rc.w.dot(rc.up()).to_degrees(), rc.mz_front, o.raw, o.raw - o0.raw);
        }
    }
    // 3. power slide: 50 km/h in 2nd, 8 deg left, full throttle, aids off;
    // then the steer straightened (counter-steer as the rear steps out)
    rc.abs_on = false;
    rc.tc_on = false;
    place(rc, 50.0, 2);
    let mut f = crate::ffb::Ffb::default();
    println!("FFBC slide 50 km/h 2nd, full throttle, aids off: t | road deg | body slip deg | yaw deg/s | front slip deg | rack N m | force");
    let n = (6.0 / DT) as usize;
    for i in 0..n {
        let t = i as f32 * DT;
        let deg = if t < 2.0 { 8.0 } else { 8.0 - 12.0 * ((t - 2.0) / 1.5).min(1.0) };
        let c = Controls { throttle: if t < 0.5 { 0.3 } else { 1.0 }, steer: deg.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        let o = step(rc, &mut acc, &mut f, &c);
        if i % ((0.2 / DT) as usize) == 0 {
            let beta = rc.v.dot(rc.left()).atan2(rc.v.dot(rc.forward()).abs().max(0.1)).to_degrees();
            println!("FFBC   {t:4.1} | {deg:+5.1} | {beta:+6.1} | {:+6.1} | {:+5.2} | {:+7.0} | {:+7.3}", rc.w.dot(rc.up()).to_degrees(),
                (rc.c[0].alpha + rc.c[1].alpha).to_degrees() * 0.5, rc.mz_front, o.raw);
        }
    }
    rc.abs_on = true;
    rc.tc_on = true;
    // 4. rolling backwards from 12 km/h, 5 deg, no pedals (1 s)
    place(rc, 0.0, 0);
    rc.v = -rc.forward() * (12.0 / 3.6);
    for c in rc.c.iter_mut() {
        c.omega = -12.0 / 3.6 / 0.34;
    }
    let mut f = crate::ffb::Ffb::default();
    let mut last = (0.0, crate::ffb::Out::default());
    for _ in 0..(1.0 / DT) as usize {
        let c = Controls { steer: 5f32.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        last = (rc.mz_front, step(rc, &mut acc, &mut f, &c));
    }
    println!("FFBC reverse {:.1} km/h, 5 deg: rack {:+.0} N m, force {:+.3}, damper {:.3}", rc.v.dot(rc.forward()) * 3.6, last.0, last.1.raw, last.1.damper);
    // 5. constant-radius circle (EVOVIEW_FFB_CIRCLE_R, 50 m): speed ramped
    // 1.5 km/h a second from 30 km/h, the steer held on the radius by a
    // curvature loop (yaw rate / speed -> 1 / R), until the fronts give up
    // (the steer runs out or the radius opens past 1.5 R)
    let r0 = crate::envc::var("EVOVIEW_FFB_CIRCLE_R").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(50.0);
    place(rc, 30.0, 2);
    let mut f = crate::ffb::Ffb::default();
    let mut st = (rc.phys.wheelbase.max(2.0) / r0).min(rc.max_steer);
    println!("FFBC circle R {r0:.0} m: km/h | lat g | road deg | front slip deg | rack N m | force | radius m");
    let n = (60.0 / DT) as usize;
    let mut next = 0.0f32;
    let mut clip_g = f32::NAN;
    let mut pk = (0.0f32, 0.0f32);
    for i in 0..n {
        let t = i as f32 * DT;
        let kmh = 30.0 + 1.5 * t;
        let (thr, brk) = hold(rc, kmh);
        let v = rc.speed().max(1.0);
        let kappa = rc.w.dot(rc.up()) / v;
        st = (st + 4.0 * (1.0 / r0 - kappa) * DT).clamp(-rc.max_steer, rc.max_steer);
        let c = Controls { throttle: thr, brake: brk, steer: st / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        let o = step(rc, &mut acc, &mut f, &c);
        let lat = rc.speed() * rc.w.dot(rc.up()) / G;
        if o.raw.abs() > pk.1.abs() {
            pk = (lat, o.raw);
        }
        if clip_g.is_nan() && o.raw.abs() >= 1.0 && t > 2.0 {
            clip_g = lat;
        }
        let rad = v / rc.w.dot(rc.up()).abs().max(1e-3);
        if t >= next {
            next += 2.0;
            println!("FFBC   {:5.1} | {lat:5.2} | {:5.2} | {:5.2} | {:+7.0} | {:+7.3} | {rad:5.1}", rc.speed() * 3.6, st.to_degrees(), alpha_f(rc), rc.mz_front, o.raw);
        }
        if t > 5.0 && (st.abs() >= rc.max_steer * 0.999 || rad > 1.5 * r0) {
            println!("FFBC   {:5.1} | {lat:5.2} | {:5.2} | {:5.2} | {:+7.0} | {:+7.3} | {rad:5.1}  (end: {})", rc.speed() * 3.6, st.to_degrees(), alpha_f(rc), rc.mz_front, o.raw,
                if rad > 1.5 * r0 { "radius lost" } else { "steer at lock" });
            break;
        }
    }
    println!("FFBC circle R {r0:.0} m peak force {:+.3} at {:.2} g; first at full scale at {}", pk.1, pk.0,
        if clip_g.is_nan() { "never".to_string() } else { format!("{clip_g:.2} g") });
    // EVOVIEW_FFBXC_DUMP=<file>: every front tyre evaluation of the runs
    // above, as the rack took it (RackRec; the ffbxc cross-check reads it)
    if let (Some(rec), Some(path)) = (rc.rack_rec.as_ref(), crate::envc::var_os("EVOVIEW_FFBXC_DUMP")) {
        let mut s = String::from(RackRec::csv_head());
        for r in rec {
            s.push('\n');
            s += &r.csv();
        }
        match std::fs::write(&path, s) {
            Ok(()) => println!("FFBC rack records: {} -> {:?}", rec.len(), path),
            Err(e) => println!("FFBC rack records: {e}"),
        }
    }
}

/// `EVOVIEW_RIG_DONUT=1 --drive-test 1`: full lock and full throttle from
/// 30 km/h in 2nd on the pad, aids off - a donut, logged every 0.1 s.
pub fn donut_test(rc: &mut RigCar) {
    let g = flat_pad();
    let mut acc = 0.0;
    rc.abs_on = false;
    rc.tc_on = false;
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    let env = |k: &str, d: f32| crate::envc::var(k).ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(d);
    let kmh = env("EVOVIEW_DONUT_KMH", 30.0);
    rc.v = rc.forward() * (kmh / 3.6);
    for c in rc.c.iter_mut() {
        c.omega = kmh / 3.6 / 0.34;
    }
    rc.gear = env("EVOVIEW_DONUT_GEAR", 2.0) as i32;
    let secs: f32 = crate::envc::var("EVOVIEW_DONUT_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(8.0);
    let steer: f32 = crate::envc::var("EVOVIEW_DONUT_STEER").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0);
    let c = Controls { throttle: env("EVOVIEW_DONUT_THR", 1.0), steer, analog: true, ..Default::default() };
    for i in 0..(secs / 0.1) as usize {
        for _ in 0..(0.1 / DT) as usize {
            rc.step(&c, DT, &g, &mut acc);
        }
        let beta = rc.v.dot(rc.left()).atan2(rc.v.dot(rc.forward())).to_degrees();
        let yaw = rc.w.dot(rc.up()).to_degrees();
        let w = |k: usize| { let c = &rc.c[k]; format!("[om*r {:5.1} sr {:+5.2} a {:+6.1} fx {:+6.0} fy {:+6.0} fz {:5.0}]", c.omega * 0.34, c.sr, c.alpha.to_degrees(), c.fx, c.fy, c.fz) };
        println!("DONUT t {:4.1} v {:5.1} km/h beta {:+6.1} yaw {:+6.1} deg/s gear {} rpm {:5.0} | RR {} RL {}",
            (i + 1) as f32 * 0.1, rc.v.length() * 3.6, beta, yaw, rc.gear, rc.rpm, w(2), w(3));
    }
}

/// `EVOVIEW_RIG_GEARTEST=1 --drive-test 1`: the box and clutch on the pad -
/// paddle shifts, an H-pattern launch on the clutch, a stall, a missed gear.
pub fn gear_test(rc: &mut RigCar) {
    let g = flat_pad();
    let mut acc = 0.0;
    let mut run = |rc: &mut RigCar, c: Controls, secs: f32| {
        for _ in 0..(secs / DT).round() as usize {
            rc.step(&c, DT, &g, &mut acc);
        }
    };
    let state = |rc: &RigCar| format!("gear {:2} {:5.0} rpm clutch in {:.2} e {:.2}{} {:5.1} km/h{}{}", rc.gear, rc.engine_w * 60.0 / std::f32::consts::TAU,
        rc.clutch_in, rc.clutch_e, if rc.clutch_locked { " locked" } else { "" }, rc.speed() * 3.6, if rc.running { "" } else { " STALLED" },
        if rc.missed { " (gear refused)" } else { "" });
    let (kind, use_) = gearbox_kind(&rc.gb, &rc.cl, rc.assists);
    println!("GEAR {} | {kind} | {use_} | assists {:?}", rc.phys.screen_name, rc.assists);
    println!("GEAR box: up {} dn {} cut {} ms at gas {:.2}, DCT {}, H {}, window {} rpm gain {}, protect {} (+{} rpm) lockN {}, blip {} pts{} ({} s)",
        rc.gb.up_time, rc.gb.dn_time, rc.gb.cut_time, rc.gb.gas_cut, rc.gb.dual_clutch, rc.gb.shifter, rc.gb.shift_window, rc.gb.window_gain,
        !rc.gb.shifter && (!rc.gb.protect_msg || rc.gb.protect), rc.gb.protect_overrev, rc.gb.lock_n, rc.gb.blip.len(),
        if rc.gb.blip_electronic { " electronic" } else { "" }, rc.gb.blip.last().map_or(0.0, |p| p.0));
    println!("GEAR blip profile: {:?}", rc.gb.blip);
    println!("GEAR clutch: max {:.0} N m, auto forced {} {:.0}-{:.0} rpm, on changes {}, up profile {:?}, down profile {:?}",
        rc.cl.max_torque, rc.cl.auto_forced, rc.cl.auto_min_rpm, rc.cl.auto_max_rpm, rc.cl.auto_on_changes, rc.cl.up_profile, rc.cl.down_profile);
    // 1. paddles: launch and shift at 95 % of the limiter, the clutch pedal
    // not mapped / mapped and released / held to the floor / half
    let mut summary = Vec::new();
    for (label, pedal) in [("no pedal", None), ("pedal released", Some(0.0)), ("pedal HELD", Some(1.0)), ("pedal half", Some(0.5))] {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        rc.manual = false;
        rc.gear = 1;
        run(rc, Controls { clutch: pedal, analog: true, ..Default::default() }, 1.0);
        let rest = state(rc);
        let (mut t, mut t100, mut shifts) = (0.0f32, None, Vec::new());
        let mut log = Vec::new();
        while t < 12.0 && rc.speed() * 3.6 < 200.0 {
            // up at 95 % of the limiter on the wheels' side (not a slipping clutch's)
            let r = rc.tyre[1].map_or(0.33, |t| t.radius).max(0.1);
            let wheel_rpm = (rc.speed() / r * rc.gear_ratio(rc.gear)).abs() * 60.0 / std::f32::consts::TAU;
            let up = wheel_rpm > rc.limiter * 0.95 && rc.shift.is_none() && (rc.gear as usize) < rc.gears.len() && rc.running;
            let g0 = rc.gear;
            run(rc, Controls { throttle: 1.0, analog: true, shift_up: up, clutch: pedal, ..Default::default() }, if up { DT } else { 0.01 });
            if up && (rc.shift.is_some() || rc.gear != g0) {
                // time the change: neutral (or the DCT's blend) until the gear is in
                let mut dt_in = DT;
                let mut rpm_lo = rc.rpm;
                while rc.shift.is_some() && dt_in < 1.0 {
                    run(rc, Controls { throttle: 1.0, analog: true, clutch: pedal, ..Default::default() }, DT);
                    dt_in += DT;
                    rpm_lo = rpm_lo.min(rc.rpm);
                }
                t += dt_in;
                shifts.push(format!("{g0}->{} {:.0}ms", rc.gear, dt_in * 1000.0));
                log.push(format!("GEAR   t {t:5.2} {g0}->{}: {:.0} ms, rpm fell to {rpm_lo:.0}, {}", rc.gear, dt_in * 1000.0, state(rc)));
            }
            t += if up { DT } else { 0.01 };
            if t100.is_none() && rc.speed() * 3.6 >= 100.0 {
                t100 = Some(t);
            }
        }
        println!("GEAR paddles, {label}: at rest {rest}");
        for l in &log {
            println!("{l}");
        }
        println!("GEAR paddles, {label}: 0-100 {:?} s, {:.0} km/h at {t:.2} s, {}", t100.map(|x| (x * 100.0).round() / 100.0), rc.speed() * 3.6, state(rc));
        summary.push(format!("{label}: 0-100 {:?} s, top {:.0} km/h at {t:.1} s, stalled {}, shifts [{}]", t100.map(|x| (x * 100.0).round() / 100.0),
                             rc.speed() * 3.6, !rc.running, shifts.join(", ")));
        if pedal.is_none() {
            // downshifts under braking: the blip and the change time
            for _ in 0..3 {
                let g0 = rc.gear;
                let rpm0 = rc.rpm;
                run(rc, Controls { brake: 0.6, analog: true, shift_down: true, clutch: pedal, ..Default::default() }, DT);
                let mut dt_in = DT;
                let mut rpm_hi: f32 = rc.rpm;
                while rc.shift.is_some() && dt_in < 1.0 {
                    run(rc, Controls { brake: 0.6, analog: true, clutch: pedal, ..Default::default() }, DT);
                    dt_in += DT;
                    rpm_hi = rpm_hi.max(rc.rpm);
                }
                println!("GEAR   downshift {g0}->{}{} under braking: {:.0} ms, rpm {rpm0:.0} -> peak {rpm_hi:.0} in the change, {}", rc.gear, if rc.gear == g0 { " REFUSED (over-rev protection)" } else { "" }, dt_in * 1000.0, state(rc));
                run(rc, Controls { brake: 0.6, analog: true, clutch: pedal, ..Default::default() }, 0.3);
            }
        }
    }
    for s in &summary {
        println!("GEAR SUMMARY {s}");
    }
    if !rc.gb.shifter {
        println!("GEAR this car has no H gate (an H lever is ignored, paddles only)");
        return;
    }
    // 2. H pattern + clutch pedal
    let h = |gear: i32, clutch: f32, throttle: f32| Controls { h_gear: Some(gear), clutch: Some(clutch), throttle, analog: true, ..Default::default() };
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    rc.manual = false;
    rc.gear = 0;
    run(rc, h(0, 0.0, 0.0), 1.0);
    println!("GEAR H: neutral idle {}", state(rc));
    run(rc, h(0, 1.0, 0.0), 0.3);
    run(rc, h(1, 1.0, 0.0), 0.3);
    println!("GEAR H: clutch in, 1st {}", state(rc));
    // ease the clutch out over 2 s at half gas
    for i in 0..20 {
        let p = 1.0 - (i as f32 + 1.0) / 20.0;
        run(rc, h(1, p, 0.5), 0.1);
    }
    run(rc, h(1, 0.0, 0.8), 2.0);
    println!("GEAR H: launched on the clutch {}", state(rc));
    run(rc, h(1, 1.0, 0.0), 0.15);
    run(rc, h(0, 1.0, 0.0), 0.1);
    run(rc, h(2, 1.0, 0.0), 0.1);
    run(rc, h(2, 0.0, 0.8), 1.0);
    println!("GEAR H: 1 -> 2 on the clutch {}", state(rc));
    run(rc, h(0, 0.0, 0.8), 0.1);
    run(rc, h(4, 0.0, 0.8), 0.2);
    println!("GEAR H: into 4th, NO clutch, on the gas: {}", state(rc));
    run(rc, h(4, 0.0, 0.0), 0.3);
    println!("GEAR H: 4th, NO clutch, off the gas (revs fall to match): {}", state(rc));
    run(rc, h(4, 1.0, 0.0), 0.2);
    run(rc, h(4, 0.0, 0.8), 0.5);
    println!("GEAR H: 4th after the clutch: {}", state(rc));
    // 3. launches without the clutch: the pedal mapped but left up
    for (label, pedal) in [("pedal mapped, left UP", Some(0.0)), ("no pedal mapped", None)] {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        rc.gear = 0;
        let c = |gear: i32, throttle: f32| Controls { h_gear: Some(gear), clutch: pedal, throttle, analog: true, ..Default::default() };
        run(rc, c(0, 0.0), 1.0);
        run(rc, c(1, 0.0), 0.5);
        let a = state(rc);
        run(rc, c(1, 0.5), 2.0);
        println!("GEAR H launch, {label}: into 1st {a} | 2 s at half gas {}", state(rc));
    }
    // 4. stall: stop in 1st, clutch dumped at idle
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    rc.gear = 0;
    run(rc, h(0, 1.0, 0.0), 0.5);
    run(rc, h(1, 1.0, 0.0), 0.2);
    run(rc, h(1, 0.0, 0.0), 1.0);
    println!("GEAR H: clutch dumped at idle {}", state(rc));
    run(rc, h(0, 1.0, 0.0), 2.0);
    println!("GEAR H: neutral, clutch in, after 2 s {}", state(rc));
    run(rc, Controls { starter: true, ..h(0, 1.0, 0.0) }, DT);
    run(rc, h(0, 1.0, 0.0), 2.0);
    println!("GEAR H: starter pressed, after 2 s {}", state(rc));
    // 5. reverse: stopped, clutch in, R, ease out
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    rc.gear = 0;
    run(rc, h(0, 1.0, 0.0), 1.5);
    run(rc, h(-1, 1.0, 0.0), 0.3);
    println!("GEAR H: clutch in, R {}", state(rc));
    for i in 0..10 {
        run(rc, h(-1, 1.0 - (i as f32 + 1.0) / 10.0, 0.6), 0.12);
    }
    run(rc, h(-1, 0.0, 0.5), 2.0);
    println!("GEAR H: reversing {}", state(rc));
}

/// How a car's box and clutch behave for the player in EVO, from its data
/// and the player's assists (see request, gearbox, FUN_1422e5c90 notes): the box kind, and what the
/// clutch pedal does.
pub fn gearbox_kind(gb: &crate::carphys::Gearbox, cl: &crate::carphys::Clutch, assists: Assists) -> (&'static str, String) {
    let kind = match (gb.shifter, gb.dual_clutch) {
        (true, false) => "H-pattern",
        (true, true) => "H + DCT",
        (false, true) => "DCT paddles",
        (false, false) => "sequential",
    };
    let launch = if cl.auto_forced || assists.clutch_start {
        "auto launch, pedal ignored"
    } else {
        "pedal launch (stalls)"
    };
    let changes = if gb.shifter {
        if assists.clutch_changes { "auto changes" } else { "pedal/window changes" }
    } else if cl.auto_on_changes {
        "auto-clutch changes"
    } else {
        "clutchless changes"
    };
    (kind, format!("{launch}; {changes}"))
}

/// `--gearbox-table`: every car in the package -> box kind -> clutch use.
pub fn fleet_table(pkg: &std::path::Path, base: Option<&std::path::Path>) {
    let cars = match crate::load::list_package(pkg) {
        Ok(c) => c,
        Err(e) => return eprintln!("gearbox-table: {e}"),
    };
    let a = Assists::read();
    println!("GEARBOX assists: {a:?}");
    println!("GEARBOX {:28} {:12} {:>5} {:>5} {:>4} {:>5} {:>5} {:>4} {:>6} {:>4} {:5} {:>10} {}", "car", "box", "up ms", "dn ms", "cut", "lvl", "win", "gain",
             "blip", "prot", "autoc", "auto up-m", "clutch use (these assists)");
    let mut n = std::collections::BTreeMap::new();
    for car in cars {
        let Ok(mut vfs) = crate::load::package_vfs(pkg, &car, base) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else {
            println!("GEARBOX {car:28} (no physics)");
            continue;
        };
        let (gb, cl) = (&p.gearbox, &p.clutch);
        let (kind, use_) = gearbox_kind(gb, cl, a);
        *n.entry(kind).or_insert(0) += 1;
        let blip = match (gb.blip.is_empty(), gb.blip_electronic) {
            (true, _) => "-".to_string(),
            (false, true) => format!("E{:.0}", gb.blip.last().map_or(0.0, |b| b.0) * 1000.0),
            (false, false) => format!("a{:.0}", gb.blip.last().map_or(0.0, |b| b.0) * 1000.0),
        };
        let prot = if gb.shifter { "-".to_string() } else if !gb.protect_msg || gb.protect { format!("{:.0}", gb.protect_overrev) } else { "off".into() };
        let autoc = format!("{}{}{}{}", if cl.auto_forced { "F" } else { "." }, if cl.auto_on_changes { "C" } else { "." },
                            if cl.up_profile.is_empty() { "." } else { "u" }, if cl.down_profile.is_empty() { "." } else { "d" });
        // the automatic's upshift, and how far below where one lands it goes down
        let auto = if gb.autoshifter { format!("{:.0}-{:.0}", gb.as_up, gb.as_margin) } else { "-".into() };
        println!("GEARBOX {car:28} {kind:12} {:5.0} {:5.0} {:4.0} {:5.2} {:5.0} {:4.2} {blip:>6} {prot:>4} {autoc:5} {auto:>10} {use_}",
                 gb.up_time, gb.dn_time, gb.cut_time, gb.gas_cut, gb.shift_window, gb.window_gain);
    }
    println!("GEARBOX totals: {n:?}");
}

/// EVOVIEW_KB_CLUTCH=0: no clutch mapped means no clutch (the game with its
/// auto-clutch assists off); default: the car launches itself then.
fn kb_clutch() -> bool {
    crate::envc::var("EVOVIEW_KB_CLUTCH").map_or(true, |v| v != "0")
}

/// EVOVIEW_PEDAL_DIPS=1: the old evoview rule, the pedal dips the
/// auto-clutch's value (min of the two).
fn pedal_dips() -> bool {
    crate::envc::var_os("EVOVIEW_PEDAL_DIPS").is_some()
}

/// EVOVIEW_DCT_NEUTRAL=1: a DCT drops to neutral through a change as a
/// sequential box does (the old evoview behaviour).
/// EVOVIEW_ENGINE_SUBSTEP_OLD=1: the engine's throttle state, limiter, TC
/// multiplier, turbo controllers and spool step on every 1.5 ms substep
/// with its dt, not once per 3 ms game step
fn engine_substep_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_ENGINE_SUBSTEP_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_TWIST_SUBSTEP_OLD=1: the driveline twist steps on every 1.5 ms
/// substep; the game (FUN_142541b80) steps it once per 3 ms physics step
fn twist_substep_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TWIST_SUBSTEP_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_DCT_BLEND_OLD=1: a DCT blends the ratios through every change,
/// also out of neutral / reverse and into neutral
fn dct_blend_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_DCT_BLEND_OLD").is_ok_and(|v| v != "0"))
}

fn dct_neutral() -> bool {
    crate::envc::var_os("EVOVIEW_DCT_NEUTRAL").is_some()
}

/// EVOVIEW_STEADY_ROLL_OLD=1: the steady test's corners start from
/// `RigCar::roll` (twist and any pending change kept), as before.
fn steady_roll_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_STEADY_ROLL_OLD").is_ok_and(|v| v != "0"))
}

fn trace_period() -> Option<f32> {
    static V: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_STEADY_TRACE").ok().and_then(|s| s.parse().ok()))
}

/// `EVOVIEW_RIG_STEADY=1 EVOVIEW_RIG_PAD=1 --drive-test 1`: steady corners
/// on the flat pad without the line driver - a rolling start, the road
/// wheels ramped to a fixed angle, speed held by throttle; the last 2 s
/// averaged per axle, then a full-throttle step (power oversteer).
pub fn steady_test(rc: &mut RigCar) {
    let g = flat_pad();
    rc.auto_box = true;
    let mut acc = 0.0;
    // EVOVIEW_STEADY_SET="kmh:deg,kmh:deg,..." replaces the four corners
    let set: Vec<(f32, f32)> = crate::envc::var("EVOVIEW_STEADY_SET").ok().map(|s| s.split(',').filter_map(|p| { let (a, b) = p.split_once(':')?; Some((a.trim().parse().ok()?, b.trim().parse().ok()?)) }).collect()).unwrap_or_else(|| vec![(60.0, 4.0), (80.0, 3.0), (80.0, 5.0), (100.0, 2.5)]);
    for (kmh, deg) in set {
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        // settle at rest first (the tyres find their contacts)
        for _ in 0..(1.0 / DT) as usize {
            rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        // the pads' clean rolling start (the gear the automatic box holds,
        // no shift pending, the driveline's twist at rest): the 1 s settle
        // above runs the keyboard automatic into reverse on the brake key,
        // and `roll` kept that twist (MC20 GT2 ~34 deg) - a DCT finishing
        // the first change out of `roll`'s gear then read it through the
        // new forward ratio, the box input fell ~5400 rpm in one step, the
        // anti-stall opened the clutch and the engine stayed off for the
        // whole corner (MC20 / 992 GT3 RS could not hold 140-220 km/h).
        // A test-harness fix only. EVOVIEW_STEADY_ROLL_OLD=1: `roll`.
        if steady_roll_old() {
            rc.roll(kmh / 3.6);
        } else {
            pad_roll(rc, kmh / 3.6, 0.0);
        }
        let n = (10.0 / DT) as usize;
        let mut sum = [0.0f64; 21];
        let mut cnt = 0.0f64;
        let mut i_err = 0.0f32;
        for i in 0..n {
            let t = i as f32 * DT;
            let err = kmh / 3.6 - rc.speed();
            i_err = (i_err + err * DT).clamp(-2.0, 2.0);
            let thr = (0.3 + err * 0.4 + i_err * 0.3).clamp(0.0, 1.0);
            let st = deg.to_radians() * (t / 2.0).min(1.0);
            let c = Controls { throttle: thr, steer: st / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
            rc.step(&c, DT, &g, &mut acc);
            // EVOVIEW_STEADY_TRACE=<period s>: one line per period (diagnostic
            // only): yaw rate, sideslip, each rear tyre's slip angle / Fy /
            // Fz / Fx / Mz / wheel speed, the fronts' sums, gear, rpm, TC,
            // the aero (body frame: up force, drag, side force; moments
            // about the CG: pitch x, yaw y, roll z) as held this step, the
            // rears' slip ratios, the clutch (1 engaged) and whether the
            // engine runs
            if let Some(p) = trace_period() {
                if i % ((p / DT).round().max(1.0) as usize) == 0 {
                    let c4 = &rc.c;
                    let rt = rc.rot().transpose();
                    let (af, at) = (rt * (rc.aero_hold[0].0 + rc.aero_hold[1].0), rt * (rc.aero_hold[0].1 + rc.aero_hold[1].1));
                    let (af1, at1) = (rt * rc.aero_hold[1].0, rt * rc.aero_hold[1].1);
                    println!("STRACE {kmh:.0}/{deg:.1} t {t:.3} v {:.2} r {:+.4} beta {:+.3} thr {thr:.3} st {:.3} | aF {:+.3} {:+.3} aR {:+.3} {:+.3} | FyF {:.0} FyR {:.0} {:.0} | FzF {:.0} {:.0} FzR {:.0} {:.0} | FxR {:.0} {:.0} | MzF {:.0} {:.0} MzR {:.0} {:.0} | wR {:.2} {:.2} | gear {} rpm {:.0} tc {:.3} os {:+.2} | aero up {:.0} drag {:.0} side {:.0} Mx {:.0} My {:.0} Mz {:.0} | rearpts up {:.0} Mx {:.0} | srR {:+.3} {:+.3} clutch {:.3} running {}",
                        rc.speed() * 3.6, rc.w.dot(rc.up()), rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees(), st.to_degrees(),
                        c4[1].alpha.to_degrees(), c4[0].alpha.to_degrees(), c4[3].alpha.to_degrees(), c4[2].alpha.to_degrees(),
                        c4[0].fy + c4[1].fy, c4[3].fy, c4[2].fy, c4[1].fz, c4[0].fz, c4[3].fz, c4[2].fz, c4[3].fx, c4[2].fx,
                        c4[1].mz, c4[0].mz, c4[3].mz, c4[2].mz, c4[3].omega, c4[2].omega,
                        rc.gear, rc.rpm, rc.tc_cut(), rc.oversteer.to_degrees(),
                        af.y, af.z, af.x, at.x, at.y, at.z, af1.y, at1.x, c4[3].sr, c4[2].sr, rc.clutch_in, rc.running);
                }
            }
            if t >= 8.0 {
                let c4 = &rc.c;
                let v = rc.v;
                let vals = [
                    rc.speed() as f64,
                    rc.w.dot(rc.up()) as f64,
                    (rc.speed() * rc.w.dot(rc.up()) / G) as f64,
                    v.dot(rc.left()).atan2(rc.speed()).to_degrees() as f64,
                    ((c4[0].alpha + c4[1].alpha) * 0.5).to_degrees() as f64,
                    ((c4[2].alpha + c4[3].alpha) * 0.5).to_degrees() as f64,
                    (c4[0].fy + c4[1].fy) as f64,
                    (c4[2].fy + c4[3].fy) as f64,
                    c4[0].fz as f64,
                    c4[1].fz as f64,
                    c4[2].fz as f64,
                    c4[3].fz as f64,
                    thr as f64,
                    (c4[2].fx + c4[3].fx) as f64,
                    rc.left().y.asin().to_degrees() as f64,
                    c4[0].x as f64,
                    c4[1].x as f64,
                    c4[2].x as f64,
                    c4[3].x as f64,
                    (c4[0].fx + c4[1].fx) as f64,
                    // the tyres' forces along the car's travel (drag < 0)
                    {
                        rc.f_tyres.dot(rc.v.normalize_or_zero()) as f64
                    },
                ];
                for (s, x) in sum.iter_mut().zip(vals) {
                    *s += x;
                }
                cnt += 1.0;
            }
        }
        let a: Vec<f64> = sum.iter().map(|s| s / cnt).collect();
        println!("STEADY {kmh:.0} km/h road wheels {deg:.1} deg: v {:.1} km/h r {:+.3} ay {:.2} g beta {:+.2} | alpha F {:+.2} R {:+.2} deg | Fy F {:.0} R {:.0} | Fz FR {:.0} FL {:.0} RR {:.0} RL {:.0} | thr {:.2} Fx R {:.0} | roll {:+.2} deg x {:+.3} {:+.3} {:+.3} {:+.3} | Fx F {:.0} along-path {:.0}",
            a[0] * 3.6, a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15], a[16], a[17], a[18], a[19], a[20]);
        if crate::envc::var_os("EVOVIEW_STEADY_UTIL").is_some() {
            let u: Vec<String> = (0..4).map(|k| {
                let c = &rc.c[k];
                let dy = rc.tyre[k / 2].as_ref().map_or(f32::NAN, |t| t.d_y(c.fz));
                {
                    // the probes' depths (mm) and their load spread p[16], from the depths alone
                    let s = c.pen[0] + c.pen[1] + c.pen[2];
                    let conc = if s > 1e-6 { 1.0 + 1.5 * (c.pen.iter().map(|p| (p / s) * (p / s)).sum::<f32>() - 1.0 / 3.0) } else { 1.0 };
                    format!("k{k} fz {:.0} fy {:.0} mz {:.0} fx {:.0} D {:.3} grip {:.3} alpha {:.2} util {:.2} pen {:.1}/{:.1}/{:.1} mm p16~{:.2}", c.fz, c.fy, c.mz, c.fx, dy, c.grip, c.alpha.to_degrees(), (c.fy * c.fy + c.fx * c.fx).sqrt() / (dy * c.fz * c.grip).max(1.0), c.pen[0] * 1e3, c.pen[1] * 1e3, c.pen[2] * 1e3, conc)
                }
            }).collect();
            let ka = rc.live_aero();
            println!("STEADYUTIL {} | aero F {:.0} R {:.0} N at ride {:.1} / {:.1} mm", u.join(" | "), ka[0] * rc.v.length_squared(), ka[1] * rc.v.length_squared(), rc.aero_dbg[0], rc.aero_dbg[1]);
        }
        // EVOVIEW_STEADY_AERO=1: the body's height over the wheel-centre
        // lines (as the replays' squat is measured), the map heights and
        // the aero loads, for comparing the heave at speed with the game's
        if crate::envc::var_os("EVOVIEW_STEADY_AERO").is_some() {
            let ka = rc.live_aero().map(|k| k * rc.rho * rc.slip / 1.22 * rc.v.length_squared());
            let c = &rc.c;
            let (fm, rm) = ((c[0].hub + c[1].hub) * 0.5, (c[2].hub + c[3].hub) * 0.5);
            let fwd = (fm - rm).normalize_or_zero();
            let mut up = fwd.cross(c[0].hub - c[1].hub).normalize_or_zero();
            if up.y < 0.0 {
                up = -up;
            }
            let pitch = (rc.rot() * Vec3::Z).y.asin().to_degrees();
            println!("STEADYAERO {kmh:.0} km/h v {:.1} | body over wheel lines F {:.1} R {:.1} mm | map h F {:.1} R {:.1} mm | aero F {:.0} R {:.0} drag {:.0} N | pitch {:+.3} deg | Fz F {:.0} R {:.0} | hub y F {:.1} R {:.1} mm | rho {:.4} | drag arm {:.3?} | wheel-centre track F {:.1} R {:.1} mm",
                rc.speed() * 3.6, (rc.cg - fm).dot(up) * 1e3, (rc.cg - rm).dot(up) * 1e3, rc.aero_dbg[0], rc.aero_dbg[1], ka[0], ka[1], ka[2], pitch,
                c[0].fz + c[1].fz, c[2].fz + c[3].fz, fm.y * 1e3, rm.y * 1e3, rc.rho, rc.drag_arm, (c[0].hub - c[1].hub).length() * 1e3, (c[2].hub - c[3].hub).length() * 1e3);
            println!("STEADYRIDE {kmh:.0} km/h {}", ride_fmt(&rc.ride_diag_full()));
            println!("STEADYCOIL {kmh:.0} km/h {} | k {:.0} / {:.0} N/m collar {:.1} / {:.1} mm", rc.coil_diag(), rc.coil[0].k, rc.coil[1].k, rc.coil[0].collar * 1e3, rc.coil[1].collar * 1e3);
        }
        // full throttle for 1.5 s from there
        let mut peak = (0.0f32, 0.0f32, 0.0f32);
        for _ in 0..(1.5 / DT) as usize {
            let c = Controls { throttle: 1.0, steer: deg.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
            rc.step(&c, DT, &g, &mut acc);
            let ar = ((rc.c[2].alpha + rc.c[3].alpha) * 0.5).to_degrees();
            if ar.abs() > peak.0.abs() {
                peak = (ar, ((rc.c[0].alpha + rc.c[1].alpha) * 0.5).to_degrees(), rc.w.dot(rc.up()));
            }
        }
        println!("STEADY   + full throttle 1.5 s: rear alpha peak {:+.1} deg (front {:+.1}, r {:+.2}), end beta {:+.1} deg, gear {}",
            peak.0, peak.1, peak.2, rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees(), rc.gear);
    }
}

/// One wheel's torques for the AWD solver (awd_solve).
#[derive(Clone, Copy, Debug, Default)]
struct Spin {
    /// what the ground (and a hub motor) puts on the wheel, N m: -Fx R
    tau: f32,
    /// the tyre's slope: -d tau / d omega, N m s
    g: f32,
    /// brake + rolling resistance, N m, against the wheel's turning
    brake: f32,
    /// (slip ratio, road speed, load) for the tread's flat spots
    flat: Option<(f32, f32, f32, f32)>,
}

/// EVOVIEW_CTRL_STEER_OLD=1: the dynamic controllers' steer inputs (5, 16,
/// 19) in our sign (+ left) and the 4WS output negated onto the rear rack,
/// as before; the game's are + right and the output as it is
pub fn ctrl_steer_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_CTRL_STEER_OLD").is_some())
}

/// EVOVIEW_AWD_CLUTCH_SEPT=1: the 20260907 build's AWD clutch torque (no
/// slew limit)
fn awd_clutch_sept() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_AWD_CLUTCH_SEPT").is_some())
}

/// a x = b, 4 x 4, by elimination with pivoting
fn solve4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> [f64; 4] {
    for i in 0..4 {
        let p = (i..4).max_by(|&x, &y| a[x][i].abs().total_cmp(&a[y][i].abs())).unwrap();
        a.swap(i, p);
        b.swap(i, p);
        if a[i][i].abs() < 1e-12 {
            continue;
        }
        for r in i + 1..4 {
            let f = a[r][i] / a[i][i];
            for c in i..4 {
                a[r][c] -= f * a[i][c];
            }
            b[r] -= f * b[i];
        }
    }
    let mut x = [0.0f64; 4];
    for i in (0..4).rev() {
        let s: f64 = (i + 1..4).map(|c| a[i][c] * x[c]).sum();
        x[i] = if a[i][i].abs() < 1e-12 { 0.0 } else { (b[i] - s) / a[i][i] };
    }
    x
}

impl RigCar {
    /// The game's AWD drivetrain step, FUN_1422e6a10 (FourWD) and
    /// FUN_1422e80d0 (AWD / AWDF); FUN_142548630 / FUN_142549d30 in the
    /// 20261209 build, the same code at new offsets. The gearbox output
    /// and the wheels are shafts (speed +8, inertia +0x10; the wheels at
    /// drivetrain +0x128 + 0x60 n, FL FR RL RR), moved in this order:
    ///
    /// AWD (3) / AWDF (4): the box output is rigid with the rear / front
    /// pair (their table clutches stay locked), the other two wheels hang on
    /// it by one slipping clutch each.
    ///  1. FUN_1422e0970 sums each rigid group's inertia: the box output's
    ///     group is its own + the pair's + (engine + clutch) x ratio^2.
    ///  2. FUN_1422e99a0 puts each clutch's torque from the step before on
    ///     its wheel (over the wheel's own inertia) and its reaction on the
    ///     box output's group, then works out the next: lock x dw /
    ///     (|dw| + 1), lock = max(controller, 0), dw the box output's
    ///     speed less the wheel's. The 20261209 build (FUN_14254b5e0)
    ///     clamps that to +- lock and lets the torque move towards it by
    ///     3000 N m / s at most.
    ///  3. FUN_1422df5b0: the torsion (FUN_1422dff90), the engine's torque
    ///     on the box output's group, then each wheel's ground torque on
    ///     its group (FUN_1422e9bb0 -> FUN_1422e9c00): a rear wheel's moves
    ///     the whole group, a clutched front wheel's only itself.
    ///  4. FUN_1422e9300 the lock controllers; FUN_1422e7180 the one axle
    ///     diff, the rear's (3) or the front's (4), on the full gearbox
    ///     torque: lock torque and the pair's ground-torque difference over
    ///     the two wheels' inertia (FUN_1422e94b0). The other axle has no
    ///     diff, and the centre diff's data is not used.
    ///
    /// FourWD (2): no clutches. FUN_1422df260 moves all four wheels and the
    /// box output by (engine torque + the four ground torques) over the
    /// whole inertia; FUN_1422e8720 then the centre diff - an LSD / Torsen
    /// (0 / 2) splits evenly (FUN_1422e9000: fronts and rears apart by the
    /// axles' torque difference over the four wheels' inertia), an
    /// epicyclic (3 / 4) by front_share (FUN_1422e9100, r = share /
    /// (1 - share): rears by (T_r - T_f / r) / (I_f / r^2 + I_r), fronts by
    /// -1 / r of that), a spool (1) not at all - and FUN_1422e7180 the rear
    /// and front diffs, whose ramps see (1 - s) and s of the gearbox torque,
    /// s the centre's front_share (0 unless epicyclic).
    ///
    /// Here the same motions are one 4 x 4 system, so the tyres' answer can
    /// stay implicit (the game steps them explicitly from last step's
    /// torques): d omega = dt A (tau - G d omega) + dt u T / I, A the sum
    /// of the modes above (v v^T / inertia each). The diffs' lock torques
    /// then pull their two sides together within the lock, as the game's
    /// smoothed sign and its snap to the box output's speed do.
    fn awd_solve(&mut self, spin: &[Spin; 4], t_axle: f32, ie: f32, dt: f32) {
        let Some(awd) = self.awd.clone() else { return };
        let ty = self.traction;
        let iw: [f32; 4] = std::array::from_fn(|k| self.tyre[k / 2].map_or(1.0, |t| t.inertia));
        // the box output shaft's own inertia (GearboxData f11; 0.01)
        let gb = if self.gb.inertia > 0.0 { self.gb.inertia } else { 0.01 };
        let mut a = [[0.0f64; 4]; 4];
        let mut add = |v: [f64; 4], inertia: f64| {
            for i in 0..4 {
                for j in 0..4 {
                    a[i][j] += v[i] * v[j] / inertia;
                }
            }
        };
        let (i_f, i_r) = ((iw[0] + iw[1]) as f64, (iw[2] + iw[3]) as f64);
        let epi = awd.epicyclic();
        let centre = awd.centre.unwrap_or_default();
        // u: the wheels rigid with the box output; i_root their inertia
        let (u, i_root, prim): ([f64; 4], f64, Option<[bool; 4]>) = if ty == 2 {
            let i_root = i_f + i_r + (gb + ie) as f64;
            if centre.kind != crate::evophys::DiffKind::Spool {
                match epi {
                    Some(r) => add([-1.0 / r, -1.0 / r, 1.0, 1.0], i_f / (r * r) + i_r),
                    None => add([-1.0, -1.0, 1.0, 1.0], i_f + i_r),
                }
            }
            add([1.0, -1.0, 0.0, 0.0], i_f);
            add([0.0, 0.0, 1.0, -1.0], i_r);
            ([1.0; 4], i_root, None)
        } else {
            // the table clutches still locked (clutch +5): all four at init
            // (FUN_1422e3e00), less the fronts of an AWD (3) / the rears of
            // an AWDF (4); every step FUN_1422e99a0 opens each clutch the
            // data switched on (one with controllers), whichever wheel
            let by_type = if ty == 3 { [false, false, true, true] } else { [true, true, false, false] };
            let mut locked = by_type;
            for c in awd.clutches.iter().filter(|c| c.pos < 4 && !c.ctrl.is_empty()) {
                locked[GAME_IX[c.pos as usize]] = false;
            }
            // none left on the box output (the AWDFs' second performance
            // mode switches the front clutches on too): keep the type's
            // pair on it, as this solver keeps no box speed of its own
            if !locked.iter().any(|&l| l) {
                locked = by_type;
            }
            let mut u = [0.0f64; 4];
            let mut i_root = (gb + ie) as f64;
            for k in 0..4 {
                if locked[k] {
                    u[k] = 1.0;
                    i_root += iw[k] as f64;
                } else {
                    let mut e = [0.0f64; 4];
                    e[k] = 1.0;
                    add(e, iw[k] as f64);
                }
            }
            // a pair both on the box output: its axle diff's difference mode
            for (l, r) in [(0usize, 1usize), (2, 3)] {
                if locked[l] && locked[r] {
                    let mut v = [0.0f64; 4];
                    (v[l], v[r]) = (1.0, -1.0);
                    add(v, (iw[l] + iw[r]) as f64);
                }
            }
            (u, i_root, Some(locked))
        };
        add(u, i_root);

        // ---- the clutches (FUN_1422e99a0), one after the other as the
        // game: last step's torque goes on, then the next is worked out
        // from the speeds as they stand
        // (and a car's script on its wheels: the T-180 Fumee's shaft turbines)
        let mut tau: [f64; 4] = std::array::from_fn(|k| (spin[k].tau + self.script_tq[k]) as f64);
        let mut t_root = t_axle as f64;
        if let Some(prim) = prim {
            let inp = self.ctrl_inputs();
            let on: Vec<usize> = (0..4).filter(|&k| prim[k]).collect();
            let mut w_root = on.iter().map(|&k| self.c[k].omega).sum::<f32>() / on.len() as f32;
            let n = awd.clutches.len();
            let cl = &mut self.awd.as_mut().unwrap().clutches;
            // EVOVIEW_AWD_CLUTCH_DBG=sim: every clutch reads the box output's
            // speed as it was before any of them acted (diagnostic; the
            // game's FUN_1422e99a0 goes through them one after the other in
            // wheel order, FL FR RL RR, each seeing the ones before it);
            // =rev: the table in reverse
            let dbg = crate::envc::var("EVOVIEW_AWD_CLUTCH_DBG").unwrap_or_default();
            let w_root0 = w_root;
            let mut order: Vec<usize> = (0..n).collect();
            order.sort_by_key(|&i| cl[i].pos);
            if dbg == "rev" {
                order.reverse();
            }
            for i in order {
                let pos = cl[i].pos as usize;
                // only a clutch with controllers is switched on (clutch
                // +4); two such entries for one wheel: the later steps it.
                // A wheel kept on the box output (the fallback above) keeps
                // its clutch locked
                if pos > 3 || cl[i].ctrl.is_empty() || cl[i + 1..].iter().any(|c| c.pos as usize == pos && !c.ctrl.is_empty()) {
                    continue;
                }
                let k = GAME_IX[pos];
                if prim[k] {
                    continue;
                }
                let c = &mut cl[i];
                tau[k] += c.torque as f64;
                t_root -= c.torque as f64;
                let w_k = self.c[k].omega + c.torque * dt / iw[k];
                w_root -= c.torque * dt / i_root as f32;
                c.lock = c.ctrl.step(&inp).max(0.0);
                let dw = if dbg == "sim" { w_root0 - w_k } else { w_root - w_k };
                let target = c.lock * dw / (dw.abs() + 1.0);
                c.torque = if awd_clutch_sept() {
                    target
                } else {
                    c.torque + (target.clamp(-c.lock, c.lock) - c.torque).clamp(-3000.0 * dt, 3000.0 * dt)
                };
            }
        }

        // ---- engine and ground torques, the tyres implicit
        let mut m = [[0.0f64; 4]; 4];
        let mut b = [0.0f64; 4];
        let h = dt as f64;
        for i in 0..4 {
            for j in 0..4 {
                m[i][j] = h * a[i][j] * spin[j].g as f64 + if i == j { 1.0 } else { 0.0 };
                b[i] += h * a[i][j] * tau[j];
            }
            b[i] += h * u[i] * t_root / i_root;
        }
        let d = solve4(m, b);
        let mut om: [f64; 4] = std::array::from_fn(|k| self.c[k].omega as f64 + d[k]);
        // brakes and rolling resistance: against each wheel's turning,
        // through the same modes, and never past a standstill
        let tb: [f64; 4] = std::array::from_fn(|k| -(spin[k].brake as f64) * if om[k] > 0.0 { 1.0 } else if om[k] < 0.0 { -1.0 } else { 0.0 });
        for i in 0..4 {
            let db: f64 = (0..4).map(|j| h * a[i][j] * tb[j]).sum();
            let hold = spin[i].brake as f64 * h * a[i][i];
            let new = om[i] + db;
            om[i] = if spin[i].brake > 0.0 && (om[i].abs() <= hold || new * om[i] < 0.0) { 0.0 } else { new };
        }
        for k in 0..4 {
            self.c[k].omega = om[k] as f32;
        }

        // ---- the diffs' locks (FUN_1422e9300 the controllers'). The
        // rear controller's output is the rear diff's preload and, as the
        // game writes it (+0xb70 and +0x9c8), the front's too; a diff
        // whose own controller exists (+0x188 of the diff) drops its ramps.
        let (lo, maxb) = (self.lock_out, self.lock_max_between);
        let ramp = |df: &crate::evophys::Diff, t: f32| if t > 0.0 { df.power * t } else { (df.coast * t).abs() };
        // the game's Torsen (types 2 / 3): the two sides' torque
        // difference, up to bias x the smaller of the two
        let cap = |df: &crate::evophys::Diff, t: f32, ta: f32, tb: f32, pre: Option<f32>, own: bool| -> f32 {
            match df.kind {
                crate::evophys::DiffKind::Spool => f32::INFINITY,
                crate::evophys::DiffKind::Tbr => (ta.abs().min(tb.abs()) * if t > 0.0 { df.tbr_power } else { df.tbr_coast }).min((ta - tb).abs()),
                // TorqueVectoring: open but for the left / right lock
                // controllers' clutches (none in the data); as a centre the
                // game's FUN_1422e8720 has no case for it at all
                crate::evophys::DiffKind::Vector if !crate::evophys::diff_types_old() => 0.0,
                _ => match pre {
                    Some(c) if own => c,
                    Some(c) => ramp(df, t) + c,
                    None => ramp(df, t) + df.preload,
                },
            }
        };
        let rear_out = if ty == 4 { None } else { lo[2].map(|c| if maxb { c.max(ramp(&self.diff, t_axle)) } else { c }) };
        let front_out = if ty == 3 { None } else { lo[0] };
        // what the Torsens read: each tyre's feedback torque (tyre+0x410,
        // 20261209 +0x460), brake and rolling resistance included;
        // EVOVIEW_TORSEN_FX=1: the ground torque alone, as first ported
        let tw: [f32; 4] = std::array::from_fn(|k| if crate::evophys::torsen_fx() { tau[k] as f32 } else { self.c[k].t_ground });
        // the centre's front_share: what the axle diffs' ramps see
        let s = if ty == 2 && epi.is_some() { awd.front_share } else if ty == 4 { 1.0 } else { 0.0 };
        if ty != 4 {
            let df = awd.rear.unwrap_or_default();
            let l = cap(&df, t_axle * (1.0 - s), tw[3], tw[2], rear_out, true) * diff_scale();
            couple(&mut self.c, &[3], &[2], &iw, l * 0.5, dt);
        }
        if ty != 3 {
            let df = awd.front.unwrap_or_default();
            let l = cap(&df, t_axle * s, tw[1], tw[0], rear_out.or(front_out), front_out.is_some()) * diff_scale();
            couple(&mut self.c, &[1], &[0], &iw, l * 0.5, dt);
        }
        if ty == 2 {
            // the centre: its controller is its preload, on top of the ramps
            let l = cap(&centre, t_axle, tw[0] + tw[1], tw[2] + tw[3], lo[1], false);
            match epi {
                // the lock torque sits between the two outputs
                Some(r) if l.is_finite() => {
                    let r = r as f32;
                    let sp = (self.c[2].omega + self.c[3].omega - self.c[0].omega - self.c[1].omega) * 0.5;
                    let lim = l * (1.0 + 1.0 / r) * dt / ((iw[0] + iw[1]) / (r * r) + iw[2] + iw[3]);
                    let dr = (-sp / (1.0 + 1.0 / r)).clamp(-lim, lim);
                    for k in 0..4 {
                        self.c[k].omega += if k < 2 { -dr / r } else { dr };
                    }
                }
                _ => couple(&mut self.c, &[0, 1], &[2, 3], &iw, l * 0.5, dt),
            }
        }
        // EVOVIEW_AWD_DBG=1: wheel speeds, ground torques and the clutches
        // every 0.1 s
        if crate::envc::var_os("EVOVIEW_AWD_DBG").is_some() && (self.t / 0.1).floor() != ((self.t - dt) / 0.1).floor() {
            eprintln!("AWD t {:.2} v {:.1} type {ty} T {t_axle:.0} ie {ie:.1} w [FR FL RR RL] {:?} tau {:?} clutches (pos lock torque) {:?}",
                self.t, self.speed() * 3.6, self.c.map(|c| (c.omega * 10.0).round() / 10.0), tw.map(|t| t.round()),
                self.awd.as_ref().map(|a| a.clutches.iter().map(|c| (c.pos, c.lock.round(), c.torque.round())).collect::<Vec<_>>()));
        }
        for k in 0..4 {
            if let (Some((sr, vl, fz, surf)), Some(d), Some(th)) = (spin[k].flat, self.therm_data[k / 2].as_ref(), self.therm[k].as_mut()) {
                th.flat_spot(d, self.c[k].omega, sr, vl, fz, surf, dt);
            }
        }
    }
}

/// Torque up to `max` (N m) between two groups of wheels, enough to bring
/// their mean speeds together this step: T = dw / (dt (1/Ia + 1/Ib)). Every
/// wheel of a group changes by the same amount (its own diff keeps the
/// split within the group).
fn couple(c: &mut [Corner; 4], a: &[usize], b: &[usize], iw: &[f32; 4], max: f32, dt: f32) {
    if max <= 0.0 || a.is_empty() || b.is_empty() {
        return;
    }
    let mean = |s: &[usize], c: &[Corner; 4]| s.iter().map(|&k| c[k].omega).sum::<f32>() / s.len() as f32;
    let ia: f32 = a.iter().map(|&k| iw[k]).sum();
    let ib: f32 = b.iter().map(|&k| iw[k]).sum();
    let dw = mean(a, c) - mean(b, c);
    let t = (dw / (dt * (1.0 / ia + 1.0 / ib))).clamp(-max, max);
    for &k in a {
        c[k].omega -= t * dt / ia;
    }
    for &k in b {
        c[k].omega += t * dt / ib;
    }
}

/// Another car's wake (the game's SlipStream, one per car at car+0x8ce0,
/// 20261209 +0x8ae8; reset FUN_1423f9500, update FUN_1423f9520 after each
/// step with the car's body position and velocity): where the car is, its
/// velocity, and its AeroData f1 slip_gain_mult (`gain`, SlipStream+0x44)
/// and f2 speed_factor_mult (`speed`, +0x40).
#[derive(Clone, Copy, Debug)]
pub struct Wake {
    pub pos: Vec3,
    pub vel: Vec3,
    pub gain: f32,
    pub speed: f32,
}

/// EVOVIEW_SLIP_MULTS_OFF=1: every wake as evoview had it before the
/// AeroData multipliers (gain 1, length speed x 0.5)
fn slip_mults_off() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_SLIP_MULTS_OFF").is_ok_and(|v| v != "0"))
}

impl Wake {
    /// How deep `at` sits in this wake, 0..gain (FUN_1423f9390, 20261209
    /// FUN_14268b3b0): the wake runs len = |v| x 0.5 x speed_factor_mult
    /// back from the car (SlipStream+0x54 = |v| x +0x58 x +0x40; +0x58 is
    /// 0.5 after the reset, Car::setSlipStreamEffects, which would change
    /// it, has no caller in either build) along -v (+0x48); inside it,
    /// with cos = the direction to `at` against -v over 0.3, it is
    /// (1 - d / len) x (cos - 0.3) / 0.7 x slip_gain_mult
    pub fn at(&self, at: Vec3) -> f32 {
        let (gain, speed) = if slip_mults_off() { (1.0, 1.0) } else { (self.gain, self.speed) };
        let sp = self.vel.length();
        let len = sp * 0.5 * speed;
        let rel = at - self.pos;
        let d = rel.length();
        if sp > 0.1 && d > 1e-3 && d < len {
            let cos = rel.dot(-self.vel / sp) / d;
            if cos > 0.3 {
                return (1.0 - d / len) * (cos - 0.3) / 0.7 * gain;
            }
        }
        0.0
    }
}

/// The air-density factor's driver at `at` among `wakes` (FUN_14223afb0):
/// min over the wakes of clamp(1 - wake x car+0x9210, 0, 1), 1 with none;
/// the density is then rho x (m + (1 - m) x 0.75 / car+0x9210), and
/// car+0x9210 is 1 (its ctor; only the uncalled setSlipStreamEffects writes
/// it, also 1), so rho x (0.75 + 0.25 m): at most 25 % off the drag and
/// the downforce alike
pub fn wake_factor(wakes: &[Wake], at: Vec3) -> f32 {
    wakes.iter().fold(1.0f32, |m, w| m.min((1.0 - w.at(at)).clamp(0.0, 1.0)))
}

/// EVOVIEW_RIG_DIFF_SCALE: diagnostic multiplier on the diff's lock torque
/// EVOVIEW_AXLE_DIFF_OLD=1: the 2WD axle diff as evoview had it - each
/// driven wheel's spin on the tyre's inertia plus half the engine's
/// reflected one, then a speed-equalising impulse clamped to the lock
/// (`axle_pair_old`). The game (default): `axle_pair`.
pub fn axle_diff_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AXLE_DIFF_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_PAIR_HOLD_OLD=1: the driven pair keeps the diff's kick while
/// both brakes hold it at a standstill (the game zeroes it, FUN_1425464e0).
/// The wheel spin step. The game's is explicit (20261209: the undriven
/// wheel's FUN_1426273f0, the driven pair's rigid update FUN_142540a90 and
/// diff FUN_142548dc0; 20260907 FUN_142375a50 / FUN_1422dee80 /
/// FUN_1422e7180): w += dt x feedbackTorque / I, the feedback torque
/// (tyre+0x460, 20260907 +0x410, written by the tyre step FUN_142624350 /
/// FUN_142372970) -Fx R - max(handbrake, ABS x brake) x sign(w) + the
/// rolling resistance (against the spin) + the motor's, sign(0) = 0, all
/// at the spin the step started with. An undriven wheel latches when its
/// spin changes sign over the step (tyre+0x3f8) and is then zeroed; the
/// latch is checked first each step (FUN_1426274f0) and kept while
/// |Fx R| <= max(handbrake, ABS x brake) and |w| < 1 rad/s. A driven
/// wheel latches when its spin has changed sign since the last step and
/// the patch's speed is under 1 m/s (20260907 FUN_142372970's driven
/// branch), is never zeroed alone, and the pair is zeroed or let go after
/// the diff (FUN_1425464e0). evoview's own step (EVOVIEW_SPIN=implicit):
/// the tyre's slope d(Fx R)/dw taken implicitly, the brake as a Coulomb
/// hold after the tyre's torque. Default: the game's at the game's 3 ms
/// step (EVOVIEW_RIG_SUB=1), evoview's at its 1.5 ms substeps.
/// sign with sign(0) = 0, as the game's spin step takes it
fn sgn0(w: f32) -> f32 {
    if w > 0.0 {
        1.0
    } else if w < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// One corner's tyre and wheel step as the rig took it (onestepxc): the
/// state it started from, what it read and what it wrote.
#[derive(Clone, Copy, Debug, Default)]
pub struct TyreRec {
    pub t: f32,
    pub sub: usize,
    pub k: usize,
    pub on_ground: bool,
    pub driven: bool,
    /// start: spin, relaxed slip (tan alpha, ratio), latch, the spin the
    /// latch compares with
    pub w0: f32,
    pub ta0: f32,
    pub sr0: f32,
    pub latch0: bool,
    pub w_prev0: f32,
    /// read: the patch's speed along / across the wheel, the rolling
    /// radius, the load, the relaxation lengths, the radial rate, the
    /// brake (max(handbrake, ABS x brake)), rolling resistance, drive
    /// torque, the wheel's inertia (with the engine's share), dt
    pub vl: f32,
    pub vt: f32,
    pub re: f32,
    pub fz: f32,
    pub lx: f32,
    pub ly: f32,
    pub k_rad: f32,
    pub brake: f32,
    pub rr: f32,
    pub drive: f32,
    pub iw: f32,
    pub dt: f32,
    /// the model's forces and peaks (Dx, Dy per N) before the low-speed
    /// blend, and after it
    pub fx_m: f32,
    pub fy_m: f32,
    pub dx: f32,
    pub dy: f32,
    pub fx: f32,
    pub fy: f32,
    /// written: relaxed slip, the spin before the diff (an undriven wheel's
    /// final), the latch, the feedback torque
    pub ta1: f32,
    pub sr1: f32,
    pub w1: f32,
    pub latch1: bool,
    pub t_fb: f32,
}

pub fn spin_game() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| match crate::envc::var("EVOVIEW_SPIN").ok().as_deref() {
        Some("game") => true,
        Some("implicit") => false,
        _ => sub_n() == 1,
    })
}

/// EVOVIEW_CTRL_SUBSTEP_OLD=1: the DynCtrl controllers on every substep
fn ctrl_substep_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_CTRL_SUBSTEP_OLD").is_ok_and(|v| v != "0"))
}

/// One corner's tyre force on the hub: the moment about the hub's centre of
/// the road-plane force `f_road` and the load `f_load`, both at `r` from it,
/// split between the hub and the chassis as the game's tyre force mode 2
/// does (FUN_14261c810): on a `driven` wheel the road force's moment about
/// the wheel frame's x (`spin`, unit) goes on the chassis, the rest (and
/// all of an undriven wheel's) on the hub. Returns (hub, chassis).
pub(crate) fn hub_moment_split(r: Vec3, f_road: Vec3, f_load: Vec3, spin: Vec3, driven: bool) -> (Vec3, Vec3) {
    let t_road = r.cross(f_road);
    let t_load = r.cross(f_load);
    if driven {
        let mx = spin * spin.dot(t_road);
        (t_load + t_road - mx, mx)
    } else {
        (t_load + t_road, Vec3::ZERO)
    }
}

/// One engine step's auto-blip, as the rig worked it out (blipxc).
#[derive(Clone, Copy, Debug)]
pub(crate) struct BlipRec {
    pub kmh: f32,
    /// the running change's target gear
    pub change_to: Option<i32>,
    /// ms since the downshift request that set the blip's clock
    pub since_ms: Option<f32>,
    /// the auto-blip assist as the car had it (the player's, or a bot's)
    pub assist: bool,
    /// the car's gas before the blip, and the blip's raise (None: none)
    pub gas: f32,
    pub blip: Option<f32>,
}

/// What `hub_moment_split` was given and gave on one corner (squatxc).
#[derive(Clone, Copy, Debug)]
pub(crate) struct SplitRec {
    pub k: usize,
    pub hub: Vec3,
    /// the hub body's rotation (the rods' hub; the chassis' off them)
    pub rot: Mat3,
    pub spin: Vec3,
    pub at: Vec3,
    pub f_road: Vec3,
    pub f_load: Vec3,
    /// the split taken as driven (after hub_torque_old and m2_held_hub)
    pub driven: bool,
    /// the game's driven flag (tyre+0x8d8: the drivetrain drives it)
    pub game_driven: bool,
    /// braked, its spin exactly 0 at the step's start, the car at 1 m/s or less
    /// (held at a standstill)
    pub held: bool,
    /// the wheel's brake torque (max(handbrake, ABS x brake)) and the
    /// patch's Fx x the rolling radius (N m)
    pub brake: f32,
    pub fx: f32,
    pub t_hub: Vec3,
    pub t_chassis: Vec3,
}

/// EVOVIEW_HUB_TORQUE_GAME=0: the hub takes a driven wheel's whole moment
/// (the force at the contact), as before. Default: the game's split (tyre
/// force mode 2, FUN_14261c810): a driven wheel's moment about its spin
/// axis goes on the chassis (but see m2_held_hub)
fn hub_torque_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_HUB_TORQUE_GAME").is_ok_and(|v| v == "0"))
}

/// (diagnostic) EVOVIEW_M2_DIAG=vc: a driven hub's patch speed with the
/// hub's own rate about its spin axis replaced by the chassis' (the moment
/// about that axis goes on the chassis in mode 2): the Mini JCW 1990 then
/// settles on its brakes with the game's routing (see m2_held_hub)
fn m2_diag_vc() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_M2_DIAG").is_ok_and(|v| v == "vc"))
}

/// A driven wheel held at a standstill (braked - max(handbrake, ABS x
/// brake) > 0 - with its spin exactly 0 at the step's start, the car's
/// speed 1 m/s or less, the bound the game's driven-pair hold FUN_1425464e0
/// uses: the brake holds it - the implicit spin's Coulomb hold, the game
/// spin's latch, or the driven pair zeroed) keeps its road force's whole
/// moment on its hub, as an undriven wheel does (default); EVOVIEW_M2_HELD
/// =game: the game's mode-2 routing for it too (the part about the spin
/// axis on the chassis).
///
/// NOT the game's: the game's split (20261209 FUN_14261c810, 20260907
/// FUN_14236b1e0) asks only tyre+0xaa8 (mode, 2 from the Car ctor) and
/// tyre+0x8d8 (driven, written only by the drivetrain init FUN_1422e3430
/// from the traction type), never the brake or the latch, and the game
/// puts the brake torque on no body at all - it lives in the scalar spin
/// (FUN_142624350 / FUN_14261ca80 call the suspension only for the load,
/// vt+0x20, the aligning moment, vt+0x28, and this split, vt+0xc8). Why
/// the departure: the patch's speed is the hub body's point velocity at the
/// contact (susp vt+0x18), so it includes the hub's own rotation about the
/// spin axis, while in mode 2 the patch force's moment about that axis
/// goes on the chassis - the low-speed hold's viscous force no longer
/// damps that rotation. The rods leave a small solver residual there
/// (QuickStep at the game's 30 iterations: on the Mini's held front hubs
/// rms 0.0032 rad/s against the chassis, 0.00065 with the moment on the
/// hub; 0.00033 at 100 iterations), and through the patch it drives an
/// 11.5 Hz mode of the held car (body surge and yaw, the rear trailing
/// arms fore-aft) on the Mini JCW 1990 - the shortest upright of the
/// fleet's double wishbone fronts, 122 mm between its ball joints (next
/// SF-25 199) - that grows (restxc: slope tau -3 s). EVOVIEW_RIG_QS_ITERS=100, EVOVIEW_M2_DIAG=vc or this rule each
/// settle it. Only a car at a standstill on its brakes is affected; a
/// rolling wheel, or one locked by its brake while the car moves, is the
/// game's.
fn m2_held_hub() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| !crate::envc::var("EVOVIEW_M2_HELD").is_ok_and(|v| v == "game"))
}

/// EVOVIEW_DRIVEN_LATCH_OLD=1: a driven wheel keeps its lock latch on the
/// undriven wheel's test (the brake holds |Fx R|, |w| < 1) as before; the
/// game's keep test (FUN_1426274f0) clears it on a driven wheel
fn driven_latch_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_DRIVEN_LATCH_OLD").is_ok_and(|v| v != "0"))
}

pub fn pair_hold_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_PAIR_HOLD_OLD").is_ok_and(|v| v != "0"))
}

/// evoview's old 2WD axle diff: `om_l` / `om_r` the wheels after their own
/// spin step on `iw` (the tyre plus half the engine's reflected inertia),
/// equalised by an impulse clamped to +- `lock` / 2 on each.
pub(crate) fn axle_pair_old(lock: f32, om_l: f32, om_r: f32, iw: f32, dt: f32) -> (f32, f32) {
    let need = (om_l - om_r) * iw / dt;
    let td = need.clamp(-lock, lock) * 0.5;
    (om_l - td * dt / iw, om_r + td * dt / iw)
}

/// The game's 2WD axle diff (20261209: the driveline step FUN_142547d40
/// calls the diff FUN_142548dc0, 20260907 FUN_1422e7180). The box output
/// and both shafts move together on the engine's and both tyres' torques
/// (the rigid update FUN_142540a90, every inertia summed: here `m`, the
/// mean of the two wheels after their spin step on the tyre's inertia plus
/// half the engine's). The diff then moves the shafts apart, on the two
/// wheel shafts' inertia alone (I_l + I_r, shaft+0x10 - no engine in it),
/// by FUN_14254b0f0: w_r += dt L / (I_l + I_r), w_l -= the same, then w_l +=
/// dt (T_l - T_r) / (I_l + I_r), w_r -= the same, T the tyres' feedback
/// torques. Here the open part is `d_open`, the two wheels' difference
/// after the same spin step on the tyre's inertia alone (the tyre's slope
/// implicit, as the rig's spin step is), and the lock goes on explicitly:
/// - LSD (case 0) and EpicyclicLSD (case 4): L = lock x dw / (|dw| + 0.01),
///   dw the difference the step started with (`d0`); rigid instead (both
///   shafts to the box's speed, `m`) when |w_r - w_box| < 0.1, |dw| < 0.1
///   and |T_l - T_r| <= lock (DAT_1460386e0 0.1, DAT_14603e910 0.01).
/// - spool (case 1): rigid.
/// - Torsen (cases 2 / 3): L = |T_l - T_r| x sign(dw) clamped to +- bias x
///   min(|T_l|, |T_r|) (= sign(dw) x `lock`, `Diff::lock_dw`), never rigid.
/// - torque vectoring (case 5, no stock car's data drives it): open here.
/// (The game's EpicyclicLSD applies through FUN_14254b470, weighted by its
/// front share; no car has one as its 2WD axle diff.)
#[allow(clippy::too_many_arguments)]
pub(crate) fn axle_pair(kind: crate::evophys::DiffKind, lock: f32, m: f32, d_open: f32, d0: f32, tl: f32, tr: f32, it: f32, dt: f32) -> (f32, f32) {
    use crate::evophys::DiffKind;
    let l = match kind {
        DiffKind::Spool => return (m, m),
        DiffKind::Lsd | DiffKind::EpiLsd => {
            if (0.5 * d0).abs() < 0.1 && d0.abs() < 0.1 && (tl - tr).abs() <= lock {
                return (m, m);
            }
            d0 / (d0.abs() + 0.01) * lock
        }
        DiffKind::Tbr => if d0 > 0.0 { lock } else if d0 < 0.0 { -lock } else { 0.0 },
        DiffKind::Vector => 0.0,
    };
    let k = dt * l / (2.0 * it);
    (m + 0.5 * d_open - k, m - 0.5 * d_open + k)
}

fn diff_scale() -> f32 {
    static V: std::sync::OnceLock<f32> = std::sync::OnceLock::new();
    *V.get_or_init(|| env_t("EVOVIEW_RIG_DIFF_SCALE", 1.0))
}

/// One scripted run of `stick_test`.
struct StickRun {
    name: &'static str,
    kmh: f32,
    secs: f32,
    /// the stick over the run's time, -1 right .. +1 left
    stick: fn(f32) -> f32,
    /// a slide to start from: the body's slip angle (deg, nose left of the
    /// path) and yaw rate (rad/s, + left)
    slide: Option<(f32, f32)>,
    /// the throttle over the run's time (None: hold the speed)
    throttle: fn(f32) -> Option<f32>,
    aids: bool,
}

/// `EVOVIEW_RIG_PAD=1 EVOVIEW_RIG_STICK=1 --drive-test 1`: a gamepad stick,
/// scripted, on the flat pad - there is no human with a pad in a test run.
/// Each trace is driven three ways: the raw stick (stick x full lock, what a
/// pad is without help), the keyboard's path (rate limit + speed-scaled
/// lock) and the pad assist (padassist.rs). Per run: the front tyres' slip
/// against their peak, yaw rate, lateral g, the body's slip angle and
/// whether the car spun (body slip past 45 deg).
/// EVOVIEW_STICK_TRACE=<run name>: that run's assist trace every 0.1 s.
pub fn stick_test(rc: &mut RigCar) {
    use crate::padassist::{Assist, Params};
    let g = flat_pad();
    rc.auto_box = true;
    let base = rc.pad_assist.p;
    let (aids0, tc0) = (rc.abs_on, rc.tc_on);
    // every run on the same tyres: their temperatures as the test found them
    let therm0 = rc.therm.clone();
    #[derive(Clone, Copy)]
    enum Mode {
        Raw,
        Keys,
        Pad(Params),
        /// the arrow keys through the pad's assist
        KeysPad(Params),
    }
    let modes = stick_modes(base).into_iter().map(|(n, p)| (n, Mode::Pad(p)));
    let modes: Vec<(&str, Mode)> = [("raw stick", Mode::Raw), ("keyboard", Mode::Keys)].into_iter().chain(modes)
        .chain([("keys+assist", Mode::KeysPad(base))]).collect();
    fn step_in(t: f32) -> f32 {
        if t >= 0.5 { 1.0 } else { 0.0 }
    }
    // a thumb's slalom: 0.5 Hz, pushed to the stops
    fn slalom(t: f32) -> f32 {
        ((t * std::f32::consts::PI).sin() * 1.6).clamp(-1.0, 1.0)
    }
    fn hands_off(_: f32) -> f32 {
        0.0
    }
    // the panic catch: full opposite stick for a second, then let go
    fn overcorrect(t: f32) -> f32 {
        if (0.15..1.15).contains(&t) { -1.0 } else { 0.0 }
    }
    // a thumb's twitch: a third of the stick for 0.4 s
    fn twitch(t: f32) -> f32 {
        if (0.5..0.9).contains(&t) { 0.33 } else { 0.0 }
    }
    // a corner exit: full stick, flat out from 1.5 to 3 s (aids off), then
    // a lift and hands off
    fn exit(t: f32) -> f32 {
        if (0.5..3.0).contains(&t) { 1.0 } else { 0.0 }
    }
    fn hold(_: f32) -> Option<f32> {
        None
    }
    fn trail(_: f32) -> Option<f32> {
        Some(0.15)
    }
    fn exit_thr(t: f32) -> Option<f32> {
        Some(if (1.5..3.0).contains(&t) { 1.0 } else { 0.2 })
    }
    // EVOVIEW_STICK_SLIDE="deg,rad/s": the slide runs' start
    let sl = crate::envc::var("EVOVIEW_STICK_SLIDE").ok().and_then(|s| { let (a, b) = s.split_once(',')?; Some((a.trim().parse::<f32>().ok()?, b.trim().parse::<f32>().ok()?)) }).unwrap_or((15.0, 0.5));
    // ... and one past most cars' lock within a few tenths
    let big = (25.0, 0.8);
    let runs = [
        StickRun { name: "step100", kmh: 100.0, secs: 5.0, stick: step_in, slide: None, throttle: hold, aids: true },
        StickRun { name: "step200", kmh: 200.0, secs: 5.0, stick: step_in, slide: None, throttle: hold, aids: true },
        StickRun { name: "twitch200", kmh: 200.0, secs: 3.0, stick: twitch, slide: None, throttle: hold, aids: true },
        StickRun { name: "slalom100", kmh: 100.0, secs: 8.0, stick: slalom, slide: None, throttle: hold, aids: true },
        StickRun { name: "slalom160", kmh: 160.0, secs: 8.0, stick: slalom, slide: None, throttle: hold, aids: true },
        StickRun { name: "slide-handsoff", kmh: 100.0, secs: 6.0, stick: hands_off, slide: Some(sl), throttle: trail, aids: true },
        StickRun { name: "slide-overcorrect", kmh: 100.0, secs: 6.0, stick: overcorrect, slide: Some(sl), throttle: trail, aids: true },
        StickRun { name: "bigslide-handsoff", kmh: 100.0, secs: 6.0, stick: hands_off, slide: Some(big), throttle: trail, aids: true },
        StickRun { name: "bigslide-overcorrect", kmh: 100.0, secs: 6.0, stick: overcorrect, slide: Some(big), throttle: trail, aids: true },
        StickRun { name: "exit-power", kmh: 70.0, secs: 7.0, stick: exit, slide: None, throttle: exit_thr, aids: false },
    ];
    // EVOVIEW_STICK_ONLY=<name,name>: just those runs
    let only = crate::envc::var("EVOVIEW_STICK_ONLY").ok();
    let trace = crate::envc::var("EVOVIEW_STICK_TRACE").ok();
    println!("STICK car {} lock {:.1} deg, front peak slip {:.2} deg at rest; assist {:?}", rc.source(), rc.max_steer.to_degrees(), rc.front_peak_slip().to_degrees(), base);
    for sc in &runs {
        if only.as_ref().map_or(false, |o| !o.split(',').any(|n| n == sc.name)) {
            continue;
        }
        println!("STICK {} ({:.0} km/h{}):", sc.name, sc.kmh, sc.slide.map_or(String::new(), |s| format!(", from a {:.0} deg slide yawing {:+.1} rad/s", s.0, s.1)));
        for (mname, mode) in &modes {
            let mut acc = 0.0;
            rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
            rc.therm = therm0.clone();
            rc.abs_on = aids0 && sc.aids;
            rc.tc_on = tc0 && sc.aids;
            rc.pad_assist = Assist::new(match mode {
                Mode::Pad(p) | Mode::KeysPad(p) => *p,
                _ => Params { on: false, ..base },
            });
            for _ in 0..(1.0 / DT) as usize {
                rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
            }
            let v0 = sc.kmh / 3.6;
            rc.roll(v0);
            let mut i_err = 0.0f32;
            let mut drive = |rc: &mut RigCar, stick: f32, thr: Option<f32>, acc: &mut f32| {
                let err = v0 - rc.v.length();
                i_err = (i_err + err * DT).clamp(-2.0, 2.0);
                let throttle = thr.unwrap_or((0.3 + err * 0.4 + i_err * 0.3).clamp(0.0, 1.0));
                let c = match mode {
                    // the arrow keys: all or nothing
                    Mode::Keys => Controls { throttle, steer: if stick.abs() > 0.3 { stick.signum() } else { 0.0 }, ..Default::default() },
                    Mode::KeysPad(_) => Controls { throttle, steer: if stick.abs() > 0.3 { stick.signum() } else { 0.0 }, pad: true, ..Default::default() },
                    _ => Controls { throttle, steer: stick, analog: true, pad: true, ..Default::default() },
                };
                rc.step(&c, DT, &g, acc);
            };
            // a second straight at speed, then the slide if there is one
            for _ in 0..(1.0 / DT) as usize {
                drive(rc, 0.0, None, &mut acc);
            }
            if let Some((beta, r)) = sc.slide {
                rc.v = Quat::from_axis_angle(rc.up(), -beta.to_radians()) * rc.v;
                rc.w = rc.up() * r;
            }
            let n = (sc.secs / DT) as usize;
            // peaks, the last 2 s' means, and when things happened
            let (mut a_pk, mut r_pk, mut ay_pk, mut beta_pk, mut st_pk) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
            let (mut a_sum, mut ay_sum, mut r_sum, mut cnt) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
            let (mut t_06, mut calm_since, mut spun, mut flips, mut beta_last) = (None::<f32>, None::<f32>, false, 0u32, 0.0f32);
            for i in 0..n {
                let t = i as f32 * DT;
                drive(rc, (sc.stick)(t), (sc.throttle)(t), &mut acc);
                let fz = rc.c[0].fz + rc.c[1].fz;
                let alpha = if fz > 0.0 { (rc.c[0].alpha.abs() * rc.c[0].fz + rc.c[1].alpha.abs() * rc.c[1].fz) / fz } else { 0.0 };
                let ratio = alpha / rc.front_peak_slip();
                let r = rc.w.dot(rc.up());
                let ay = rc.v.length() * r / G;
                let beta = (-rc.v.dot(rc.left())).atan2(rc.v.dot(rc.forward())).to_degrees();
                a_pk = a_pk.max(ratio);
                r_pk = r_pk.max(r.abs());
                ay_pk = ay_pk.max(ay.abs());
                beta_pk = beta_pk.max(beta.abs());
                st_pk = st_pk.max(rc.steer.abs());
                spun |= beta.abs() > 45.0;
                if beta * beta_last < 0.0 && beta.abs() > 0.5 {
                    flips += 1;
                }
                if beta.abs() > 0.5 {
                    beta_last = beta;
                }
                if t_06.is_none() && ay.abs() >= 0.6 {
                    t_06 = Some(t);
                }
                // settled: going straight (slip under 2 deg, yaw under 3 deg/s) for good
                if beta.abs() < 2.0 && r.abs() < 3f32.to_radians() {
                    calm_since.get_or_insert(t);
                } else {
                    calm_since = None;
                }
                if t >= sc.secs - 2.0 {
                    a_sum += ratio;
                    ay_sum += ay.abs();
                    r_sum += r.abs();
                    cnt += 1.0;
                }
                if trace.as_deref() == Some(sc.name) && matches!(mode, Mode::Pad(_)) && i % 33 == 0 {
                    println!("STICKTRACE {mname} t {t:5.2} stick {:+.2} steer {:+6.2} deg (limit {:5.2}, fade {:.2}, self {:+5.2}, catch {:.2}) v {:5.1} r {:+6.1} deg/s ay {:+.2} g beta {:+6.1} front alpha/peak {:.2} thr {:.2}",
                        (sc.stick)(t), rc.steer.to_degrees(), rc.pad_assist.dbg.0.to_degrees(), rc.pad_assist.dbg.1, rc.pad_assist.dbg.2.to_degrees(), rc.pad_assist.dbg.3, rc.v.length() * 3.6, r.to_degrees(), ay, beta, ratio, rc.thr);
                }
            }
            let stepped = sc.name.starts_with("step");
            println!("STICK   {mname:<12} front slip/peak max {a_pk:5.2} end {:5.2} | yaw max {:5.1} end {:5.1} deg/s | lat max {ay_pk:.2} end {:.2} g{} | body slip max {beta_pk:5.1} deg, {flips} swings | steer max {:5.1} deg | end {:5.1} km/h | {}{}",
                a_sum / cnt, r_pk.to_degrees(), (r_sum / cnt).to_degrees(), ay_sum / cnt,
                if stepped { format!(" | 0.6 g after {}", t_06.map_or("  -   ".to_string(), |t| format!("{:.2} s", t - 0.5))) } else { String::new() },
                st_pk.to_degrees(), rc.v.length() * 3.6,
                if spun { "SPUN" } else { "ok" },
                calm_since.filter(|_| !spun && !stepped && !sc.name.starts_with("slalom")).map_or(String::new(), |t| format!(", straight again at {t:.2} s")));
        }
    }
    rc.abs_on = aids0;
    rc.tc_on = tc0;
    rc.therm = therm0;
    rc.pad_assist = Assist::new(base);
}

/// The pad-assist variants `stick_test` compares.
fn stick_modes(base: crate::padassist::Params) -> Vec<(&'static str, crate::padassist::Params)> {
    use crate::padassist::Params;
    vec![
        // the slip limit and the filter alone
        ("limit only", Params { self_steer: 0.0, counter: -1.0, rear_guard: 0.0, ..base }),
        // + self-steer, yaw damping and the countersteer limit (the AGA set)
        ("no guard", Params { rear_guard: 0.0, ..base }),
        ("pad assist", base),
    ]
}

/// The rear rack's metres per radian for 4WS when the rods aren't modelled.
/// The game slides the rear tie rod by the controller's output with no sign
/// of its own (every suspension's slot 0x30), so the steer direction is the
/// geometry's, which evoview only has for double wishbones. The size is the
/// front's (linearSteerRodRatio x 57.3); the sign is the one that steers
/// the rears against the fronts at walking pace (10 km/h, 90 deg of wheel),
/// as every 4WS car in the game does on the road - the Temerario, whose
/// rods are modelled, comes out the same way.
fn fmt_pose(p: [(f32, f32, f32); 4]) -> String {
    p.map(|(x, c, t)| format!("({x:+.1}, {c:+.2}, {t:+.3})")).join(" ")
}

/// EVOVIEW_KIN_TABLE=0: the cars off the ODE rods turn their wheels by the
/// commanded angle with the setup's toe and camber and first-order bump
/// gains, as before
pub fn kin_table_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_KIN_TABLE").map_or(true, |v| v != "0"))
}

type KinTables = ([Option<Box<crate::suspkin::KinTab>>; 4], [f32; 4], [f32; 4], [f32; 2]);

/// Each wheel's yaw / camber table (RigCar::kin) for a car off the rods:
/// the linkage in the CG frame at the wheel (the data's points, mirrored
/// on x for a wheel at +x as rigwish.rs does), the rack's offset for the
/// toe (FUN_142413050: sign(hub x) x sign(the rod's hub end z) x
/// toeOutLinear) and its metres per steer radian (linearSteerRodRatio x
/// 57.3 - 0.003 when 0 - turning the wheel the commanded way; the rears
/// their own rack per radian, for 4WS and damage).
fn kin_tables(p: &crate::carphys::Physics, centres: &[Vec3; 4], cg_local: Vec3, x_rest: [f32; 4], on: bool) -> KinTables {
    let mut out: KinTables = (Default::default(), [0.0; 4], [0.0; 4], [0.0; 2]);
    if !on || !kin_table_on() || p.ac1.is_some() {
        return out;
    }
    let rod = if p.rod_ratio == 0.0 { 0.003 } else { p.rod_ratio.abs() };
    for k in 0..4 {
        let ax = k / 2;
        let Some(def) = p.geo[ax].kin.as_deref() else { continue };
        let href = centres[k] - cg_local;
        let def = if href.x > 0.0 { def.mirrored() } else { def.clone() };
        let side = def.tie_hub().map_or(1.0, |h| if h.z < 0.0 { -1.0 } else { 1.0 });
        let sgn = |x: f32| if x > 0.0 { 1.0 } else if x < 0.0 { -1.0 } else { 0.0 };
        let lin = p.design_align(k).1;
        let toe_x = sgn(href.x) * side * lin;
        // the front racks reach the lock; the rears the toe and a bent rod
        let lock = p.steer_lock_deg.max(1.0) / p.steer_ratio.abs().max(1.0);
        let smax = if ax == 0 { rod * (lock * 1.5).max(30.0) } else { 0.02 } + toe_x.abs() + 0.01;
        // travel from the design point: the car rests x_static - x_ref off it
        let ys = x_rest[k];
        let Some(tab) = crate::suspkin::KinTab::build(&def, -href, ys - 0.15, ys + 0.15, 0.005, smax, 61) else { continue };
        if tab.rpr.abs() < 1e-5 {
            continue;
        }
        out.1[k] = toe_x;
        out.2[k] = if ax == 0 { rod * 57.29578 * sgn(tab.rpr) } else { tab.rpr };
        out.0[k] = Some(Box::new(tab));
    }
    out.3 = [0, 1].map(|ax| p.align_design[ax].map_or(p.geo[ax].static_camber, |a| a.0).to_radians());
    out
}

fn four_ws_rear_rpr(p: &crate::carphys::Physics) -> f32 {
    let mag = (p.rod_ratio * 57.29578).max(0.05);
    let Some(mut c) = p.four_ws.clone() else { return -mag };
    // a left turn at 10 km/h (the game's sign: - steer)
    let ss = if ctrl_steer_old() { 1.0 } else { -1.0 };
    let mut inp = crate::evophys::CtrlInputs([0.0; 33]);
    inp.0[6] = 10.0;
    inp.0[16] = ss * 90.0;
    inp.0[19] = ss * 90.0 / p.steer_ratio.abs().max(1.0);
    inp.0[5] = ss * 90.0 / p.steer_lock_deg.max(1.0);
    inp.0[15] = 1.0;
    let mut v = 0.0;
    for _ in 0..4000 {
        v = c.step(&inp);
    }
    let v = if ctrl_steer_old() { -v } else { v };
    // rear angle = v / rpr must be < 0 (against the fronts' +)
    if v > 0.0 { -mag } else { mag }
}

/// A front suspension's steering axis as the game takes it each step
/// (vt+0xb0, 20261209): two points, each on its own body - hub points in
/// the hub's frame about the wheel centre, chassis points in the chassis'
/// about the wheel's design point - the axis through their midpoint, unit
/// direction from the lower to the upper. Left-wheel data convention (x
/// inboard), the rim offset applied where the game's loader applies it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum KpDef {
    /// double wishbone (0x1426a2c70) and its coilover form (0x1426c5990):
    /// tyreBottom -> tyreTop, both on the hub
    Hub { low: Vec3, top: Vec3 },
    /// strut (0x1426acad0): tyreBottomWB on the hub -> carStrut on the chassis
    Strut { low: Vec3, top: Vec3 },
    /// strut multilink (0x1426b4210): the closest approach (0x142695e40)
    /// of the two lower links - (tyre end on the hub, mid of the two body
    /// ends on the chassis): tyreBottomWB / carBottomWBF+R, tyreThrustArm /
    /// carThrustBall1+2 - up to carStrut on the chassis
    StrutMl { links: [(Vec3, Vec3); 2], top: Vec3 },
    /// multilink-new (0x1426c0750): the lower list's virtual ball up to the
    /// upper list's, each the closest approach of its first two links
    /// (tyre ball on the hub, body ball on the chassis); no rim offset
    MlNew { lo: [(Vec3, Vec3); 2], up: [(Vec3, Vec3); 2] },
}

impl KpDef {
    /// From the front geometry (None for the old multilink, whose vt+0xb0
    /// is empty, the axle and the trailing arm).
    pub(crate) fn of(g: &crate::carphys::Geometry) -> Option<KpDef> {
        if let Some(p) = g.ml_new_pts {
            return Some(KpDef::MlNew { lo: [p[0], p[1]], up: [p[2], p[3]] });
        }
        let rim = if g.rim_applied { 0.0 } else { g.rim_offset };
        let mv = |p: Vec3| Vec3::new(p.x - rim, p.y, p.z);
        match (g.thrust, g.strut_top, g.low, g.up) {
            (Some(t), Some(top), _, _) => Some(KpDef::StrutMl { links: t.map(|(a, b)| (mv(a), mv(b))), top: mv(top) }),
            (None, Some(top), Some(low), _) => Some(KpDef::Strut { low: mv(low.2), top: mv(top) }),
            (None, None, Some(low), Some(up)) => Some(KpDef::Hub { low: mv(low.2), top: mv(up.2) }),
            _ => None,
        }
    }

    /// the other side's: x mirrored
    pub(crate) fn mirrored(self) -> KpDef {
        let m = |p: Vec3| Vec3::new(-p.x, p.y, p.z);
        let mp = |(a, b): (Vec3, Vec3)| (m(a), m(b));
        match self {
            KpDef::Hub { low, top } => KpDef::Hub { low: m(low), top: m(top) },
            KpDef::Strut { low, top } => KpDef::Strut { low: m(low), top: m(top) },
            KpDef::StrutMl { links, top } => KpDef::StrutMl { links: links.map(mp), top: m(top) },
            KpDef::MlNew { lo, up } => KpDef::MlNew { lo: lo.map(mp), up: up.map(mp) },
        }
    }

    /// (point, unit direction) in the world: the hub at `hub` turned by
    /// `rh`, the chassis' design wheel centre at `base` turned by `rb`
    pub(crate) fn axis(&self, hub: Vec3, rh: Mat3, base: Vec3, rb: Mat3) -> Option<(Vec3, Vec3)> {
        let h = |p: Vec3| hub + rh * p;
        let b = |p: Vec3| base + rb * p;
        let ball = |l: &[(Vec3, Vec3); 2]| crate::carphys::closest_mid(h(l[0].0), b(l[0].1), h(l[1].0), b(l[1].1));
        let (lo, hi) = match self {
            KpDef::Hub { low, top } => (h(*low), h(*top)),
            KpDef::Strut { low, top } => (h(*low), b(*top)),
            KpDef::StrutMl { links, top } => (ball(links), b(*top)),
            KpDef::MlNew { lo, up } => (ball(lo), ball(up)),
        };
        let d = hi - lo;
        (d.length() > 1e-6).then(|| ((lo + hi) * 0.5, d.normalize()))
    }
}

/// One front tyre evaluation as the rack takes it (ffbxc): the contact
/// point, the road-plane force on the hub and the aligning moment, the
/// normals, the hub's and the chassis' poses (`base` the wheel's design
/// point on the chassis), the axis evoview used and what it added.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RackRec {
    pub t: f32,
    pub k: usize,
    pub links: bool,
    pub p: Vec3,
    pub f: Vec3,
    pub mz: f32,
    pub n: Vec3,
    pub n_raw: Vec3,
    pub hub: Vec3,
    pub hub_rot: Mat3,
    pub base: Vec3,
    pub body_rot: Mat3,
    pub steer: f32,
    pub axis: Option<(Vec3, Vec3)>,
    pub contrib: f32,
}

impl RackRec {
    pub(crate) fn csv_head() -> &'static str {
        "t,k,links,px,py,pz,fx,fy,fz,mz,nx,ny,nz,nrx,nry,nrz,hx,hy,hz,hq0,hq1,hq2,hq3,bx,by,bz,bq0,bq1,bq2,bq3,steer,ax,ay,az,dx,dy,dz,contrib"
    }
    pub(crate) fn csv(&self) -> String {
        let hq = Quat::from_mat3(&self.hub_rot);
        let bq = Quat::from_mat3(&self.body_rot);
        let (a, d) = self.axis.unwrap_or((Vec3::ZERO, Vec3::ZERO));
        let v = [self.p, self.f];
        let mut s = format!("{},{},{}", self.t, self.k, self.links as u8);
        for x in v.iter().flat_map(|v| v.to_array()) {
            s += &format!(",{x}");
        }
        s += &format!(",{}", self.mz);
        for x in [self.n, self.n_raw, self.hub].iter().flat_map(|v| v.to_array()).chain(hq.to_array()).chain(self.base.to_array()).chain(bq.to_array()) {
            s += &format!(",{x}");
        }
        s += &format!(",{}", self.steer);
        for x in a.to_array().into_iter().chain(d.to_array()) {
            s += &format!(",{x}");
        }
        s + &format!(",{}", self.contrib)
    }
}

/// getFFB's flat-spot thump (20261209 0x142467ef0; 20260907 0x142225f30),
/// as N m to take off the rack (the game adds it after -(rack) x 0.9, so
/// here / 0.9): the phase runs on |wFL| + |wFR| (car+0x907c); above 7
/// rad/s, saw(phase, 12.56636) (FUN_142a580f0, DAT_146035960) x the larger
/// of the worst blister on any tyre (tyre+0x518) x 0.003 and the worse
/// front flat spot (tyre+0x528), x PhysicsEngine+0x430 x the front loads'
/// mean. `old` (EVOVIEW_FFB_FLAT_OLD=1): the phase on |wFL + wFR|, a 4 pi
/// period, no blister term.
pub(crate) fn flat_spot_rack(phase: &mut f32, w: [f32; 2], flat: f32, blister: f32, gain: f32, fz: [f32; 2], dt: f32, old: bool) -> f32 {
    if old {
        let w_sum = (w[0] + w[1]).abs();
        *phase = (*phase + w_sum * dt) % (4.0 * std::f32::consts::PI);
        if w_sum > 7.0 && flat > 0.0 {
            let p = 2.0 * std::f32::consts::PI;
            let saw = (*phase % (2.0 * p) - p) / p;
            return saw * flat * gain * (fz[0] + fz[1]) * 0.5 / 0.9;
        }
        return 0.0;
    }
    const P: f32 = 12.566_36;
    let w_sum = w[0].abs() + w[1].abs();
    *phase = (*phase + w_sum * dt) % P;
    if w_sum > 7.0 {
        let m = (blister * 0.003).max(flat);
        let saw = (*phase - P * 0.5) / (P * 0.5);
        return saw * m * gain * (fz[0] + fz[1]) * 0.5 / 0.9;
    }
    0.0
}

#[cfg(test)]
mod slip_tests {
    use super::{wake_factor, Wake};
    use glam::Vec3;

    /// A synthetic leading car on +z: the density factor (0.75 + 0.25 m)
    /// - the drag and downforce multiplier - right behind it and off to
    /// the side, by gap and speed, for the fleet's two AeroData pairs
    #[test]
    fn slipstream_drag_vs_gap_and_speed() {
        let factor = |gain: f32, speed: f32, kmh: f32, gap: f32, side: f32| {
            let w = Wake { pos: Vec3::ZERO, vel: Vec3::new(0.0, 0.0, kmh / 3.6), gain, speed };
            0.75 + 0.25 * wake_factor(&[w], Vec3::new(side, 0.0, -gap))
        };
        for (name, gain, speed) in [("76 cars (1.0 / 2.0)", 1.0, 2.0), ("MX-5 ND Cup (1.75 / 3.0)", 1.75, 3.0), ("old evoview (1 / 1)", 1.0, 1.0)] {
            for kmh in [100.0, 200.0, 300.0] {
                let row: Vec<String> = [5.0, 10.0, 20.0, 30.0, 50.0, 80.0].iter()
                    .map(|&g| format!("{g:.0} m {:.1} %", (1.0 - factor(gain, speed, kmh, g, 0.0)) * 100.0)).collect();
                println!("SLIP {name} {kmh:.0} km/h, drag cut straight behind: {}", row.join(", "));
            }
            println!("SLIP {name} 200 km/h 10 m back, 2 m to the side: {:.1} %", (1.0 - factor(gain, speed, 200.0, 10.0, 2.0)) * 100.0);
        }
        // 200 km/h, 10 m behind: len = 55.6 x 0.5 x 2 = 55.6 m, wake 0.82,
        // density x 0.795
        let f = factor(1.0, 2.0, 200.0, 10.0, 0.0);
        assert!((f - (0.75 + 0.25 * (10.0 / 55.555_557))).abs() < 1e-4, "{f}");
        // capped at 25 %: the MX-5 Cup's 1.75 gain saturates close behind
        assert!((factor(1.75, 3.0, 200.0, 5.0, 0.0) - 0.75).abs() < 1e-6);
        // nothing ahead of the leader, nothing past the wake's length
        assert_eq!(factor(1.0, 2.0, 200.0, -10.0, 0.0), 1.0);
        assert_eq!(factor(1.0, 2.0, 200.0, 60.0, 0.0), 1.0);
        // off the cone (cos <= 0.3): 10 m back, 40 m aside
        assert_eq!(factor(1.0, 2.0, 200.0, 10.0, 40.0), 1.0);
        // the lowest of two wakes
        let a = Wake { pos: Vec3::ZERO, vel: Vec3::new(0.0, 0.0, 50.0), gain: 1.0, speed: 2.0 };
        let b = Wake { pos: Vec3::new(0.0, 0.0, -20.0), vel: Vec3::new(0.0, 0.0, 50.0), gain: 1.0, speed: 2.0 };
        let at = Vec3::new(0.0, 0.0, -25.0);
        assert_eq!(wake_factor(&[a, b], at), wake_factor(&[b], at).min(wake_factor(&[a], at)));
    }
}

#[cfg(test)]
#[path = "drivexc.rs"]
mod drivexc;

#[cfg(test)]
#[path = "aeroxc.rs"]
mod aeroxc;

#[cfg(test)]
#[path = "contactxc.rs"]
mod contactxc;

/// how often the rig runs the wing controllers a 3 ms step (aeroxc)
#[cfg(test)]
fn wing_calls_per_step() -> usize {
    if crate::lapsim::aero_xc_old() { SUB } else { 1 }
}

#[cfg(test)]
#[path = "suspxc.rs"]
mod suspxc;

#[cfg(test)]
#[path = "chassisxc.rs"]
mod chassisxc;

#[cfg(test)]
#[path = "fueltankxc.rs"]
mod fueltankxc;

#[cfg(test)]
#[path = "inertiaxc.rs"]
mod inertiaxc;

#[cfg(test)]
#[path = "restxc.rs"]
mod restxc;
#[cfg(test)]
#[path = "onestepxc.rs"]
mod onestepxc;

#[cfg(test)]
#[path = "ffbxc.rs"]
mod ffbxc;

#[cfg(test)]
#[path = "suspgeo.rs"]
mod suspgeo;

#[cfg(test)]
#[path = "rodsall.rs"]
mod rodsall;
#[cfg(test)]
#[path = "axlexc.rs"]
mod axlexc;
#[cfg(test)]
#[path = "squatxc.rs"]
mod squatxc;
#[cfg(test)]
#[path = "axledriftxc.rs"]
mod axledriftxc;
#[cfg(test)]
#[path = "hubtrackxc.rs"]
mod hubtrackxc;
#[cfg(test)]
#[path = "toe718xc.rs"]
mod toe718xc;
#[cfg(test)]
#[path = "mode2xc.rs"]
mod mode2xc;
#[cfg(test)]
#[path = "rollxc.rs"]
mod rollxc;
#[cfg(test)]
#[path = "blipxc.rs"]
mod blipxc;
#[cfg(test)]
#[path = "rest5xc.rs"]
mod rest5xc;
#[cfg(test)]
#[path = "rest6xc.rs"]
mod rest6xc;
