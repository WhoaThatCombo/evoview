# Physics parity with AC EVO

What the game's car physics does, what evoview does, and what is left.
Sources: the decompiled exe (function addresses below), the car data
schemas pulled from the current build, a fleet scan of all 77 stock cars,
and a perturbation audit of every M4 GT3 data field (`tools/parity.py`).

Status: **done** = ported from the exe and checked; **partial** = ported
with a stated simplification; **missing** = not modelled yet.

## Electronics

| System | Cars | Status | Notes |
|---|---|---|---|
| ABS (ABS_V2) | most | done | 0x142195300 |
| TC | most | done | 0x1421981d0; oversteer/yaw-acc inputs left at 0 |
| ESP | 40 | done | 0x142380300; setup `esc` picks the level |
| EDL | 25 | done | 0x142405de0; brakes the faster driven wheel |
| Performance modes | 29 | done | FUN_142230960(car, ix): the constructor applies mode 0, then the setup (FUN_142231810) goes over its electronics / brakes / dampers / diff; its AWD diffs + clutches and lock controllers stay. Electronics are whole records (absent = 0) in both, so the 296 GTB starts TC off / ESC 1 as its stock setup says. EVOVIEW_PERF_MODE=n switches. Turbo boost_lv not applied. (The game puts AI SF-25s in mode 1.) |
| Electronic brake bias (EBB) | few | missing | |
| ERS / KERS | 4 | done | FUN_14238eac0 step, FUN_14238db90 deploy torque (added after the throttle mix), FUN_14238da70 regen (in the coast mix), battery + per-lap limits, MGU-H share (approximate), front motors split by load x torque-vectoring bias; controller input 31 = battery fraction. No key for the boost button yet. 296 GTB 0-200 11.4 -> 9.5 s, Temerario 10.45 -> 8.8 s |
| DRS | 2 | done | FUN_1423fa1d0 / FUN_1423fa6e0: each connected wing's angle x effect, or set to angle; T opens, the brakes shut it; no track zones (opens anywhere). 992 GT3 RS: 278 -> 294 km/h at a 3.5 km trap |
| Push-to-pass | 0 | n/a | no stock car uses it |

## Engine

| System | Cars | Status | Notes |
|---|---|---|---|
| Torque curve, power mult | all | done | |
| Air density on torque | all | done | rho = 1.2922 - 0.0041 T - 0.0001333 alt, / 1.2102 |
| Throttle map (type 0/1/2, curve, gamma) | all | done | FUN_14237ac10 |
| Throttle lag (up/down rates) | 23 | done | (1 - lag) 1.3333 / 0.003 |
| Limiter (timed / hysteretic, cycles) | all | done | |
| Engine map select from setup | 15 | done | setup `engine_map` |
| Turbo + controllers | many | done | controllers stepped by the game's evaluator (0x1423ec990): filters, Add/Mult, limits, all inputs |
| Engine damage (rpm/turbo) | 7 | partial | an impact over 180 km/h x rate kills the engine (FUN_14222c1f0 -> FUN_14237a190); the over-rev / boost wear that lowers lifeLeft was not found |
| Fatigue / lifeLeft | 1 | missing | RX-7 FD |
| Electric motor + battery | 2 | missing | Junior, A290 |

## Drivetrain

| System | Cars | Status | Notes |
|---|---|---|---|
| Gearbox, clutch, DCT blend | all | done | |
| Diff on the driven axle | all | done | |
| AWD: front/centre/rear diffs | 13 | partial | the data's three diffs and centre split; couplings solved per step, not the game's shaft solver |
| AWD vectoring clutches + controllers | 8 | partial | lock = preload + controller; pos 1 centre, 2/3 rear wheels to the box |
| eLSD lock controllers | 9 | done | FUN_1422e9300: output is the lock torque; max with ramp x input when max_between_lsd_and_elsd |
| Driveline torsion (stiffness, damping) | 42 | partial | FUN_1422dff90, run ahead of the rigid update (FUN_1422dee80 & co) in gear: a twist x between the box and the driven wheels, x'' = (wheel ground torque / final - gear x T) / 2 iw - 2 z wn x' - wn^2 x, T the engine's torque with the clutch locked, the clutch's slip torque otherwise; FUN_1422e4490 (two implicit half steps) or, non_linear_model, RK4 FUN_1422e45d0 with the spring FUN_1422deb10 (stiffness x stiffness_mult past max_torsion_deg, a step). Loader FUN_1422e3430 (damping_ratio clamped to 0..0.4); 0.9 damping for 0.15 s after a TC cut. The wheel-side delta goes on the driven wheels, the engine-side one on the box input (+0x2d0), which the game realigns with the wheels only on a ratio change (FUN_1422e5270). Not the game's: the tyres' answer to the delta is implicit (EVOVIEW_TORSION_EXPLICIT=1: as the exe, rings at a standstill here), the engine-side angle is carried across a DCT's ratio change (the exe's formula spikes the box input one step), no launch-control gate, AWD puts the delta on all driven wheels alike; the automatic box reads the box input's revs and holds a downshift 1 s after going up. EVOVIEW_NO_TORSION=1 drops it. Pad, M4 GT3 (30000 N m/rad, twist 2.2 deg): 0-100 4.30 -> 4.35 s, 0-200 10.80 -> 10.90 s, 200-0 109.1 -> 109.7 m, skidpad 1.46 g both (the 0.05 s is the held downshift after its 1-2 on wheelspin). Soft drivelines twist 60-200 deg at the box output (485 CSR 180 N m/rad: 109 deg, 0-100 6.10 -> 6.05 s; 288 GTO 650: 165 deg, 5.80 -> 6.15 s); 27 of the 39 cars that launch on the pad keep their 0-100 within 0.1 s, the rest -3.05 (F40 LM, 9.05 -> 6.00: its 1-2-1 hunt is gone) .. +0.35 s; 200-0 up to +2.3 m (the twist winding at each downshift). Feel untested on a wheel |
| Gearbox damage (rpm window) | many | missing | not found in the decompile |

## Brakes

| System | Cars | Status | Notes |
|---|---|---|---|
| Torque, bias, handbrake | all | done | |
| Disc/core temperature, ducts | all | done | FUN_1422d3960 |
| Pad mu vs temperature curve | all | done | |
| Pad and disc wear, worn-pad pedal | all | done | FUN_1422d3da0, FUN_1422d2ed0 |
| Disc radiation into the tyre | all | done | FUN_1422d2100 |

## Aero

| System | Cars | Status | Notes |
|---|---|---|---|
| Wings, ground effect, lift/drag maps | all | done | |
| Air density | all | done | was a fixed 1.22 |
| Slipstream | all | done | wakes from race AI and online cars |
| Aero damage (CD/CL) | many | done | FUN_1423f8c50 / FUN_1423f89e0: f = clamp(max over zones (zone/300)^2 x table x 300), CL x (1 - f), CD x (1 + f) |

## Tyres

| System | Status | Notes |
|---|---|---|
| SCTM forces, thermal, wear, graining, flat spots, explosion, pressure | done | tyretherm.rs |
| Wet grip / groove water | partial | frictionRain + water flow not ported |
| radiusRaiseK | done | x 0.001 in the compound loader; radius += k \|w\| (AC1's RADIUS_ANGULAR_K) |
| rate_speed_gain | missing | |
| Carcass flex (lateral/longitudinal K and C, normalToFlexRatio, depth gain) | missing | |
| Damping modes (threshold, speed, deflection) | missing | |
| Pressure reference, kerb pressure loss, camberVerticalK | missing | |
| Blistering | missing | |

## Chassis

| System | Status | Notes |
|---|---|---|
| Suspension (ODE links, coilovers, bump stops, dampers) | done | |
| Box colliders (75 cars) | partial | CarData f9 BoxColliderData {center, size, pitch_rotation_deg}: FUN_142408080 -> FUN_142407880 hangs each on the chassis body (RigidBodyODE slot 0x108, FUN_14250cd30; centre from the centre of mass, turned about X), category 4, collide mask 0x111 - the track's Surface (1) and objects (0x10), not its walls (2): those, and other cars, are the collider mesh's (FUN_142228ca0, mask 0x11e), so walls stay on the hull here. A box on the track mesh has its own contact (FUN_142514b50): only where the normal is within 41 deg of the car's up, friction 0.1, no bounce, soft ERP 0.6 / CFM 1e-4, 4 contacts a box, no collision damage. Here (floor_ground): the box bottoms sampled 3 x 3 against the ground, the 4 deepest solved as soft contact rows - not ODE's box-trimesh collider, so a kerb between samples is missed, and objects are not hit. Not the game's: boxes that reach the road at rest are raised to clear it by 5 mm (296 GT3 only: 38 mm - the rig stands lower than its plank allows; unraised its nose carried the front axle, 200-0 in 190 m). The floor's wear accounting (FUN_1424079b0 / FUN_142407b30, four zones at car+0x4c0) is not ported. EVOVIEW_NO_BOXES=1 drops them. Pad, M4 GT3 (plank 43 mm clear at rest, never touches): 0-100 4.35, 0-200 10.90, 200-0 109.7 m, 1.46 g with and without; of the 75 cars only the 296 touches on the flat pad (146 contacts, numbers unchanged). 40 s of Imola in the M4 identical with and without. Bottoming on kerbs untested |
| Collision damage zones | done | FUN_14222c1f0: 0.1 x rate x closing km/h (> 5) on front/rear/left/right + centre; walls, AI, online and traffic contacts |
| Suspension damage (bent tie rod) | done | FUN_142435f60 / FUN_1424360e0: min((zone mean - minVelocity) x gain, max) m of rack offset, random side |
| Damper / undertray damage | missing | undertray: FUN_142407b30 books box-collider ground contacts into four zones at car+0x4c0 (read as 100 - value by FUN_142407e90); no effect on the car found. Dampers: no code found |
| 4WS controllers | missing | field on all cars; check which actually steer the rears |
| Active dampers | missing | performance modes only |

## Checks (M4 GT3, Imola pad test)

| | before | after |
|---|---|---|
| 0-100 / 0-200 km/h | 4.25 / 10.70 s | 4.30 / 10.80 s (25 C air: rho 1.19 vs the old fixed 1.22) |
| 200-0 km/h | 107.7 m | 109.1 m (cold pads, 0.89 of peak mu at 25 C) |
| discs after the stop | - | 240 C front, 209 C rear |
| skidpads | 1.46 / 1.30 / 1.50 / 1.57 g | unchanged |

AWD (new vs the old fixed split): RS3 0-100 6.35 -> 4.30 s; Delta
Integrale unchanged; R8 V10 still spins on the throttle-held skidpad (TC
and ESP are off in its stock setup), less than before.

## The audit

`tools/parity.py run` nudges every one of the M4's 809 data fields and
reruns the pad test: 238 change the result. Most of the 571 that do not
are situational (other ABS / TC levels, setup ranges, damage, explosion,
flat spots) - see the tables above for the ones that are really missing.

## Damage (src/damage.rs)

`EVOVIEW_DAMAGE` is the assist multiplier (physics_car+0x3b8; default 1, 0 =
off). Going back to the pits (a car reset) repairs everything.

M4 GT3 pad test with `EVOVIEW_PAD_DAMAGE=n,kmh` (n hits into the nose and n
into the left side before the run):

| Hits | Zones F / L | FL tie rod | Aero (front lift, rear lift, drag) | Launch |
|---|---|---|---|---|
| none | 0 / 0 | 0 | 0.455 / 1.457 / 0.714 | 0-200 10.8 s, 0.6 m drift |
| 3 x 150 km/h | 45 / 45 | 2 mm (1.1 deg toe) | -0.031 / -0.046 / +0.070 | 0-200 11.0 s, pulls 114 m off line in 305 m |
| 6 x 150 km/h | 90 / 90 | 20 mm (9.7 deg toe) | -0.125 / -0.183 / +0.280 | 0-200 15.7 s, drives in circles |
| 1 x 190 km/h | 19 / 19 | 0 | small | engine dead, no drive |
