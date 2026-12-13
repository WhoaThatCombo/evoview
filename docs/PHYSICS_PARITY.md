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
| EVs (engine_type 1) | 2 | partial | motor = engine + 1 gear through the game's autoclutch (no electric bypass found); battery (BatteryProtoData: kWh, efficiencies, thermal) only drains energy, not ported |
| Performance modes | 29 | done | FUN_142230960(car, ix): the constructor applies mode 0, then the setup (FUN_142231810) goes over its electronics / brakes / dampers / diff; its AWD diffs + clutches and lock controllers stay. Electronics are whole records (absent = 0) in both, so the 296 GTB starts TC off / ESC 1 as its stock setup says. EVOVIEW_PERF_MODE=n switches. Turbo boost_lv not applied. (The game puts AI SF-25s in mode 1.) |
| Electronic brake bias (EBB) | 8 | done | brake step FUN_1422d3410: above ebbMinSpeed, mode 1 = front load share x ebbFrontMultiplier (>10 km/h), mode 2 = controller value, mode 3 = bias + controller; controllersEbb[electronics ebb] (FUN_1422d3110); input 32 ErsCoastTorque = the ERS regen torque. Mode 0 ignores controllerEbb (most of the fleet carries one). torqueControllerEbb in mode 3 is a guess (1 + value). 200-0: NSX-R 136.6 -> 124.9 m, 296 GTB (mode 2) 147.8 -> 143.9 m. Steer-brake controller (f9) not ported. EVOVIEW_NO_EBB=1 off |
| ERS / KERS | 4 | done | FUN_14238eac0 step, FUN_14238db90 deploy torque (added after the throttle mix), FUN_14238da70 regen (in the coast mix), battery + per-lap limits, MGU-H share (approximate), front motors split by load x torque-vectoring bias; controller input 31 = battery fraction. Boost button (hasButtonOverride): N held. 296 GTB 0-200 11.4 -> 9.5 s, Temerario 10.45 -> 8.8 s |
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
| Fatigue / lifeLeft | 1 | n/a (inactive in the game) | RX-7 FD's EngineData f30-33 set up an S-N object at engine+0x2b0 (FUN_14237b590: A = 10^log10_a, b = log10 A / log10 max_stress, FUN_1423f02a0); the damage step FUN_1423f03e0 (health -= 100 / (A s^-b) per cycle, s > max = instant) is fed only by the cycle counter FUN_1423f0460 from FUN_1423f7290 (another object) and the 0x10d8 / 0x38-stride objects - nothing steps the engine's. lifeLeft is never decremented either. Nothing to port |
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
| Gearbox damage (rpm window) | many | missing | not found in the decompile. Gear fatigue found (RX-7 only, GearboxData f14-17): gearbox step FUN_1422e6a10 adds one S-N cycle per output-shaft revolution at |torque| / nominal (object +0x10d8, init near line 7941768); what zero health does is not traced. Unported. |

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
| Wet grip / groove water | done | frictionRain: the tyre's main step FUN_142372970 / FUN_142624350 -> tyre+0xa78 / +0xad0. wet <= 0 or frictionRain < 0: gripMod; else f = wet^frictionRainGamma, (1 - f) gripMod + f frictionRain - the blend trackdrive.rs `grip_wet` had as a guess, now with the game's conditions (EVOVIEW_NO_FRICTION_RAIN=1 off). A surface with neither field keeps its dry grip here (the game's record would read 0, 0: Imola's WALL and "poly"). Water flow is rain.rs `flow`. The pad is one plain asphalt surface: unchanged by construction |
| radiusRaiseK | done | x 0.001 in the compound loader; radius += k \|w\| (AC1's RADIUS_ANGULAR_K) |
| rate_speed_gain | done | TyresData f33, new in the 20261209 build (0.0007 on 314 of 374 compounds). The rate function FUN_14261ffd0: the whole radial rate x (1 + gain x \|w\|) (gain at tyre+0x8c, w at +0x3b8) - +7 % at 100 rad/s. sctm.rs `Carcass::speed_rate`; EVOVIEW_NO_RATE_SPEED=1 off. Pad, M4 GT3 (0-100 / 0-200 / 200-0 / skidpad 80 km/h 8.6 deg): 4.30 s / 10.80 s / 109.1 m / 1.46 g -> 4.30 / 10.80 / 109.3 / 1.46 |
| Carcass flex (lateral/longitudinal K and C, normalToFlexRatio, depth gain) | partial | TyresData f11-f14. The 20261209 force step FUN_14261ca80 has a switch (DAT_14673e218: 1 in the exe's data, read three times, never written) for a static carcass, FUN_142622ab0: the hub gets the patch force as it is, and the slip relaxation lengths become max(C / (flexK + radial rate), 0.05 m), C the SCTM's slip stiffness (out[9] / out[10] -> tyre+0x590 / +0x598: brushExponent x k x D x Fz, the secant \|F\| / \|slip\| once that is lower). Ported, the default: a slick's Ly ~0.30 m at small slip, 0.11 at the peak, Lx ~0.6 -> 0.24 (before: the data's relaxationLength, 0.1 x (2 - nd)). The switch's other side is the 20260907 build's moving carcass mass (FUN_1423752f0 / FUN_142626e50, integrator FUN_14236f600 / FUN_1426210d0: mass on K = flexK + rate, C = flexC x damping, the hub gets K x + C v): ported as EVOVIEW_TYRE_FLEX=dyn. EVOVIEW_NO_TYRE_FLEX=1: the data's lengths. normalToFlexRatio (f18): no compound sets it, neither build's loader reads it. lateralFlexDepthGain (f34, 0.4 when unset, tyre+0xd4): decoded in the vertical force FUN_1426236f0 - it tilts the three across-the-width contact probes by the lateral deflection - not ported, one probe here. Pad: 4.30 / 10.80 / 109.1 / 1.46 -> 4.30 / 10.75 / 109.4 / 1.46 (dyn: 4.30 / 10.80 / 109.1 / 1.46); turn-in and FFB build-up want a wheel |
| Damping modes (threshold, speed, deflection) | done | TyresData f29-f32; every stock compound is mode 2 (hystereticNando), 1 m/s, 0.5, 3. Coefficient FUN_142620400, force FUN_14261eaf0 (20261209; inline in FUN_142371a00 before): c = c0 x (deflectionDampingFactor d^2 + 0.5) x max(1 - clamp((\|v\| - threshold) x speedDampingFactor / threshold, 0, 1), 0.1), d = clamp(deflection, 0, 5 ref) / ref, ref = Fz0 / rate, c0 = damping + verticalDampK x core T (TyresThermalPatchData f2); force = c v (1 + a) / (1 + a + a^2), a = c dt / hub mass. Mode 0: c0; any other: none. One contact probe here (the game puts it on the middle of three at 3 c and averages). sctm.rs `Carcass::damp_coef` / `damp_force`; EVOVIEW_NO_TYRE_DAMP_MODE=1 off. Pad: 4.30 / 10.80 / 109.1 / 1.46, unchanged (flat ground); kerbs and bumps want a drive |
| Pressure reference | done | TyresPressureData f6 -> tyre+0xe4 (+0x110 in 20261209). setCompound FUN_142370760 / FUN_142622250 and the reset FUN_142370f30 / FUN_142622a60 start the tyre at it: the pressure when the setup gives none. The spring and grip terms stay on idealPressure. tyretherm.rs `Data::start_p`, pits.rs; EVOVIEW_NO_PRESSURE_REF=1 off. Pad: unchanged (4.30 / 10.80 / 109.3 / 1.46) |
| Kerb pressure loss | not found | curbPressureLossMult / curbPressureLossThreshold (TyresPressureData f9 / f10) are copied to the tyre (+0x98 / +0x9c; +0xbc / +0xc0 in 20261209) and nothing reads them there. Searched: every tyre function of the 20260907 decompile (0x1423680c0-0x142377350) for those offsets; 0x14261a000-0x14262a000 of 20261209 for float loads at them; the pressure-loss accumulator (+0x500 / +0x530) is written only by the blowout (FUN_142374820 / FUN_142626460, = ideal pressure) and the reset. Not ported |
| camberVerticalK | done | TyresCamberData f2 / f3. The rate function FUN_14236e6d0 / FUN_14261ffd0: rate x (1 + gain x smoothstep(\|camber\| / range)) (range in rad at tyre+0x270 / +0x2a0, gain +0x274 / +0x2a4; stock 5-8 deg, -0.1), and in the same function + verticalSpringK x core T (TyresThermalPatchData f1, stock 30-52 N/m per C). sctm.rs `Carcass::camber_rate`, tyretherm.rs `Tyre::spring_rate`; EVOVIEW_NO_CAMBER_K=1, EVOVIEW_NO_THERM_K=1 off. Pad: 4.30 / 10.80 / 109.3 / 1.46 -> 4.30 / 10.80 / 109.1 / 1.46 (skidpad 160 km/h 1.56 -> 1.57 g) |
| Blistering | done | FUN_142374350 / FUN_142625f90. The window is the first and last point of thermalPerformanceCurve at y >= 1 (compound loader). Over it, sliding (> 2 m/s, surface grip >= 0.95): blister += min(nd, 2.5)^blisterGamma x (core T - T_hi) x 1e-4 x grip x speed x blisterGain x dt, 0..100 %; it is the SCTM's p[9], both peaks / (1 + 0.2 x blister / 100) (sctm.rs had the term, unfed). No stock compound has a blisterGain (TyresThermalPatchData f21 / f22, absent in all 374): inert on stock tyres. The same function's cold graining came with it: under the window grain += min(nd, 2.5)^grainGamma x (T_lo - core T) x 1e-4 x grip x speed x grainGain x dt, and the slip-angle build-up and the rolling wear-off are now independent terms x the surface's grip, as there. EVOVIEW_NO_BLISTER=1 off. Pad: unchanged (4.30 / 10.75 / 109.4 / 1.46) |

All of the 2026-12 tyre rows on against all off (their EVOVIEW_NO_* set), pad (0-100 / 0-200 / 200-0 / skidpad 80 km/h 8.6 deg): M4 GT3 4.30 s / 10.80 s / 109.1 m / 1.46 g -> 4.30 / 10.75 / 109.4 / 1.46; MX-5 NA 10.45 s / - / 104.2 m (from 179 km/h) / 0.91 g -> 10.40 / - / 104.5 (180) / 0.91; 992 GT3 RS 4.35 / 12.80 / 115.6 / 1.11 -> 4.35 / 12.75 / 115.5 / 1.11; M4 GT3 on wets, wetness 0.6: 6.00 / 13.15 / 142.0 / 1.07 -> 6.05 / 13.30 / 142.2 / 1.07.

## Chassis

| System | Status | Notes |
|---|---|---|
| Suspension (ODE links, coilovers, bump stops, dampers) | done | |
| Static ride height (design points, collars) | done | The game hangs each hub's design point from the centre of mass at (+-track / 2, base_y front / rear, the wheelbase's split) (FUN_1424123d0 / FUN_14242b210 / FUN_142423e40, susp+0x420) and counts the coilover's travel from its length there (FUN_142410eb0 / FUN_142433870, susp+0x590) with the collar inside the spring (FUN_1423f7540); the setup writes the collar (susp+0x268), static_camber (susp+0x98) and toe_out_linear (susp+0xa0: the tie rod's body end moved by sign(hub x) x sign(rod end z) x it, FUN_142413050) into that design state (FUN_142231810), and the body mesh hangs on the body by GeneralCarData bodyMeshOffset (position + pitch). So the collars set the ride height and the car rests off its design points (296 GT3: 44 / 82 mm of droop, body 0.65 deg nose up, the mesh level). evoview took the wheels' mesh centres as the car at rest - one height for both axles (the mean of radius - base_y), the collar cancelled out, the setup's ride-height camber on the design geometry: the 296 GT3 stood 73 mm low at the front pickup. Now as the game (RigCar::new `design`; EVOVIEW_RIG_DESIGN=0: as before; AC1 cars as before). Checked against what the stock setups say they give: ride height at the game's pickup points (GeneralCarData pickupFrontHeight / pickupRearHeight at the axles, car+0x91c0, FUN_14221fe20) against front / rear_target_height, 76 cars: median 6 mm off, 107 of 152 axles within 10 mm, 141 within 20, 5.5 mm high on average (296 GT3 58.7 / 59.5 for 53 / 62; M4 GT3 60.5 / 78.4 for 54 / 72; SF-25 51.6 / 69.0 for 50 / 65; furthest: G 63 front 200 for 300, M2 CS Racing 169 / 154 for 125 / 130); camber at rest on the rods against the setup's camber, 41 cars: median 0.06 deg off (296 GT3 -3.03 / -2.65 for -3.00 / -2.50 from static_camber -4.58 / -6.10); toe at rest 0.02 deg for the 296's 0. `PAD ride:` prints them (EVOVIEW_PAD_STATIC=1: only the car at rest). Cars off the rods (struts, trailing arms) keep the setup's camber and toe at rest with first-order gains. Pad before -> after (0-100 / 0-200 / 200-0 / skidpad 80 km/h 8.6 deg): M4 GT3 4.35 / 10.85 / 109.6 m / 1.46 g -> 4.35 / 10.80 / 109.3 / 1.46; 296 GT3 4.55 / 11.25 / 108.1 / spins -> 4.50 / 11.15 / 108.2 / 1.46 (still spins at 120 and 160 km/h); R8 GT3 4.20 / 10.70 / 109.3 / 1.42 -> 4.20 / 10.70 / 110.5 / 1.41; Dallara EXP 3.80 / 10.55 / 112.1 / 1.42 -> 3.75 / 10.50 / 111.8 / 1.42; M2 7.30 / 16.95 / 135.9 / 1.11 -> 7.25 / 16.90 / 135.2 / 1.13; MX-5 Cup 7.85 / 38.5 / 135.9 / spins -> 7.90 / 38.55 / 134.0 / 1.20; G 63 5.25 / 19.35 / 146.1 / 0.96 -> the same / 0.97; 296 GTB no launch -> 4.05 / 9.35 / 145.6. Live aero still samples the maps at the setup's heights (EVOVIEW_RIG_AERO_LIVE) |
| Box colliders (75 cars) | partial | CarData f9 BoxColliderData {center, size, pitch_rotation_deg}: FUN_142408080 -> FUN_142407880 hangs each on the chassis body (RigidBodyODE slot 0x108, FUN_14250cd30; centre from the centre of mass, turned about X), category 4, collide mask 0x111 - the track's Surface (1) and objects (0x10), not its walls (2): those, and other cars, are the collider mesh's (FUN_142228ca0, mask 0x11e), so walls stay on the hull here. A box on the track mesh has its own contact (FUN_142514b50): only where the normal is within 41 deg of the car's up, friction 0.1, no bounce, soft ERP 0.6 / CFM 1e-4, 4 contacts a box, no collision damage. Here (floor_ground): the box bottoms sampled 3 x 3 against the ground, the 4 deepest solved as soft contact rows - not ODE's box-trimesh collider, so a kerb between samples is missed, and objects are not hit. The boxes are where the game's are now that the car stands where the game's does (the row above): the 296 GT3's plank clears the road by 59 mm at rest (it was 33 mm under it, and raised by a guard that is gone), the least of the fleet 29 mm (F2004). The floor's wear accounting: the undertray row below. EVOVIEW_NO_BOXES=1 drops them. Pad, M4 GT3 (plank 43 mm clear at rest, never touches): 0-100 4.35, 0-200 10.90, 200-0 109.7 m, 1.46 g with and without; no car touches on the flat pad. 40 s of Imola in the M4 identical with and without. Bottoming on kerbs untested |
| Collision damage zones | done | FUN_14222c1f0: 0.1 x rate x closing km/h (> 5) on front/rear/left/right + centre; walls, AI, online and traffic contacts |
| Suspension damage (bent tie rod) | done | FUN_142435f60 / FUN_1424360e0: min((zone mean - minVelocity) x gain, max) m of rack offset, random side |
| Undertray (plank) wear | done | A counter only, as in the game. Object at car+0x4c0 (FUN_14220a950 / FUN_142407ef0); the collision callback FUN_14222c1f0 hands each box-collider contact with the track to FUN_1424079b0(sliding speed, closing speed, the car's mass, the contact in the car's frame), which picks one of four zones by the signs of the contact's x and z and calls FUN_142407b30: wear += 0.01 x \|vt\| x \|vn x mass x 0.1\| x dt (%, FUN_1423f05d0; the block's second rate is zeroed at build), and an S-N fatigue step on s = 0.5 vn^2 x mass x 0.1 / (totalMass x 2.45): over 5 the zone's health goes to 0, from 0.3 it loses 100 / (1e7 x s^-10.01) (FUN_1423f03e0). Read only by FUN_142407e90 (wear %, 100 once the health is gone) / FUN_142407ed0 into the car state's per-wheel record (the Undertray_Damage debug page); FUN_1424084c0 only rebuilds the boxes for that page. No aero, grip, ride or penalty reads it, in the 20260907 or the 20261209 build (there FUN_1426994d0). damage::Undertray, fed from the floor contacts; `PAD floor contacts` prints it (M4 GT3: 0 contacts, 0 %; a 296 GT3 dragged on its plank with EVOVIEW_RIG_DESIGN=0: 11 / 16 / 1.8 / 1.8 % over one launch and stop). Not shown in the HUD. Separately, a pickup point under 5 mm from the road sets a 10-step flag at car+0x9304 (sparks, by the look of it): not ported |
| Damper damage | n/a (dead code in the game) | The damper has a fatigue + heat step, FUN_1423f7290(damper, dt, force, speed, car speed, ambient): stress = force / damper+0xb8 into the fatigue library's cycle counter (FUN_1423f0460 -> FUN_1423f03e0, block at damper+0xd8) and a temperature at damper+0x110 (heated by speed^2 x 1000, cooled toward ambient with the car's speed). Nothing calls it: its only reference in the 20260907 exe is its own thunk (0x1400219d1), which has no call, jump or pointer to it; the same in 20261209 (FUN_142687f10, thunk 0x1400235ce). The suspensions only reset it (FUN_1423f65f0: 25 C, health 100) and the car state reads the untouched values (coilover+0xe8 health, +0x104 cycles, +0x114 temperature). The damper force (FUN_1423f6210) reads neither; its one override (a flag at damper+0x118: critical damping from +0x120) has a setter, FUN_1424142f0, that is not called either. The data's min / max_stress_fatigue load (FUN_1423f6620) and go nowhere. No collision damage reaches a damper: FUN_14222c1f0's zones go to the suspension's setDamage (the bent tie rod above) and the aero. Nothing to port. The same library is live in the turbo (FUN_1424b1450 <- FUN_14237da90: creep, wear, heat) - the engine damage row |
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
