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
| EVs (engine_type 1) | 2 | done as the game | motor = engine + 1 gear through the game's autoclutch (no electric bypass found); the game puts the battery's kWh in the fuel slot (FUN_141292660 "BATTERY car {} filled with {} kwh"), so it drains like fuel. BatteryProtoData's efficiencies / thermal fields: no physics reader found. Setup charge (3 L-equivalent on the Junior) adds ~2 kg |
| Fuel burn | all | done | car step (Sept line ~7839150): L -= rate x abs(rpm x 0.1407) x map consumptionMult x engine torque (> 0) x dt x 1e-3 / kgPerLiter / 32000; empty = no throttle. The chassis mass and inertia drop with it (every 0.1 L; Links.set_mass). rate = the session's (world+0x378), taken as 1 - EVOVIEW_FUEL_RATE overrides, EVOVIEW_NO_FUEL_BURN=1 off. M4 GT3 ~0.9 L/min on a full-throttle launch, MX-5 NA ~0.26 L/min |
| Performance modes | 29 | done | FUN_142230960(car, ix): the constructor applies mode 0, then the setup (FUN_142231810) goes over its electronics / brakes / dampers / diff; its AWD diffs + clutches and lock controllers stay. Electronics are whole records (absent = 0) in both, so the 296 GTB starts TC off / ESC 1 as its stock setup says. EVOVIEW_PERF_MODE=n switches. Turbo boost_lv not applied. (The game puts AI SF-25s in mode 1.) |
| Electronic brake bias (EBB) | 8 | done | brake step FUN_1422d3410: above ebbMinSpeed, mode 1 = front load share x ebbFrontMultiplier (>10 km/h), mode 2 = controller value, mode 3 = bias + controller; controllersEbb[electronics ebb] (FUN_1422d3110); input 32 ErsCoastTorque = the ERS regen torque. Mode 0 ignores controllerEbb (most of the fleet carries one). torqueControllerEbb in mode 3 is a guess (1 + value). 200-0: NSX-R 136.6 -> 124.9 m, 296 GTB (mode 2) 147.8 -> 143.9 m. EVOVIEW_NO_EBB=1 off |
| Brake torque vectoring (steerBrakeController) | 6 | done | BrakesData f9, applied in the brake step FUN_1422d3410: value >= 0 adds to the game's RR brake, < 0 to its RL. The 992 GT3 RS curves: rear slip (0.1 -> 0, 0.2 -> 300 N m) x side from lateral g (+-1 beyond 0.15 g) x throttle / speed (on above 50 km/h) / oversteer. Brakes the inside rear (checked on the pad: RL in left turns). It adds rotation: the open-loop pad skidpad loses grip / spins sooner (Cayman GT4 RS 120 km/h 1.06 -> 0.94 g, 160 km/h spins) where a driver would correct. EVOVIEW_NO_STEER_BRAKE=1 off. A110 S, R8 V10, RS 6, Exige Cup, Cayman GT4 RS, 992 GT3 RS |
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
| Engine damage (rpm/turbo) | 7 | done as the game | an impact over 180 km/h x rate kills the engine (FUN_14222c1f0 -> FUN_14237a190). EngineDamageData (rpm / boost thresholds and K, EngineData f27 at +0xb0) has no runtime reader: lifeLeft (engine+0x2a8) is only ever set to 100 (reset, 0x14237b... lines 8025090-8025116) or -101 (dead) and tested <= 0, so the game does no over-rev / boost wear |
| Fatigue / lifeLeft | 1 | n/a (inactive in the game) | RX-7 FD's EngineData f30-33 set up an S-N object at engine+0x2b0 (FUN_14237b590: A = 10^log10_a, b = log10 A / log10 max_stress, FUN_1423f02a0); the damage step FUN_1423f03e0 (health -= 100 / (A s^-b) per cycle, s > max = instant) is fed only by the cycle counter FUN_1423f0460 from FUN_1423f7290 (another object) and the 0x10d8 / 0x38-stride objects - nothing steps the engine's. lifeLeft is never decremented either. Nothing to port |

## Drivetrain

| System | Cars | Status | Notes |
|---|---|---|---|
| Gearbox, clutch, DCT blend | all | done | |
| Diff on the driven axle | all | done | |
| AWD: front/centre/rear diffs | 13 | partial | the data's three diffs and centre split; couplings solved per step, not the game's shaft solver |
| AWD vectoring clutches + controllers | 8 | partial | lock = preload + controller; pos 1 centre, 2/3 rear wheels to the box |
| eLSD lock controllers | 9 | done | FUN_1422e9300: output is the lock torque; max with ramp x input when max_between_lsd_and_elsd |
| Driveline torsion (stiffness, damping) | 42 | partial | FUN_1422dff90, run ahead of the rigid update (FUN_1422dee80 & co) in gear: a twist x between the box and the driven wheels, x'' = (wheel ground torque / final - gear x T) / 2 iw - 2 z wn x' - wn^2 x, T the engine's torque with the clutch locked, the clutch's slip torque otherwise; FUN_1422e4490 (two implicit half steps) or, non_linear_model, RK4 FUN_1422e45d0 with the spring FUN_1422deb10 (stiffness x stiffness_mult past max_torsion_deg, a step). Loader FUN_1422e3430 (damping_ratio clamped to 0..0.4); 0.9 damping for 0.15 s after a TC cut. The wheel-side delta goes on the driven wheels, the engine-side one on the box input (+0x2d0), which the game realigns with the wheels only on a ratio change (FUN_1422e5270). Not the game's: the tyres' answer to the delta is implicit (EVOVIEW_TORSION_EXPLICIT=1: as the exe, rings at a standstill here), the engine-side angle is carried across a DCT's ratio change (the exe's formula spikes the box input one step), no launch-control gate, AWD puts the delta on all driven wheels alike; the automatic box reads the box input's revs and holds a downshift 1 s after going up. EVOVIEW_NO_TORSION=1 drops it. Pad, M4 GT3 (30000 N m/rad, twist 2.2 deg): 0-100 4.30 -> 4.35 s, 0-200 10.80 -> 10.90 s, 200-0 109.1 -> 109.7 m, skidpad 1.46 g both (the 0.05 s is the held downshift after its 1-2 on wheelspin). Soft drivelines twist 60-200 deg at the box output (485 CSR 180 N m/rad: 109 deg, 0-100 6.10 -> 6.05 s; 288 GTO 650: 165 deg, 5.80 -> 6.15 s); 27 of the 39 cars that launch on the pad keep their 0-100 within 0.1 s, the rest -3.05 (F40 LM, 9.05 -> 6.00: its 1-2-1 hunt is gone) .. +0.35 s; 200-0 up to +2.3 m (the twist winding at each downshift). Feel untested on a wheel |
| Gearbox damage (rpm window) | many | done | the gear request FUN_1422e5c90: an H-gate gear that grinds (clutch x rpm gap x (1 + (gas - 1) x controls_window_gain) >= the window) shrinks the valid shift window (drivetrain+0x11a8) by GearBoxData f20 damageRpmWindow x 0.003 x the session damage rate (world+0x3b8; evoview's EVOVIEW_DAMAGE) every step it grinds; a reset restores it (+0x11d8). Paddle / automatic shifts are forced and never grind. Needs an H shifter to test. EVOVIEW_NO_GEAR_DAMAGE=1 off. Gear fatigue found (RX-7 only, GearboxData f14-17): gearbox step FUN_1422e6a10 adds one S-N cycle per output-shaft revolution at |torque| / nominal (object +0x10d8, init near line 7941768); what zero health does is not traced. Unported. |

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
| Contact probes (three across the tread) | partial | 20261209: FUN_142622d10 casts, FUN_1426236f0 loads, FUN_142623d90 combines, called in that order by the tyre's main step FUN_142624350 (20260907: FUN_1423722b0 & co, the same three). In the hub's frame the probes start at x = 0.85 x width / 2 x (-1, 0, +1), z = 0.1 R x (+1, -1, +1) - the outer two ahead of the axle, the middle one behind - and the ray (RayCaster vtable 0x14605c9e8) runs from R above that point down the hub's own -y, so the camber and the body's roll tilt it. (The hub matrix is rows x, y, z, position - FUN_142b35190 / FUN_142b37a20 / FUN_142b379d0; the force step FUN_14261ca80 puts the lateral force along +x and the longitudinal one along -z with the slip speed w R + v . (-z): z is forward, the middle probe trails.) depth_i = (hit - tip) . the hit's normal, clamped to 0 .. radius - rimRadius; F_i = max(depth_i x rate + 400 kN/m x what is left under the rim radius + damper, 0); load = the mean of the three, and with F_i / sum as weights the depth and the normal are weighted means, the contact point lies R - depth down the MIDDLE probe's ray (0.1 R behind the axle), deflection = (load - the rim's share) / rate; sum <= 10 N: no contact. Two things come out of it besides: tyre+0x538 = left depth - right depth (m), which replaces the camber angle in the thermal model's row split (FUN_14267ebf0, x contactIMO), in the surface temperature the grip curve reads (FUN_14267f600) and in the tread the wear curve reads (FUN_1426206e0, x contactWearIMO; the wear's own split stays on the camber angle, FUN_14261c650); and tyre+0x540 = 1 + 1.5 (sum of the load shares squared - 1/3), 1 even .. 2 all on one probe, which is the SCTM's p[16]: the peaks D(Fz) and the load term of the peak slip are read at Fz x it (FUN_1427c84a0), and the wear rate is x it. A cambered tyre stands on its inner shoulder: M4 GT3 fronts at 4 deg, straight at 200 km/h, depths 0.6 / 10.7 / 20.2 mm, p[16] 1.29. The surface's ripple comes off each hit's height in the same function: sinHeight (1 + cos(z sinLength) sin(x sinLength)) - sinLength a wave number, so Imola's grass rolls over 12.6 m (trackdrive.rs `bump` had read it as a 0.5 m wave length) - and a fixed three-octave one where granularity is set (Ground::ripple). rigcar.rs `tyre_probes` / `Probes::load`, on by default; EVOVIEW_NO_TYRE_PROBES=1: the one contact of tyre_envelope. Not the game's: the ground is a height field here, so a probe is the triangle under its tip (the ray's own hit unless the hub leans far over an edge) and nothing above the probe's start counts (the game starts R higher); road_noise / road_features (a tiled noise added to the hit height, FUN_142b4e520) and the soft-surface branch of the vertical force (a surface with damping: rate x 0.75, damping x 5) are not ported. Pad, M4 GT3 (0-100 / 0-200 / 200-0 / skidpad 80 km/h 8.6 deg): 4.35 s / 10.85 s / 109.6 m / 1.46 g -> 4.40 / 10.85 / 111.1 / 1.40 (p[16] alone: 110.2 m, 1.43 g; the contact point behind the axle the other 0.03 g - balance at a fixed steer angle, not grip); MX-5 NA 10.40 s / 104.5 m / 0.91 g -> 10.40 / 104.9 / 0.89. Imola, the line driver, EVOVIEW_COLLIDE_LOG (per lap; out lap / flying lap): M4 GT3 load spikes over 3x the static corner load 346 / 381 -> 140 / 145 (on KERB 631 -> 318 over 330 s, over 30 kN 8 -> 2, the worst 38 -> 85 kN for one step on the last chicane's kerb), deflection over 6 cm 6 / 5 -> 1 / 0, contact normal turning > 20 deg in a step 0 / 1 -> 23 / 21 (the kerb ridges' own faces now, at a few hundred N), and the out lap's off at 2650 m into the wall is gone (lap 1:57.62 -> 1:57.64); MX-5 NA spikes 169 / 178 -> 114 / 120, deflection over 6 cm 18 / 18 -> 0 / 0. Cost: 3 ground queries a tyre where the envelope took 14 - the player's car step 0.208 -> 0.108 ms (M4), 0.345 -> 0.232 ms (MX-5). Kerb feel, turn-in and the FFB with the patch behind the axle want a wheel |
| radiusRaiseK | done | x 0.001 in the compound loader; radius += k \|w\| (AC1's RADIUS_ANGULAR_K) |
| rate_speed_gain | done | TyresData f33, new in the 20261209 build (0.0007 on 314 of 374 compounds). The rate function FUN_14261ffd0: the whole radial rate x (1 + gain x \|w\|) (gain at tyre+0x8c, w at +0x3b8) - +7 % at 100 rad/s. sctm.rs `Carcass::speed_rate`; EVOVIEW_NO_RATE_SPEED=1 off. Pad, M4 GT3 (0-100 / 0-200 / 200-0 / skidpad 80 km/h 8.6 deg): 4.30 s / 10.80 s / 109.1 m / 1.46 g -> 4.30 / 10.80 / 109.3 / 1.46 |
| Carcass flex (lateral/longitudinal K and C, normalToFlexRatio, depth gain) | done | TyresData f11-f14. The 20261209 force step FUN_14261ca80 has a switch (DAT_14673e218: 1 in the exe's data, read three times, never written) for a static carcass, FUN_142622ab0: the hub gets the patch force as it is, and the slip relaxation lengths become max(C / (flexK + radial rate), 0.05 m), C the SCTM's slip stiffness (out[9] / out[10] -> tyre+0x590 / +0x598: brushExponent x k x D x Fz, the secant \|F\| / \|slip\| once that is lower). Ported, the default: a slick's Ly ~0.30 m at small slip, 0.11 at the peak, Lx ~0.6 -> 0.24 (before: the data's relaxationLength, 0.1 x (2 - nd)). The switch's other side is the 20260907 build's moving carcass mass (FUN_1423752f0 / FUN_142626e50, integrator FUN_14236f600 / FUN_1426210d0: mass on K = flexK + rate, C = flexC x damping, the hub gets K x + C v): ported as EVOVIEW_TYRE_FLEX=dyn. EVOVIEW_NO_TYRE_FLEX=1: the data's lengths. normalToFlexRatio (f18): no compound sets it, neither build's loader reads it. lateralFlexDepthGain (f34, 0.4 when unset, tyre+0xd4), in the vertical force FUN_1426236f0: the outer contact probes' reach is R -+ gain x d x (width / 2) / (radius - rimRadius), d the carcass's lateral deflection (tyre+0x5a8: the static carcass's Fy / (lateralFlexK + radial rate) off the last step's force, FUN_142622ab0; the moving one's own state) - Fy is along the hub's +x (FUN_14261ca80) and the probe at -x gets the +, so the tread leans onto the shoulder the force comes from: an M4 slick at 10 kN has d 2.4 cm and its shoulders reach +-1.3 cm. It moves the probes' load shares (the SCTM's p[16], the row split), not the load. rigcar.rs, with the contact probes; EVOVIEW_NO_FLEX_DEPTH=1 off (and off with EVOVIEW_NO_TYRE_FLEX=1 / EVOVIEW_NO_TYRE_PROBES=1). Pad with the probes, depth gain off -> on: M4 GT3 4.40 s / 10.85 s / 111.1 -> 110.6 m / skidpad 80 km/h 1.40 g at 8.6 deg, 1.25 g at 17.2 deg, both unchanged; MX-5 NA 10.40 s / 104.7 -> 105.0 m / 0.89 -> 0.92 g at 8.6 deg, 0.87 -> 0.81 g at 17.2 deg (its near-upright outer front rolls onto the outer shoulder past the peak). Imola, the line driver: laps unchanged (M4 1:57.63, MX-5 2:37.4), M4 load spikes a lap 261 -> 271, MX-5 168 -> 155. Pad: 4.30 / 10.80 / 109.1 / 1.46 -> 4.30 / 10.75 / 109.4 / 1.46 (dyn: 4.30 / 10.80 / 109.1 / 1.46); turn-in and FFB build-up want a wheel |
| Damping modes (threshold, speed, deflection) | done | TyresData f29-f32; every stock compound is mode 2 (hystereticNando), 1 m/s, 0.5, 3. Coefficient FUN_142620400, force FUN_14261eaf0 (20261209; inline in FUN_142371a00 before): c = c0 x (deflectionDampingFactor d^2 + 0.5) x max(1 - clamp((\|v\| - threshold) x speedDampingFactor / threshold, 0, 1), 0.1), d = clamp(deflection, 0, 5 ref) / ref, ref = Fz0 / rate, c0 = damping + verticalDampK x core T (TyresThermalPatchData f2); force = c v (1 + a) / (1 + a + a^2), a = c dt / hub mass. Mode 0: c0; any other: none. On the three contact probes (rigcar.rs `Probes::load`, as FUN_1426236f0 calls it): the damper's speed is the probe's depth now - a step ago, over dt (the ground's own rise is in it, not only the hub's speed); the hysteretic mode has one damper, on the middle probe, at 3 c against 3 x the hub's mass (the same a) - the mean of the three probes then carries one c, and a kerb under a shoulder alone is sprung but not damped; the simple mode has c on every probe. EVOVIEW_NO_TYRE_PROBES=1: the one contact, the damper on the hub's speed along the normal, as before. sctm.rs `Carcass::damp_coef` / `damp_force`; EVOVIEW_NO_TYRE_DAMP_MODE=1 off. Pad against a damper of c on every probe: unchanged (M4 GT3 4.40 / 10.85 / 111.1 / 1.40; MX-5 NA 200-0 104.9 -> 104.7 m). Imola, the line driver, per flying lap: M4 GT3 load spikes over 3x the static corner load 145 -> 261 (one contact: 381), the worst kerb strike 85 -> 46 kN (one contact: 38), deflection over 6 cm 0; MX-5 NA 120 -> 168 (178), the worst 12 -> 66 kN for one step on Variante Alta's kerb (14) - the middle probe meeting a ridge 5 cm proud in one 3 ms step, held only by the a term (at most the force that stops the hub in the step). Lap 1:57.63 (M4), 2:37.4 (MX-5: 2:36.0 before, the first sector). Kerbs and bumps want a drive |
| Pressure reference | done | TyresPressureData f6 -> tyre+0xe4 (+0x110 in 20261209). setCompound FUN_142370760 / FUN_142622250 and the reset FUN_142370f30 / FUN_142622a60 start the tyre at it: the pressure when the setup gives none. The spring and grip terms stay on idealPressure. tyretherm.rs `Data::start_p`, pits.rs; EVOVIEW_NO_PRESSURE_REF=1 off. Pad: unchanged (4.30 / 10.80 / 109.3 / 1.46) |
| Kerb pressure loss | not found | curbPressureLossMult / curbPressureLossThreshold (TyresPressureData f9 / f10) are copied to the tyre (+0x98 / +0x9c; +0xbc / +0xc0 in 20261209) and nothing reads them there. Searched: every tyre function of the 20260907 decompile (0x1423680c0-0x142377350) for those offsets; 0x14261a000-0x14262a000 of 20261209 for float loads at them; the pressure-loss accumulator (+0x500 / +0x530) is written only by the blowout (FUN_142374820 / FUN_142626460, = ideal pressure) and the reset. Not ported |
| camberVerticalK | done | TyresCamberData f2 / f3. The rate function FUN_14236e6d0 / FUN_14261ffd0: rate x (1 + gain x smoothstep(\|camber\| / range)) (range in rad at tyre+0x270 / +0x2a0, gain +0x274 / +0x2a4; stock 5-8 deg, -0.1), and in the same function + verticalSpringK x core T (TyresThermalPatchData f1, stock 30-52 N/m per C). sctm.rs `Carcass::camber_rate`, tyretherm.rs `Tyre::spring_rate`; EVOVIEW_NO_CAMBER_K=1, EVOVIEW_NO_THERM_K=1 off. Pad: 4.30 / 10.80 / 109.3 / 1.46 -> 4.30 / 10.80 / 109.1 / 1.46 (skidpad 160 km/h 1.56 -> 1.57 g) |
| Blistering | done | FUN_142374350 / FUN_142625f90. The window is the first and last point of thermalPerformanceCurve at y >= 1 (compound loader). Over it, sliding (> 2 m/s, surface grip >= 0.95): blister += min(nd, 2.5)^blisterGamma x (core T - T_hi) x 1e-4 x grip x speed x blisterGain x dt, 0..100 %; it is the SCTM's p[9], both peaks / (1 + 0.2 x blister / 100) (sctm.rs had the term, unfed). No stock compound has a blisterGain (TyresThermalPatchData f21 / f22, absent in all 374): inert on stock tyres. The same function's cold graining came with it: under the window grain += min(nd, 2.5)^grainGamma x (T_lo - core T) x 1e-4 x grip x speed x grainGain x dt, and the slip-angle build-up and the rolling wear-off are now independent terms x the surface's grip, as there. EVOVIEW_NO_BLISTER=1 off. Pad: unchanged (4.30 / 10.75 / 109.4 / 1.46) |

All of the 2026-12 tyre rows on against all off (their EVOVIEW_NO_* set), pad (0-100 / 0-200 / 200-0 / skidpad 80 km/h 8.6 deg): M4 GT3 4.30 s / 10.80 s / 109.1 m / 1.46 g -> 4.30 / 10.75 / 109.4 / 1.46; MX-5 NA 10.45 s / - / 104.2 m (from 179 km/h) / 0.91 g -> 10.40 / - / 104.5 (180) / 0.91; 992 GT3 RS 4.35 / 12.80 / 115.6 / 1.11 -> 4.35 / 12.75 / 115.5 / 1.11; M4 GT3 on wets, wetness 0.6: 6.00 / 13.15 / 142.0 / 1.07 -> 6.05 / 13.30 / 142.2 / 1.07.

The contact probes, the damper on the middle one and the depth gain on, against EVOVIEW_NO_TYRE_PROBES=1 (same pad, after the driveline and box-collider merges): M4 GT3 4.35 s / 10.85 s / 109.6 m / 1.46 g -> 4.40 / 10.85 / 110.6 / 1.40; MX-5 NA 10.40 s / - / 104.5 m / 0.91 g -> 10.40 / - / 105.0 / 0.92.

## Chassis

| System | Status | Notes |
|---|---|---|
| Suspension (ODE links, coilovers, bump stops, dampers) | done | |
| Box colliders (75 cars) | partial | CarData f9 BoxColliderData {center, size, pitch_rotation_deg}: FUN_142408080 -> FUN_142407880 hangs each on the chassis body (RigidBodyODE slot 0x108, FUN_14250cd30; centre from the centre of mass, turned about X), category 4, collide mask 0x111 - the track's Surface (1) and objects (0x10), not its walls (2): those, and other cars, are the collider mesh's (FUN_142228ca0, mask 0x11e), so walls stay on the hull here. A box on the track mesh has its own contact (FUN_142514b50): only where the normal is within 41 deg of the car's up, friction 0.1, no bounce, soft ERP 0.6 / CFM 1e-4, 4 contacts a box, no collision damage. Here (floor_ground): the box bottoms sampled 3 x 3 against the ground, the 4 deepest solved as soft contact rows - not ODE's box-trimesh collider, so a kerb between samples is missed, and objects are not hit. Not the game's: boxes that reach the road at rest are raised to clear it by 5 mm (296 GT3 only: 38 mm - the rig stands lower than its plank allows; unraised its nose carried the front axle, 200-0 in 190 m). The floor's wear accounting (FUN_1424079b0 / FUN_142407b30, four zones at car+0x4c0) is not ported. EVOVIEW_NO_BOXES=1 drops them. Pad, M4 GT3 (plank 43 mm clear at rest, never touches): 0-100 4.35, 0-200 10.90, 200-0 109.7 m, 1.46 g with and without; of the 75 cars only the 296 touches on the flat pad (146 contacts, numbers unchanged). 40 s of Imola in the M4 identical with and without. Bottoming on kerbs untested |
| Collision damage zones | done | FUN_14222c1f0: 0.1 x rate x closing km/h (> 5) on front/rear/left/right + centre; walls, AI, online and traffic contacts |
| Suspension damage (bent tie rod) | done | FUN_142435f60 / FUN_1424360e0: min((zone mean - minVelocity) x gain, max) m of rack offset, random side |
| Damper / undertray damage | missing | undertray: FUN_142407b30 books box-collider ground contacts into four zones at car+0x4c0 (read as 100 - value by FUN_142407e90); no effect on the car found. Dampers: no code found |
| 4WS controllers | 7 | done | SteeringSystemData f1 fourWSControllers (RS 6, Purosangue, Huracan STO, Temerario, RX-7, AMG GT 63, 992 GT3 RS). FUN_1423fab20: the fronts' racks take -linearSteerRodRatio x the steer, the rears' the controller's output, both in rack metres; every suspension's steer setter (slot 0x30, e.g. FUN_1424360e0) slides the tie rod's body end along x by it, clamped to steer_lock x rod ratio / steerRatio. With modelled rods (double wishbones) the rear angle is the rods'; otherwise the rack per radian is the front's size with the sign that steers the rears against the fronts at 10 km/h (the Temerario's rods agree). Off while car+0x9310 is set (unidentified). Pad: 992 -3.7 deg at low speed and nothing above 60 km/h, RS 6 -4.9 deg low / +0.2 deg fast, Temerario under 0.3 deg. The 992's rear size is a guess (rod ratio from the front). EVOVIEW_NO_4WS=1 off. |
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
