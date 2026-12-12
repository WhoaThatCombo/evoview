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
| Performance modes | 29 | missing | override electronics, dampers, diff and AWD clutches; no stock setup picks one, so mode 0 |
| Electronic brake bias (EBB) | few | missing | |
| ERS / KERS | 4 | missing | 296 GTB, SF-25, Temerario, G63 |
| DRS | 2 | missing | SF-25, 992 GT3 RS |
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
| Engine damage (rpm/turbo) | 7 | missing | |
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
| Driveline torsion (stiffness, damping) | 42 | missing | |
| Gearbox damage (rpm window) | many | missing | |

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
| Slipstream | all | partial | model done; wakes not yet fed from MP / race AI cars |
| Aero damage (CD/CL) | many | missing | |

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
| Box colliders (75 cars) | missing | body-vs-world uses the hull |
| Suspension / damper / undertray damage | missing | |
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
