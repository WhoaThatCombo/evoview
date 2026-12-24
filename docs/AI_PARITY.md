# AI driver parity with AC EVO

What the game's offline AI driver does, from the decompiled exe, and what
evoview runs. Addresses: the current build 20261209 where its twin was
located (byte signature or headless Ghidra), the 20260907 full-text
decompile in brackets. `this` = the AIDriverEvo object, `car` = this+0x120
(the Car), `G` = the AI settings singleton (FUN_1417c91a0 -> DAT_146994100
[20260907], 0x428 bytes; ctor 20261209 FUN_14255f800 [FUN_1423cb310]).

The port: src/aidrv.rs, switched on with **EVOVIEW_AI=game** (default off:
evoview's own racing-line driver, trackdrive.rs LineDriver). Cross-check:
src/aidrv/aidrvxc.rs (`cargo test --release aidrvxc -- --include-ignored
--nocapture`).

## Classes

| Class | Address | What |
|---|---|---|
| AIDriverEvoBase | vtable [0x1455fe488], ctor [FUN_14246f1f0] | abstract base: spline position, look-ahead, push drift, car observer |
| AIDriverEvo ("AIDriverHybrid" in logs) | vtable [0x1455e7358], ctor [FUN_142261c30] | the race / hot-lap AI; PIDs at +0xb18 (steer: ctor FUN_142765ac0(+0xb18, 0.3, 0, 0.03), kp re-set every tick), +0xb2c (launch rpm) |
| AIDriverCommon.cpp | stepCarObserver [FUN_142479210] | not-moving retire after 5 s; the stance-change reaction delay +0xa64 = max(0, 0.3 - (push - 0.7)) + rand x 0.099 + 0.001 (x 15 in the launch stance 0x3e) |
| AICarDataCapabilities | ctor at [str "can't create AICarDataCapabilities_impl" 0x1423b06e0] | from the car's .aicardata: refuses without physics_hints, topspeed <= 10, or a plateau g outside (0.3, 10]; caps[0] = high / low plateau g (aero factor), [1] = low plateau g, [2] acceleration_G_forward, [3] acceleration_G_braking, [4] topspeed m/s; the three curves at +0x58 / +0x68 / +0x78 |
| AISplineReferenceSimulator | 20261209 FUN_1426748a0 (at 0x142674b00) | per spline point: radius = min(cap, payload radius) ("radius is zero: %d" throws), camber term atan / sin, the speed sqrt(R g (mu + tan)) with mu from the car's lateral g (FUN_142664550) - the reference lap the hot-lap / vAI tools record |
| AI settings (G) | ctor FUN_14255f800 [FUN_1423cb310] | the tunables below; the layout moved between the builds (see "Builds") |

## Data the AI reads

- The track's `<layout>.ideal_line.aisplinedata` (AISplineData): field 1
  the interpolating spline's points, field 2 one AISplinePayloadData per
  point (stride 0x80 in memory, read by FUN_142346210 [same]; +4 radius
  f2, +0x28 camber f7 (rad), grade f14, grip f15, sides / boundaries /
  walls; speedMS f1 and gas f12 are constants in the shipped files (13.8,
  0.78) and nothing reads them for the drive). Control points (field 7:
  push_multiplier_2, lookahead_multiplier, signed_radius) scale push and
  radius per section through vtable +0xe8 [FUN_142476ae0]. Imola: 2740
  points, 4859 m, payload radius >= 31.7 m, |camber| <= 0.085, grip
  0.95-1.02; recorded_half_car_width 1.121.
- The car's `data/*.aicardata` (AiCarData): physics_hints (lateral g
  plateaus, acceleration_G_forward / braking, topspeed, aero / tyres
  hints), pedals.brake_hint, steer.steer_gain, evo_adjustments, and three
  measured curves (acc_forward / braking / lateral, m/s against m/s^2) -
  of the six parity cars only the M4 GT3 carries the curves.

| Car | lat g low / high | braking g | brake_hint | steer lock / ratio |
|---|---|---|---|---|
| M4 GT3 | 1.381 / 1.507 (+ curves) | 1.364 | 1.142 | 258 / 13 |
| MX-5 NA | 0.761 / 0.742 | 0.823 | (0.7) | 504 / 15 |
| 288 GTO | 1.069 / 1.036 | 0.818 | (0.7) | 495 / 15.5 |
| 718 GT4 CS MR | 1.290 / 1.290 | 1.392 | (0.7) | 450 / 14 |
| Giulia GTAm | 1.054 / 1.033 | 1.074 | (0.7) | 410 / 12 |
| 992 GT3 RS | 1.217 / 1.201 | 1.346 | (0.7) | 450 / 14.1 |

## The step (vtable slot 1, [FUN_142268db0])

Every physics step: the state / orientation (vt +0xa0 [FUN_1424781e0]),
the push factor (+0xd88, [FUN_142278360]: the drifting push +0x318 x the
spline section's push x 0.8 on a hot lap / 0.95 in the pit lane), a sine
wobble timer, the push drift (vt +0xa8 [FUN_142479870]: every 30-240 s a
new target push + (1 - consistency) x rand[-0.1, 0]), pit-lane logic
[FUN_142479a50], the car observer (vt +0xb0). Then **every 3rd physics
step** (counter this+0xe1c, staggered per car mod 3) with dt x 3:

1. Spline position and look-ahead (vt +0xb8, FUN_1424bb6e0 [FUN_14247b920]):
   the car's spline position (+0x140 = car+0x8618 in 20260907; 20261209
   car+0x8200), look-ahead **L = max(0.665 v, 5) m** (G+0x90 [G+0x8c]
   0.665; in the pit lane max(0.2 v, 5) and L / 7; mode FUN_14222b780:
   max(0.2 v, 3) + 5, / 2); a second short point at L / 5.
2. Opponent awareness [FUN_142272fe0]: lateral avoid offsets (+0x2a0,
   smoothed +0xde4) - zero for a lone car.
3. Steering ([FUN_142278940]; its 20261209 twin is not located - the
   earlier FUN_142846e00 is a triangle / capsule collision test).
4. Gears [FUN_142277740].
5. By stance: 0 -> brake 0.95 gas 0; 1 / 2 -> brake 0.2; 0x3e (launch) ->
   gas from a PID (+0xb2c) toward an rpm; else the drive [FUN_142274df0].

Controls out: gas = clamp01(+0xe84), brake = clamp01(+0xe88), steer =
clamp(+0xa08, -1, 1), clutch 1.

### Steering ([FUN_142278940])

- Under 5 km/h the PID resets.
- target = [FUN_14226e440](L, spline, dt, K): **the aim point** (below), in
  the car's frame, **asin(x / sqrt(x^2 + z^2)) x K**, K = [FUN_1424776f0] x G+0x70 [G+0x54] (7.0) - or the car's own
  value at (car+400)+0x24 when positive. [FUN_1424776f0] = |1 / ((steer_lock
  / steerRatio) x 0.028)| = 1 / (0.028 W), W the road-wheel lock in degrees
  (car+0x408 / +0x40c).
- The aim point ([FUN_14226e440], race mode - this+0x144 != 1, G+0x12c
  [G+300] = 1; correction: in 20261209 the G ctor FUN_14255f800 writes the
  dword 0x10100 at +0x12c, so the byte +0x12c is 0 and +0x12d / +0x12e
  are 1 - in AIDriverEvoNext +0x12c gates the plan's lateral offset,
  off): not the line point L on but a point on the **cubic
  Hermite curve** [FUN_1423b26d0] (20261209 FUN_142664cd0, nine callers)
  from the car (P0, the body position) to the line point L on (P1, with
  the lateral offset: the avoid offset +0xde4 + +0x2a0 + a slow pull f +=
  (clamp(+0x2a0 - car offset +0x8620, +-0.5) x 0.5 - f) x G+0x98 [G+0x94]
  0.2 x dt), at **t = G+0x94 [G+0x90] = 0.666**; the tangents T0 x 0.45 x
  |P1 - P0| and T1 x (1 / 0.45) x |P1 - P0| (G+0x98 [G+0x94] = 0.45). T0
  (+0x270, [FUN_1424781e0]) = the car's velocity direction (its forward
  under 1 m/s), turned about the smoothed angular velocity (+0x288: w_s
  += (w - w_s) x 2 dt, DAT_145c98ac0 = 2.0) by |w_s| x G+0x8c x G+0x90
  (0.665 x 0.666 s; on while DAT_145c98ac9 = 1); T1 (+0x208) = the line's
  direction at P1 (its payload). Then (DAT_145c94400 = 1) the aim's
  nearest line point and its payload's side widths (+0x10 / +0x14):
  past width - the car's half width (car+0x338) on its side, the aim is
  pushed back along up x tangent by the excess. On a hot lap (+0x144 = 1)
  the line point itself is the aim. The curve aims at ~2/3 of L, along
  where the car is already going, so a high-gain PID cuts a corner by
  far less than aiming at the line point L on (Imola's line runs 0.1 m
  from the inside edge at Tamburello: a 2 m cut is all four wheels off).
- PID [FUN_1427659e0] (err = set - measured; i += err dt; kp err + ki i +
  kd (err - prev) / dt; NaN resets) run as (0, target, dt x 3) with **kp =
  G+0x6c [G+0x50] 0.67 x steer_gain** (+0xb40: 1.0, or aicardata
  steer.steer_gain when > 0), ki 0, **kd 0.03**. In the pit / mode x
  [FUN_142475400]. G+0x3c = 0: no blend with the second point.
- Clamp +-0.9. Above 30 km/h the **slip window**: the front tyre with more
  load, its slip angle a (deg, signed against the steer) and its peak slip
  at that load ([FUN_14236eb70], x 1.05): lo / hi = ((a -+ 1.05 peak) x
  |ratio| / (0.028 W)) / steer_lock + previous steer. At the peak the
  window ends at the previous steer: no more lock than the tyre can use.
- Rate limit per tick: [FUN_1424776f0] x 0.3 (0.01 for 500 ms after the
  event at car+0x8c40).
- -> +0xa08 (and +0xdf4, the previous).

### Target speed ([FUN_14226f070], from the drive)

- Read **0.1 v + 2 m** on (+0xe08). Radius [FUN_14233fa20]: spacing s =
  clamp01((R_payload / (|offset x 0.45| + 1) - 20) / 55) x 12 + 8 m;
  points at pos - s, pos, pos + s ([FUN_142342270], with the offset); the
  circumradius |P3 - P1| / (2 sin(pi - acos(cos))) in the ground plane,
  10000 when in line; x the section's radius multiplier (vt +0xe8).
- mu = lateral g at the car's speed (FUN_142664550 [FUN_1423b1f50]: a
  per-1-m/s table when built; else the lateral curve(v) / 9.806 x 0.89
  (DAT_145c964ac); else the low plateau up to 22.22 m/s, above it low x
  (1 + (aero - 1) x ((v - 22.22) / 100)^1.5)) x the payload grip.
- **v = sqrt(R x 9.806 x (tan(camber) + mu))** (FUN_142b4f260
  [FUN_14287d7e0]; 0 when the sum is not positive).
- The drive [FUN_142274df0]: min(999, v) -> FUN_1424b66a0 [FUN_1424771c0]
  **v x sqrt(push^1.7 x G+0x74)** (ai_push_gamma 1.7; **G+0x74 = 0.95 in
  20261209**, its 20260907 twin G+0x5c = 1.0 - so the December AI corners
  2.5 % slower at the same push); stance caps (0x3c / 0x3d / 0x3f: pit
  limiter, start); understeer factor [FUN_14226e350] > 0.7: v /= (1 + 0.15
  f).

### Braking point ([FUN_14226cc70])

A braking run simulated from the car's speed along the line: steps of 1
m (to 10 m), 2 (50), 3 (100), 4 (150), 6 (to 300 m), until the simulated
speed reaches 0. At each point:

- the corner speed: sqrt(R' g (mu + tan camber)) pushed as above, R' =
  the three-point radius x the section multiplier x **G+0x74 again** x an
  aero factor (FUN_1424023d0 on a smoothed tanh(v^2 k) + 1, outside hot
  lap; 0.8 on a hot lap), mu = lateral g at the SIMULATED speed x payload
  grip x tyres_hint (+0xc14) x (1 - an opponent factor);
- if below the simulated speed (and below the target so far): the brake
  target (+0xab0 speed, +0xac4 the excess, +0xab8 position, +0xac8
  distance);
- the deceleration: 0 when the lateral g used (FUN_14287d770: v^2 / R / g -
  tan camber) is at or past mu, else **min(cap, sqrt(mu^2 - lat^2) / mu x
  braking g x 9.806) x the brake multiplier** + grade x g, floored at 0.
  - braking g [FUN_1423b1740] (g in both paths): **p3 x caps[7] x p4 x
    (the braking curve(v) / 9.806, or acceleration_G_braking)** + p5; p3 =
    sqrt(push) ([FUN_142475d10] = pow(push, 0.5)) less a 0.003 x distance
    term (0 here), p4 = the payload grip, p5 = 0; caps[7] = the
    capabilities ctor's last argument = push x **0.9 with a braking
    curve, push x 1.5 (G+0xd4 [G+0x108]) without** (the AI car data
    loader, 20261209 0x1424cb90a..0x1424cb99b [0x14226ff51..]: param_5 =
    push x 0.2 / x G+0xdc 0.01, param_6 = push x G+0xd4 1.5, / 1.5 x 0.9
    with the curve; caps = [hi/lo, lo, acc_fwd, acc_brk, top/3.6, param_4 x
    lo, acc_brk x param_5, param_6]);
  - cap (local_14c) = [FUN_1424034e0]((T - T bias) / r_rear + T bias /
    r_front) x 2.1 over the mass with fuel [FUN_142226990]: 1.05 x the
    four wheels' brake force at full pedal / m;
  - the brake multiplier +0x20 (= +0xb44) = 0.7, or pedals.brake_hint when
    > 0 - **capped at 0.93 in 20261209** (loader 0x1424cb865..0x1424cb88c:
    min(0.93, hint) when the global byte G+0x160 is set, which the G ctor
    FUN_14255f800 sets (word 0x0101 at 0x14255fa98); 20260907's twin
    G+0x1c8 is 0, the hint uncapped). The M4 GT3's 1.142 -> 0.93;
- v -= dec x ds / v; the target speed's point (0.1 v + 2 m) is checked
  when the run passes it (interpolated).

**brake = (v - target) x 0.55** when a target was found. The drive then:
at a full brake with an excess under 5 m/s, a light brake (excess / 5)
if the deceleration needed is >= 0.2 g, else none; x 0.99 x the lock
pedal ([FUN_142403680]: per axle mu(Fz) Fz r over the axle's brake torque
at full pedal, the lower; mu(Fz) the tyre's peak friction at its load,
[FUN_14236e570] K Fz^ls / Fz / (1 + 0.2 wear) then [FUN_14236e470]'s
thermal / pressure factors); with a target the target speed drops to it.

What the M4 GT3 plans at 53 m/s (190 km/h): the curve's 29.5 m/s^2 x 0.9
x 0.93 = 2.51 g, against 3.44 g in the first port (curve x 1.142) - it
braked ~30 m late for Tamburello and slid wide at 2.4 g lateral. The five
cars without a curve plan acceleration_G_braking x 1.5 x 0.7 (1.05 x)
instead of x 0.7.

### Throttle ([FUN_142274df0])

gas = clamp01(gain x (v_target - v) x gasGainHint (+0xc30, 1) x push +
feedforward), **0 while a brake target stands**; gain = 1.5 /
[FUN_142403f50] (the full-throttle drive force over the driven tyres'
grip; / the worst slip ratio when that is over 1.5) x lerp(0.4, 1,
clamp01((push - 0.8) / 0.2)); the feedforward [FUN_1424018a0] is the
throttle that holds the speed against the car's resistances (bisection,
5 steps). Then: an exit-mistake lift (+0x1e4), off-track caps, the
limiter (rpm >= 0.99 x limiter: gas x 0.5), gas <= clutch above 10 km/h,
the pit limiter (gas 0, brake 0.25), per-wheel brake multipliers.

### Gears ([FUN_142277740])

(20260907; 20261209: "The gears" below.) G+9 = 1: the car's own EVO autoshifter (car+0x7990 = 1, FUN_142405a30) -
every car but the F2004 (+0xdc8). Stances 0 / 1 / 2 never shift. The
manual path (unused with the autoshifter): upshift at +0xb48 (limiter x
0.9 or AiGears.upshift_rpm), down at +0xb4c %.

### Skills, randomness, mistakes, racecraft, pits (documented, not ported)

- setSkills [str "AIDriverEvo::setSkills aggro push" 0x142478ce0]: push
  +0x24 clamped [0.8, 1], aggression +0x28 [0, 1], consistency +0x3c from
  both, the push drift's start +0x318. The ctor rolls the per-driver
  randoms (mistake timers).
- gflags: ai_push_gamma 1.7 (DAT_145c9a4a8), ai_disable_brake_mistakes,
  ai_disable_exit_mistakes, ai_disable_psychological_pressure,
  ai_disable_slipstream, ai_disable_variations, ai_simulated_pressure;
  DAT_145c93bd8 0.33 / DAT_145c93bdc 1.0 (radius helpers).
- Opponents: [FUN_142272fe0] builds lateral offsets from cars around
  (0x440-byte entries, [FUN_142474820]); following uses a PID
  [FUN_14278ea00] (0.0504 / 0.00328 / 0) on the gap; the brake run lowers
  corner speeds by an opponent factor and takes a slower car's speed as a
  target (+0xabc).
- Pit entry / lane: [FUN_142479a50], the pit-lane look-ahead, 0.95 push,
  the limiter.

## The port (src/aidrv.rs, EVOVIEW_AI=game)

Ported: the look-ahead, the steering target + PID + clamp + slip window +
rate limit, the three-point radius, the lateral g (curve / plateau), the
target speed with push and G+0x74 = 0.95 (EVOVIEW_AI_SPEED_K overrides;
1.0 = 20260907), the braking run and its brake output (with the light
brake near the target and the lock pedal), the throttle's P term, the
limiter halving, the autoshifter (evoview's auto box). Push 1.0
(EVOVIEW_AI_PUSH, 0.8..1).

Porting errors fixed 2026-12-15 (branch parity-aidrv2), each behind its
own switch (`aidrv::Fixes`; "0" restores the earlier port):

| switch | default | what |
|---|---|---|
| EVOVIEW_AI_BRAKE_SCALE | on | the braking g x sqrt(push) x caps[7] (push x 0.9 with a braking curve, push x 1.5 without) x the tyre grip ([FUN_14226cc70] -> [FUN_1423b1740]); the port used the curve's g as is |
| EVOVIEW_AI_DECEL_CAP | on | the run's deceleration capped at 1.05 x the brakes' full torque / radius / mass (local_14c) |
| EVOVIEW_AI_HINT_CAP | on | the brake multiplier min(0.93, brake hint) (20261209, G+0x160) |
| EVOVIEW_AI_LOCK_MU | on | the lock pedal's mu = the tyre's D(Fz) at the wheel's load ([FUN_142403680]) instead of the plateau g |
| EVOVIEW_AI_HERMITE | on | the steering aims at the cubic Hermite point t = 0.666 from the car (tangent: velocity rotated by the smoothed yaw rate x 0.665 x 0.666, scale 0.45) to the look-ahead point (tangent: the line's, scale 1 / 0.45), shifted by the slow pull ([FUN_14226e440] -> [FUN_1423b26d0]); the port aimed at the look-ahead point |
| EVOVIEW_AI_AIM_EDGE | on | that aim pulled back inside the payload's side widths less the car's half width (DAT_145c94400 = 1) |
| EVOVIEW_AI_RAW_LINE | on | the AI drives the ideal line as the file has it (the one its payloads describe), not evoview's line moved off grass / walls for the line driver |
| EVOVIEW_AI_GAS_GAIN | on | the throttle gain 1.5 / the traction ratio (full-throttle drive force in gear over the driven tyres' D(Fz) Fz, [FUN_142403f50] / [FUN_1424049c0]) instead of 1.5 |
| EVOVIEW_AI_GAS_SLIP | **off** | that gain also / the largest wheel slip over 1.5 (car+0x8e28.., wheel+0x3c8 smoothed at 8 / s); wheel+0x3c8 is not identified, taken as the tyre's normalised slip |
| EVOVIEW_AI_PAY_RADIUS | **off** | the corner radius from the payload (min(9999, R), the 20261209 planners) instead of the 20260907 three-point circle |

20261209 behaviour added 2026-12-15 (branch parity-aidrv3; AIDriverEvoNext,
see below), each on by default and "0" restoring the aidrv2 port:

| switch | default | what |
|---|---|---|
| EVOVIEW_AI_SLIP_CAP | on | the wheelspin cap of FUN_1424d06a0: the driven axle's load-weighted relaxed slip ratio (tyre+0x3b0 x v / max(v, 10), clamp01; 20 ms rise / 80 ms fall) past 0.06 caps the gas at clamp01(1 - (s - 0.06) x 30) |
| EVOVIEW_AI_PLAN / _LAUNCH / _SS_LINE | on | "The race plan" and "The standing start" below |
| EVOVIEW_AI_SS_FF | 1 | FUN_1424c9e10, the steady-state steering term added to the target (FUN_1424c6b40): (wheelbase x curvature + front slip angle - rear slip angle) in steer units, less the aim angle a car on the line would see (the Hermite from the line point, + the rear axle's offset and slip), x clamp01((v - 10) / 10); the slip angles from steer.front_slip_deg_per_g / rear_slip_deg_per_g (3.65 / 2.41 when absent), the rear's smoothed |
| EVOVIEW_AI_YAW | on | FUN_1424cc2a0, the yaw-rate term added to the PID output |
| EVOVIEW_AI_NO_RATE | on | FUN_1424c85d0's limiter: no rate limit, the clamp 0.9 opening to 1 at 0.11 / s on one side (=0: the 20260907 rate limit and +-0.9) |
| EVOVIEW_AI_GAS_FF | on | a hold-throttle feedforward added to the P term (FUN_142693250's bisection against the static aero drag; the game's resistance figure FUN_14253a800 and its accel-demand PID are not ported) |

The race's AI opponents (src/race.rs, set up in main.rs) now drive on the
game's AI by default (`aidrv::race_game_ai`); EVOVIEW_AI=line restores
evoview's line driver. The pad / test bots and `--drive-test` keep
EVOVIEW_AI=game as the switch. A 200 s race at Imola (M4 GT3, `--ai 5`,
the simple car model): game AI - every opponent completes a lap (1.21-1.30
laps), 3 stuck / 5 resets, 93 car contacts; line driver - 1.04 laps for
the leader, one car with none, 7 stuck / 7 resets, 59 contacts (race.rs's
passing offsets were not applied to the game AI's line, so the cars ran
closer together; since branch parity-aipass the racecraft below steers
and brakes the game-AI cars round each other - see "Racecraft").

Simplified / left out (and why):

- the throttle feedforward ([FUN_1424018a0]) is 0 with EVOVIEW_AI_GAS_FF=0
  (else the hold throttle against the aero drag); the understeer
  limiter (front wheels' slip over the rears' > 1 while steering above
  30 km/h caps the target at the present speed x (1 - 0.1 x excess),
  +0xc18 / +0xc2c) is not ported (its slip quantity is the unidentified
  wheel+0x3c8);
- the aero factor on the brake run's radius, the understeer factor (the
  target / (1 + 0.15 f) when f > 0.7, [FUN_14226e350]);
- mistakes, push drift, opponents, slipstream, pits, launch stance:
  documented above, not ported (the racecraft: see "Racecraft" below);
- the payloads are matched to the line by index;
- recovery: the game retires a car stuck for 5 s; here evoview's line
  driver takes over to back out / rejoin / when 6 m off the line.

## Builds

- G layout moved: kp 0.67 G+0x50 -> +0x6c, K 7.0 +0x54 -> +0x70, the
  speed multiplier +0x5c (1.0) -> +0x74 (**0.95**), look-ahead 0.665 +0x8c
  -> +0x90 (FUN_14255f800 vs FUN_1423cb310). The push scaling reads
  +0x74 in 20261209 (FUN_1424b66a0 disassembly: `vmulss xmm2, xmm6,
  [rax+0x74]`).
- 20261209 twins located: FUN_1424bb6e0 (look-ahead), FUN_142664550
  (lateral g), FUN_142b4f260 (corner speed), FUN_1424b66a0 (push),
  FUN_14255f800 (G ctor), FUN_1426748a0 (reference simulator),
  FUN_142664cd0 (the steering's Hermite aim curve, byte signature), the
  AI car data loader at 0x1424cb780.. (found through the capabilities
  ctor's caller 0x1424cb99b; the earlier signature match FUN_142547d40 is
  a car step). **Not** twins: FUN_142846e00 (a triangle / capsule
  separating-axis collision test, not the steering) - the 20261209
  steering is not located. The rest by the 20260907 decompile only.
- The brake multiplier: min(0.93, pedals.brake_hint) in 20261209 (G+0x160
  set), the hint as is in 20260907 (G+0x1c8 = 0).
- The G constants the steering reads kept their values one slot on:
  look-ahead 0.665 (+0x90 [+0x8c]), Hermite t 0.666 (+0x94 [+0x90]),
  tangent scale 0.45 (+0x98 [+0x94]), pull rate 0.2 (+0x9c [+0x98]).
- **The 20261209 race drive is rewritten**: FUN_1424d06a0 (it calls the
  braking g at 0x1424d101c) drives from a per-car plan table (the
  session's FUN_1424feb90(session+0x398, car)+0xdf38; plans at +0x2c8 /
  +0x448 / +0x5d0, fields +0x4 / +0xc / +0x10 / +0x44 / +0x4c read at d
  and d + max(v x G+0x140 (0.1), c) through FUN_140028e57) with an
  acceleration-demand controller (PIDs FUN_142a58200); the hot-lap path
  without a plan goes to FUN_1424d5320 ("[PITPLAN] legacy curvature
  fallback"); with neither: gas 0, brake 0.25. Its planners use the
  payload's own radius (the reference simulator FUN_1426748a0: R =
  min(9999, payload radius); braking passes FUN_142674ea0 (budget 1 -
  lat / (mu / (tan camber + 1)) - margin), FUN_1426753c0 (ellipse
  sqrt(max(0, (caps[5]^2 - lat^2) x grip x p3) x caps[7]), min with the
  braking g), FUN_1427223b0 (super-ellipse (1 - r^n)^(1/n), n = max(1, 2
  caps[7]))). The 20260907 online braking run this port transcribes has
  no confirmed 20261209 twin; the port stays on the 20260907 drive with
  the 20261209 constants where they are known.

## The 20261209 driver: AIDriverEvoNext (2026-12-15, branch parity-aidrv3)

The shipped build has no AIDriverEvo any more: its RTTI holds only
AIDriverEvoBase and **AIDriverEvoNext** ("Creating AIDriverEvoNext for car
{}", source ksPhysicsAC\ai\AIDriverEvoNext.cpp), vtable 0x146038990, ctor
FUN_1424c2110, AI car data loader FUN_1424cb710. 20260907 carries the
class name too but no vtable for it. `this` below is the
AIDriverEvoNext, car = this+0x128, G = the settings object
(FUN_1412fdec0 -> ctor FUN_14255f800).

**The step** (vtable slot 1, FUN_1424c5e70) runs every physics step with
the step's own dt (20260907: every 3rd step with dt x 3): FUN_1424d7750,
vt +0xb8 / +0xc0 / +0xc8 (FUN_1424bb6e0 the spline position and
look-ahead), FUN_1424cea50, a 3-step counter (+0xb1c) only for the
spline re-match FUN_1424d6a10 / FUN_1424c66a0, then FUN_1424d4260
(overtake state), **FUN_1424d85d0 the steering**, FUN_1424d3c90 (gears,
pit / launch), the stance (0: brake 0.95; 1 / 2: brake 0.2; 0x3e:
launch; else **FUN_1424d06a0 the drive**), the controls: steer =
clamp(+0xa30, -1, 1), gas = clamp01(+0xc84), brake = clamp01(+0xc88),
clutch = clamp01(FUN_1424d4680). Every car on track needs a **plan**:
the session's per-car corridor plans (FUN_1424feb90(session) + 0xdf38,
FUN_142435da0 by car; plans at +0x2c8 (race), +0x448 (an alternative
taken when +0x448 / +0x518 are set and +0x5cc is not), +0x5d0 (hot lap)),
built by the session's planner FUN_1426f5380 -> FUN_1426f7850 per car;
each plan is a path along the spline from +0x10 (spline fraction), +4
its spline id, sampled by FUN_1427369b0 (position, direction, a valid
flag at +0x60) and carrying speed channels at +0xd0 (FUN_142746040 /
050 / 060 = channels +0x10 / +0xc / +0x4, FUN_140028e57 also +0x44 /
+0x4c). Without a plan the race drive gives gas 0, brake 0.25
(FUN_1424d06a0 LAB_1424d30f2) and the steering keeps its last value;
the hot lap falls back to FUN_1424d5320 ("[PITPLAN] ... legacy curvature
fallback").

### The 20261209 steering (FUN_1424d85d0)

- Under 5 km/h (DAT_14349a694 against v x 3.6) the PID (+0xb38) resets.
- The plan's curvature at the car: FUN_1424cca80 samples the plan at the
  car (0) and 4 m on (DAT_1434b22bc); +0xbd0 = atan2(cross, dot) of the
  two directions / their distance (valid flag +0xbd4). A plan change
  (+0xb78) sets +0xb7c (the PID's derivative reset).
- The aim (FUN_1424cc940 -> FUN_1424cca80): the plan point the look-ahead
  (+0x258, FUN_1424bb6e0's max(0.665 v, 5)) on; when the plan has no
  point there nothing is steered (+0xb7c set). G+0x12c (lateral offset
  from the plan, FUN_14248e0c0) is 0 in the ctor: off.
- The target (FUN_1424c6b40, race: last argument 1): the Hermite point
  (FUN_142664cd0) from the car (tangent this+0x278) to the aim, t = G+0x94
  0.666, scale G+0x98 0.45 - as ported; the point's nearest spline point
  and payload (G+0x12d = 1: FUN_1425d8070) and FUN_1424cd130 the push
  back inside the corridor (the payload's sides, the other cars' plans);
  then asin(x / |(x, z)|) in the car's frame x K (FUN_1424ce5d0 = G+0x70
  7.0, or the car's (car+400)+0x24 when positive, x FUN_1424b6b20); plus
  FUN_1424c9e10, a lateral-offset term from the plan (curvature,
  the front / rear slip angle gradients, the load factor, decaying at
  exp(-dt / max(DAT_146745c00 / 1000, 0.01))): `ss_term`. +0x330 = the target.
- The target jump smoother: on a plan change +0xb88 += clamp(previous
  target - target, -0.06, 0.06), decaying x exp(-dt / 0.05).
- **The PID** (FUN_1424cc850): kp = FUN_1424ce5a0 = G+0x6c 0.67 x +0xb54
  (steer.steer_gain), kd +0xb40 = 0.03, run (0, target, dt); on a mode
  change its previous error is set to -target. **Plus the yaw-rate term
  FUN_1424cc2a0** (G+0x1d4 = 1 in the ctor): blend = clamp01((v - 10) /
  10); r_des = v x the plan curvature, or (|d|^2 > 1 and |v| > 1) the arc
  from the axles' midpoint through the aim, (d . perp(v)) x 2 v / |d|^2;
  delta = (wheelbase / v + 0.017453 x +0xb58 / (max(0.1, +0xbdc) x 9.806)
  x v) x (r_des - r), clamped to the road-wheel lock (car+0x3f0 / |car+0x3f4|
  in rad); out = delta x 57.2958 / W x blend. +0xb58 / +0xb5c =
  steer.front_slip_deg_per_g / rear_slip_deg_per_g when both are positive,
  else 3.65 / 2.41 (loader 0x1424cb88f..0x1424cb904); +0xbdc = the sum of
  the four loads / (m g) smoothed at 1 - exp(-dt / 0.05) (FUN_1424c9e10).
- **The limiter** (FUN_1424c85d0, writes +0xa30): no rate limit; the
  clamp is clamp(|s|, 0.9, 1) opening at 0.11 / s (DAT_146038ff0) while
  the steer keeps its side, back to 0.9 when it changes (+0xb6c / +0xb70);
  the slip window as in 20260907 (the more loaded front tyre's slip angle
  tyre+0x3a8 against 1.05 x its peak FUN_142620640, above 30 km/h) but
  centred on that wheel's actual angle in steer units (FUN_142467b00, the
  steering ratio learned from the actual / commanded wheel angles +0xb74
  when G+0x12e) and divided by lock x that ratio; window first, then the
  clamp; with a plan flag (+0x620) x clamp01(v / G+0x22c).
  (Ported as slip_window_dec, 2026-12-23: until then evoview kept the
  20260907 gain 1 / (0.028 W^2), which grows from tick to tick under 18
  degrees of lock; the learned ratio is taken as 1.)

### The 20261209 drive (FUN_1424d06a0)

An acceleration-demand controller on the plan:

- Per wheel (tyres at car+0x1c40, stride 0x1178): A = tyre+0x418 (the
  normalised slip, 1 = the peak; the launch PID FUN_1424d4680 aims it at
  1.2) and B = tyre+0x3b0 (the relaxed slip ratio, written by the tyre
  step FUN_14261ca80 at 0x14261cef2; negative braking). B x v / max(v, 10)
  (and x cap / A when A passes the cap +0x101c, FLT_MAX from the ctor).
  Smoothed with a 20 ms rise / 80 ms fall: A per wheel (+0xc50..+0xc5c),
  the load-weighted clamp01(B) per axle (+0xc60 front / +0xc64 rear),
  the wheels' lock clamp01(-B) x min(1, Fz / mean axle Fz) (+0xc68 /
  +0xc6c), the driven axle's A (+0xf50; drive type car+0x100 -> +0x68: 0
  rear, 1 front, 2 both).
- **The wheelspin cap**: the driven axle's +0xc60 / +0xc64 (the larger on
  AWD) past 0.06 caps the gas at clamp01(1 - (s - 0.06) x 30)
  (DAT_14603581c, DAT_143481074): full gas to 6 % slip ratio, none from
  9.3 %. This is how a car without traction control is kept from spinning
  out of a corner. (20260907 [FUN_142274df0] instead divided the gain by
  the worst smoothed wheel+0x3c8 over 1.5.)
- The demand: the plan's speed la = max(v x G+0x140 0.1, 2) m on, as the
  acceleration to reach it there (FUN_14265f650 x 9.806), between the
  braking limit and the car's forward acceleration at v (FUN_142663ef0:
  the .aicardata acceleration table / curve, g x 9.806); a brake mode
  with a 0.3 m/s^2 hysteresis about the coasting deceleration.
- The throttle: feedforward f0 = the hold throttle (FUN_142693250: five
  bisection steps for the throttle whose drive force (FUN_1426963b0)
  reaches the resistance FUN_14253a800(car+0x1b08) x 9.806) scaled
  linearly to 1 at the car's acceleration (to 0 at the coasting
  deceleration below), plus a PID on the acceleration (+0xc18: kp
  0.05036, ki 0.00328, ctor 0x1424c2d2e) with output limits [-ff, cap -
  ff]; braking through a second PID (+0xc20, same gains); launch PID
  +0xc30 (0.5 / 2).
- Then the 20260907 tail: gas <= clutch above 10 km/h, wheel brake
  multipliers, stance 0x41 caps.

### Two port errors that shook the wheel (2026-12-23)

Beside the ten recordings evoview's AI worked the wheel two to fifteen times
rougher than the game's (rms of the steer less its 0.3 s mean, straights and
corners: 488 0.063 / 0.025, E30 0.048 / 0.014, TS040 0.185 / 0.044, T-180s 0.13 /
0.009), 12 to 15 times a second. Two causes, neither in the laws:

- **The plan's direction.** FUN_1424cca80 -> FUN_1427369b0 has a place off the
  spline and a direction between the points' own (payload +0x3c..+0x44) with the
  offset's slope between the nodes'. evoview took differences over 1 m of the
  straight pieces between the line's points, 2 to 5 m long: the direction stood
  still and jumped at every point, and the steady-state term and the yaw-rate
  term multiply the bend over 4 m. `GameAi::curve` / `way`: a cubic through the
  points and their directions. Both put right: 0.017, 0.010, 0.061, 0.020.
- **The rate in the steering PID is smoothed**: FUN_142a2eeb0 has a time constant
  at +0x10, 0.02 s here (this+0xb48, ctor 0x1424c2110). It went in as it came,
  which with the first shook a car with stiff dampers off its front wheels (the No
  Hesi NSX-R at Monza).

Steering at each physics step as the game does, instead of once a frame, was
tried: no difference in the ten, and light AC1 cars (the 595 SS) shook. Left out.

## The race plan (2026-12-23, src/aiplan.rs, EVOVIEW_AI_PLAN)

Who and when: the session's planner runs every DAT_146745c00 = 100 ms
(FUN_1427066e0 starts it as a task, FUN_1426dc3c0 / FUN_1426ecb30 /
FUN_1426f0ac0 -> FUN_1426f5380). For each car it first solves the corridor
(FUN_1426f7850), then the plans (FUN_1426f6a00): the start state
(FUN_1426fe1f0 -> FUN_1426fe6d0, FUN_1427034e0), the path (FUN_142737200) and
the speeds on it (FUN_14273eb20). With no car moved by 5 cm for three rounds it
only renews its clock (FUN_1426f9490).

**The plan does not start at the car.** With G+0x128 = 1 (ctor) the new plan
starts at the offset the last plan has where the car is. The car's own place is
taken only when there is no last plan there, or when the car has been more than
two half widths off it, and would still be in 0.665 s, for 0.665 s (G+0x90,
G+0x129; FUN_142737200's +0x20 timer). A car on a free road is therefore steered
along the racing line, as evoview's was.

The path: nodes at the spline's points and some between them (finest near the
car, G+0x110 4 / G+0x114 32), to 10.08 s x clamp(v, 27.8, 69.4) ahead (session
+0x24). The unknown is the offset q from the ideal line; FUN_1427245e0 finds the
least of (G+0xec = 1, box constraints by an active set)

    sum w (q'' + k^2 q)^2 ds + sum q'^2 ds + sum c (q - q_last)^2 ds

- k = the line's curvature (node +0x80); w = (v^2 x G+0x100 / a)^2, v and a the
  last plan's speed and lateral grip there (channels +0x4, +0x44 x 9.806; G+0xf0,
  G+0x104 on); c = 1 / (max(5, v)^2 x G+0x108 2.25 x the last plan's age), from
  max(5, 0.665 v) m on (G+0x107);
- q at the car fixed, the bend there free (G+0xfc = 0); the last node fixed at
  the first guess: the last plan's q, beyond it the string pulled tight through
  the road with slope 0 where nothing bends it;
- lo..hi = the payload's side widths less the half width, less the gates of the
  other cars (restrictions of 0x50 bytes, FUN_142721550). A plan started anew at
  the car also gets the band it can reach (1.1 x its grip over 0.1 s: G+0x11c,
  G+0x120). Not ported.
So an offset stays until an edge or a gate takes it. The two terms that would
pull it to the line's own bend (G+0xf4, G+0xf8) are 0 in the ctor.

The speeds (FUN_14272ab30 samples the plan every 3 m, 4 under load;
FUN_142740970): corner speeds from the plan's own curvature, ten passes, then
forward and back like the reference lap FUN_1426748a0. Not ported: evoview's
driver reads its corner speeds off the plan's points as before, and
`GameAi::replan` has its own pass for the w and a above.

evoview's differences: nodes every 4 m; the road always leaves room for the
line itself; the gates are racecraft.rs's (beside a car from the bodies' first
overlap to their last, `beside`), moved over at 2.5 m/s.

### The steady-state term's port error (EVOVIEW_AI_SS_LINE)

FUN_1424c6b40 hands FUN_1424c9e10 the plan's look-ahead **point** (its param_2)
as the end of the curve a car on the plan would aim along. The port handed it
the aim itself, 0.666 of the way there: the angle taken off was too small and a
car on the line was steered in early, the more the faster. That is why all of
the term put the F2004 over Monza's kerb, not the missing plan.

### Results

77 stock cars alone, 90 s at Monza and Imola, against the build before (mean
speed, drives with a car over 6 m off the line, slides over 30 deg or stops):

| | mean km/h | gone wrong |
|---|---|---|
| before: 0.6 of the term, fading, lift rule | 133.7 | 0 |
| all of the term, curve ended short, no lift rule | 133.2 | 5 |
| all, curve put right, no lift rule | 133.7 | 4 |
| all, curve put right, lift rule | 133.5 | 2 |
| that and the plan (now) | 133.5 | 1 (the F40 LM slides 32 deg once at Imola) |
| that without the lift rule | 133.5 | 8 |

So the lift rule (evoview's own) stays: it stands in for the game's speed plan,
which is what is left to port. The AC1 cars' slip angles per g are guessed from
their class; the Abarth 595s spin with all of the term and with the curve put
right, so AC1 cars keep the term as it was (`CarAi::guessed`).

32 races of ten stock cars, 150 s at Monza, Imola, Brands Hatch and Laguna Seca
(contacts, of them with the player's car, which has no racecraft; cars put back;
the opponents' distance together):

| | contacts | player's | put back | km |
|---|---|---|---|---|
| before | 987 | 648 | 4 | 1648 |
| plan, steering, start | 759 | 441 | 3 | 1646 |

Over 16 of them everything but the plan: 469, with it 379.


## The standing start (2026-12-23, src/ailaunch.rs, EVOVIEW_AI_LAUNCH)

- **The grid** (FUN_1424c5e70, stance 0x3e, in N or 1st): the gas by a PID
  (+0xbfc: 0.0005 / 0.00005 / 0.00001) toward min(limiter x (0.6 + 0.15 x
  max(0.5, driver+0x28) x driver+0x24), +0xf00); brake 0.25; clutch 0.
- **The clutch** (FUN_1424d4680), unless the car is electric or its AutoClutch
  is forcedOn (+0xf3c, ctor 0x1424c26a5): with T the capabilities' +0x7c, the
  most it lets out is a = clamp01((rpm - 0.9 T) / T / 0.1). It lets out at 3 / s;
  from the first time the driven tyres' slip passes 1.2 it goes back 0.08 and a
  PID (+0xc30: 0.5 / 2, half life 0.3 s) holds the slip at 1.2 (read as
  1.1..1.7). Once T <= the revs of the car's speed in 1st, or out of 1st, it
  goes home at 3 / s.
- **The gas** (FUN_1424d06a0): while it slips, at most 1 - ((rpm - T) / T) / 0.1
  (+0xf4c = T). From the lights until its factor (+0xf58) is 1 again, a PID on
  the slip (+0xc28: 0.3 / 8, slip read as 0.2..2.2 against 1.2) takes the place
  of the wheelspin cap, coming in as the clutch closes from 0.9.
- How long: the car's record +0x630 is 1 on the grid and then the least yet of
  clamp01((36 - v) / 22) (FUN_1427050a0), so a start lasts to 36 m/s.
- T = the engine's +0x44c (FUN_142701df0 -> FUN_14262c360), beside its peak torque
  (+0x444): FUN_14262e1c0 goes up the full-throttle torque, boost included, every 50
  rpm and keeps the first highest. It fits all six cars recorded with a clutch of
  their own (S2000 4750, E30 4750, AE86 4500, X-Bow 3000, 917/30 and TS040 6000), to
  0.3 % by the gas above T. ⚠ evoview looks from the idle revs on: mods have a kick
  there (the AC1 718 Spyder RS 900 N m at 1000 rpm, idling at 2000), and it went up
  to 5th at 25 km/h by it. 488, Aventador and the
  T-180s are forcedOn and start on the car's own auto-clutch, as recorded.
- Not ported: the drivers' reaction to the lights (FUN_1424ce690: a random time
  between 0.5 - 0.45 and 1.3 - skill seconds; evoview's go together).
- ⚠ Open: the TS040 takes 5.0 s to 100 km/h, 3.3 in the game. The laws give the
  same revs, gas and clutch as recorded where the tyres hold (6190 rpm: 0.7 g in
  both). But evoview's rear tyres let go four times in the first second (1.2 to 3 x
  their peak, their load swinging between 2100 and 3200 N), where the game's do
  once, and each time the clutch comes back at 0.2 / s only (the PID's 2 x the 0.1
  its slip is read to). At 25 km/h the car's traction control then shuts the gas,
  the revs fall under 0.9 T and the clutch opens for good (EVOVIEW_NO_TC=1: 4.2 s).
  Clutch and gas worked at each physics step: no better. What is missing to go on: a
  recording of a converted TS040's start with the wheels' speeds and the TC light.

## The gears (2026-12-23, src/aigear.rs, EVOVIEW_AI_GEARS)

"Every car but the F2004 on its own auto-shifter" was September's. In 20261209
the driver (FUN_1424d3c90) asks FUN_1424d7120 first, and with a race plan that
one always answers: it switches the car's auto-shifter (car+0x7560) off and takes
the gear of the plan's station it is at (+0x78 of its 0x7c bytes, FUN_142732670).

- The plan's table of the drivetrain (session record +0x940, FUN_142701df0,
  renewed every 0.1 s): the ratios, the turning inertia as mass in each gear, the
  torque at full gas in 64 steps (with the boost), drag and rolling, the limit =
  **0.99 x the limiter** (+0x78), a change's time up and down (+0x194 / +0x198:
  gear_up_time / gear_dn_time, 0.1 / 0.15 s without; up is averaged with the
  changes it has seen).
- On the gas (FUN_142740970): up when the next gear pushes harder or this one is
  at the limit (FUN_142745e60). The driver changes when the same holds for the
  driven wheels' speed (FUN_142745f40) and the plan's next change is up.
- Down off the brakes: when the best gear (FUN_14272a360) is lower and
  FUN_1427333a0 says it pays: both gears run 5 s on in steps of 0.1 s, at most
  what the tyres take, the lower one after gear_dn_time without drive and with
  another change up when it runs out.
- On the brakes the plan takes the gears the corner is left in, and
  FUN_142733730 spreads the changes: each between the place its revs come right
  and the last that leaves gear_dn_time (x the speed the braking began at) for it
  and the rest, at latest + (earliest - latest) x k. k = clamp01((1 - x) / 0.4)
  (FUN_1426fa7c0), x = 0.6 + 0.4 x a smoothed figure of the driver's skill
  (record +0x7a4, FUN_14270604c; car+0x8ba0): the best drivers change down last.
- Recorded at Imola (opponents of strength 95 to 100): up at 0.985 to 0.99 of the
  limiter in all ten cars; k 0.73 on the median of 40 changes down, 0.7 to 0.9 in
  most, 0.25 to 0.7 in the 917/30 and the T-180s. evoview takes 0.75.
- evoview's own, marked in the code: the engine's revs count as the wheels' once
  the clutch is home (on the limiter the wheels stay a hair under 0.99 of it); no
  change up with the wheels an eighth ahead of the road, or for the push alone
  before the clutch is home; none back down off the brakes above 0.93 of the limit.
- The table has the torque of T (+0x7c, see the start) for all revs below it
  (FUN_142729500): there the clutch slips. Without that the 1969 Corvette left
  Monza's first chicane in 1st and slid 38 degrees, now 14 in 2nd. ⚠ evoview: T, or
  0.7 of the limiter: with all of it the T-180s (T at 0.78 and 0.9 of theirs) never
  went down from 3rd, and the game's do.
- The table does not know a hybrid's front motors, nor does the game's (it scales
  the whole of it by the crank's torque as measured, +0x1a4). AC1's R18 e-tron
  loses 2.5 % by it at Monza: its motors stop at 4210 rpm, which its auto-shifter
  (up at 3830) stays under and the AI (up at 4500) does not.
- Not ported: the plan holds a gear on the limiter where a change up would not pay
  before the next corner (the long block of FUN_142740970).

### The gas by what the tyres have (EVOVIEW_AI_GAS_TYRES)

The plan's speeds rise by the least of what the engine gives and what the tyres
have left beside the corner, (1 - (lateral / grip)^2n)^(1/2n) x 0.95 x the
mechanical lateral g x the push (FUN_142723bf0, capabilities +0x14, G+0xd8), or by
the car's own table when it has one. The gas goes by the plan's acceleration a:
f0 + (1 - f0) a / a_max, f0 the hold throttle, a_max flat out, and a PID on top
(FUN_1424d06a0). evoview gave all the gas below the target speed and left the rest
to the wheelspin cap (none at 9.3 % slip, all of it again 0.1 s later): from a slow
corner in a low gear the gas went on and off ten times a second and the tail
followed - the 992 GT3 R Rennsport, once it took Imola's top chicane in 1st.

Now no more gas than gives the driven tyres sqrt(1 - side^2) of the grip they have
under the load they carry, by the engine's torque at these revs; side the plan's
corner or what they hold sideways now, the larger. ⚠ Evoview's own
figure of the grip (the game's has no driven axle), no PID, not while the clutch
slips, nor for a car with motors on the front wheels, which give a tenth at 0.7 gas.
F40 LM at Imola 148 km/h on the mean (139.5).

## The game's help for its AI's tyres (2026-12-23, `aidrv::ai_grip`, EVOVIEW_AI_GRIP)

The end of FUN_1424d06a0 (0x1424d2cfe..0x1424d2eb0) writes a number to each tyre
of an AI's car every step (tyre+0x880, car+0x24c0 / +0x3638 / +0x47b0 / +0x5928;
nothing else but the constructors and the driver's reset writes it):

| when | the number |
|---|---|
| below the target speed, off the brakes | 1.001 |
| the first 5 s of a race | 1.001 |
| on the brakes, or at or over the target speed | min(1 + G+0x78 0.2, ultra_grip) = **1.2** |
| the same with less than three wheels on the ground | half of the rest: 1.1 |

ultra_grip is .aicardata f6 (AI +0xb34, loader FUN_1424cb710): 1.3 when absent, as
in all 77 cars and the converted ones, 0 for -1; never under 1.001 in the end.

What it does in the tyre step (FUN_14261ca80): **the sideways force x it**, not the
one along; and over 1 (so always, for an AI) the tyre model's flag p[11] - no loss
of grip with the slip's speed, across or along, no carcass temperature in the slip
stiffness - and the track's dirt (tyre+0x520) left out of the grip. The aligning
moment is the plain force's.

Two things more in that code:

- All of it as well with another car alongside (this+0x1050, FUN_1424cea50: one
  within 10 m before and behind, to a side). Not ported.
- The target speed (+0xc80) comes down from the plan's +0xc channel to its +0x4 one
  as the car turns less than the plan (over 0.05 rad/s, all of it at 0.4) on tyres
  over half their slip: its guard for running wide. evoview's lift rule stands in.

⚠ Ours: the help goes over 0.2 s (`fade_grip`). The game takes it in one step as the
brakes come off; in Imola's top chicane, flicked from right to left on the brakes,
evoview's cars then stepped out: Mustang GT3 38 degrees, 21 with 0.1 s, 17 with 0.2,
15 with 0.3; the R8 LMS GT2 25, 10, 5, 13.

An AC1 car has no .aicardata; its ultra_grip here comes off the pad
(`sweep::holds`: how much harder it corners at 80 on the help, 1.12 to 1.2). Under
1.1 it only shakes on it and gets none: the No Hesi NSX-R, on dampers of 9 kN s/m,
bounces off its front tyres over 1.15 g and went off at Monza's first chicane.

So the game's AI corners on up to a fifth more grip than a player has, which is
why evoview's, on a player's tyres, ran wide at the speeds .aicardata plans.

## Beside the game: ten converted cars at Imola (2026-12-23)

The game's own AI in ten cars converted from AC1, 40 s from the grid, read off the
HUD; evoview's in the same packages (EVOVIEW_MOD_PKG=<file.kspkg> --drive-car
<id>, EVOVIEW_START at the game's grid slot), lined up by the distance run. Time
from 250 m after the start (1.1 to 1.8 km), evoview's more or less:

| | auto-shifter | gears | gears and grip | steady wheel, gas by the tyres |
|---|---|---|---|---|
| 488 GTB | +2.1 % | +1.3 % | +1.3 % | +1.9 % |
| Aventador SV | +4.0 | +3.6 | +2.2 | +2.2 |
| M3 E30 | +7.9 | +1.1 | +0.8 | +0.4 |
| S2000 | +5.0 | +0.9 | +0.2 | -0.3 |
| AE86 | +6.4 | +1.7 | +1.8 | +1.7 |
| X-Bow GT4 | +2.1 | +0.2 | -1.9 | -2.3 |
| TS040 | 0.0 | -1.4 | -1.4 | -2.0 |
| 917/30 | -1.9 | -1.9 | -2.8 | +0.6 |
| T-180 Type F | +6.3 | +2.3 | +2.4 | +2.2 |
| T-180 Mach 6 | +7.8 | +3.0 | +2.8 | +2.8 |
| the ten, off either way | 4.4 | 1.8 | 1.8 | 1.65 |

- Full gas in the same gear at the same speed and place, off a change: within 3 %
  in eight cars (X-Bow 0 to 1 %), TS040 -4 % in 3rd and 4th from 150 to 195 km/h,
  917/30 +5 % in 2nd (the boost comes up faster).
### Braking: the pedal is not off (2026-12-23)

The game's cars seemed to slow less for the same pedal (0.9 of evoview's in the road
cars, 0.75 in the TS040). They do not, by the user's replays of stock cars, straight,
pedal steady, slope out, g per full pedal:

| | game | evoview |
|---|---|---|
| 296 GT3, 120 / 160 km/h, pedal 0.6 | 1.88 / 1.99 | 1.98 at 160 |
| M4 GT3, 120 / 160 / 200, 0.6 to 0.8 | 1.94 / 1.96 / 2.04 | 1.87 / 1.91 / 1.94 |
| 992 GT3 RS, 120 / 160, 0.6 | 1.73 / 1.78 | 1.60 / 1.67 |
| F2004, 200 to 280, 0.6 | 3.5 to 3.6 | 3.78 |
| Supra, 120 / 160, 0.4 to 0.6 | 1.24 / 1.13 | 1.30 / 1.34 |

(A dozen to 200 samples each; the replays are of builds from April to July.)

In the recordings of the converted cars the two are not the same thing: on the
brakes the game's AI is on the tyres' limit and its limiter chops the pedal between
0.55 and 1.0 while the car slows evenly, and the HUD is read six times a second.
Where the pedal comes off for a corner (under 0.6, falling) the game's cars slow as
much or more: 488 1.48 to 1.21, Aventador 1.62 to 1.48, AE86 1.66 to 1.85. Neither
the brake torque nor the discs are off then, in evoview or in the converter; the
TS040, furthest off, has no disc record at all.

What is left is how hard they stop flat on the brakes: the road cars and T-180s 1.0
to 1.13 of evoview's, the three race cars without ABS less: X-Bow GT4 1.18 g for
1.28, 917/30 1.06 for 1.21, TS040 1.31 for 1.49. ⚠ Open: whether their tyres hold
less along or the limiter stops sooner. A recording of the converted TS040 with each
wheel's speed or slip ratio at 30 Hz or more would tell, one of a player holding the
pedal at 0.3 and 0.5 from 200 km/h the rest.

## Racecraft: the 20261209 driver and the other cars (2026-12-15, branch parity-aipass)

How AIDriverEvoNext races other cars. It is not in the driver: the
session's planner builds, per car and per step, a **corridor plan**
(FUN_1426f5380 -> FUN_1426f7850 per car; the plan object at the car's
+0xdf38 / +0xdf40, struct +0x750) and the driver follows that plan's path
and speed (steering FUN_1424d85d0 -> FUN_1424cca80 samples it; the drive
FUN_1424d06a0 reads its speed channels). The pieces read:

- **Perception** (FUN_1426f7850): every other car of the session (the
  session's car list `*param_1`, 0x10 per entry; none when the car's
  +0x116d flag is set) as a snapshot (FUN_1426fef20, 0x80 bytes): the
  spline position (double, +0x20; < 0 = not on the spline), speed +0x28,
  front / rear half lengths +0x2c / +0x30 (2.0 / 2.0 by default), half
  width +0x34, lateral offset from the line +0x3c, a lateral grip +0x40
  (FUN_142663d40 on the car's capabilities, 1.0 without), two per-driver
  0..1 values +0x14 / +0x18 (against a human / against the AI, chosen by
  the other car's +0x11 human flag, FUN_14279ad20), flags +0x1d (limping /
  told to let by) and +0x1e (ignore: FUN_14279ae40 returns true), the
  other car's own plan (+0x48 / +0x58 / +0x60, its speed profile). There
  is no range cut-off in the list: every car is classed, and the classing
  drops the far ones. One record per other car (0x1d8 bytes, plan +0x768;
  FUN_1427923b0 builds it from the last step's).
- **Classing** (FUN_1427923b0; "focClass(0ig,1fo,2at,3al)" in the AI's
  debug dump FUN_14256a580): d = the spline distance (FUN_14279fbd0,
  wrapped to +-half a lap) x the spline length; **gap** = |d| - (the rear
  car's front half + the front car's rear half). **Side by side** (G+0x1f5
  = 1): the lateral offsets apart by (hw_a + hw_b) x min(0.98, G+0x1fc
  0.9). **Alongside (3)** when gap <= 0 and (apart or alongside already),
  or alongside already, apart and gap < 0.2 s (0.05 s when the driver value
  < 0.5, FUN_14279ad40) x the front car's speed; the side kept is +0x88
  (FUN_142793b50: set once, + unless my offset < his). A car behind and
  not alongside stays **ignored (0)**. A car ahead: the **horizon** T =
  1.2 v / max(mu x 9.81, 1) clamped to 2.5..4.5 s; the closing speed c =
  max(v - his speed (min with his plan's, FUN_14279cf10), 0); the **reach**
  (FUN_14279f5f0) = (max(0.1 v, 5) + c) x 4 m, x 2 while attacking, at
  least 20 m (+0x84). Past the reach the record holds for 0.5 s (+0x114)
  then is dropped (+0x6c out of range); past 20 m it is also dropped when
  the plans' meeting time (FUN_142799970: where my speed profile reaches
  his along the spline) is over (0.2 + T) x (2 attacking / 1) s. Else
  **follow (1)**; the minimum of his plan's speed over the gap in 0.25 m
  steps goes to +0x11c.
- **Clearance** (FUN_14279b510): the flank gap a driver keeps = G+0x1d8 0.3
  + (G+0x1dc 0.65 - 0.3) x clamp01(driver value) m. The flank gap itself
  (FUN_14279bbb0) = |lat_a - lat_b| - (hw_a + hw_b).
- **Alongside gates** (FUN_142793b50 -> FUN_142791090): over the stretch
  the two overlap (both plans, FUN_142799970 run both ways), a type-3
  restriction (0x50 bytes, plan +0x48) that keeps my corridor on my side of
  his predicted lateral (FUN_14279b040: his plan's lateral at that time,
  between the restrictions of others): his offset + side x (his hw +
  clearance + my hw).
- **Attack** (the corridor solver FUN_1427a07b0, ~3000 lines, its state
  per opponent at plan +0xd0, 0x200 each, +0x18 = 1 follow / 2 attack,
  +0x1c the side +-1): both sides are priced (a corridor solved left and
  right, the time it costs) against staying behind; follow -> attack
  (FUN_142799180) when a side is cheaper and its **room** (FUN_14279bbe0:
  from his flank to the corridor's edge on that side, FUN_1427a05d0, less
  any car overlapping him there) is at least 2 x my hw + clearance; back to
  follow when staying behind is cheaper ("aborted"), the room closes
  ("side closed"), he leaves the reach ("gone"); the side switches when
  the other side becomes cheaper (+0xd4 counts the switches, "re-decision"
  within a window counts as a flaw in the race metrics). An attack adds
  gates beside him (FUN_142790c80 -> FUN_142798550). The "phantom attack"
  events (FUN_1427a6ae0, logged by FUN_1426f7850) are a debug feature.
- **Following / braking for a car ahead**: the plan's speed profile is
  solved with the car ahead's predicted place as a constraint (the
  corridor binding enum: InitialValue, TrackLimit, UpcomingTrackLimit,
  UpcomingWall, EngagedOpponent, OpponentPredicted, OpponentAttack,
  PlayerOpponent, Pitlane, RequiredGap); "held up = the car's speed plan
  slows for a car ahead". The required gap's value was not read.
- **Blue flags / yielding**: the game mode sets an engagement per pair
  (ENGAGEMENT_RACE_HARD, RACE, RACE_ALLOWS_PASS, PASS_WHEN_FREE,
  PASS_WHEN_FREE_BUILD_GAP, B_ALLOWS_PASS, B_MOVES_ASIDE,
  B_MOVES_ASIDE_NO_CROSSING, B_MOVES_ASIDE_LIMPING; the matrices
  FUN_141ccde10 (race) / FUN_141cd63c0 (practice / qualifying)); the
  planner turns B_MOVES_ASIDE into gates on the yielding car (FUN_1427968c0,
  engagement 0x14 with +0x1c = 3, G+0x1e1 = 1, G+0x1e4 4 / +0x1e8 0.5).
- **Into the steering / speed**: the plan's path carries the offset (the
  steering aims along it, FUN_1424cca80, and its curvature feeds the
  yaw-rate and steady-state terms); its speed channels carry the follow
  braking (FUN_1424d06a0 at d and d + max(0.1 v, 2) m).

Values (20261209 G ctor FUN_14255f800): +0x1d8 0.3, +0x1dc 0.65, +0x1e0 /
+0x1e1 1, +0x1e4 4.0, +0x1e8 0.5, +0x1f4 / +0x1f5 1, +0x1f8 0.5, +0x1fc 0.9,
+0x200 400, +0x208 0.3, +0x20c 2.6, +0x214 4, +0x218 2, +0x220 0.3, +0x224
0.33, +0x228 3, +0x22c 4.

### The port (src/racecraft.rs; race.rs `racecraft_one`)

Ported for the race's game-AI opponents (`--ai N`, EVOVIEW_AI unset):
the snapshot (place along the line, speed along it, offset, footprint,
the lateral g; the track edges from the line payloads' side widths), the
classing (gap, side by side, alongside with the hysteresis and the kept
side, horizon, reach, the 0.5 s hold, the 20 m always-engaged; the meeting
time is taken at constant speeds, gap / closing speed, not from the two
plans), the clearance (driver value 0.5: 0.475 m; the source of the
per-driver values was not traced), the alongside gates, the room beside a
car. **evoview's own** (labelled in the code): the attack decision (attack
when catching by more than 1 m/s and a side has the room; keep the side
1.5 s; abort when the side closes or no longer faster) in place of the
solver's time pricing, the attack line (his offset + side x (both hw +
clearance), the gate he would make alongside), and the follow gap 2 + 0.3
v m (bumper to bumper) in place of the unread RequiredGap. Not ported:
yielding / blue flags, defending, slipstream, the phantom attacks, the
plans' own speed profiles for the other cars.

How it reaches the driver (aidrv.rs `GameAi`): `lat` moves the line the
game AI steers along (the aim's Hermite end point, the slow pull's
reference, the steady-state and yaw terms' line points) and the
three-point radius is taken through the moved points with the offset in
its spacing ([FUN_14233fa20]); `ahead` (the distance to be at the car's
speed by, its speed) is a brake target for the braking run's brake when
a straight-line stop there needs half the planned braking or more, and
the target speed closes on it at 0.5 / s; `cap` (race.rs's rolling-start
cap) caps the target speed.

| switch | default | what |
|---|---|---|
| EVOVIEW_AI_OFFSET | on | the game AI steers along the line moved by race.rs's offset (=0: the line itself, as before) |
| EVOVIEW_AI_FOLLOW | on | the speed cap / car ahead enter the game AI's target speed and brake target (=0: the line driver's pedals mixed in over the cap, as before) |
| EVOVIEW_AI_RACECRAFT | on | the classing / gates / attack above decide the offset and the car ahead (=0: race.rs's own passing and following rules) |
| EVOVIEW_AI_SEED | 0 | measuring only: another set of drivers' paces / braking / own lines / start lights (race.rs hash01) and the EVOVIEW_AI_CARS list rotated by the seed (another car in each grid slot) |

### Results (200 s races, branch parity-aipass)

Player M4 GT3 (drive-test bot), AI on the simple car model, mixed grid
(EVOVIEW_AI_CARS = M4 GT3, 992 GT3 RS, 718 GT4 CS MR, 288 GTO, Giulia
GTAm, MX-5 NA, rotated per seed), Imola and the Nurburgring GP
(EVOVIEW_LAYOUT=gp_strecke), 5 and 12 AI, seeds 0 / 1 / 2: 12 races per
column. AI-AI contacts (contact events not involving the player) per AI
car-lap; stuck / resets summed; laps = the leader's / the field's mean in
200 s (pace); swaps = position changes between AI after 20 s.
Harness: L:/evoview_work/q/agents/aipass/tools/race.sh, rsum.py, cmp.py.

| config | AI-AI contacts | per car-lap | with player | stuck | resets | laps lead / mean | swaps |
|---|---|---|---|---|---|---|---|
| EVOVIEW_AI=line (line driver) | 1009 | 11.15 | 229 | 44 | 64 | 1.01 / 0.89 | 780 |
| game AI, all three switches =0 (main before) | 1081 | 7.91 | 235 | 16 | 20 | 1.55 / 1.35 | 324 |
| game AI, EVOVIEW_AI_RACECRAFT=0 (race.rs offsets + follow) | 369 | 2.69 | 147 | 14 | 11 | 1.54 / 1.36 | 333 |
| **game AI + racecraft (default)** | **177** | **1.29** | **142** | **7** | **5** | **1.56 / 1.36** | 211 |

The all-off column is main's behaviour: main 09751bb's own build gives
the same races to the contact (Imola 5 AI 43 contacts / 0 stuck / 1
reset; GP 12 AI 182 / 2 / 2, seed 0, against 43 / 0 / 1 and 182 / 2 / 2).
Every race of the racecraft column has fewer AI-AI contacts per car-lap
than the line driver's (worst: Imola 5 AI seed 0, 1.70 vs 6.60) at the
game AI's pace. The player's contacts are mostly the drive-test bot (the
line driver, no racecraft) running into the cars.

All-M4 GT3 grid (5 races: Imola 5 AI seeds 0 / 1, 12 AI seed 0, GP 5 and
12 AI seed 0): line 427 AI-AI contacts (11.8 / car-lap), 27 stuck, 33
resets, laps 1.02 / 0.94; main 680 (14.3), 16, 31, 1.27 / 1.23;
racecraft 230 (4.55), 18, 21, 1.38 / 1.31. A same-car field bunches more;
most of its stuck / resets are cars going off together at Imola's
Variante Alta / Rivazza and the GP's first chicane (sand) - the racecraft
does not price the line's curvature into the attack (a variant limiting
the attack offset by race.rs's curvature room ahead changed nothing:
1.35 / car-lap mixed; not kept).

Rig car opponents (EVOVIEW_AI_RIG=1, mixed grid, Imola and GP 5 AI seeds
0 / 1): line 11 AI-AI contacts (0.42 / car-lap), 1 stuck, 5 resets, laps
1.43 / 1.30; main 98 (3.52), 0, 0, 1.57 / 1.39; racecraft 21 (0.74), 0,
0, 1.58 / 1.41. On the rig car the racecraft is at the line driver's
contact level (21 vs 11 in four races, most of them one car pair touching
at low speed while alongside) without its resets, at the game AI's pace.
The rig car costs 5x the AI step (0.67 ms vs 0.13 ms per 120 Hz step for
5 cars) and the simple model keeps the field valid, so race opponents stay
on the simple model by default; the simple model's cars run the same
racecraft with the game AI's slip terms off (aidrv.rs, `td.rig` None).

## Open questions in the transcription

- (Resolved 2026-12-15) The braking g: [FUN_1423b1740] returns g in both
  paths (the curve's m/s^2 / 9.806, or acceleration_G_braking), and the
  braking run multiplies by 9.806; caps[7] is push x 0.9 (with a braking
  curve) or push x 1.5 (see the braking point).
- The payload's side widths: the aim clamp reads payload +0x10 / +0x14.
  The file's f3 / f4 are the raw widths either side (f3 on the up x
  tangent side; checked on Imola's apexes: the inside is the small one,
  -0.9 m at Variante Alta where the line is on the kerb), f24 / f25 the
  same floored at recorded_half_car_width (1.121), f27 / f28 repeat f3 /
  f4. Which pair the game loads into +0x10 / +0x14 was not traced; the
  port takes the floored f24 / f25 (the raw pair shoves the aim 1.9 m
  sideways the moment it crosses the line at a negative width).
- car+0x8e28..0x8e40 (the throttle gain's slip divisor) = each wheel's
  +0x3c8 smoothed at dt x 8; taken as the tyre's normalised slip (nd).
- The lateral / braking tables at caps +0xa0 / +0xb8 (per 1 m/s): who
  fills them was not found; the port uses the curves (M4 GT3) or the
  plateaus (the other five).

## Results with the 20261209 terms (2026-12-15, branch parity-aidrv3)

`EVOVIEW_AI=game EVOVIEW_RIGCAR=1 --drive-test 360` (GP +40 s), every
default switch on (the aidrv2 switches as before + the five above).
Every lap valid:

| | Imola | Nurburgring GP |
|---|---|---|
| M4 GT3 | 1:52.184 / 1:45.956 / 1:45.953 | 2:06.126 / 2:00.994 / 2:00.898 |
| MX-5 NA | 2:44.788 / 2:35.242 | 2:59.424 / 2:51.858 |
| 288 GTO | 2:14.139 / 2:06.032 | 2:31.277 / 2:24.519 |
| 718 GT4 CS MR | 2:01.930 / 1:51.944 / 1:51.899 | 2:14.974 / 2:05.996 / 2:06.003 |
| Giulia GTAm | 2:07.421 / 2:00.091 | 2:22.263 / 2:16.579 |
| 992 GT3 RS | 2:01.669 / 1:54.911 / 1:54.965 | 2:18.177 / 2:09.581 / 2:09.722 |

Nordschleife (260 s, EVOVIEW_DRIVE_LOG=1): no wall contact on any of the
six cars; largest slide above 20 km/h 16 deg (M4 GT3 at 29.5 s), largest
distance from the line after the first 10 s 3.6 m.

Which term did what (300 s runs on the two cases still failing after
the first four terms; one switch off at a time, SS_FF not yet in):

| | aidrv2 (all new off) | all four | no SLIP_CAP | no YAW | no NO_RATE | no GAS_FF | SLIP_CAP only |
|---|---|---|---|---|---|---|---|
| 288 Imola | off 3461 (spin) | valid | off 3470 | valid | valid | valid | valid |
| 718 Imola | lap 2 off 3479 | off 3449 / 3436 | off 3445 | off 3444 | off 3453 | off 3452 | off 3474 |
| 288 GP | off 3045 | off 3057 | off 3058 | off 3046 | off 3057 | off 3059 | off 3046 |
| Giulia GP | off 1277 | valid | | | | | |

The wheelspin cap stops the power slides (288 / Giulia at Variante
Alta). The 718 (Rivazza, a trail-braked entry 20 km/h over the target
that snaps into a spin) and the 288 at the GP (2 m wide at 150 km/h
through the long right before 3045 m with the steering at only 0.1)
needed the steady-state term: without it the aim PID has to hold a
steady error to hold any steering in a long corner, so the cars ran
wide; with it the 718 laps Imola 8-10 s quicker (1:51.9).

## Results after the porting fixes (2026-12-15, branch parity-aidrv2)

Same runs (`EVOVIEW_AI=game EVOVIEW_RIGCAR=1`, 260 s / GP 300 s). `*` =
invalid, with the lap distance (centre spline) where all four wheels
left the track. "before" = the table below; "after" = every default
switch on; "no Hermite" = the same with EVOVIEW_AI_HERMITE=0.

| Imola | before | after | no Hermite |
|---|---|---|---|
| M4 GT3 | 2:00.919* / 1:55.227* (740) | 1:51.591 / 1:45.110 | 1:51.438* / 1:45.259* (1432, 712) |
| MX-5 NA | 2:45.472 | 2:44.742 | 2:44.287 |
| 288 GTO | 2:14.248 | 2:29.369* (3461, spin) | 2:11.178 / 2:03.163 |
| 718 GT4 CS MR | 1:59.403* / 1:53.429* | 2:12.876 / 2:00.056* (3479) | 1:57.678* / 1:51.670* (3410) |
| Giulia GTAm | 2:10.344* / 2:03.777* (2917) | 2:19.834* (3446, spin) | 2:08.348* / 2:01.756* (2916) |
| 992 GT3 RS | 2:02.587* / 1:56.212* | 2:01.763 / 1:55.206 | 2:00.944 / 1:54.547* (3410) |

| Nurburgring GP | before | after | no Hermite |
|---|---|---|---|
| M4 GT3 | 2:39.121* (660, 3 wall hits) | 2:05.554 / 2:00.340 | no lap (662) |
| MX-5 NA | 3:00.306 | 2:59.532 | 2:58.393 |
| 288 GTO | 2:29.590 / 2:23.319 | 2:28.004* / 2:21.146* (3045) | 2:26.280 / 2:19.861 |
| 718 GT4 CS MR | 2:15.340 / 2:11.937* | 2:11.125 / 2:06.003 | 2:10.667 / 2:05.409 |
| Giulia GTAm | 2:25.205* / 2:19.899* (1259) | 2:22.481* / 2:16.988* (1277) | 2:22.299* / 2:17.031* (1259) |
| 992 GT3 RS | 2:31.925* / 2:19.059* | 2:14.711 / 2:09.529 | 2:14.262* / 2:15.469* (664) |

What it shows:

- The chicane overshoots were the braking planner, not a grip gap: the
  port planned with the braking curve's g unscaled (M4 GT3 ~3.4 g at the
  Tamburello entry, achieved ~1.8 g) where the game scales it by caps[7]
  and the tyre grip (2.5 g). With the braking fixes the M4 GT3 brakes
  28 m earlier and makes Tamburello; the Hermite aim stops it cutting
  the apex there (the line is 0.14 m from the inside edge). M4 GT3, 718
  (GP), 992 and MX-5 are now valid on both tracks, 5-13 s a lap quicker
  than before at the GP.
- Still invalid: the 288 GTO and Giulia GTAm (both without traction
  control) at Imola's Variante Alta exit (a power slide after running
  ~2 m wide through the first part: beta to -50 deg at full throttle),
  the 718's flying lap there, the 288 at GP 3045 m and the Giulia at GP
  1277 m. With the aim on the look-ahead point (no Hermite) the 288 is
  clean but the M4 / 718 / 992 / Giulia cut Tamburello / Variante Alta /
  Acque Minerali again: the Hermite (the transcribed behaviour) is the
  better default (7 of 12 car / track pairs clean vs 5). Not ported and
  candidates: the throttle feedforward, the understeer limiter, the
  20261209 plan-table drive (the 20261209 steering itself is not
  located - since found: AIDriverEvoNext FUN_1424d85d0, see above).
- Nordschleife (EVOVIEW_LAYOUT=nordschleife, 260 s from the line, every
  default switch on, EVOVIEW_DRIVE_LOG=1): no wall contact on any of the
  six cars (before: M4 GT3 16 hits, 288 GTO 9, 718 2). Largest moments:
  M4 GT3 a 22 deg slide at 105 s (3.3 m off the line, caught), 718 a 25
  deg slide at 172 s; nothing else past 20 deg or 5 m above 20 km/h.
- Not proposed as the race default: two cars still go off at Imola and the
  GP.

## Results before the fixes (2026-12-15, branch parity-aidrv)

`EVOVIEW_RIGCAR=1 --drive-test 260` (GP: `EVOVIEW_LAYOUT=gp_strecke`, 300
s), standing start; lap 1 from the line, later laps flying. `*` = the lap
timer called it invalid (all four wheels past a track limit).

| Imola | line driver | EVOVIEW_AI=game | game, EVOVIEW_AI_SPEED_K=0.85 |
|---|---|---|---|
| M4 GT3 | 2:04.759 / 1:59.760 | 2:00.919* / 1:55.227* | 1:55.254* / 1:49.702* |
| MX-5 NA | 2:42.771 | 2:45.472 | |
| 288 GTO | 2:19.682 | 2:14.248 | |
| 718 GT4 CS MR | 2:07.765 / 2:02.637 | 1:59.403* / 1:53.429* | |
| Giulia GTAm | 2:13.425 | 2:10.344* / 2:03.777* | |
| 992 GT3 RS | 2:11.110 / 2:05.722 | 2:02.587* / 1:56.212* | 2:06.581 / 2:00.163 |

| Nurburgring GP | line driver | EVOVIEW_AI=game |
|---|---|---|
| M4 GT3 | 2:21.326 / 2:16.721 | 2:39.121* (3 wall hits) |
| MX-5 NA | 2:57.849 | 3:00.306 |
| 288 GTO | 2:37.426 | 2:29.590 / 2:23.319 |
| 718 GT4 CS MR | 3:01.343 | 2:15.340 / 2:11.937* |
| Giulia GTAm | 2:30.920 / 2:25.702 | 2:25.205* / 2:19.899* |
| 992 GT3 RS | 2:28.307 / 2:23.356 | 2:31.925* / 2:19.059* |

Nordschleife (the track's default layout; 260 s, no full lap), metres
covered at 86 s / 260 s: M4 GT3 3431 / 10512 (line) vs 3549 / 8419 (game,
16 wall hits at 26-28 s); MX-5 2471 / 8187 vs 2461 / 8164; 288 GTO 2848 /
8283 (9 hits) vs 3260 / 10059; 718 3345 / 9313 (2 hits) vs 3783 / 11438;
Giulia 3073 / 9521 vs 3437 / 10462; 992 3167 / 9786 vs 3629 / 11067.

What it shows:

- The game's AI drives every car round both tracks and is faster than
  evoview's line driver almost everywhere (Imola 2-9 s a lap), but the
  laps of the quicker cars go invalid: always at the same places, the
  entries of the chicanes (Imola Tamburello ~740 m, Acque Minerali ~2917
  m, Variante Alta ~3372 m; GP ~655-665 m and ~1259 m). The M4 GT3 trace
  at Tamburello: braking from 267 km/h at 129.0 s, 2.36 g lateral while
  still braking, 13 deg of body slip, 11.7 m off the line. The AI plans
  with the game's grip (the M4's braking curve x brake_hint 1.142 is 2.6-
  3.0 g at 220+ km/h, its lateral curve x 0.89 ~1.6 g) and evoview's cars
  have ~15 % less (memory: evoview grip gap) [superseded: the friction
  matches; the braking planner was mis-ported, see the results above]; EVOVIEW_AI_SPEED_K=0.85
  makes the 992 GT3 RS's laps valid (2:00.2, 5.6 s quicker than the line
  driver) but the M4 GT3 still cuts Tamburello (its braking planning is
  not scaled by it).
- The MX-5 is ~3 s slower on the game's AI (its .aicardata plans 0.76 g
  and 0.82 g x 0.7 braking: conservative for evoview's MX-5).
- Not default: the line driver stays (EVOVIEW_AI unset); the game's mode
  is not "at least as robust" (invalid laps on 4 of 6 cars at Imola).

Replays on disk (C:/Users/joshu/Saved Games/ACE/Replay/Saved): no AI race
at Imola and no complete AI lap of these cars. The two 22-car M4 GT3
races at the Nurburgring (ACEVO_260428-105509 / -110755, 86 s / 57 s,
single-make grid = offline AI) start on the Nordschleife layout (y ~620
m, matching evoview's Nordschleife start): in 86 s from the grid the AI
cars covered 3402-3755 m (leader 3755 m, top speed 212-218 km/h at 29-36
s, then the first braking zone down to 96-112 km/h) - evoview's M4 GT3
from the line start: 3431 m (line driver) and 3549 m (game AI) in the
same 86 s. The other race replays (Laguna Seca, Sebring, the Nordschleife
June race) have cars joining and leaving mid-session: online lobbies, not
AI. Tool: L:/evoview_work/q/agents/aidrv/tools/rplaps.py.

Needs a visual / wheel check: whether the game's own AI cuts these
chicane entries too (watch an offline race at Imola: the cut may be the
grip gap or the look-ahead geometry - L = 0.665 v aims 20-25 m on through
the chicane), and the steering's feel (it is a high-gain PID: ~2.9 x the
bearing in road-wheel angle, damped by kd).

Tests: `cargo test --release` 200 passed / 67 ignored; every xc suite with
`--include-ignored` (tcxc ... blipxc, 90 tests) passed; aidrvxc 4/4
(formulas, target speed, braking run, Imola payload: three-point /
payload radius median 0.980, 10%..90% 0.871..1.124).
