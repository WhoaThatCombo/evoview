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
3. Steering (FUN_142846e00 [FUN_142278940]).
4. Gears [FUN_142277740].
5. By stance: 0 -> brake 0.95 gas 0; 1 / 2 -> brake 0.2; 0x3e (launch) ->
   gas from a PID (+0xb2c) toward an rpm; else the drive [FUN_142274df0].

Controls out: gas = clamp01(+0xe84), brake = clamp01(+0xe88), steer =
clamp(+0xa08, -1, 1), clutch 1.

### Steering (FUN_142846e00 [FUN_142278940])

- Under 5 km/h the PID resets.
- target = [FUN_14226e440](pos + L, offset, K): the line point L on (plus
  the lateral offset), in the car's frame, **asin(x / sqrt(x^2 + z^2)) x
  K**, K = [FUN_1424776f0] x G+0x70 [G+0x54] (7.0) - or the car's own
  value at (car+400)+0x24 when positive. [FUN_1424776f0] = |1 / ((steer_lock
  / steerRatio) x 0.028)| = 1 / (0.028 W), W the road-wheel lock in degrees
  (car+0x408 / +0x40c).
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
  braking g) x the brake multiplier** (+0x20: pedals.brake_hint, else 0.7)
  + grade x g, floored at 0; braking g [FUN_1423b1740] = the braking curve
  (m/s^2) or acceleration_G_braking, x sqrt(push) - 0.003 x distance
  terms;
- v -= dec x ds / v; the target speed's point (0.1 v + 2 m) is checked
  when the run passes it (interpolated).

**brake = (v - target) x 0.55** when a target was found. The drive then:
at a full brake with an excess under 5 m/s, a light brake (excess / 5)
if the deceleration needed is >= 0.2 g, else none; x 0.99 x the lock
pedal ([FUN_142403680]: per axle mu(Fz) Fz r over the axle's brake torque
at full pedal, the lower); with a target the target speed drops to it.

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

G+9 = 1: the car's own EVO autoshifter (car+0x7990 = 1, FUN_142405a30) -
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

Simplified / left out (and why):

- the throttle gain's drive-to-grip ratio is taken as 1 (gain 1.5 per
  m/s) and the feedforward as 0: both need the game's drivetrain / tyre
  objects; with a gain this high the throttle saturates within 0.7 m/s;
- the lock pedal uses the car's low-plateau lateral g as the tyre mu
  (the game asks the tyre model at the wheel's load);
- the aero factor on the brake run's radius, the understeer factor, the
  braking g's push / distance terms (1 at push 1), local_14c (cap);
- mistakes, push drift, opponents, slipstream, pits, launch stance:
  documented above, not ported; race.rs still does the passing (lateral
  offsets are not applied to the game AI's line) and its speed caps;
- the line: the AI follows evoview's racing line (the game's ideal line,
  moved off walls / grass / track limits by trackdrive.rs) linearly
  between points; the payloads are the file's, matched by index;
- recovery: the game retires a car stuck for 5 s; here evoview's line
  driver takes over to back out / rejoin / when 6 m off the line.

## Builds

- G layout moved: kp 0.67 G+0x50 -> +0x6c, K 7.0 +0x54 -> +0x70, the
  speed multiplier +0x5c (1.0) -> +0x74 (**0.95**), look-ahead 0.665 +0x8c
  -> +0x90 (FUN_14255f800 vs FUN_1423cb310). The push scaling reads
  +0x74 in 20261209 (FUN_1424b66a0 disassembly: `vmulss xmm2, xmm6,
  [rax+0x74]`).
- 20261209 twins located: FUN_142846e00 (steering, called from
  0x1428443f9), FUN_1424bb6e0 (look-ahead), FUN_142664550 (lateral g),
  FUN_142b4f260 (corner speed), FUN_1424b66a0 (push), FUN_14255f800 (G
  ctor), FUN_1426748a0 (reference simulator). The rest by the 20260907
  decompile only.

## Open questions in the transcription

- The braking g without a curve: [FUN_1423b1740] returns (p3 x caps[7] x
  p4 x caps[3] + p5 x g) / g with caps[3] = acceleration_G_braking as
  read (g), p4 the payload grip - which would plan ~0.13 g. Either a
  per-1-m/s table (+0xb8, filled elsewhere) replaces it in practice or the
  value is scaled where not traced. The port uses acceleration_G_braking x
  g (m/s^2), the curve's units. caps[7] is the ctor's last argument (the
  caller's struct holds 0.95 there before the call; the argument itself
  was not recovered) - taken as 1.
- The lateral / braking tables at caps +0xa0 / +0xb8 (per 1 m/s): who
  fills them was not found; the port uses the curves (M4 GT3) or the
  plateaus (the other five).

## Results (2026-12-15, branch parity-aidrv)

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
  have ~15 % less (memory: evoview grip gap); EVOVIEW_AI_SPEED_K=0.85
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
