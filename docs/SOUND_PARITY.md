# Sound parity: evoview's car sound against AC EVO's

The game's sound is FMOD Studio 2.3 (ksAudio: AudioManager, AudioEvent,
CarAudio). evoview loads the same banks from content.kspkg through the
player's own fmod.dll / fmodstudio.dll (fmodsys.rs) and feeds the events
(carsound.rs). This file audits what the game sets on every event against
what evoview sets.

Builds: 20260907 (full decompile, `S`) and 20261209 (Ghidra, `D`).
Function addresses are given for both where found. Probe: `evoview
--fmodprobe-all <car> --pkg content.kspkg` lists every event, its
parameters and their ranges (EVOVIEW_PROBE_WAV=<file> keeps it off the
sound card); it now also marks FMOD's automatic parameters, the global
parameters and which of the game's VCAs exist.

Switches (each `=0` restores the old behaviour):

| switch | what |
|---|---|
| EVOVIEW_SND_ENGINE | engine inputs: gear index, 0.1 s gear pulse, audio throttle + limiter, boost / bov, launch control, rpm floor |
| EVOVIEW_SND_WHEELS | one wheel_ext / wheel_int / brakes event per wheel at its hub, the game's per-wheel inputs |
| EVOVIEW_SND_WHEEL_RR | the game's round robin (one wheel's inputs per frame); 0 = all four each frame |
| EVOVIEW_SND_PARTS | wind (air pressure 1.2102, interior camera only), bodywork suspension speed |
| EVOVIEW_SND_MIX | the game's VCA volumes from the player's audio settings (or the package defaults), opponents x 0.85 x opponent volume |
| EVOVIEW_SND_SYS | the game's FMOD system: 256 real voices, 2048 virtual, volume-0 voices virtual (FMOD's default 64 real voices dropped the wind once twelve wheel / brake events played) |
| EVOVIEW_SND_DRIVELINE | engine / transmission `torque` = the driveline twist's torque on the engine side (N m, raw) and `drivetrain_speed` = the gearbox output shaft's speed (rad/s, raw); 0 = load % and km/h |
| EVOVIEW_SND_START | `ignition` / `starter` from the game's state machine on the rig's start flags, and the 20261209 gear gate (gear 0, no gear pulse until both read 2); 0 = ignition 1 (EVOVIEW_SND_IGN), no starter, no gate |
| EVOVIEW_SND_HITS | the six-slot event:/damage/hit pool fed from the rig's wall and car contacts (hits and scrapes) |
| EVOVIEW_SND_BOTTOMING | the wheels' `bottoming` input from the rig's floor-box contacts (front / rear, 1 / 15 s) |

Measuring aids (no effect unless set): EVOVIEW_SND_SOLO=engine|wheels|
brakes|wind|parts|ambience|hits (one layer heard), EVOVIEW_SND_SET=name=value,
name=skip (a parameter forced or never set), EVOVIEW_SND_TRACE=<csv>
(every input set, per update), EVOVIEW_DRIVE_WAV_ONBOARD=1 (the
`--drive-test N --wav` listener in the cockpit instead of 6 m behind).
Drive scripts for `--drive-test N --wav` (test harness only):
EVOVIEW_DRIVE_COLD=1 (the engine off at the start: held on the brakes 1 s,
key on, the line driver cranks it), EVOVIEW_DRIVE_STALL=t (the key off at
t s: braked to a stop, key on after 1 s, cranked), EVOVIEW_DRIVE_OFF=t0,t1,m
(the driver m metres off the line, + left, from t0 to t1 s).

Cross-checks: `cargo test --release soundxc` (carsound.rs `mod soundxc`)
checks each ported mapping against numbers worked by hand from the
decompile.

## 1. Events

Per car, the game's CarAudio (S FUN_141b9e3f0 per-car update, called by the
AudioManager S FUN_141b8ee90) holds:

| event | game | evoview before | evoview after | status | evidence |
|---|---|---|---|---|---|
| engine_ext, engine_int | 2 instances (+0x00 / +0x30) plus 2 more engine instances (+0x10 / +0x20) placed at the left / right wall reflection when onboard | ext + int | same | reflections not ported (open: the ray's length - the physics world's ray query, vtable+8 with 0x20 - is not known, and evoview has wall segments but no ray query of the game's) | S FUN_141b9fea0 / D FUN_141d799b0: only for the listener's car on an interior or hood camera, rays from the body (state+0x2d4) along the car's right axis and its negation (S FUN_142258e80 / D FUN_14249f0b0); per side hit at distance d the instance gets the engine's inputs, a local offset of +-d, volume max(clamp(1 - d/5, 0, 1) x 0.7, 0.1) smoothed (FUN_141b9e340), and the exterior engine x 0.7; D adds a path-length / speed-of-sound delay (FUN_141d78ba0, DAT_14671c9bc) and the fade-in; audioengine.audioenginedata raycastVolumeFactor 0.7 |
| wheel_ext, wheel_int | one per wheel (lists +0xd8 / +0xc0, index at event+0x90 / D +0x98), each at its wheel matrix | one each, at the car | one per wheel at its hub | ported | S FUN_141ba0ca0 / D FUN_141d7a8a0 |
| brakes | one per wheel (list +0xf0) at its wheel | one at the car | one per wheel | ported | same |
| wind (+0x60) | one; active only for the listener's car on an interior camera | always on | interior only | ported | S FUN_141ba1190 / D FUN_141d7add0: active = view[2] && view[3] |
| bodywork (+0x70) | one; active for the listener's car (and a timer +0x17c) | actor event, always | same | same | S FUN_141b9ef20 / D FUN_141d77370 |
| gearbox +0x40, transmission +0x50, turbo +0x80, backfire +0x90, horn +0xa0, indicators +0xb0 | from the car actor's audio_events | same set (actor) | same | done | S FUN_141b9e960 |
| wheel hub | actor event | wheel_hub_state 0/1 | same | open: game input not traced | |
| hit / scrape (pool +0x138, D +0x148, event:/damage/hit) | six instances (the car-audio init loops 6 times on "event:/damage/hit"); each physics contact goes through VehicleSystem's collision event (S 0x1409ecec0, D FUN_140a67950) to AudioManager S FUN_141b87c40 to S FUN_141b9cd10 (see 2. Hits) | none | the pool, fed from the rig's wall contacts (walls()), car contacts (TrackDrive::impact) and floor contacts | ported (EVOVIEW_SND_HITS) | S FUN_141b9cd10, FUN_141b9fd10, FUN_141b9e3f0; D FUN_141d78f80 |
| gear_damage | event:/damage/gear_damage, gear_damage_level | none | none | not ported (no gear damage) | |
| track_ambience | global, 2D (sunny / storm / rain_intensity / car_distance) | sunny = 1 | same | approximate | |
| zone sounds (crowd_*, pitlane_alarm_*, swoosh, airport, heli, garage) | ZoneSoundData actors (actor component f125: zoneType 1 Ambient 0 / Reverb 1, bank 6, event 7, areaType 10 Sphere / Polygon, radius 11, scale 12, offset 13, maxVolume 14, zone 15, onlyFocusedCar 22, speedUpdate 23, useFading 24, isTrigger 27) in every shipped track's scene; AudioManager S FUN_141b8f550 runs them each frame: type 0 at the listener (volume S FUN_141ba2ea0, applied by FUN_141ba3b50), type 1 per car (or only the focused car) through FUN_141b9dab0 | none | none | not ported (open: FUN_141ba2ea0's volume law not transcribed; the zones need the scene's actor transforms) | scan of the kspkg scenes, see 8. |
| weather (rain / thunder / wind_intensity) | global event | none | none | not ported (dry only) | |
| traffic engines | event:/traffic/traffic_cars/engine_cyl4/5/6/8/truck, TrafficEngineEnum | none | none | not ported (free roam only) | D FUN_141d7d480 |
| opponents | each car its own CarAudio: engine played when it is the listener's car or within 2000 m (+0x214 S / +0x224 D < DAT_1434c2804 = 2000.0) and not (+0x210 S / +0x220 D > 6 and no hood view); wheel_ext for a car that is not the listener's only within 1000 m (2 x +0x214 < 2000) and with +0x210 <= 0; engine gain 0.85 on an interior camera (x 0.5 hood) x volume type 4, on an exterior camera x (1 - min(max(+0x16c - 1, 0), 6) / 6 x 0.35); smoothed with +0x218 / +0x21c | nearest 5 within 300 m, engine_ext only | same set, x 0.85 x opponent volume | partly (open: who writes +0x210 / +0x16c - a rank or a count - not found, so the 6-car and 35 % rules are not ported) | S FUN_141b9f5b0, FUN_141ba0ca0, FUN_141b9bc60, FUN_141b9a990; D FUN_141d785e0 |
| GUI, music, comms | gui bank, music VCA | none | none | not needed | |

## 2. Parameters

`state` is the car-audio state the VehicleSystem fills each frame from the
physics car (S FUN_142223700). Units as sent.

### Engine (EngineEnum, 20 values; S FUN_141b9f290, D FUN_141d782a0)

| parameter | game | evoview before | evoview after | status | evidence |
|---|---|---|---|---|---|
| rpms | engine rpm, at least 500 while running (state+0x2c0 & 2, or !+0x10 && !+0xc1c / D +0xaec) | rpm | rpm, >= 500 running | ported | |
| throttle_position | the audio throttle CarAudio +0x19c (D +0x1ac) = +0x318 from S FUN_141b9fb30; 0 when not running | pedal | audio throttle | ported | see below |
| limiter | audio limiter flag +0x388 (D +0x2074) | physics limiter hit | audio flag | ported | S FUN_141b9fb30 |
| gear | (float) state+700, the gear index: 0 R, 1 N, 2 first (FMOD range 0..8). D: 0 unless +0x1ffc (only ever cleared) or ignition == 2 && starter == 2; D's update FUN_141d78f80 starts the gear pulse under the same gate | gear number, N and R = 0 | the index, 0 until ignition and starter read 2 (D) | ported (EVOVIEW_SND_START) | gear index = car+0x182c (physics notes) |
| gear_up / gear_dn | 0.1 s pulse (+0x2e8) on any change while no pulse runs; up = old < new | 0.18 s, not into / out of neutral | 0.1 s, any change | ported | S FUN_141b9e3f0 |
| speed | state+0x2c4 m/s x 3.6 | km/h | same | done | |
| boost | state+0x4f8 = car+0xe10 / car+0xdf0 = summed turbo boost (engine+0x298) / max_turbo_boost (EngineData f34) | bar, 0..3 | ratio | ported | S FUN_142223700, FUN_14237da90 |
| bov | state+0x794 = engine+0x368: (1 - engine+0x378 gas) x boost > bovThreshold (f12) | pedal < 0.1 && boost > 0.3 | game rule, threshold at least 1e-3 | ported (deviation: the rig's f32 gas lag stalls ~1e-7 under 1, which with bovThreshold 0 - M4, Supra - held bov at 1 for 44.7 of 45 s with no edge) | S FUN_14237cf20 |
| traction_control | TC active byte state+0xaf4 (D 0xa50) | tc && spin > 0.95 | TC cutting (rig tc_mult < 1) | ported | |
| launch_control | state byte 0xb18 (D 0xa53) | not set | LC cutting | ported | |
| brake_position | state+0x2b0: brake, rising at once, decaying at car+0x8e0c, under 0.1 = 0 | pedal | pedal | open (decay rate) | |
| ignition / starter | view bytes [5] / [6], written only by the state machine D FUN_141d730b0 = S thunk_FUN_141b9ba50 (a whole-exe store scan of D finds no other writer), run each frame from the engine update on state+0x2c0's flags (bit 0 starter cranking engine+0x380, bit 1 live = ignition on && rpm > EngineData minimum, bit 2 ignition on engine+0x468 / D +0x46c; S FUN_142223700's lambdas, _Do_call 142219120 / 110 / 130) and last frame's flags (+0x180 S / +0x190 D): starter 2 live, 1 cranking, 3 for 0.1 s after a death or a let-go, then 0; ignition 0 off, 1 for 0.1 s after on, 2 | ignition 1 (EVOVIEW_SND_IGN), starter unset | the state machine on the rig's flags (RigCar::sound_start) | ported (EVOVIEW_SND_START) | D FUN_141d730b0, FUN_141d785e0 (0.1 = DAT_143481004) |
| torque | state+0x290 = car+0x1928 = drivetrain+0x1250 = (w_e - w_e') x (engine + clutch inertia) gear^2 / dt x gear, sent raw (no clamp in code; FMOD's range -200..200 clamps). Zeroed out of gear (S FUN_1422df260 / FUN_1422dee80), held while the step is skipped, 0 without a torsion | engine load % | the rig's Torsion::torque (the same expression in the same step) | ported (EVOVIEW_SND_DRIVELINE) | S FUN_1422dff90, FUN_141b9f290; D FUN_141d782a0 (+0x2234) |
| drivetrain_speed | state+0x724 = abs(FUN_1422e1cf0(drivetrain)) = abs(shaft +0x2b0 speed, the double at +0x70 + 0x60 idx); the ctor S FUN_1422e2160 sets +0x2b0 = 1, the gearbox output shaft (inertia at the driven wheels' speed), rad/s raw (FMOD 0..300, default 150) | km/h | abs(the driven wheels' drive-weighted mean spin), rad/s | ported (EVOVIEW_SND_DRIVELINE) | S FUN_1422e1cf0, FUN_141b9f290 (+0x550); D +0x223c = state+0x6bc |
| backfire_type | (float) int CarAudio +0x228 (D +0x238): S thunk_FUN_141b9e930 copies it from its config +0xc, filled by S thunk_FUN_1409f69e0 from the car presenter's backfire state (presenter+0x10 -> +0x4c8 -> +0x60, S thunk_FUN_140c99b10) through AudioManager S FUN_141b8efa0. The backfire state machine ("BackFireLog: launch OK / KO", S 0x141b916b0) stores the type it launched (1..5, 0 when the per-type probability roll knocks it out) at +0x5c | 1 | 1 | open: the presenter's +0x60 is not traced to a writer; evoview runs the backfire state only in the particle path | S FUN_1409f69e0, FUN_141b9e930, 0x141b916b0 |
| gearbox_compressor, current_gear_ratio | 0 | unset (0) | same | done | |
| step | set apart on the 4 engine events (S FUN_141b9cc70) | unset | same | open | |
| engine_distance, Distance, wheel_ext_distance | not in EngineEnum: FMOD's own distance | set to the camera distance | same | harmless | probe |

Audio throttle (S FUN_141b9fb30, cross-checked in soundxc): w = rpm x
0.10471967, lim_w = limiter x 0.10471967. At w >= lim_w the limiter flag
and a latch set. A timed limiter (limiter_type 0) lets the flag go after 1 /
limiterCycles s (0.02 without), a hysteretic one when w < lim_w -
hysteresis_RPM (300 without). Inside 300 rpm under the limit, while
latched, the target is 0 when the revs fall and 1 when they rise (but not
until the first fall after coming up from under the window, +0x38a);
under the window the latch lets go. Otherwise the target is the engine's
gas (state+0x754 = engine+0x37c, after lag and cuts). out += dt / (dt +
tau) (target - out), tau = audio_throttle_limiter_tau_ms / 1000 (f63; no
stock car of the three sets it, so the target directly).

### Wheels (WheelEnum, 16; S FUN_141ba0810, D FUN_141d7a410) and brakes (S FUN_141b9f170, D FUN_141d775c0)

| parameter | game | evoview before | evoview after | status |
|---|---|---|---|---|
| wheel_angular_speed | abs(w_i) rad/s | car speed / radius, to 500 | abs(w_i) | ported |
| slip_ratio | clamp(abs(sr_i), 0, 1) | (spin - 0.9) to 0..1 | game | ported |
| nd_slip | clamp(state+0x334[i], 0, 10) when speed > 1 m/s or abs(w) > 8, else 0 | slip angle / 0.14 + spin term | the tyre's normalised slip (Corner.nd), gated | ported |
| tyre_load | clamp(Fz_i / max(sum Fz, 0.01), 0, 1) (about 0.25 at rest) | rig load 0..1 | game | ported |
| surface_type | per wheel SurfaceDefinitionData surface_type (0 asphalt, 1 extra turf, 2 kerb, 3 grass, 4 sand, 5 flat kerb) | from grip: 0 / 2 / 3 | the contact's surface_type | ported |
| speed | km/h | km/h | same | done |
| brake_position | brake (0 on ext for a car that is not the listener's) | unset on wheels | brake | ported |
| inflation | 1 - puncture (2 for a pulse on a jump >= 0.5) | unset (event default 0) | 1 | ported |
| puddle_level | rain - smoothed rain (0 dry) | unset (default -1) | 0 | ported |
| bottoming | 1 while CarAudio +0x24c (wheels 0 / 1) / +0x250 (2 / 3) > 0: S FUN_141b9cd10 sets the front one (contact point z >= 0 in the car's frame) or the rear one to 1 on a floor contact (collider group 1, not the body's collider); they fall at 15 /s (FUN_141ba0ca0), so 1 for 1/15 s | unset (0) | from the rig's floor-box contacts closing in | ported (EVOVIEW_SND_BOTTOMING) |
| wheel_dirt, susp_damage_level, rain_level, marbles_level, is_on_marbles, surface_status | state +0x3a4[i] (filled from the wheel object's double at tyre+0x2d8, Sept car+0x2020 + i x 0x1248; meaning not identified), +0xa60[i] (suspension damage, vtable+0x90), +0x9f0[i], +0x7e8 + 0x38 i, +0xa00[i], 0 | unset (0) | same | open (dirt: its source field is not identified; the others need rain / marbles / damage models) |
| brakes: brake_position, wheel_angular_speed, speed, abs, disc_temp | per wheel; abs (state+0xaf5) and disc_temp (state+0x9b0[i], C) only for the listener's car | one event, car speed / radius, no disc_temp | per wheel abs(w_i), disc_temp from the rig's brake heat model | ported: the brake events are silent at disc_temp 0 (before: -180 dBFS solo; EVOVIEW_SND_SET=disc_temp=600: -44 dBFS, 91 % of it 2.5-8 kHz) |

Round robin: the game updates one wheel's three events per frame (+0x2f0
cycles 0..3); volumes every frame. wheel_int plays on an interior camera,
wheel_ext otherwise.

### Other events

| event: parameter | game | evoview before | evoview after | status |
|---|---|---|---|---|
| wind: air_pressure | air density state+0x770, 1.2102 when 0 (range 0.8..1.5) | 1.0 | 1.2102 | ported |
| wind: speed | km/h | km/h | same | done |
| wind: opponent_dirt, wiper_speed, wiper_position | max(+0x1ec, +0x1cc), 0, +0x2bc | unset | same | open |
| bodywork: susp_travel_speed | clamp(smoothed state+0x74c, 0, 1) on an interior camera, else 0; state+0x74c = 0.5 x sum of abs(hub - body velocity . up) (S FUN_142223700), smoothing y += (x - y) 3.2 dt (S FUN_141b9e340, rate +0x1a0 = 3.2) | slip / speed guess | game (Corner.xv) | ported |
| bodywork: bodywork_damage | sum of 5 body damage / 500 | unset | same | open (no body damage) |
| gearbox | throttle (audio), gear index, up, dn, compressor 0, gear damage (state+0x748) | pedal, gear number | audio throttle, index | ported (damage open) |
| transmission | throttle, torque, drivetrain_speed, rpms, gear, up, dn (S FUN_141ba06c0: torque = state+0x290, drivetrain_speed = state+0x724, as the engine) | pedal, load %, km/h | audio throttle, index; torque / drivetrain_speed the engine's (EVOVIEW_SND_DRIVELINE) | ported |
| turbo | boost, bov, throttle, step 0, rpms | bar, pedal | ratio, game bov, audio throttle | ported |
| backfire | backfire_type, rpms, throttle, limiter, boost, launch_control (+ the BackFireLog state machine) | type 1, pedal | audio throttle / limiter, LC | partly |
| horn / indicators | byte +0x244 / +0x247 | horn key | same | done |

### Globals (GlobalParametersEnum; AudioManager S FUN_141b8fc00)

| parameter | game | evoview | status |
|---|---|---|---|
| time_of_day, rain_intensity, wind_intensity | weather (S FUN_141b90970) | none | not ported |
| scale_global | camera / pause scale (S FUN_141b8fda0 / FUN_141b90470) | none | open |
| snap_reverb_level, snap_underpass_level | GlobalParametersEnum 7 / 8, set by S FUN_141b8f550 to the largest volume of the zones of kind (node +0xcc) 7 / 8 this frame (AudioManager_141b8fc00); the snapshots snapshot:/snap_reverb / snap_underpass follow them. Zones of those kinds ship in every track (imola: 1 reverb, 2 underpass; eifel 6 underpass) | none | not ported (with the zones) |

## 3. 3D

| item | game | evoview before | after | status |
|---|---|---|---|---|
| listener | the camera's matrix, velocity from param_4 (S AudioManager listener ~line 6880080, setListenerAttributes, no attenuation position) | camera position, the car's velocity | same | done |
| event attributes | car matrix (state+0x14) with car velocity (state+0x2c8); wheels at their wheel matrices | car (+0.5 m up) | wheels at hubs | ported |
| interior / exterior | view: [2] listener's car, [3] interior camera (mode not 3, 5, 6, 12), [4] hood (mode 2, sub 2); engine_int when [2] && [3] && ![4]; engine_ext otherwise, x 0.5 on the hood | onboard follow / cockpit cams | same | hood factor open |
| exterior engine volume | rise / fall smoothed (+0x21c = 5, +0x218) of 0.85 when not the listener's car x opponents factor (up to -35 % with few cars) x 0.7 per wall hit | 1 | player 1, opponents 0.85 | partly |
| attenuation | the events' own (FMOD distance); opponents gated at 2000 m (DAT_1434c2804) and by +0x210 > 6 (see 1. opponents) | events' own; 5 nearest in 300 m | same | open (+0x210's writer) |
| fade-in | every setVolume x +0x268 (smoothstep fade on spawn) | none | none | open (cosmetic) |

## 4. Mixer

| item | game | evoview before | after | status |
|---|---|---|---|---|
| VCAs | vca_main, engineEXT, engineINT, wheel, wind, parts, damage, comms, environment, gui, music, bodywork, traffic; volume type -> VCA S FUN_141b82410; set with "set vca from {} to {}" (S FUN_141b8c2c0) | none (all 1) | from audio.audiosettings | ported |
| user volumes | Saved Games/ACE/audio.audiosettings (VolumesData); package default system/audio.audiosettings: main 1, engine_ext / engine_int / tyres / wind / environment / gui 0.8, parts / bodywork 0.7, music 0.75, opponent 0.65, damages / traffic 1 | none | read-only, file first, else the package's | ported |
| main volume | kept at AudioManager +0x284, not a VCA | EVOVIEW_VOLUME 0.25 (live), 1 (renders) | same | evoview's own master |
| opponent volume | kept at +0x288 | 1 | x opponent setting | ported by name (reader of +0x288 not traced) |
| pause / menu | mute flag +0x290 zeroes tyres, parts, wind, engineINT, engineEXT, environment, bodywork, damage VCAs | none | none | not needed |
| buses / snapshots | bus:/reverbs/, snapshot:/snap_reverb, snapshot:/snap_underpass | none | none | not ported (zones) |
| system | audioengine.audioenginedata: max_channel 256 -> setSoftwareChannels(256); Studio initialize(2048, LIVEUPDATE, 3D_RIGHTHANDED + VOL0_BECOMES_VIRTUAL 0x20004); studio update period = update_interval 10 ms; software format from the device; raycastVolumeFactor 0.7 (S near line 6874828) | 512 virtual, 64 real voices, no vol0 flag | 256 real, 2048 virtual, vol0 virtual (EVOVIEW_SND_SYS) | ported (LIVEUPDATE and the 10 ms period not: evoview updates per frame / per offline block) |
| output | the player's device, FMOD's default mixer | default device / WAV writer | same | done |

## 5. Force Tap DSP

D only: an FMOD DSP ("Force Tap DSP", description 0x14671cc60, process
0x141d81650, create 0x141d814d0) on the engine event - the channels' mean,
a one-pole low-pass, x gain, clamped, handed per buffer to a callback for a
haptic audio stream (TrueForce-style). Not ported (PHYSICS_PARITY.md row).

## 6. Placeholders in evoview

| item | where | status |
|---|---|---|
| replay feed (no torque / boost on record): load from the throttle, boost = throttle x rpm / 6000, a generic 6-speed box for cars without telemetry | carsound.rs replay_feed | kept (no recorded engine state) |
| `--sound-test` synthetic drive | carsound.rs sound_test | test only |
| ambience sunny = 1 | carsound.rs | kept |
| simple (non-rig) model: single wheel inputs on wheel 0 | carsound.rs | kept |
| AI voices: engine_ext only (no wheels, parts) | carsound.rs update_ai | kept |

## 7. Renders

Imola, `EVOVIEW_RIGCAR=1 evoview <pkg> --track imola --drive-car <car>
--drive-test 45 --wav out.wav` (the racing-line driver from the grid:
launch, upshifts, braking with downshifts into Tamburello / Villeneuve /
Tosa, kerbs, a sand verge), rendered offline. Before = this build with
EVOVIEW_SND_ENGINE=0 EVOVIEW_SND_WHEELS=0 EVOVIEW_SND_PARTS=0
EVOVIEW_SND_MIX=0 EVOVIEW_SND_SYS=0 (its mix matches the main-branch
exe's within FMOD's run-to-run spread of +-0.6 dB a 5 s segment: FMOD's
randomised sounds make no two renders sample-identical); after = the
defaults. Chase = listener 6 m behind and 2 m up; cockpit =
EVOVIEW_DRIVE_WAV_ONBOARD=1. One layer = EVOVIEW_SND_SOLO. Measured by
tools in L:/evoview_work/q/agents/soundaudit/tools (wavm.py: RMS over the
45 s, energy-weighted spectral centroid of 4096-sample frames, peak).

| car | listener | layer | before rms dBFS | after rms dBFS | before centroid Hz | after centroid Hz | after peak dBFS |
|---|---|---|---|---|---|---|---|
| ks_bmw_m4_gt3 | chase | mix | -17.8 | -19.1 | 355 | 422 | -3.9 |
| ks_bmw_m4_gt3 | chase | engine | -17.9 | -19.6 | 351 | 346 | -6.5 |
| ks_bmw_m4_gt3 | chase | wheels | -41.1 | -28.2 | 1336 | 951 | -5.6 |
| ks_bmw_m4_gt3 | chase | brakes | silent | silent | 0 | 0 | silent |
| ks_bmw_m4_gt3 | chase | wind | -41.3 | silent | 364 | 0 | silent |
| ks_bmw_m4_gt3 | chase | parts | -63.4 | -66.5 | 1656 | 2073 | -23.3 |
| ks_bmw_m4_gt3 | cockpit | mix | -20.5 | -18.4 | 486 | 375 | -0.1 |
| ks_bmw_m4_gt3 | cockpit | engine | -20.8 | -22.7 | 503 | 502 | -5.9 |
| ks_bmw_m4_gt3 | cockpit | wheels | -36.1 | -20.9 | 297 | 297 | -0.3 |
| ks_bmw_m4_gt3 | cockpit | brakes | silent | silent | 0 | 0 | silent |
| ks_bmw_m4_gt3 | cockpit | wind | -37.4 | -32.3 | 364 | 364 | -19.0 |
| ks_bmw_m4_gt3 | cockpit | parts | -36.0 | -34.2 | 521 | 318 | -10.3 |
| ks_bmw_m4_gt3 | chase | mix, main-branch exe | -17.9 | | 356 | | |
| ks_mazda_mx5_na | chase | mix | -16.4 | -18.0 | 302 | 345 | -3.9 |
| ks_mazda_mx5_na | chase | engine | -16.5 | -18.5 | 302 | 301 | -4.8 |
| ks_mazda_mx5_na | chase | wheels | -42.8 | -29.7 | 983 | 967 | -6.2 |
| ks_mazda_mx5_na | chase | brakes | silent | silent | 0 | 0 | silent |
| ks_mazda_mx5_na | chase | wind | -43.5 | silent | 324 | 0 | silent |
| ks_mazda_mx5_na | chase | parts | -53.8 | -59.7 | 316 | 647 | -18.4 |
| ks_mazda_mx5_na | cockpit | mix | -21.0 | -19.3 | 395 | 322 | -0.7 |
| ks_mazda_mx5_na | cockpit | engine | -21.3 | -23.3 | 401 | 407 | -9.7 |
| ks_mazda_mx5_na | cockpit | wheels | -37.0 | -21.8 | 302 | 262 | -1.0 |
| ks_mazda_mx5_na | cockpit | brakes | silent | silent | 0 | 0 | silent |
| ks_mazda_mx5_na | cockpit | wind | -39.6 | -34.5 | 324 | 322 | -21.7 |
| ks_mazda_mx5_na | cockpit | parts | -42.6 | -40.3 | 334 | 222 | -7.5 |
| ks_mazda_mx5_na | chase | mix, main-branch exe | -16.4 | | 302 | | |
| ks_toyota_supra_mkiv | chase | mix | -19.6 | -21.0 | 408 | 527 | -3.7 |
| ks_toyota_supra_mkiv | chase | engine | -19.7 | -21.9 | 410 | 416 | -8.4 |
| ks_toyota_supra_mkiv | chase | wheels | -41.4 | -28.5 | 986 | 904 | -4.4 |
| ks_toyota_supra_mkiv | chase | brakes | silent | silent | 0 | 0 | silent |
| ks_toyota_supra_mkiv | chase | wind | -42.4 | silent | 347 | 0 | silent |
| ks_toyota_supra_mkiv | chase | parts | -58.2 | -42.7 | 908 | 4152 | -23.3 |
| ks_toyota_supra_mkiv | cockpit | mix | -20.7 | -19.0 | 286 | 319 | -0.1 |
| ks_toyota_supra_mkiv | cockpit | engine | -21.0 | -23.1 | 285 | 285 | -10.3 |
| ks_toyota_supra_mkiv | cockpit | wheels | -36.4 | -21.5 | 302 | 292 | -0.3 |
| ks_toyota_supra_mkiv | cockpit | brakes | silent | silent | 0 | 0 | silent |
| ks_toyota_supra_mkiv | cockpit | wind | -38.6 | -33.5 | 346 | 347 | -20.1 |
| ks_toyota_supra_mkiv | cockpit | parts | -54.9 | -40.2 | 1239 | 4144 | -18.5 |
| ks_toyota_supra_mkiv | chase | mix, main-branch exe | -19.6 | | 411 | | |

| car | input | before | after |
|---|---|---|---|
| ks_bmw_m4_gt3 | gears | [1, 2, 3, 4, 5] | [2, 3, 4, 5, 6] |
| ks_bmw_m4_gt3 | pulses | 7 up / 7 down, 0.17 s each | 7 up / 7 down, 0.11 s each |
| ks_bmw_m4_gt3 | boost | max 0.00 | max 1.03 |
| ks_bmw_m4_gt3 | bov | 0.0 s, 0 onsets | 37.3 s, 21 onsets |
| ks_bmw_m4_gt3 | lim | 0.00 s | 0.00 s |
| ks_bmw_m4_gt3 | thr | mean 0.55, 8 jumps > 0.5 | mean 0.56, 38 jumps > 0.5 |
| ks_bmw_m4_gt3 | surf | 0 | 0,2,4,5 |
| ks_bmw_m4_gt3 | load | mean 0.00 | mean 0.24 |
| ks_bmw_m4_gt3 | disc | max 258 C | max 258 C |
| ks_bmw_m4_gt3 | susp | max 0.55 | max 0.00 |
| ks_mazda_mx5_na | gears | [1, 2, 3, 4] | [2, 3, 4, 5] |
| ks_mazda_mx5_na | pulses | 4 up / 1 down, 0.17 s each | 4 up / 1 down, 0.11 s each |
| ks_mazda_mx5_na | boost | max 0.00 | max 0.00 |
| ks_mazda_mx5_na | bov | 0.0 s, 0 onsets | 0.0 s, 0 onsets |
| ks_mazda_mx5_na | lim | 0.00 s | 0.00 s |
| ks_mazda_mx5_na | thr | mean 0.86, 6 jumps > 0.5 | mean 0.85, 15 jumps > 0.5 |
| ks_mazda_mx5_na | surf | 0 | 0,2,4,5 |
| ks_mazda_mx5_na | load | mean 0.00 | mean 0.26 |
| ks_mazda_mx5_na | disc | max 135 C | max 135 C |
| ks_mazda_mx5_na | susp | max 0.50 | max 0.00 |
| ks_toyota_supra_mkiv | gears | [1, 2, 3, 4] | [2, 3, 4, 5] |
| ks_toyota_supra_mkiv | pulses | 4 up / 2 down, 0.17 s each | 4 up / 2 down, 0.11 s each |
| ks_toyota_supra_mkiv | boost | max 0.00 | max 1.04 |
| ks_toyota_supra_mkiv | bov | 0.0 s, 0 onsets | 34.0 s, 10 onsets |
| ks_toyota_supra_mkiv | lim | 0.00 s | 0.00 s |
| ks_toyota_supra_mkiv | thr | mean 0.70, 6 jumps > 0.5 | mean 0.67, 0 jumps > 0.5 |
| ks_toyota_supra_mkiv | surf | 0 | 0,2,4,5 |
| ks_toyota_supra_mkiv | load | mean 0.00 | mean 0.27 |
| ks_toyota_supra_mkiv | disc | max 270 C | max 270 C |
| ks_toyota_supra_mkiv | susp | max 0.51 | max 0.00 |

(the trace columns w0_* and susp are per-wheel inputs: the old path had
none; susp is 0 on the chase camera by the game's rule.)

What the numbers say:
- engine: -1.7 to -2.2 dB everywhere = the 0.8 engine VCA (-1.9 dB); its
  spectrum is unchanged (centroid within 6 Hz) - the gear index, pulse and
  audio throttle move timing, not tone, on these drives.
- wheels: +13 dB chase, +15 dB cockpit. Of that ~+6 dB is four events
  instead of one (surface_type forced to 0 with EVOVIEW_SND_SET: -30.0 dB
  cockpit against -36.1 before); the rest is the kerb / sand surfaces
  (wheel 0 on kerb 2 / 5 or sand 4 for 9-24 % of the 15-40 s segments,
  those cockpit segments -17 to -23 dB against -29 to -31 on asphalt). Before, surface_type came from
  the grip, and a kerb's 0.95 read as asphalt.
- wind: silent from the chase camera (the game plays it only for an
  interior camera); +5 dB in the cockpit (air_pressure 1.2102 against
  1.0).
- brakes: silent before and after on these 45 s (discs 135-270 C); the
  event only sounds with a hot disc (disc_temp 600 forced: -44 dBFS).
  Before it could never sound (no disc_temp was sent).
- parts: Supra +15 dB, centroid ~4.1 kHz = its turbo, which got no boost
  at all before (the rig's boost never reached the feed); M4 / MX-5 within
  a few dB (wheel hub, transmission, bodywork).
- limiter: not reached by the line driver on any of the three (it shifts
  first), so the audio-limiter bounce is covered by soundxc only.
- cockpit mix peaks at -0.1 to -0.7 dBFS (kerbs): renders run at volume
  1; live play is EVOVIEW_VOLUME 0.25.

## 8. Round 2: driveline, start, hits, bottoming (branch parity-sound2)

### Hits (S FUN_141b9cd10, cross-checked in soundxc)

Per contact: type from the collider group (FUN_141b9bdf0: 1 -> 1, 2 -> 2,
4 / 8 -> 3, 0x10 -> 4). Not the body's collider and type 1: the front
(point z >= 0 in the car's frame) or rear bottoming timer = 1; type 2 off
the body: dropped. Else (type not 1): the angle between the car's
velocity and the normal; between 75 and 120 deg with |speed| < 20 km/h on
the track it is a scrape - if a scrape slot plays, its timer goes back to
0 and that is all. Otherwise a hit needs a closing speed >= 0.1 km/h and
either 0.5 m (x, z in the car's frame) from the last hit or the 0.3 s
cooldown run out. Then: a slot younger than 0.2 s with a closing speed
within 20 km/h and within 0.5 m is restarted; else a free slot; else the
last one older than 1 s (or a longer-running softer one). Inputs
(FUN_141b9fd10): car_to_track / car_to_car / car_to_obj = the closing
speed for type 2 / 3 / 4, scraping, speed = the car's km/h; placed at the
contact. Each frame (FUN_141b9e3f0): timers += dt, a scrape's speed
updated, a slot freed (its four inputs to 0) past 0.2 s (hit) / 0.3 s
(scrape) or when its event has stopped. evoview: walls() reports every
closing wall contact (group 2), TrackDrive::impact the car-to-car ones
(group 4), floor_ground the closing floor-box contacts (group 1, not the
body). Not ported: `material` (D sets it; 0 here), the pool's sort
(S FUN_141b98200) before the scan.

### Zones and snapshots shipped (track scenes, `event:/` / `snapshot` strings)

| track | zone event refs | kinds | reverb / underpass zones |
|---|---|---|---|
| brands_hatch | 23 | 8 | 1 / 2 |
| cota | 34 | 7 | 1 / 0 |
| donington | 18 | 5 | 0 / 0 |
| eifel | 54 | 6 | 0 / 6 |
| fuji | 47 | 5 | 1 / 0 |
| imola | 28 | 7 | 1 / 2 |
| kyalami | 22 | 7 | 1 / 0 |
| laguna_seca | 19 | 7 | 1 / 0 |
| monza | 32 | 7 | 1 / 1 |
| mount_panorama | 40 | 7 | 4 / 0 |
| nurburgring | 30 | 8 | 2 / 0 |
| oulton_park | 22 | 5 | 1 / 0 |
| paul_ricard | 25 | 7 | 1 / 0 |
| redbull_ring | 15 | 5 | 1 / 0 |
| road_atlanta | 23 | 6 | 1 / 0 |
| sebring | 17 | 5 | 1 / 0 |
| spa | 26 | 7 | 1 / 0 |
| suzuka | 22 | 8 | 1 / 1 |

(the rest are crowd_wide / mid / narrow / horns with crowd_distance
0..250, pitlane_alarm_N with pitlane_distance 0..500, swoosh with speed,
track_ambience, and free_roam events on eifel.)

### Renders

Imola 45 s as in 7., with a script: EVOVIEW_DRIVE_COLD=1 (engine off,
key on at 1.0 s, cranked), EVOVIEW_DRIVE_OFF=8,14,15 (15 m left of the
line from 8 to 14 s: over the grass into a wall - the M4 hit the
02WALL009 collider at 124 km/h, 2.3 m/s closing),
EVOVIEW_DRIVE_STALL=30 (key off at 30 s, braked to a stop, key on once the
engine is under its minimum, cranked). Before = this build with
EVOVIEW_SND_DRIVELINE=0 EVOVIEW_SND_START=0 EVOVIEW_SND_HITS=0
EVOVIEW_SND_BOTTOMING=0; the drive is identical (the sound reads the
physics, never writes it). RMS dBFS per window; FMOD's run-to-run spread
is about +-0.6 dB a segment. WAVs and traces in
L:/evoview_work/q/agents/sound2/wav/ (a-new* after, b-old* before; ob =
cockpit; -engine / -hits / -wheels = one layer).

| car | listener / layer | 0-3 s before / after | 3-8 s | 8-15 s | 29-38 s | 0-45 s | peak after |
|---|---|---|---|---|---|---|---|
| ks_bmw_m4_gt3 | chase mix | -30.5 / -25.8 | -18.9 / -18.5 | -18.7 / -14.4 | -20.8 / -20.4 | -19.3 / -17.5 | -0.0 |
| ks_bmw_m4_gt3 | chase engine | -31.1 / -26.1 | -19.0 / -18.6 | -19.7 / -19.4 | -21.8 / -21.2 | -20.0 / -19.7 | -0.8 |
| ks_bmw_m4_gt3 | chase hits | silent / silent | silent / silent | silent / -16.7 | silent / silent | silent / -22.7 | -0.3 |
| ks_bmw_m4_gt3 | cockpit mix | -30.5 / -27.8 | -19.5 / -19.6 | -20.7 / -13.5 | -21.7 / -21.5 | -19.3 / -16.9 | 0.0 |
| ks_bmw_m4_gt3 | cockpit wheels | -61.9 / -61.4 | -28.3 / -28.0 | -25.8 / -22.5 | -25.8 / -25.7 | -22.7 / -22.0 | -1.4 |
| ks_mazda_mx5_na | chase mix | -23.3 / -15.8 | -19.6 / -17.2 | -19.0 / -16.8 | -20.6 / -17.6 | -19.0 / -17.0 | -1.3 |
| ks_mazda_mx5_na | chase engine | -23.3 / -15.8 | -19.7 / -17.2 | -19.5 / -19.2 | -21.7 / -18.2 | -19.4 / -17.9 | -3.0 |
| ks_mazda_mx5_na | chase hits | silent / silent | silent / silent | silent / -21.4 | silent / silent | silent / -25.7 | -1.9 |
| ks_mazda_mx5_na | cockpit mix | -30.4 / -24.6 | -23.3 / -23.0 | -22.2 / -17.2 | -22.8 / -22.1 | -21.9 / -19.7 | -0.2 |
| ks_mazda_mx5_na | cockpit wheels | -60.7 / -61.0 | -34.1 / -34.1 | -28.8 / -29.0 | -27.8 / -27.9 | -26.3 / -26.4 | -5.6 |
| ks_toyota_supra_mkiv | chase mix | -41.4 / -32.2 | -21.6 / -17.5 | -21.5 / -17.9 | -24.1 / -20.3 | -21.8 / -19.2 | -1.8 |
| ks_toyota_supra_mkiv | chase engine | -48.9 / -32.6 | -21.8 / -17.6 | -23.1 / -23.1 | -30.7 / -22.0 | -22.8 / -21.2 | -3.1 |
| ks_toyota_supra_mkiv | chase hits | silent / silent | silent / silent | silent / -20.3 | silent / silent | silent / -25.0 | -1.6 |
| ks_toyota_supra_mkiv | cockpit mix | -41.6 / -36.2 | -22.0 / -20.1 | -21.3 / -15.5 | -19.8 / -19.6 | -21.0 / -18.2 | 0.0 |
| ks_toyota_supra_mkiv | cockpit wheels | silent / silent | -34.8 / -34.8 | -27.3 / -27.4 | -21.1 / -21.7 | -25.1 / -25.5 | -2.3 |

Inputs (EVOVIEW_SND_TRACE, after):

| car | ignition | starter | torque N m | drivetrain_speed rad/s | gear 0 | bottoming | hits |
|---|---|---|---|---|---|---|---|
| ks_bmw_m4_gt3 | 0, 1 at 1.11 s, 2 at 1.23; 0 at 30.02; 1 at 34.51, 2 at 34.62 | 3 to 0.12 s, 0, 1 cranking 1.02-1.90, 2; 3 at 30.02 for 0.1 s, 0, 1 at 34.42, 2 at 34.55 | -1240 .. 5756, mean abs 29.7, median abs 4.7, 3.2 % of frames past +-200 (single-frame twist transients on kerbs and changes) | 0 .. 156, mean 76 | 6.5 s | 40 frames front, 7 rear (11.9-14.1 s, the grass) | 3 (11.9, 13.4, 14.1 s, car_to_track) |
| ks_mazda_mx5_na | the same shape, running at 1.31 s / 34.81 s | the same | 0 throughout (no driveline torsion in its data: the game sends 0 too) | 0 .. 124, mean 59 | 6.2 s | none (the boxes' collide gate stays shut) | 1 (13.1 s) |
| ks_toyota_supra_mkiv | 1 at 2.01 s, 2 at 2.12; 1 at 36.77, 2 at 36.88 | cranking 1.02-2.58 s and 35.79-36.94 s | -3252 .. 2424, mean abs 92, 11.6 % past +-200 | 0 .. 137, mean 59 | 9.5 s | none | 1 (13.1 s) |

What the numbers say:
- start: the 0-3 s windows gain 3 to 16 dB on the engine layer - the
  starter (1 while cranking, 3 after) and ignition inputs now reach the
  engine events, which have layers on them; before, a cold engine sent
  ignition 1 and nothing else. The stall window (29-38 s) gains 3.5 dB
  (MX-5) and 8.7 dB (Supra) for the same reason.
- driveline: over the whole drive the engine layer moves +0.3 (M4) to
  +1.6 dB (MX-5, Supra); the tone barely moves (the centroid within
  ~50 Hz except the Supra's, 391 -> 289 Hz chase engine-only, whose
  twist torque is the largest).
- hits: three wall contacts for the M4, one each for the others, all in
  the 8-15 s excursion; each event rings ~2 s (the hit layer is above
  -60 dBFS for 5.2-6.6 s in total) and peaks at -0.3 to -1.9 dBFS solo at
  render volume 1. The 8-15 s mix rises 2.2 to 7.2 dB.
- bottoming: only the M4 touched its floor boxes (on the grass); its
  cockpit wheels gain 3.3 dB over 8-15 s. Elsewhere the wheels are within
  the run-to-run spread.

Needs listening (WAVs in L:/evoview_work/q/agents/soundaudit/wav/):
b-off_<car>.wav / a-new_<car>.wav (chase), b-offob_<car>.wav /
a-newob_<car>.wav (cockpit), and the per-layer b-off-<layer>_ /
a-new-<layer>_ / b-offob-<layer>_ / a-newob-<layer>_ files - above all the
cockpit wheels on the kerbs (is the game this loud?), the Supra's turbo
and blow-off, and the gear-change pulse.

Round 2 (L:/evoview_work/q/agents/sound2/wav/): a-new_ / b-old_ (chase)
and a-newob_ / b-oldob_ (cockpit) for the three cars - the first 3 s and
30-38 s (the starter and ignition: does the crank and catch sound like the
game's?), 11-15 s (the wall hits and the grass: hit level against the
game's, and the M4's bottoming in a-newob-wheels_), and the whole drive
for the torque input's effect on the engine (a-new-engine_ / b-old-engine_).
