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

Measuring aids (no effect unless set): EVOVIEW_SND_SOLO=engine|wheels|
brakes|wind|parts|ambience (one layer heard), EVOVIEW_SND_SET=name=value,
name=skip (a parameter forced or never set), EVOVIEW_SND_TRACE=<csv>
(every input set, per update), EVOVIEW_DRIVE_WAV_ONBOARD=1 (the
`--drive-test N --wav` listener in the cockpit instead of 6 m behind).

Cross-checks: `cargo test --release soundxc` (carsound.rs `mod soundxc`)
checks each ported mapping against numbers worked by hand from the
decompile.

## 1. Events

Per car, the game's CarAudio (S FUN_141b9e3f0 per-car update, called by the
AudioManager S FUN_141b8ee90) holds:

| event | game | evoview before | evoview after | status | evidence |
|---|---|---|---|---|---|
| engine_ext, engine_int | 2 instances (+0x00 / +0x30) plus 2 more engine instances (+0x10 / +0x20) placed at the left / right wall reflection when onboard | ext + int | same | reflections not ported | S FUN_141b9fea0 raycasts left/right (state+0x2d4), instance at hit distance, volume max(clamp(1 - d/5) k, 0.1) smoothed; D adds a path-length / speed-of-sound delay (FUN_141d78ba0, FUN_141d72690); audioengine.audioenginedata raycastVolumeFactor 0.7 |
| wheel_ext, wheel_int | one per wheel (lists +0xd8 / +0xc0, index at event+0x90 / D +0x98), each at its wheel matrix | one each, at the car | one per wheel at its hub | ported | S FUN_141ba0ca0 / D FUN_141d7a8a0 |
| brakes | one per wheel (list +0xf0) at its wheel | one at the car | one per wheel | ported | same |
| wind (+0x60) | one; active only for the listener's car on an interior camera | always on | interior only | ported | S FUN_141ba1190 / D FUN_141d7add0: active = view[2] && view[3] |
| bodywork (+0x70) | one; active for the listener's car (and a timer +0x17c) | actor event, always | same | same | S FUN_141b9ef20 / D FUN_141d77370 |
| gearbox +0x40, transmission +0x50, turbo +0x80, backfire +0x90, horn +0xa0, indicators +0xb0 | from the car actor's audio_events | same set (actor) | same | done | S FUN_141b9e960 |
| wheel hub | actor event | wheel_hub_state 0/1 | same | open: game input not traced | |
| hit / scrape (pool +0x138, event:/damage/hit) | HitAudioEnum: speed km/h, material, car_to_car / car_to_obj / car_to_track, scraping | none | none | not ported (needs collision events) | S FUN_141b9e3f0 pool |
| gear_damage | event:/damage/gear_damage, gear_damage_level | none | none | not ported (no gear damage) | |
| track_ambience | global, 2D (sunny / storm / rain_intensity / car_distance) | sunny = 1 | same | approximate | |
| zone sounds (crowd_*, pitlane_alarm_*, airport, heli, garage) | ZoneSoundData actors in the track scene (bank, event, radius, area, maxVolume, onlyFocusedCar, useFading) | none | none | not ported | Scene.proto ZoneSoundData |
| weather (rain / thunder / wind_intensity) | global event | none | none | not ported (dry only) | |
| traffic engines | event:/traffic/traffic_cars/engine_cyl4/5/6/8/truck, TrafficEngineEnum | none | none | not ported (free roam only) | D FUN_141d7d480 |
| opponents | each car its own CarAudio, engine_ext at 0.85 x a count factor; gated past 2000 m (+0x214) | nearest 5 within 300 m, engine_ext only | same set, x 0.85 x opponent volume | partly | S FUN_141b9bc60, FUN_141b9a990 |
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
| gear | (float) state+700, the gear index: 0 R, 1 N, 2 first (FMOD range 0..8). D: 0 unless +0x1ffc or ignition == 2 && starter == 2 | gear number, N and R = 0 | the index (S behaviour) | ported (D gate open) | gear index = car+0x182c (physics notes) |
| gear_up / gear_dn | 0.1 s pulse (+0x2e8) on any change while no pulse runs; up = old < new | 0.18 s, not into / out of neutral | 0.1 s, any change | ported | S FUN_141b9e3f0 |
| speed | state+0x2c4 m/s x 3.6 | km/h | same | done | |
| boost | state+0x4f8 = car+0xe10 / car+0xdf0 = summed turbo boost (engine+0x298) / max_turbo_boost (EngineData f34) | bar, 0..3 | ratio | ported | S FUN_142223700, FUN_14237da90 |
| bov | state+0x794 = engine+0x368: (1 - engine+0x378 gas) x boost > bovThreshold (f12) | pedal < 0.1 && boost > 0.3 | game rule, threshold at least 1e-3 | ported (deviation: the rig's f32 gas lag stalls ~1e-7 under 1, which with bovThreshold 0 - M4, Supra - held bov at 1 for 44.7 of 45 s with no edge) | S FUN_14237cf20 |
| traction_control | TC active byte state+0xaf4 (D 0xa50) | tc && spin > 0.95 | TC cutting (rig tc_mult < 1) | ported | |
| launch_control | state byte 0xb18 (D 0xa53) | not set | LC cutting | ported | |
| brake_position | state+0x2b0: brake, rising at once, decaying at car+0x8e0c, under 0.1 = 0 | pedal | pedal | open (decay rate) | |
| ignition / starter | view bytes [5] / [6] (0..2 / 0..3); 2 / 2 = running in D's gear gate | ignition 1 (EVOVIEW_SND_IGN), starter unset | same | open: writer not found | D FUN_141d782a0 |
| torque | state+0x290 = drivetrain+0x1250: the driveline twist's reaction ((w_e' - w_e) / dt x k x +0x111c), 0 without a torsion model | engine load % | same | open | S FUN_1422dff90 |
| drivetrain_speed | state+0x724 = abs(current gear record +0x70 double) | km/h | same | open | S FUN_1422e1cf0 |
| backfire_type | (float) int CarAudio +0x228 (D +0x238) from the event data | 1 | 1 | open (likely AudioEventData f7 optionalParam) | S thunk_FUN_141b9e930 |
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
| wheel_dirt, susp_damage_level, rain_level, marbles_level, is_on_marbles, bottoming, surface_status | state per wheel / 0 | unset (0) | same | open: dirt, bottoming (hits, decay 15 /s) |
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
| transmission | throttle, torque, drivetrain_speed, rpms, gear, up, dn | pedal, load %, km/h | audio throttle, index; torque / drivetrain_speed as engine | partly |
| turbo | boost, bov, throttle, step 0, rpms | bar, pedal | ratio, game bov, audio throttle | ported |
| backfire | backfire_type, rpms, throttle, limiter, boost, launch_control (+ the BackFireLog state machine) | type 1, pedal | audio throttle / limiter, LC | partly |
| horn / indicators | byte +0x244 / +0x247 | horn key | same | done |

### Globals (GlobalParametersEnum; AudioManager S FUN_141b8fc00)

| parameter | game | evoview | status |
|---|---|---|---|
| time_of_day, rain_intensity, wind_intensity | weather (S FUN_141b90970) | none | not ported |
| scale_global | camera / pause scale (S FUN_141b8fda0 / FUN_141b90470) | none | open |
| snap_reverb_level, snap_underpass_level | zones (S FUN_141b8f550) driving snapshot:/snap_reverb, snapshot:/snap_underpass | none | not ported |

## 3. 3D

| item | game | evoview before | after | status |
|---|---|---|---|---|
| listener | the camera's matrix, velocity from param_4 (S AudioManager listener ~line 6880080, setListenerAttributes, no attenuation position) | camera position, the car's velocity | same | done |
| event attributes | car matrix (state+0x14) with car velocity (state+0x2c8); wheels at their wheel matrices | car (+0.5 m up) | wheels at hubs | ported |
| interior / exterior | view: [2] listener's car, [3] interior camera (mode not 3, 5, 6, 12), [4] hood (mode 2, sub 2); engine_int when [2] && [3] && ![4]; engine_ext otherwise, x 0.5 on the hood | onboard follow / cockpit cams | same | hood factor open |
| exterior engine volume | rise / fall smoothed (+0x21c = 5, +0x218) of 0.85 when not the listener's car x opponents factor (up to -35 % with few cars) x 0.7 per wall hit | 1 | player 1, opponents 0.85 | partly |
| attenuation | the events' own (FMOD distance); opponents gated at 2000 m and more than 6 cars | events' own; 5 nearest in 300 m | same | open (count / distance gate) |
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

Needs listening (WAVs in L:/evoview_work/q/agents/soundaudit/wav/):
b-off_<car>.wav / a-new_<car>.wav (chase), b-offob_<car>.wav /
a-newob_<car>.wav (cockpit), and the per-layer b-off-<layer>_ /
a-new-<layer>_ / b-offob-<layer>_ / a-newob-<layer>_ files - above all the
cockpit wheels on the kerbs (is the game this loud?), the Supra's turbo
and blow-off, and the gear-change pulse.
