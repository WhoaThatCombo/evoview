//! Car lights and every other emissive surface on a car: lamps, brake-disc
//! glow, hot exhausts, dash LEDs / shift lights and display screens.
//!
//! The split mirrors the game's: a MATERIAL only says which function each
//! texel belongs to and what colour that function is; the INTENSITIES are
//! car-wide runtime state (the game's `<Fn>Intensity` material constants are
//! written by the lighting system every frame). So the material uniform is
//! static here and the intensities travel in the per-frame camera uniform
//! (`Uniforms::fx`, packed by `fx_block`), which costs nothing to change.
//!
//! LAMPS (VehicleLight reflector / VehicleGlass lens, shader 0x035e7620):
//! `FunctionMask1` front R daylight / G low / B high, rear R tail / G brake /
//! B rain-fog; `FunctionMask2` R indicator, G reverse (rear), B special.
//! (The M4 CSL's masks are B8G8R8A8; load.rs puts those back in order.)
//! Front or rear, left or right comes from the VERTEX COLOUR in the game
//! (B > 0 rear, R left, G right); the viewer's meshes carry no vertex colour,
//! so car-space position stands in: +z front, +x left (the actor's "front
//! left" lamp sits at x = +0.72).
//! A reflector uses `intensity_when_on`, a lens `intensity_glass_when_on`
//! (`.carlightingsystem`, CarLightingSystemData).
//!
//! DISCS (VehicleDisc, 0x036acaa0): emissive = glow mask (Base_EmissiveMap,
//! Disc_Glow_Mask) * ColorFront/Rear * EmissiveFront/Rear. Colour and
//! strength over temperature are `steel_glow.curve4` (rgb, intensity) and
//! `brake_disc_emissive_mult` (car_shading_settings).
//!
//! MECHANICS GLOW: the actor's `shader_settings.mechanics_glow_batches`
//! (EXT_MECH_EXHAUST ...) light their Base_EmissiveMap with
//! `mechanics_glow_intensity` while hot.
//!
//! LEDS (VehicleLed, 0x03605230): `LedMask` red channel picks LED k when it is
//! below 0.03 + 0.04 (k - 1) (k = 1..26, background 1.0 = no LED); the LED
//! emits base emissive (EmissiveColor * Intensity * Base_EmissiveMap) *
//! Led<k> * ColorLed<k>, driven by `.carledsystem`. (The material's own
//! ColorLed<k> are white on every car checked and are not applied.)
//!
//! DISPLAYS: the dash page texture (dash.rs) on the display material.

use crate::asset::MaterialEntry;
use crate::fxdata::*;
use crate::fxstate::{FxState, Indicator};

/// Names for the light-switch positions H cycles through.
pub const STATE_NAMES: [&str; 4] = ["off", "stage 1 (DRL / parking)", "stage 2 (low beam)", "stage 3 (high beam)"];

/// Overall gain from `.carlightingsystem` intensities to the STUDIO's HDR
/// scale, tuned so a lit DRL clips to white in its core and keeps its colour
/// at the edges. A track takes the game's own strength (`outdoor_lamps`).
const LIGHT_GAIN: f32 = 1.2;
/// ⚠ The studio at night, by eye: its exposure stays put, so the lamps are
/// turned up instead (the game's night curve goes the other way).
const STUDIO_NIGHT_LAMPS: f32 = 5.0;
const STUDIO_NIGHT_LEDS: f32 = 3.3;
/// Interior backlights are seen from a metre away against near-black plastic.
/// The studio's; a track takes the game's own strength.
const INTERIOR_GAIN: f32 = 0.6;
/// Brake disc glow: steel_glow intensity * brake_disc_emissive_mult (100)
/// is in the game's absolute units; scaled to ours by eye (a 900 C disc
/// glows orange, not white).
const DISC_GAIN: f32 = 0.025;
/// Hot exhaust: Base_EmissiveMap * mechanics_glow_intensity (0.2 on the
/// M4 GT3) * heat.
const MECH_GAIN: f32 = 12.0;
/// LEDs and display screens (the studio's; a track takes the game's).
const LED_GAIN: f32 = 2.0;
const DISPLAY_GAIN: f32 = 1.4;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Class {
    None,
    Reflector,
    Lens,
    Interior,
    Disc,
    MechGlow,
    Led,
    Display(usize),
    /// a glowing race-number decal (numbers.rs)
    Number,
    /// ac1: an AC1 lamp mesh (lights.ini): txDiffuse x its LIGHT colour
    /// with the lights on, x its BRAKE colour when braking, plus any
    /// ksEmissive
    Ac1Lamp,
    /// ac1: txDiffuse x ksEmissive, always lit
    Ac1Emissive,
    /// ac1: an AC1 dash LED / bar-graph step (digital_instruments.ini): its
    /// EMISSIVE while on, or the mesh shown only while on
    Ac1Led,
    /// ac1: txDiffuse x the ksEmissive the car's graphics script gives it
    /// this frame (carfx.rs; fx block rows 21.., rgb)
    Ac1Script,
}

/// An AC1 lamp's colours (ac1/car.rs): the lamps on, braking, high beam, left
/// and right indicator, reversing. In the uniform's emis_f[0..1], emis_x[0],
/// emis_r[0..2].
const AC1_LAMP_KEYS: [&str; 6] = ["ac1LightColor", "ac1BrakeColor", "ac1HighColor", "ac1LeftColor", "ac1RightColor", "ac1ReverseColor"];

/// How many AC1 LEDs the fx block carries: 7 x 4 floats of 20 bits each.
pub const AC1_LEDS: usize = 560;

/// AC1 emissive units (ksEmissive, lights.ini COLOR) to ours: AC1 draws
/// `txDiffuse x COLOR` over a surface its sun lights to ~1, and a lamp's
/// COLOR is ~100: x0.25 puts a lit brake lamp at the M4's (30 x LIGHT_GAIN)
pub const AC1_EMISSIVE_GAIN: f32 = 0.25;

/// What the uniform needs to know about one material's emission.
#[derive(Clone)]
pub struct LightSrc {
    pub class: Class,
    /// per function slot (see `FN_*`): material colour
    colors: [[f32; 3]; 15],
    emissive: [f32; 3],
    /// ac1: the AC1 lamp / emissive colours by param name
    ac1: std::collections::HashMap<&'static str, [f32; 3]>,
}

/// Material colour param per lighting function, in FN_* order.
const FN_COLOR: [&str; 15] = [
    "DaylightColor", "LowBeamColor", "HighBeamColor",
    "RearLightColor", "BrakeLightColor", "RainFogLightColor", "ReverseLightColor",
    "FrontIndicatorColor", "FrontIndicatorColor", "RearIndicatorColor", "RearIndicatorColor",
    "LFSpecialLightColor", "RFSpecialLightColor", "LRSpecialLightColor", "RRSpecialLightColor",
];

pub fn classify(m: &MaterialEntry, fx: Option<&CarFx>) -> Class {
    let shader = m.shader.as_deref().unwrap_or("").to_lowercase();
    let file = m.file.to_lowercase();
    let stem = file.trim_end_matches(".material");
    if let Some(fx) = fx {
        if let Some(i) = fx.dash.iter().position(|p| p.material == m.path
            || p.material.rsplit('/').next() == Some(&file)) {
            return Class::Display(i);
        }
        if fx.actor.mech_glow_intensity > 0.0
            && fx.actor.mech_glow_batches.iter().any(|b| b.to_lowercase() == stem)
            && m.slots.contains_key("Base_EmissiveMap") {
            return Class::MechGlow;
        }
    }
    if m.colors.contains_key("ac1Led") {
        return Class::Ac1Led;
    }
    if m.params.contains_key("ac1Script") {
        return Class::Ac1Script;
    }
    if AC1_LAMP_KEYS.iter().any(|k| m.colors.contains_key(*k)) {
        return Class::Ac1Lamp;
    }
    if m.params.contains_key("ac1Disc") && m.slots.contains_key("Base_EmissiveMap") {
        return Class::Disc;
    }
    if m.colors.contains_key("ac1Emissive") {
        return Class::Ac1Emissive;
    }
    if m.path.starts_with("evoview/numbers/") {
        return if m.slots.contains_key("Base_EmissiveMap") { Class::Number } else { Class::None };
    }
    let has_mask = m.slots.contains_key("FunctionMask1") || m.slots.contains_key("FunctionMask2");
    if has_mask && shader == "vehiclelight" {
        return Class::Reflector;
    }
    if has_mask && shader.contains("glass") {
        return Class::Lens;
    }
    if shader == "vehicledisc" {
        return Class::Disc;
    }
    if shader == "vehicleled" && m.slots.contains_key("LedMask") {
        return Class::Led;
    }
    // Interior backlights only. LED strips (`LedMask`) are rev lights,
    // dark at idle - Class::Led above.
    if crate::material::is_cabin(&file)
        && m.slots.contains_key("Base_EmissiveMap")
        && !m.slots.contains_key("LedMask")
        && m.param(&["Base_HasEmissiveMap"], 1.0) > 0.5
    {
        return Class::Interior;
    }
    Class::None
}

/// Which texture slot feeds `t_emis`, and whether it is colour (sRGB) data.
pub fn emissive_slot(m: &MaterialEntry, fx: Option<&CarFx>) -> Option<(usize, bool)> {
    match classify(m, fx) {
        Class::Reflector | Class::Lens => m.slot(&["FunctionMask1"]).map(|i| (i, false)),
        Class::Interior | Class::MechGlow | Class::Number => m.slot(&["Base_EmissiveMap"]).map(|i| (i, true)),
        Class::Disc => m.slot(&["Base_EmissiveMap"]).map(|i| (i, false)),
        Class::Led => m.slot(&["Base_EmissiveMap"]).map(|i| (i, true)),
        // no txDiffuse: a white stand-in (material.rs) - the colour alone
        Class::Ac1Lamp | Class::Ac1Emissive | Class::Ac1Led | Class::Ac1Script => m.slot(&["txDiffuse"]).map(|i| (i, true)),
        Class::Display(_) | Class::None => None,
    }
}

/// The second mask (indicators / reverse / specials) of a lamp.
pub fn mask2_slot(m: &MaterialEntry, fx: Option<&CarFx>) -> Option<usize> {
    match classify(m, fx) {
        Class::Reflector | Class::Lens => m.slot(&["FunctionMask2"]),
        // VehicleLed: the LED index mask rides in the second mask slot
        Class::Led => m.slot(&["LedMask"]),
        _ => None,
    }
}

fn fn_color(m: &MaterialEntry, name: &str, rear: bool) -> [f32; 3] {
    let dflt = if rear { [1.0, 0.0, 0.0, 1.0] } else { [1.0, 1.0, 1.0, 1.0] };
    let c = m.color(&[name], dflt);
    [c[0], c[1], c[2]]
}

pub fn source(m: &MaterialEntry, fx: Option<&CarFx>) -> LightSrc {
    let class = classify(m, fx);
    let mut colors = [[0.0; 3]; 15];
    for (i, n) in FN_COLOR.iter().enumerate() {
        // rear functions default red; indicators amber
        let rear = matches!(i, FN_REAR | FN_BRAKE | FN_RAINFOG);
        colors[i] = fn_color(m, n, rear);
        if (FN_LF_IND..=FN_RR_IND).contains(&i) && m.colors.get(*n).is_none() {
            colors[i] = [1.0, 0.305, 0.0];
        }
        if i == FN_REVERSE && m.colors.get(*n).is_none() {
            colors[i] = [1.0, 1.0, 1.0];
        }
    }
    let mut e = m.color(&["Base_EmissiveColor", "EmissiveColor"], [1.0, 1.0, 1.0, 1.0]);
    // the interior shader and the LEDs' (03b73db0): the map alone, unless the
    // colour is asked to tint it - some dials name black beside their map
    if matches!(class, Class::Interior | Class::Led) && m.slots.contains_key("Base_EmissiveMap") && m.param(&["Modulation_BaseEmissive"], 0.0) < 0.5 {
        e = [1.0; 4];
    }
    let k = m.param(&["Base_EmissiveIntensity", "EmissiveIntensity"], 1.0).max(0.0);
    let emissive = match class {
        // the glow mask is the whole story; intensity is the temperature's
        Class::Disc | Class::MechGlow => [e[0], e[1], e[2]],
        Class::Led => {
            let k = if k > 0.0 { k } else { 1.0 };
            [e[0] * k, e[1] * k, e[2] * k]
        }
        _ => [e[0] * k, e[1] * k, e[2] * k],
    };
    let mut ac1 = std::collections::HashMap::new();
    for k in AC1_LAMP_KEYS.into_iter().chain(["ac1Emissive", "ac1Overlay"]) {
        if let Some(v) = m.colors.get(k).filter(|v| v.len() >= 3) {
            ac1.insert(k, [v[0], v[1], v[2]]);
        }
    }
    if let Some(v) = m.colors.get("ac1Led").filter(|v| v.len() >= 4) {
        ac1.insert("ac1Led", [v[0], v[1], v[2]]);
        ac1.insert("ac1LedIndex", [v[3], m.param(&["ac1LedHide"], 0.0), 0.0]);
    }
    if class == Class::Ac1Script {
        ac1.insert("ac1Script", [m.param(&["ac1Script"], 0.0), 0.0, 0.0]);
    }
    LightSrc { class, colors, emissive, ac1 }
}

/// The emissive part of the material uniform:
/// (mode, emis_f[3], emis_r[3], emis_x[7], fx_m).
///
/// mode: 0 none, 1 emissive map * emis_f[0] (interior, on with the ignition),
/// 2 function mask, 3 disc glow, 4 mechanics glow, 5 LED, 6 display,
/// 7 race number (always lit).
/// For mode 2 the colours are per function, slots:
///   emis_f = [high, low, daylight]   (FunctionMask1 B/G/R at the front)
///   emis_r = [rain-fog, brake, tail] (FunctionMask1 B/G/R at the rear)
///   emis_x = [reverse, front ind, rear ind, LF, RF, LR, RR special]
/// fx_m.x = 1 lens (glass intensities), 0 reflector.
pub fn uniforms(src: &LightSrc) -> (f32, [[f32; 4]; 6], [[f32; 4]; 7], [f32; 4]) {
    let mut out = [[0.0f32; 4]; 6];
    let mut x = [[0.0f32; 4]; 7];
    let c4 = |c: [f32; 3]| [c[0], c[1], c[2], 0.0];
    match src.class {
        Class::None => (0.0, out, x, [0.0; 4]),
        Class::Interior => {
            out[0] = c4(src.emissive.map(|v| v * INTERIOR_GAIN));
            (1.0, out, x, [0.0; 4])
        }
        Class::Reflector | Class::Lens => {
            let lens = src.class == Class::Lens;
            let cl = &src.colors;
            out = [c4(cl[FN_HIGHBEAM]), c4(cl[FN_LOWBEAM]), c4(cl[FN_DAYLIGHT]),
                   c4(cl[FN_RAINFOG]), c4(cl[FN_BRAKE]), c4(cl[FN_REAR])];
            x = [c4(cl[FN_REVERSE]), c4(cl[FN_LF_IND]), c4(cl[FN_LR_IND]),
                 c4(cl[11]), c4(cl[12]), c4(cl[13]), c4(cl[14])];
            (2.0, out, x, [if lens { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0])
        }
        Class::Disc => {
            out[0] = c4(src.emissive);
            (3.0, out, x, [0.0; 4])
        }
        Class::MechGlow => {
            out[0] = c4(src.emissive);
            (4.0, out, x, [0.0; 4])
        }
        Class::Led => {
            out[0] = c4(src.emissive);
            (5.0, out, x, [0.0; 4])
        }
        Class::Display(_) => {
            // an AC1 overlay page (ac1/instruments.rs): x its emission
            // scale, y 1 = blended over the screen beneath
            if let Some(v) = src.ac1.get("ac1Overlay") {
                out[0] = [v[0] * AC1_EMISSIVE_GAIN, 1.0, 0.0, 0.0];
            }
            (6.0, out, x, [0.0; 4])
        }
        Class::Ac1Led => {
            out[0] = c4(src.ac1.get("ac1Led").copied().unwrap_or([0.0; 3]).map(|x| x * AC1_EMISSIVE_GAIN));
            let ix = src.ac1.get("ac1LedIndex").copied().unwrap_or([0.0; 3]);
            out[1] = [ix[0], ix[1], 0.0, 0.0];
            (9.0, out, x, [0.0; 4])
        }
        Class::Ac1Script => {
            out[1][0] = src.ac1.get("ac1Script").map_or(0.0, |v| v[0]);
            (10.0, out, x, [0.0; 4])
        }
        Class::Ac1Lamp => {
            let c = |k: &str| {
                let v = src.ac1.get(k).copied().unwrap_or([0.0; 3]);
                c4(v.map(|x| x * AC1_EMISSIVE_GAIN / LIGHT_GAIN))
            };
            out[0] = c("ac1LightColor");
            out[1] = c("ac1BrakeColor");
            out[2] = c("ac1Emissive");
            out[3] = c("ac1LeftColor");
            out[4] = c("ac1RightColor");
            out[5] = c("ac1ReverseColor");
            x[0] = c("ac1HighColor");
            (8.0, out, x, [0.0; 4])
        }
        Class::Ac1Emissive => {
            out[0] = c4(src.ac1.get("ac1Emissive").copied().unwrap_or([0.0; 3]).map(|x| x * AC1_EMISSIVE_GAIN));
            (7.0, out, x, [0.0; 4])
        }
        // the emissive map x colour, always lit
        Class::Number => {
            out[0] = c4(src.emissive);
            (7.0, out, x, [0.0; 4])
        }
    }
}

// ----------------------------------------------------------- runtime state --

/// Per-function intensities (reflector, glass) for the car's current state,
/// from its `.carlightingsystem`. Without one (a bare export) the BMW M4 CSL
/// numbers stand in.
pub fn function_intensities(fx: Option<&CarFx>, st: &FxState) -> ([f32; FN_COUNT], [f32; FN_COUNT]) {
    let mut refl = [0.0f32; FN_COUNT];
    let mut glass = [0.0f32; FN_COUNT];
    if let Some(f) = st.force_fn {
        let (a, b) = fx.and_then(|x| x.light_sys.as_ref()).map_or((0.0, 0.0), |ls| strongest(ls, f));
        if f < FN_COUNT {
            refl[f] = if a > 0.0 { a } else { 10.0 };
            glass[f] = if b > 0.0 { b } else { 1.0 };
        }
        return (refl, glass);
    }
    let Some(ls) = fx.and_then(|f| f.light_sys.as_ref()) else {
        // M4 CSL: stage 1 DRL 8/0.6, low 3/0.1, high 30/0.5, tail 1/1,
        // brake 30/5, fog 10/2
        let set = |r: &mut [f32; FN_COUNT], g: &mut [f32; FN_COUNT], f: usize, a: f32, b: f32| { r[f] = a; g[f] = b; };
        if st.lights >= 1 { set(&mut refl, &mut glass, FN_DAYLIGHT, 8.0, 0.6); set(&mut refl, &mut glass, FN_REAR, 1.0, 1.0); }
        if st.lights >= 2 { set(&mut refl, &mut glass, FN_LOWBEAM, 3.0, 0.1); }
        if st.lights >= 3 { set(&mut refl, &mut glass, FN_HIGHBEAM, 30.0, 0.5); }
        if st.brake > 0.05 { set(&mut refl, &mut glass, FN_BRAKE, 30.0 * st.brake, 5.0 * st.brake); }
        if st.fog { set(&mut refl, &mut glass, FN_RAINFOG, 10.0, 2.0); }
        if st.gear < 0 { set(&mut refl, &mut glass, FN_REVERSE, 10.0, 1.0); }
        // indicators at the usual 90 a minute
        if st.blink_phase.unwrap_or(st.time.rem_euclid(0.667) < 0.333) {
            use Indicator::*;
            if matches!(st.indicator, Left | Hazard) { for f in [FN_LF_IND, FN_LR_IND] { set(&mut refl, &mut glass, f, 3.0, 1.0); } }
            if matches!(st.indicator, Right | Hazard) { for f in [FN_RF_IND, FN_RR_IND] { set(&mut refl, &mut glass, f, 3.0, 1.0); } }
        }
        return (refl, glass);
    };
    let blink_lit = |e: &LightEntry| -> bool {
        if let Some(p) = st.blink_phase {
            return p;
        }
        let (start_off, on, off) = match ls.blinkers.get(&e.blinker) {
            Some(b) => (b.start_off, b.on, b.off),
            None => match e.blink {
                Some(b) => b,
                None => return true,
            },
        };
        let period = (on + off).max(0.05);
        let t = st.time.rem_euclid(period);
        let lit = t < on;
        if start_off { !lit } else { lit }
    };
    let active = |cat: u32| -> bool {
        match cat {
            CAT_MAIN => true,
            CAT_COCKPIT => true,
            CAT_BRAKE => st.brake > 0.05,
            CAT_REVERSE => st.gear < 0,
            CAT_RAIN => st.fog,
            CAT_LEFT => st.indicator == Indicator::Left,
            CAT_RIGHT => st.indicator == Indicator::Right,
            CAT_WARNING => st.indicator == Indicator::Hazard,
            CAT_FLASHING => false,
            CAT_PIT_LIMITER => st.pit_limiter,
            _ => false,
        }
    };
    let mut apply = |set: &LightSet| {
        if !active(set.category) {
            return;
        }
        for e in &set.entries {
            let f = e.function as usize;
            if f >= FN_COUNT {
                continue;
            }
            let (mut a, mut b) = (e.on, e.glass_on);
            if (!e.blinker.is_empty() || e.blink.is_some()) && !blink_lit(e) {
                a = 0.0;
                b = 0.0;
            }
            if set.category == CAT_BRAKE {
                a *= st.brake;
                b *= st.brake;
            }
            refl[f] = a;
            glass[f] = b;
        }
    };
    // The game's light switch has the stages and no "off": the first one is
    // on with the ignition (the daytime running lights, dark on cars that
    // have none, the tail lamps off).
    if (st.lights > 0 || st.ignition()) && !ls.stages.is_empty() {
        let stage = (st.lights.max(1) as usize - 1).min(ls.stages.len() - 1);
        // Main lights first, then the modifiers (indicators turn a DRL off)
        let mut sets: Vec<&LightSet> = ls.stages[stage].iter().collect();
        sets.sort_by_key(|s| (s.category != CAT_MAIN) as u8);
        for s in sets {
            apply(s);
        }
    } else if st.lights == 0 && !ls.stages.is_empty() {
        // lights off: indicators / hazards still work, from stage 1's sets
        for s in &ls.stages[0] {
            if s.category != CAT_MAIN && s.category != CAT_COCKPIT {
                apply(s);
            }
        }
    }
    for s in &ls.shared {
        apply(s);
    }
    (refl, glass)
}

/// The strongest (reflector, glass) intensity function `f` gets anywhere in
/// the car's lighting system; (0, 0) = the car never lights it.
pub fn strongest(ls: &LightSystem, f: usize) -> (f32, f32) {
    let mut best = (0.0f32, 0.0f32);
    for set in ls.stages.iter().flatten().chain(ls.shared.iter()) {
        for e in &set.entries {
            if e.function as usize == f {
                best.0 = best.0.max(e.on);
                best.1 = best.1.max(e.glass_on);
            }
        }
    }
    best
}

/// Which LED (0 = Led_01) a LedMask red of `m` picks, by the game's own
/// steps (03605230): 0.04 apart from 0.03, but the 13th at 0.50.
/// shader.wgsl mode 5 does the same.
#[cfg(test)]
pub fn led_of(m: f32) -> usize {
    let i = if m < 0.03 { 0 } else if m < 0.4999 { ((m - 0.03) / 0.04) as usize + 1 } else { ((m - 0.5) / 0.04 + 1e-3) as usize + 13 };
    i.min(25)
}

/// LED values for the state: (intensity, colour) per Led_01..Led_26, from
/// the car's `.carledsystem`.
pub fn led_values(fx: Option<&CarFx>, st: &FxState) -> [(f32, [f32; 3]); 26] {
    let mut out = [(0.0f32, [0.0f32; 3]); 26];
    let Some(sys) = fx.and_then(|f| f.led_sys.as_ref()) else { return out };
    let blink = |l: &LedInst| -> bool {
        if l.time_off <= 0.0 {
            return true;
        }
        let period = (l.time_on.max(0.01) + l.time_off).max(0.02);
        let lit = st.time.rem_euclid(period) < l.time_on.max(0.01);
        if l.start_off { !lit } else { lit }
    };
    let mut set = |l: &LedInst, on: bool| {
        let i = l.led as usize;
        if i >= 26 {
            return;
        }
        if on && blink(l) {
            out[i] = (l.value_on.max(0.0), [l.color_on[0], l.color_on[1], l.color_on[2]]);
        } else if l.value_off > 0.0 {
            out[i] = (l.value_off, [l.color_off[0], l.color_off[1], l.color_off[2]]);
        }
    };
    if crate::envc::var_os("EVOVIEW_LED_LOG").is_some() {
        static ONCE: std::sync::Once = std::sync::Once::new();
        ONCE.call_once(|| {
            for g in 0..48u32 {
                for stage in 0..4usize {
                    for l in sys.group(g, stage) {
                        eprintln!("LED group {g} stage {stage} -> led {} on {:.2} {:?} off {:.2} thr {:.0} blink {:.2}/{:.2}", l.led, l.value_on, l.color_on, l.value_off, l.threshold, l.time_on, l.time_off);
                    }
                }
            }
        });
    }
    let ignition = st.ignition();
    if ignition {
        // Ignition 1 is the key turned and the engine not yet running (the
        // sound's ignition input goes 0, 1, 2 likewise): the lamp test. The
        // road cars light all their warnings on it and on engine_not_running
        // alike, and kept them lit at speed. 0: any ignition (race cars).
        let live = st.tell.map_or(st.rpm > 0.0, |t| t.engine_live);
        for l in sys.group(LED_IGNITION, 0) { set(l, !live || l.threshold < 0.5); }
        if !live {
            for l in sys.group(LED_ENGINE_OFF, 0) { set(l, true); }
        }
    }
    // (the switch's first stage is on with the ignition, as the lamps':
    // the lit buttons of a race car's wheel)
    if st.lights > 0 || ignition {
        let stage = st.lights.max(1) as usize - 1;
        for l in sys.group(LED_MAIN_STAGE, stage) { set(l, true); }
        for l in sys.group(LED_COCKPIT_STAGE, stage) { set(l, true); }
    }
    // shift lights: on above their threshold
    for l in sys.group(LED_RPM, 0) {
        set(l, st.rpm >= l.threshold && l.threshold > 0.0);
    }
    let limiter = if sys.limiter_rpm > 0.0 { sys.limiter_rpm } else { f32::MAX };
    if st.rpm >= limiter {
        for l in sys.group(LED_LIMITER, 0) { set(l, true); }
    }
    let lit = st.blink_phase.unwrap_or(st.time.rem_euclid(1.0) < 0.5);
    let (left, right) = match st.indicator {
        Indicator::Left => (true, false),
        Indicator::Right => (false, true),
        Indicator::Hazard => (true, true),
        Indicator::Off => (false, false),
    };
    if st.indicator == Indicator::Hazard {
        for l in sys.group(LED_WARNING, 0) { set(l, lit); }
    } else {
        if left { for l in sys.group(LED_LEFT, 0) { set(l, lit); } }
        if right { for l in sys.group(LED_RIGHT, 0) { set(l, lit); } }
    }
    if st.fog {
        for l in sys.group(LED_RAIN, 0) { set(l, true); }
    }
    if st.pit_limiter {
        for l in sys.group(LED_PIT, 0) { set(l, true); }
    }
    // the gear display: one list a gear, reverse, neutral, first ...
    let g = (st.gear + 1).max(0) as usize;
    if ignition {
        for l in sys.group(LED_GEARBOX, g) { set(l, true); }
    }
    if ignition {
        for l in sys.group(LED_PERF_MODE, st.tell.map_or(0, |t| t.perf_mode)) { set(l, true); }
    }
    if let Some(t) = st.tell.filter(|_| ignition) {
        for (group, on) in [(LED_ABS, t.abs_act), (LED_TC, t.tc_act), (LED_ABS_OFF, t.abs_off), (LED_TC_OFF, t.tc_off),
                            (LED_LAUNCH, t.launch), (LED_HANDBRAKE, t.handbrake),
                            (LED_DRS_AVAILABLE, t.drs), (LED_DRS_OPEN, t.drs_open)] {
            if on {
                for l in sys.group(group, 0) { set(l, true); }
            }
        }
        // low fuel: at the threshold's litres or fewer
        for l in sys.group(LED_FUEL, 0) {
            if t.fuel_l <= l.threshold { set(l, true); }
        }
        // ⚠ the slip ratio stands in for the game's per-wheel slip / lock
        for (k, s) in t.slip.iter().enumerate() {
            for l in sys.group(LED_SLIP + k as u32, 0) {
                if *s >= l.threshold.max(0.05) { set(l, true); }
            }
            for l in sys.group(LED_LOCK + k as u32, 0) {
                if -*s >= l.threshold.max(0.05) { set(l, true); }
            }
        }
    }
    out
}

/// Brake disc temperature -> (rgb * strength) from steel_glow.curve4.
pub fn disc_glow(fx: Option<&CarFx>, temp_c: f32) -> [f32; 3] {
    let Some(sh) = fx.map(|f| &f.shading) else { return [0.0; 3] };
    let c = &sh.disc_curve;
    if c.len() < 4 {
        return [0.0; 3];
    }
    let k = c[3].eval(temp_c) * sh.disc_emissive_mult * DISC_GAIN;
    [c[0].eval(temp_c) * k, c[1].eval(temp_c) * k, c[2].eval(temp_c) * k]
}

/// The lamps and LEDs of a car on a track with a time of day: the game's
/// `mask x colour x intensity x multiplier` in the scene's own units, the
/// multiplier from its curve over the sun's zenith angle (degrees). `k` is what
/// the shader multiplies every emission by after this (fx[63].w).
/// ⚠ A car without the curve (an AC1 conversion) takes the game's values.
pub fn outdoor_lamps(b: &mut [[f32; 4]; FX_VEC4], fx: Option<&CarFx>, zenith: f32, dull: f32, k: f32) {
    let night = ((zenith - 91.0) / 4.0).clamp(0.0, 1.0);
    let of = |c: Option<&Curve>, n: f32| match c.filter(|c| !c.is_empty()) {
        Some(c) => c.eval(zenith),
        None => 1.0 + (n - 1.0) * night,
    };
    b[2][3] = of(fx.map(|f| &f.shading.light_mult), 0.2) / k.max(1e-4);
    b[3][3] = of(fx.map(|f| &f.shading.led_mult), 0.3) / k.max(1e-4);
    // the dash and its buttons: vehicleInteriorEmissiveMultiplier, 1 by day
    // (the sun 2 degrees up too), 0.3 with it 18 and 24 degrees down
    b[1][2] *= of(None, 0.3) / (INTERIOR_GAIN * k.max(1e-4));
    let exposed = crate::post::game_exposure().unwrap_or(1.0).max(1e-3);
    b[63][0] = display_light(fx, zenith, dull) * (DISPLAY_EXPOSED / exposed).min(1.0) / k.max(1e-4);
}

/// The exposure past which a dash's screens get no brighter in the picture.
/// Measured, not from the game's data: nine scenes, exposure 1.1 to 197.
const DISPLAY_EXPOSED: f32 = 4.5;

/// How bright a dash's screens are (CarShadingGlobalSetting digital_display_*):
/// half of what their page says by day, more under a dull sky and at night.
/// (The three curves are the game's, how they go together is read off their
/// names: in its pictures a page's white is 0.36 to 0.5 of what 1.4 gave.)
/// ⚠ A car without them (an AC1 conversion) takes the game's values.
fn display_light(fx: Option<&CarFx>, zenith: f32, dull: f32) -> f32 {
    let of = |i: usize, x: f32, own: [(f32, f32); 3]| match fx.map(|f| &f.shading.displays[i]).filter(|c| !c.is_empty()) {
        Some(c) => c.eval(x),
        None => Curve(own.to_vec()).eval(x),
    };
    let sun = of(0, zenith, [(85.0, 0.5), (88.0, 0.8), (95.0, 0.92)]);
    let weather = of(1, dull, [(0.0, 1.0), (0.3, 1.5), (0.7, 1.8)]);
    let counts = of(2, zenith, [(85.0, 0.9), (88.0, 0.6), (98.0, 0.5)]);
    sun * (1.0 + (weather - 1.0) * counts)
}

/// The glows a car's graphics script asks for (carfx.rs), into the LED colour
/// rows of the fx block: an AC1 car has none of the game's LEDs.
pub fn script_glow(b: &mut [[f32; 4]; FX_VEC4], glow: &[[f32; 3]]) {
    for (r, g) in b[21..].iter_mut().zip(glow.iter().take(crate::carfx::GLOWS)) {
        for c in 0..3 {
            r[c] = g[c] * AC1_EMISSIVE_GAIN;
        }
    }
}

/// Number of vec4s in the camera uniform's fx block.
pub const FX_VEC4: usize = 64;

/// Spot lights thrown by the lamps, up to this many (floor + bodywork).
pub const MAX_SPOTS: usize = 4;

/// The per-frame fx block of the camera uniform. Layout (shader.wgsl
/// `camera.fx[...]` must match):
///   0  x ambient scale (night), y time, z wet, w dirt
///   1  x mech glow, y rim velocity, z interior backlights on, w display on
///   2  disc glow rgb (front), w light gain
///   3  disc glow rgb (rear), w LED gain
///   4..8   reflector intensity per function (19 + pad)
///   9..13  glass intensity per function
///   14..20 LED intensity (26)
///   21..46 LED colour (26); w of 21..23: colour of the light on smoke
///   47..58 spots: 4 x (pos + radius, dir + cos outer, colour * I + cos inner)
///   59 dirt dust colour + roughness
///   60 dirt dust darker colour + darkening factor
///   61 dirt grime colour + roughness
///   62 dirt rubber colour + roughness
///   63 x display gain
pub fn fx_block(fx: Option<&CarFx>, st: &FxState, outdoor: bool) -> [[f32; 4]; FX_VEC4] {
    let mut b = [[0.0f32; 4]; FX_VEC4];
    let sh = fx.map(|f| &f.shading);
    // night: the studio's sky and rig go dark
    let (lmul, ledmul) = if st.night { (STUDIO_NIGHT_LAMPS, STUDIO_NIGHT_LEDS) } else { (1.0, 1.0) };
    b[0] = [if st.night { NIGHT_AMBIENT } else { 1.0 }, st.time, st.wet, st.dirt];
    let heat = st.exhaust_heat;
    let mech = fx.map_or(0.0, |f| f.actor.mech_glow_intensity) * heat * MECH_GAIN;
    // rim velocity: 0 at tyre_min_blur_speed, 1 at tyre_max_blur_speed (km/h)
    let (lo, hi) = sh.map_or((20.0, 60.0), |s| (s.tyre_min_blur_speed, s.tyre_max_blur_speed.max(s.tyre_min_blur_speed + 1.0)));
    let rimv = ((st.speed_mps * 3.6 - lo) / (hi - lo)).clamp(0.0, 1.0);
    let ign = st.rpm > 0.0 || st.lights > 0;
    b[1] = [mech, rimv, if ign { 1.0 } else { 0.0 }, if ign { 1.0 } else { 0.0 }];
    let d = disc_glow(fx, st.disc_temp_c);
    b[2] = [d[0], d[1], d[2], LIGHT_GAIN * lmul];
    b[3] = [d[0], d[1], d[2], LED_GAIN * ledmul];
    let (refl, glass) = function_intensities(fx, st);
    for i in 0..FN_COUNT {
        b[4 + i / 4][i % 4] = refl[i];
        b[9 + i / 4][i % 4] = glass[i];
    }
    let leds = led_values(fx, st);
    for (i, (v, c)) in leds.iter().enumerate() {
        b[14 + i / 4][i % 4] = *v;
        b[21 + i] = [c[0], c[1], c[2], 1.0];
    }
    // an AC1 car's LEDs: on / off bits, 20 to a float (shader.wgsl mode 9)
    if let Some(l) = fx.map(|f| &f.ac1_leds).filter(|l| !l.is_empty()) {
        let on = st.rpm > 0.0;
        let v = crate::ac1::instruments::Values {
            rpm: st.rpm, kmh: st.speed_mps.abs() * 3.6,
            boost: if on { (st.throttle * st.rpm / 7000.0 * 1.2 - 0.6).max(0.0) } else { 0.0 },
            fuel: 42.0, water: if on { 88.0 } else { 20.0 }, time: st.time,
        };
        let mut words = [0u32; 28];
        for (i, d) in l.iter().enumerate().take(AC1_LEDS) {
            if d.cond.on(&v) {
                words[i / 20] |= 1 << (i % 20);
            }
        }
        for (k, w) in words.iter().enumerate() {
            b[14 + k / 4][k % 4] = *w as f32;
        }
    }
    // ---- spots ----
    let mut n = 0;
    if let Some(f) = fx {
        let sh = &f.shading;
        for l in &f.actor.lights {
            if n >= MAX_SPOTS {
                break;
            }
            let front = l.location <= 1;
            let rear = l.location == 2 || l.location == 3;
            if !front && !rear {
                continue;
            }
            // which of its functions are lit, and how strongly
            let mut e = 0.0f32;
            for &fun in &l.functions {
                let fu = fun as usize;
                if fu < FN_COUNT && refl[fu] > 0.0 {
                    // emitter_intensity_on lives in the same set entries;
                    // approximate with the function's share of the lamp
                    e = e.max(emitter_share(f, st, fu));
                }
            }
            if e <= 0.0 {
                continue;
            }
            let props = if front { sh.light_front } else { sh.light_rear };
            if props.intensity <= 0.0 {
                continue;
            }
            // The lamp's axis is local -Y, rotated by the transform's Euler
            // angles (degrees, X then Y then Z). Front lamps rot.x = -80:
            // forward and 10 deg down; rear (116.5, 0, -180): backward and
            // ~26 deg down.
            let dir = lamp_dir(l.rot);
            let i = props.intensity * e * SPOT_GAIN * if st.night { 1.0 } else { 0.25 };
            let co = (props.outer.to_radians() * 0.5).cos();
            let ci = (props.inner.to_radians() * 0.5).cos();
            b[47 + n * 3] = [l.pos[0], l.pos[1], l.pos[2], props.radius.min(80.0)];
            b[48 + n * 3] = [dir[0], dir[1], dir[2], co];
            b[49 + n * 3] = [props.color[0] * i, props.color[1] * i, props.color[2] * i, ci];
            n += 1;
        }
        b[59] = [sh.dirt_dust[0], sh.dirt_dust[1], sh.dirt_dust[2], sh.dirt_dust_rough];
        b[60] = [sh.dirt_dust_darker[0], sh.dirt_dust_darker[1], sh.dirt_dust_darker[2], 0.5];
        b[61] = [sh.dirt_grime[0], sh.dirt_grime[1], sh.dirt_grime[2], sh.dirt_grime_rough];
        b[62] = [sh.dirt_rubber[0], sh.dirt_rubber[1], sh.dirt_rubber[2], sh.dirt_rubber_rough];
    }
    let _ = outdoor;
    b[63] = [DISPLAY_GAIN, n as f32, 0.0, 0.0];
    b
}

/// Rows of the camera uniform's `ai_fx` block.
pub const AI_FX_VEC4: usize = 20;

/// The AI cars' lamps (race.rs): every AI shares one light switch (`st`:
/// the session's - lit at night or in the rain) and brakes on its own, so
/// the block holds the per-function intensities with the brake off (rows
/// 0..4 reflector, 5..9 glass) and on (10..19); each AI instance carries its
/// pedal (instance facing.z = 1 + brake) and the shader blends the two.
/// The intensities are the player's car's lighting system, the colours
/// each AI material's own.
pub fn ai_fx_block(fx: Option<&CarFx>, st: &FxState) -> [[f32; 4]; AI_FX_VEC4] {
    let mut b = [[0.0f32; 4]; AI_FX_VEC4];
    for (half, brake) in [(0usize, 0.0f32), (10, 1.0)] {
        // (their engines run)
        let s = FxState { lights: st.lights.max(1), brake, indicator: Indicator::Off, blink_phase: None, force_fn: None, ..*st };
        let (refl, glass) = function_intensities(fx, &s);
        for i in 0..FN_COUNT {
            b[half + i / 4][i % 4] = refl[i];
            b[half + 5 + i / 4][i % 4] = glass[i];
        }
    }
    b
}

/// Ambient scale at night (studio sky + rig). Not game data: the game's
/// night is a real sky; this just turns the studio down so lamps read.
const NIGHT_AMBIENT: f32 = 0.1;
/// Lamp spot strength on the floor, by eye.
const SPOT_GAIN: f32 = 0.35;

/// A car's lamps on the road for track.rs BEAMS: its head lights, tail lights
/// and rain light, each with the strength of its lit functions and its own
/// colour. `m` places the car. A car without lamp data (an AC1 conversion) gets
/// a pair of head lights at a usual nose. Two lamps in one place (the BMW M4
/// GT3's yellow day light and its low beam) are one, the sum of their colours.
pub fn head_beams(fx: Option<&CarFx>, st: &FxState, m: glam::Mat4, out: &mut [crate::track::Beam]) {
    out.fill([[0.0; 4]; 4]);
    // (car_shading_settings light_front, where the file is not at hand)
    const FRONT: LampProps = LampProps { color: [0.9106, 1.0, 0.7913], intensity: 26.0, radius: 600.0, falloff: 1.2, inner: 20.0, outer: 50.0 };
    if st.lights == 0 {
        return;
    }
    let mut n = 0;
    // (`map`: the pattern it throws, Beam; the left lamp's is the mirrored one)
    let side = m.transform_vector3(glam::Vec3::X).normalize_or_zero();
    let mut put = |p: [f32; 3], d: [f32; 3], q: LampProps, c: [f32; 3], map: f32| {
        let c = c.map(|c| c * q.intensity * 0.25 / std::f32::consts::PI);
        let (p, d) = (m.transform_point3(p.into()), m.transform_vector3(d.into()).normalize_or_zero());
        if let Some(b) = out[..n].iter_mut().find(|b| p.distance(glam::Vec3::from_slice(&b[0])) < 0.2 && d.dot(glam::Vec3::from_slice(&b[1])) > 0.98) {
            for k in 0..3 { b[2][k] += c[k]; }
            b[0][3] = b[0][3].max(q.radius.min(300.0));
        } else if let Some(b) = out.get_mut(n) {
            // (how the car leans turns the pattern: its side against the level)
            let level = d.cross(glam::Vec3::Y).normalize_or_zero();
            let roll = side.dot(level.cross(d)).atan2(side.dot(level).abs()) * side.dot(level).signum();
            // (past 300 m nothing of it is left; two in one place reach as far as
            // the farther)
            *b = [[p.x, p.y, p.z, q.radius.min(300.0)], [d.x, d.y, d.z, q.outer.to_radians().cos()], [c[0], c[1], c[2], q.falloff],
                [q.inner.to_radians().cos(), 0.0, map, roll]];
            n += 1;
        }
    };
    let Some(f) = fx.filter(|f| f.actor.lights.iter().any(|l| l.location <= 1)) else {
        for x in [-0.6, 0.6] {
            put([x, 0.65, 1.9], [0.0, -0.17, 0.985], FRONT, FRONT.color, if x > 0.0 { 2.0 } else { 1.0 });
        }
        return;
    };
    let (refl, _) = function_intensities(fx, st);
    for l in f.actor.lights.iter().filter(|l| l.location <= 4) {
        let k = l.functions.iter().map(|&i| i as usize).filter(|&i| i < FN_COUNT && refl[i] > 0.0)
            .map(|i| emitter_share(f, st, i)).fold(0.0f32, f32::max);
        if crate::envc::var_os("EVOVIEW_BEAM_LOG").is_some() {
            eprintln!("BEAM {} loc {} pos {:?} rot {:?} fn {:?} share {k} {:?}", l.name, l.location, l.pos, l.rot, l.functions, l.color);
        }
        let q = match (l.location, &f.shading) {
            (0 | 1, s) => if s.light_front.intensity > 0.0 { s.light_front } else { FRONT },
            (4, s) => s.light_rain,
            (_, s) => s.light_rear,
        };
        if k > 0.0 && q.intensity > 0.0 {
            let map = match l.location { 0 | 1 if l.pos[0] > 0.0 => 2.0, 0 | 1 => 1.0, _ => 0.0 };
            // (a lamp at a third of its strength reaches a third as far: 180, 30
            // and 6 m in a captured frame, of 600, 600 and 60)
            let q = LampProps { radius: q.radius * k, ..q };
            put(l.pos, lamp_dir(l.rot), q, l.color.unwrap_or(q.color).map(|c| c * k), map);
        }
    }
}

/// The track lamps on the driven car: the MAX_SPOTS that light its centre
/// `c` most, in the fx block's spot rows (shader.wgsl `lamp_car`). `lamps`
/// is LampGrid::lamps, `night` and `k` as the track shader's. Returns which
/// lamp each row is.
pub fn track_spots(b: &mut [[f32; 4]; FX_VEC4], lamps: &[[f32; 16]], c: glam::Vec3, night: f32, k: f32) -> Vec<usize> {
    let mut top: Vec<(f32, usize, f32)> = Vec::new();
    for (i, l) in lamps.iter().enumerate() {
        let on = night.max(l[14]) * k;
        let d = glam::Vec3::new(l[0], l[1], l[2]) - c;
        let d2 = d.length_squared().max(0.25);
        if on <= 0.0 || d2 > l[3] * l[3] {
            continue;
        }
        // the shader's windowed inverse square; an exponent lamp is scaled to
        // meet its own falloff at the car
        let inv = (1.0 - (d2 / (l[3] * l[3])).powi(2)).max(0.0).powi(2) / d2;
        let att = if l[7] < 0.0 { ((1.0 - d2.sqrt() / l[3]) / (2.0 + l[7])).clamp(0.0, 1.0).powi(2) } else if l[7] > 0.0 { d2.sqrt().powf(-l[7]).min(1.0) * ((l[3] - d2.sqrt()) / (0.1 * l[3])).clamp(0.0, 1.0) } else { inv };
        let mut e = att * on * (l[4] + l[5] + l[6]);
        if l[13] > 0.5 {
            let cd = -(d / d2.sqrt()).dot(glam::Vec3::new(l[8], l[9], l[10]));
            // a little wider than the cone: the car is not a point
            e *= ((cd - l[11] + 0.1) / (l[12] - l[11] + 0.1)).clamp(0.0, 1.0);
        }
        if e > 0.0 {
            top.push((e, i, on * att / inv.max(1e-6)));
        }
    }
    top.sort_by(|a, b| b.0.total_cmp(&a.0));
    top.truncate(MAX_SPOTS);
    for (n, &(_, i, s)) in top.iter().enumerate() {
        let l = &lamps[i];
        // a point lamp: a cone every direction is inside
        let (co, ci) = if l[13] > 0.5 { (l[11], l[12]) } else { (-3.0, -2.0) };
        b[47 + n * 3] = [l[0], l[1], l[2], l[3]];
        b[48 + n * 3] = [l[8], l[9], l[10], co];
        b[49 + n * 3] = [l[4] * s, l[5] * s, l[6] * s, ci];
    }
    b[63][1] = top.len() as f32;
    top.iter().map(|t| t.1).collect()
}

/// The lamp in the driven car's cabin (location 5 of its .actor; blue in most
/// race cars), lit by its own function with the head lights, after the
/// track's lamps (`track_spots`), in place of the weakest where all rows are
/// taken. Its negative radius tells the shader its falloff, which the game
/// holds at 1 up close (track.wgsl lamp_falloff).
pub fn cabin_lamp(b: &mut [[f32; 4]; FX_VEC4], fx: Option<&CarFx>, st: &FxState, m: glam::Mat4) {
    let Some(f) = fx else { return };
    let q = f.shading.light_cockpit;
    let Some(l) = f.actor.lights.iter().find(|l| l.location == 5) else { return };
    let (refl, _) = function_intensities(fx, st);
    let k = l.functions.iter().map(|&i| i as usize).filter(|&i| i < FN_COUNT && refl[i] > 0.0)
        .map(|i| emitter_share(f, st, i)).fold(0.0f32, f32::max);
    if k <= 0.0 || q.intensity <= 0.0 {
        return;
    }
    let n = (b[63][1] as usize).min(MAX_SPOTS - 1);
    let p = m.transform_point3(l.pos.into());
    let d = m.transform_vector3(lamp_dir(l.rot).into()).normalize_or_zero();
    let c = l.color.unwrap_or(q.color).map(|c| c * k * q.intensity * 0.25 / std::f32::consts::PI);
    b[47 + n * 3] = [p.x, p.y, p.z, -q.radius * k];
    b[48 + n * 3] = [d.x, d.y, d.z, q.outer.to_radians().cos()];
    b[49 + n * 3] = [c[0], c[1], c[2], q.inner.to_radians().cos()];
    b[63][1] = (n + 1) as f32;
}

fn lamp_dir(rot: [f32; 3]) -> [f32; 3] {
    let (ax, ay, az) = (rot[0].to_radians(), rot[1].to_radians(), rot[2].to_radians());
    let v = [0.0f32, -1.0, 0.0];
    // about X
    let v = [v[0], v[1] * ax.cos() - v[2] * ax.sin(), v[1] * ax.sin() + v[2] * ax.cos()];
    // about Y
    let v = [v[0] * ay.cos() + v[2] * ay.sin(), v[1], -v[0] * ay.sin() + v[2] * ay.cos()];
    // about Z
    let v = [v[0] * az.cos() - v[1] * az.sin(), v[0] * az.sin() + v[1] * az.cos(), v[2]];
    normalize(v)
}

fn normalize(v: [f32; 3]) -> [f32; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
    [v[0] / l, v[1] / l, v[2] / l]
}

/// `emitter_intensity_on` of function `f` in the active sets.
fn emitter_share(fx: &CarFx, st: &FxState, f: usize) -> f32 {
    let Some(ls) = fx.light_sys.as_ref() else { return 1.0 };
    let mut best = 0.0f32;
    let mut scan = |sets: &[LightSet]| {
        for s in sets {
            for e in &s.entries {
                if e.function as usize == f {
                    best = best.max(e.emitter_on);
                }
            }
        }
    };
    if st.lights > 0 && !ls.stages.is_empty() {
        let i = ((st.lights - 1) as usize).min(ls.stages.len() - 1);
        scan(&ls.stages[i]);
    }
    scan(&ls.shared);
    if f == FN_BRAKE {
        best *= st.brake;
    }
    best
}

/// Initial light switch: `EVOVIEW_LIGHTS=<0..3>`, else off.
pub fn initial_state() -> u32 {
    crate::fxstate::FxState::from_env().lights
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn displays_by_sun_and_weather() {
        let at = |z, d| display_light(None, z, d);
        assert_eq!(at(40.0, 0.0), 0.5);
        assert!((at(40.0, 1.0) - 0.5 * 1.72).abs() < 1e-5);
        assert!((at(120.0, 0.0) - 0.92).abs() < 1e-5 && at(120.0, 1.0) > at(120.0, 0.0));
    }

    #[test]
    fn led_mask_steps() {
        // the artists' values are ten times the LED (10 = LED 1 ... 250)
        for k in 0..=25usize {
            assert_eq!(led_of(k as f32 * 10.0 / 255.0), k, "mask {}", k * 10);
        }
        assert_eq!(led_of(1.0), 25);
        // the converter's: the middle of each band
        for k in 0..=25usize {
            assert_eq!(led_of((255.0 * (0.01 + 0.04 * k as f32)).round().min(253.0) / 255.0), k);
        }
    }

    #[test]
    fn warning_lamps_go_out_with_the_engine_running() {
        let l = |led: u32, threshold: f32| LedInst { led, threshold, value_on: 1.0, color_on: [1.0; 4], ..Default::default() };
        let mut sys = crate::fxdata::LedSystem::default();
        sys.groups.insert(LED_IGNITION, vec![vec![l(1, 1.0), l(2, 0.0)]]);
        sys.groups.insert(LED_ENGINE_OFF, vec![vec![l(3, 0.0)]]);
        sys.groups.insert(LED_HANDBRAKE, vec![vec![l(4, 1.0)]]);
        sys.groups.insert(LED_FUEL, vec![vec![l(5, 5.0)]]);
        sys.groups.insert(LED_GEARBOX, vec![vec![l(6, 0.0)], vec![l(7, 0.0)], vec![l(8, 0.0)]]);
        sys.groups.insert(LED_MAIN_STAGE, vec![vec![l(9, 0.0)], vec![l(10, 0.0)]]);
        let fx = CarFx { led_sys: Some(sys), ..Default::default() };
        let on = |st: &FxState| led_values(Some(&fx), st).iter().enumerate().filter(|v| v.1.0 > 0.0).map(|v| v.0).collect::<Vec<_>>();
        let tell = crate::fxstate::Tell { engine_live: false, handbrake: true, fuel_l: 40.0, ..Default::default() };
        // key on, engine off, neutral, handbrake up
        assert_eq!(on(&FxState { lights: 1, gear: 0, tell: Some(tell), ..Default::default() }), [1, 2, 3, 4, 7, 9]);
        // driving off in first with 4 litres left
        let tell = crate::fxstate::Tell { engine_live: true, fuel_l: 4.0, ..Default::default() };
        assert_eq!(on(&FxState { rpm: 3000.0, gear: 1, tell: Some(tell), ..Default::default() }), [2, 5, 8, 9]);
        // the light switch: its first stage is on with the ignition
        assert_eq!(on(&FxState { rpm: 3000.0, gear: 1, lights: 2, tell: Some(tell), ..Default::default() }), [2, 5, 8, 10]);
    }
}

#[cfg(test)]
mod outdoor_tests {
    use super::*;

    /// The multiplier the frame data of two midday captures holds is 1; the
    /// curve ends at 0.2 (lights) and 0.3 (LEDs) at night. It was read upside
    /// down, over the sun's height: lamps at 0.2 by day.
    #[test]
    fn lamps_are_the_games_strength_by_day_and_a_fifth_at_night() {
        let at = |zen: f32, k: f32| {
            let mut b = [[0.0f32; 4]; FX_VEC4];
            outdoor_lamps(&mut b, None, zen, 0.0, k);
            [b[2][3] * k, b[3][3] * k]
        };
        assert_eq!(at(40.0, 0.5), [1.0, 1.0]);
        assert_eq!(at(91.0, 1.0), [1.0, 1.0]);
        let n = at(120.0, 0.25);
        assert!((n[0] - 0.2).abs() < 1e-5 && (n[1] - 0.3).abs() < 1e-5, "{n:?}");
    }
}
