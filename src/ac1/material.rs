// SPDX-License-Identifier: GPL-3.0-or-later

//! AC1 materials (a kn5 shader name, its ks* properties and texture slots) as
//! evoview `MaterialEntry`s, so the car pipeline (material.rs) and the track
//! pipeline (track.rs) shade them with no AC1-specific code.
//!
//! AC1 lights a surface Blinn-Phong style: `tex x (ambient x ksAmbient + sun x
//! ksDiffuse x N.L) + ksSpecular x (N.H)^ksSpecularEXP`, plus (the
//! reflective shaders) an environment reflection of strength
//! `fresnelC + (1 - fresnelC)(1 - N.V)^fresnelEXP`, capped at
//! `fresnelMaxLevel`. evoview is PBR. The mapping, per property:
//!
//! | AC1                         | evoview                                     |
//! |-----------------------------|---------------------------------------------|
//! | ksDiffuse / ksAmbient       | base colour tint: 2.5 x max(diffuse, 0.8 x ambient), max 1 (0.4 = a full albedo); on a track (ambient + 2.5 diffuse) / 3.5, and its ratio to the track's usual level to the power 2.2 (AC1 lights in gamma space) |
//! | ksSpecularEXP, ksSpecular   | roughness: (2 / (exp + 2))^1/4, toward 0.9 as ksSpecular goes to 0 |
//! | fresnelC                    | F0 -> Reflectance (F0 = 0.16 x r^2)          |
//! | fresnelMaxLevel + isAdditive 2, a painted part | clear coat         |
//! | strong fresnelC, dim diffuse | metal                                       |
//! | txDiffuse / txNormal        | base colour / normal map                    |
//! | txDetail (useDetail, detailUVMultiplier) | detail x where the base alpha is low (cars; the paint colour of Kunos cars) |
//! | ksMultilayer txMask + txDetailR/G/B | splat map + Red/Green/Blue layers projected in world space at multR/G/B tiles a metre, x base x magicMult (tracks) |
//! | txMaps on a track           | a roughness map from its specular / gloss / reflection channels (track.rs) |
//! | txDiffuse's alpha, opaque, no txMaps (tracks) | ⚠ its mean x ksSpecular (track.rs) |
//! | blend mode 1 / alpha tested | blendMode 1 (alpha) / 2 (cutout at ksAlphaRef) |
//!
//! Not mapped: damage and dirt maps, the tyre blur maps, the disc
//! glow, emissive (ksEmissive), txDetailA's pattern (the fourth multilayer
//! layer: only its light, by the mask's alpha).

use crate::asset::MaterialEntry;
use rustyac_content::kn5::Material;
use std::collections::HashMap;

/// Which pipeline the material is for.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum For {
    Car,
    /// `level`: what the track's materials usually have (`level`)
    Track { level: f32 },
}

/// How strongly a material is lit in AC1's daylight: ksAmbient x the ambient
/// + ksDiffuse x a sun of 2.5 times that. (The larger of the two made Spa's
/// grass cards, 0.4 and 0.2, as light as if both were 0.4.)
pub fn level(m: &Material) -> f32 {
    let (a, d) = (prop(m, "ksAmbient").unwrap_or(0.4).max(0.0), prop(m, "ksDiffuse").unwrap_or(0.4).max(0.0));
    (a + 2.5 * d) / 3.5
}

/// The usual `level` among a track's materials (their median). AC1 mods set it
/// anywhere from 0.13 (the ek_ touge roads) to 0.4 and leave the exposure to
/// make up for it.
pub fn usual_level(all: impl Iterator<Item = f32>) -> f32 {
    let mut v: Vec<f32> = all.filter(|k| *k > 0.0).collect();
    v.sort_by(f32::total_cmp);
    v.get(v.len() / 2).copied().unwrap_or(0.4).clamp(0.1, 0.4)
}

/// A track material's tint. AC1 multiplies texture and light in gamma space:
/// half of ksDiffuse is a fifth of the light, not half. Linear, Akina's trees
/// (0.11 beside the road's 0.17) came out a third too light.
fn track_tint(k: f32, usual: f32) -> f32 {
    track_strength(k, usual).clamp(0.02, 8.0)
}

/// What an AC1 colour is raised to on its way to our light, and the texture
/// that comes out as it went in: a road's, at the track's usual level.
///
/// AC1's pixel shader makes texture x (ambient x ksAmbient + sun x ksDiffuse x
/// N.L) of the numbers as they are stored, and the result goes to the screen
/// by the default filter's gamma of 1.2: a surface of half the number stands
/// at (1/2)^(1 / 1.2) = 0.56 of the other's tone. Here a texture is decoded to
/// light (^2.2) and the game's tone curve is steep: that surface came out at
/// 0.35. Dark roads, hedges and walls were nearly black, asphalt all grain. So
/// a texel's light is (texture x level)^TONE beside the road's (track.wgsl
/// shade). Its hue and saturation stay as decoded: AC1 shows a crown's red over
/// green as its texture has it (^0.9 to 1), and so do we with the ^2.2; bent
/// as well, all grass went grey.
/// ⚠ The tone curve as a power of 1.4 to 1.5 where a sunlit scene lies (read
/// off a frame's light against its picture at 14:00); the road's texture as
/// 0.45 (Spa's 0.52, Deals Gap's 0.40).
pub const TONE: f32 = 1.25;
const ROAD_TEXTURE: f32 = 0.45;

/// For track.wgsl, on a colour that is already texture^2.2 x `track_strength`:
/// the light that stays as it is, the power round it, and the material's share
/// of the sun and of the sky's light. AC1 lights with ksDiffuse and ksAmbient
/// apart: leaves of 0.25 and 0.75 are as light from the shaded side as a road
/// of 0.45 in the sun (black silhouettes when one number stood for both).
pub fn tone(m: &Material) -> [f32; 4] {
    let (k, lit) = (level(m), |n: &str| prop(m, n).unwrap_or(0.4).max(0.0));
    let share = |v: f32| if k > 1e-3 { (v / k).powf(TONE).min(3.0) } else { 1.0 };
    [2.5 * EXPOSED * ROAD_TEXTURE.powf(2.2), TONE / 2.2, share(lit("ksDiffuse")), share(lit("ksAmbient"))]
}

/// The same with no ceiling: layered ground is dark (two maps multiplied) and
/// may go past 1. Held at 1, Spa's verge stayed a third darker than the tufts
/// AC1 lights to the very same tone.
fn track_strength(k: f32, usual: f32) -> f32 {
    2.5 * EXPOSED * (k / usual).powf(2.2)
}

/// The level the usual one of any track is drawn at: AC1's automatic exposure
/// makes up for the difference. ⚠ A track as dark as Ebisu (0.13) or Montreal
/// (0.2) stood in our light a half or two thirds as bright as a Kunos one; in
/// AC1's own pictures Montreal's road (133) is lighter than Laguna Seca's (102)
/// or the drift track's (85), whose level is 0.35. 0.3 is Spa's and Monza's.
const EXPOSED: f32 = 0.3;

/// Roughness of a Phong lobe `exp` at strength `spec` with a sharp reflection
/// of up to `fresnel_max`.
pub fn roughness(spec: f32, exp: f32, fresnel_max: f32) -> f32 {
    let from_exp = (2.0 / (exp + 2.0)).powf(0.25).clamp(0.08, 1.0);
    let k = (spec * 2.0).clamp(0.0, 1.0);
    let mut rough = 0.9 + (from_exp - 0.9) * k;
    // a reflective surface (the sharp cube-map reflection) is smoother than
    // its Phong lobe says
    if fresnel_max >= 0.3 {
        rough = rough.min(0.35);
    }
    rough.clamp(0.08, 1.0)
}

/// The PBR numbers an AC1 material's ks* properties come out as.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pbr {
    pub tint: f32,
    pub rough: f32,
    pub reflectance: f32,
    pub metal: f32,
    pub coat: f32,
}

fn prop(m: &Material, n: &str) -> Option<f32> {
    m.property(n).map(|p| p.value).filter(|v| v.is_finite())
}

/// ks* properties -> PBR (see the table above).
pub fn pbr(m: &Material) -> Pbr {
    let p = |n: &str, d: f32| prop(m, n).unwrap_or(d);
    let diffuse = p("ksDiffuse", 0.4).max(0.0);
    let ambient = p("ksAmbient", 0.4).max(0.0);
    let spec = p("ksSpecular", 0.0).max(0.0);
    let exp = p("ksSpecularEXP", 10.0).max(0.0);
    let fresnel_c = p("fresnelC", 0.0).clamp(0.0, 1.0);
    let fresnel_max = p("fresnelMaxLevel", 0.0).max(0.0);
    let additive = p("isAdditive", 0.0);
    // AC1's sun is ~2.5x its ambient unit: ksDiffuse 0.4 is a full albedo
    let tint = (2.5 * diffuse.max(0.8 * ambient)).clamp(0.02, 1.0);
    let k = (spec * 2.0).clamp(0.0, 1.0);
    let rough = roughness(spec, exp, fresnel_max);
    // F0: fresnelC where the shader reflects; a specular-only surface the
    // usual dielectric 4 %, scaled by how much specular it has
    let f0 = if fresnel_max > 0.0 { fresnel_c.max(0.02) } else { 0.04 * k.max(0.1) };
    let reflectance = (f0 / 0.16).sqrt().clamp(0.0, 1.0);
    let metal = if fresnel_c >= 0.25 && fresnel_max >= 0.5 && diffuse < 0.35 { 1.0 } else { 0.0 };
    // paint: an additive reflection (2) on a coloured diffuse part. AC1
    // ADDS a sharp cube-map reflection of up to fresnelMaxLevel (0.5-0.6)
    // over the full diffuse; a coat of fresnelMaxLevel alone (F 0.06 head
    // on) read as plastic: x1.6 matches AC1's head-on 0.07-0.1
    let coat = if metal == 0.0 && fresnel_max >= 0.3 && (additive >= 1.5 || (fresnel_c < 0.15 && diffuse >= 0.3)) {
        (fresnel_max * 1.6).clamp(0.0, 1.0)
    } else {
        0.0
    };
    // metal: the tint is the reflection colour, not the dim diffuse
    let tint = if metal > 0.5 { tint.max(0.75) } else { tint };
    Pbr { tint, rough, reflectance, metal, coat }
}

/// Lower-case shader name without any `_`-suffix variants folded away.
fn shader_l(m: &Material) -> String {
    m.shader.display().to_lowercase()
}

/// Is this (blended) material see-through glass?
pub fn is_glass(m: &Material) -> bool {
    let n = m.name.display().to_lowercase();
    let sh = shader_l(m);
    m.alpha_blend_mode == 1
        && (sh.starts_with("kswindscreen") || n.contains("glass") || n.contains("window") || n.contains("windscreen")
            || n.contains("vetro") || n.contains("cristal"))
}

/// The mapped material. `tex` resolves a texture name (as the kn5 spells it)
/// to an index into the scene's textures; `path` is the unique reference the
/// meshes' batches use.
pub fn map(m: &Material, path: &str, tex: &mut dyn FnMut(&str) -> Option<usize>, target: For) -> MaterialEntry {
    let sh = shader_l(m);
    let mut pb = pbr(m);
    if let (For::Track { level: usual }, true) = (target, pb.metal == 0.0) {
        pb.tint = track_tint(level(m), usual);
    }
    let mut slots: HashMap<String, usize> = HashMap::new();
    let mut params: HashMap<String, f32> = HashMap::new();
    let mut colors: HashMap<String, Vec<f32>> = HashMap::new();
    let slot_tex = |name: &str| m.textures.iter().find(|t| t.name == name).map(|t| t.texture.display().into_owned());
    let mut bind = |slots: &mut HashMap<String, usize>, ac: &str, evo: &str| -> bool {
        match slot_tex(ac).and_then(|t| tex(&t)) {
            Some(i) => {
                slots.insert(evo.to_string(), i);
                true
            }
            None => false,
        }
    };
    let glass = is_glass(m);
    let cutout = m.alpha_tested || sh.contains("_at") || sh.starts_with("kstree") || sh.starts_with("ksgrass");
    let blend_mode = if m.alpha_blend_mode == 1 {
        1.0
    } else if cutout {
        2.0
    } else {
        0.0
    };
    let alpha_ref = prop(m, "ksAlphaRef").filter(|v| *v > 0.01 && *v < 0.99).unwrap_or(0.5);
    params.insert("blendMode".into(), blend_mode);
    if blend_mode == 2.0 {
        params.insert("a2cCutoff".into(), alpha_ref);
    }
    let multilayer = sh.starts_with("ksmultilayer");
    let shader: String;
    match target {
        For::Car => {
            let has_alb = bind(&mut slots, "txDiffuse", "txDiffuse");
            // the _damage shaders' txNormal is the dent map, faded in with
            // damage: an undamaged car draws without it
            if !sh.contains("damage") {
                bind(&mut slots, "txNormal", "txNormal");
            }
            if glass {
                shader = "VehicleGlass".into();
                // the glass template samples txDiffuse only behind its flag; the
                // map then IS the tint and the coverage (glass_opacity)
                if has_alb {
                    params.insert("HasBaseColorMap".into(), 1.0);
                } else {
                    colors.insert("Basecolor".into(), vec![0.3, 0.32, 0.33, 0.3]);
                }
            } else {
                shader = format!("ac1_{}", m.shader.display());
                colors.insert("Basecolor".into(), vec![pb.tint, pb.tint, pb.tint, 1.0]);
                if !has_alb {
                    colors.insert("Base_Basecolor".into(), vec![pb.tint, pb.tint, pb.tint, 1.0]);
                }
                // the detail map, multiplied over the base in mesh UV (the
                // car pipeline's mode 3)
                if prop(m, "useDetail").unwrap_or(0.0) > 0.5 {
                    let k = prop(m, "detailUVMultiplier").unwrap_or(0.0);
                    if k > 0.0 && bind(&mut slots, "txDetail", "txDetail") {
                        // AC1: rgb x lerp(detail, 1, base alpha)
                        colors.insert("detailMultiplier".into(), vec![k, k, 0.0, 0.0]);
                        params.insert("ac1DetailMasked".into(), 1.0);
                    }
                }
            }
            // txMaps (the MultiMap shaders): r scales ksSpecular, g
            // ksSpecularEXP, b the reflection - per texel (shader.wgsl,
            // maps.x 2); the ks* numbers ride along for the shader's decode
            if sh.starts_with("ksperpixelmultimap") && bind(&mut slots, "txMaps", "ac1Maps") {
                let p = |n: &str, d: f32| prop(m, n).unwrap_or(d);
                colors.insert("ac1Spec".into(), vec![p("ksSpecular", 0.0).max(0.0), p("ksSpecularEXP", 10.0).max(1.0),
                    p("fresnelMaxLevel", 0.0).max(0.0), 1.0]);
            }
            // F0 from fresnelC (shader.wgsl's game_f0), not a flat 4 %
            params.insert("ac1F0".into(), 1.0);
            // ksEmissive (an rgb in value3): txDiffuse x it, always lit -
            // backlit dials and screens. LED / limiter meshes are driven by
            // the dash at runtime in AC1, off when idle: left dark
            let n_l = m.name.display().to_lowercase();
            if let Some(e) = m.property("ksEmissive").map(|p| p.value3).filter(|e| e.iter().any(|v| *v > 0.0 && v.is_finite())) {
                if !(n_l.contains("led") || n_l.contains("limit") || n_l.contains("shift") || n_l.contains("rpm")) {
                    colors.insert("ac1Emissive".into(), vec![e[0], e[1], e[2], 1.0]);
                }
            }
            // ksBrakeDisc: txGlow is the hot disc's glow mask (lights.rs
            // Class::Disc, by the simulated disc temperature)
            if sh.starts_with("ksbrakedisc") && bind(&mut slots, "txGlow", "Base_EmissiveMap") {
                params.insert("ac1Disc".into(), 1.0);
            }
            // _NMDetail: txNormalDetail tiled detailUVMultiplier times over
            // the base normal, at detailNormalBlend (shader.wgsl, the AC1
            // marker; the clear-coat normal slot carries it)
            let k = prop(m, "detailUVMultiplier").unwrap_or(0.0);
            let blend = prop(m, "detailNormalBlend").unwrap_or(1.0);
            if sh.contains("nmdetail") && k > 0.0 && blend > 0.0 && bind(&mut slots, "txNormalDetail", "Base_ClearCoatNormalMap") {
                params.insert("Base_ClearCoatNormalScale".into(), blend.min(4.0));
                colors.insert("Base_UVscaleClearCoatNormal".into(), vec![k, k]);
            }
            // ksTyres: txBlur, the tread smeared round, fades in with the
            // wheel speed (shader.wgsl misc.w -1; its normal stays)
            if sh.starts_with("kstyres") && !slots.contains_key("txDetail") && bind(&mut slots, "txBlur", "txDetail") {
                params.insert("ac1TyreBlur".into(), 1.0);
            }
            params.insert("Roughness".into(), pb.rough);
            params.insert("Metalness".into(), pb.metal);
            params.insert("Reflectance".into(), pb.reflectance);
            params.insert("ClearCoat".into(), pb.coat);
            // ksAlphaRef as the cutout (alpha-tested decals, stitches, grilles)
            if blend_mode == 2.0 {
                params.insert("__a2c_cutoff".into(), alpha_ref);
                params.insert("__a2c_scale".into(), 8.0);
            }
        }
        For::Track { .. } => {
            let foliage = sh.starts_with("kstree") || sh.starts_with("ksgrass");
            if foliage {
                // the up normals (ac1/track.rs) stay up on the back face
                params.insert("doNotInvertNormalOnBackside".into(), 1.0);
                // and already light every card fully: the Subsurface shader's
                // wrap on top made tufts and crowns a third brighter than
                // the ground they stand on
                params.insert("LightWrap".into(), 0.0);
                // no glint of the sun: on a normal that points up, a card
                // seen from the side toward it was all grazing glare, a
                // beige veil over whole hillsides
                params.insert("SpecularScale".into(), 0.0);
            }
            // ksTree takes no shadow (track.rs bit 8).
            // Not ksGrass: with the floor its tufts glowed in tree shade
            if sh.starts_with("kstree") {
                params.insert("ac1SoftShadow".into(), 1.0);
            }
            shader = if foliage {
                "Subsurface".into()
            } else if multilayer {
                "UberBiplanarMaterial".into()
            } else if glass {
                "Glass".into()
            } else {
                "UberMaterial".into()
            };
            let has_alb = bind(&mut slots, "txDiffuse", "Base_BaseColorMap");
            // ksPerPixelNM_UVMult: the maps tiled diffuseMult / normalMult
            // times (0 = once); a normal map tiled other than the base is
            // left out
            let uvmult = sh.contains("uvmult");
            let dm = prop(m, "diffuseMult").unwrap_or(0.0);
            let nm = prop(m, "normalMult").unwrap_or(0.0);
            if uvmult && dm > 0.0 {
                colors.insert("Base_UVscale".into(), vec![dm, dm]);
            }
            if !uvmult || (nm <= 0.0 && dm <= 0.0) || (nm - dm).abs() < 1e-3 {
                bind(&mut slots, "txNormal", "Base_NormalMap");
            }
            // ksGrass: x 1 + gain (variation over the ground - 0.5); its mean
            // here (track.rs takes the slot out again)
            if sh.starts_with("ksgrass") && bind(&mut slots, "txVariation", "ac1Variation") {
                params.insert("ac1VariationGain".into(), prop(m, "gain").unwrap_or(0.0).clamp(0.0, 4.0));
            }
            if has_alb {
                params.insert("Modulation_BaseBaseColor".into(), 1.0);
            }
            colors.insert("Base_Basecolor".into(), vec![pb.tint, pb.tint, pb.tint, 1.0]);
            if pb.metal == 0.0 {
                colors.insert("ac1Tone".into(), tone(m).to_vec());
            }
            params.insert("Base_Roughness".into(), pb.rough);
            params.insert("Base_Reflectance".into(), pb.reflectance);
            params.insert("Base_NormalScale".into(), 1.0);
            // CSP's _emissive shaders: where the material glows (red: by
            // ksEmissive; the other channels' colours are not read)
            if sh.ends_with("_emissive") {
                bind(&mut slots, "txEmissive", "ac1GlowMask");
            }
            // read, turned into a roughness map and dropped again by track.rs
            if sh.starts_with("ksperpixelmultimap") && bind(&mut slots, "txMaps", "ac1Maps") {
                let p = |n: &str, d: f32| prop(m, n).unwrap_or(d).max(0.0);
                colors.insert("ac1Spec".into(), vec![p("ksSpecular", 0.0), p("ksSpecularEXP", 10.0), p("fresnelMaxLevel", 0.0), p("fresnelC", 0.0)]);
            }
            else if blend_mode == 0.0 && has_alb {
                // the diffuse map's alpha masks the specular (track.rs, once
                // the map is read)
                let p = |n: &str, d: f32| prop(m, n).unwrap_or(d).max(0.0);
                // (a road's "fresnel" is its sheen at a low angle, no mirror)
                let mirror = if multilayer { 0.0 } else { p("fresnelMaxLevel", 0.0) };
                colors.insert("ac1Gloss".into(), vec![p("ksSpecular", 0.0), p("ksSpecularEXP", 10.0), mirror]);
            }
            if multilayer && bind(&mut slots, "txMask", "SplatMap") {
                // the three colour layers by the mask; the base map re-tints
                // them (track.wgsl's Detail): out = layers x M x base
                let magic = prop(m, "magicMult").unwrap_or(1.0).clamp(0.1, 4.0);
                for (ch, layer, mult) in [("txDetailR", "Red", "multR"), ("txDetailG", "Green", "multG"), ("txDetailB", "Blue", "multB")] {
                    if bind(&mut slots, ch, &format!("{layer}_BaseColorMap")) {
                        // the layers are projected from above in world
                        // space, multX tiles a metre (the _objsp variant, in
                        // model space with multX 0: a 4 m tile stands in);
                        // evoview's triplanar = that from above, and walls
                        // get their own side projection
                        let k = prop(m, mult).unwrap_or(0.0);
                        params.insert(format!("{layer}_Enable"), 1.0);
                        params.insert(format!("{layer}_Roughness"), pb.rough);
                        params.insert(format!("{layer}_Triplanar"), 1.0);
                        let k = if k > 0.0 { k } else { 0.25 };
                        colors.insert(format!("{layer}_TriplanarScale"), vec![k, k]);
                    }
                }
                params.insert("Splatmap_DisableRestrictBlendToTwoLayers".into(), 1.0);
                // AC1: base x (the layers by the mask) x magicMult, in
                // gamma space: the same product in linear, its plain factors
                // to the power 2.2
                params.insert("Detail_Enable".into(), 1.0);
                let over = match target {
                    For::Track { level: usual } => (track_strength(level(m), usual) / pb.tint).clamp(1.0, 4.0),
                    For::Car => 1.0,
                };
                params.insert("Detail_BaseColorMultiplier".into(), magic.powf(2.2) * over);
                // x the mask's mean r + g + b, and a for the fourth layer
                // (track.rs, once the maps are read)
                params.insert("ac1MaskSum".into(), 1.0);
                bind(&mut slots, "txDetailA", "ac1DetailA");
            } else if prop(m, "useDetail").unwrap_or(0.0) > 0.5 || sh.contains("nmdetail") {
                // a detail map multiplied over the base (AC1: where the base
                // map's alpha is low): the Red layer alone at the detail
                // scale, x the base. track.rs drops it again when the base
                // map has no alpha (ac1DetailMasked: AC1 shows no detail there)
                let k = prop(m, "detailUVMultiplier").unwrap_or(0.0);
                if k > 0.0 && bind(&mut slots, "txDetail", "Red_BaseColorMap") {
                    params.insert("Red_Enable".into(), 1.0);
                    params.insert("Red_Roughness".into(), pb.rough);
                    colors.insert("Red_UVscale".into(), vec![k, k]);
                    params.insert("Splatmap_UseConstant".into(), 1.0);
                    colors.insert("Splatmap_Constant".into(), vec![1.0, 0.0, 0.0]);
                    params.insert("Detail_Enable".into(), 1.0);
                    params.insert("Detail_BaseColorMultiplier".into(), 1.0);
                    params.insert("ac1DetailMasked".into(), 1.0);
                }
            }
            if glass {
                colors.insert("Base_Basecolor".into(), vec![pb.tint, pb.tint, pb.tint, 0.35]);
            }
        }
    }
    // AC1's own depth mode 1 (no depth write: decals laid on a surface)
    // needs nothing here: blended materials do not write depth anyway.
    let name = m.name.display().into_owned();
    params.insert("ac1".into(), 1.0);
    MaterialEntry {
        file: format!("{name}.material"),
        path: path.to_lowercase(),
        shader: Some(shader),
        slots,
        params,
        colors,
    }
}

/// The most a glow comes to: AC1's lamp heads go to 250, a shop window 3.
/// ⚠ By eye: heads burn out and bloom, windows stay below them.
const GLOW_MAX: f32 = 6.0;

/// A track material that gives light of its own: txDiffuse x the glow
/// (track.rs reads ac1Glow; track.wgsl mat.emissive).
pub fn glow(e: &mut MaterialEntry, g: &super::csp::Glow) {
    let top = g.rgb.iter().fold(0.0f32, |a, b| a.max(*b));
    if top <= 0.0 {
        return;
    }
    // the shader multiplies the tinted albedo: ksDiffuse is not in AC1's
    // emissive term
    let tint = e.colors.get("Base_Basecolor").map_or(1.0, |c| c[0].max(0.05));
    let k = 1.0 / (1.0 + top / GLOW_MAX) / tint;
    e.colors.insert("ac1Glow".into(), vec![g.rgb[0] * k, g.rgb[1] * k, g.rgb[2] * k, if g.day { 2.0 } else { 1.0 }]);
}

/// The glow a kn5 gives a material itself (ksEmissive), day and night.
/// Kunos also tints with it, 0.02 to 0.2 of one channel on asphalt and grass:
/// not a light.
pub fn own_glow(m: &Material) -> Option<super::csp::Glow> {
    let rgb = m.property("ksEmissive")?.value3;
    rgb.iter().all(|v| v.is_finite() && *v >= 0.0).then_some(())?;
    rgb.iter().any(|v| *v >= 0.5).then_some(super::csp::Glow { rgb, day: true })
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyac_content::kn5::{Name, ShaderProperty, TextureMapping};

    fn mat(shader: &str, props: &[(&str, f32)], tex: &[(&str, &str)], blend: u8, at: bool) -> Material {
        Material {
            name: Name::from("EXT_Test"),
            shader: Name::from(shader),
            alpha_blend_mode: blend,
            alpha_tested: at,
            depth_mode: 0,
            properties: props.iter().map(|(n, v)| ShaderProperty { name: Name::from(*n), value: *v, value2: [0.0; 2], value3: [0.0; 3], value4: [0.0; 4] }).collect(),
            textures: tex.iter().enumerate().map(|(i, (s, t))| TextureMapping { name: Name::from(*s), slot: i as i32, texture: Name::from(*t) }).collect(),
        }
    }

    #[test]
    fn paint_is_coated_and_glossy() {
        let m = mat("ksPerPixelMultiMap_damage_dirt", &[("ksAmbient", 0.45), ("ksDiffuse", 0.5), ("ksSpecular", 1.0),
            ("ksSpecularEXP", 50.0), ("fresnelC", 0.07), ("fresnelMaxLevel", 0.6), ("isAdditive", 2.0)], &[], 0, false);
        let p = pbr(&m);
        assert_eq!(p.tint, 1.0);
        assert!(p.coat > 0.5 && p.metal == 0.0);
        assert!(p.rough <= 0.35);
        assert!((p.reflectance - (0.07f32 / 0.16).sqrt()).abs() < 1e-4);
    }

    #[test]
    fn chrome_is_metal_rubber_is_rough() {
        let chrome = pbr(&mat("ksPerPixelMultiMap", &[("ksAmbient", 0.4), ("ksDiffuse", 0.2), ("ksSpecular", 0.2),
            ("ksSpecularEXP", 100.0), ("fresnelC", 0.3), ("fresnelMaxLevel", 0.7), ("isAdditive", 1.0)], &[], 0, false));
        assert_eq!(chrome.metal, 1.0);
        assert!(chrome.tint >= 0.75);
        let rubber = pbr(&mat("ksPerPixelMultiMap", &[("ksAmbient", 0.15), ("ksDiffuse", 0.05), ("ksSpecular", 0.1),
            ("ksSpecularEXP", 10.0)], &[], 0, false));
        assert!(rubber.rough > 0.7 && rubber.metal == 0.0 && rubber.coat == 0.0);
        assert!(rubber.tint < 0.35);
    }

    #[test]
    fn a_track_material_next_to_its_neighbours() {
        assert!((level(&mat("ksPerPixelAT", &[("ksAmbient", 0.4), ("ksDiffuse", 0.2)], &[], 0, true)) - 0.257).abs() < 1e-3);
        assert_eq!(usual_level([0.16, 0.6, 0.17, 0.0, 0.11].into_iter()), 0.17);
        assert_eq!(usual_level(std::iter::empty()), 0.4);
        // the usual one, a darker one darker than its share
        assert!((track_tint(0.17, 0.17) - 0.75).abs() < 1e-4);
        assert!((track_tint(0.11, 0.17) / 0.75 - (0.11f32 / 0.17).powf(2.2)).abs() < 1e-4);
        assert_eq!(track_tint(0.8, 0.1), 8.0);
        // Spa's verge and the tufts on it, as AC1 lights them (gamma space)
        let (ground, tuft) = (0.262f32.powf(2.2) * track_strength(0.4, 0.3), 0.551f32.powf(2.2) * track_strength(0.19, 0.3));
        assert!((ground / tuft - 1.0).abs() < 0.05, "{ground} {tuft}");
    }

    #[test]
    fn slots_and_blend_modes() {
        let mut names: Vec<String> = Vec::new();
        let mut tex = |n: &str| {
            names.push(n.to_string());
            Some(names.len() - 1)
        };
        let mut glass = mat("ksPerPixelReflection", &[("ksDiffuse", 0.1)], &[("txDiffuse", "EXT_Glass.dds")], 1, false);
        glass.name = Name::from("EXT_Glass");
        let g = map(&glass, "ac1/x/EXT_Glass", &mut tex, For::Car);
        assert_eq!(g.shader.as_deref(), Some("VehicleGlass"));
        assert_eq!(g.params["HasBaseColorMap"], 1.0);
        assert_eq!(g.params["blendMode"], 1.0);
        assert!(g.slots.contains_key("txDiffuse"));
        assert_eq!(g.path, "ac1/x/ext_glass");

        let seam = mat("ksPerPixelAT", &[("ksAlphaRef", 0.3)], &[("txDiffuse", "Stitches.png")], 0, true);
        let s = map(&seam, "p", &mut tex, For::Car);
        assert_eq!(s.params["blendMode"], 2.0);
        assert_eq!(s.params["a2cCutoff"], 0.3);

        let ml = mat("ksMultilayer_fresnel_nm", &[("multR", 0.8), ("multG", 0.5), ("multB", 0.0), ("magicMult", 1.0)],
            &[("txDiffuse", "a"), ("txMask", "m"), ("txDetailR", "r"), ("txDetailG", "g"), ("txDetailB", "b"), ("txNormal", "n")], 0, false);
        let t = map(&ml, "p", &mut tex, For::Track { level: 0.4 });
        assert_eq!(t.shader.as_deref(), Some("UberBiplanarMaterial"));
        for k in ["Base_BaseColorMap", "Base_NormalMap", "SplatMap", "Red_BaseColorMap", "Green_BaseColorMap", "Blue_BaseColorMap"] {
            assert!(t.slots.contains_key(k), "{k}");
        }
        assert_eq!(t.colors["Red_TriplanarScale"], vec![0.8, 0.8]);
        assert_eq!(t.params["Red_Triplanar"], 1.0);
        assert_eq!(t.colors["Blue_TriplanarScale"], vec![0.25, 0.25]);
        assert_eq!(t.params["Detail_Enable"], 1.0);

        let tree = mat("ksTree", &[("ksAlphaRef", 0.5)], &[("txDiffuse", "trees.dds")], 0, true);
        let tr = map(&tree, "p", &mut tex, For::Track { level: 0.4 });
        assert_eq!(tr.shader.as_deref(), Some("Subsurface"));
        assert_eq!(tr.params["blendMode"], 2.0);
        assert_eq!(tr.colors["ac1Tone"], tone(&tree).to_vec());
    }

    #[test]
    fn light_by_ac1s_tone() {
        // what track.wgsl makes of a texture at a level
        let light = |k: f32, tex: f32, usual: f32| {
            let [pivot, power, ..] = tone(&mat("ksPerPixel", &[], &[], 0, false));
            pivot * (tex.powf(2.2) * track_strength(k, usual) / pivot).powf(power)
        };
        // the road at the track's usual level: as it was
        let road = light(0.17, ROAD_TEXTURE, 0.17);
        assert!((road - EXPOSED * 2.5 * ROAD_TEXTURE.powf(2.2)).abs() < 1e-5);
        assert!((road - light(0.4, ROAD_TEXTURE, 0.4)).abs() < 1e-5);
        // as much ambient as diffuse: neither gets more than its share
        let [.., sun, sky] = tone(&mat("ksPerPixel", &[("ksAmbient", 0.2), ("ksDiffuse", 0.2)], &[], 0, false));
        assert!((sun - 1.0).abs() < 1e-5 && (sky - 1.0).abs() < 1e-5);
        let [.., sun, sky] = tone(&mat("ksPerPixelAT", &[("ksAmbient", 0.75), ("ksDiffuse", 0.25)], &[], 0, true));
        assert!(sun < 0.6 && sky > 2.0, "{sun} {sky}");
        // half the number, texture or level: half the number to the 1.25
        assert!((light(0.17, ROAD_TEXTURE * 0.5, 0.17) / road - 0.5f32.powf(TONE)).abs() < 1e-4);
        assert!((light(0.085, ROAD_TEXTURE, 0.17) / road - 0.5f32.powf(TONE)).abs() < 1e-4);
    }
}
