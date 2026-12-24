//! What the game's AI driver has to know of a car before it drives it
//! (`.aicardata`, aidrv.rs), for an AC1 car: how hard it corners and brakes at
//! each speed. AC1's data has no such figures (its AI learns them), and
//! evoview's opponents took every AC1 car for one of 1.2 g: an F1 car crept
//! round, an AE86 ran wide. So the car is driven on a pad as it loads
//! (sweep::holds, well under a second), its own tyres, wings and suspension.

use crate::aidrv::CarAi;

const G: f32 = 9.81;

/// ⚠ OURS: how much of the straight-line stop from 100 the AI plans on. It
/// brakes into the corner, where a light front has less: on 0.9 the small
/// Lotuses, the M3 E30 and the F1 GTR ran wide of Monza's first chicane. Less
/// costs the others nothing (0.5 km/h over a lap), and Kunos' own cars plan on
/// 0.78 .. 0.87 of their tyres. EVOVIEW_AC1_AI_BRAKE overrides.
fn brake_of() -> f32 {
    crate::envc::var("EVOVIEW_AC1_AI_BRAKE").ok().and_then(|v| v.parse().ok()).unwrap_or(0.72)
}

/// `mass` kg, `brakes`: the wheels' brake torque together over their radius,
/// N; `k`: the still aero (front and rear downforce, drag per (m/s)^2);
/// `held`: sweep::holds - g in a turn near 80 and near 160 km/h, and g on the
/// brakes from 100.
fn hints(mass: f32, brakes: f32, k: [f32; 3], held: [f32; 3]) -> CarAi {
    // ⚠ OURS: the AI plans on a little less than the car holds
    let (lo, hi, brake) = (0.97 * held[0], 0.97 * held[1], brake_of() * held[2]);
    let (v0, v1) = (80.0 / 3.6f32, 160.0 / 3.6f32);
    // downforce goes with v^2: the line through both, flat past 300 km/h
    let lat = |v: f32| (lo + (hi - lo) * (v.min(300.0 / 3.6).powi(2) - v0 * v0).max(0.0) / (v1 * v1 - v0 * v0)).max(0.3);
    // braking: the downforce over the weight more, as far as the brakes go, and the drag
    let w = mass * G;
    let down = |v: f32| 1.0 + 0.85 * (k[0] + k[1]) * v * v / w;
    let torque = brakes / w;
    let slow = |v: f32| ((brake * down(v) / down(100.0 / 3.6 * 0.6)).min(torque.max(brake)) + k[2] * v * v / w).max(0.2);
    // aidrv.rs takes 0.89 of a lateral curve, and 0.9 x 0.7 of a braking one
    let curve = |f: &dyn Fn(f32) -> f32, of: f32| (0..=11).map(|i| i as f32 * 10.0).map(|v| (v, f(v) * G / of)).collect::<Vec<_>>();
    // degrees of slip a g: the game's road tyres, its slicks
    let (front_slip, rear_slip) = if lo <= 1.3 { (3.88, 2.50) } else { (1.92, 1.315) };
    CarAi { lat_lo: lo, lat_hi: lat(100.0), brake_g: brake / 1.05, front_slip, rear_slip, guessed: true, lat_curve: curve(&lat, 0.89), brake_curve: curve(&slow, 0.63), ..CarAi::fallback() }
}

/// The same for a car whose script steers its wheels (a T-180). Its corners
/// are not this file's pad's: see aislide.rs.
fn hints_sliding(loose: bool) -> CarAi {
    let k = crate::aislide::planned(loose);
    let of = |i: usize, by: f32| crate::aislide::HELD.iter().map(|h| (h[0] / 3.6, h[i] * by * G)).collect::<Vec<_>>();
    let mut lat = of(3, k.0 / 0.89);
    // (slow ones less: from one hairpin of a chicane into the next the nose
    // has 60 degrees to go round)
    lat[0].1 *= k.2 / k.0;
    lat[1].1 *= k.2 / k.0;
    // (aidrv.rs takes 0.89 of a lateral curve, and 0.9 x 0.7 of a braking one)
    CarAi { lat_lo: 2.0 * k.0, lat_hi: 5.0 * k.0, brake_g: 2.5 * k.1, front_slip: 1.92, rear_slip: 1.315, loose, slides: true, lat_curve: lat, brake_curve: of(4, k.1 / 0.63), ..CarAi::fallback() }
}

/// What one of the game's own cars holds here, for the AI to plan on no more:
/// the SF-25's .aicardata brakes at 6 to 8 g, the G 63's corners at 1.09.
/// `grip`: what its tyres get more in a corner (aidrv::ai_grip).
pub fn measured(pkg: &std::path::Path, car: &str, grip: f32) -> Option<CarAi> {
    let (mut held, mass, brakes, aero) = super::sweep::holds_evo(pkg, car)?;
    held[0] *= grip;
    held[1] *= grip;
    Some(hints(mass, brakes, aero, held))
}

pub fn load(pkg: &std::path::Path, car: &str) -> Option<CarAi> {
    let (p, a, _) = super::cardata::load(pkg, car).ok()?;
    if p.script.as_ref().is_some_and(|s| s.rods.is_some()) {
        let loose = super::sweep::goes_round(&p, &a, car).unwrap_or(true);
        println!("ai: {car}: steered by its script, driven as the T-180s go{}", if loose { ", carefully: it goes round" } else { "" });
        return Some(hints_sliding(loose));
    }
    let (held, slip, more) = super::sweep::holds(&p, &a, car)?;
    let mut c = hints(p.mass, 2.0 * p.brakes.total / p.tyre_radius.unwrap_or(0.31).max(0.1), a.0, held);
    // the steering reckons with the tyres' slip a g: told more than the car has, it
    // steers past the answer and back (the NSX-R again at 60 frames a second). ⚠ No
    // more than 0.85 and 0.75 of what the pad shows, as the game's own slicks have
    if slip[0] > 0.0 {
        c.front_slip = c.front_slip.min(0.85 * slip[0]);
        c.rear_slip = c.rear_slip.min(0.75 * slip[1].max(0.1));
    }
    // the help for its tyres is no help to a car it only shakes: an NSX-R on
    // dampers of 9000 bounces off its front tyres over 1.15 g. One that has not
    // half of it on the pad gets none
    c.ultra = if more > 0.5 * (1.0 + crate::aidrv::AI_GRIP) { crate::aidrv::AI_GRIP } else { 1.001 };
    println!("ai: {car}: corners at {:.2} g, {:.2} at 200 km/h; brakes at {:.2} g; slips {:.2} / {:.2} deg a g, taken as {:.2} / {:.2}; {:.2} of its g with the AI's tyres", c.lat_g(20.0), c.lat_g(55.6), brake_of() * held[2], slip[0], slip[1], c.front_slip, c.rear_slip, more);
    Some(c)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn faster_with_downforce() {
        // a car that holds 1.5 g at 80 and 2.1 at 160, 5 kN of downforce at 200
        let c = hints(1000.0, 20_000.0, [0.8, 0.8, 0.8], [1.5, 2.1, 1.4]);
        assert!((c.lat_g(10.0) - 1.455).abs() < 0.01 && (c.lat_g(160.0 / 3.6) - 2.037).abs() < 0.03, "{} {}", c.lat_g(10.0), c.lat_g(160.0 / 3.6));
        // no more than the line gives at 300, and more brakes with speed
        assert_eq!(c.lat_curve[9].1, c.lat_curve[11].1);
        assert!(c.brake_curve[6].1 > 1.3 * c.brake_curve[1].1);
    }
}
