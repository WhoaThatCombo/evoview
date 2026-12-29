// The game's air near the ground (skyfog.rs), for track.wgsl and taa.wgsl.
// The tokens are replaced per shader: SKF0..SKF12 the rows of skyfog::rows.

/// The height a ray has in a layer that is whole up to `top - deep` and gone
/// at `top`: its integral from far below up to `y`.
fn fog_under(y: f32, top: f32, deep: f32) -> f32 {
    let t = clamp(top - y, 0.0, deep);
    return min(y - (top - deep), 0.0) + 0.5 * deep - 0.5 * t * t / deep;
}

/// That layer's mean strength between heights `a` and `b`.
fn fog_layer(a: f32, b: f32, top: f32, deep: f32) -> f32 {
    if (abs(b - a) < 0.02) {
        return clamp((top - a) / deep, 0.0, 1.0);
    }
    return (fog_under(b, top, deep) - fog_under(a, top, deep)) / (b - a);
}

/// How far the air reaches where nothing is behind it.
const SKY_FAR: f32 = 15000.0;

/// (light, how much of what is behind comes through) of the air along `d`
/// from `e`, `dist` metres of it, the haze only as far as `hazy`. `sky`: what
/// is behind is the sky, which has the open air's own light in it already.
fn game_fog(e: vec3<f32>, d: vec3<f32>, dist: f32, hazy: f32, sky: bool) -> vec4<f32> {
    // the haze begins some way off; nearer there is only a trace of it
    let far = SKF0.y / max(length(d.xz), 1e-3);
    let near = min(dist, far);
    let y1 = e.y + d.y * dist;
    var od = SKF1.w * near + SKF1.x * dist * fog_layer(e.y, y1, SKF1.y, 50.0);
    if (hazy > far) {
        od += SKF0.x * (hazy - far) * fog_layer(e.y + d.y * far, e.y + d.y * hazy, SKF0.z, max(SKF0.w, 1.0));
    }
    let t = exp(-od);
    // the open sky's light, once scattered: what falls on a surface facing
    // along the ray, up and down exchanged (the game asks its harmonics, which
    // have x and z the other way round, for the way back to the eye)
    let s = max(SKF2.rgb * 0.886227 + (SKF3.rgb * d.y + SKF4.rgb * d.z - SKF5.rgb * d.x) * 1.0233
              - SKF8.rgb * (d.x * d.y) - SKF9.rgb * (d.y * d.z) + SKF10.rgb * (3.0 * d.z * d.z - 1.0)
              + SKF11.rgb * (d.z * d.x) + SKF12.rgb * (d.x * d.x - d.y * d.y), vec3<f32>(0.0)) / 3.14159265;
    let c = dot(d, vec3<f32>(SKF3.w, SKF4.w, SKF5.w));
    let ph = 0.99 * 0.0795775 * (0.48 * pow(1.01 + 0.13333 * c, -1.5) + 0.2 * pow(1.01 + 0.2 * c, -1.5));
    let l = mix(vec3<f32>(dot(s, vec3<f32>(0.2126, 0.7152, 0.0722))), s, 0.9) * (ph * SKF2.w);
    if (sky) {
        return vec4<f32>(l * (1.0 - t), t);
    }
    // the open air between here and there (05199eb0's near half, as the sky's
    // own march: track.wgsl atmosphere): nothing on a clear day's track, most
    // of what is far off on a dull one. Never more than 0.1 of light, as there
    let km = max(dist - SKF1.z, 0.0) * 0.001;
    let up = SKF2.rgb * 0.282095;
    let to = (SKF4.rgb * d.z - SKF3.rgb * d.y - SKF5.rgb * d.x) * 0.488603;
    let amb = max(up + to, vec3<f32>(0.0)) * 0.7 + max(up - to, vec3<f32>(0.0)) * 0.3;
    let x = sqrt(acos(clamp(c, -1.0, 1.0)) / 3.14159265);
    let pm = exp(((((((448.735 * x - 1857.414) * x + 2968.6325) * x - 2274.1432) * x + 843.8686) * x
                - 133.9555) * x - 1.8837) * x + 4.4072);
    let pr = ((c * 0.8 + 0.5) * c + 1.2) * 0.785398;
    let src = 0.003996 * SKF6.w * (pm * SKF6.rgb + amb) + SKF7.rgb * pr * (SKF6.rgb + amb);
    let ext = SKF7.rgb + 0.0037 * SKF6.w;
    let air = min(src / ext * (vec3<f32>(1.0) - exp(-ext * km)), vec3<f32>(0.1 * SKF7.w));
    let ta = exp(-dot(ext, vec3<f32>(0.2126, 0.7152, 0.0722)) * km);
    return vec4<f32>(l * (1.0 - t) + air * t, t * ta);
}
