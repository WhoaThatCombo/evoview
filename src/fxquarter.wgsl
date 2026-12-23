// The quarter-resolution step of the soft particles (fxgpu.rs
// draw_particles_half): the depth its cards fade against, and its picture put
// into the half-resolution one, edges kept.
@group(0) @binding(0) var t_full: texture_depth_2d;
@group(0) @binding(1) var t_quarter: texture_depth_2d;
@group(0) @binding(2) var t_cards: texture_2d<f32>;

@vertex
fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return vec4<f32>(f32((i << 1u) & 2u) * 2.0 - 1.0, 1.0 - f32(i & 2u) * 2.0, 0.0, 1.0);
}

/// One depth for a 4 x 4 block: the nearest of four in it and the farthest
/// by turns, so both sides of an edge have a texel close by.
@fragment
fn fs_quarter_depth(@builtin(position) pos: vec4<f32>) -> @builtin(frag_depth) f32 {
    let q = vec2<i32>(pos.xy);
    let m = vec2<i32>(textureDimensions(t_full)) - vec2<i32>(1);
    let p = q * 4;
    let a = textureLoad(t_full, min(p, m), 0);
    let b = textureLoad(t_full, min(p + vec2<i32>(3, 0), m), 0);
    let c = textureLoad(t_full, min(p + vec2<i32>(0, 3), m), 0);
    let d = textureLoad(t_full, min(p + vec2<i32>(3, 3), m), 0);
    let near = min(min(a, b), min(c, d));
    let far = max(max(a, b), max(c, d));
    return select(near, far, ((q.x + q.y) & 1) == 1);
}

/// Distance for a depth (infinite far: 1 - near / w), in near planes.
fn dist(d: f32) -> f32 {
    return 1.0 / max(1.0 - d, 1e-6);
}

/// The cards for one full-size pixel: the four texels round it, those as far
/// away as it is.
fn cards_at(px: vec2<i32>, m: vec2<i32>, qm: vec2<i32>) -> vec4<f32> {
    let w = dist(textureLoad(t_full, min(px, m), 0));
    let u = (vec2<f32>(px) + 0.5) * 0.25 - 0.5;
    let i = vec2<i32>(floor(u));
    let f = u - floor(u);
    var sum = vec4<f32>(0.0);
    var ws = 0.0;
    for (var k = 0; k < 4; k = k + 1) {
        let o = vec2<i32>(k & 1, k >> 1u);
        let q = clamp(i + o, vec2<i32>(0), qm);
        let b = mix(1.0 - f.x, f.x, f32(o.x)) * mix(1.0 - f.y, f.y, f32(o.y));
        let dw = dist(textureLoad(t_quarter, q, 0));
        // (a tenth of the distance apart: half as much)
        let e = abs(dw - w) / min(dw, w) * 10.0;
        let k2 = (b + 0.01) / (1.0 + e * e);
        sum += textureLoad(t_cards, q, 0) * k2;
        ws += k2;
    }
    return sum / max(ws, 1e-9);
}

@fragment
fn fs_quarter_comp(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let m = vec2<i32>(textureDimensions(t_full)) - vec2<i32>(1);
    let qm = vec2<i32>(textureDimensions(t_quarter)) - vec2<i32>(1);
    let p = vec2<i32>(pos.xy) * 2;
    return 0.5 * (cards_at(p, m, qm) + cards_at(p + vec2<i32>(1, 1), m, qm));
}
