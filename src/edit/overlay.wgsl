// The editor's lines, areas and handles over the finished picture
// (gpu.rs Overlay): what lies behind something is drawn fainter.

struct U {
    vp: mat4x4<f32>,
    // the picture's size; the near plane's distance; 1 with a depth to test
    size: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: U;
@group(0) @binding(1) var depth: texture_depth_2d;

struct Out {
    @builtin(position) pos: vec4<f32>,
    @location(0) col: vec4<f32>,
    // x how much shows through what is before it, y across the line in
    // pixels, z half its width, w the distance
    @location(1) k: vec4<f32>,
};

@vertex
fn vs_line(@builtin(vertex_index) i: u32, @location(0) a: vec3<f32>, @location(1) b: vec3<f32>,
           @location(2) col: vec4<f32>, @location(3) k: vec2<f32>) -> Out {
    var p = u.vp * vec4<f32>(a, 1.0);
    var q = u.vp * vec4<f32>(b, 1.0);
    let n = u.size.z * 1.01;
    // cut where it passes behind the eye
    let pw = p.w;
    let qw = q.w;
    if (pw < n) { p = mix(p, q, clamp((n - pw) / (qw - pw), 0.0, 1.0)); }
    if (qw < n) { q = mix(q, p, clamp((n - qw) / (pw - qw), 0.0, 1.0)); }
    var o: Out;
    if (pw < n && qw < n) {
        o.pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return o;
    }
    let d = (q.xy / q.w - p.xy / p.w) * u.size.xy;
    let l = max(length(d), 1e-4);
    let side = vec2<f32>(-d.y, d.x) / l;
    let half = k.x * 0.5;
    var ends = array<vec2<f32>, 6>(vec2<f32>(0.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(0.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(0.0, 1.0));
    let e = ends[i % 6u];
    var c = select(p, q, e.x > 0.5);
    let w = half + 1.0;
    c = vec4<f32>(c.xy + side * e.y * w * 2.0 / u.size.xy * c.w, c.zw);
    o.pos = c;
    o.col = col;
    o.k = vec4<f32>(k.y, e.y * w * c.w, half, c.w);
    return o;
}

@vertex
fn vs_fill(@location(0) a: vec3<f32>, @location(1) col: vec4<f32>, @location(2) k: vec2<f32>) -> Out {
    var o: Out;
    o.pos = u.vp * vec4<f32>(a, 1.0);
    o.col = col;
    o.k = vec4<f32>(k.y, 0.0, 1.0e4, o.pos.w);
    return o;
}

@fragment
fn fs(i: Out) -> @location(0) vec4<f32> {
    // (across: carried times the distance, so it is even on the screen)
    var a = i.col.a * clamp(i.k.z + 0.5 - abs(i.k.y / i.k.w), 0.0, 1.0);
    if (u.size.w > 0.5) {
        let s = vec2<f32>(textureDimensions(depth));
        let z = textureLoad(depth, vec2<i32>(i.pos.xy / u.size.xy * s), 0);
        let there = u.size.z / max(1.0 - z, 1e-7);
        let behind = smoothstep(there * 1.002 + 0.04, there * 1.006 + 0.25, i.k.w);
        a = a * mix(1.0, i.k.x, behind);
    }
    if (a < 0.004) { discard; }
    return vec4<f32>(i.col.rgb, a);
}
