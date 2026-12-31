// The editor's shapes (gpu.rs), added to track.wgsl when a map is edited:
// ground tiles, roads and things under the same light as the track.

struct EditIn {
    @location(0) p: vec3<f32>,
    @location(1) n: vec4<f32>,
    // rgb linear albedo, a the material's number / 255 (mesh.rs mat)
    @location(2) c: vec4<f32>,
    @location(3) uv: vec2<f32>,
    @location(4) prm: vec2<f32>,
    // the first three rows of the model matrix
    @location(5) r0: vec4<f32>,
    @location(6) r1: vec4<f32>,
    @location(7) r2: vec4<f32>,
    @location(8) tint: vec4<f32>,
};

@vertex
fn vs_edit(in: EditIn) -> VsOut {
    let p = vec4<f32>(in.p, 1.0);
    var out: VsOut;
    out.world = vec3<f32>(dot(in.r0, p), dot(in.r1, p), dot(in.r2, p));
    out.clip = frame.view_proj * vec4<f32>(out.world, 1.0);
    let n = in.n.xyz;
    out.normal = normalize(vec3<f32>(dot(in.r0.xyz, n), dot(in.r1.xyz, n), dot(in.r2.xyz, n)) + vec3<f32>(0.0, 1e-5, 0.0));
    out.uv = in.uv;
    out.uv1 = in.prm;
    out.tangent = vec4<f32>(-1.0, 0.0, 0.0, 1.0);
    out.color = in.c;
    out.inst = vec4<f32>(0.0, 0.0, 1.0, 0.0);
    out.tint = in.tint;
    out.lamps = vec4<f32>(0.0);
    return out;
}

/// The built map is shown (src/edit/look.rs): the last words of lamp_index
/// are its mask's.
fn ed_words() -> u32 {
    return arrayLength(&lamp_index) - ED_WORDSu;
}
fn ed_look_on() -> bool {
    return lamp_index[ed_words()] != 0u;
}

/// ... and here the map is another one since.
fn ed_fresh(xz: vec2<f32>) -> bool {
    let w = ed_words();
    let q = floor((xz - vec2<f32>(bitcast<f32>(lamp_index[w + 1u]), bitcast<f32>(lamp_index[w + 2u]))) * bitcast<f32>(lamp_index[w + 3u]));
    if (any(q < vec2<f32>(0.0)) || any(q >= vec2<f32>(ED_SIDE.0))) {
        return false;
    }
    let i = u32(q.x);
    return ((lamp_index[w + 4u + (u32(q.y) * ED_SIDEu + i) / 32u] >> (i % 32u)) & 1u) != 0u;
}

/// ... or a few metres from such a place: the two grounds are not made of the
/// same triangles, and side by side the sky showed between them.
fn ed_beside(xz: vec2<f32>) -> bool {
    let r = 6.0;
    for (var j = -1.0; j < 1.5; j += 1.0) {
        for (var i = -1.0; i < 1.5; i += 1.0) {
            if (ed_fresh(xz + vec2<f32>(i, j) * r)) { return true; }
        }
    }
    return false;
}

/// The editor's own ground and roads (their tint says so) only there.
fn ed_hidden(in: VsOut) -> bool {
    return in.tint.r < -0.5 && ed_look_on() && !ed_beside(in.world.xz);
}

/// Noise as ed_noise, and what it is on the whole where it is finer than a pixel.
fn ed_part(p: vec2<f32>, size: f32, foot: f32, add: f32, lo: f32, hi: f32, mean: f32) -> f32 {
    return mix(mean, smoothstep(lo, hi, ed_noise(p, size, foot) * 1.6 + add), clamp(1.6 - 2.0 * foot / size, 0.0, 1.0));
}

/// A meadow of the colour `c`, as the builder paints it (its terrain.rs
/// `colour`): dark tufts, dry stalks and thin places among them.
fn ed_meadow(c: vec3<f32>, xz: vec2<f32>, foot: f32) -> vec3<f32> {
    let big = ed_noise(xz, 190.0, foot);
    let mid = ed_noise(xz + vec2<f32>(37.0, 11.0), 23.0, foot);
    let t = 1.0 + 0.16 * big + 0.12 * mid;
    let tuft = ed_part(xz, 1.7, foot, 0.5 * ed_noise(xz, 6.5, foot), -0.1, 0.5, 0.32);
    let dry = ed_part(xz + vec2<f32>(91.0, 7.0), 2.6, foot, 0.7 * mid + 0.5 * big, 0.12, 0.62, 0.3);
    let thin = ed_part(xz + vec2<f32>(5.0, 53.0), 1.4, foot, 0.6 * ed_noise(xz + vec2<f32>(19.0, 3.0), 9.0, foot), 0.48, 0.8, 0.08);
    var q = mix(c, vec3<f32>(0.1470, 0.1384, 0.0497), clamp(0.08 + 0.45 * big + 0.3 * mid, 0.0, 0.6));
    q = mix(q, vec3<f32>(0.0423, 0.0723, 0.0160), 0.55 * tuft);
    q = mix(q, vec3<f32>(0.2270, 0.2016, 0.0844), 0.42 * dry * (1.0 - 0.6 * tuft));
    // (and the light its many small slopes and blades send back)
    return mix(q, vec3<f32>(0.1356, 0.1046, 0.0595), 0.5 * thin) * t * vec3<f32>(1.38, 1.32, 1.26);
}

@fragment
fn fs_edit_shadow(in: VsOut) {
    if (ed_hidden(in)) { discard; }
}

/// 1 inside a stripe a..b, its edges as wide as a pixel.
fn ed_band(x: f32, a: f32, b: f32) -> f32 {
    let w = max(fwidth(x), 1e-4);
    return clamp((x - a) / w + 0.5, 0.0, 1.0) * clamp((b - x) / w + 0.5, 0.0, 1.0);
}

fn ed_hash(i: vec2<i32>) -> f32 {
    var h = bitcast<u32>(i.x) * 0x9E3779B1u ^ bitcast<u32>(i.y) * 0x85EBCA77u;
    h = (h ^ (h >> 15u)) * 0x2C1B3C6Du;
    h = (h ^ (h >> 12u)) * 0x297A2D39u;
    return f32((h ^ (h >> 15u)) >> 8u) / 16777215.0;
}

/// Value noise, 0..1, a bump a unit. (Whole numbers hashed: far from the
/// origin a sine of them came out another one from cell to cell, and the
/// ground looked shingled.)
fn ed_vnoise(p: vec2<f32>) -> f32 {
    let c = floor(p);
    let i = vec2<i32>(c);
    let f = p - c;
    let u = f * f * (3.0 - 2.0 * f);
    return mix(mix(ed_hash(i), ed_hash(i + vec2<i32>(1, 0)), u.x), mix(ed_hash(i + vec2<i32>(0, 1)), ed_hash(i + vec2<i32>(1, 1)), u.x), u.y);
}

/// Noise that goes away before it is finer than a pixel. Two layers, each
/// turned its own way, so no rows show.
fn ed_noise(p: vec2<f32>, size: f32, foot: f32) -> f32 {
    let q = p / size;
    let a = vec2<f32>(q.x * 0.8 + q.y * 0.6, q.y * 0.8 - q.x * 0.6);
    let b = vec2<f32>(q.x * 0.38 - q.y * 0.92, q.y * 0.38 + q.x * 0.92) * 1.37 + vec2<f32>(17.3, 5.1);
    return (ed_vnoise(a) + ed_vnoise(b) - 1.0) * 0.62 * clamp(1.6 - 2.0 * foot / size, 0.0, 1.0);
}

fn ed_surface(in: VsOut) -> Surface {
    var s: Surface;
    let m = i32(in.color.a * 255.0 + 0.5);
    let xz = in.world.xz;
    let foot = max(length(dpdx(xz)), length(dpdy(xz)));
    var c = in.color.rgb;
    var rough = 0.85;
    var refl = 0.4;
    var wrap = 0.0;
    var glow = 0.0;
    var spec = 1.0;
    // grass between big soft patches and single blades
    let patches = ed_noise(xz, 23.0, foot) * 0.35 + ed_noise(xz + vec2<f32>(91.0, 7.0), 5.3, foot) * 0.3;
    let blades = ed_noise(xz, 0.9, foot) * 0.35 + ed_noise(xz, 0.13, foot) * 0.6;
    let grain = ed_noise(xz, 0.035, foot) * 0.5 + ed_noise(xz, 0.4, foot) * 0.12 + ed_noise(xz, 7.0, foot) * 0.16;
    if (m == 32) {
        // the ground: colours blended from point to point, uv.x how much of
        // it is grass
        let g = in.uv.x;
        c = mix(c * (1.0 + patches * 0.35 + grain), ed_meadow(c, xz, foot) * (1.0 + blades * 0.8), g);
        wrap = 0.25 * g;
        rough = 0.95;
        spec = 0.35;
    } else if (m == 0 || m == 1 || m == 8) {
        c = ed_meadow(vec3<f32>(0.1095, 0.1441, 0.0382), xz, foot) * (1.0 + blades * 0.8);
        wrap = 0.25;
        rough = 0.95;
        spec = 0.35;
    } else if (m == 6 || m == 7 || m == 20 || m == 2 || m == 3 || m == 4) {
        // roads: uv.x metres right of the middle, uv.y along; prm.x half the
        // width, prm.y the markings and the lanes
        // (as light as the builder's pictures are on the whole)
        var base = select(vec3<f32>(0.066, 0.067, 0.069), vec3<f32>(0.071, 0.072, 0.074), i32(in.uv1.y + 0.001) == 4);
        if (m == 7) { base = vec3<f32>(0.30, 0.29, 0.27); rough = 0.8; }
        if (m == 20) {
            // cobbles
            let q = in.world.xz * vec2<f32>(7.0, 7.0);
            let e = max(ed_band(fract(q.x + floor(q.y) * 0.5), 0.0, 0.12), ed_band(fract(q.y), 0.0, 0.12)) * clamp(2.0 - foot * 14.0, 0.0, 1.0);
            base = vec3<f32>(0.17, 0.16, 0.15) * (1.0 - 0.55 * e);
        }
        if (m == 2) { base = vec3<f32>(0.19, 0.17, 0.145); rough = 0.95; }
        if (m == 3) { base = vec3<f32>(0.23, 0.235, 0.245); rough = 0.95; }
        if (m == 4) { base = vec3<f32>(0.45, 0.36, 0.23); rough = 0.95; }
        c = base * in.color.rgb * (1.0 + grain * select(1.0, 1.7, m == 3));
        let h = in.uv1.x;
        let mk = i32(in.uv1.y + 0.001);
        if (mk > 0 && h < 50.0) {
            let x = in.uv.x;
            let lanes = round(fract(in.uv1.y) * 100.0);
            let worn = 0.86 + ed_noise(xz, 0.3, foot) * 0.5;
            // darker where the wheels run
            var ln = 0.0;
            let ax = abs(x);
            if (mk == 4) {
                ln = ed_band(ax, h - 0.30, h - 0.12);
                c = c * (1.0 - 0.16 * smoothstep(h * 0.75, h * 0.2, abs(x + sin(in.uv.y * 0.011) * h * 0.4)));
            } else {
                ln = ed_band(ax, h - 0.32, h - 0.20);
                c = c * (1.0 - 0.10 * smoothstep(0.55, 0.1, abs(abs(ax - h * 0.5) - 0.75)));
            }
            if (mk == 1) {
                ln = max(ln, ed_band(x, -0.06, 0.06) * ed_band(abs(fract(in.uv.y / 9.0) - 0.5) * 9.0, -1.0, 1.7));
            } else if (mk == 2) {
                for (var i = 1.0; i < lanes; i += 1.0) {
                    let at = -h + 2.0 * h * i / lanes;
                    ln = max(ln, ed_band(x - at, -0.075, 0.075) * ed_band(abs(fract(in.uv.y / 12.0) - 0.5) * 12.0, -1.0, 2.0));
                }
            }
            c = mix(c, vec3<f32>(0.62, 0.62, 0.60), clamp(ln * worn, 0.0, 1.0));
        }
    } else if (m == 18) {
        // a kerb: red and white, 2 m each
        let k = ed_band(abs(fract(in.uv.y / 4.0) - 0.5) * 4.0, -1.0, 1.0);
        c = mix(vec3<f32>(0.62, 0.61, 0.58), vec3<f32>(0.42, 0.025, 0.02), k) * (1.0 + grain * 0.6);
        rough = 0.6;
    } else if (m == 19) {
        // paving stones
        let q = vec2<f32>(in.uv.x / 0.5, in.uv.y / 0.5);
        let e = max(ed_band(fract(q.x + 0.02), 0.0, 0.05), ed_band(fract(q.y), 0.0, 0.05)) * clamp(1.5 - foot * 5.0, 0.0, 1.0);
        c = vec3<f32>(0.33, 0.32, 0.30) * (1.0 - 0.4 * e + grain * 0.7);
    } else if (m == 17) {
        rough = 0.42;
        refl = 0.75;
    } else if (m == 23) {
        rough = 0.12;
        refl = 0.7;
    } else if (m == 21) {
        c = c * (1.0 + ed_noise(in.world.xz + in.world.yy * 0.7, 0.35, foot) * 1.1);
        wrap = 0.45;
        spec = 0.3;
    } else if (m == 22) {
        glow = 1.0;
    }
    // the colour of its kind, and what is picked or under the mouse
    let t = clamp(in.tint.a, 0.0, 1.0);
    c = mix(c, in.tint.rgb * max(dot(c, vec3<f32>(0.33)) * 1.6, 0.35), t * select(1.0, 0.0, m == 23));
    s.albedo = clamp(c, vec3<f32>(0.0), vec3<f32>(1.0));
    s.base_col = s.albedo;
    s.alpha = 1.0;
    s.n_ts = vec3<f32>(0.0, 0.0, 1.0);
    s.rough = rough;
    s.ao = 1.0;
    s.n_world = vec3<f32>(0.0);
    s.sss = vec3<f32>(0.0);
    s.base_w = 1.0;
    s.refl = refl;
    s.spec = spec;
    s.wrap = wrap;
    s.glow_t = vec4<f32>(1.0);
    s.metal = 0.0;
    if (glow > 0.0) {
        s.albedo = min(s.albedo * 3.0, vec3<f32>(1.0));
    }
    return s;
}

fn ed_shade(in: VsOut, front: bool) -> vec4<f32> {
    var ng = normalize(in.normal);
    // (both sides: a sheet is lit from the side it is seen from)
    if (!front) {
        ng = -ng;
    }
    return lit(in, true, ng, ed_surface(in));
}

/// What is picked, over the same thing as it was built.
@fragment
fn fs_edit_hot(in: VsOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    return vec4<f32>(ed_shade(in, front).rgb, clamp(in.tint.a, 0.0, 0.6));
}

@fragment
fn fs_edit(in: VsOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    if (ed_hidden(in)) { discard; }
    return ed_shade(in, front);
}

@fragment
fn fs_edit_ssr(in: VsOut, @builtin(front_facing) front: bool) -> SsrOut {
    if (ed_hidden(in)) { discard; }
    let c = ed_shade(in, front);
    return SsrOut(c, g_env, g_geo);
}
