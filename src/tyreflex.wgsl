// The game's tyre flex (its VehicleTyre vertex shader, exe blob 0x03451970;
// tyreflex.rs), shared by shader.wgsl and motion.wgsl (each declares the
// `bones` storage buffer): after the bone blocks, FLEX_CORNERS corner
// matrices (col 0 centre + on, col 1 axle + V, col 2 bubble, L, u offset)
// and the 512 x 512 flex mask packed 16 texels a matrix as 0x40RRGGBB.
// Entries 0-3: the player's skinned tyres (bone index lane 3 = 4096 + its
// corner, weight 0); 4 s + corner: race slot s's unskinned tyres (lane 3 =
// 4096 + 4 s + corner, every weight 0; the instance's facing z = -1 - V,
// w = L: negative, so its rim and disc meshes, which share the instance,
// still read as no AI lamp state, as with facing z 0 before).
const FLEX_TAG: f32 = 4096.0;
const FLEX_MASK: u32 = 512u;
const FLEX_CORNERS: u32 = 256u;
const FLEX_MATS: u32 = 16640u; // 256 + 512 * 512 / 16

fn flex_texel(base: u32, x: u32, y: u32) -> vec3<f32> {
    let i = y * FLEX_MASK + x;
    let b = bitcast<u32>(bones[base + FLEX_CORNERS + i / 16u][(i / 4u) % 4u][i % 4u]);
    return vec3<f32>(f32((b >> 16u) & 255u), f32((b >> 8u) & 255u), f32(b & 255u)) / 255.0;
}

// bilinear, u wrapping and v clamped (tyreflex::sample)
fn flex_mask(base: u32, uv: vec2<f32>) -> vec3<f32> {
    let n = f32(FLEX_MASK);
    let x = fract(uv.x) * n - 0.5;
    let y = clamp(uv.y * n - 0.5, 0.0, n - 1.0);
    let x0 = floor(x);
    let y0 = floor(y);
    let f = vec2<f32>(x - x0, y - y0);
    let m = i32(FLEX_MASK);
    let xa = u32((i32(x0) % m + m) % m);
    let xb = u32((i32(x0) + 1 + m) % m);
    let ya = u32(clamp(i32(y0), 0, m - 1));
    let yb = u32(clamp(i32(y0) + 1, 0, m - 1));
    let top = mix(flex_texel(base, xa, ya), flex_texel(base, xb, ya), f.x);
    let bot = mix(flex_texel(base, xa, yb), flex_texel(base, xb, yb), f.x);
    return mix(top, bot, f.y);
}

// The game's push for a tyre point `p`, its tyre's centre `ctr` and axle
// `axr` (the mesh's +x) all in one frame whose up is +y; `v` the point's
// own uv v. The game samples at the vertex's own u (its tyre mesh does not
// spin); ours spins, so u is where the point now is about the hub
// (tyreflex::flex_point).
fn flex_push(base: u32, p: vec3<f32>, ctr: vec3<f32>, axr: vec3<f32>, v: f32, uoff: f32, vd: f32, lat: f32, bub: f32) -> vec3<f32> {
    let ax = normalize(axr);
    var up = vec3<f32>(0.0, 1.0, 0.0) - ax * ax.y;
    if (dot(up, up) < 1e-6) { return p; }
    up = normalize(up);
    let fz = cross(ax, up);
    let d = p - ctr;
    let u = atan2(dot(d, fz), dot(d, up)) / 6.28318530718 + uoff;
    let m = flex_mask(base, vec2<f32>(u, v));
    let s = clamp(vd / 10.0, 0.0, 1.0);
    let dx = m.z * lat + vd * (m.y * mix(bub, 0.1, s) + m.x * mix(1.0 - bub, -0.1, s));
    return p + ax * (dx / 100.0) + up * (m.z * vd / 100.0);
}

// where the flex data starts (none: a buffer without it)
fn flex_base() -> u32 {
    let n = arrayLength(&bones);
    if (n < 256u + FLEX_MATS) { return 0xffffffffu; }
    return n - FLEX_MATS;
}

// A skinned tyre point of the player's car (bone block 0) flexed: `p` in
// car space, `sk` its skin matrix, `v` its own uv v.
fn tyre_flex(p: vec3<f32>, tag: f32, sk: mat4x4<f32>, v: f32) -> vec3<f32> {
    let base = flex_base();
    if (base == 0xffffffffu) { return p; }
    let ci = u32(tag - FLEX_TAG + 0.5);
    if (ci > 3u) { return p; }
    let c = bones[base + ci];
    if (c[0].w < 0.5) { return p; }
    let ctr = (sk * vec4<f32>(c[0].xyz, 1.0)).xyz;
    let ax = (sk * vec4<f32>(c[1].xyz, 0.0)).xyz;
    return flex_push(base, p, ctr, ax, v, c[2].z, c[1].w, c[2].y, c[2].x);
}

// An opponent's unskinned tyre point flexed in the world: `w` its wheel
// instance's matrix, `vl` that instance's (V, L) (flex_vl).
fn tyre_flex_inst(p: vec3<f32>, tag: f32, w: mat4x4<f32>, v: f32, vl: vec2<f32>) -> vec3<f32> {
    if (vl.x == 0.0 && vl.y == 0.0) { return p; }
    let base = flex_base();
    if (base == 0xffffffffu) { return p; }
    let e = u32(tag - FLEX_TAG + 0.5);
    if (e < 4u || e >= FLEX_CORNERS) { return p; }
    let c = bones[base + e];
    if (c[0].w < 0.5) { return p; }
    let ctr = (w * vec4<f32>(c[0].xyz, 1.0)).xyz;
    let ax = (w * vec4<f32>(c[1].xyz, 0.0)).xyz;
    return flex_push(base, p, ctr, ax, v, c[2].z, vl.x, vl.y, c[2].x);
}

// an opponent's flexed tyre vertex: tagged, unskinned, not a track prop,
// its wheel instance carrying V and L
fn is_flex_inst(idx: vec4<f32>, wgt: vec4<f32>, facing: vec4<f32>) -> bool {
    return idx.w > FLEX_TAG + 3.5 && dot(wgt, vec4<f32>(1.0)) <= 0.0001 && facing.y < 0.5 && facing.z < -0.5;
}

// that instance's (V, L)
fn flex_vl(facing: vec4<f32>) -> vec2<f32> {
    return vec2<f32>(-facing.z - 1.0, facing.w);
}
