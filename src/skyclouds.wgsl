// The game's clouds: its noises, its weather map, its cloud pass, the shadow
// they cast and what they do to the sky's light. Ports of its compute shaders
// (client exe 20261211; skyclouds.rs says which is which and where the
// constants are from). All in the game's units: metres, and light with
// 1 = 20000 lux.
//
// Its cloud world is small and moves fast: an earth of 637 km under a shell
// from 10 to 27 km up, looked at from the camera's own x and z times 15.

struct Clouds {
    // xyz the camera (x and z times 15), w where the shell starts (m up)
    cam: vec4<f32>,
    // xyz toward the light, w coverage
    sun: vec4<f32>,
    // where stratus, stratocumulus and cumulus begin, are whole, end
    stratus: vec4<f32>,
    stratocumulus: vec4<f32>,
    cumulus: vec4<f32>,
    // x noise tiles across, y and z the fine noise's, w how much the clouds
    // take from the light in them
    noise: vec4<f32>,
    // x colour of the clouds' undersides, y silver lining, z its spread,
    // w powder
    look: vec4<f32>,
    // x light from the sky, y from the sun, z density, w haze in front
    light: vec4<f32>,
    // how dense the cirrus map's three layers are; w a floor
    cirrus: vec4<f32>,
    // x shell thickness, y the tops' lead in the wind (m), z size of the map
    shell: vec4<f32>,
    // xyz how far the wind has carried them (m), w 1 with a cirrus map
    wind: vec4<f32>,
    // rgb the sky's light on the clouds
    sky: vec4<f32>,
    // the ground shadow's map: xy centre (m), z across (m), w 1 / cos sun
    shadow: vec4<f32>,
    // x y first texel of the tile, z prev -> now, w texels across the map
    tile: vec4<f32>,
    // sunlight 0, 2, .. 30 km up
    lux: array<vec4<f32>, 16>,
};

const EARTH: f32 = 637100.0;
const PI: f32 = 3.14159265;

// ---------------------------------------------------------- the noises ----

@group(0) @binding(0) var out_shape: texture_storage_3d<rgba16float, write>;
@group(0) @binding(1) var out_fine: texture_storage_3d<rgba16float, write>;
@group(0) @binding(2) var out_map: texture_storage_2d<rgba16float, write>;

fn hash1(n: f32) -> f32 {
    return fract(sin(n + 1.951) * 43758.546875);
}

/// Worley noise, `f` cells to the side: 1 at a cell's point. The point sits
/// at the same share of the cell along all three axes, as in the game.
fn worley(u: vec3<f32>, f: f32) -> f32 {
    let p = u * f;
    let c = floor(p);
    var best = 1.0;
    for (var k = 0; k < 27; k = k + 1) {
        let q = c + vec3<f32>(f32(k % 3), f32((k / 3) % 3), f32(k / 9)) - 1.0;
        let w = q - floor(q / f) * f;
        let d = p - q - hash1(w.x + 57.0 * w.y + 113.0 * w.z);
        best = min(best, dot(d, d));
    }
    return 1.0 - best;
}

fn permute(x: f32) -> f32 {
    let y = (x * 34.0 + 1.0) * x;
    return y - floor(y * (1.0 / 289.0)) * 289.0;
}

/// Perlin noise with period `f` (its gradients take a fourth component into
/// their length, as the game's do).
fn perlin(u: vec3<f32>, f: f32) -> f32 {
    let p = u * f;
    let i0 = floor(p);
    let a = p - i0;
    var v: array<f32, 8>;
    for (var k = 0; k < 8; k = k + 1) {
        let o = vec3<f32>(f32(k & 1), f32((k >> 1) & 1), f32(k >> 2));
        let i = i0 + o - floor((i0 + o) / f) * f;
        let q = permute(permute(permute(permute(i.x) + i.y) + i.z)) / 7.0;
        let t = floor(q) / 7.0;
        var g = vec3<f32>(fract(q), fract(t), fract(floor(t) / 6.0)) - 0.5;
        let w = 0.75 - abs(g.x) - abs(g.y) - abs(g.z);
        if (w <= 0.0) {
            g.x -= select(0.5, -0.5, g.x < 0.0);
            g.y -= select(0.5, -0.5, g.y < 0.0);
        }
        v[k] = dot(g, a - o) * (1.79284291 - 0.85373472 * (dot(g, g) + w * w));
    }
    let s = a * a * a * (a * (a * 6.0 - 15.0) + 10.0);
    let z0 = mix(mix(v[0], v[4], s.z), mix(v[2], v[6], s.z), s.y);
    let z1 = mix(mix(v[1], v[5], s.z), mix(v[3], v[7], s.z), s.y);
    return mix(z0, z1, s.x) * 2.2;
}

/// One texel of the 128^3 shape noise (051a3720).
fn shape_texel(i: vec3<i32>) -> vec4<f32> {
    let u = vec3<f32>(i) / 128.0;
    let p = clamp((0.5 * perlin(u, 8.0) + 0.25 * perlin(u, 16.0) + 0.0625 * perlin(u, 32.0)) / 0.8125, 0.0, 1.0);
    let w8 = worley(u, 8.0);
    let w16 = worley(u, 16.0);
    let w32 = worley(u, 32.0);
    let w64 = worley(u, 64.0);
    let b = w8 * 0.625 + w32 * 0.25 + worley(u, 56.0) * 0.125;
    let x = mix(p, 1.0, b);
    return vec4<f32>(x * x, w8 * 0.625 + w16 * 0.25 + w32 * 0.125, w16 * 0.625 + w32 * 0.25 + w64 * 0.125, w32 * 0.75 + w64 * 0.25);
}

/// The game reads its noises at their first mip all along (the cloud pass's
/// level is 1 minus a whole division that never reaches 1): only that is
/// made here, a box of eight texels each.
@compute @workgroup_size(4, 4, 4)
fn cs_shape(@builtin(global_invocation_id) id: vec3<u32>) {
    var s = vec4<f32>(0.0);
    for (var k = 0; k < 8; k = k + 1) {
        s += shape_texel(vec3<i32>(id) * 2 + vec3<i32>(k & 1, (k >> 1) & 1, k >> 2));
    }
    textureStore(out_shape, vec3<i32>(id), s / 8.0);
}

/// ... and of the 32^3 fine noise (051a69a0).
@compute @workgroup_size(4, 4, 4)
fn cs_fine(@builtin(global_invocation_id) id: vec3<u32>) {
    var s = vec3<f32>(0.0);
    for (var k = 0; k < 8; k = k + 1) {
        let u = vec3<f32>(vec3<i32>(id) * 2 + vec3<i32>(k & 1, (k >> 1) & 1, k >> 2)) / 32.0;
        let w4 = worley(u, 4.0);
        let w8 = worley(u, 8.0);
        let w16 = worley(u, 16.0);
        s += vec3<f32>(worley(u, 2.0) * 0.625 + w4 * 0.25 + w8 * 0.125, w4 * 0.625 + w8 * 0.25 + w16 * 0.125, w8 * 0.75 + w16 * 0.25);
    }
    textureStore(out_fine, vec3<i32>(id), vec4<f32>(s / 8.0, 1.0));
}

/// The weather map's lattice noise: a whole-number hash of the corner.
fn corner(c: vec2<f32>) -> f32 {
    let k = 1103515245u;
    let x = u32(c.x + 66.0);
    let y = u32(c.y + 66.0);
    let a = ((y >> 8u) ^ 32u) * k;
    let b = (((((x >> 8u) ^ y) * k) >> 8u) ^ a) * k;
    return f32(((b >> 8u) ^ (((a >> 8u) ^ (x * k)) * k)) * k) * 2.3283064e-10;
}

fn value_noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = p - i;
    let s = f * f * (3.0 - 2.0 * f);
    return mix(mix(corner(i), corner(i + vec2<f32>(0.0, 1.0)), s.y),
               mix(corner(i + vec2<f32>(1.0, 0.0)), corner(i + vec2<f32>(1.0, 1.0)), s.y), s.x);
}

/// The weather map (051a8370, its constants from 0x1421fd650): x how much
/// cloud there is, y which kind.
@compute @workgroup_size(8, 8, 1)
fn cs_map(@builtin(global_invocation_id) id: vec3<u32>) {
    let p = vec2<f32>(f32(id.x) + 2.0, f32(id.y)) / 1024.0;
    var cover = 0.0;
    var a = 0.45;
    var f = 2.5 * 25.0 * 0.95;
    for (var i = 0; i < 6; i = i + 1) {
        cover += a * value_noise(p * f);
        a *= 0.25;
        f *= 3.0;
    }
    var kind = 0.0;
    a = 0.8;
    f = 0.0751 * 100.0;
    for (var i = 0; i < 10; i = i + 1) {
        f *= 3.0;
        kind += a * value_noise((p + 5.5) * f);
        a *= 0.25;
    }
    textureStore(out_map, vec2<i32>(id.xy), vec4<f32>(clamp(cover * cover, 0.0, 1.0), clamp(kind * kind, 0.0, 1.0), 0.0, 1.0));
}

// ----------------------------------------------------------- the clouds ----

@group(0) @binding(3) var<uniform> c: Clouds;
@group(0) @binding(4) var t_shape: texture_3d<f32>;
@group(0) @binding(5) var t_fine: texture_3d<f32>;
@group(0) @binding(6) var t_map: texture_2d<f32>;
@group(0) @binding(7) var t_cirrus: texture_2d<f32>;
@group(0) @binding(8) var s_wrap: sampler;
@group(0) @binding(9) var out_sky: texture_storage_2d<rgba16float, write>;
@group(0) @binding(10) var t_a: texture_2d<f32>;
@group(0) @binding(11) var t_b: texture_2d<f32>;
@group(0) @binding(12) var t_clear: texture_2d<f32>;
@group(0) @binding(13) var<storage, read_write> out_sh: array<vec4<f32>, 9>;

fn sat(x: f32) -> f32 {
    return clamp(x, 0.0, 1.0);
}

fn soft(x: f32) -> f32 {
    let t = sat(x);
    return t * t * (3.0 - 2.0 * t);
}

const FBM: vec3<f32> = vec3<f32>(0.625, 0.25, 0.125);

/// Where stratus, stratocumulus and cumulus lie at this point of the map.
fn height_of(kind: f32) -> vec4<f32> {
    return c.stratus * (1.0 - sat(kind * 2.0)) + c.stratocumulus * (1.0 - 2.0 * abs(kind - 0.5))
         + c.cumulus * (2.0 * sat(kind - 0.5));
}

/// The clouds' rough shape at map position `m` (wind and lean in it: `ml`),
/// `h` of the way up the shell: gradient over height x noise, coverage
/// taken off. `lean`ed for the cloud pass, and the shadow's own wording of it.
fn rough_shape(m: vec2<f32>, ml: vec2<f32>, h: f32, floor_h: f32) -> vec2<f32> {
    let n = textureSampleLevel(t_shape, s_wrap, vec3<f32>(m * c.noise.x, h), 0.0);
    let b = dot(n.yzw, FBM);
    let w = textureSampleLevel(t_map, s_wrap, ml, 0.0).xy;
    let g = height_of(w.y);
    let up = soft((h - g.x) / (g.y - g.x)) - soft((h - g.z) / (g.w - g.z));
    let base = up / max(h, floor_h) * (1.0 - b + n.x) / (2.0 - b);
    let cov = c.sun.w * w.x;
    return vec2<f32>(cov * ((base - cov) / (1.0 - cov)), cov);
}

/// How dense the clouds are at `p` (0..1); without the fine noise, `rough`.
fn density(p: vec3<f32>, rough: bool) -> f32 {
    let q = vec3<f32>(p.x - c.cam.x, p.y + EARTH, p.z - c.cam.z);
    let r = c.cam.w + EARTH;
    let h = (length(q) - r) / c.shell.x;
    if (h <= 0.0 || h >= 1.0 || c.sun.w <= 0.0) {
        return 0.0;
    }
    let m = p.xz / r + 0.5;
    // (the wind blows along +x)
    let ml = m + (c.wind.xz + vec2<f32>(c.shell.y * h, 0.0)) / r;
    let d = rough_shape(m, ml, h, 1e-5).x;
    // the fine noise only takes away: nothing of 0 or less comes back
    if (d <= 0.0) {
        return 0.0;
    }
    if (rough) {
        return sat(d);
    }
    let e = sat(dot(textureSampleLevel(t_fine, s_wrap, vec3<f32>(ml * c.noise.z * c.noise.y, h * c.noise.z), 0.0).xyz, FBM));
    let w = min(h * 10.0, 1.0) * (1.0 - 2.0 * e) + e;
    return sat(((d - w * (1.0 - d)) * 2.0 - 0.2 * w) / (1.0 - 0.2 * w));
}

fn sunlight(alt: f32) -> vec3<f32> {
    let x = clamp(alt / 2000.0, 0.0, 14.999);
    let i = i32(x);
    return mix(c.lux[i].rgb, c.lux[i + 1].rgb, x - f32(i));
}

fn hg(g: f32, mu: f32) -> f32 {
    return (1.0 - g * g) / pow(1.0 + g * g - 2.0 * g * mu, 1.5);
}

fn thinned(x: f32) -> f32 {
    return max(exp(-x), 0.7 * exp(-0.25 * x));
}

/// What a cloud of density `d` at `p` sends toward the eye. `step` between
/// the twelve looks toward the sun, `ph` the phase, `alt` where its sunlight
/// is read.
fn lit(p: vec3<f32>, d: f32, step: f32, ph: f32, alt: f32) -> vec3<f32> {
    var tr = 1.0;
    if (c.sun.w > 0.0) {
        // (the fine noise only once 0.3 of cloud lies behind,
        // lightRaymarchDensityTreshold: ⚠ with it from the start the clouds'
        // edges let a tenth too much light through)
        var sum = 0.0;
        for (var k = 0; k < 12; k = k + 1) {
            let den = density(p + c.sun.xyz * (step * f32(k)), sum <= 0.3);
            sum += den;
            tr *= thinned(c.noise.w * step * den);
        }
    }
    let under = c.look.x * c.sky.rgb;
    let k = (1.0 - exp(-2.0 * d) * c.look.w) * tr;
    return mix(under, sunlight(alt) * ph, k) * c.light.y + c.light.x * c.sky.rgb;
}

/// Out of a sphere `alt` over the ground along `d`.
fn out_of(d: vec3<f32>, alt: f32) -> f32 {
    let r = c.cam.y + EARTH;
    let b = d.y * r;
    let s = EARTH + alt;
    return -b + sqrt(max(b * b - (r - s) * (r + s), 0.0));
}

const BAYER: array<f32, 16> = array<f32, 16>(0.0, 0.5, 0.125, 0.625, 0.75, 0.25, 0.875, 0.375, 0.1875, 0.6875, 0.0625, 0.5625, 0.9375, 0.4375, 0.8125, 0.3125);

/// The cloud pass (051a9860), one texel of the round map of the whole sky:
/// rgb light, a how much of the sky behind is hidden.
@compute @workgroup_size(8, 8, 1)
fn cs_clouds(@builtin(global_invocation_id) id: vec3<u32>) {
    let t = vec2<i32>(id.xy) + vec2<i32>(c.tile.xy);
    if (any(t >= vec2<i32>(i32(c.tile.w)))) {
        return;
    }
    let q = vec2<f32>(t) / (0.5 * c.tile.w) - 1.0;
    let d = normalize(vec3<f32>(q.x, 0.5 - 0.53 * dot(q, q), q.y));
    let t0 = out_of(d, c.cam.w);
    let fog = exp(-t0 * c.light.w * (t0 / (0.3 * (c.cam.y + EARTH))));
    if (d.y <= 0.0 || fog < 0.035) {
        textureStore(out_sky, t, vec4<f32>(0.0));
        return;
    }
    let ds = (out_of(d, c.cam.w + c.shell.x) - t0) / 64.0;
    let mu = sat(dot(d, c.sun.xyz));
    let ph = max(max(hg(0.085, mu), 0.03 * hg(0.03, mu)), c.look.y * hg(0.99 - c.look.z, mu));
    let step = 1.2 * ds;
    var l = vec3<f32>(0.0);
    var tr = 1.0;
    let eye = c.cam.xyz;
    if (c.sun.w > 0.0) {
        var bayer = BAYER;
        let jit = bayer[(t.x & 3) * 4 + (t.y & 3)];
        for (var i = 0; i < 64; i = i + 1) {
            let p = eye + d * (t0 + (f32(i) + jit) * ds);
            let den = density(p, false);
            if (den > 0.0) {
                let tv = thinned(c.light.z * ds * den);
                l += tr * (1.0 - tv) * lit(p, den, step, ph, p.y);
                tr *= tv;
                if (tr <= 0.1) {
                    break;
                }
            }
        }
    }
    // the cirrus, a layer without thickness at the top of the shell
    let p = eye + d * (t0 + 64.0 * ds);
    var tc = 1.0;
    if (c.wind.w > 0.5) {
        let uv = (p.xz / (c.cam.w + EARTH) + 0.5) * 5.0;
        let den = sat(tr * tr) * dot(vec4<f32>(textureSampleLevel(t_cirrus, s_wrap, uv, 0.0).rgb, 1.0), c.cirrus);
        if (den > 0.0) {
            tc = thinned(c.light.z * ds * den);
            l += (1.0 - tc) * lit(p - vec3<f32>(0.0, 8000.0, 0.0), den, step, ph, p.y - 8000.0);
        }
    }
    textureStore(out_sky, t, vec4<f32>(l, (2.0 - tr - tc) * fog));
}

/// The map smoothed (051adbd0): 1 4 6 4 1 both ways.
@compute @workgroup_size(8, 8, 1)
fn cs_smooth(@builtin(global_invocation_id) id: vec3<u32>) {
    var w = array<f32, 5>(0.0625, 0.25, 0.375, 0.25, 0.0625);
    let n = vec2<i32>(textureDimensions(t_a)) - 1;
    var s = vec4<f32>(0.0);
    for (var y = 0; y < 5; y = y + 1) {
        for (var x = 0; x < 5; x = x + 1) {
            s += textureLoad(t_a, clamp(vec2<i32>(id.xy) + vec2<i32>(x, y) - 2, vec2<i32>(0), n), 0) * (w[x] * w[y]);
        }
    }
    textureStore(out_sky, vec2<i32>(id.xy), s);
}

/// The map in use: on its way from the last one (t_a) to the newest (t_b).
@compute @workgroup_size(8, 8, 1)
fn cs_fade(@builtin(global_invocation_id) id: vec3<u32>) {
    let t = vec2<i32>(id.xy);
    textureStore(out_sky, t, mix(textureLoad(t_a, t, 0), textureLoad(t_b, t, 0), c.tile.z));
}

/// The map in use at half its size, for what mirrors it blurred: a cloud's
/// light counts by how much sky it hides.
@compute @workgroup_size(8, 8, 1)
fn cs_half(@builtin(global_invocation_id) id: vec3<u32>) {
    var s = vec4<f32>(0.0);
    for (var i = 0; i < 4; i = i + 1) {
        let v = textureLoad(t_a, vec2<i32>(id.xy) * 2 + vec2<i32>(i & 1, i >> 1u), 0);
        s += vec4<f32>(v.rgb * (v.a + 1e-4), v.a);
    }
    textureStore(out_sky, vec2<i32>(id.xy), vec4<f32>(s.rgb / (s.a + 4e-4), s.a * 0.25));
}

/// The clouds' shadow on the ground (051af410): straight up from the map's
/// texel, which stands for the point 10 km up where the ray to the sun goes.
@compute @workgroup_size(8, 8, 1)
fn cs_shadow(@builtin(global_invocation_id) id: vec3<u32>) {
    let n = vec2<f32>(textureDimensions(out_sky));
    let o = ((vec2<f32>(id.xy) + 0.5) / n - 0.5) * c.shadow.z;
    let r = c.cam.w + EARTH;
    let r2 = dot(o, o);
    let y0 = sqrt(r * r - r2);
    let thick = max(sqrt((r + c.shell.x) * (r + c.shell.x) - r2) - y0, 0.0);
    let m = (o + c.shadow.xy) / r + 0.5;
    var sum = 0.0;
    if (c.sun.w > 0.0) {
        for (var i = 0; i < 16; i = i + 1) {
            let y = y0 + thick * (f32(i) + 0.5) / 16.0;
            let h = (sqrt(y * y + r2) - r) / c.shell.x;
            if (h > 0.0 && h < 1.0) {
                let d = sat(rough_shape(m, m + (c.wind.xz + vec2<f32>(c.shell.y * h, 0.0)) / r, h, 0.001).x);
                sum += d * d * thick / 16.0;
            }
        }
    }
    let s = 1.0 - pow(sat(1.0 - exp(-c.light.z * sum * c.shadow.w)), 2.5);
    textureStore(out_sky, vec2<i32>(id.xy), vec4<f32>(s, 0.0, 0.0, 1.0));
}

/// Where direction `d` is on the sky's round map (track.wgsl cloud_uv).
fn round_uv(d: vec3<f32>) -> vec2<f32> {
    return d.xz / (1.0 + d.y) * 0.5 + 0.5;
}

/// The harmonics of the sky as it stands: t_clear, the clear sky's panorama (rgb
/// light, a what the air lets through), with the clouds before it. Coefficients 1, y, z, x, xy, yz, 3z2-1, zx, x2-y2.
@compute @workgroup_size(1, 1, 1)
fn cs_light() {
    let size = vec2<f32>(textureDimensions(t_clear));
    let ny = 24;
    let na = 64;
    var s: array<vec3<f32>, 9>;
    for (var i = 0; i < ny; i = i + 1) {
        let y = (f32(i) + 0.5) / f32(ny);
        let r = sqrt(1.0 - y * y);
        for (var j = 0; j < na; j = j + 1) {
            let a = (f32(j) + 0.5) / f32(na) * 2.0 * PI;
            let d = vec3<f32>(r * sin(a), y, r * cos(a));
            let cl = textureSampleLevel(t_a, s_wrap, round_uv(d), 0.0);
            let v = 1.0 - sqrt((asin(y) + 0.1) / 1.6707963);
            let sky = textureSampleLevel(t_clear, s_wrap, vec2<f32>(a / (2.0 * PI) + 0.5, clamp(v, 0.5 / size.y, 1.0 - 0.5 / size.y)), 0.0);
            let e = mix(sky.rgb, cl.rgb + 0.15 * sky.a * sky.rgb, cl.a) * (2.0 * PI / f32(ny * na));
            s[0] += e * 0.282095;
            s[1] += e * (0.488603 * d.y);
            s[2] += e * (0.488603 * d.z);
            s[3] += e * (0.488603 * d.x);
            s[4] += e * (1.092548 * d.x * d.y);
            s[5] += e * (1.092548 * d.y * d.z);
            s[6] += e * (0.315392 * (3.0 * d.z * d.z - 1.0));
            s[7] += e * (1.092548 * d.z * d.x);
            s[8] += e * (0.546274 * (d.x * d.x - d.y * d.y));
        }
    }
    for (var k = 0; k < 9; k = k + 1) {
        out_sh[k] = vec4<f32>(s[k], 1.0);
    }
    // and how much sun gets through to the 2 km round the camera (t_b)
    var sh = 0.0;
    for (var k = 0; k < 64; k = k + 1) {
        sh += textureLoad(t_b, vec2<i32>(textureDimensions(t_b)) / 2 + vec2<i32>(k % 8, k / 8) * 8 - 28, 0).x / 64.0;
    }
    out_sh[0].w = sh;
}
