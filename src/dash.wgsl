// The dash screens' pages (dashgpu.rs). Colours are the page's own sRGB values
// and blend as such, as a browser does: the pass writes them unencoded into the
// target's plain view.

struct Grad {
    // page px -> the gradient's plane: x' = a x + c y + e | y' = b x + d y + f
    ace: vec4<f32>,   // w: 0 none, 1 linear, 2 radial, 3 conic
    bdf: vec4<f32>,   // w: stops
    at: array<vec4<f32>, 2>,
    col: array<vec4<f32>, 8>,
};
struct Look {
    filt: vec4<f32>,  // brightness, saturation, hue turn (radians)
    mask_ace: vec4<f32>,  // w: 0 none, 1 once, 2 repeated
    mask_bdf: vec4<f32>,
    fill: Grad,
    gmask: Grad,
};
@group(0) @binding(0) var t_img: texture_2d<f32>;
@group(0) @binding(1) var samp: sampler;
@group(1) @binding(0) var t_mask: texture_2d<f32>;
@group(1) @binding(1) var samp_mask: sampler;
@group(2) @binding(0) var<storage, read> looks: array<Look>;

struct VIn {
    @location(0) pos: vec2<f32>,
    @location(1) page: vec2<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) color: vec4<f32>,
    // the look, and what the picture is: 0 none, 1 picture, 2 repeated, 3 glyph
    @location(4) ix: vec2<u32>,
};
struct VOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) page: vec2<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) color: vec4<f32>,
    @location(3) @interpolate(flat) ix: vec2<u32>,
};

@vertex
fn vs(in: VIn) -> VOut {
    return VOut(vec4<f32>(in.pos, 0.0, 1.0), in.page, in.uv, in.color, in.ix);
}

fn encode(c: vec3<f32>) -> vec3<f32> {
    return select(1.055 * pow(max(c, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.4)) - 0.055, c * 12.92, c <= vec3<f32>(0.0031308));
}
fn decode(c: vec3<f32>) -> vec3<f32> {
    return select(pow((c + 0.055) / 1.055, vec3<f32>(2.4)), c / 12.92, c <= vec3<f32>(0.04045));
}

fn gradient(ace: vec4<f32>, bdf: vec4<f32>, at: array<vec4<f32>, 2>, col: array<vec4<f32>, 8>, p: vec2<f32>) -> vec4<f32> {
    let q = vec2<f32>(dot(ace.xyz, vec3<f32>(p, 1.0)), dot(bdf.xyz, vec3<f32>(p, 1.0)));
    var t = q.x;
    if ace.w > 2.5 {
        t = fract(atan2(q.x, -q.y) / 6.2831853);
    } else if ace.w > 1.5 {
        t = length(q);
    }
    var places = at;
    var colors = col;
    let n = i32(bdf.w);
    var c = colors[0];
    for (var i = 1; i < n; i++) {
        let a = places[(i - 1) / 4][(i - 1) % 4];
        let b = places[i / 4][i % 4];
        // a hard stop (b = a) still steps over
        if t >= a {
            c = mix(colors[i - 1], colors[i], clamp((t - a) / max(b - a, 1e-6), 0.0, 1.0));
        }
    }
    return c;
}

fn shade(in: VOut) -> vec4<f32> {
    let l = &looks[in.ix.x];
    // (derivatives first: they may not stand inside a branch)
    let dx = dpdx(in.uv);
    let dy = dpdy(in.uv);
    let pdx = dpdx(in.page);
    let pdy = dpdy(in.page);
    var c = in.color;
    if in.ix.y == 3u {
        c.a *= textureSampleGrad(t_img, samp, in.uv, dx, dy).r;
    } else if in.ix.y > 0u {
        let uv = select(in.uv, fract(in.uv), in.ix.y == 2u);
        let t = textureSampleGrad(t_img, samp, uv, dx, dy);
        c *= vec4<f32>(encode(t.rgb), t.a);
    }
    if (*l).fill.ace.w > 0.0 {
        c *= gradient((*l).fill.ace, (*l).fill.bdf, (*l).fill.at, (*l).fill.col, in.page);
    }
    let f = (*l).filt;
    if f.y != 1.0 || f.x != 1.0 || f.z != 0.0 {
        if f.z != 0.0 {
            // a turn about the grey axis
            let k = vec3<f32>(0.57735);
            c = vec4<f32>(c.rgb * cos(f.z) + cross(k, c.rgb) * sin(f.z) + k * dot(k, c.rgb) * (1.0 - cos(f.z)), c.a);
        }
        let grey = dot(c.rgb, vec3<f32>(0.2126, 0.7152, 0.0722));
        c = vec4<f32>(clamp(mix(vec3<f32>(grey), c.rgb, f.y) * f.x, vec3<f32>(0.0), vec3<f32>(1.0)), c.a);
    }
    if (*l).gmask.ace.w > 0.0 {
        c.a *= gradient((*l).gmask.ace, (*l).gmask.bdf, (*l).gmask.at, (*l).gmask.col, in.page).a;
    }
    let ma = (*l).mask_ace;
    if ma.w > 0.0 {
        let mb = (*l).mask_bdf;
        var uv = vec2<f32>(dot(ma.xyz, vec3<f32>(in.page, 1.0)), dot(mb.xyz, vec3<f32>(in.page, 1.0)));
        let gx = vec2<f32>(dot(ma.xy, pdx), dot(mb.xy, pdx));
        let gy = vec2<f32>(dot(ma.xy, pdy), dot(mb.xy, pdy));
        let inside = all(uv >= vec2<f32>(0.0)) && all(uv <= vec2<f32>(1.0));
        if ma.w > 1.5 {
            uv = fract(uv);
        }
        let a = textureSampleGrad(t_mask, samp_mask, uv, gx, gy).a;
        c.a *= select(0.0, a, inside || ma.w > 1.5);
    }
    return c;
}

@fragment
fn fs(in: VOut) -> @location(0) vec4<f32> {
    return shade(in);
}

// into the encoding view (an AC1 car's instruments: they blend as light)
@fragment
fn fs_light(in: VOut) -> @location(0) vec4<f32> {
    let c = shade(in);
    return vec4<f32>(decode(c.rgb), c.a);
}

@fragment
fn fs_multiply(in: VOut) -> @location(0) vec4<f32> {
    let c = shade(in);
    return vec4<f32>(mix(vec3<f32>(1.0), c.rgb, c.a), 1.0);
}

@fragment
fn fs_screen(in: VOut) -> @location(0) vec4<f32> {
    let c = shade(in);
    return vec4<f32>(c.rgb * c.a, 1.0);
}

// a mip level: the average of the four texels above it (encoding views)
@vertex
fn vs_mip(@builtin(vertex_index) i: u32) -> VOut {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    return VOut(vec4<f32>(uv * vec2<f32>(2.0, -2.0) + vec2<f32>(-1.0, 1.0), 0.0, 1.0), uv, uv, vec4<f32>(1.0), vec2<u32>(0u));
}
@fragment
fn fs_mip(in: VOut) -> @location(0) vec4<f32> {
    return textureSample(t_img, samp, in.uv);
}
