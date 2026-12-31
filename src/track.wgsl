// Track shading - the track's own pipeline, separate from the car path.
//
// What the game does for a circuit (from its DXIL, L:/evoview_work/shaderre):
//   * ambient comes from IRRADIANCE VOLUMES: 72 m columns of 16x3x16 probes,
//     each probe four SH-ish coefficients (R11G11B10), evaluated as
//       E = 0.886 c0 + 1.0233 (c1 max(-n.y,0) + c2 max(n.z,0) + c3 max(-n.x,0))
//     and divided by pi. That is the term that makes the ground under trees
//     and grandstands go dark and the open grass glow.
//   * terrain is a splat of Base + Red/Green/Blue layers, each with its own
//     tile scale (4 orders of magnitude apart), laid by the world for
//     some layers, weights from a splat texture, the vertex colour, or a
//     constant.
//   * the vertex colour also carries AO (channel 3, intensity x (a - offset)).
//   * distance haze is "omni haze": density ~0.002 /m by day.
//
// Group 0: frame (camera, sun, haze, irradiance atlas).
// Group 1: per-material constants + textures (track only).

struct Frame {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    // xyz direction TO the sun, w illuminance
    sun: vec4<f32>,
    // rgb sun colour, w exposure
    sun_color: vec4<f32>,
    // x haze density /m, y haze height falloff m, z haze base height, w sky scale
    haze: vec4<f32>,
    // xy atlas origin (min x, min z), z 1/(atlas width m), w 1/(atlas depth m)
    iv_origin: vec4<f32>,
    // xyz probe layer heights above ground, w 1 = atlas present
    iv_elev: vec4<f32>,
    // x ambient scale, y lit (0 = unlit albedo), z grass fade start m, w grass fade end m
    misc: vec4<f32>,
    // the base's sun shadow map (see render.rs light_matrix)
    light_vp: mat4x4<f32>,
    // x on, y depth bias, z metres per texel, w normal offset (m)
    shadow: vec4<f32>,
    // the lead's grade: x exposure, y 1 = use the LUT, z which LUT
    grade: vec4<f32>,
    // pigment map: x min x, y min z, z 1/size x, w 1/size z (0 = none;
    // negative: repeated, -zw times a metre)
    pigment: vec4<f32>,
    // x debug view: 0 off, 1 albedo, 2 irradiance, 3 AO, 4 normal, 5 sun shadow
    // y 1 = cutouts use alpha-to-coverage (MSAA), z 1 = honour camera facing
    debug: vec4<f32>,
    // time of day (sky.rs Sky::pack): 0 key dir + strength, 1 key colour +
    // sky multiplier, 2 zenith colour + night, 3 horizon colour + night IV
    sky: array<vec4<f32>, 4>,
    // lamp grid: x min x, y min z, z 1/cell, w cells across
    lamp_grid: vec4<f32>,
    // x cells deep, y lamp count, z lamp strength, w night irradiance scale
    lamps: vec4<f32>,
    // far shadow cascade: world -> light clip; x on, y bias, z m/texel, w normal offset m
    light_vp_far: mat4x4<f32>,
    shadow_far: vec4<f32>,
    // x haze start distance, metres (the track's haze_start_distance)
    haze2: vec4<f32>,
    // clouds: x base above the ground, y thickness, z coverage, w density
    clouds: vec4<f32>,
    // x noise scale, y erosion detail scale, z erosion width, w hardness
    clouds2: vec4<f32>,
    // x time s, yz wind m/s, w 1 = noise present
    clouds3: vec4<f32>,
    // x cirrus amount, y cirrus height, z 1 = cirrus present, w cloud
    // shadow strength on the ground
    clouds4: vec4<f32>,
    // weather map: x present, y length m, z width m, w angle rad
    clouds5: vec4<f32>,
    // cloud shadow map: x min x, y min z, z span m, w 1 = drawn
    cmap: vec4<f32>,
    // x ground wetness, y falling rain, z time (rain.rs)
    wet: vec4<f32>,
    // middle cascade (layer 2): x on, y bias, z m/texel, w normal offset m
    light_vp_mid: mat4x4<f32>,
    shadow_mid: vec4<f32>,
    // the driven car's hero map (t_shadow_hero): x 1 when it is drawn
    // (0 = off), y bias, z m/texel, w normal offset m
    light_vp_hero: mat4x4<f32>,
    shadow_hero: vec4<f32>,
    // x texture LOD bias: TAA's (taa.rs mip_bias) for the main view, 0 for
    // the mirrors, the probe and the rear camera, which have no TAA;
    // y 1 a headlight beam is lit, z 1 in a mirror, 2 in the cars'
    // reflection probe: no sun disc in its sky
    lod: vec4<f32>,
    // physical sky (track.rs FrameUniform.atm): xyz true sun direction, w on
    atm: vec4<f32>,
    // y radiance scale, w how dull the weather is (weather.rs); x the grey
    // floor below the horizon (sky.rs floor), z how much of it is mirrored
    atm2: vec4<f32>,
    // cloud light: x sun gain, y ambient gain, z extinction scale toward
    // the sun, w powder strength
    atm3: vec4<f32>,
    // x the deck's extinction as seen over its shadow's, zw the light wrap
    // the sun's height leaves on grass / foliage and on surfaces
    atm4: vec4<f32>,
    // the cars' lamps (track.rs Beam), 4 rows each
    beams: array<vec4<f32>, 56>,
    // the game's ambient (skyamb.rs): per L1 coefficient rgb the live sky's
    // harmonics x 1.75, w the weight of the sun's bounce
    amb: array<vec4<f32>, 4>,
    // night volumes: x multiplier (limited per texel in the atlas); y how much
    // sun is left; z 1 over the maps' anisotropy
    amb_night: vec4<f32>,
    // the sun as the cloud deck and the cirrus see it (skyamb.rs high_sun),
    // and a closed deck's light from above (deck_ambient), its w the eye's
    // height in the world, km
    high_sun: array<vec4<f32>, 3>,
    // local reflection probes: bounds of all boxes, lo.w how many; then their
    // colour at this height of the sun
    boxes: array<vec4<f32>, 3>,
    // the weather's air (track.rs FrameUniform.wx): 0 rgb what it scatters,
    // w its haze; 1 x the share of the sun it scatters, y 1 = the game's
    // clouds and air, z the sun's disc, w > 0 = this view lays the near air
    // over things itself, and that many metres of it over the sky; 2 rgb the light here; 3 rgb the light above the
    // air, w how much blurrier than its roughness the road mirrors; 4 x the
    // twilight's own glow, y the stars, z how strong the air's light is
    // drawn, w the wind (2 w its gusts); 5.. skyfog.rs rows
    wx: array<vec4<f32>, 18>,
    // the world to the box round the driven car in which the track mirrors its
    // cube; then the cube's middle, w 1 the roads do, 2 all the track (probe.rs
    // scenery_box)
    cube: array<vec4<f32>, 4>,
    // the road's own rubber and water (dyntrack.rs): xy its corner, z tiles a
    // metre (0 = this track has none), w how much of the rubber is there
    ground: vec4<f32>,
    // the lamps' shadow maps (lampshadow.rs): their views, and which beams
    // have the last two
    spots: array<mat4x4<f32>, 8>,
    spot_heads: vec4<f32>,
};

// a local reflection probe (boxprobe.rs Gpu)
struct BoxProbe {
    // world to the box's [-1, 1]
    r0: vec4<f32>,
    r1: vec4<f32>,
    r2: vec4<f32>,
    // xyz centre, w intensity
    centre: vec4<f32>,
    // x cube layer, y levels the file has above ours, z edgeBlend, w importance
    k: vec4<f32>,
};

struct Lamp {
    // xyz position, w radius
    pos: vec4<f32>,
    // rgb colour x intensity, w falloff exponent (0 = inverse square)
    col: vec4<f32>,
    // xyz spot direction, w cos(outer half-angle)
    dir: vec4<f32>,
    // x cos(inner), y 1 = spot (1.5: one that casts shadows, 2 up: and has
    // map y - 2, lampshadow.rs), z 1 = on by day too, w its specular_scale
    ext: vec4<f32>,
};

struct TrackMat {
    // rgb base tint, w kind (0 uber, 1 road, 2 road multilayer, 3 foliage, 4 glass, 5 sky-ish)
    base: vec4<f32>,
    // x roughness, y reflectance, z normal scale, w alpha cutoff (0 = opaque)
    surf: vec4<f32>,
    // xy base uv scale, z base uv channel, w has base albedo
    base_uv: vec4<f32>,
    // per layer: rgb tint, w enabled
    red: vec4<f32>,
    green: vec4<f32>,
    blue: vec4<f32>,
    // per layer: xy uv scale, z 0, w uv channel; laid by the world: x z y the
    // scales along the world's axes in xyw, z 100 from above, 200 from three
    // sides (AC1's own: z the scale)
    red_uv: vec4<f32>,
    green_uv: vec4<f32>,
    blue_uv: vec4<f32>,
    // per layer roughness (xyz), w modulate-by-base flags bitmask (1 r, 2 g, 4 b)
    layer_rough: vec4<f32>,
    // splat: x mode (0 none, 1 texture, 2 vertex, 3 constant), y uv channel,
    // z has layer normal maps bitmask, w blend contrast
    splat: vec4<f32>,
    // constant weights (Splatmap_Constant) rgb, w vertex colour scale
    splat_const: vec4<f32>,
    // x detail enable, y detail multiplier, z the base roughness' share, w its metal's
    detail: vec4<f32>,
    // x vertex AO on, y AO intensity, z AO offset, w AO channel
    vao: vec4<f32>,
    // rgb emissive colour * intensity, w has emissive map
    emissive: vec4<f32>,
    // x has normal map, y has rough map, z has opacity map, w grass (distance fade)
    flags: vec4<f32>,
    // x pigment tint, y its share in the subsurface colour, z specular scale
    extra: vec4<f32>,
    // vegetation wind (track.rs TrackMatUniform.wind)
    wind0: vec4<f32>,
    wind1: vec4<f32>,
    wind2: vec4<f32>,
    // material AO map: x strength, y mode (track.rs TrackMatUniform.ao)
    ao: vec4<f32>,
    // x Detail_UseDetailMasks, y the base colour's alpha (blended only)
    dmask: vec4<f32>,
    // LightWrap of the base and the three layers
    wrap: vec4<f32>,
    // x 1 = roughened by the bare surface's curvature; yzw the sun's height
    // on the wrap (track.rs)
    gi: vec4<f32>,
    // subsurface light in the shade, camera-facing shadow fill and the
    // trees' colour variants (track.rs)
    sss: vec4<f32>,
    scf: vec4<f32>,
    // MicroShadows of the base and the three layers
    micro: vec4<f32>,
    // the splat layers' normal scales, and the base roughness map's own UVs
    // (track.rs layer_ns, rough_uv)
    layer_ns: vec4<f32>,
    rough_uv: vec4<f32>,
    vars: array<vec4<f32>, 8>,
    // metalness of the base and the layers; x metal map, y its UV channel,
    // z a prop's colour variant strength, w its mask map (track.rs)
    metal: vec4<f32>,
    maps: vec4<f32>,
    // the base's emission (track.rs TrackMatUniform.emit)
    emit: vec4<f32>,
    emit_uv: vec4<f32>,
    // flipbook: x columns (0 = none), y rows, z frames a second, w blended
    flip: vec4<f32>,
    // where the base's and the layers' pictures lie (track.rs uv_place)
    place: array<vec4<f32>, 4>,
    crop: vec4<f32>,
    // their normal maps' own UV (track.rs normal_uv)
    normal_uv: array<vec4<f32>, 4>,
    // the splat map's (track.rs splat_uv, splat_place)
    splat_uv: vec4<f32>,
    splat_place: vec4<f32>,
    // the base laid by the world, the layers' opacity maps and light
    // (track.rs base_tri, layer_glow)
    base_tri: vec4<f32>,
    layer_glow: array<vec4<f32>, 3>,
    // the room behind a window (track.rs room, room_mix)
    room: vec4<f32>,
    room_mix: vec4<f32>,
    // the layers' occlusion (track.rs layer_ao)
    layer_ao: vec4<f32>,
    // the base over the finished layers (track.rs detail2)
    detail2: vec4<f32>,
    // the normal maps' scales: base, red, green, blue (track.rs nscale)
    nscale: vec4<f32>,
    // x how far off what it mirrors of the car's cube may be, 0 800 m (track.rs)
    cube: vec4<f32>,
};

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var t_iv: texture_3d<f32>;
@group(0) @binding(2) var s_clamp: sampler;
// layer 0 near map, 1 far cascade, 2 middle cascade, 3 the driven car's
// hero map (render.rs shadow_target_tex)
@group(0) @binding(3) var t_shadow: texture_depth_2d_array;
@group(0) @binding(4) var s_shadow: sampler_comparison;
@group(0) @binding(5) var t_lut: texture_3d<f32>;
@group(0) @binding(6) var t_pigment: texture_2d<f32>;
@group(0) @binding(7) var<storage, read> lamps: array<Lamp>;
@group(0) @binding(8) var<storage, read> lamp_cells: array<vec2<u32>>;
@group(0) @binding(9) var<storage, read> lamp_index: array<u32>;
// the game's cloud noise volume, 512x512x64, as 64 array slices
@group(0) @binding(10) var t_cloud: texture_2d_array<f32>;
@group(0) @binding(11) var s_cloud: sampler;
// content/weather/clouds/cirrus_layer: R streaky cirrus, G cirrocumulus, B veil
@group(0) @binding(12) var t_cirrus: texture_2d<f32>;
// content/weather/weather_map6: R cloud cover, B rain (clouds.rs)
@group(0) @binding(13) var t_weather: texture_2d<f32>;
// animated props' bone sets (track.rs TrackAnim); instance facing.y = slot + 1
@group(0) @binding(14) var<storage, read> track_bones: array<mat4x4<f32>>;
// the clouds' shadow on the ground around the eye (skyclouds.rs; the old
// sky's: fs_cloud_map)
@group(0) @binding(15) var t_cmap: texture_2d<f32>;
// the clear sky's panorama (fs_sky_atm): radiance, and what the air lets
// through; the round map of the game's clouds (skyclouds.rs): light, and how
// much sky they hide
@group(0) @binding(17) var t_pano_sky: texture_2d<f32>;
@group(0) @binding(18) var t_clouds: texture_2d<f32>;
// the dry line cars leave in the wet (rain.rs dry_map): per 1 m cell, how
// much drier than the rest of the track, wrapped at 256 cells
@group(0) @binding(16) var t_dry: texture_2d<f32>;
// the driven car's hero shadow map (render.rs hero_shadow_target)
@group(0) @binding(19) var t_shadow_hero: texture_depth_2d;
// the garages' and tunnels' own ambient light (boxprobe.rs)
@group(0) @binding(20) var t_box: texture_cube_array<f32>;
@group(0) @binding(21) var<storage, read> box_probes: array<BoxProbe>;
// the tracks' colour decals: their pictures, and the grid (decals.rs pack)
@group(0) @binding(22) var t_decal: texture_2d_array<f32>;
@group(0) @binding(23) var<storage, read> decals: array<vec4<f32>>;
// the height from which the sun is clear of the hills (hills.rs)
struct HillGrid {
    // x and z of the first cell, 1 / its size, cells a side (0: none)
    head: vec4<f32>,
    clear: array<f32>,
};
@group(0) @binding(24) var<storage, read> hills: HillGrid;
// what stands round the driven car, and in alpha how far off (probe.rs)
@group(0) @binding(25) var t_car: texture_cube<f32>;
// how much of the light round it a surface mirrors, by N.V and roughness: the
// game's own table (load.rs brdf_lut), one texel where there is none
@group(0) @binding(26) var t_brdf: texture_2d<f32>;
// the sky as surfaces mirror it, blurred level by level (skycube.rs)
@group(0) @binding(27) var t_skyc: texture_cube<f32>;
// the rubber on the road and where its water gathers (dyntrack.rs)
@group(0) @binding(28) var t_ground: texture_2d<f32>;
// the lamps' shadow maps (lampshadow.rs)
@group(0) @binding(29) var t_spots: texture_depth_2d_array;

@group(1) @binding(0) var<uniform> mat: TrackMat;
@group(1) @binding(1) var s_wrap: sampler;
@group(1) @binding(2) var t_base: texture_2d<f32>;
@group(1) @binding(3) var t_base_n: texture_2d<f32>;
@group(1) @binding(4) var t_base_r: texture_2d<f32>;
@group(1) @binding(5) var t_splat: texture_2d<f32>;
@group(1) @binding(6) var t_red: texture_2d<f32>;
@group(1) @binding(7) var t_red_n: texture_2d<f32>;
@group(1) @binding(8) var t_green: texture_2d<f32>;
@group(1) @binding(9) var t_green_n: texture_2d<f32>;
@group(1) @binding(10) var t_blue: texture_2d<f32>;
@group(1) @binding(11) var t_blue_n: texture_2d<f32>;
@group(1) @binding(12) var t_detail: texture_2d<f32>;
@group(1) @binding(13) var t_opacity: texture_2d<f32>;
@group(1) @binding(14) var t_ao: texture_2d<f32>;
// the layers' Detail masks (Red/Green/Blue_DetailMaskMap; white = none)
@group(1) @binding(15) var t_red_m: texture_2d<f32>;
@group(1) @binding(16) var t_green_m: texture_2d<f32>;
@group(1) @binding(17) var t_blue_m: texture_2d<f32>;
@group(1) @binding(18) var t_metal: texture_2d<f32>;
@group(1) @binding(19) var t_emis: texture_2d<f32>;

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) tangent: vec4<f32>,
    @location(4) bone_idx: vec4<f32>,
    @location(5) bone_wgt: vec4<f32>,
    @location(6) inst0: vec4<f32>,
    @location(7) inst1: vec4<f32>,
    @location(8) inst2: vec4<f32>,
    @location(9) inst3: vec4<f32>,
    @location(10) facing: vec4<f32>,
    // raw vertex colour (the engine stores colour / 255) and the second UV set
    @location(11) color: vec4<f32>,
    @location(12) uv1: vec2<f32>,
};

struct VsOut {
    // (render.rs prepass_invariant puts @invariant here on request)
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) tangent: vec4<f32>,
    @location(4) color: vec4<f32>,
    @location(5) uv1: vec2<f32>,
    // x = distance of the instance origin from the eye (grass fade)
    // w = trees: height in the mesh's bounds, remapped (Height_Remap*)
    @location(6) inst: vec4<f32>,
    // free-roam traffic: the car's body colour (rgb, w 1), w 0 = none;
    // trees: this one's colour variant
    @location(7) @interpolate(flat) tint: vec4<f32>,
    // free-roam traffic lamps (traffic_lamp): x FrontLights, y BackLights,
    // z indicator sides lit (1 B > 0.5, 2 the others), w 1 = any lit.
    // w 2: what sways, xyz from where it is to where it stands at rest, as
    // the shadow maps have it (`at_rest`). One for a whole triangle: a value
    // more to interpolate, in every pixel of the track, was 0.1 ms
    @location(8) @interpolate(flat) lamps: vec4<f32>,
    // the third and fourth UV set (far_uvs)
    @location(9) far: vec4<f32>,
};

/// Where this point stands at rest, for the shadow maps.
fn at_rest(in: VsOut) -> vec3<f32> {
    return select(in.world, in.world + in.lamps.xyz, in.lamps.w > 1.5);
}

/// The third and fourth UV set: in a rigid mesh's bone indices (load.rs).
fn far_uvs(in: VsIn) -> vec4<f32> {
    return select(in.bone_idx, vec4<f32>(0.0), dot(in.bone_wgt, vec4<f32>(1.0)) > 0.0001);
}

fn wind_ch(c: vec4<f32>, ch: f32, k: f32) -> f32 {
    let i = i32(ch + 0.5);
    if (i == 1) { return c.g * k; }
    if (i == 2) { return c.b * k; }
    if (i == 3) { return c.a * k; }
    if (i >= 4) { return k; }
    return c.r * k;
}

/// The vertex's height inside the mesh's bounds, optionally remapped.
fn mesh_height(in: VsIn) -> f32 {
    let hh = clamp((in.position.y - in.facing.z) / max(in.facing.w - in.facing.z, 0.001), 0.0, 1.0);
    if (mat.wind2.w > mat.wind2.z) {
        return clamp((hh - mat.wind2.z) / (mat.wind2.w - mat.wind2.z), 0.0, 1.0);
    }
    return hh;
}

fn wind_offset(in: VsIn, pos: vec3<f32>, t: f32) -> vec3<f32> {
    // the engine stores colour / 255; the masks are 0 / 1 bytes
    let col = clamp(in.color * 255.0, vec4<f32>(0.0), vec4<f32>(1.0));
    let weight = wind_ch(col, mat.wind0.x, mat.wind0.y);
    let phase = wind_ch(col, mat.wind0.z, mat.wind0.w);
    let flut = wind_ch(col, mat.wind1.x, mat.wind1.y);
    let hh = mesh_height(in);
    let hk = mat.wind2.x * (hh - 1.0) + 1.0;
    let w_main = hk * weight;
    let w_flut = hk * flut;
    let base = in.inst3.xyz;
    // the weather's wind (the game's frames: along +x in every one, strength
    // 0.2 on a clear day to 1, gusts 0.1 to 1, 0.75 and 0.25 always)
    // (var: naga cannot take the parts of a constant here)
    var wdir = vec3<f32>(1.0, 0.0, 0.0);
    // ⚠ What the game multiplies its strength by is not decoded: by eye, so
    // that the materials' intensities (80-300 for trees) give tens of cm on a
    // clear day. 0.0025 swung a tree crown ~1.5 m: with the formula's
    // per-vertex phase (stiffness) its two sides moved apart and the canopy
    // read as stretching, not swaying. (So it grows with the root of it.)
    let wind_strength = 0.00126 * sqrt(frame.wx[4].w * 5.0);
    let gust_strength = frame.wx[2].w;
    let gust_freq = 0.75;
    let dir_var = 0.25;
    let pi2 = 6.283185;
    let ph0 = phase * pi2;
    var sp = dot(base.xz, vec2<f32>(0.379, 0.523));
    sp = sp - round(sp / pi2) * pi2;
    let d = pos - base;
    let stiff = (1.0 - mat.wind1.z) * (d.y * 0.13 + dot(d.xz, vec2<f32>(0.31, 0.27)));
    // the wind's direction wanders
    let a = dir_var * (sin(sp * 0.11 + t * 0.149) * 0.6 + sin(t * 0.317 + 1.9) * 0.4);
    let sa = sin(a);
    let ca = cos(a);
    // gusts travel along the wind
    let g0 = dot(base.xz, wdir.xz) * 0.045;
    let gs = gust_freq * t - (g0 - round(g0 / pi2) * pi2);
    let gust = clamp((sin(gs) * 0.5 + sin(gs * 2.317 + 1.3) * 0.3 + sin(gs * 0.531 + 4.1) * 0.2) * 0.5 + 0.5, 0.0, 1.0);
    let g3 = gust * gust * gust;
    let amp = mat.wind1.w * wind_strength * (gust_strength * (g3 * 2.6 - 0.6) + 1.0);
    let p = ((sp + (ph0 + mat.wind2.y * t)) + stiff) + gust_strength * g3 * 2.0;
    let main = w_main * (sin(p) * 0.55 + sin(p * 0.731 + 1.3) * 0.45 + 0.35);
    let side = w_main * sin(p * 1.279 + 2.1) * 0.6;
    let fl = w_flut * (sin(p * 4.271) * 0.6 + sin(p * 6.913 + 1.7) * 0.4) * 0.25;
    // rotated wind direction and its side vector, as the engine builds them
    let dx = wdir.z * sa + wdir.x * ca;
    let dy = wdir.y * ca;
    let dz = -wdir.x * sa + wdir.z * ca;
    let px = wdir.z * ca - wdir.x * sa;
    let py = -wdir.y * sa;
    let pz = -wdir.x * ca - wdir.z * sa;
    let ox = amp * (px * side + dx * main + px * 0.5 * fl);
    let oz = amp * (pz * side + dz * main + pz * 0.5 * fl);
    let oy = amp * (py * side + dy * main + (py * 0.5 + 0.8) * fl) - (ox * ox + oz * oz) * 0.5;
    return vec3<f32>(ox, oy, oz);
}

/// A camera-facing card's (MeshLodData f20) vertex as the game's vertex
/// shaders turn it (0382bf10): world position, normal, tangent. It looks at
/// the eye's place, 1 and 3 by yaw only, 2 and 4 by pitch as well; 1 and 2 in
/// place of the copy's own rotation, 3 and 4 on top of it. A shadow pass turns
/// it along the sunlight.
fn facing_vertex(in: VsIn, face: f32) -> array<vec3<f32>, 3> {
    let origin = in.inst3.xyz;
    var lp = in.position;
    var ln = in.normal;
    var lt = in.tangent.xyz;
    if (face > 2.5) {
        let m3 = mat3x3<f32>(in.inst0.xyz, in.inst1.xyz, in.inst2.xyz);
        lp = m3 * lp;
        ln = normal_to_world(m3, ln);
        lt = m3 * lt;
    } else {
        lp = lp * max(vec3<f32>(length(in.inst0.xyz), length(in.inst1.xyz), length(in.inst2.xyz)), vec3<f32>(0.0001));
    }
    var to = frame.eye.xyz - origin;
    if (sun_view()) {
        to = view_ray(vec2<f32>(0.0));
    } else if (frame.debug.z < 1.5) {
        to = -view_ray(vec2<f32>(0.0));
    }
    // (above or below it: a quarter turn, atan2's own)
    let hz = length(to.xz);
    var y = vec2<f32>(1.0, 0.0);
    if (hz > 1e-6) {
        y = to.xz / hz;
    }
    let f = select(normalize(vec3<f32>(y.x * hz, to.y, y.y * hz) + vec3<f32>(0.0, 0.0, 1e-9)), vec3<f32>(y.x, 0.0, y.y), face < 1.5 || abs(face - 3.0) < 0.5);
    let r = vec3<f32>(y.y, 0.0, -y.x);
    let turn = mat3x3<f32>(r, cross(f, r), f);
    return array<vec3<f32>, 3>(turn * lp + origin, turn * ln, turn * lt);
}

/// The game's MATERIALID modulo 24: the number of this copy of a prop
/// (signals.rs numbers, 1 up in the matrix's [1].w). A mesh placed once is
/// number 2; a tree the terrain grows (cull.rs) goes by where it stands.
fn copy_number(in: VsIn) -> u32 {
    if (in.inst1.w > 0.5) {
        return u32(in.inst1.w + 0.5) - 1u;
    }
    if (all(in.inst3.xyz == vec3<f32>(0.0))) {
        return 2u;
    }
    let q = vec2<i32>(floor(in.inst3.xz * 4.0));
    let h = (bitcast<u32>(q.x) * 73856093u) ^ (bitcast<u32>(q.y) * 19349663u);
    return (h ^ (h >> 15u)) & 0xffffffu;
}

/// Whether this is a view along the sunlight: a shadow map's.
fn sun_view() -> bool {
    let m = frame.view_proj;
    return all(vec3<f32>(m[0].w, m[1].w, m[2].w) == vec3<f32>(0.0));
}

@vertex
fn vs_main(in: VsIn) -> VsOut {
    return vs_common(in);
}

fn vs_common(in: VsIn) -> VsOut {
    var out: VsOut;
    let world = mat4x4<f32>(in.inst0, in.inst1, in.inst2, in.inst3);
    var pos: vec3<f32>;
    var nrm: vec3<f32>;
    var tan: vec3<f32>;
    var tw = in.tangent.w;
    // What sways or moves by a clip stands at rest in the shadow maps, and
    // asks them where it stands at rest: the game draws all its casters again
    // every frame, ours are kept between frames, and what had moved on since
    // lay in its own old shadow, in patches.
    let still = sun_view();
    var rest = vec3<f32>(0.0);
    // Camera-facing cards (MeshLodData f20 = 1 on every card tree: cf1,
    // cf2, bb_3 ...). Left in their authored orientation they read as two
    // crossed flat photos - "split images". EVOVIEW_TRACK_FACING = 0 off, 1
    // along the view's direction, 2 toward the eye, as in the game.
    let face = select(0.0, in.facing.x, frame.debug.z > 0.5);
    if (face > 0.5) {
        let fv = facing_vertex(in, face);
        pos = fv[0];
        nrm = fv[1];
        tan = fv[2];
    } else {
        var lp = in.position;
        var ln = in.normal;
        var lt = in.tangent.xyz;
        // an animated prop: linear blend skinning with its instance's bone set
        let total = dot(in.bone_wgt, vec4<f32>(1.0));
        if (in.facing.y > 0.5 && total > 0.0001 && !still) {
            // facing.y = slot + 1, so slot = floor(facing.y - 0.5)
            let base = u32(in.facing.y - 0.5);
            let nb = arrayLength(&track_bones);
            var p = vec3<f32>(0.0);
            var n = vec3<f32>(0.0);
            var t = vec3<f32>(0.0);
            for (var k = 0u; k < 4u; k = k + 1u) {
                let w = in.bone_wgt[k];
                if (w <= 0.0) { continue; }
                let bi = base + u32(max(in.bone_idx[k], 0.0));
                if (bi >= nb) { continue; }
                let m = track_bones[bi];
                p = p + (m * vec4<f32>(in.position, 1.0)).xyz * w;
                n = n + (m * vec4<f32>(in.normal, 0.0)).xyz * w;
                t = t + (m * vec4<f32>(in.tangent.xyz, 0.0)).xyz * w;
            }
            lp = p / total;
            ln = n / total;
            lt = t / total;
            rest = (world * vec4<f32>(in.position - lp, 0.0)).xyz;
        }
        pos = (world * vec4<f32>(lp, 1.0)).xyz;
        let m3 = mat3x3<f32>(world[0].xyz, world[1].xyz, world[2].xyz);
        nrm = normal_to_world(m3, ln);
        tan = m3 * lt;
        tw = tangent_w_to_world(m3, tw);
    }
    // vegetation wind (MaterialData.windable, extra.w bit 3): the game's
    // MaterialVS wind (exe vertex shader 0x034a96e0, lifted). Per material:
    // weight / phase / flutter from a vertex-colour channel (0-3 r g b a,
    // 4 constant only) x constant, stiffness, intensity, frequency, height
    // falloff over the mesh's own height (instance row 18/19). Globals the
    // weather would set (strength, gusts, direction wander) are fixed here.
    if ((u32(mat.extra.w + 0.5) & 8u) != 0u && !still) {
        let sway = wind_offset(in, pos, frame.clouds3.x);
        pos = pos + sway;
        rest = rest - sway;
    }
    out.world = pos;
    if ((in.facing.y > 0.5 || (u32(mat.extra.w + 0.5) & 8u) != 0u) && !still) {
        out.lamps = vec4<f32>(rest, 2.0);
    }
    out.normal = nrm;
    out.uv = in.uv;
    out.tangent = vec4<f32>(tan, tw);
    out.color = in.color;
    out.far = far_uvs(in);
    out.uv1 = in.uv1;
    // y: the instance's LOD dither-out amount (cull.rs, matrix [0][3])
    // z: the placement's handedness (a mirrored instance turns its winding,
    // and with it front_facing, inside out)
    let hand = select(-1.0, 1.0, dot(cross(in.inst0.xyz, in.inst1.xyz), in.inst2.xyz) >= 0.0);
    out.inst = vec4<f32>(length(in.inst3.xyz - frame.eye.xyz), in.inst0.w, hand, 0.0);
    if (mat.gi.w > 0.5) {
        out.inst.w = mesh_height(in);
        // by the tree's number: the same in every LOD
        out.tint = vec4<f32>(mat.vars[copy_number(in) & 7u].rgb, 0.0);
    }
    // a prop's colour: which of the eight, and which of its mask's channels
    if (mat.maps.z > 0.0) {
        let id = copy_number(in);
        out.tint = vec4<f32>(mat.vars[id & 7u].rgb, f32(id % 3u) * 0.125);
    }
    // free-roam traffic (render.rs): the body colour in instance row 18/19,
    // z = 1 + r, w = g and b in 12 bits each (TrafficVehicleMaterial only,
    // extra.w bit 7: elsewhere those floats are the wind's)
    if ((u32(mat.extra.w + 0.5) & 128u) != 0u && in.facing.z >= 1.0) {
        let g = floor(in.facing.w / 4096.0);
        out.tint = vec4<f32>(in.facing.z - 1.0, g / 4095.0, (in.facing.w - g * 4096.0) / 4095.0, 1.0);
    }
    // its lamps: instance row 16 = minus traffic.rs LAMP_* bits (negative,
    // so never a camera-facing code). The game's runtime FrontLights /
    // BackLights values are not known: on = 1, tail = 0.25 (x 4 in the
    // shader = the colour once), brake = 1
    if ((u32(mat.extra.w + 0.5) & 128u) != 0u && in.facing.x < -0.5) {
        let b = u32(-in.facing.x + 0.5);
        let back = max(select(0.0, 0.25, (b & 2u) != 0u), select(0.0, 1.0, (b & 4u) != 0u));
        out.lamps = vec4<f32>(select(0.0, 1.0, (b & 1u) != 0u), back, f32((b >> 3u) & 3u), 1.0);
    }
    out.clip = frame.view_proj * vec4<f32>(pos, 1.0);
    return out;
}

// ------------------------------------------------------ grass carpet ----
// track.rs CarpetPipes: the carpet's depth pass carries only what its
// discards read (uv, uv1, inst), a third of vs_main's outputs - the blades
// are hundreds of thousands of thin triangles, and their setup cost scaled
// with the outputs. Both carpet passes place the vertex through the same
// carpet_world() with an invariant position, so depth Equal holds.

struct CarpetPre {
    @invariant @builtin(position) clip: vec4<f32>,
    @location(2) uv: vec2<f32>,
    @location(5) uv1: vec2<f32>,
    @location(6) inst: vec4<f32>,
};

struct VsOutI {
    @invariant @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) tangent: vec4<f32>,
    @location(4) color: vec4<f32>,
    @location(5) uv1: vec2<f32>,
    @location(6) inst: vec4<f32>,
    @location(7) @interpolate(flat) tint: vec4<f32>,
    // (VsOut's: never lit here, but it sways)
    @location(8) @interpolate(flat) lamps: vec4<f32>,
    // the third and fourth UV set (far_uvs)
    @location(9) far: vec4<f32>,
};

/// vs_main's world position for an unskinned instance (the carpet's tufts),
/// and from there to where it stands at rest
fn carpet_world(in: VsIn) -> array<vec3<f32>, 2> {
    var pos: vec3<f32>;
    let face = select(0.0, in.facing.x, frame.debug.z > 0.5);
    if (face > 0.5) {
        pos = facing_vertex(in, face)[0];
    } else {
        let world = mat4x4<f32>(in.inst0, in.inst1, in.inst2, in.inst3);
        pos = (world * vec4<f32>(in.position, 1.0)).xyz;
    }
    if ((u32(mat.extra.w + 0.5) & 8u) != 0u) {
        let sway = wind_offset(in, pos, frame.clouds3.x);
        return array<vec3<f32>, 2>(pos + sway, -sway);
    }
    return array<vec3<f32>, 2>(pos, vec3<f32>(0.0));
}

fn carpet_inst(in: VsIn) -> vec4<f32> {
    let hand = select(-1.0, 1.0, dot(cross(in.inst0.xyz, in.inst1.xyz), in.inst2.xyz) >= 0.0);
    return vec4<f32>(length(in.inst3.xyz - frame.eye.xyz), in.inst0.w, hand, 0.0);
}

@vertex
fn vs_carpet_pre(in: VsIn) -> CarpetPre {
    var out: CarpetPre;
    out.clip = frame.view_proj * vec4<f32>(carpet_world(in)[0], 1.0);
    out.uv = in.uv;
    out.uv1 = in.uv1;
    out.inst = carpet_inst(in);
    return out;
}

/// vs_main for an unskinned instance with no body colour, the position
/// through carpet_world() (the wind once, not twice)
@vertex
fn vs_carpet(in: VsIn) -> VsOutI {
    var out: VsOutI;
    let cw = carpet_world(in);
    let pos = cw[0];
    out.lamps = vec4<f32>(cw[1], 2.0);
    let face = select(0.0, in.facing.x, frame.debug.z > 0.5);
    if (face > 0.5) {
        let fv = facing_vertex(in, face);
        out.normal = fv[1];
        out.tangent = vec4<f32>(fv[2], in.tangent.w);
    } else {
        let m3 = mat3x3<f32>(in.inst0.xyz, in.inst1.xyz, in.inst2.xyz);
        out.normal = normal_to_world(m3, in.normal);
        out.tangent = vec4<f32>(m3 * in.tangent.xyz, tangent_w_to_world(m3, in.tangent.w));
    }
    out.world = pos;
    out.uv = in.uv;
    out.color = in.color;
    out.uv1 = in.uv1;
    out.inst = carpet_inst(in);
    out.clip = frame.view_proj * vec4<f32>(pos, 1.0);
    return out;
}

// ---------------------------------------------------- motion vectors ----
// track.rs draw_motion: the animated props (TrackAnim bones) and the
// wind-swayed vegetation drawn again into motion.rs's target, from this and
// last frame's bone sets and wind clock. Everything else on the track is
// static: motion.wgsl's camera pass covers it.

struct MvU {
    // this frame's and last frame's unjittered world -> clip
    vp: mat4x4<f32>,
    prev_vp: mat4x4<f32>,
    // render w, h, 1/w, 1/h
    rsize: vec4<f32>,
    // x last frame's clock (the wind's frame.clouds3.x), y how far from the
    // eye swaying vegetation gets vectors (m)
    misc: vec4<f32>,
};
@group(2) @binding(0) var<uniform> mvu: MvU;
@group(2) @binding(1) var t_mv_depth: MV_DEPTH;
@group(2) @binding(2) var<storage, read> prev_track_bones: array<mat4x4<f32>>;

struct MvVs {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) prev_world: vec3<f32>,
};

// vs_main's skinning, position only, with this or last frame's bone sets
fn skin_pos(in: VsIn, prev: bool) -> vec3<f32> {
    let total = dot(in.bone_wgt, vec4<f32>(1.0));
    if (in.facing.y < 0.5 || total <= 0.0001) {
        return in.position;
    }
    let base = u32(in.facing.y - 0.5);
    let nb = arrayLength(&track_bones);
    var p = vec3<f32>(0.0);
    for (var k = 0u; k < 4u; k = k + 1u) {
        let w = in.bone_wgt[k];
        if (w <= 0.0) { continue; }
        let bi = base + u32(max(in.bone_idx[k], 0.0));
        if (bi >= nb) { continue; }
        var m = track_bones[bi];
        if (prev) {
            m = prev_track_bones[bi];
        }
        p = p + (m * vec4<f32>(in.position, 1.0)).xyz * w;
    }
    return p / total;
}

@vertex
fn vs_motion(in: VsIn) -> MvVs {
    var o: MvVs;
    // vegetation past the range sways well under a pixel a frame: dropped
    // before any of the work (a degenerate, clipped triangle)
    if (in.facing.y < 0.5 && length(in.inst3.xyz - frame.eye.xyz) > mvu.misc.y) {
        o.clip = vec4<f32>(0.0, 0.0, -1.0, 1.0);
        return o;
    }
    let world = mat4x4<f32>(in.inst0, in.inst1, in.inst2, in.inst3);
    var pos: vec3<f32>;
    var prev: vec3<f32>;
    let face = select(0.0, in.facing.x, frame.debug.z > 0.5);
    if (face > 0.5) {
        // (turned with the camera: treated as static, as the camera pass does)
        pos = facing_vertex(in, face)[0];
        prev = pos;
    } else {
        pos = (world * vec4<f32>(skin_pos(in, false), 1.0)).xyz;
        prev = (world * vec4<f32>(skin_pos(in, true), 1.0)).xyz;
    }
    if ((u32(mat.extra.w + 0.5) & 8u) != 0u) {
        pos = pos + wind_offset(in, pos, frame.clouds3.x);
        prev = prev + wind_offset(in, prev, mvu.misc.x);
    }
    o.world = pos;
    o.prev_world = prev;
    o.clip = frame.view_proj * vec4<f32>(pos, 1.0);
    return o;
}

fn mv_px(m: mat4x4<f32>, w: vec3<f32>) -> vec3<f32> {
    let c = m * vec4<f32>(w, 1.0);
    let ndc = c.xy / max(c.w, 1e-6);
    return vec3<f32>((ndc * vec2<f32>(0.5, -0.5) + 0.5) * mvu.rsize.xy, c.w);
}

fn mv_value(in: MvVs) -> vec4<f32> {
    // only where this surface is what the main pass kept (as motion.wgsl
    // fs_obj: the depth buffer's point lies on it; leaf holes fail)
    let p = vec2<i32>(in.clip.xy);
    let mx = vec2<i32>(i32(mvu.rsize.x) - 1, i32(mvu.rsize.y) - 1);
    let d = textureLoad(t_mv_depth, clamp(p, vec2<i32>(0), mx), 0);
    let uv = (vec2<f32>(p) + 0.5) * mvu.rsize.zw;
    let wd4 = frame.inv_view_proj * vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, min(d, 0.9999999), 1.0);
    let dist = length(in.world - frame.eye.xyz);
    if (abs(length(wd4.xyz / wd4.w - frame.eye.xyz) - dist) > 0.01 * dist + 0.02) {
        discard;
    }
    let now = mv_px(mvu.vp, in.world);
    let was = mv_px(mvu.prev_vp, in.prev_world);
    // w 0: scenery with exact vectors, not a car (TAA's car handling)
    return vec4<f32>(was.xy - now.xy, min(max(was.z, 0.0), 60000.0), 0.0);
}

@fragment
fn fs_motion(in: MvVs) -> @location(0) vec4<f32> {
    return mv_value(in);
}

struct MvRg {
    @location(0) mv: vec4<f32>,
    @location(1) rg: vec2<f32>,
};

// with DLSS / FSR's RG16F copy
@fragment
fn fs_motion_rg(in: MvVs) -> MvRg {
    let v = mv_value(in);
    return MvRg(v, v.xy);
}

const PI: f32 = 3.14159265359;

// ------------------------------------------------------------------ sky ----

fn hg(mu: f32, g: f32) -> f32 {
    let g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * mu, 1e-4), 1.5));
}

/// Clear daytime sky radiance along `d`, without the sun disc. Deliberately
/// cheap: a Rayleigh-ish zenith-to-horizon gradient whose horizon whitens with
/// the haze, plus a Mie glow around the sun. Scaled by haze.w.
fn sky_radiance_old(d: vec3<f32>) -> vec3<f32> {
    let sun = frame.sun.xyz;
    let y = clamp(d.y, -1.0, 1.0);
    let up = max(y, 0.0);
    // ⚠ Was (0.16, 0.30, 0.62) reaching full strength a few degrees up, so
    // the whole dome read as one pale band. The game's own track previews
    // run from a pale horizon (~185, 210, 230 sRGB) to a much deeper blue
    // overhead (Spa / Monza ~110, 150, 190). Deeper zenith, slower gradient.
    let zenith = vec3<f32>(0.035, 0.17, 0.50) * frame.sky[2].rgb / vec3<f32>(0.38, 0.56, 0.92);
    let horizon = vec3<f32>(0.46, 0.60, 0.74) * frame.sky[3].rgb / vec3<f32>(0.78, 0.82, 0.88);
    var c = mix(horizon, zenith, pow(up, 0.5));
    // below the horizon the sky fades to the haze colour, never to black
    c = select(c, horizon * mix(1.0, 0.82, clamp(-y * 3.0, 0.0, 1.0)), y < 0.0);
    let mu = dot(d, sun);
    // sun-side brightening (Mie forward scatter) and a mild anti-sun Rayleigh lobe
    // (the broad lobe was 0.35: it whitened the whole dome, paler than the
    // previews' deep blue overhead)
    let mie = hg(mu, 0.78) * 0.55 + hg(mu, 0.2) * 0.12;
    c += frame.sun_color.rgb * frame.sky[0].w * mie * (0.35 + 0.65 * (1.0 - up));
    // the low sun warms the horizon band
    let low = 1.0 - clamp(sun.y * 2.5, 0.0, 1.0);
    c *= mix(vec3<f32>(1.0), vec3<f32>(1.08, 0.96, 0.82), low * (1.0 - up));
    return c * frame.haze.w;
}

// --------------------------------------------------- physical sky ----
//
// The game's atmosphere (compute 05199eb0 and 051982e0, constants from two
// frame captures' atmosphericSettings), in its units: 1 = 20000 lux. Lengths
// in km. Haze is the clear air's x turbidity squared (3 x 3), its phase a
// table (phaseFunctionLUT) that falls off with the angle, not the usual
// Henyey-Greenstein; and every point is also lit by the sky around it.
// Within 3 % of the captured sky cubemap in green and blue; its red is 5-10 %
// higher (thin cirrus, which is drawn apart here). The weather's haze, its
// greyer air and the light above it are in frame.wx (skyamb.rs Air).

const ATM_R0: f32 = 6371.0;
const ATM_R1: f32 = 6471.0;
const ATM_OZ: vec3<f32> = vec3<f32>(0.0004550002, 0.0013167, 0.00005950036);
const ATM_MIE_S: f32 = 0.003996;
const ATM_MIE_E: f32 = 0.0037;
// the air lifts the sun by this (the game: 0.022, 0.027, 0.030 for r, g, b)
const ATM_REFR: vec3<f32> = vec3<f32>(0.022, 0.027, 0.030);

/// Air and haze at `h` km, relative to the ground's.
fn atm_dens(h: f32) -> vec2<f32> {
    return exp(-max(h, 0.0) / vec2<f32>(8.4, 1.5)) * vec2<f32>(1.0, frame.wx[0].w);
}

/// Distance from radius `r`, cosine of the zenith angle `mu`, out to the
/// sphere of radius `rad`.
fn atm_far(r: f32, mu: f32, rad: f32) -> f32 {
    let b = r * mu;
    return -b + sqrt(max(b * b - (r - rad) * (r + rad), 0.0));
}

/// Sunlight reaching radius `r`, cosine-zenith of the (lifted) sun `mus`, for
/// each colour its own: the game's march, 0.5 km and growing by 1.3 until it
/// leaves the air. (The game marches on through the ground, in its densest
/// air: black.)
fn atm_sun_tr(r: f32, mus: vec3<f32>) -> vec3<f32> {
    let sees = vec3<f32>(1.0) - vec3<f32>(mus < vec3<f32>(0.0))
             * vec3<f32>(r * r * (vec3<f32>(1.0) - mus * mus) < vec3<f32>(ATM_R0 * ATM_R0));
    if (max(sees.x, max(sees.y, sees.z)) < 0.5) {
        return vec3<f32>(0.0);
    }
    var od = vec3<f32>(0.0);
    var t = 0.0;
    var ds = 0.5;
    for (var i = 0; i < 24; i = i + 1) {
        let h = max(sqrt(max(r * r + t * t + 2.0 * r * t * mus, vec3<f32>(0.0))) - ATM_R0, vec3<f32>(0.0));
        let q = clamp(abs(h - 24.0) * 0.04, vec3<f32>(0.0), vec3<f32>(1.0));
        od += (frame.wx[0].rgb * exp(-h / 8.4) + frame.wx[0].w * ATM_MIE_E * exp(-h / 1.5) + ATM_OZ * (1.0 - q * q * (3.0 - 2.0 * q))) * ds;
        t += ds;
        ds *= 1.3;
        if (h.x > 60.0 && mus.x > 0.0) {
            break;
        }
    }
    return frame.wx[3].rgb * exp(-od) * sees;
}

/// The haze's phase x 4 pi: a fit to the game's table (log within 0.15, the
/// first degree round the sun aside), x = sqrt(angle / pi).
fn atm_phase_mie(nu: f32) -> f32 {
    let x = sqrt(acos(nu) / PI);
    return exp(((((((448.735 * x - 1857.414) * x + 2968.6325) * x - 2274.1432) * x + 843.8686) * x
                - 133.9555) * x - 1.8837) * x + 4.4072);
}

/// The sky's own light round `d`, blurred: the game mixes three levels of
/// its sky cube (0.7 toward d, 0.3 from behind); here the sky's harmonics
/// (frame.amb, skyamb.rs: x 1.75, signs turned). Those cannot hold the pale
/// band round the horizon: on a sky cube out of the game the blurred levels
/// are 1.15 times them there and 0.75 times overhead. (A dull sky has no band.)
fn atm_ambient(d: vec3<f32>) -> vec3<f32> {
    let c = frame.amb[0].rgb * 0.282095;
    let l = (frame.amb[1].rgb * -d.y + frame.amb[2].rgb * d.z + frame.amb[3].rgb * -d.x) * 0.488603;
    return (max(c + l, vec3<f32>(0.0)) * 0.7 + max(c - l, vec3<f32>(0.0)) * 0.3) / 1.75
         * mix(1.15 - 0.4 * smoothstep(0.1, 0.9, d.y), 1.0, frame.atm2.w);
}

/// Clear sky radiance along `d` for the sun toward `sun`: the game's view
/// march (05199eb0). The sunlight at a point is over a round earth, but the
/// air's density goes by the height over a FLAT one: along the horizon the
/// haze stays at its ground density to the end, and the light round a low sun
/// comes through more of it. ⚠ It was by the true height: green and blue
/// near the setting sun came out up to 1.5x the game's, a pale sunset.
/// a: how much of what is behind comes through.
fn atmosphere(d: vec3<f32>, sun: vec3<f32>) -> vec4<f32> {
    // (the eye's height in the world: skyamb.rs set_eye)
    let eye = frame.high_sun[2].w;
    let r0 = ATM_R0 + eye;
    // (below the horizon: the horizon's)
    let dy = max(d.y, 0.0);
    let tmax = atm_far(r0, dy, ATM_R1);
    let nu = clamp(dot(d, sun), -1.0, 1.0);
    let ph_r = ((nu * 0.8 + 0.5) * nu + 1.2) * 0.785398;
    let ph_m = atm_phase_mie(nu);
    let amb = atm_ambient(d);
    // a dull day's air scatters that much less sun (skyGloominess)
    let gloom = frame.wx[1].x;
    let ray = frame.wx[0].rgb;
    let up_r = normalize(sun + vec3<f32>(0.0, ATM_REFR.x, 0.0));
    let up_g = normalize(sun + vec3<f32>(0.0, ATM_REFR.y, 0.0));
    let up_b = normalize(sun + vec3<f32>(0.0, ATM_REFR.z, 0.0));
    let dir = normalize(vec3<f32>(d.x, dy, d.z) + vec3<f32>(0.0, 1e-5, 0.0));
    var l = vec3<f32>(0.0);
    var tr = vec3<f32>(1.0);
    let n = 24;
    for (var i = 0; i < n; i = i + 1) {
        let f0 = f32(i) / f32(n);
        let f1 = f32(i + 1) / f32(n);
        let t = tmax * (f0 * f0 + f1 * f1) * 0.5;
        let dt = tmax * (f1 * f1 - f0 * f0);
        let p = vec3<f32>(0.0, r0, 0.0) + dir * t;
        let rr = length(p);
        let den = atm_dens(eye + dir.y * t);
        let pn = p / rr;
        let su = atm_sun_tr(rr, vec3<f32>(dot(pn, up_r), dot(pn, up_g), dot(pn, up_b))) * gloom / (4.0 * PI);
        let src = ATM_MIE_S * den.y * (ph_m * su + amb) + ray * (den.x * ph_r) * (su + amb);
        let e = ray * den.x + vec3<f32>(ATM_MIE_E * den.y);
        let st = exp(-e * dt);
        l += tr * src * (vec3<f32>(1.0) - st) / max(e, vec3<f32>(1e-9));
        tr *= st;
    }
    return vec4<f32>(l, dot(tr, vec3<f32>(0.2126, 0.7152, 0.0722)));
}

/// What of the light beyond the air comes through along `d`, each colour its
/// own (the end of `atmosphere`'s march, whose density goes by a flat height:
/// a closed form): low stars are orange, as the game's sky draws them.
fn air_through(d: vec3<f32>) -> vec3<f32> {
    let dy = max(d.y, 1e-4);
    let eye = frame.high_sun[2].w;
    let far = dy * atm_far(ATM_R0 + eye, dy, ATM_R1);
    let here = atm_dens(eye);
    let od = frame.wx[0].rgb * (8.4 * here.x * (1.0 - exp(-far / 8.4))) + ATM_MIE_E * here.y * (1.5 * (1.0 - exp(-far / 1.5)));
    return exp(-od / dy);
}

/// The clear sky in evoview's units: the atmosphere for the light above it,
/// the sun's or the moon's (sky.rs light_above). a: what the air lets through.
fn sky_physical(d: vec3<f32>) -> vec4<f32> {
    return atmosphere(d, frame.atm.xyz) * vec4<f32>(vec3<f32>(frame.atm2.y), 1.0);
}

const PANO_LO: f32 = -0.1;
const PANO_SPAN: f32 = 1.6707963;

/// Panorama uv of direction `d` (track.rs SkyPano) in a panorama `hgt`
/// texels high (kept off the top and bottom rows' outer halves: the
/// sampler repeats).
fn pano_uv(d: vec3<f32>, hgt: f32) -> vec2<f32> {
    let el = asin(clamp(d.y, -1.0, 1.0));
    let v = sqrt(clamp((el - PANO_LO) / PANO_SPAN, 0.0, 1.0));
    let u = atan2(d.x, d.z) / (2.0 * PI) + 0.5;
    return vec2<f32>(u, clamp(1.0 - v, 0.5 / hgt, 1.0 - 0.5 / hgt));
}

fn pano_dir(uv: vec2<f32>) -> vec3<f32> {
    let v = 1.0 - uv.y;
    let el = v * v * PANO_SPAN + PANO_LO;
    let az = (uv.x - 0.5) * 2.0 * PI;
    return vec3<f32>(cos(el) * sin(az), sin(el), cos(el) * cos(az));
}

fn sky_radiance(d: vec3<f32>) -> vec3<f32> {
    if (frame.atm.w > 0.5) {
        return textureSampleLevel(t_pano_sky, s_cloud, pano_uv(d, f32(textureDimensions(t_pano_sky).y)), 0.0).rgb;
    }
    return sky_radiance_old(d);
}

/// Where direction `d` is on the round cloud map (skyclouds.rs).
fn cloud_uv(d: vec3<f32>) -> vec2<f32> {
    return d.xz / (1.0 + max(d.y, 0.0)) * 0.5 + 0.5;
}

/// The game's clouds over the sky `c` along `d` (its sky shader 042c87b0): `out` is
/// what the air lets through, `lod` which of the map's sizes.
fn clouded(c: vec3<f32>, d: vec3<f32>, out: f32, lod: f32) -> vec3<f32> {
    if (d.y <= 0.0) {
        return c;
    }
    let cl = textureSampleLevel(t_clouds, s_clamp, cloud_uv(d), lod);
    return mix(c, cl.rgb * frame.atm2.y + 0.15 * out * c, cl.a);
}

/// One texel of the clear-sky panorama.
@fragment
fn fs_sky_atm(in: SkyOut) -> @location(0) vec4<f32> {
    let uv = vec2<f32>(in.ndc.x * 0.5 + 0.5, 0.5 - in.ndc.y * 0.5);
    return sky_physical(pano_dir(uv));
}

struct CubeOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) @interpolate(flat) face: u32,
};

@vertex
fn vs_sky_cube(@builtin(vertex_index) i: u32, @builtin(instance_index) face: u32) -> CubeOut {
    return CubeOut(vec4<f32>(f32(i32(i & 1u) * 4 - 1), f32(i32(i >> 1u) * 4 - 1), 0.0, 1.0), face);
}

/// One texel of the sky's cube (skycube.rs): the air and the clouds, no disc,
/// black below the horizon. As the game's cubes its z is turned over.
@fragment
fn fs_sky_cube(in: CubeOut) -> @location(0) vec4<f32> {
    let p = in.clip.xy / 128.0 - 1.0;
    var d: vec3<f32>;
    switch in.face {
        case 0u: { d = vec3<f32>(1.0, -p.y, p.x); }
        case 1u: { d = vec3<f32>(-1.0, -p.y, -p.x); }
        case 2u: { d = vec3<f32>(p.x, 1.0, -p.y); }
        case 3u: { d = vec3<f32>(p.x, -1.0, p.y); }
        case 4u: { d = vec3<f32>(p.x, -p.y, -1.0); }
        default: { d = vec3<f32>(-p.x, -p.y, 1.0); }
    }
    if (d.y <= 0.0) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }
    d = normalize(d);
    let s = textureSampleLevel(t_pano_sky, s_cloud, pano_uv(d, f32(textureDimensions(t_pano_sky).y)), 0.0);
    return vec4<f32>(clouded(s.rgb, d, s.a, 0.0), 1.0);
}

/// The sky a surface of roughness `r` mirrors along `d`
/// (globalProbeRoughnessToLodScale 1).
fn sky_mirror(d: vec3<f32>, r: f32) -> vec3<f32> {
    return textureSampleLevel(t_skyc, s_clamp, vec3<f32>(d.x, d.y, -d.z), 6.0 * r * (2.0 - r)).rgb;
}

/// The number of the clouds' noise: the frame's.
fn cloud_frame() -> u32 {
    return u32(frame.haze2.w);
}

/// The air in a mirror: the game's materials and its sky work it out there
/// themselves (0406a4c0, 038af910: cheapFogParams), a much thinner one with
/// one grey light, whatever the direction, but for the sun's side. (light,
/// what comes through) wx[1].w: 1 + the light of the sky straight up, the
/// first texel of the game's sunlight table, where its shaders look it up.
/// 0.05 / 80 of the track's own densities, the scatter's 0.4 and 0.5: the
/// exe's defaults for mirrors, beside the 0.85 / 60 a frame capture has.
fn mirror_fog(e: vec3<f32>, d: vec3<f32>, dist: f32) -> vec4<f32> {
    let y1 = e.y + d.y * dist;
    // (skyfog.rs has the densities a hundredth)
    let od = 100.0 * (2.0 * frame.wx[6].x * dist * fog_layer(e.y, y1, frame.wx[6].y, 50.0)
           + frame.wx[5].x * max(dist - frame.wx[5].y, 0.0) * fog_layer(e.y, y1, frame.wx[5].z, max(frame.wx[5].w, 1.0)));
    let t = exp(-od * 0.05 / 80.0);
    let sun = vec3<f32>(frame.wx[8].w, frame.wx[9].w, frame.wx[10].w);
    let hg = 0.84 * pow(max(1.16 - 0.8 * dot(d, sun), 1e-2), -1.5);
    let l = (frame.wx[1].w - 1.0) * frame.wx[12].w * 8.0 * mix(1.0, hg, 0.5) * (1.0 - t);
    // redder by a low sun (red_booster_cheap_fog_by_sunelevation.curve)
    let z = degrees(acos(clamp(sun.y, -1.0, 1.0)));
    let red = select(select(select(1.0, 2.5 - (z - 95.0) / 7.0 * 1.5, z > 95.0), 2.0 + (z - 90.0) * 0.1, z > 90.0 && z <= 95.0),
                     1.0 + (z - 83.0) / 7.0, z > 83.0 && z <= 90.0);
    return vec4<f32>(l * select(red, 1.0, z >= 102.0), l, l, t);
}

/// Haze between the eye and `p`: (transmittance, inscattered radiance).
/// Height-falloff exponential fog, integrated analytically along the ray.
fn haze(p: vec3<f32>) -> vec4<f32> {
    let e = frame.eye.xyz;
    let dv = p - e;
    let dist = length(dv);
    let dir = dv / max(dist, 1e-3);
    if (frame.wx[1].y > 0.5) {
        // the game's air: here, or over the finished picture (skyfog.rs),
        // which knows the depth behind a pane and not the pane's own
        if (frame.wx[1].w < 0.5 && (u32(mat.extra.w + 0.5) & 64u) == 0u) {
            return vec4<f32>(0.0, 0.0, 0.0, 1.0);
        }
        var f: vec4<f32>;
        if (abs(frame.lod.z - 1.0) < 0.5) {
            f = mirror_fog(e, dir, dist);
        } else {
            f = game_fog(e, dir, dist, dist, false);
        }
        return vec4<f32>(f.rgb / max(1.0 - f.a, 1e-4), f.a);
    }
    let k = 1.0 / max(frame.haze.y, 1.0);
    let h0 = e.y - frame.haze.z;
    let dh = dv.y;
    // integral of exp(-k h) along the segment, divided by its length
    var avg = exp(-k * h0);
    if (abs(dh) > 0.01) {
        avg = (exp(-k * h0) - exp(-k * (h0 + dh))) / (k * dh);
    }
    // no haze nearer than the track's start distance
    let od = frame.haze.x * min(avg, 4.0) * max(dist - frame.haze2.x, 0.0);
    let t = exp(-od);
    if (t > 0.995) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }
    // inscatter colour: what the sky looks like just above the horizon in this
    // direction, so distant hills melt into the sky rather than into grey
    let hd = normalize(vec3<f32>(dir.x, max(dir.y, 0.0) * 0.35 + 0.04, dir.z));
    // the haze itself is whiter than the sky behind it (Mie, not Rayleigh)
    var ins: vec3<f32>;
    if (frame.atm.w <= 0.5) {
        ins = mix(sky_radiance(hd), vec3<f32>(0.78, 0.80, 0.82) * frame.haze.w, 0.35);
    } else {
        // the physical sky's own horizon, a little whiter (aerosol): warm
        // toward a low sun, blue away from it, dim at dusk - the constant
        // grey stayed noon-grey at every hour
        // (⚠ the whitening is by eye. In the ray's own direction and no
        // brighter: read 2 degrees up, dusk's far hills outshone the sky
        // behind them)
        let hz = sky_radiance(normalize(vec3<f32>(dir.x, max(dir.y, 0.004), dir.z)));
        ins = mix(hz, vec3<f32>(dot(hz, vec3<f32>(0.2126, 0.7152, 0.0722))), 0.3);
    }
    return vec4<f32>(ins, t);
}

/// The one place colour leaves the HDR domain; nothing else in this file
/// calls aces().
// ⚠ Kept identical to tonemap() in shader.wgsl (the lead owns it): the two
// pipelines must grade the same or cars and track disagree on one screen.
fn tonemap(c: vec3<f32>) -> vec3<f32> {
    // HDR pipeline (render.rs HDR): exposed linear light, tonemapped once in
    // the post pass
    if (frame.grade.y > 1.5) {
        return hdr_out(c * frame.grade.x);
    }
    if (frame.grade.y < 0.5) {
        return aces(c);
    }
    let x = max(c * frame.grade.x, vec3<f32>(0.0));
    var uvw = clamp((log2(x + vec3<f32>(0.0009765625)) + vec3<f32>(10.0)) / 16.0,
                    vec3<f32>(0.0), vec3<f32>(1.0));
    uvw = uvw * (31.0 / 32.0) + vec3<f32>(0.5 / 32.0);
    uvw.z = (uvw.z + frame.grade.z) * 0.5;
    return textureSampleLevel(t_lut, s_clamp, uvw, 0.0).rgb;
}

fn aces(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51; let b = 0.03; let c = 2.43; let d = 0.59; let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3<f32>(0.0), vec3<f32>(1.0));
}

// ------------------------------------------------------------- shadow ----

/// The game's sun-shadow filter (shadow resolve 033e0fd0): a 5x5 tent as 9
/// bilinear compare taps (Castano's optimised PCF), weights over 144.
fn pcf5(uv: vec2<f32>, z: f32, layer: i32) -> f32 {
    let dim = f32(textureDimensions(t_shadow).x);
    let inv = 1.0 / dim;
    let p = uv * dim + 0.5;
    let b = floor(p);
    let s = p.x - b.x;
    let t = p.y - b.y;
    let uw = vec3<f32>(4.0 - 3.0 * s, 7.0, 1.0 + 3.0 * s);
    let uo = vec3<f32>((3.0 - 2.0 * s) / uw.x - 2.0, (3.0 + s) / 7.0, s / uw.z + 2.0);
    let vw = vec3<f32>(4.0 - 3.0 * t, 7.0, 1.0 + 3.0 * t);
    let vo = vec3<f32>((3.0 - 2.0 * t) / vw.x - 2.0, (3.0 + t) / 7.0, t / vw.z + 2.0);
    let base = (b - 0.5) * inv;
    var sum = 0.0;
    for (var j = 0; j < 3; j = j + 1) {
        for (var i = 0; i < 3; i = i + 1) {
            sum += uw[i] * vw[j] * textureSampleCompareLevel(t_shadow, s_shadow,
                base + vec2<f32>(uo[i], vo[j]) * inv, layer, z);
        }
    }
    return sum / 144.0;
}

/// pcf5 of the hero map (a texture of its own, not a layer).
fn pcf5_hero(uv: vec2<f32>, z: f32) -> f32 {
    let dim = f32(textureDimensions(t_shadow_hero).x);
    let inv = 1.0 / dim;
    let p = uv * dim + 0.5;
    let b = floor(p);
    let s = p.x - b.x;
    let t = p.y - b.y;
    let uw = vec3<f32>(4.0 - 3.0 * s, 7.0, 1.0 + 3.0 * s);
    let uo = vec3<f32>((3.0 - 2.0 * s) / uw.x - 2.0, (3.0 + s) / 7.0, s / uw.z + 2.0);
    let vw = vec3<f32>(4.0 - 3.0 * t, 7.0, 1.0 + 3.0 * t);
    let vo = vec3<f32>((3.0 - 2.0 * t) / vw.x - 2.0, (3.0 + t) / 7.0, t / vw.z + 2.0);
    let base = (b - 0.5) * inv;
    var sum = 0.0;
    for (var j = 0; j < 3; j = j + 1) {
        for (var i = 0; i < 3; i = i + 1) {
            sum += uw[i] * vw[j] * textureSampleCompareLevel(t_shadow_hero, s_shadow,
                base + vec2<f32>(uo[i], vo[j]) * inv, z);
        }
    }
    return sum / 144.0;
}

/// The 3x3 tent as 4 bilinear compare taps (Castano), weights over 16: for
/// the coarse cascades, whose texels make the 5x5 blur metres wide.
fn pcf3(uv: vec2<f32>, z: f32, layer: i32) -> f32 {
    let dim = f32(textureDimensions(t_shadow).x);
    let inv = 1.0 / dim;
    let p = uv * dim + 0.5;
    let b = floor(p);
    let s = p.x - b.x;
    let t = p.y - b.y;
    let uw = vec2<f32>(3.0 - 2.0 * s, 1.0 + 2.0 * s);
    let uo = vec2<f32>((2.0 - s) / uw.x - 1.0, s / uw.y + 1.0);
    let vw = vec2<f32>(3.0 - 2.0 * t, 1.0 + 2.0 * t);
    let vo = vec2<f32>((2.0 - t) / vw.x - 1.0, t / vw.y + 1.0);
    let base = (b - 0.5) * inv;
    var sum = 0.0;
    for (var j = 0; j < 2; j = j + 1) {
        for (var i = 0; i < 2; i = i + 1) {
            sum += uw[i] * vw[j] * textureSampleCompareLevel(t_shadow, s_shadow,
                base + vec2<f32>(uo[i], vo[j]) * inv, layer, z);
        }
    }
    return sum / 16.0;
}

/// A cascade's filter by its shadow vec4's x (render.rs cascade_kernel).
fn pcf_k(uv: vec2<f32>, z: f32, layer: i32, k: f32) -> f32 {
    if (k > 2.5) {
        return pcf3(uv, z, layer);
    }
    if (k > 1.5) {
        return textureSampleCompareLevel(t_shadow, s_shadow, uv, layer, z);
    }
    return pcf5(uv, z, layer);
}

/// Sun visibility from one cascade, and how far into its edge band the
/// point is (0 inside .. 1 outside).
/// Normal offset as the game's resolve does it (normalOffsetScale x
/// (1 - |N.L|) texels along the normal) instead of a big slope-scaled depth
/// bias: the depth bias that stops acne on a grazing wall pushed every
/// shadow up to ~0.4 m off its caster (peter-panning under kerbs, posts,
/// the car). sc: the cascade's shadow vec4 (y depth bias, w normal offset m).
fn shadow_layer(world: vec3<f32>, n: vec3<f32>, n_dot_l: f32, vp: mat4x4<f32>, sc: vec4<f32>,
                layer: i32, fade0: f32) -> vec2<f32> {
    let slope = clamp(1.0 - n_dot_l, 0.0, 1.0);
    let off = n * (sc.w * slope);
    let lc = vp * vec4<f32>(world + off, 1.0);
    if (lc.w <= 0.0) {
        return vec2<f32>(1.0, 1.0);
    }
    let ndc = lc.xyz / lc.w;
    if (ndc.z <= 0.0 || ndc.z >= 1.0) {
        return vec2<f32>(1.0, 1.0);
    }
    let uv = ndc.xy * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5, 0.5);
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0) {
        return vec2<f32>(1.0, 1.0);
    }
    let d = max(abs(uv.x - 0.5), abs(uv.y - 0.5)) * 2.0;
    let edge = smoothstep(fade0, 1.0, d);
    if (edge >= 1.0) {
        return vec2<f32>(1.0, 1.0);
    }
    // sc.y is ~1.5 texels of depth (render.rs cascade_bias); the normal
    // offset above and the pass's slope-scaled bias cover grazing receivers,
    // so this only grows by half again (it was 3x: 4.4 m in the far map)
    let bias = sc.y * (1.0 + slope);
    return vec2<f32>(pcf_k(uv, ndc.z - bias, layer, sc.x), edge);
}

/// The driven car's hero map: the car's own shadow, at ~6 mm a texel
/// (render.rs hero_light_matrix, hero_shadow_target). 1 outside it.
fn hero_shadow(world: vec3<f32>, nl: vec3<f32>, ndl: f32) -> f32 {
    let sc = frame.shadow_hero;
    if (sc.x <= 0.0) {
        return 1.0;
    }
    let slope = clamp(1.0 - ndl, 0.0, 1.0);
    let lc = frame.light_vp_hero * vec4<f32>(world + nl * (sc.w * slope), 1.0);
    let ndc = lc.xyz / lc.w;
    let uv = ndc.xy * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5, 0.5);
    if (ndc.z <= 0.0 || ndc.z >= 1.0 || any(uv < vec2<f32>(0.0)) || any(uv > vec2<f32>(1.0))) {
        return 1.0;
    }
    return pcf5_hero(uv * sc.x, ndc.z - sc.y * (1.0 + 2.0 * slope));
}

/// The sun past the hills round about: 1 clear, 0 behind one.
fn hill_light(w: vec3<f32>) -> f32 {
    let g = (w.xz - hills.head.xy) * hills.head.z;
    let n = i32(hills.head.w);
    if (n == 0 || any(g < vec2<f32>(0.0)) || any(g >= vec2<f32>(f32(n - 1)))) {
        return 1.0;
    }
    let i = vec2<i32>(g);
    let f = g - vec2<f32>(i);
    let k = i.y * n + i.x;
    let c = mix(mix(hills.clear[k], hills.clear[k + 1], f.x), mix(hills.clear[k + n], hills.clear[k + n + 1], f.x), f.y);
    return smoothstep(c - 1.5, c + 2.0, w.y);
}

/// Sun shadow from the near map, handing over to the middle cascade at its
/// edge, that to the far one, and that to lit at the far edge; with the
/// driven car's own hero map on top. `n` the surface normal, for the
/// normal offset.
fn sun_shadow(world: vec3<f32>, n: vec3<f32>) -> f32 {
    if (frame.shadow.x < 0.5) {
        return 1.0;
    }
    // A mirror and the cars' reflection have the main view's first cascade
    // and nothing else (0406a4c0): all outside that box is in the sun, so no
    // shadow lies there of a tree such a view does not draw. (track.rs
    // near_shadow_box, in the place of the car's own map)
    let side = side_view();
    if (side && any(abs((frame.light_vp_hero * vec4<f32>(world, 1.0)).xyz) > vec3<f32>(1.0))) {
        return 1.0;
    }
    // the side of the surface the sun is on (cards are lit from both)
    let nl = n * select(-1.0, 1.0, dot(n, frame.sun.xyz) >= 0.0);
    let ndl = dot(nl, frame.sun.xyz);
    var hill = 1.0;
    if (!side) {
        hill = hill_light(world);
    }
    if (hill <= 0.0) {
        return 0.0;
    }
    let hero = min(hero_shadow(world, nl, ndl), hill);
    let near = shadow_layer(world, nl, ndl, frame.light_vp, frame.shadow, 0, 0.7);
    // under a low sun the near map has only what stands close (render.rs
    // near_reach): from 51 m on, where the game goes to its next map, the
    // others' shadows as well
    var past = 0.0;
    if (frame.sun.y < 0.35) {
        let m = frame.view_proj;
        past = smoothstep(36.0, 51.4, dot(vec4<f32>(m[0].w, m[1].w, m[2].w, m[3].w), vec4<f32>(world, 1.0)));
    }
    if (near.y <= 0.0 && past <= 0.0) {
        return min(near.x, hero);
    }
    var far = 1.0;
    var far_t = 1.0;
    if (frame.shadow_mid.x > 0.5) {
        let m = shadow_layer(world, nl, ndl, frame.light_vp_mid, frame.shadow_mid, 2, 0.8);
        far = m.x;
        far_t = m.y;
    }
    if (far_t > 0.0 && frame.shadow_far.x > 0.5) {
        let f = shadow_layer(world, nl, ndl, frame.light_vp_far, frame.shadow_far, 1, 0.8);
        far = mix(far, mix(f.x, 1.0, f.y), far_t);
    } else if (far_t > 0.0) {
        far = mix(far, 1.0, far_t);
    }
    return min(mix(min(near.x, mix(1.0, far, past)), far, near.y), hero);
}

// ------------------------------------------------------------ ambient ----

/// Irradiance from the volumes at `p` for normal `n`, already divided by pi.
/// Returns -1 in x when there is no atlas or `p` lies outside it.
/// The local reflection probes at a point (the game's 0392e150): what a box
/// it lies in puts in place of the ambient light, on an interior's materials
/// (mat.dmask.w bit 21). w 0: in none.
struct BoxLight {
    diffuse: vec3<f32>,
    spec: vec3<f32>,
    w: f32,
};

fn box_probe(p: vec3<f32>, n: vec3<f32>, refl: vec3<f32>, rough: f32) -> BoxLight {
    var o = BoxLight(vec3<f32>(0.0), vec3<f32>(0.0), 0.0);
    let count = i32(frame.boxes[0].w);
    if (count == 0 || any(p < frame.boxes[0].xyz) || any(p > frame.boxes[1].xyz)) {
        return o;
    }
    let lod = 6.0 * rough * (2.0 - rough);
    for (var i = 0; i < count; i = i + 1) {
        let b = box_probes[i];
        let l = vec3<f32>(dot(b.r0, vec4<f32>(p, 1.0)), dot(b.r1, vec4<f32>(p, 1.0)), dot(b.r2, vec4<f32>(p, 1.0)));
        let m = max(abs(l.x), max(abs(l.y), abs(l.z)));
        if (m > 1.0) {
            continue;
        }
        let w = clamp(b.k.w - pow(m, b.k.z), 0.0, 1.0);
        let k = b.centre.w * frame.boxes[2].rgb;
        // where the reflected ray leaves the box, seen from its centre
        let r = vec3<f32>(dot(b.r0.xyz, refl), dot(b.r1.xyz, refl), dot(b.r2.xyz, refl));
        let rs = select(r, vec3<f32>(1e-6), abs(r) < vec3<f32>(1e-6));
        let t = max((vec3<f32>(1.0) - l) / rs, (vec3<f32>(-1.0) - l) / rs);
        let d = p - b.centre.xyz + refl * min(t.x, min(t.y, t.z));
        let layer = i32(b.k.x);
        let s = textureSampleLevel(t_box, s_wrap, vec3<f32>(d.x, d.y, -d.z), layer, max(lod - b.k.y, 0.0)).rgb;
        let f = textureSampleLevel(t_box, s_wrap, vec3<f32>(n.x, n.y, -n.z), layer, 5.0 - b.k.y).rgb;
        o.spec = mix(o.spec, s * k, w);
        o.diffuse = mix(o.diffuse, f * k, w);
        o.w = mix(o.w, 1.0, w);
    }
    return o;
}

fn iv_irradiance(p: vec3<f32>, n: vec3<f32>) -> vec3<f32> {
    return iv_rows(p, n, 0.0);
}

/// The night irradiance baked into the same volumes (rows 12..24).
fn iv_night(p: vec3<f32>, n: vec3<f32>) -> vec3<f32> {
    return iv_rows(p, n, 12.0);
}

fn iv_rows(p: vec3<f32>, n: vec3<f32>, row0: f32) -> vec3<f32> {
    if (frame.iv_elev.w < 0.5) {
        return vec3<f32>(-1.0);
    }
    let u = (p.x - frame.iv_origin.x) * frame.iv_origin.z;
    let w = (p.z - frame.iv_origin.y) * frame.iv_origin.w;
    if (u < 0.0 || u > 1.0 || w < 0.0 || w > 1.0) {
        return vec3<f32>(-1.0);
    }
    // Ground height under this column rides in the alpha of every texel.
    let rows = 24.0;
    let g = iv_ground(u, w);
    let h = p.y - g;
    // probe layers sit at iv_elev.xyz above the ground
    let e = frame.iv_elev.xyz;
    var t = 0.0;
    if (h > e.x) {
        t = select(1.0 + clamp((h - e.y) / max(e.z - e.y, 0.01), 0.0, 1.0),
                   clamp((h - e.x) / max(e.y - e.x, 0.01), 0.0, 1.0), h < e.y);
    }
    var c: array<vec3<f32>, 4>;
    for (var k = 0; k < 4; k = k + 1) {
        let v = (row0 + f32(k) * 3.0 + 0.5 + t) / rows;
        c[k] = textureSampleLevel(t_iv, s_clamp, vec3<f32>(u, v, w), 0.0).rgb;
    }
    // Rain (frame.wet.y): the volumes are baked under a clear sky, their
    // directional terms mostly the sun's bounce off the ground and walls.
    // Under the deck that bounce is gone and the light comes evenly from a
    // grey dome: keep the average (L0), flatten the direction and the
    // colour toward neutral. Day volumes only - the night's are the lamps.
    let flat_k = select(0.0, clamp(frame.wet.y / 0.65, 0.0, 1.0), row0 < 0.5);
    let dir_k = 1.0 - 0.75 * flat_k;
    var e_ = c[0] * 0.886227;
    e_ += c[1] * max(-n.y, 0.0) * 1.0233 * dir_k;
    e_ += c[2] * max(n.z, 0.0) * 1.0233 * dir_k;
    e_ += c[3] * max(-n.x, 0.0) * 1.0233 * dir_k;
    let lum = dot(e_, vec3<f32>(0.3, 0.59, 0.11));
    e_ = mix(e_, vec3<f32>(lum) * vec3<f32>(0.96, 0.99, 1.04), 0.6 * flat_k);
    return max(e_, vec3<f32>(0.0)) * (1.0 / PI);
}

/// The ground's height in the volumes' cell round u, w. The cell's own, as in the
/// game: ⚠ between cells it is a height that is nowhere. By buildings one cell
/// says 16 m, the next 0 or a roof's 19, and the ground and walls there took the
/// light of metres above them, up to 1.6 times too much.
fn iv_ground(u: f32, w: f32) -> f32 {
    let n = vec3<i32>(textureDimensions(t_iv));
    let c = vec2<i32>(floor(vec2<f32>(u, w) * vec2<f32>(n.xz)));
    return textureLoad(t_iv, vec3<i32>(clamp(c.x, 0, n.x - 1), 0, clamp(c.y, 0, n.z - 1)), 0).a;
}

/// The game's irradiance: its atlas pass (shader 05153870, skyamb.rs) done
/// here per pixel, then its track shader's lookup (03870fb0): signed L1 for
/// the vertex normal and the final normal, the final one's difference pushed
/// by irradianceDetailBoost (2.2), max 0, / pi. No per-lobe clamp.
///
/// The baked volume says how much sky and bounce reach a point; the light
/// itself is the sky's of this moment. Off the volumes, and on tracks
/// without any, the game's fallback: the open sky and a floor's bounce.
fn iv_irradiance_game(p: vec3<f32>, ng: vec3<f32>, n: vec3<f32>, boost: f32) -> vec3<f32> {
    let u = (p.x - frame.iv_origin.x) * frame.iv_origin.z;
    let w = (p.z - frame.iv_origin.y) * frame.iv_origin.w;
    if (frame.iv_elev.w < 0.5 || u < 0.0 || u > 1.0 || w < 0.0 || w > 1.0) {
        return amb_fallback(n);
    }
    let rows = 24.0;
    let g = iv_ground(u, w);
    let h = p.y - g;
    let e = frame.iv_elev.xyz;
    var t = 0.0;
    if (h > e.x) {
        t = select(1.0 + clamp((h - e.y) / max(e.z - e.y, 0.01), 0.0, 1.0),
                   clamp((h - e.x) / max(e.y - e.x, 0.01), 0.0, 1.0), h < e.y);
    }
    // (and in the second one's alpha the sky's share of each texel, track.rs
    // sky_share. ⚠ Taken from the blend of the texels it was too high: a yard
    // stayed light right up to the building)
    var b: array<vec4<f32>, 4>;
    for (var k = 0; k < 4; k = k + 1) {
        b[k] = textureSampleLevel(t_iv, s_clamp, vec3<f32>(u, (f32(k) * 3.0 + 0.5 + t) / rows, w), 0.0);
    }
    let occ = b[1].a;
    let gl = frame.amb[0].rgb * (0.66 / 1.75);
    var c: array<vec3<f32>, 4>;
    for (var k = 0; k < 4; k = k + 1) {
        let a = frame.amb[k];
        c[k] = a.rgb * occ + 0.5 * gl * b[k].rgb * (vec3<f32>(1.0) + a.w * gl);
    }
    if (frame.amb_night.x > 0.0) {
        for (var k = 0; k < 4; k = k + 1) {
            let nt = textureSampleLevel(t_iv, s_clamp, vec3<f32>(u, (12.0 + f32(k) * 3.0 + 0.5 + t) / rows, w), 0.0).rgb;
            c[k] += nt * frame.amb_night.x;
        }
    }
    let l0 = c[0] * 0.886227;
    let eb = l0 + (c[1] * -ng.y + c[2] * ng.z + c[3] * -ng.x) * 1.0233;
    let ed = l0 + (c[1] * -n.y + c[2] * n.z + c[3] * -n.x) * 1.0233;
    return max(eb + (ed - eb) * boost, vec3<f32>(0.0)) * (1.0 / PI);
}

const LUM709 = vec3<f32>(0.2127, 0.7152, 0.0722);

/// Open-sky irradiance / pi for normal `n` (03870fb0's skySH branch), with a
/// grass-and-tarmac floor bouncing the sky back up.
fn amb_fallback(n: vec3<f32>) -> vec3<f32> {
    let l0 = frame.amb[0].rgb * 0.886227;
    let sky = l0 + (frame.amb[1].rgb * -n.y + frame.amb[2].rgb * n.z + frame.amb[3].rgb * -n.x) * 1.0233;
    let up = l0 - frame.amb[1].rgb * 1.0233;
    let floor_c = vec3<f32>(0.10, 0.11, 0.07);
    return (max(sky, vec3<f32>(0.0)) + max(up, vec3<f32>(0.0)) * floor_c * (0.5 - 0.5 * n.y)) * (1.0 / PI);
}

// ------------------------------------------------------------- lamps ----

/// The game's local-light falloff (03870fb0): d^-exponent fading out over the
/// last tenth of the radius, or a windowed inverse square with exponent 0.
fn lamp_falloff(d2: f32, rad: f32, e: f32) -> f32 {
    if (e > 0.0) {
        let d = sqrt(max(d2, 1e-6));
        return clamp((1.0 - smoothstep(rad * 0.9, rad, d)) * pow(d, -e), 0.0, 1.0);
    }
    if (e < 0.0) {
        // an AC1 track's (ac1/csp.rs)
        let t = clamp((1.0 - sqrt(d2) / rad) / (2.0 + e), 0.0, 1.0);
        return t * t;
    }
    let x2 = d2 / (rad * rad);
    let win = clamp(1.0 - x2 * x2, 0.0, 1.0);
    return win * win / max(d2, 1e-4);
}

/// The lamps near `p`: the track's own (LightData point / spot, by the cells of
/// their grid) and the cars' (track.rs Beam: head, tail and rain lights of
/// CarShadingGlobalSetting's strength and cone, no shadows). Radiance is
/// colour x intensity / 4 pi: the game's light buffer holds 3.1836 for the
/// pit garage's intensity-40 lamps and 0.6367 for its intensity-8 ones.
///
/// On a surface as the sun's is (038cea10, 039143a0): `k` its light wrap,
/// 1 / sqrt(1 - occlusion) and strength of its micro shadows, the roughness of
/// Burley's diffuse (0: the Uber family and the roads, Lambert).
/// ⚠ One loop for both: the shader is as wide as its widest place, and two of
/// them cost every pixel of the day 0.2 ms.
/// How much of a lamp's light its shadow map `m` lets through at `p`: the
/// game's (a tent of 3 x 3 texels in four looks, its bias, all of it outside
/// the map).
fn lamp_shadow(m: i32, p: vec3<f32>) -> f32 {
    let c = frame.spots[m] * vec4<f32>(p, 1.0);
    if (c.w <= 0.0) {
        return 1.0;
    }
    let q = c.xyz / c.w;
    let z = clamp(q.z - 0.00012, 0.01, 0.99999);
    let dim = f32(textureDimensions(t_spots).x);
    let at = vec2<f32>(q.x * 0.5 + 0.5, 0.5 - q.y * 0.5) * dim + 0.5;
    let b = floor(at);
    let f = at - b;
    let w0 = 3.0 - 2.0 * f;
    let w1 = 1.0 + 2.0 * f;
    let u0 = (b - 0.5 + (2.0 - f) / w0 - 1.0) / dim;
    let u1 = (b - 0.5 + f / w1 + 1.0) / dim;
    let lo = u0 == saturate(u0);
    let hi = u1 == saturate(u1);
    var s = 0.0;
    s += w0.x * w0.y * select(1.0, textureSampleCompareLevel(t_spots, s_shadow, u0, m, z), all(lo));
    s += w1.x * w0.y * select(1.0, textureSampleCompareLevel(t_spots, s_shadow, vec2<f32>(u1.x, u0.y), m, z), hi.x && lo.y);
    s += w0.x * w1.y * select(1.0, textureSampleCompareLevel(t_spots, s_shadow, vec2<f32>(u0.x, u1.y), m, z), lo.x && hi.y);
    s += w1.x * w1.y * select(1.0, textureSampleCompareLevel(t_spots, s_shadow, u1, m, z), all(hi));
    return s * 0.0625;
}

fn local_light(p: vec3<f32>, n: vec3<f32>, face: vec3<f32>, v: vec3<f32>, albedo: vec3<f32>, f0: vec3<f32>, r: f32, k: vec4<f32>) -> vec3<f32> {
    var first = 0u;
    var own = 0u;
    if (frame.lamps.z > 0.0 && frame.lamps.y > 0.5) {
        let cx = i32(floor((p.x - frame.lamp_grid.x) * frame.lamp_grid.z));
        let cz = i32(floor((p.z - frame.lamp_grid.y) * frame.lamp_grid.z));
        let nx = i32(frame.lamp_grid.w);
        if (cx >= 0 && cz >= 0 && cx < nx && cz < i32(frame.lamps.x)) {
            let cell = lamp_cells[cz * nx + cx];
            first = cell.x;
            own = select(cell.y >> 16u, cell.y & 0xffffu, frame.sky[2].w > 0.0);
        }
    }
    // (the cars': the lit ones)
    let all_of = own + u32(frame.lod.y + 0.5);
    let nov = clamp(dot(n, v), 1e-4, 1.0);
    let a2 = max(r * r * r * r, 1e-4);
    var out = vec3<f32>(0.0);
    for (var i = 0u; i < all_of; i = i + 1u) {
        // its place alone first: most of a cell's lamps do not reach
        var at: vec4<f32>;
        var j = 0u;
        if (i < own) {
            j = lamp_index[first + i];
            at = lamps[j].pos;
        } else {
            j = (i - own) * 4u;
            at = frame.beams[j];
        }
        let d = at.xyz - p;
        let d2 = dot(d, d);
        if (d2 > at.w * at.w) {
            continue;
        }
        let l = d * inverseSqrt(max(d2, 1e-6));
        let raw = dot(n, l);
        // (a lamp's light goes round roads, biplanar ground, fences and fake
        // rooms that do not face straight away from it: the game's
        // ligthWrapAtByLight, 0.4 in every frame; track.rs wraps_lamps)
        let wrap = max(k.x, select(0.0, 0.4, mat.gi.w < -0.5 && dot(face, l) >= -0.85));
        if (raw <= 0.0 && wrap <= 0.0) {
            continue;
        }
        // its cone (x cos(inner), y 1 = spot, z 1 = a car's jet, particles.rs
        // jets_light: a flame's colour all round), then its colour
        var dir: vec4<f32>;
        var ext: vec3<f32>;
        if (i < own) {
            dir = lamps[j].dir;
            ext = vec3<f32>(lamps[j].ext.xy, 0.0);
        } else {
            dir = frame.beams[j + 1u];
            ext = vec3<f32>(frame.beams[j + 3u].x, 1.0 - frame.beams[j + 3u].y, frame.beams[j + 3u].y);
        }
        var att = 1.0;
        var gloss = 1.0;
        if (ext.y > 0.5) {
            let cone = clamp((dot(-l, normalize(dir.xyz)) - dir.w) / max(ext.x - dir.w, 1e-4), 0.0, 1.0);
            if (cone <= 0.0) {
                continue;
            }
            att = cone * cone;
        }
        var col: vec4<f32>;
        if (i < own) {
            col = lamps[j].col;
            gloss = lamps[j].ext.w;
            att *= max(frame.sky[2].w, lamps[j].ext.z) * frame.lamps.z;
            if (ext.y > 1.75) {
                att *= lamp_shadow(i32(ext.y - 1.5), p);
            }
        } else {
            col = frame.beams[j + 2u];
            let hd = vec2<f32>(f32(i - own)) == frame.spot_heads.xy;
            if (any(hd)) {
                att *= lamp_shadow(select(7, 6, hd.x), p);
            }
            // a head light's pattern, laid over its cone's square (the game's
            // road shaders do so with the lamp's own matrix)
            let map = frame.beams[j + 3u].zw;
            if (map.x > 0.5) {
                let ax = normalize(dir.xyz);
                let lv = normalize(cross(ax, vec3<f32>(0.0, 1.0, 0.0)));
                let rt = lv * cos(map.y) + cross(lv, ax) * sin(map.y);
                let sq = 0.5 * dir.w / (max(dot(-l, ax), 1e-3) * sqrt(max(1.0 - dir.w * dir.w, 1e-6)));
                let q = vec2<f32>(dot(-l, rt), dot(l, cross(rt, ax))) * sq;
                let u = vec2<f32>(select(q.x, -q.x, map.x > 1.5), q.y) + 0.5;
                col *= vec4<f32>(textureSampleLevel(t_cloud, s_clamp, u, 0, 0.0).rgb, 1.0);
            }
        }
        let nol = clamp((max(raw, 1e-4) + wrap) / sqrt(1.0 + wrap), 0.0, 1.0);
        att *= select(lamp_falloff(d2, at.w, col.w), 1.0 / (d2 + 0.3), ext.z > 0.5);
        let h = normalize(v + l);
        let noh = max(dot(n, h), 0.0);
        let dd = noh * noh * (a2 - 1.0) + 1.0;
        // (GGX with Smith's heights and Schlick's Fresnel, as in the game. ⚠ A
        // quarter stood for both: a road seen flat had no streak below a lamp)
        let vis = 0.5 / (nol * sqrt(nov * nov * (1.0 - a2) + a2) + nov * sqrt(nol * nol * (1.0 - a2) + a2));
        let fr = pow(1.0 - clamp(dot(v, h), 0.0, 1.0), 5.0);
        let spec = (f0 * (1.0 - fr) + fr) * (gloss * vis * a2 / max(PI * dd * dd, 1e-6));
        let ms = mix(1.0, pow(min(nol * k.y, 1.0), 2.0), k.z);
        out += (albedo * (1.0 / PI - 0.1075086 * k.w) + spec) * col.rgb * (att * nol * ms);
    }
    return out;
}

// ---------------------------------------------------------- materials ----

fn uv_for(channel: f32, in: VsOut) -> vec2<f32> {
    if (channel > 1.5) {
        return select(in.far.xy, in.far.zw, channel > 2.5);
    }
    return select(in.uv, in.uv1, channel > 0.5);
}

/// One layer's own light (track.rs layer_glow) of its colour `c`, its map `t`.
fn layer_light(g: vec4<f32>, c: vec3<f32>, t: vec3<f32>) -> vec3<f32> {
    return g.rgb * select(select(vec3<f32>(1.0), t, g.w > 1.5), c * t.r, g.w > 2.5);
}

/// How much each side counts in a map laid from three sides (UberMaterial
/// 03935340; its Triplanar_TightenAmount is 1 in every material).
fn side_weights(n: vec3<f32>) -> vec3<f32> {
    let a = abs(n) - 0.437;
    let w = select(a, vec3<f32>(0.0), a < vec3<f32>(0.05));
    return w / (w.x + w.y + w.z);
}

/// A map laid by the world as the game does it: UberMaterial and
/// UberInteriorMaterial from three sides, every other shader from above
/// (UberBiplanar 0396e720). Read without the frame's mip bias.
fn world_sample(tex: texture_2d<f32>, cfg: vec4<f32>, p: vec3<f32>, n: vec3<f32>) -> vec4<f32> {
    if (cfg.z < 150.0) {
        return textureSampleBias(tex, s_wrap, p.xz * cfg.xy, 0.0);
    }
    let w = side_weights(n);
    let q = p * cfg.xwy;
    let s = select(vec3<f32>(1.0), vec3<f32>(-1.0), n < vec3<f32>(0.0));
    var r = vec4<f32>(0.0);
    if (w.x > 0.0) { r += textureSampleBias(tex, s_wrap, vec2<f32>(q.z * s.x, q.y), 0.0) * w.x; }
    if (w.y > 0.0) { r += textureSampleBias(tex, s_wrap, vec2<f32>(q.x * s.y, q.z), 0.0) * w.y; }
    if (w.z > 0.0) { r += textureSampleBias(tex, s_wrap, vec2<f32>(q.x * -s.z, q.y), 0.0) * w.z; }
    return r;
}

/// A layer's normal map value: x y at the layer's scale, z as the map has it
/// (a map of two channels has none).
fn lay_n(q: vec4<f32>, k: f32) -> vec3<f32> {
    let m = q.xyz * 2.0 - 1.0;
    return normalize(vec3<f32>(m.x * k, -m.y * k, select(m.z, 1.0, q.z < 0.004)));
}

/// The normal such a layer makes of the surface's `n`, in the world: from
/// above added to it, from the sides turned onto it, each by its own axes.
fn world_normal(tex: texture_2d<f32>, k: f32, cfg: vec4<f32>, p: vec3<f32>, n: vec3<f32>) -> vec3<f32> {
    if (cfg.z < 150.0) {
        let d = lay_n(textureSampleBias(tex, s_wrap, p.xz * cfg.xy, 0.0), k);
        return normalize(vec3<f32>(n.x + d.x, n.y, n.z + d.y));
    }
    let w = side_weights(n);
    let q = p * cfg.xwy;
    let s = select(vec3<f32>(1.0), vec3<f32>(-1.0), n < vec3<f32>(0.0));
    let c = abs(n) + 1.0;
    var r = vec3<f32>(0.0);
    if (w.x > 0.0) {
        let d = lay_n(textureSampleBias(tex, s_wrap, vec2<f32>(q.z * s.x, q.y), 0.0), k);
        let a = d.x * s.x;
        let e = d.z - (d.y * n.y + a * n.z) / c.x;
        r += w.x * vec3<f32>(s.x * (e * c.x - d.z), d.y + e * n.y, a + e * n.z);
    }
    if (w.y > 0.0) {
        let d = lay_n(textureSampleBias(tex, s_wrap, vec2<f32>(q.x * s.y, q.z), 0.0), k);
        let a = d.x * s.y;
        let e = d.z - (d.y * n.z + a * n.x) / c.y;
        r += w.y * vec3<f32>(a + e * n.x, s.y * (e * c.y - d.z), d.y + e * n.z);
    }
    if (w.z > 0.0) {
        let d = lay_n(textureSampleBias(tex, s_wrap, vec2<f32>(q.x * -s.z, q.y), 0.0), k);
        let a = d.x * s.z;
        let e = d.z - (d.y * n.y - a * n.x) / c.z;
        r += w.z * vec3<f32>(e * n.x - a, d.y + e * n.y, s.z * (e * c.z - d.z));
    }
    return normalize(r);
}

/// (AC1 content's own layers)
fn triplanar(tex: texture_2d<f32>, p: vec3<f32>, n: vec3<f32>, scale: f32) -> vec4<f32> {
    return triplanar3(tex, p, n, vec3<f32>(scale));
}

fn triplanar3(tex: texture_2d<f32>, p: vec3<f32>, n: vec3<f32>, scale: vec3<f32>) -> vec4<f32> {
    let an = abs(n);
    var w = pow(max(an, vec3<f32>(0.0001)), vec3<f32>(5.0));
    w = w / (w.x + w.y + w.z);
    var r = vec4<f32>(0.0);
    // skip the weak planes: most terrain is nearly flat and only needs one tap
    if (w.y > 0.02) { r += textureSample(tex, s_wrap, p.xz * scale.xz) * w.y; }
    if (w.x > 0.02) { r += textureSample(tex, s_wrap, p.zy * scale.zy) * w.x; }
    if (w.z > 0.02) { r += textureSample(tex, s_wrap, p.xy * scale.xy) * w.z; }
    return r / max(select(0.0, w.y, w.y > 0.02) + select(0.0, w.x, w.x > 0.02)
                   + select(0.0, w.z, w.z > 0.02), 1e-4);
}

/// Scaled UVs of the base (0) or a layer (1 to 3): panned, cut, turned.
fn placed(uv: vec2<f32>, k: i32) -> vec2<f32> {
    let t = mat.place[k];
    let c = u32(mat.crop[k] + 0.5);
    var q = uv + t.zw;
    q = select(q, clamp(q, vec2<f32>(0.0), vec2<f32>(1.0)), vec2<bool>((c & 1u) != 0u, (c & 2u) != 0u));
    return q * (1.0 + t.x) + vec2<f32>(q.y, -q.x) * t.y;
}

/// `placed` for the splat map (scaled already).
fn splat_at(uv: vec2<f32>) -> vec2<f32> {
    let t = mat.splat_place;
    let c = u32(mat.splat_uv.z + 0.5);
    var q = uv + t.zw;
    q = select(q, clamp(q, vec2<f32>(0.0), vec2<f32>(1.0)), vec2<bool>((c & 1u) != 0u, (c & 2u) != 0u));
    return q * (1.0 + t.x) + vec2<f32>(q.y, -q.x) * t.y;
}

fn layer_sample(tex: texture_2d<f32>, cfg: vec4<f32>, in: VsOut, n: vec3<f32>, k: i32) -> vec4<f32> {
    if (cfg.z > 0.0) {
        if (cfg.z < 50.0) {
            return triplanar(tex, in.world, n, cfg.z);
        }
        return world_sample(tex, cfg, in.world, n);
    }
    let s = select(vec2<f32>(1.0), cfg.xy, abs(cfg.x) > 1e-5);
    return textureSample(tex, s_wrap, placed(uv_for(cfg.w, in) * s, k));
}

/// A layer's normal map: like its colour, or by its own scale and channel.
fn layer_normal(tex: texture_2d<f32>, cfg: vec4<f32>, in: VsOut, n: vec3<f32>, k: i32) -> vec3<f32> {
    let c = mat.normal_uv[k];
    var q: vec4<f32>;
    if (c.w > 0.5 && cfg.z <= 0.0) {
        q = textureSample(tex, s_wrap, uv_for(c.z, in) * c.xy);
    } else if (mat.layer_ns.w > 0.5 && cfg.z > 0.0) {
        return world_n_ts(tex, mat.layer_ns[k - 1], cfg, in, n);
    } else {
        q = layer_sample(tex, cfg, in, n, k);
    }
    if (mat.layer_ns.w < 0.5) {
        return unpack_scaled(mat.nscale[k], q);
    }
    // the layer's own strength; z as the map has it, or rebuilt after the
    // strength where the material says it is packed (<Layer>_PackedNormal)
    let m = q.xyz * 2.0 - 1.0;
    let xy = m.xy * mat.layer_ns[k - 1];
    if ((u32(mat.layer_ns.w + 0.5) & (1u << u32(k))) != 0u) {
        return normalize(vec3<f32>(xy, sqrt(max(1.0 - dot(xy, xy), 1e-4))));
    }
    return normalize(vec3<f32>(xy, select(m.z, sqrt(max(1.0 - dot(m.xy, m.xy), 1e-4)), q.z < 0.004)));
}

/// A normal map's value, `k` times as strong (negative: the other way): z is
/// what is left, and never 0.
fn unpack_scaled(k: f32, s: vec4<f32>) -> vec3<f32> {
    let xy = (s.xy * 2.0 - 1.0) * k;
    return vec3<f32>(xy, sqrt(max(1.0 - dot(xy, xy), 1e-4)));
}

fn unpack_normal(s: vec4<f32>) -> vec3<f32> {
    // BC5 / BC7 tangent-space maps: xy carries the vector, z is rebuilt
    let xy = s.xy * 2.0 - 1.0;
    return vec3<f32>(xy, sqrt(max(1.0 - dot(xy, xy), 0.0)));
}

// The game's 4x4 screen-door matrix for LOD transitions (BayerMatrix4 in
// its prepass/material pixel shaders, e.g. 0331fa40): values (k + 1) / 17.
const BAYER4 = array<f32, 16>(
    1.0, 13.0, 4.0, 16.0, 9.0, 5.0, 12.0, 8.0,
    3.0, 15.0, 2.0, 14.0, 11.0, 7.0, 10.0, 6.0);
// per-frame shift of that matrix (the game's ditherTemporalOffset), in
// ordered-dither order so successive frames land far apart and TAA's short
// history sees every threshold
const DITHER_SHIFT = array<vec2<u32>, 16>(
    vec2<u32>(0u, 0u), vec2<u32>(2u, 2u), vec2<u32>(2u, 0u), vec2<u32>(0u, 2u),
    vec2<u32>(1u, 1u), vec2<u32>(3u, 3u), vec2<u32>(3u, 1u), vec2<u32>(1u, 3u),
    vec2<u32>(1u, 0u), vec2<u32>(3u, 2u), vec2<u32>(3u, 0u), vec2<u32>(1u, 2u),
    vec2<u32>(0u, 1u), vec2<u32>(2u, 3u), vec2<u32>(2u, 1u), vec2<u32>(0u, 3u));

/// LOD crossfade: the game keeps a pixel when uint(bayer + coverage) >= 1,
/// i.e. drops it when bayer < 1 - coverage (`out` here).
fn lod_dither(p: vec2<f32>, out: f32) -> bool {
    // naga indexes only a variable array with a runtime index
    var shifts = DITHER_SHIFT;
    var bayer = BAYER4;
    let q = (vec2<u32>(p) + shifts[u32(frame.haze2.w) & 15u]) & vec2<u32>(3u);
    return bayer[q.x + q.y * 4u] / 17.0 < out;
}

/// The game's cutout (a2c prepass 0x03350b70, msaaSampleCount 1): coverage
/// sat(opacityScale (alpha - cutoff)) kept where it beats the temporally
/// shifted Bayer, so a thin cable whose mips fade its alpha below the
/// threshold stays as a sparse dither TAA turns into a faint line, not
/// dashes. surf.w is the 50 % point, cutoff + 0.5 / scale (track.rs); ao.z
/// the scale, 0 = the old hard threshold, below 0 = the game's alpha test
/// (prepass 03633c50: kept from half coverage up). True = drop the pixel.
fn cutout_drop(p: vec2<f32>, alpha: f32) -> bool {
    if (mat.ao.z <= 0.0) {
        return alpha < mat.surf.w;
    }
    let cov = clamp(mat.ao.z * (alpha - mat.surf.w) + 0.5, 0.0, 1.0);
    var shifts = DITHER_SHIFT;
    var bayer = BAYER4;
    let q = (vec2<u32>(p) + shifts[u32(frame.haze2.w) & 15u]) & vec2<u32>(3u);
    return !(cov > bayer[q.x + q.y * 4u] / 17.0);
}


/// This material's texture LOD bias (track.rs turns every plain
/// textureSample into a textureSampleBias by it): the game's
/// globalMaterialMipBias (taa.rs track_mip_bias, -0.5), blended nets and
/// screens as well (03bfffa0; EVOVIEW_SEETHROUGH_MIP_K, their share of it, 1).
/// Read without it, nets were a haze before what is behind them; 2 cm a frame
/// past Bathurst's they flicker as much either way. ⚠ Not an AC1 track's: at
/// -1 its fences crawl.
fn lod_bias() -> f32 {
    let b = frame.lod.x * select(1.0, frame.lod.w, AC1_TRACK);
    if ((u32(mat.extra.w + 0.5) & 64u) != 0u) {
        return select(b * frame.atm4.y, 0.0, AC1_TRACK);
    }
    return b;
}

/// Dither for alpha-tested cards and the grass fade, stable per pixel.
fn dither(p: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715))));
}

/// An AC1 track (track.rs writes true for one): the game's own pay nothing
/// for its branches.
const AC1_TRACK: bool = false;

/// A mirror or the cars' reflection of a track of the game's: its materials
/// have a plainer shader for those (0406a4c0, 03e2db20, 0408da00).
fn side_view() -> bool {
    return !AC1_TRACK && frame.lod.z > 0.5;
}

/// ac1: the sss row is AC1's tone curve (ac1/material.rs `tone`; extra.w bit 12).
fn ac1_toned() -> bool {
    return AC1_TRACK && (u32(mat.extra.w + 0.5) & 4096u) != 0u;
}

/// The colour of the ground at world `xz`, as the grass on it takes it (the
/// game's grass vertex shader, 0348d0d0).
fn ground_pigment(xz: vec2<f32>) -> vec3<f32> {
    let p = frame.pigment;
    if (p.z > 0.0) {
        return textureSampleLevel(t_pigment, s_clamp, (xz - p.xy) * p.zw, 0.0).rgb;
    }
    if (p.z < 0.0) {
        return textureSampleLevel(t_pigment, s_wrap, xz * -p.zw, 0.0).rgb;
    }
    return vec3<f32>(0.5);
}

struct Surface {
    albedo: vec3<f32>,
    // the base map colour before the splat layers (debug view 6)
    base_col: vec3<f32>,
    alpha: f32,
    n_ts: vec3<f32>,
    rough: f32,
    ao: f32,
    // added to the shading normal in world space (DynamicTrack detail
    // normal, sampled in world XZ); zero elsewhere
    n_world: vec3<f32>,
    // DynamicTrack: the finished normal, in place of n_ts; zero elsewhere
    n_abs: vec3<f32>,
    // Grass subsurface colour (SubsurfaceColorMap x Subsurface_Color x the
    // ground pigment); zero elsewhere
    sss: vec3<f32>,
    // Subsurface_Amount here
    sss_amt: f32,
    // LightWrap, blended over the layers, before the sun's height
    wrap: f32,
    // MicroShadows, blended likewise
    micro: f32,
    // Reflectance
    refl: f32,
    // the Base layer's weight in a splat blend
    base_w: f32,
    metal: f32,
    // SpecularScale
    spec: f32,
    // the emissive map's colour, and an AC1 glow mask in a (shade)
    glow_t: vec4<f32>,
    // the light of the room behind a window
    room: vec3<f32>,
    // how far a net is to be fully rough (lit)
    dull: f32,
};

/// The room behind a window (InteriorMapping, 03894990): one picture of a room
/// seen from its open side, looked into along the ray. ⚠ Its mip goes by the
/// window's own scale: the game's by the picture's, a seam at each corner.
fn room(in: VsOut, ng: vec3<f32>) -> vec3<f32> {
    let at = uv_for(mat.room_mix.w - select(0.0, 8.0, mat.room_mix.w > 7.5), in)
        * select(vec2<f32>(1.0), mat.room.xy, any(mat.room.xy != vec2<f32>(0.0)));
    let tiled = select(1.0, 2.0, mat.room_mix.w > 7.5);
    var q = vec2<f32>(at.x, 1.0 - at.y);
    let gx = dpdx(at) * tiled;
    let gy = dpdy(at) * tiled;
    q = select(q, fract(q * 2.0), tiled > 1.5);
    let p = q * 2.0 - 1.0;
    let tp = in.tangent.xyz - ng * dot(ng, in.tangent.xyz);
    let t = tp / sqrt(max(dot(tp, tp), 1e-10));
    let b = cross(t, ng) * select(-1.0, 1.0, in.tangent.w >= 0.0) * BT_GAME;
    let d = normalize(in.world - frame.eye.xyz);
    let k = 1.0 / (1.0 - mat.room.z) - 1.0;
    var r = vec3<f32>(dot(d, t), dot(d, b), -dot(d, ng) * k);
    r = select(r, vec3<f32>(1e-6), abs(r) < vec3<f32>(1e-6));
    let i = 1.0 / r;
    let s = min(min(abs(i.x) - p.x * i.x, abs(i.y) - p.y * i.y), abs(i.z) + i.z);
    let deep = 0.5 / (clamp((s * r.z - 1.0) * 0.5 + 0.5, 0.0, 1.0) / max(k, 1e-3) + 1.0);
    let uv = deep * (s * r.xy + p);
    return textureSampleGrad(t_opacity, s_clamp, vec2<f32>(0.5 + uv.x, 0.5 - uv.y), gx, gy).rgb;
}

/// Vertex AO (Vertex_AmbientOcclusionChannel / Intensity / Offset)
/// on top of the map's AO, one saturate round it all: sat(intensity x
/// ao x (offset + colour)) in every material shader of the game (lifts
/// 034e5ce0, 035578c0, 0377ca30, 038cea10). ⚠ The offset is ADDED: it
/// is what a fully occluded vertex keeps (0.36 on Imola's poplars).
/// Subtracted it left 0, and with it neither sky nor sun through the
/// leaves: the inside and shaded side of trees was black.
fn vertex_ao(in: VsOut, ao: f32) -> f32 {
    let ch = i32(mat.vao.w + 0.5);
    let raw = select(select(select(in.color.a, in.color.b, ch == 2), in.color.g, ch == 1), in.color.r, ch == 0);
    return clamp(ao * (raw + mat.vao.z) * mat.vao.y, 0.0, 1.0);
}

/// A detail normal `d` turned from the surface's frame `n` into that of the
/// normal `b` on it, `k` of the way (03ad1530: reoriented normal mapping in
/// the world's axes). All unit, but for the result.
fn on_normal(n: vec3<f32>, b: vec3<f32>, d: vec3<f32>, k: f32) -> vec3<f32> {
    let c = 1.0 + dot(n, b);
    if (c < 1e-3) {
        return b;
    }
    let v = cross(n, b) / sqrt(2.0 * c);
    let w = sqrt(0.5 * c);
    let r = 2.0 * dot(v, d) * v + (w * w - dot(v, v)) * d + 2.0 * w * cross(v, d);
    return mix(b, r, k);
}

/// The mesh's tangent frame, as the game builds it; [2] is `n`.
fn tangents(in: VsOut, n: vec3<f32>) -> mat3x3<f32> {
    let t = in.tangent.xyz;
    let b = cross(t, n) * select(-1.0, 1.0, in.tangent.w >= 0.0) * BT_GAME;
    return mat3x3<f32>(t, b, n);
}

fn map_normal(xy: vec2<f32>, k: f32) -> vec3<f32> {
    let p = xy * 2.0 - 1.0;
    return normalize(vec3<f32>(p * k, sqrt(max(1.0 - dot(p, p), 0.0))));
}

/// A splat layer's roughness: its map times `c`.
fn layer_rgh(tex: texture_2d<f32>, c: f32, k: i32, cfg: vec4<f32>, in: VsOut, ng: vec3<f32>) -> f32 {
    return clamp(layer_sample(tex, cfg, in, ng, k).r * c, 0.045, 1.0);
}

/// A splat layer's occlusion.
fn layer_occ(tex: texture_2d<f32>, k: i32, cfg: vec4<f32>, in: VsOut, ng: vec3<f32>) -> f32 {
    let o = mat.layer_ao[k - 1];
    if (o >= 0.0) {
        return o;
    }
    return clamp(layer_sample(tex, cfg, in, ng, k).r * -o, 0.0, 1.0);
}

/// The game reads a cutout's alpha plainly (prepasses 03641410, 03633c50): between
/// two mips, no anisotropy, at the material's own bias (f11) plus the
/// frame's (globalMaterialMipBias: -1 under a temporal upscaler, -0.5
/// without one; ours is taa.rs track_mip_bias). The dithering prepass has one more
/// term, singleSampleAlphaContrast: 1 in the game (its default, and read
/// back from two captured frames), which leaves the coverage as it is.
fn cut_plain() -> bool {
    return !AC1_TRACK && mat.ao.z != 0.0 && mat.surf.w > 0.0 && mat.flip.x < 0.5 && (mat.flags.z > 0.5 || mat.base_uv.w > 0.5);
}

fn cut_map(buv: vec2<f32>) -> f32 {
    if (mat.flags.z > 0.5) {
        return textureSampleBias(t_opacity, s_cloud, buv, frame.lod.x + mat.ao.w).r;
    }
    return textureSampleBias(t_base, s_cloud, buv, frame.lod.x + mat.ao.w).a;
}

/// What lies on the road here (surface() of the two road shaders sets it): x
/// rubber, y how much of the weather's water stands here (1.5 at the most).
var<private> on_road: vec2<f32> = vec2<f32>(0.0, 1.0);

/// The track's grid of rubber and water at `world` (dyntrack.rs).
fn road_cell(world: vec3<f32>) -> vec2<f32> {
    if (frame.ground.z <= 0.0) {
        return vec2<f32>(0.0, 1.0);
    }
    let p = (world.xz - frame.ground.xy) * frame.ground.z;
    let t = floor(p);
    if (min(t.x, t.y) < 0.0 || max(t.x, t.y) > 255.0) {
        return vec2<f32>(0.0);
    }
    let e = textureLoad(t_ground, vec2<i32>(t), 0).rg * 255.0;
    let n = u32(e.x + e.y * 256.0 + 0.5);
    if (n == 0u) {
        // (as in the game: neither, where the file has no tile)
        return vec2<f32>(0.0);
    }
    // 64 cells and a border of one, 62 tiles to a row, below the 256 rows of
    // the list. The game counts from a cell's corner: its value is at the
    // corner, not in the middle
    let at = vec2<f32>(f32((n - 1u) % 62u), f32((n - 1u) / 62u)) * 66.0 + vec2<f32>(1.5, 257.5) + (p - t) * 64.0;
    let g = textureSampleLevel(t_ground, s_cloud, at / vec2<f32>(textureDimensions(t_ground)), 0.0).rg;
    return vec2<f32>(g.x * frame.ground.w, g.y * 1.5);
}

/// The water under a road's point, 0..1: the weather's, as this place holds
/// it, less what cars and the slope took off it (dry_line), or more.
fn road_water(world: vec3<f32>) -> f32 {
    let dw = dry_line(world);
    return clamp(min(frame.wet.x * on_road.y, 1.0) * (1.0 - max(dw, 0.0)) + 0.55 * max(-dw, 0.0), 0.0, 1.0);
}

/// DynamicTrack, the game's road shader (lift road/lift_036c4720): the
/// base map is packed (x y normal, z albedo, w roughness), the detail map
/// (a r a o) is sampled in world XZ at Detail_BiplanarScale + 0.01, the
/// variation map on its UV channel, the detail normal in world XZ too.
fn road_surface(in: VsOut, ng: vec3<f32>) -> Surface {
    var s: Surface;
    let buv = uv_for(0.0, in) * mat.base_uv.xy;
    let bm = textureSample(t_base, s_wrap, buv);
    if (frame.lod.z > 0.5) {
        // Mirrors and the reflection cubes have a road shader of their own
        // (0406a4c0): the base and the rubber on it, no detail, no variation,
        // its colour times Mirror_ColorMultiplier (0.25 at Imola, 2 at
        // Kyalami; lit, once the water has darkened it)
        s.albedo = select(vec3<f32>(bm.z), bm.z * mat.base.rgb, mat.base_uv.z > 0.5);
        s.albedo = mix(s.albedo, mat.vars[5].rgb, clamp(ramp_shape(on_road.x, mat.vars[4].x) * mat.vars[4].y, 0.0, 1.0));
        let laid = clamp(ramp_shape(on_road.x, mat.vars[6].x) * mat.vars[6].y, 0.0, 1.0);
        s.base_col = s.albedo;
        s.wrap = mat.wrap.x;
        s.micro = mat.micro.x;
        s.alpha = 1.0;
        s.ao = 1.0;
        s.rough = clamp(select(bm.w, mat.blue.x * bm.w, mat.vars[2].z > 0.5), 0.15, 1.0);
        s.refl = select(clamp(mat.vars[3].z, 0.0, 1.0), mix(mat.vars[3].x, mat.vars[3].y, s.rough) * mat.vars[3].z, mat.vars[3].w > 0.5);
        s.refl = mix(s.refl, mat.vars[6].w, laid);
        s.rough = mix(s.rough, mat.vars[6].z, laid);
        s.n_ts = vec3<f32>(0.0, 0.0, 1.0);
        s.n_abs = normalize(tangents(in, ng) * map_normal(bm.xy, mat.blue.z));
        return s;
    }
    let rub = on_road.x;
    let wxz = in.world.xz * mat.green_uv.xy;
    let dm = textureSample(t_detail, s_wrap, wxz);
    // lift: the map alone unless Base_ModulateBaseColor (base_uv.z)
    var c = vec3<f32>(bm.z) * dm.r;
    if (mat.base_uv.z > 0.5) {
        c = c * mat.base.rgb;
    }
    if (mat.green.w > 0.5) {
        c = c * mat.green.rgb;
    }
    var vg = 1.0;
    if (mat.red.w > 0.5) {
        let vuv = uv_for(mat.red_uv.z, in) * mat.red_uv.xy;
        let vm = textureSample(t_red, s_wrap, vuv);
        let tint = select(vec3<f32>(1.0), mat.red.rgb, mat.red_uv.w > 0.5);
        // how much variation (the lift's v524/v532): all of it, or where the
        // vertex colour marks it (Vertex_UseVertexVariation, channel R), less
        // where rubber covers it
        var amt = 1.0;
        if (mat.layer_rough.w > 0.5) {
            let ch = i32(mat.layer_rough.w + 0.5) - 1;
            let vc = select(select(select(in.color.r, in.color.g, ch == 1), in.color.b, ch == 2), in.color.a, ch == 3);
            amt = clamp((vc + mat.ao.z) * mat.ao.w, 0.0, 1.0);
        }
        amt = clamp((1.0 - mat.vars[5].w * rub) * amt, 0.0, 1.0);
        c = mix(c, c * vm.r * tint, amt);
        // the marks tyres leave: the map's third channel
        if (rub > 0.0) {
            c = mix(c, c * vm.b * mat.red.rgb, clamp(ramp_shape(rub, mat.vars[4].z) * mat.vars[4].w, 0.0, 1.0));
        }
        // the lift's roughness term (v1640): x Variation.g, or by
        // max(Variation_Roughness x g, 0.045) when ModulateRoughness - only
        // where the map has a g (not BC4, which reads g = 0)
        if (mat.layer_rough.z > 0.5) {
            vg = mix(1.0, select(vm.g, max(mat.layer_rough.x * vm.g, 0.045), mat.layer_rough.y > 0.5), amt);
        }
    }
    // dirt and wear over it all (the lift's v953..v974)
    // the detail map's AO; the vertices' with it only when it is modulated
    // (Detail_ModulateAmbientOcclusion: the lift's v1617)
    let laid = clamp(ramp_shape(rub, mat.vars[6].x) * mat.vars[6].y, 0.0, 1.0);
    s.ao = dm.b;
    if (mat.vars[2].y > 0.5) {
        s.ao = dm.b * mat.vars[2].x * mix(select(mat.vars[2].x, vertex_ao(in, mat.vars[2].x), mat.vao.x > 0.5), mat.vars[7].x, laid);
    }
    var imp = vec4<f32>(0.5, 0.5, 1.0, 1.0);
    if (mat.vars[0].w > 0.5) {
        imp = textureSample(t_ao, s_wrap, in.world.xz * mat.vars[0].xy);
        c = c * imp.z * mat.vars[1].rgb;
        s.ao = s.ao * imp.w * mat.vars[1].w;
    }
    c = mix(c, mat.vars[5].rgb, clamp(ramp_shape(rub, mat.vars[4].x) * mat.vars[4].y, 0.0, 1.0));
    s.albedo = c;
    s.base_col = c;
    s.wrap = mat.wrap.x;
    s.micro = mat.micro.x;
    s.alpha = 1.0;
    s.n_ts = vec3<f32>(0.0, 0.0, 1.0);
    let tb = tangents(in, ng);
    var nw = normalize(tb * map_normal(bm.xy, mat.blue.z));
    nw = normalize(mix(nw, ng, clamp(min(mat.vars[7].z, mat.vars[7].y * rub), 0.0, 1.0)));
    // the lift's v1537..v1640: Base_Roughness x map, the reflectance from it
    // (rough patches reflect more), then x detail x variation
    // (rubber: a roughness and reflectance of its own, under the detail's)
    var r0 = clamp(select(bm.w, mat.blue.x * bm.w, mat.vars[2].z > 0.5), 0.045, 1.0);
    s.refl = select(clamp(mat.vars[3].z, 0.0, 1.0), mix(mat.vars[3].x, mat.vars[3].y, r0) * mat.vars[3].z, mat.vars[3].w > 0.5);
    s.refl = mix(s.refl, mat.vars[6].w, laid);
    r0 = mix(r0, mat.vars[6].z, laid);
    s.rough = clamp(r0 * select(dm.g, max(max(mat.blue.y, 0.045) * dm.g, 0.045), mat.vars[2].w > 0.5) * vg, 0.045, 1.0);
    if (mat.green_uv.w > 0.5) {
        let dn = textureSample(t_red_n, s_wrap, wxz).xyz * 2.0 - 1.0;
        // (x, -y) of the detail normal leans the bare surface's X / Z, and
        // that goes onto the base map's. (⚠ It was added at half: the grain
        // lay flat, a road had no dark between its stones)
        let d = normalize(dn);
        nw = on_normal(ng, nw, normalize(vec3<f32>(ng.x + d.x, ng.y, ng.z - d.y)), mat.green_uv.z);
    }
    if (mat.vars[0].w > 0.5) {
        nw = normalize(nw);
        nw = on_normal(ng, nw, normalize(tb * map_normal(imp.xy, 1.0)), mat.vars[0].z);
    }
    s.n_abs = normalize(nw);
    return s;
}

fn surface(in: VsOut, ng: vec3<f32>) -> Surface {
    if (mat.base.w > 0.5 && mat.base.w < 2.5) {
        on_road = road_cell(in.world);
    }
    if (mat.splat.x > 8.5) {
        return road_surface(in, ng);
    }
    var s: Surface;
    s.wrap = mat.wrap.x;
    s.micro = mat.micro.x;
    s.refl = mat.surf.y;
    s.n_ts = vec3<f32>(0.0, 0.0, 1.0);
    s.rough = mat.surf.x;
    s.ao = 1.0;
    s.base_w = 1.0;
    s.metal = max(mat.metal.x, 0.0);
    let buv = placed(uv_for(mat.base_uv.z, in) * select(vec2<f32>(1.0), mat.base_uv.xy, abs(mat.base_uv.x) > 1e-5), 0);
    var base = vec4<f32>(1.0);
    if (mat.base_uv.w > 0.5) {
        base = base_sample(t_base, in, ng, buv);
        if (mat.base_uv.w > 1.5) {
            base = vec4<f32>(1.0, 1.0, 1.0, base.a);
        }
    }
    s.albedo = base.rgb * mat.base.rgb;
    s.alpha = base.a * mat.dmask.y;
    // grass cards take the colour of the ground they stand on, as much as the
    // material wants (Pigment_BaseColorIntensity) and where the alpha of their
    // subsurface map says so (03bbdf70): ⚠ without that yellow stalks were black
    let has_sss = mat.splat.x < 0.5 && mat.blue.w > 0.5 && mat.base.w > 2.5 && mat.base.w < 3.5;
    var sm = vec4<f32>(1.0);
    if (has_sss) {
        sm = textureSample(t_blue, s_wrap, buv);
    }
    var pig = vec3<f32>(0.0);
    if (mat.extra.x > 0.5) {
        pig = ground_pigment(in.world.xz) - 1.0;
        s.albedo = clamp(s.albedo * (1.0 + clamp(mat.scf.w * sm.a, 0.0, 1.0) * pig), vec3<f32>(0.0), vec3<f32>(1.0));
    } else if (mat.gi.w > 0.5) {
        // a tree's own colour variant
        s.albedo = min(s.albedo * mix(vec3<f32>(1.0), in.tint.rgb, mat.scf.w), vec3<f32>(1.0));
    }
    // the subsurface map rides in the blue layer slot (track.rs): grass
    // tinted by the ground pigment, foliage as it is
    if (has_sss) {
        var tint = 1.0 + mat.extra.y * sm.a * pig;
        if (mat.extra.x < 0.5 && mat.gi.w > 0.5) {
            tint = mix(vec3<f32>(1.0), in.tint.rgb, mat.extra.y);
        }
        s.sss = sm.rgb * mat.blue.rgb * tint;
        s.sss_amt = clamp((mat.blue.w - 1.0) * select(1.0, sm.a, mat.layer_rough.x > 0.5), 0.0, 1.0);
        // the pigmented colour is clamped: Subsurface_Color goes past 10
        if (mat.gi.w > 0.5) {
            s.sss = clamp(s.sss, vec3<f32>(0.0), vec3<f32>(1.0));
        }
    }
    if (mat.flags.x > 0.5 && !LEAN && mat.base_tri.x > 0.0) {
        // (⚠ by the mesh's own tangents the stones in the wire cages at Brands
        // Hatch were lit from everywhere)
        s.n_ts = world_n_ts(t_base_n, abs(mat.nscale.x), base_cfg(), in, ng);
    } else if (mat.flags.x > 0.5) {
        s.n_ts = unpack_scaled(mat.nscale.x, base_sample(t_base_n, in, ng, select(buv, uv_for(mat.normal_uv[0].z, in) * mat.normal_uv[0].xy, mat.normal_uv[0].w > 0.5)));
    }
    if (mat.flags.y > 0.5) {
        let own = mat.rough_uv.xy;
        s.rough = clamp(base_sample(t_base_r, in, ng, select(buv, uv_for(select(0.0, 1.0, own.x < 0.0), in) * abs(own), own.x != 0.0)).r * mat.emit_uv.w, 0.045, 1.0);
    }
    if (mat.flags.z > 0.5) {
        s.alpha = flip_sample(t_opacity, buv).r * mat.dmask.y;
    }
    if (cut_plain()) {
        s.alpha = cut_map(buv);
    }

    s.base_col = s.albedo;
    // ---- splat layers ----
    let mode = mat.splat.x;
    var occ = vec3<f32>(1.0);
    var layer_w = vec4<f32>(0.0, 0.0, 0.0, 1.0);
    if (mode > 0.5) {
        var wts = vec3<f32>(0.0);
        if (mode < 1.5) {
            wts = textureSample(t_splat, s_wrap, splat_at(uv_for(mat.splat.y, in) * mat.splat_uv.xy)).rgb;
        } else if (mode < 2.5) {
            // the vertex colour is stored / 255
            wts = clamp(in.color.rgb * 255.0 * mat.splat_const.w, vec3<f32>(0.0), vec3<f32>(1.0));
        } else {
            wts = mat.splat_const.rgb;
        }
        if (mat.base.w > 1.5 && mat.base.w < 2.5) {
            // (DynamicTrackMultilayer: its Blue layer is the rubbered paint)
            wts.z = clamp(wts.z + on_road.x, 0.0, 1.0);
        }
        // As the game's UberBiplanar does it (lift of shader 0x034e5ce0):
        // unless Splatmap_DisableRestrictBlendToTwoLayers, the weakest of
        // the three is dropped; base takes saturate(1 - r - g - b); then
        // either a normalised weighted SUM, or (Splatmap_MultiplyBaseColor) a
        // PRODUCT of lerp(1, layer, w) terms.
        let flags = u32(mat.extra.w + 0.5);
        let top = select(1.0, 8.0, ac1_toned());
        // bit 7: TrafficVehicleMaterial, UberVehicleMaterial's splat (SPEC_uber
        // 3 / 5): no layer dropped, no contrast, Base -> Red -> Green -> Blue
        // each a lerp by its own saturated weight, later layers on top
        let vehicle = (flags & 128u) != 0u;
        if ((flags & 2u) == 0u && !vehicle) {
            let mn = min(min(wts.x, wts.y), wts.z);
            wts = wts * select(vec3<f32>(1.0), vec3<f32>(0.0), wts == vec3<f32>(mn));
        }
        // (before the layers we do not draw are dropped: what they cover is
        // not the Base layer's either)
        s.base_w = clamp(1.0 - dot(clamp(wts, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(1.0)), 0.0, 1.0);
        let all = clamp(wts, vec3<f32>(0.0), vec3<f32>(1.0));
        wts = all * min(vec3<f32>(mat.red.w, mat.green.w, mat.blue.w), vec3<f32>(1.0));
        // contrast: push towards the dominant layer (cheap height-blend stand-in)
        let c = max(mat.splat.w, 1.0);
        if (c > 1.0 && !vehicle) {
            wts = pow(wts, vec3<f32>(c));
        }
        // (a layer that is off keeps its share, and gives nothing for it:
        // 0396e720. Eifel's tarmac without lines has the lines' layer off, and
        // twice the reflectance of its neighbours to make up for it)
        var wbase = clamp(1.0 - wts.x - wts.y - wts.z, 0.0, 1.0);
        var wsum = max(wbase + wts.x + wts.y + wts.z, 1e-4);
        if (mat.layer_ns.w > 0.5) {
            wbase = s.base_w;
            wsum = max(wbase + dot(select(all, wts, c > 1.0), vec3<f32>(1.0)), 1e-3);
        }
        layer_w = vec4<f32>(wts, wbase) / wsum;
        let multiply = (flags & 1u) != 0u;
        let nmask = u32(mat.splat.z + 0.5);
        if (mat.layer_ns.w > 0.5) {
            s.n_ts = normalize(vec3<f32>(s.n_ts.xy * mat.surf.z, s.n_ts.z));
        }
        let base_n = s.n_ts;
        var lr = vec3<f32>(1.0);
        var lg = vec3<f32>(1.0);
        var lb = vec3<f32>(1.0);
        var la = vec3<f32>(1.0);
        let op = u32(mat.base_tri.w + 0.5);
        let glows = vec3<bool>(mat.layer_glow[0].w > 0.5, mat.layer_glow[1].w > 0.5, mat.layer_glow[2].w > 0.5);
        s.room = vec3<f32>(0.0);
        var rgh = s.rough * wbase;
        // (a layer's roughness below 0: the times of its map, which rides in
        // whichever slot the material leaves free)
        var own_r = mat.layer_rough.xyz;
        var nts = s.n_ts * wbase;
        if (wts.x > 0.003) {
            let t = layer_sample(t_red, mat.red_uv, in, ng, 1);
            lr = t.rgb * mat.red.rgb;
            la.x = t.a * (mat.red.w - 1.0);
            if (!LEAN && glows.x) { s.room += layer_light(mat.layer_glow[0], lr, layer_sample(t_red_m, mat.red_uv, in, ng, 1).rgb) * wts.x; }
            if (!LEAN && (op & 1u) != 0u) { la.x = layer_sample(t_red_m, mat.red_uv, in, ng, 1).r * select(1.0, la.x, (op & 8u) != 0u); }
            if (own_r.x < 0.0 && !vehicle) {
                own_r.x = layer_rgh(t_detail, -own_r.x, 1, mat.red_uv, in, ng);
            }
            rgh += own_r.x * wts.x;
            nts += select(vec3<f32>(0.0, 0.0, 1.0), layer_normal(t_red_n, mat.red_uv, in, ng, 1), (nmask & 1u) != 0u) * wts.x;
            occ.x = layer_occ(t_red_m, 1, mat.red_uv, in, ng);
        }
        if (wts.y > 0.003) {
            let t = layer_sample(t_green, mat.green_uv, in, ng, 2);
            lg = t.rgb * mat.green.rgb;
            la.y = t.a * (mat.green.w - 1.0);
            if (!LEAN && glows.y) { s.room += layer_light(mat.layer_glow[1], lg, layer_sample(t_green_m, mat.green_uv, in, ng, 2).rgb) * wts.y; }
            if (!LEAN && (op & 2u) != 0u) { la.y = layer_sample(t_green_m, mat.green_uv, in, ng, 2).r * select(1.0, la.y, (op & 16u) != 0u); }
            if (own_r.y < 0.0 && !vehicle) {
                own_r.y = layer_rgh(t_metal, -own_r.y, 2, mat.green_uv, in, ng);
            }
            rgh += own_r.y * wts.y;
            nts += select(vec3<f32>(0.0, 0.0, 1.0), layer_normal(t_green_n, mat.green_uv, in, ng, 2), (nmask & 2u) != 0u) * wts.y;
            occ.y = layer_occ(t_green_m, 2, mat.green_uv, in, ng);
        }
        if (wts.z > 0.003) {
            let t = layer_sample(t_blue, mat.blue_uv, in, ng, 3);
            lb = t.rgb * mat.blue.rgb;
            la.z = t.a * (mat.blue.w - 1.0);
            if (!LEAN && glows.z) { s.room += layer_light(mat.layer_glow[2], lb, layer_sample(t_blue_m, mat.blue_uv, in, ng, 3).rgb) * wts.z; }
            if (!LEAN && (op & 4u) != 0u) { la.z = layer_sample(t_blue_m, mat.blue_uv, in, ng, 3).r * select(1.0, la.z, (op & 32u) != 0u); }
            if (own_r.z < 0.0 && !vehicle) {
                own_r.z = layer_rgh(t_splat, -own_r.z, 3, mat.blue_uv, in, ng);
            }
            rgh += own_r.z * wts.z;
            nts += select(vec3<f32>(0.0, 0.0, 1.0), layer_normal(t_blue_n, mat.blue_uv, in, ng, 3), (nmask & 4u) != 0u) * wts.z;
            occ.z = layer_occ(t_blue_m, 3, mat.blue_uv, in, ng);
        }
        var alb: vec3<f32>;
        let road = mat.base.w > 0.5 && mat.base.w < 1.5;
        if (vehicle) {
            // the mask (OW_cars_mask) is R body paint, G rims, B black
            // trim: a traffic car's own colour (traffic.rs body_colors)
            // replaces the Red layer's constant (Red_Basecolor, a mid grey;
            // traffic layers carry no maps: the colour alone)
            if (in.tint.w > 0.5) {
                lr = in.tint.rgb;
            }
            // a layer that does not override roughness leaves it
            // (layer_rough < 0); no layer normals (none set CombineNormal)
            alb = mix(mix(mix(s.albedo, lr, wts.x), lg, wts.y), lb, wts.z);
            var r = s.rough;
            r = mix(r, select(mat.layer_rough.x, r, mat.layer_rough.x < 0.0), wts.x);
            r = mix(r, select(mat.layer_rough.y, r, mat.layer_rough.y < 0.0), wts.y);
            r = mix(r, select(mat.layer_rough.z, r, mat.layer_rough.z < 0.0), wts.z);
            rgh = r * wsum;
            nts = s.n_ts * wsum;
        } else if (road) {
            // DynamicTrack is its own shader, not the lifted UberBiplanar: its
            // weights are the runtime rubber/dirt map. Treat every layer as a
            // grain over the base map, normalised by the layer's own mean
            // (its smallest mip), so the base keeps the road's brightness.
            let nr = lr / max(dot(textureSampleLevel(t_red, s_wrap, vec2<f32>(0.5), 16.0).rgb, vec3<f32>(0.333)), 0.03);
            let nb = lb / max(dot(textureSampleLevel(t_blue, s_wrap, vec2<f32>(0.5), 16.0).rgb, vec3<f32>(0.333)), 0.03);
            alb = s.albedo * mix(vec3<f32>(1.0), clamp(nr, vec3<f32>(0.0), vec3<f32>(2.5)), wts.x * 0.6)
                           * mix(vec3<f32>(1.0), clamp(nb, vec3<f32>(0.0), vec3<f32>(2.5)), wts.z * 0.6);
        } else if (multiply) {
            alb = mix(vec3<f32>(1.0), s.albedo, wbase / wsum)
                * mix(vec3<f32>(1.0), lr, wts.x)
                * mix(vec3<f32>(1.0), lg, wts.y)
                * mix(vec3<f32>(1.0), lb, wts.z);
        } else {
            alb = (s.albedo * wbase + lr * wts.x + lg * wts.y + lb * wts.z) / wsum;
        }
        if (!LEAN && mat.room.w > 0.5) {
            let c = room(in, ng);
            let w = wbase / wsum;
            alb += (c * mat.room_mix.y * w - alb) * mat.room_mix.x;
            s.room += c * mat.room_mix.z * w * wsum;
        }
        // ---- Detail (lift of 0x034e5ce0, end of the material block) ----
        // NOT a detail texture: the BASE map (the big baked colour, or the
        // kerb paint) re-tints whatever the layers made, scaled by
        // Detail_BaseColorMultiplier, faded out where the base itself shows
        // (ac1: may pass 1, its tone curve comes after: shade):
        //   out = saturate(layers * lerp(M * base, 1, base_weight))
        // This is what turns a brown grass tile green and a concrete grain
        // into blue/yellow kerbs.
        if (mat.detail.x > 0.5 && mat.detail2.z < 0.5 && !road && !vehicle) {
            let k = mat.detail.y * s.albedo;
            var mk = wbase / wsum;
            // Detail_UseDetailMasks: faded by the layers' masks instead
            // (1 - sat(sum of normalised weight x mask.r); no mask = 1)
            // ⚠ Not in a mirror: its shaders have no such masks (03e2db20,
            // 0408da00). With them Brands Hatch's verge, green ahead of the
            // car, was a blueish brown behind it.
            if (mat.dmask.x > 0.5 && !side_view()) {
                var ms = 0.0;
                if (wts.x > 0.003) { ms += layer_sample(t_red_m, mat.red_uv, in, ng, 1).r * wts.x; }
                if (wts.y > 0.003) { ms += layer_sample(t_green_m, mat.green_uv, in, ng, 2).r * wts.y; }
                if (wts.z > 0.003) { ms += layer_sample(t_blue_m, mat.blue_uv, in, ng, 3).r * wts.z; }
                mk = 1.0 - clamp(ms / wsum, 0.0, 1.0);
            }
            alb = clamp(alb * (k + (vec3<f32>(1.0) - k) * mk), vec3<f32>(0.0), vec3<f32>(top));
        }
        // a blended material's alpha goes with the colours (lift 034e5ce0:
        // Spa's pit wall panes are dirt, times a layer that is nothing but an
        // alpha of 0.43)
        if (!LEAN && mat.surf.w <= 0.0 && !vehicle && (mat.base.w < 0.5 || mat.base.w > 2.5)) {
            let f = mix(vec3<f32>(1.0), la, wts);
            s.alpha = select((s.alpha * wbase + dot(la, wts)) / wsum, s.alpha * f.x * f.y * f.z, multiply);
        }
        s.room = s.room / wsum;
        rgh = rgh / wsum;
        s.wrap = (mat.wrap.x * wbase + dot(mat.wrap.yzw, wts)) / wsum;
        s.micro = (mat.micro.x * wbase + dot(mat.micro.yzw, wts)) / wsum;
        // each layer's reflectance: a pit wall's concrete has a fifth of the
        // mirror its paint has
        if (mat.layer_ns.w > 0.5) {
            s.refl = (s.refl * wbase + dot(unpack4x8unorm(u32(mat.layer_rough.w)).xyz, wts)) / wsum;
        }
        // Splatmap_MultiplyRoughness: the product of every layer present
        if ((flags & 512u) != 0u && !vehicle) {
            rgh = s.rough * select(1.0, own_r.x, wts.x > 0.003)
                          * select(1.0, own_r.y, wts.y > 0.003)
                          * select(1.0, own_r.z, wts.z > 0.003);
        }
        // Detail_Roughness: part of the way back to the base's own (the
        // white run-off at Paul Ricard has layers of roughness 0)
        if (mat.detail.z != 0.0 && !road && !vehicle) {
            rgh = rgh + mat.detail.z * (s.rough - rgh);
        }
        nts = normalize(nts);
        // Detail_Normal (lift 03935340): the base's normal, turned as the
        // layers turned the surface. The stones in Brands Hatch's cages are
        // nothing else but this.
        if (mat.detail2.x != 0.0 && mat.flags.x > 0.5 && !road && !vehicle) {
            let t = nts - base_n * layer_w.w;
            let k = sqrt(max(2.0 * (1.0 + t.z), 1e-4));
            let q = vec3<f32>(-t.y, t.x, 0.0) / k;
            let w = (1.0 + t.z) / k;
            let r = q * (2.0 * dot(q, base_n)) + base_n * (w * w - dot(q, q)) + cross(q, base_n) * (2.0 * w);
            nts = normalize(mix(nts, r, mat.detail2.x) + vec3<f32>(0.0, 0.0, 1e-4));
        }
        s.albedo = clamp(alb, vec3<f32>(0.0), vec3<f32>(top));
        s.rough = clamp(rgh, 0.045, 1.0);
        s.n_ts = nts;
    }

    if (!LEAN && mode < 0.5 && mat.room.w > 0.5) {
        let c = room(in, ng);
        s.albedo += (c * mat.room_mix.y - s.albedo) * mat.room_mix.x;
        s.room = c * mat.room_mix.z;
    }

    if (mode < 0.5 && !ac1_toned()) {
        s.albedo = min(s.albedo, vec3<f32>(1.0));
        s.base_col = min(s.base_col, vec3<f32>(1.0));
    }

    // ---- metalness: the map replaces the constant, the layers by weight ----
    if (mat.maps.x > 0.5) {
        s.metal = clamp(textureSample(t_metal, s_wrap, select(buv, uv_for(1.0, in), mat.maps.y > 0.5)).r, 0.0, 1.0);
    }
    if (mode > 0.5 && mode < 8.5) {
        let lm = select(mat.metal.yzw, vec3<f32>(s.metal), mat.metal.yzw < vec3<f32>(0.0));
        let bm = s.metal;
        s.metal = s.metal * layer_w.w + dot(lm, layer_w.xyz);
        if (mat.detail.w > 0.0) {
            // (as the game writes it, all metal where the base shows alone)
            s.metal = clamp(max(s.metal, mix(mat.detail.w * bm, 1.0, layer_w.w)), 0.0, 1.0);
        }
    }
    // ---- a prop's colour variant (lift 0392e150) ----
    if (mat.maps.z > 0.0) {
        var k = mat.maps.z;
        if (mat.maps.w > 0.5) {
            let c = textureSample(t_opacity, s_wrap, in.uv).rgb;
            k *= select(select(c.z, c.y, in.tint.w < 0.2), c.x, in.tint.w < 0.1);
        }
        s.albedo = clamp(s.albedo * (vec3<f32>(1.0) + clamp(k, 0.0, 1.0) * (in.tint.rgb - vec3<f32>(1.0))), vec3<f32>(0.0), vec3<f32>(1.0));
    }

    // ---- material AO map (Uber: lerp by strength; Subsurface: x strength) ----
    if (mat.ao.y > 0.5 && mat.splat.x < 8.5) {
        let own_uv = mat.ao.y > 2.5;
        let a = clamp(textureSample(t_ao, s_wrap, select(buv, uv_for(1.0, in), own_uv)).r, 0.0, 1.0);
        s.ao = select(clamp(a * mat.ao.x, 0.0, 1.0), clamp(1.0 + (a - 1.0) * mat.ao.x, 0.0, 1.0), mat.ao.y < 1.5 || own_uv);
        if (mat.layer_ao.w > 0.5) {
            s.ao = a * mat.ao.x;
        }
    } else if (mat.layer_ao.w > 0.5) {
        s.ao = mat.ao.x;
    }
    // (the Uber family's, lift 03935340: map x strength, or that alone; each
    // layer's by its weight, or all of them one after the other)
    if (mat.layer_ao.w != 0.0) {
        let own = s.ao;
        if (mode > 0.5 && (mat.layer_ao.w > 1.5 || mat.layer_ao.w < -1.5)) {
            let k = vec3<f32>(1.0) + (occ - vec3<f32>(1.0)) * layer_w.xyz;
            s.ao = s.ao * k.x * k.y * k.z;
        } else if (mode > 0.5) {
            s.ao = own * layer_w.w + dot(occ, layer_w.xyz);
        }
        if (mode > 0.5 && mat.detail2.y >= 0.0) {
            let d = mat.detail2.y * own;
            s.ao = s.ao * (d + (1.0 - d) * layer_w.w);
        }
        if (mat.vao.x < 0.5) {
            s.ao = clamp(s.ao, 0.0, 1.0);
        }
    }
    // ---- vertex AO (Vertex_AmbientOcclusionChannel / Intensity / Offset) ----
    if (mat.vao.x > 0.5) {
        s.ao = vertex_ao(in, s.ao);
    }
    return s;
}

/// One of the base's maps: by its UVs, or laid on by the world.
fn base_sample(tex: texture_2d<f32>, in: VsOut, ng: vec3<f32>, uv: vec2<f32>) -> vec4<f32> {
    if (!LEAN && mat.base_tri.x > 0.0) {
        return world_sample(tex, base_cfg(), in.world, ng);
    }
    return flip_sample(tex, uv);
}

/// How `world_sample` lays the base: as the layers, by its shader. In a mirror
/// from above alone, whichever it is (03dd6690): stripes down a wall there.
fn base_cfg() -> vec4<f32> {
    return vec4<f32>(mat.base_tri.x, mat.base_tri.z, select(200.0, 100.0, mat.base_tri.y <= 0.0 || side_view()), mat.base_tri.y);
}

/// The normal `world_normal` makes, in the frame `lit` lays a normal out in.
fn world_n_ts(tex: texture_2d<f32>, k: f32, cfg: vec4<f32>, in: VsOut, n: vec3<f32>) -> vec3<f32> {
    let tp = in.tangent.xyz - n * dot(n, in.tangent.xyz);
    if (dot(tp, tp) <= 1e-10) {
        return vec3<f32>(0.0, 0.0, 1.0);
    }
    let t = normalize(tp);
    let b = cross(t, n) * select(-1.0, 1.0, in.tangent.w >= 0.0) * BT_GAME;
    return world_normal(tex, k, cfg, in.world, n) * mat3x3<f32>(t, b, n);
}

/// A flipbook's map at this moment (lift 038eb360): two frames of the sheet,
/// mixed.
fn flip_sample(tex: texture_2d<f32>, uv: vec2<f32>) -> vec4<f32> {
    if (mat.flip.x < 0.5) {
        return textureSample(tex, s_wrap, uv);
    }
    let cell = 1.0 / mat.flip.xy;
    let n = mat.flip.x * mat.flip.y;
    let t = fract(frame.clouds3.x * mat.flip.z / n) * n;
    let a = floor(t);
    let b = (a + 1.0) - select(0.0, n, a + 1.5 > n);
    let f = fract(uv);
    // (the game's bias of -3 undone here: ours are the frame's own gradients)
    let dx = dpdx(uv) * cell;
    let dy = dpdy(uv) * cell;
    let ca = vec2<f32>(a - floor((a + 0.5) * cell.x) * mat.flip.x, floor((a + 0.5) * cell.x));
    let cb = vec2<f32>(b - floor((b + 0.5) * cell.x) * mat.flip.x, floor((b + 0.5) * cell.x));
    let pa = textureSampleGrad(tex, s_wrap, (ca + f) * cell, dx, dy);
    if (mat.flip.w < 0.5) {
        return pa;
    }
    return mix(pa, textureSampleGrad(tex, s_wrap, (cb + f) * cell, dx, dy), fract(t));
}

/// What a material gives off, in the scene's own light (track.rs
/// TrackMatUniform.emit); `albedo` its finished colour.
fn emission(in: VsOut, s: Surface, albedo: vec3<f32>) -> vec3<f32> {
    let bits = u32(mat.emit.x + 0.5);
    let ei = -2.0 - mat.emissive.w;
    var e = mat.emissive.rgb;
    let t = s.glow_t.rgb;
    if ((bits & 2u) != 0u) {
        // (its red masks the base colour; coloured under the Modulation flag)
        e = s.base_col * select(1.0, t.r, (bits & 1u) != 0u) * select(vec3<f32>(1.0), mat.emissive.rgb, (bits & 5u) == 5u);
    } else if ((bits & 1u) != 0u) {
        e = t * select(vec3<f32>(1.0), mat.emissive.rgb, (bits & 4u) != 0u);
    }
    e *= ei;
    var o = e * s.base_w;
    if ((bits & 32u) != 0u) {
        o = e * mat.emit.y * albedo;
    } else if ((bits & 16u) != 0u) {
        o += e * mat.emit.y;
    }
    if ((bits & 8u) != 0u) {
        let c = i32(mat.emit.w + 0.5);
        o *= mat.emit.z * select(select(select(in.color.a, in.color.b, c == 2), in.color.g, c == 1), in.color.r, c == 0);
    }
    return max(o, vec3<f32>(0.0));
}

// ------------------------------------------------------------- terrain ----

// the free roam map's ground (terrain.rs, which says what the game does)
struct TerFrame {
    // xz the camera, y the finest level's reach, w a NaN
    eye: vec4<f32>,
    // x holes count below this level
    k: vec4<f32>,
    // per photo level: xy the window's centre, z its half side, metres
    sat: array<vec4<f32>, 5>,
};

struct TerMat {
    // rgb Basecolor, w map layer
    base: vec4<f32>,
    // xy world UV scale, roughness = map x z + w
    uv: vec4<f32>,
    // the photo's near and middle bands: x strength, y distance, z length,
    // w mip; then x modulation, y z clamps, w normal scale / reflectance
    near0: vec4<f32>,
    near1: vec4<f32>,
    mid0: vec4<f32>,
    mid1: vec4<f32>,
    // the far band: x strength, y modulation, z w clamps
    far0: vec4<f32>,
    // SpecularScale: x close, y far, z w the distances
    spec: vec4<f32>,
    // LightWrap x (y x the sun's height + z), w MicroShadows + 2 x has map
    wrap: vec4<f32>,
};

@group(1) @binding(30) var t_ter_h: texture_2d_array<u32>;
@group(1) @binding(31) var t_ter_sat: texture_2d_array<f32>;
@group(1) @binding(32) var t_ter_col: texture_2d_array<f32>;
@group(1) @binding(33) var t_ter_nrm: texture_2d_array<f32>;
@group(1) @binding(34) var<uniform> ter: TerFrame;
@group(1) @binding(35) var<uniform> ter_mats: array<TerMat, 64>;

/// Texel p of level l: height x 64 in 16 bits, material in 6, bit 24 a hole,
/// bit 31 nothing there. The texture is a window that wraps round.
fn ter_texel(l: i32, p: vec2<i32>) -> u32 {
    return textureLoad(t_ter_h, p & vec2<i32>(511), l, 0).r;
}

fn ter_y(l: i32, p: vec2<i32>) -> f32 {
    return f32(ter_texel(l, p) & 0xffffu) * 0.015625;
}

/// The ground's normal at a texel, from the four beside it.
fn ter_normal(l: i32, p: vec2<i32>, texel: f32) -> vec3<f32> {
    return normalize(vec3<f32>(ter_y(l, p - vec2<i32>(1, 0)) - ter_y(l, p + vec2<i32>(1, 0)), 2.0 * texel,
                               ter_y(l, p - vec2<i32>(0, 1)) - ter_y(l, p + vec2<i32>(0, 1))));
}

@vertex
fn vs_terrain(@location(0) at: vec3<i32>, @builtin(vertex_index) vi: u32) -> VsOut {
    let p = at.xy + vec2<i32>(i32(vi % 17u), i32(vi / 17u));
    let l = at.z;
    let texel = 0.5 * f32(1u << u32(l));
    let t = ter_texel(l, p);
    let xz = vec2<f32>(p) * texel;
    var y = f32(t & 0xffffu) * 0.015625;
    var n = ter_normal(l, p, texel);
    // the outer quarter of the level's reach slides onto the next level's
    // surface: there where that one takes over
    let d = length(xz - ter.eye.xz) / (ter.eye.y * f32(1u << u32(l)));
    let k = select(clamp((d - 0.72) / 0.25, 0.0, 1.0), 0.0, l == 7);
    if (k > 0.0) {
        let q = p >> vec2<u32>(1u);
        let r = q + (p & vec2<i32>(1));
        y = mix(y, 0.5 * (ter_y(l + 1, q) + ter_y(l + 1, r)), k);
        n = normalize(mix(n, ter_normal(l + 1, q, 2.0 * texel) + ter_normal(l + 1, r, 2.0 * texel), k * 0.5));
    }
    if ((t & 0x80000000u) != 0u || ((t & 0x1000000u) != 0u && f32(l) < ter.k.x)) {
        // as the game: no triangle that touches a hole
        y = ter.eye.w;
    }
    var out: VsOut;
    out.world = vec3<f32>(xz.x, y, xz.y);
    out.clip = frame.view_proj * vec4<f32>(out.world, 1.0);
    out.normal = n;
    out.uv = xz;
    out.tangent = vec4<f32>(-1.0, 0.0, 0.0, 1.0);
    out.color = vec4<f32>(1.0);
    out.uv1 = xz;
    out.inst = vec4<f32>(0.0, 0.0, 1.0, 0.0);
    out.tint = vec4<f32>(f32(l), 0.0, 0.0, 0.0);
    out.lamps = vec4<f32>(0.0);
    return out;
}

/// The aerial photo at `mip` (1 m x 2^mip a texel), or the finest level
/// whose window reaches `p`.
fn ter_photo(p: vec2<f32>, mip: f32) -> vec3<f32> {
    var k = clamp(i32(mip), 0, 4);
    while (k < 4 && max(abs(p.x - ter.sat[k].x), abs(p.y - ter.sat[k].y)) > ter.sat[k].z) {
        k += 1;
    }
    let w = 1.0 / (1024.0 * f32(1u << u32(k)));
    let c = textureSampleLevel(t_ter_sat, s_wrap, p * w, k, 0.0).rgb;
    let f = mip - f32(k);
    if (f <= 0.0 || k == 4) {
        return c;
    }
    return mix(c, textureSampleLevel(t_ter_sat, s_wrap, p * w * 0.5, k + 1, 0.0).rgb, f);
}

fn ter_band(c: vec3<f32>, modulation: f32, lo: f32, hi: f32) -> vec3<f32> {
    return (min(max(c, vec3<f32>(lo)), vec3<f32>(hi)) - vec3<f32>(1.0)) * modulation + vec3<f32>(1.0);
}

fn ter_surface(in: VsOut) -> Surface {
    let p = in.world.xz;
    let dx = dpdx(p);
    let dy = dpdy(p);
    let dist = length(in.world - frame.eye.xyz);
    // the texel of the photo a pixel covers
    let foot = max(log2(max(max(length(dx), length(dy)), 1e-3)) + frame.lod.x, 0.0);
    let bias = exp2(frame.lod.x);
    let l = i32(in.tint.x + 0.5);
    let g = p / (0.5 * f32(1u << u32(l)));
    let i = vec2<i32>(floor(g));
    let f = fract(g);
    var id: array<u32, 4>;
    var w = array<f32, 4>((1.0 - f.x) * (1.0 - f.y), f.x * (1.0 - f.y), (1.0 - f.x) * f.y, f.x * f.y);
    for (var c = 0; c < 4; c++) {
        id[c] = (ter_texel(l, i + vec2<i32>(c & 1, c >> 1u)) >> 16u) & 63u;
        for (var b = 0; b < c; b++) {
            if (id[b] == id[c]) {
                w[b] += w[c];
                w[c] = 0.0;
                break;
            }
        }
    }
    var s: Surface;
    s.albedo = vec3<f32>(0.0);
    s.alpha = 1.0;
    s.n_ts = vec3<f32>(0.0, 0.0, 1.0);
    s.ao = 1.0;
    s.n_world = vec3<f32>(0.0);
    s.sss = vec3<f32>(0.0);
    s.base_w = 1.0;
    s.glow_t = vec4<f32>(1.0);
    var nxy = vec2<f32>(0.0);
    // the photo where each of the bands reads it, once (most pixels have one
    // material, and one band)
    for (var c = 0; c < 4; c++) {
        if (w[c] < 0.004) {
            continue;
        }
        let m = ter_mats[id[c]];
        let layer = i32(m.base.w + 0.5);
        let uv = p * m.uv.xy;
        let gx = dx * m.uv.xy * bias;
        let gy = dy * m.uv.xy * bias;
        let t = textureSampleGrad(t_ter_col, s_wrap, uv, layer, gx, gy);
        let near = clamp(m.near0.y - dist, 0.0, m.near0.z) / m.near0.z;
        let mid = clamp(clamp(m.mid0.y - dist, 0.0, m.mid0.z) / m.mid0.z - near, 0.0, 1.0);
        let far = clamp(1.0 - near - mid, 0.0, 1.0);
        var photo = vec3<f32>(0.0);
        if (near > 0.0) {
            photo += near * m.near0.x * ter_band(ter_photo(p, m.near0.w), m.near1.x, m.near1.y, m.near1.z);
        }
        if (mid > 0.0) {
            photo += mid * m.mid0.x * ter_band(ter_photo(p, m.mid0.w), m.mid1.x, m.mid1.y, m.mid1.z);
        }
        if (far > 0.0) {
            photo += far * m.far0.x * ter_band(ter_photo(p, foot), m.far0.y, m.far0.z, m.far0.w);
        }
        let mapped = m.wrap.w >= 1.5;
        s.albedo += w[c] * select(vec3<f32>(1.0), t.rgb, mapped) * m.base.rgb * photo;
        s.rough += w[c] * max(t.a * m.uv.z + m.uv.w, 0.15);
        nxy += w[c] * m.near1.w * (textureSampleGrad(t_ter_nrm, s_wrap, uv, layer, gx, gy).xy * 2.0 - vec2<f32>(1.0));
        s.refl += w[c] * m.mid1.w;
        s.spec += w[c] * mix(m.spec.x, m.spec.y, clamp((dist - m.spec.z) / max(m.spec.w - m.spec.z, 1e-3), 0.0, 1.0));
        s.wrap += w[c] * m.wrap.x * max(m.wrap.y * frame.atm4.w + m.wrap.z, 0.0);
        s.micro += w[c] * (m.wrap.w - select(0.0, 2.0, mapped));
    }
    s.albedo = clamp(s.albedo, vec3<f32>(0.0), vec3<f32>(1.0));
    s.base_col = s.albedo;
    s.n_ts = vec3<f32>(nxy, sqrt(max(1.0 - dot(nxy, nxy), 1e-3)));
    return s;
}

// ------------------------------------------------------------- shading ----

fn ggx(n_dot_h: f32, a: f32) -> f32 {
    let a2 = a * a;
    let d = n_dot_h * n_dot_h * (a2 - 1.0) + 1.0;
    return a2 / max(PI * d * d, 1e-7);
}

fn env_brdf(f0: vec3<f32>, rough: f32, n_dot_v: f32) -> vec3<f32> {
    if (textureDimensions(t_brdf).x > 1u) {
        let ab = textureSampleLevel(t_brdf, s_clamp, vec2<f32>(n_dot_v, rough), 0.0).rg;
        return f0 * ab.x + vec3<f32>(ab.y * clamp(50.0 * f0.g, 0.0, 1.0));
    }
    let c0 = vec4<f32>(-1.0, -0.0275, -0.572, 0.022);
    let c1 = vec4<f32>(1.0, 0.0425, 1.04, -0.04);
    let r = vec4<f32>(rough) * c0 + c1;
    let a004 = min(r.x * r.x, exp2(-9.28 * n_dot_v)) * r.x + r.y;
    let ab = vec2<f32>(-1.04, 1.04) * a004 + vec2<f32>(r.z, r.w);
    // f90 as the game: sat(50 F0) - Reflectance 0.1-0.15 foliage has hardly
    // any edge reflection (it laid a grey-blue veil over every tree)
    return f0 * ab.x + vec3<f32>(ab.y * clamp(50.0 * f0.g, 0.0, 1.0));
}

/// Shadow casting for cutout materials: depth only, with the alpha test, so
/// a tree card casts its leaves and not its rectangle.
@fragment
fn fs_shadow(in: VsOut, @builtin(front_facing) front: bool) {
    var ng = normalize(in.normal);
    if (!front) {
        ng = -ng;
    }
    let s = surface(in, ng);
    // the same dithered coverage, in shadow-map texels: the 5x5 PCF then
    // reads a thin or fading card as part shadow instead of all or nothing
    if (mat.surf.w > 0.0 && cutout_drop(in.clip.xy, s.alpha)) {
        discard;
    }
}

/// The main view's cutouts, depth only (track.rs cut_pre): every discard
/// shade() makes, in its order, and nothing else. Keep the two in step:
/// a pixel dropped here and kept there is not drawn; the other way round
/// it is a hole in the picture with the card's depth.
@fragment
fn fs_pre(in: VsOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    if (in.inst.y > 0.0 && lod_dither(in.clip.xy, in.inst.y)) {
        discard;
    }
    if (mat.flags.w > 0.5) {
        let f = clamp((in.inst.x - frame.misc.z) / max(frame.misc.w - frame.misc.z, 1.0), 0.0, 1.0);
        if (f > 0.0 && dither(in.clip.xy) < f) {
            discard;
        }
    }
    let cull = u32(mat.extra.w + 0.5) & 48u;
    if (cull != 0u) {
        let outer = front == (in.inst.z >= 0.0);
        if ((cull == 16u && !outer) || (cull == 32u && outer)) {
            discard;
        }
    }
    // the alpha alone, where that is all it takes (a road or a flipbook
    // mixes its own)
    var a = 1.0;
    if (mat.splat.x > 8.5 || mat.flip.x > 0.5) {
        var ng = normalize(in.normal);
        let keep_n = (u32(mat.extra.w) & 4u) != 0u;
        if (!front && !keep_n) {
            ng = -ng;
        }
        a = surface(in, ng).alpha;
    } else {
        a = cut_alpha(in);
    }
    if (mat.surf.w > 0.0 && cutout_drop(in.clip.xy, a)) {
        discard;
    }
    // (only alpha is written, if anything: "no cutout shaded here yet")
    return vec4<f32>(0.0);
}

/// A cutout's alpha exactly as surface() computes it (not for roads).
fn cut_alpha(in: VsOut) -> f32 {
    let buv = placed(uv_for(mat.base_uv.z, in) * select(vec2<f32>(1.0), mat.base_uv.xy, abs(mat.base_uv.x) > 1e-5), 0);
    if (cut_plain()) {
        return cut_map(buv);
    }
    var base_a = 1.0;
    if (mat.base_uv.w > 0.5) {
        base_a = textureSample(t_base, s_wrap, buv).a;
    }
    var a = base_a * mat.dmask.y;
    if (mat.flags.z > 0.5) {
        a = textureSample(t_opacity, s_wrap, buv).r * mat.dmask.y;
    }
    return a;
}

/// The grass carpet's depth pass (track.rs CarpetPipes): shade()'s
/// discards in its order, from the alpha alone, and under MSAA the same
/// sharpened coverage for alpha-to-coverage. Nothing else is computed: a
/// tuft's blades are thin, alpha-tested triangles many layers deep, and
/// shading every layer in full cost ~8 ms at 3440x1440 on Imola's verges.
@fragment
fn fs_carpet_pre(in: CarpetPre, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    var v: VsOut;
    v.uv = in.uv;
    v.uv1 = in.uv1;
    if (in.inst.y > 0.0 && lod_dither(in.clip.xy, in.inst.y)) {
        discard;
    }
    if (mat.flags.w > 0.5) {
        let f = clamp((in.inst.x - frame.misc.z) / max(frame.misc.w - frame.misc.z, 1.0), 0.0, 1.0);
        if (f > 0.0 && dither(in.clip.xy) < f) {
            discard;
        }
    }
    let cull = u32(mat.extra.w + 0.5) & 48u;
    if (cull != 0u) {
        let outer = front == (in.inst.z >= 0.0);
        if ((cull == 16u && !outer) || (cull == 32u && outer)) {
            discard;
        }
    }
    let a = cut_alpha(v);
    var cov = 1.0;
    if (mat.surf.w > 0.0) {
        if (frame.debug.y > 0.5) {
            cov = clamp((a - min(mat.surf.w, 0.6)) / max(fwidth(a), 1e-4) + 0.5, 0.0, 1.0);
            if (cov <= 0.0) {
                discard;
            }
        } else if (cutout_drop(in.clip.xy, a)) {
            discard;
        }
    }
    return vec4<f32>(0.0, 0.0, 0.0, cov);
}

/// 2D value noise, for puddles.
fn vnoise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = fract(sin(dot(i, vec2<f32>(127.1, 311.7))) * 43758.5453);
    let b = fract(sin(dot(i + vec2<f32>(1.0, 0.0), vec2<f32>(127.1, 311.7))) * 43758.5453);
    let c = fract(sin(dot(i + vec2<f32>(0.0, 1.0), vec2<f32>(127.1, 311.7))) * 43758.5453);
    let d = fract(sin(dot(i + vec2<f32>(1.0, 1.0), vec2<f32>(127.1, 311.7))) * 43758.5453);
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

/// How the water at `world` differs from the track's (rain.rs dry_map): 1 dry
/// (the dry line, or drained by the flow), 0 as wet, -1 standing water the
/// flow collected. The map's 1 m cells, filtered between their centres,
/// within the half of the map around the eye the CPU writes.
fn dry_line(world: vec3<f32>) -> f32 {
    if (frame.wet.w < 0.5) {
        return 0.0;
    }
    let p = world.xz - vec2<f32>(0.5);
    let f = floor(p);
    let d = abs(f - floor(frame.eye.xz));
    if (max(d.x, d.y) > 118.0) {
        return 0.0;
    }
    let t = p - f;
    let i = vec2<i32>(f) & vec2<i32>(255);
    let j = (i + vec2<i32>(1)) & vec2<i32>(255);
    let a = textureLoad(t_dry, i, 0).r;
    let b = textureLoad(t_dry, vec2<i32>(j.x, i.y), 0).r;
    let c = textureLoad(t_dry, vec2<i32>(i.x, j.y), 0).r;
    let e = textureLoad(t_dry, j, 0).r;
    return 1.0 - 2.0 * mix(mix(a, b, t.x), mix(c, e, t.x), t.y);
}

/// Rain on the ground: porous surfaces darken, the upward faces go glossy
/// (water's F0 0.02), and flat ground collects puddles. x the surface's
/// wetness 0..1, y how much of it is standing water.
/// (evoview's own rule: AC1 roads, and the puddles of the game's generic
/// surfaces. The game's roads: road_wet.)
fn wet_amount(world: vec3<f32>, ng: vec3<f32>, kind: f32) -> vec2<f32> {
    let wet = min(frame.wet.x / 0.45, 1.0);
    // squared: a line that has lost half its water reads as mostly dry
    // film, the way a wet racing line goes matte well before it is dry
    let dw = dry_line(world);
    let dl = 1.0 - max(dw, 0.0);
    let pool = max(-dw, 0.0);
    let w = min(wet * dl * dl + pool * wet, 1.0);
    if (w <= 0.0 || (kind > 2.5 && kind < 3.5)) {
        return vec2<f32>(0.0);
    }
    let up = clamp((ng.y - 0.2) / 0.6, 0.0, 1.0);
    let n = vnoise(world.xz * 0.35) * 0.65 + vnoise(world.xz * 1.7) * 0.35;
    let flat = clamp((ng.y - 0.985) / 0.012, 0.0, 1.0);
    // the noise's puddles, and where the flow piled the water up
    let puddle = max(smoothstep(0.58, 0.68, n) * w, smoothstep(0.35, 1.0, pool) * wet) * flat;
    return vec2<f32>(w * mix(0.35, 1.0, up), puddle);
}

/// The game's ramp of a 0..1 value (its *_RampShape): 0.5 a straight line,
/// below it a slow start.
fn ramp_shape(x: f32, shape: f32) -> f32 {
    return x / ((1.0 / shape - 2.0) * (1.0 - x) + 1.0);
}

/// The water standing on a road, a layer over it: x its cover, y its
/// reflectance, z its occlusion, w 1 = a layered road (03b088b0), which mirrors
/// by the angle; DynamicTrack's water is a mirror from every side.
var<private> film: vec4<f32> = vec4<f32>(0.0);
/// how the rain's rings lean its surface (world x, z)
var<private> film_lean: vec2<f32> = vec2<f32>(0.0);

/// DynamicTrack's own wetness (lifts 036c4720, 03af24d0), from the water at
/// this point: the asphalt's colour toward its square by the porosity, its
/// roughness down to the wet one, and where the water stands deeper than
/// Water_WetnessRange a layer of it on top (film). ⚠ The asphalt keeps its
/// own bumps and roughness under that layer: turned into the water itself, a
/// damp straight was a grey mirror.
fn road_wet(s: ptr<function, Surface>, world: vec3<f32>) {
    let w = road_water(world);
    let deep = clamp((w - mat.wind1.w) / (mat.wind2.x - mat.wind1.w), 0.0, 1.0);
    let puddle = clamp(ramp_shape(deep, mat.wind2.y) * mat.wind2.z, 0.0, 1.0);
    let a = (*s).albedo;
    (*s).albedo = mix(a, a * a, clamp(w * 14.28571, 0.0, 1.0) * mat.wind0.x);
    let r = (*s).rough;
    let wet_r = min(r, mat.wind0.y);
    let k = ramp_shape(clamp((w - mat.wind1.x) / (mat.wind1.y - mat.wind1.x), 0.0, 1.0), mat.wind1.z);
    (*s).rough = r + k * (wet_r - r + (mat.wind0.z - wet_r) * puddle);
    film = vec4<f32>(puddle, mat.wind2.w, mat.vars[7].w, 0.0);
}

/// What the water of `film` mirrors at `p` seen along `v`, and how much of it.
fn film_light(p: vec3<f32>, v: vec3<f32>, ng: vec3<f32>, road: bool, near_on: bool) -> vec4<f32> {
    let nw = normalize(ng + vec3<f32>(film_lean.x, 0.0, film_lean.y));
    let nov = clamp(dot(nw, v), 1e-4, 1.0);
    let r = max(mat.wind0.w, 0.045);
    let d = reflect(-v, nw);
    let near = car_cube(p, d, r, road, false);
    var c = near.rgb;
    if (near.w < 0.99) {
        let up = max(abs(d.y), select(0.02, 0.07, road && near_on));
        c = mix(sky_mirror(normalize(vec3<f32>(d.x, up, d.z)), r), near.rgb, near.w);
    }
    let ao = film.z;
    let occ = clamp(pow(ao + nov, exp2(-16.0 * r * r - 1.0)) - 1.0 + ao, 0.0, 1.0);
    let f0 = 0.16 * film.y * film.y;
    let f = select(1.0, env_brdf(vec3<f32>(f0), r, nov).x, film.w > 0.5);
    return vec4<f32>(c, occ * f);
}

/// Raindrops landing on standing water: in each 22 cm cell a drop hits at a
/// random spot and time and a ring runs out from it, fading as it spreads.
/// xy the water surface's slope (world x, z), z the splash at impact.
fn rain_ripples(p: vec2<f32>, t: f32) -> vec3<f32> {
    var out = vec3<f32>(0.0);
    for (var layer = 0; layer < 2; layer = layer + 1) {
        let fl = f32(layer);
        let q = p / 0.22 + vec2<f32>(fl * 0.37, fl * 0.71);
        let cell = floor(q);
        for (var j = 0; j < 4; j = j + 1) {
            // this cell and its neighbours towards the point: rings cross cells
            let c = cell + vec2<f32>(f32(j & 1), f32(j >> 1)) - vec2<f32>(select(0.0, 1.0, fract(q.x) < 0.5), select(0.0, 1.0, fract(q.y) < 0.5));
            let h1 = fract(sin(dot(c, vec2<f32>(127.1, 311.7)) + fl * 17.0) * 43758.5453);
            let h2 = fract(sin(dot(c, vec2<f32>(269.5, 183.3)) + fl * 31.0) * 43758.5453);
            let h3 = fract(sin(dot(c, vec2<f32>(419.2, 371.9)) + fl * 7.0) * 43758.5453);
            let centre = c + vec2<f32>(0.15 + 0.7 * h1, 0.15 + 0.7 * h2);
            // about one drop a second per cell, each ring living 0.8 s
            let life = fract(t * (0.9 + 0.4 * h3) + h3);
            let d = q - centre;
            let r = length(d) * 0.22;
            let radius = life * 0.11;
            let x = (r - radius) / 0.012;
            let fade = (1.0 - life) * (1.0 - life);
            // one crest and trough, travelling out
            let wave = -x * exp(-x * x) * fade;
            if (r > 1e-4) {
                out = vec3<f32>(out.xy + d / max(length(d), 1e-4) * wave, out.z);
            }
            out.z = max(out.z, smoothstep(0.012, 0.0, r) * smoothstep(0.12, 0.0, life));
        }
    }
    return out;
}

// Screen-space reflections (ssr.rs): the environment reflection this pixel
// added (output units) + the weight it had, and the octahedral normal,
// roughness and kind, for the SSR pass to swap the sky for what is on screen
var<private> g_env: vec4<f32>;
var<private> g_geo: vec4<f32>;

struct SsrOut {
    @location(0) color: vec4<f32>,
    @location(1) env: vec4<f32>,
    @location(2) geo: vec4<f32>,
}

fn ssr_oct(n: vec3<f32>) -> vec2<f32> {
    let a = n / (abs(n.x) + abs(n.y) + abs(n.z));
    var e = a.xy;
    if (a.z < 0.0) {
        e = (vec2<f32>(1.0) - abs(a.yx)) * select(vec2<f32>(-1.0), vec2<f32>(1.0), a.xy >= vec2<f32>(0.0));
    }
    return e * 0.5 + 0.5;
}

@fragment
fn fs_main(in: VsOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    return shade(in, front);
}

// SSR, alpha-blended: covers what is behind by its alpha (ssr.rs cover)
@fragment
fn fs_main_cover(in: VsOut, @builtin(front_facing) front: bool) -> SsrOut {
    let c = shade(in, front);
    return SsrOut(c, vec4<f32>(c.a), vec4<f32>(0.0));
}

@fragment
fn fs_terrain(in: VsOut) -> @location(0) vec4<f32> {
    let ng = normalize(in.normal);
    return lit(in, true, ng, ter_surface(in));
}

@fragment
fn fs_terrain_ssr(in: VsOut) -> SsrOut {
    let ng = normalize(in.normal);
    let c = lit(in, true, ng, ter_surface(in));
    return SsrOut(c, g_env, g_geo);
}

@fragment
fn fs_main_ssr(in: VsOut, @builtin(front_facing) front: bool) -> SsrOut {
    let c = shade(in, front);
    return SsrOut(c, g_env, g_geo);
}

/// A free-roam traffic car's lamps (TrafficVehicleMaterial, the game's
/// pixel shader 0x03ab62f0 lifted): the body's VERTEX COLOUR x 255 says
/// which lamp a texel is - G or R over 0.95 front / rear, B an indicator
/// (over 0.5 one side, over 0.15 the other: OW_car_00 stores 1 / 255 and
/// 0.25 / 255) - tested in that order, the first lit one
/// emits: ColorFrontLights x FrontLights, ColorBackLights x BackLights x 4,
/// or indicator orange (1, 0.45, 0). Vehicle materials carry the two
/// colours in wind0 / wind1 (they never sway) and our gains in wind2.
fn traffic_lamp(in: VsOut) -> vec3<f32> {
    let c = in.color * 255.0;
    // ⚠ four of the props (OW_car_05 / 06 / 14 / 17) carry white (1 1 1) /
    // 255 over half their body: read literally they glow all over at night.
    // White is no lamp here (every lamp mark is one channel)
    if (min(c.r, min(c.g, c.b)) > 0.95) {
        return vec3<f32>(0.0);
    }
    if (c.g > 0.95 && in.lamps.x > 0.0) {
        return mat.wind0.rgb * (in.lamps.x * mat.wind2.x);
    }
    if (c.r > 0.95 && in.lamps.y > 0.0) {
        return mat.wind1.rgb * (in.lamps.y * 4.0 * mat.wind2.y);
    }
    let ind = u32(in.lamps.z + 0.5);
    if (c.b > 0.15 && ind != 0u) {
        let hi = c.b > 0.5;
        if ((hi && (ind & 1u) != 0u) || (!hi && (ind & 2u) != 0u)) {
            return vec3<f32>(1.0, 0.45, 0.0) * mat.wind2.z;
        }
    }
    return vec3<f32>(0.0);
}

/// The grass carpet's shading pass (track.rs CarpetPipes) runs at depth
/// Equal after the carpet's own depth pass (fs_carpet_pre), which made
/// every one of shade()'s discards: compiled with this true, shade() has
/// none, so the depth test runs before the fragment stage and each pixel is
/// shaded once instead of once per blade layer.
override NO_DISCARD: bool = false;

/// Without what few materials have, for a shader costs by its widest place,
/// used or not: rooms behind windows, bases laid by the world, the layers' own
/// light and opacity. True for the cutouts (four of the game's have any of it)
/// and the opaque pipelines without discards (track.rs `whole`).
override LEAN: bool = false;

fn shade(in: VsOut, front: bool) -> vec4<f32> {
    if (in.inst.y > 0.0 && lod_dither(in.clip.xy, in.inst.y)) {
        if (!NO_DISCARD) { discard; }
    }
    let kind = mat.base.w;
    // Grass fades out with distance, the way the game thins its carpet. A
    // dithered discard keeps it in the opaque pass with depth writes.
    if (mat.flags.w > 0.5) {
        let f = clamp((in.inst.x - frame.misc.z) / max(frame.misc.w - frame.misc.z, 1.0), 0.0, 1.0);
        if (f > 0.0 && dither(in.clip.xy) < f) {
            if (!NO_DISCARD) { discard; }
        }
    }
    // MaterialData.cullMode (extra.w bits 4 / 5): a single-sided surface
    // seen from the side the game culls is not there
    let cull = u32(mat.extra.w + 0.5) & 48u;
    if (cull != 0u) {
        let outer = front == (in.inst.z >= 0.0);
        if ((cull == 16u && !outer) || (cull == 32u && outer)) {
            if (!NO_DISCARD) { discard; }
        }
    }
    var ng = normalize(in.normal);
    // doNotInvertNormalOnBackside (extra.w bit 2): the back face keeps the
    // authored normal
    let keep_n = (u32(mat.extra.w) & 4u) != 0u;
    if (!front && !keep_n) {
        ng = -ng;
    }
    var s = surface(in, ng);
    // (the shaders for mirrors and reflections read no shade maps: 03dd6690
    // beside 03de93f0, 03d755c0 beside 03d87f90; the ambient's own is below)
    if (side_view()) {
        s.ao = 1.0;
    }
    if (ac1_toned()) {
        // ac1: AC1's tones out of our tone curve (ac1/material.rs TONE; the
        // sss row carries it); base_col keeps the colour before it, for
        // what glows
        s.base_col = s.albedo;
        let y = max(dot(s.albedo, LUM709), 1e-4);
        s.albedo = min(s.albedo * pow(y / mat.sss.x, mat.sss.y - 1.0), vec3<f32>(1.0));
    }
    if ((u32(mat.extra.w + 0.5) & 8192u) != 0u) {
        // (CalculateLevelOfDetail, whose sampler is anisotropic: by the short
        // side of the pixel's footprint. ⚠ By the long one the panes along
        // Spa's pit wall lost their shine as well)
        let q = uv_for(mat.base_uv.z, in) * mat.base_uv.xy * vec2<f32>(textureDimensions(t_base));
        let qx = dpdx(q);
        let qy = dpdy(q);
        let long = sqrt(max(max(dot(qx, qx), dot(qy, qy)), 1e-6));
        let lod = log2(max(max(abs(qx.x * qy.y - qx.y * qy.x) / long, long * frame.amb_night.z), 1e-3));
        s.dull = clamp((lod - 0.5) / 3.0, 0.0, 1.0);
    }
    s.spec = mat.extra.z;
    if (mat.extra.z < 0.0) {
        s.spec = mix(mat.green_uv.x, mat.green_uv.y, clamp((length(in.world - frame.eye.xyz) - mat.green_uv.z) * mat.green_uv.w, 0.0, 1.0));
    }
    s.glow_t = vec4<f32>(1.0);
    if (mat.emissive.w < -1.5) {
        s.glow_t = textureSample(t_emis, s_wrap, uv_for(mat.emit_uv.z, in) * mat.emit_uv.xy);
    } else if (mat.emissive.w > 2.5) {
        s.glow_t = textureSample(t_base_r, s_wrap, in.uv);
    }
    return lit(in, front, ng, s);
}

/// The colour with the decals that lie there (lift 03ad1530; decals.rs).
fn decal_paint(albedo: vec3<f32>, w: vec3<f32>) -> vec3<f32> {
    let h0 = decals[0];
    let h1 = decals[1];
    if (h1.w < 0.5) {
        return albedo;
    }
    let g = floor((w.xz - h0.xy) * h0.z);
    let dx = dpdx(w);
    let dy = dpdy(w);
    if (g.x < 0.0 || g.y < 0.0 || g.x >= h0.w || g.y >= h1.x) {
        return albedo;
    }
    let ci = u32(g.y) * u32(h0.w) + u32(g.x);
    let head = bitcast<vec4<u32>>(decals[u32(h1.y) + ci / 2u]);
    let cell = select(head.xy, head.zw, (ci & 1u) == 1u);
    var c = albedo;
    let p = vec4<f32>(w, 1.0);
    let dist = length(w - frame.eye.xyz);
    for (var i = cell.x; i < cell.x + min(cell.y, 32u); i++) {
        let q = 2u + 4u * bitcast<u32>(decals[u32(h1.z) + i / 4u][i % 4u]);
        let m = decals[q + 3u];
        let y = abs(dot(decals[q + 1u], p));
        let out = select(1.0, clamp((m.z - dist) / (0.1 * m.z), 0.0, 1.0), m.z > 0.0);
        if (y >= 1.0 || out <= 0.0) {
            continue;
        }
        let a = decals[q];
        let b = decals[q + 2u];
        let uv = 0.5 + 0.5 * vec2<f32>(dot(a, p), dot(b, p));
        if (any(uv < vec2<f32>(0.0)) || any(uv > vec2<f32>(1.0))) {
            continue;
        }
        let t = textureSampleGrad(t_decal, s_clamp, uv, i32(m.x),
                                  0.5 * vec2<f32>(dot(a.xyz, dx), dot(b.xyz, dx)), 0.5 * vec2<f32>(dot(a.xyz, dy), dot(b.xyz, dy)));
        c = mix(c, t.rgb, t.a * (1.0 - pow(y, m.y)) * out);
    }
    return c;
}

/// What the cube round the driven car has of the reflection along `d` at `p`
/// (rgb) and how much of the sky's it replaces (w), for a surface or a road of
/// roughness `r`. The game's shaders: 03af24d0 (roads: they look the cube up as
/// they lie, never below its horizon + 0.07, and lose it 80 m behind what it
/// shows) and 0396e720, 03935340, 03bbdf70, 03bfffa0 (everything else: through
/// the box's walls, and less the farther off the thing seen is, none from 800 m
/// or the material's own specularProbeDistance).
/// ⚠ These ask how far it is with the height turned up. With 60 m at most in
/// the cube it makes no difference here.
fn car_cube(p: vec3<f32>, d: vec3<f32>, r: f32, road: bool, window: bool) -> vec4<f32> {
    let w = frame.cube[3].w;
    if (w < select(1.5, 0.5, road)) {
        return vec4<f32>(0.0);
    }
    let q = vec3<f32>(dot(frame.cube[0], vec4<f32>(p, 1.0)), dot(frame.cube[1], vec4<f32>(p, 1.0)), dot(frame.cube[2], vec4<f32>(p, 1.0)));
    let a = max(max(abs(q.x), abs(q.y)), abs(q.z));
    if (a >= 1.0) {
        return vec4<f32>(0.0);
    }
    // (globalProbeRoughnessToLodScale 1, envVehicleProbeLodOffset -1)
    let lod = 6.0 * r * (2.0 - r) - 1.0;
    if (road) {
        let s = textureSampleLevel(t_car, s_clamp, vec3<f32>(d.x, max(abs(d.y), 0.07), -d.z), max(lod, 0.0));
        let m = frame.view_proj;
        let z = dot(vec4<f32>(m[0].w, m[1].w, m[2].w, m[3].w), vec4<f32>(p, 1.0));
        return vec4<f32>(s.rgb, select(1.0 - a * a * a, clamp(1.0 - (z - s.a) / 80.0, 0.0, 1.0), z > s.a));
    }
    let most = select(800.0, mat.cube.x, mat.cube.x > 0.0);
    if (most < 0.5) {
        return vec4<f32>(0.0);
    }
    let e = vec3<f32>(dot(frame.cube[0].xyz, d), dot(frame.cube[1].xyz, d), dot(frame.cube[2].xyz, d));
    let o = select(vec3<f32>(1.0), vec3<f32>(-1.0), e < vec3<f32>(0.0));
    let t = (vec3<f32>(1.0) - o * q) / max(abs(e), vec3<f32>(1e-9));
    var h = normalize(p + d * min(min(t.x, t.y), t.z) - frame.cube[3].xyz);
    if (window) {
        // a pane with a room behind it mirrors what is well above it, never
        // the stand across the road (03ca72e0, interiorMappingProbeAngleOffset)
        h = normalize(vec3<f32>(h.x, max(abs(h.y), 0.75), h.z));
    }
    let s = textureSampleLevel(t_car, s_clamp, vec3<f32>(h.x, h.y, -h.z), max(lod + 2.0, 0.0));
    let at = frame.cube[3].xyz + h * (s.a / max(max(abs(h.x), abs(h.y)), abs(h.z)));
    let far = distance(p, at) / most;
    return vec4<f32>(s.rgb, clamp(1.0 - far * far, 0.0, 1.0));
}

/// Light on a surface: wetness, alpha test, sun, sky, lamps, haze. Reads of
/// a material only its uniform, no map (the terrain has none of them).
fn lit(in: VsOut, front: bool, ng: vec3<f32>, surf: Surface) -> vec4<f32> {
    let kind = mat.base.w;
    let keep_n = (u32(mat.extra.w) & 4u) != 0u;
    var s = surf;
    // (none in the cars' reflection: decalsFlag 1 there)
    if ((u32(mat.extra.w + 0.5) & 2048u) != 0u && frame.lod.z < 1.5) {
        s.albedo = decal_paint(s.albedo, in.world);
    }
    // rain: darker, glossier, puddles on the flat (wet_amount)
    var wa = vec2<f32>(0.0);
    if (mat.dmask.z < -1.5) {
        if (frame.wet.x > 0.0) {
            road_wet(&s, in.world);
        }
        if (side_view() && mat.splat.x > 8.5 && mat.splat.y > 0.0) {
            // Mirror_ColorMultiplier. ⚠ Before the water, which squares the
            // colour, it was squared as well: a wet road was black in there
            s.albedo *= mat.splat.y;
        }
    } else if (mat.dmask.z < 0.0) {
        wa = wet_amount(in.world, ng, kind);
    } else if (frame.wet.x > 0.0 && mat.dmask.z < 8.0) {
        // The game's generic wetness (UberMaterial 035578c0, Grass 0350dcb0):
        // the colour toward its square by the porosity, the roughness capped
        // at the material's minimum + 0.2, puddles only where it asks
        let pk = u32(mat.dmask.w + 0.5);
        let up = mix(1.0, ng.y, f32((pk >> 8u) & 255u) / 255.0);
        var w = max(frame.wet.x * up, 0.0);
        var pud = 0.0;
        if (kind > 1.5 && kind < 2.5) {
            // (a layered road, 03b088b0: the road's own water)
            w = road_water(in.world);
            pud = clamp(clamp((w - mat.wind2.x) / (1.0 - mat.wind2.x), 0.0, 1.0) * mat.wind2.y, 0.0, 1.0);
            film = vec4<f32>(pud, mat.wind2.z, mat.wind1.x, 1.0);
        } else if ((pk & 65536u) != 0u) {
            pud = wet_amount(in.world, ng, 0.0).y;
        }
        s.albedo = mix(s.albedo, s.albedo * s.albedo, clamp(w * 14.28571, 0.0, 1.0) * mat.dmask.z);
        let rmin = min(s.rough, min(f32(pk & 255u) / 255.0 + 0.2, 1.0));
        s.rough = mix(s.rough, mix(rmin, 0.1, pud), clamp((w - 0.2) * 1.25, 0.0, 1.0));
        s.n_ts = mix(s.n_ts, vec3<f32>(0.0, 0.0, 1.0), pud);
    }
    if (film.x * frame.wet.y > 0.001) {
        // falling rain rings the water, close to the eye
        let near = 1.0 - smoothstep(12.0, 40.0, length(frame.eye.xyz - in.world));
        if (near > 0.0) {
            film_lean = rain_ripples(in.world.xz, frame.wet.z).xy * 0.9 * frame.wet.y * near;
        }
    }
    if (wa.x > 0.0) {
        s.albedo = s.albedo * mix(1.0, mix(0.85, 0.5, s.rough), wa.x);
        s.rough = mix(s.rough, mix(0.32, 0.12, s.rough), wa.x);
        s.albedo = s.albedo * mix(1.0, 0.75, wa.y);
        s.rough = mix(s.rough, 0.03, wa.y);
        s.n_ts = mix(s.n_ts, vec3<f32>(0.0, 0.0, 1.0), wa.y);
        // falling rain rings the puddles (and, barely, the wet film), close
        // to the eye only: further out the rings are below a pixel
        let near = 1.0 - smoothstep(12.0, 40.0, length(frame.eye.xyz - in.world));
        let k = frame.wet.y * (wa.y + 0.12 * wa.x) * near;
        if (k > 0.001) {
            let rp = rain_ripples(in.world.xz, frame.wet.z);
            s.n_world = s.n_world + vec3<f32>(rp.x, 0.0, rp.y) * 0.9 * k;
            s.albedo = s.albedo + vec3<f32>(rp.z * 0.25 * k);
        }
    }
    // Alpha test. Under MSAA the coverage comes from a SHARPENED alpha
    // (Golus' trick): a one-pixel-wide ramp around the cutoff, so edges
    // antialias without the card turning soft or thinning out with mips.
    var cov = 1.0;
    if (mat.surf.w > 0.0) {
        if (frame.debug.y > 0.5) {
            cov = clamp((s.alpha - min(mat.surf.w, 0.6)) / max(fwidth(s.alpha), 1e-4) + 0.5, 0.0, 1.0);
            if (cov <= 0.0) {
                if (!NO_DISCARD) { discard; }
            }
        } else if (cutout_drop(in.clip.xy, s.alpha)) {
            if (!NO_DISCARD) { discard; }
        }
    } else if (s.alpha < 0.002 && (u32(mat.extra.w + 0.5) & 64u) != 0u) {
        // the holes of a blended net: nothing to light
        if (!NO_DISCARD) { discard; }
    }
    // tangent frame
    var n = ng;
    if (dot(s.n_abs, s.n_abs) > 0.0) {
        n = s.n_abs;
    }
    // (a tangent along the normal leaves nothing after Gram-Schmidt:
    // normalize(0) is NaN, a black pixel that TAA spreads)
    let tp = in.tangent.xyz - ng * dot(ng, in.tangent.xyz);
    if (dot(tp, tp) > 1e-10 && abs(s.n_ts.z) < 0.9999) {
        let t = normalize(tp);
        // the game's frame: B = cross(T, N) * w, green along +B
        let b = cross(t, ng) * select(-1.0, 1.0, in.tangent.w >= 0.0) * BT_GAME;
        // (layers bring their own scales)
        let nt = vec3<f32>(s.n_ts.xy * select(mat.surf.z, 1.0, mat.layer_ns.w > 0.5 && mat.splat.x > 0.5), s.n_ts.z);
        n = normalize(t * nt.x + b * nt.y + ng * nt.z);
    }
    if (dot(s.n_world, s.n_world) > 0.0) {
        n = normalize(n + s.n_world);
    }
    let v = normalize(frame.eye.xyz - in.world);
    if (dot(n, v) < 0.0 && kind > 2.5 && kind < 3.5 && !keep_n && mat.gi.w < 0.5 && (u32(mat.extra.w + 0.5) & 1024u) == 0u) {
        // foliage cards: light the side we are looking at (not the game's own
        // Fence, whose wires are round, nor its Grass / Subsurface: a blade's
        // normal points up, mirrored it pointed into the ground and the blade
        // went black)
        n = reflect(n, ng);
    }
    // GSAA on the final normal, wetness included (Gsaa_Variance 0.5 and
    // Threshold 1 by default): wet and glossy tarmac stops sparkling
    // (the roads, UberMaterial and UberInteriorMaterial: by the bare surface,
    // DynamicTrack 036c4720, 03935340, 0394f0f0; their grain glitters toward
    // a low sun, a painted wall has its shine in one place)
    s.rough = gsaa_rough(s.rough, select(sq_deriv(n) * 0.5, sq_deriv(ng), mat.splat.x > 8.5 || mat.gi.x > 0.5), 1.0);
    // Nets and grids (the Fence shader alone, 03bfffa0) lose their shine the
    // smaller their map is drawn, all of it from 3.5 levels down: without that
    // far wires shone against the light, dark hair lines in the game
    s.rough = mix(s.rough, 1.0, s.dull);
    let ks = spec_aa(sq_deriv(ng));
    let ks_ibl = clamp(ks + 0.75, 0.0, 1.0);

    g_geo = vec4<f32>(ssr_oct(n), s.rough, 1.0 / 3.0);
    var color: vec3<f32>;
    if (frame.misc.y < 0.5) {
        color = s.albedo;
    } else {
        // BRDF as SPEC_evo_shading 2.1-2.3: Frostbite-normalised Burley,
        // GGX + height-correlated Smith, F0 = 0.16 refl^2.
        let l = frame.sun.xyz;
        let sun_e = frame.sun_color.rgb * frame.sun.w;
        let r = s.rough;
        // water on the surface: at least its F0 of 0.02
        let refl = max(s.refl, 0.354 * wa.x);
        // metal: no diffuse of its own, its colour is its reflection's
        let full = s.albedo;
        let f0 = mix(vec3<f32>(0.16 * refl * refl), full, s.metal);
        s.albedo = full * (1.0 - s.metal);
        let nov = clamp(dot(n, v), 1e-4, 1.0);
        // light wrap: NoL' = (NoL + w) / sqrt(1 + w)... as the game writes
        // it, w = LightWrap x what the sun's height leaves of it
        let wrap = clamp(s.wrap * (mat.gi.y * select(frame.atm4.w, frame.atm4.z, mat.gi.w > 0.5) + mat.gi.z), 0.0, 1.0);
        let nol_raw = dot(n, l);
        let nol = max(clamp((clamp(nol_raw, 1e-4, 1.0) + wrap) / sqrt(1.0 + wrap), 0.0, 1.0), 1e-4);
        let h = normalize(v + l);
        let noh = max(dot(n, h), 0.0);
        let loh = max(dot(l, h), 0.0);
        let voh = loh;
        let fd90 = 0.5 * r + 2.0 * r * loh * loh;
        // (the Uber family and the roads: Lambert, track.rs bit 10)
        let lambert = (u32(mat.extra.w + 0.5) & 1024u) != 0u;
        let fd = select((1.0 / PI - 0.1075086 * r)
                            * (1.0 + (fd90 - 1.0) * pow(1.0 - nol, 5.0))
                            * (1.0 + (fd90 - 1.0) * pow(1.0 - nov, 5.0)),
                        1.0 / PI, lambert);
        let a2 = r * r * r * r;
        let dd = noh * noh * (a2 - 1.0) + 1.0;
        let d_ggx = a2 / max(PI * dd * dd, 1e-7);
        let vis = 0.5 / max(nol * sqrt(nov * nov * (1.0 - a2) + a2)
                          + nov * sqrt(nol * nol * (1.0 - a2) + a2), 1e-5);
        let f = f0 + (vec3<f32>(1.0) - f0) * pow(1.0 - voh, 5.0);
        // the map's shadows, and the cumulus deck's on the ground
        let cloud = cloud_shadow_at(in.world);
        // where the point stands at rest: the shadow maps hold what waves so
        // (⚠ and a flag a flag's width nearer to the sun, past the flag itself:
        // it hung in its own shadow, black where the game's lets the sun through)
        let rest = at_rest(in) + l * select(0.0, 1.5, mat.gi.w > 0.5 && in.tint.w < -0.5);
        var shadow = sun_shadow(rest, ng) * cloud;
        // ShadowCameraFacing (card tree lines): less shade on what is seen
        // against the sun's side
        if (mat.scf.x > 0.0) {
            let fill = pow(max(s.ao, 1e-4), mat.scf.z) * clamp(clamp(1.0 + dot(v, l), 0.0, 1.0) * mat.scf.x, 0.0, 1.0);
            shadow = min(shadow + min(fill, mat.scf.y) * cloud, 1.0);
        }
        // ac1: ksTree cards (track.rs bit 8) take no shadow in AC1 (its
        // pixel shader samples none); the clouds' here
        if ((u32(mat.extra.w + 0.5) & 256u) != 0u) {
            shadow = cloud;
        }
        // AO micro-shadow on the sun term
        let ms = mix(1.0, pow(clamp(nol / max(sqrt(1.0 - s.ao), 0.001), 0.0, 1.0), 2.0), s.micro);
        // ac1: ksDiffuse is the sun's share and ksAmbient the sky's
        let share = select(vec2<f32>(1.0), mat.sss.zw, ac1_toned());
        // a mirror direction that dips into the surface sends no sun back
        // (1.3, squared, as on the sky's reflection; the game's own light only)
        let dip = clamp(dot(reflect(-v, n), ng) * 1.3 + 1.0, 0.0, 1.0);
        let sun_hor = select(1.0, dip * dip, frame.misc.x < 0.0 && mat.gi.w < 0.5);
        color = (s.albedo * share.x * fd + d_ggx * vis * f * s.spec * ks * sun_hor) * nol * sun_e * shadow * ms;
        // Grass subsurface (lift 0350dcb0): the sun through the blades, a
        // lobe 2^(power (v.-l - 1)) round the sun seen through them, half
        // of it, over pi, in the sun's shadow
        if (dot(s.sss, s.sss) > 0.0) {
            // (⚠ its Exp is to the base of 2, as every one in the listings: a
            // third to a half of the light through leaves was missing)
            let back = exp2(mat.layer_rough.w * (clamp(dot(v, -l), 0.0, 1.0) - 1.0));
            // Subsurface_ShadowFactor: light still crosses a shaded canopy,
            // the more the higher in it and the less occluded - from behind,
            // and as a fill of half the colour wherever the sun is blocked
            let reach = (mat.sss.y * (in.inst.w - 1.0) + 1.0) * mat.sss.x * clamp((s.ao + mat.sss.w) * mat.sss.z, 0.0, 1.0) * cloud;
            let amt = s.sss_amt;
            color += sun_e / PI * amt * (s.sss * 0.5 * back * max(shadow, reach) * mix(nol, 1.0, amt)
                                         + (s.albedo * 0.5 + 0.005) * max(1.0 - shadow, 0.1) * reach);
        }

        // ambient: irradiance volumes, or a sky/ground hemisphere without them
        // frame.misc.x < 0: the game's lighting (EVOVIEW_GRADE_TRACK=game):
        // its irradiance as is, x1, and its shadow floors
        let game_l = frame.misc.x < 0.0;
        // (a mirror's shader has no volumes, no local probes and half the
        // open sky, whatever the material's occlusion)
        let side = game_l && side_view();
        let ao = select(s.ao, 0.5, side);
        var irr: vec3<f32>;
        if (game_l) {
            // (irradianceDetailBoost, irradianceDetailBoostCrowd)
            // (far trees and nets do not ask the volumes)
            if (side && frame.lod.z > 1.5 && frame.wx[1].y > 0.5) {
                // (the cars' reflection, renderPassType 4: the sky cube's last
                // level along the normal. ⚠ By the harmonics walls had twice
                // the light and ceilings, which face no sky, some at all)
                irr = textureSampleLevel(t_skyc, s_clamp, vec3<f32>(n.x, n.y, -n.z), 5.0).rgb;
            } else if (mat.splat_uv.w > 1.5 || side) {
                irr = amb_fallback(n);
            } else {
                irr = iv_irradiance_game(in.world, ng, n, select(2.2, 1.2, mat.splat_uv.w > 0.5));
            }
        } else {
            irr = iv_irradiance(in.world, n);
        }
        if (irr.x < 0.0) {
            let sky_up = sky_radiance(vec3<f32>(0.0, 1.0, 0.0));
            let gnd = vec3<f32>(0.10, 0.11, 0.07);
            irr = mix(gnd, sky_up * 0.55, clamp(n.y * 0.5 + 0.5, 0.0, 1.0)) * 0.06;
            // no volumes at all (AC1 tracks): x6, half desaturated. The bare
            // hemisphere left shade ~1:90 of sun (shaded grass and Armco
            // black); AC1 lights its shade with a flat ambient (ksAmbient)
            if (frame.iv_elev.w < 0.5) {
                let lum = dot(irr, vec3<f32>(0.2126, 0.7152, 0.0722));
                irr = mix(vec3<f32>(lum), irr, 0.5) * 6.0;
            }
        }
        // x1.8: the shade side of a sunlit scene was ~11:1 darker than the lit side
        // (clear sky is ~5-6:1 on a level surface) and shaded tarmac went black
        // next to the game's own previews, where it keeps its texture
        var amb = select(irr * frame.misc.x * 1.8, irr * -frame.misc.x, game_l);
        // in a garage or tunnel its probe takes over
        var bx = BoxLight(vec3<f32>(0.0), vec3<f32>(0.0), 0.0);
        if (game_l && !side && ((u32(mat.dmask.w + 0.5) >> 21u) & 1u) == 1u) {
            bx = box_probe(in.world, n, reflect(-v, n), r);
            amb = mix(amb, bx.diffuse, bx.w);
        }
        // what the water on the road keeps from what lies under it
        var under = 1.0;
        if (film.x > 0.0) {
            let c = 1.0 - clamp(dot(ng, v), 1e-4, 1.0);
            let f0w = 0.16 * film.y * film.y;
            under = 1.0 - (f0w + (1.0 - f0w) * c * c * c * c * c) * film.x;
            amb *= under;
        }
        let fss = env_brdf(f0, r, nov);
        // Jimenez multi-bounce AO on the diffuse (AC1 content; the game has
        // it on its cars, its ground and scenery take the plain occlusion:
        // Uber 0396e720, Grass 03bbdf70, Subsurface 03ce09c0, roads 03af24d0)
        let ka = 2.0404 * s.albedo - 0.3324;
        let kb = -4.7951 * s.albedo + 0.6417;
        let kc = 2.7552 * s.albedo + 0.6903;
        // (the tracks' shaders have none: mat.dmask.w bit 22)
        let mb = select(max(vec3<f32>(ao), ((ao * ka + kb) * ao + kc) * ao), vec3<f32>(ao),
                        side || (game_l && ((u32(mat.dmask.w + 0.5) >> 22u) & 1u) == 1u));
        // shadowed ground loses a little of its sky too (IblDiffuseShadowFloor)
        // the game's frameData: envIblDiffuseShadowFloor 1, Specular 0.75
        let diff_shadow = select(mix(0.9, 1.0, shadow), 1.0, game_l);
        let rr = reflect(-v, n);
        color += s.albedo * share.y * amb * (vec3<f32>(1.0) - fss) * mb * diff_shadow;
        // ambient specular: the sky, occluded by how much sky the volume sees
        // Where the track mirrors the cube round the car the game asks its sky for
        // the reflection as it is, a road 0.07 over the horizon at least
        // (trackProbeAngleOffset); where it does not (car_cube), with the height
        // turned up, so that just below the horizon it is the sky's mirror image
        let road = mat.splat.x > 8.5;
        let near_on = frame.cube[3].w > select(1.5, 0.5, road);
        let up_y = max(abs(rr.y), select(0.02, 0.07, road && near_on));
        let ry = select(rr.y, up_y, road || (game_l && !side && !near_on && frame.wx[1].y > 0.5));
        let rd = normalize(vec3<f32>(rr.x, max(ry, 0.02), rr.z));
        var sky_occ = vec3<f32>(clamp(dot(amb, vec3<f32>(0.333)) / max(frame.haze.w * 0.45, 1e-3), 0.1, 1.0));
        // a normal turned so far that the reflection goes into the surface
        // mirrors less, but for Grass / Subsurface. (The materials'
        // GlobalIllumination_DiffuseOcclusion does the like to the diffuse
        // light only with the game's old lighting: useLegacyGI, 0 in every
        // frame read from it)
        let spec_hor = select(clamp(dot(rr, ng) * 1.3 + 1.0, 0.0, 1.0), 1.0, mat.gi.w > 0.5);
        let so = clamp(pow(nov + ao, exp2(-16.0 * r * r - 1.0)) - 1.0 + ao, 0.0, 1.0) * spec_hor * spec_hor;
        // A rough surface sees a blurred sky, not the sharp blue overhead:
        // fade toward the hemisphere average (mostly the pale horizon band)
        // or every matte road and roof picks up a blue cast.
        // (constant hemisphere average: one sky evaluation per pixel, not three)
        var sky_avg = vec3<f32>(0.52, 0.55, 0.58) * frame.haze.w;
        if (game_l) {
            // the game samples its sky cube, blurred by the roughness
            // (sky_mirror). The volumes do not dim it
            // (038cea10), only GlobalIllumination_SpecularOcclusion, where the
            // diffuse is near black: each colour by its own (03bbdf70: dark
            // grass mirrors less red and blue of the sky than green. ⚠ By the
            // brightness of all three it had a pink film)
            let lit = clamp(s.albedo * amb * (vec3<f32>(1.0) - fss) * (ao * 64.0), vec3<f32>(0.0), vec3<f32>(1.0));
            // (track.rs spec_occ_code)
            let q = f32((u32(mat.dmask.w + 0.5) >> 17u) & 15u);
            let k_occ = select(q * 0.1, pow(1.5, q - 10.0), q > 10.5);
            sky_occ = clamp(vec3<f32>(1.0) + (lit - vec3<f32>(1.0)) * k_occ, vec3<f32>(0.0), vec3<f32>(1.0));
        }
        // DynamicTrack reads the cube round the car sharper than its roughness
        // says, blurrier when wet (frameData trackRoughnessMultiplier 0.55 dry,
        // 1.2 in the rain, 1.85 at DAMP; lift 036c4720). ⚠ The sky's it reads by
        // its plain roughness (03af24d0); that had the factor too.
        let r_cube = r * select(1.0, frame.wx[3].w, road);
        var re = r;
        if (wa.x > 0.0 && frame.wx[1].y > 0.5) {
            // An AC1 road in the wet mirrors as blurred as the game's own (its
            // DynamicTrack, 0.3 wet, is 0.5 rough and 1.2 times blurrier; its
            // puddles 0.45): evoview's film is smoother, and the clouds stood
            // on it like in a mirror
            re = max(re * max(frame.wx[3].w, 1.0), 0.45 * wa.x);
        }
        // (the old sky has no cube)
        let cube = game_l && frame.wx[1].y > 0.5;
        var env_c = sky_avg;
        var near = vec4<f32>(0.0);
        if (game_l && !side) {
            near = car_cube(in.world, rr, max(r_cube, re * f32(!road)), road || (wa.x > 0.0 && ng.y > 0.7), mat.room.w > 0.5);
        }
        if (cube && near.w > 0.99) {
            // (nothing of the sky is left, as in the game)
        } else if (cube) {
            env_c = sky_mirror(normalize(vec3<f32>(rr.x, ry, rr.z)), re);
        } else {
            if (game_l) {
                sky_avg = amb_fallback(rd);
                env_c = sky_avg;
            }
            let rk = clamp(re * 1.2, 0.0, 1.0);
            if (rk < 0.98) {
                env_c = mix(sky_radiance(rd), sky_avg, rk);
            }
        }
        // below the horizon the game mirrors a grey floor in the sunlight
        // (sky.rs floor, skyFloorAngleOffset 5)
        let game_floor = select(0.0, frame.atm2.z, cube);
        env_c = mix(env_c, vec3<f32>(frame.atm2.x), game_floor * clamp(-5.0 * rr.y, 0.0, 1.0));
        if (s.metal > 0.01 && game_floor < 1.0) {
            // ⚠ Without it: metal seen from above mirrors the ground, which is
            // not in the sky, about what the sun and sky there make of a grey
            // one (0.18)
            let ground = (sun_e * max(l.y, 0.0) * cloud / PI + amb_fallback(vec3<f32>(0.0, 1.0, 0.0))) * 0.18;
            env_c = mix(env_c, ground, (1.0 - game_floor) * s.metal * smoothstep(0.1, -0.35, rr.y));
        }
        env_c = mix(env_c, near.rgb, select(near.w, 1.0, cube && near.w > 0.99));
        // the probe's reflection in place of the sky's (which sky_occ dims)
        env_c = mix(env_c * sky_occ, bx.spec, bx.w);
        sky_occ = vec3<f32>(1.0);
        // the sun's shadow blocks the sun, hardly the sky: shaded asphalt still
        // shows the sky's sheen at a grazing view
        // (the game's floor is met everywhere once the sun is gone, at night
        // and under a dull sky: ⚠ by the shadow alone a wet road was a third
        // too bright. The clouds' shadow is part of it: without it the cast
        // shadows showed on a damp road while the sun was behind one)
        let env_shadow = select(mix(0.9, 1.0, shadow), mix(0.75, 1.0, shadow * frame.amb_night.y), game_l);
        var mirrored = env_c * fss * so * sky_occ * env_shadow * ks_ibl;
        var mirror_w = dot(fss, vec3<f32>(0.2126, 0.7152, 0.0722)) * so * ks_ibl;
        if (film.x > 0.002 && cube && !side) {
            let w = film_light(in.world, v, ng, road, near_on);
            mirrored = mix(mirrored * sqrt(under), w.rgb * w.a * env_shadow * ks_ibl, film.x);
            mirror_w = mix(mirror_w * sqrt(under), w.a * ks_ibl, film.x);
        }
        color += mirrored;
        // what SSR swaps out; a hit on screen is occluded by AO only (the sky
        // occlusion is what the hit replaces)
        g_env = vec4<f32>(mirrored, mirror_w);
        // night: the lamps' baked bounce (night irradiance x its curve) and
        // the lamps themselves
        // (the game look has the volumes' night light in its ambient already)
        if (frame.lamps.w > 0.0 && !game_l) {
            let ni = iv_night(in.world, n);
            if (ni.x >= 0.0) {
                color += s.albedo * ni * frame.lamps.w * mb;
            }
        }
        color += local_light(in.world, n, ng, v, s.albedo, f0, r,
                             vec4<f32>(wrap, 1.0 / max(sqrt(1.0 - s.ao), 0.001), s.micro, select(r, 0.0, lambert)));
        // (w: an AC1 texture that glows, 1 at night only, 2 always, + 2 masked; x 4 puts
        // its unit at what the sun makes of the texel by day, at night less:
        // lit windows, not white walls)
        var glow = mat.emissive.rgb * frame.debug.w;
        if (mat.emissive.w < -1.5) {
            glow = emission(in, s, full);
        } else if (mat.emissive.w < -0.5) {
            glow *= s.base_w;
        }
        glow += s.room;
        if (mat.emissive.w > 0.5) {
            let day = abs(mat.emissive.w - 2.0) < 0.5 || mat.emissive.w > 3.5;
            glow *= s.base_col * select(1.2 * frame.sky[2].w, mix(4.0, 1.2, frame.sky[2].w), day);
            // + 2: CSP's glow mask, in the roughness map's alpha
            if (mat.emissive.w > 2.5) {
                glow *= s.glow_t.a;
            }
        }
        color += glow;
        if (in.lamps.w > 0.5 && in.lamps.w < 1.5) {
            color += traffic_lamp(in) * frame.debug.w;
        }
    }

    let dbg = i32(frame.debug.x + 0.5);
    if (dbg > 0) {
        // raw values straight to the target (sRGB-encoded by the hardware)
        var o = s.albedo;
        if (dbg == 2) { o = max(iv_irradiance(in.world, n), vec3<f32>(0.0)) * 10.0; }
        if (dbg == 3) { o = vec3<f32>(s.ao); }
        if (dbg == 4) { o = n * 0.5 + 0.5; }
        if (dbg == 5) { o = vec3<f32>(sun_shadow(in.world, ng)); }
        if (dbg == 6) { o = s.base_col; }
        // the pigment map (the ground's colour as the grass sees it)
        if (dbg == 9) {
            o = ground_pigment(in.world.xz);
        }
        // the dry line (red) over the wetness the shading uses (green)
        if (dbg == 7) { o = vec3<f32>(max(dry_line(in.world), 0.0), frame.wet.x, max(-dry_line(in.world), 0.0)); }
        // LOD crossfade: red = this instance is dithering out by that much
        if (dbg == 8) { o = mix(s.albedo * 0.5, vec3<f32>(1.0, 0.0, 0.0), select(0.0, 0.3 + 0.7 * in.inst.y, in.inst.y > 0.0)); }
        // (blended decals blend: skid marks hid the road under them)
        return vec4<f32>(o, select(1.0, clamp(s.alpha, 0.0, 1.0), (u32(mat.extra.w + 0.5) & 64u) != 0u));
    }
    let hz = haze(in.world);
    color = color * hz.a + hz.rgb * (1.0 - hz.a);
    g_env = vec4<f32>(tonemap(g_env.rgb * hz.a * frame.sun_color.w), g_env.a * hz.a);
    // alpha-blended materials (glass, blendMode 1 nets and fences) carry
    // their coverage in alpha; everything else is opaque
    // (the opaque pipeline has no blending, so only blended draws see it)
    var alpha = clamp(s.alpha, 0.0, 1.0);
    if (mat.surf.w > 0.0) {
        alpha = cov;
    }
    return vec4<f32>(tonemap(color * frame.sun_color.w), alpha);
}

// ----------------------------------------------------------------- sky ----

struct SkyOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

/// The world direction through clip-space point `ndc`, from the view-
/// projection's rotation rows alone: a direction is a point at infinity,
/// so the translation never enters. ⚠ It used to unproject two points
/// through inv_view_proj, whose translation terms (eye x 1/near, ~10^5 on
/// the Nordschleife with the cockpit's 3 cm near plane) cancel inside the
/// product: the direction carried up to ~1 degree of rounding, and the
/// clouds onboard came out in vertical streaks (near points) or blocks
/// (far points).
fn view_ray(ndc: vec2<f32>) -> vec3<f32> {
    let m = frame.view_proj;
    let r0 = vec3<f32>(m[0].x, m[1].x, m[2].x);
    let r1 = vec3<f32>(m[0].y, m[1].y, m[2].y);
    let r3 = vec3<f32>(m[0].w, m[1].w, m[2].w);
    // orthographic (the shadow passes' light matrix): r3 is zero, so the
    // sign test below never fires and cross(r0, r1) - the BACKWARD axis -
    // came back unflipped (camera-facing cards cast their mirror image)
    if (dot(r3, r3) < 1e-12) {
        return -normalize(cross(r0, r1));
    }
    var d = cross(r0 - ndc.x * r3, r1 - ndc.y * r3);
    // in front of the camera: positive clip w
    if (dot(d, r3) < 0.0) {
        d = -d;
    }
    return normalize(d);
}

@vertex
fn vs_sky(@builtin(vertex_index) i: u32) -> SkyOut {
    var o: SkyOut;
    let p = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
    o.clip = vec4<f32>(p, 1.0, 1.0);
    o.ndc = p;
    return o;
}

/// Nothing see-through in front yet (TrackRender::clear).
@fragment
fn fs_clear() -> @location(0) vec4<f32> {
    return vec4<f32>(1.0);
}

// ------------------------------------------------------------- clouds ----
//
// A raymarched cloud deck in the game's own noise (content/weather/
// cloud_noise.dds) with its default settings (clouds_settings/setting_1).
// ⚠ The noise channels' roles and the density / extinction scale are not
// decoded from the game's cloud shader (strict SKY4): base shape from R,
// erosion from G/B at the erode detail scale, a Nubis-style remap. The
// 512x512x64 volume is taken to span 8 km x 8 km x the deck's thickness.

// cloud_tex / cloud_density / cloud_shadow: clouds_common.wgsl

/// cloud_shadow from the map where it covers `w`, else marched here.
fn cloud_shadow_at(w: vec3<f32>) -> f32 {
    // the game's: by where the ray to the sun is 10 km up (clouds_common.wgsl)
    if (frame.clouds5.x > 1.5) {
        if (frame.clouds5.w <= 0.0) {
            return 1.0;
        }
        let q = w.xz + frame.atm.xz * ((10000.0 - w.y) / max(frame.atm.y, 0.001));
        let uv = (q - frame.clouds5.yz) * frame.clouds5.w + 0.5;
        if (any(uv < vec2<f32>(0.0)) || any(uv > vec2<f32>(1.0))) {
            return 1.0;
        }
        return mix(1.0, textureSampleLevel(t_cmap, s_clamp, uv, 0.0).r, min(frame.clouds4.w / 0.85, 1.0));
    }
    if (frame.cmap.w > 0.5) {
        let uv = (w.xz - frame.cmap.xy) / frame.cmap.z;
        if (all(uv > vec2<f32>(0.002)) && all(uv < vec2<f32>(0.998))) {
            return textureSampleLevel(t_cmap, s_clamp, uv, 0.0).r;
        }
    }
    return cloud_shadow(w);
}

/// One texel of the cloud shadow map: the march from the ground (the
/// track's ground height) at that texel's centre.
@fragment
fn fs_cloud_map(in: SkyOut) -> @location(0) vec4<f32> {
    let uv = vec2<f32>(in.ndc.x * 0.5 + 0.5, 0.5 - in.ndc.y * 0.5);
    let xz = frame.cmap.xy + uv * frame.cmap.z;
    return vec4<f32>(cloud_shadow(vec3<f32>(xz.x, frame.haze.z, xz.y)), 0.0, 0.0, 1.0);
}

/// The game's closed deck (skyamb.rs `deck`, which says where it is from):
/// its underside along `d` where the cloud is `den` thick (0..1), and how
/// much of it the haze leaves.
fn closed_deck(d: vec3<f32>, sun: vec3<f32>, sun_rad: vec3<f32>, den: f32) -> vec4<f32> {
    let y = max(d.y, 0.02);
    let b = 637100.0 * y;
    let t0 = sqrt(b * b + 2.0 * 637100.0 * 12500.0) - b;
    let t1 = sqrt(b * b + 2.0 * 637100.0 * 19500.0) - b;
    let ds = (t1 - t0) / 64.0;
    let st = 1.2 * ds;
    let x = 0.006 * st * den;
    let m = max(exp(-x), 0.7 * exp(-0.25 * x));
    let mu = max(dot(d, sun), 0.0);
    let ph = max(0.992775 / pow(1.007225 - 0.17 * mu, 1.5), 0.15 * 0.2079 / pow(1.7921 - 1.78 * mu, 1.5));
    let dd = 0.002 * den * ds;
    let tv = max(exp(-dd), 0.7 * exp(-0.25 * dd));
    let powder = 1.0 - 0.35 * exp(-2.0 * den);
    var tr = 1.0;
    var lit = 0.0;
    for (var i = 0; i < 64; i = i + 1) {
        let t = t0 + (f32(i) + 0.5) * ds;
        let h = t * y + t * t / 1274200.0 - 12500.0;
        if (h > 1750.0 || tr < 0.02) {
            break;
        }
        if (h > 350.0) {
            lit += tr * (1.0 - tv) * pow(m, clamp(floor((1750.0 - h) / max(st * sun.y, 1.0)) + 1.0, 1.0, 6.0));
            tr *= tv;
        }
    }
    lit *= powder / max(1.0 - tr, 0.01);
    let amb = frame.high_sun[2].rgb;
    let c = mix(0.018 * amb, sun_rad * ph, lit) + amb;
    return vec4<f32>(vec3<f32>(dot(c, vec3<f32>(0.2126, 0.7152, 0.0722))), exp(-3e-5 * t1 * t1 / 191130.0));
}

/// (in-scattered colour, transmittance) of the deck along `d` from the eye.
fn clouds(d: vec3<f32>, px: vec2<f32>, steps_in: i32) -> vec4<f32> {
    if (frame.clouds3.w < 0.5 || frame.clouds.z <= 0.0 || d.y < 0.02) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }
    let e = frame.eye.xyz;
    let bottom = frame.haze.z + frame.clouds.x;
    let top = bottom + frame.clouds.y;
    if (e.y > top) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }
    let t0 = max((bottom - e.y) / d.y, 0.0);
    let t1 = min((top - e.y) / d.y, t0 + 30000.0);
    // EVOVIEW_CLOUD_STEPS (frame.haze2.y when set): more steps for
    // single-frame captures, where TAA is not there to integrate the dither
    let mode = floor(frame.haze2.y / 1000.0);
    let steps = frame.haze2.y - mode * 1000.0;
    var n = select(40, i32(steps), steps > 0.5);
    if (steps_in > 0) {
        n = steps_in;
    }
    let dt = (t1 - t0) / f32(n);
    // per-pixel, per-frame start offset: TAA integrates the banding away
    // IGN stepped 5.588 px a frame (Jimenez's temporal IGN). The old
    // golden-ratio shift of the SAME pattern kept IGN's half-step between
    // horizontal neighbours every frame, so TAA's residual was a fixed
    // checkerboard on every cloud edge. EVOVIEW_CLOUD_NOISE=1 brings it back.
    var jit = dither(px + 5.588238 * f32(cloud_frame() & 63u));
    if (mode > 1.5) {
        // 2: white noise per pixel and frame - DLSS keeps IGN's lattice as
        // a checker on cloud edges at 0.667 scale (the default under DLSS)
        let h = vec2<f32>(px) + vec2<f32>(17.13, 3.71) * f32(cloud_frame() & 1023u);
        jit = fract(sin(dot(h, vec2<f32>(12.9898, 78.233))) * 43758.5453);
    } else if (mode > 0.5) {
        jit = fract(dither(px) + frame.haze2.z);
    }
    let hs = frame.high_sun[0];
    let sun = select(frame.sun.xyz, frame.atm.xyz, hs.w > 0.5);
    let sun_rad = select(frame.sun_color.rgb * frame.sun.w * frame.sky[0].w, hs.rgb, hs.w > 0.5);
    let mu = dot(d, sun);
    var amb_top = sky_radiance(vec3<f32>(0.0, 1.0, 0.0));
    var amb_bot = sky_radiance(normalize(vec3<f32>(1.0, 0.15, 0.0))) * 0.35;
    let shut = clamp(frame.wet.y / 0.65, 0.0, 1.0);
    var deck = vec4<f32>(0.0);
    if (shut > 0.0) {
        // ⚠ Its thicker and thinner parts, by eye: the noise at 9 and 2.5 km
        let b = (e + d * t0).xz + frame.clouds3.yz * frame.clouds3.x;
        let lump = 0.6 * cloud_tex(vec3<f32>(b.x / 9000.0, 0.31, b.y / 9000.0)).r
                 + 0.4 * cloud_tex(vec3<f32>(b.x / 2500.0, 0.67, b.y / 2500.0)).r;
        deck = closed_deck(d, sun, sun_rad, clamp(1.6 * lump, 0.15, 1.0));
        if (shut > 0.999) {
            return vec4<f32>(deck.rgb * deck.a, 1.0 - deck.a);
        }
    }
    // extinction per metre at density 1 (from globalDensity)
    let sigma = frame.clouds.w * 0.16 * frame.atm4.x;
    var tr = 1.0;
    var col = vec3<f32>(0.0);
    for (var i = 0; i < n; i = i + 1) {
        let t = t0 + (f32(i) + jit) * dt;
        let p = e + d * t;
        let h = (p.y - bottom) / max(frame.clouds.y, 1.0);
        let den = cloud_density(p, h, false);
        if (den > 0.001) {
            // optical depth toward the sun: 4 steps through the deck
            var od = 0.0;
            for (var k = 1; k <= 4; k = k + 1) {
                let q = p + sun * (f32(k) * 90.0 * f32(k));
                let hq = (q.y - bottom) / max(frame.clouds.y, 1.0);
                if (hq > 1.0) {
                    break;
                }
                od += cloud_density(q, hq, true) * 90.0 * f32(k);
            }
            // Multiple scattering as octaves (Wrenninge): each order sees
            // less extinction and a flatter phase. A soft powder term darkens
            // thin edges a little. ⚠ Was single scattering x a powder factor
            // (0.034 of the sun at best): every cloud came out grey and see-
            // through, ~130/255 where the game's track previews show ~220-245
            // on the lit side. sun x 2.5 matches the previews' highlights.
            var ms = 0.0;
            var ak = 1.0;
            var bk = 1.0;
            var gk = 1.0;
            for (var o = 0; o < 4; o = o + 1) {
                let ph = mix(hg(mu, -0.15 * gk), hg(mu, 0.7 * gk), 0.6);
                ms += ak * exp(-od * sigma * bk * frame.atm3.z) * ph;
                ak *= 0.6;
                bk *= select(0.3, frame.clouds5.w, frame.clouds5.w > 0.0);
                gk *= 0.5;
            }
            let powder = mix(1.0, 1.0 - exp(-den * sigma * 300.0), frame.atm3.w);
            let amb = mix(amb_bot, amb_top, h) * frame.atm3.y;
            let s = den * sigma;
            let step_tr = exp(-s * dt);
            let lum = sun_rad * ms * powder * frame.atm3.x + amb;
            // energy-conserving integration (Hillaire)
            col += tr * lum * (1.0 - step_tr);
            tr *= step_tr;
            if (tr < 0.02) {
                break;
            }
        }
    }
    // far clouds fade into the haze toward the horizon
    let fade = exp(-max(t0 - 4000.0, 0.0) * frame.haze.x * 0.35);
    return mix(vec4<f32>(col * fade, mix(1.0, tr, fade)), vec4<f32>(deck.rgb * deck.a, 1.0 - deck.a), shut);
}

/// The cirrus deck along `d`: (colour, opacity). A flat layer high above the
/// cumulus, in the game's own cirrus texture, drifting with the wind.
/// The cirrus layer's base uv along `d` (unbounded where the ray never
/// reaches it; cirrus() rejects those).
fn cirrus_uv(d: vec3<f32>) -> vec2<f32> {
    let e = frame.eye.xyz;
    let t = (frame.haze.z + frame.clouds4.y - e.y) / max(d.y, 0.01);
    let p = e + d * t;
    let wind = frame.clouds3.yz * frame.clouds3.x * 2.5;
    return (p.xz + wind) / 24000.0;
}

/// `g`: the screen derivatives of cirrus_uv (xy along x, zw along y),
/// taken by the caller in uniform control flow. ⚠ It sampled level 0
/// only: toward the horizon each pixel covers many texels, and the
/// streaky texture aliased into thin hard lines across the whole sky.
fn cirrus(d: vec3<f32>, g: vec4<f32>) -> vec4<f32> {
    if (frame.clouds4.z < 0.5 || frame.clouds4.x <= 0.0 || d.y < 0.01) {
        return vec4<f32>(0.0);
    }
    let e = frame.eye.xyz;
    let t = (frame.haze.z + frame.clouds4.y - e.y) / d.y;
    if (t <= 0.0) {
        return vec4<f32>(0.0);
    }
    let p = e + d * t;
    let wind = frame.clouds3.yz * frame.clouds3.x * 2.5;
    // one 1024 texture over 24 km, a second octave over 7 km
    let uv = (p.xz + wind) / 24000.0;
    let a = textureSampleGrad(t_cirrus, s_cloud, uv, g.xy, g.zw);
    let b = textureSampleGrad(t_cirrus, s_cloud, uv * 3.4 + vec2<f32>(0.37, 0.61), g.xy * 3.4, g.zw * 3.4);
    let m = clamp(dot(a.rgb, vec3<f32>(0.65, 0.0, 0.35)) * 1.15 - 0.08, 0.0, 1.0)
          * (0.65 + 0.35 * b.r);
    // thin toward the horizon (long path through haze, and foreshortening)
    let fade = smoothstep(0.01, 0.12, d.y);
    let alpha = m * frame.clouds4.x * fade * 0.85;
    let hs = frame.high_sun[1];
    let sun_rad = select(frame.sun_color.rgb * frame.sun.w * frame.sky[0].w, hs.rgb, hs.w > 0.5);
    let mu = dot(d, select(frame.sun.xyz, frame.atm.xyz, hs.w > 0.5));
    // ice crystals: strong forward scatter, bright where the sun is behind
    let phase = mix(hg(mu, 0.2), hg(mu, 0.85), 0.5) * 4.0 * PI;
    let col = sun_rad * phase * 0.06 + sky_radiance(vec3<f32>(0.0, 1.0, 0.0)) * 1.3;
    return vec4<f32>(col, alpha);
}

/// The sky as the game draws it (042c87b0): the air, the sun's disc, the
/// clouds in front, the air near the ground before them all, dark below.
fn game_sky(d: vec3<f32>) -> vec3<f32> {
    let s = textureSampleLevel(t_pano_sky, s_cloud, pano_uv(d, f32(textureDimensions(t_pano_sky).y)), 0.0);
    // half its strength a quarter of a degree out
    let disc = pow(clamp((dot(d, frame.atm.xyz) - 0.999) * 1000.0, 0.0, 1.0), 60.0);
    let k = frame.wx[4].z;
    var c = s.rgb * k + vec3<f32>(0.3, 0.65, 1.0) * frame.wx[4].x + frame.wx[2].rgb * (disc * frame.wx[1].z);
    if (d.y > 0.0) {
        let uv = cloud_uv(d);
        let cl = textureSampleLevel(t_clouds, s_clamp, uv, 0.0) * k;
        if (frame.wx[4].y > 0.0) {
            // (t_weather holds the stars: clouds.rs)
            c += textureSampleLevel(t_weather, s_clamp, uv, 0.0).rgb * air_through(d) * (frame.wx[4].y * (1.0 - clamp(cl.a * 10.0, 0.0, 1.0)));
        }
        c = mix(c, cl.rgb * frame.atm2.y + 0.15 * k * s.a * s.rgb, cl.a);
    }
    if (frame.wx[1].w > 0.5) {
        var f: vec4<f32>;
        if (abs(frame.lod.z - 1.0) < 0.5) {
            // (a mirror's far plane, on Medium)
            f = mirror_fog(frame.eye.xyz, d, 3000.0);
        } else {
            f = game_fog(frame.eye.xyz, d, SKY_FAR, frame.wx[1].w, true);
        }
        c = c * f.a + f.rgb;
    }
    return c * (1.0 - clamp(-d.y * 5.0, 0.0, 1.0));
}

@fragment
fn fs_sky(in: SkyOut) -> @location(0) vec4<f32> {
    let d = view_ray(in.ndc);
    if (frame.wx[1].y > 0.5) {
        return vec4<f32>(tonemap(game_sky(d) * frame.sun_color.w), 1.0);
    }
    var c = sky_radiance(d);
    // the sun disc, 0.53 degrees, with a little limb darkening
    let mu = dot(d, frame.sun.xyz);
    let disc = smoothstep(0.99995, 0.999975, mu);
    c += frame.sun_color.rgb * frame.sun.w * disc * 8.0 * (1.0 - min(frame.lod.z, 1.0));
    // cirrus sits above the cumulus: composite it first
    let cuv = cirrus_uv(d);
    // a level softer than the footprint: wisps, not texel detail
    let ci = cirrus(d, vec4<f32>(dpdx(cuv), dpdy(cuv)) * 2.0);
    c = mix(c, ci.rgb, ci.a);
    let cl = clouds(d, in.clip.xy, 0);
    c = c * cl.a + cl.rgb;
    return vec4<f32>(tonemap(c * frame.sun_color.w), 1.0);
}

