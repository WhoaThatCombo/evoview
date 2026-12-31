# Changelog

## Unreleased — accuracy and provenance pass

### The track editor shows the map as the game will

`src/edit/look.rs` (new), `src/edit/{view,gpu,things,ui}.rs`, `src/edit/edit.wgsl`,
`src/cull.rs`, `src/track.rs`, `src/render.rs`. Checked against pictures of two built maps
in the real game, from the same places with the same sun.

- The map is drawn from what the builder makes of it: worn tarmac, standing grass, the
  game's trees, the pit building, rails, signs, wires and lines the editor never drew. It
  is made beside the window whenever the map has rested for a moment (about 7 s for a
  whole map, 2 s for what is added to one of the game's tracks) and takes its place in one
  frame. Beside a finished build the picture was off by 23.8 on the whole (8 px blur,
  0..255), now by 5.4.
- What was changed since shows at once: moved and new things by spare copies of the same
  meshes, ground and roads in the simple drawing until the next look is there. That
  drawing has the builder's colours now, measured patch by patch.
- The eye in the top bar switches it off; the line at the foot says how things stand.
  `EVOVIEW_EDIT_LOOK=0`: never.
- The sun over a map based on a track stands where the game has it.
- A wood stands in the editor as the builder sets it, tree by tree, and raising a hill in
  one corner of it no longer shuffles the others.

### Shadows in the light of lamps

`src/lampshadow.rs` (new), `src/track.rs`, `src/track.wgsl`, `src/render.rs`, `src/cull.rs`,
`src/lights.rs`, `src/shader.wgsl`.

- At night the driven car's head lights and the six nearest lamps that cast shadows have
  a shadow map each, as in the game (eight in a captured frame, with its filter and bias):
  a pit building's shadow on the lane, the car's own under a street lamp, walls and
  barriers in the head lights' way. The lamps farther off still shine through walls.
- The driven car's own body and cabin are shaded with the same maps: under a pit lane's
  lamps the roof keeps the light off the floor.
- At tracks that ship baked lamp shadows (Imola, Brands Hatch, Bathurst) only cars are in
  a lamp's way: in the captured frame of Imola the game had none of the baked ones, and
  its crowds are lit though the lamps' own fittings are in the way.
- Costs nothing by day; at night 0.1 ms (Imola) to 0.6 ms (Spa) of the graphics card.
  `EVOVIEW_LAMP_SHADOWS=0` turns them off, `EVOVIEW_LAMP_SHADOW_RES` sets a map's side
  (1024).

### Whole trims, whole body colours

`src/load.rs`, `src/render.rs`. Seen in photos of the game, checked against its thumbnails.

- An option of a car's look brings everything that belongs to it. The look names one
  material, the design says what follows (`CustomizableMaterial` fields 13 and 201):
  the drift Supra had red seats with the standard cloth in the middle, the AE86 half a
  red interior. 28 looks of 17 cars.
- A look with a body material of its own wears it all over: the bonnet of the Camaro ZL1
  1LE is black to the nose, the drift Supra's mirrors and the 240Z G-nose have the colour
  of the rest. Only swaps to a material in `skins/` were taken before.
- Parts that copy the body's colour copy the one picked by hand, not the look's.
- The driver has a head while a free camera is in the car, as in the game.

### What mirrors show, and how bright

`src/render.rs`, `src/track.wgsl`, `src/track.rs`. Measured in the photos of five cars;
lifts 03e2db20 and 0408da00.

- From the driver's seat a door mirror is as bright as the one in the middle. It took the
  tint of the side window in front of it and was at 0.6 of the game's. A car without a side
  window, the MX-5 Cup, was right already. `EVOVIEW_MIRROR_TINT=1`: as before.
- The ground in a mirror has the full colour of its baked picture, as the game's plainer
  shader for mirrors reads no detail masks: Brands Hatch's verge was a blueish brown.
- How much of the sky dark ground mirrors goes by the material's own number past 1 as well
  (`GlobalIllumination_SpecularOcclusion`, 24 materials); it was cut there.
- What a car's paint mirrors has no nets, panes or painted lines in it, as in a captured
  frame of the game (its mirrors do). `EVOVIEW_CUBE_BLENDED=1` puts them back.

### Fences, nets and cloth at their full strength

`src/track.rs`. Lift 03bfffa0, seen in a photo of the Nordschleife.

- A blended material's alpha is its map times its colour's, and only the finished one is
  clamped, as in the game's shader. The colour's was cut at 1, and 37 materials have more:
  the cloth round the video screens was a film with the scaffolding behind it, the fences
  and nets of Spa, Monza, Road Atlanta, Laguna Seca, Sebring and others were too thin.
- A cut-out railing, net or grid is drawn from its front only where its file says so (146
  materials; 104 say both). From both sides the bars at the Red Bull Ring's stands were
  there twice, a little apart, and hid the seats behind.

### Cabins lit by a cube of their own

`src/probe.rs`, `src/render.rs`, `src/shader.wgsl`, `src/fxdata.rs`. Off captured frames by
night and under cloud.

- From inside the car its cabin mirrors, and is lit by, a second cube as in the game
  (`cockpit_cubemap`): turned with the car, with its own dash, doors and roof in it and
  the sky behind, drawn from where the car's file says and looked up in the box it gives
  (`ActorData.car` field 17, another in nearly every car). The cube round the car stood in
  for it, and lit footwells by night as if there were no car. The two take turns: about
  0.1 ms a frame. `EVOVIEW_CABIN_CUBE=0` leaves it out.
- Lamps shine into a cabin at their full strength: a fifth of it was a stand-in from
  before they had shadows, and what they hit directly had a third of the game's light.

### Hands on the wheel, leather with its own grain, one-sided panels

`src/carrig.rs`, `src/material.rs`, `src/render.rs`, `src/dash.rs`.

- At a standstill the driver's hands stay on the wheel: the idle clip moved the shoulders
  but not the arms, and the hands were 3 to 9 cm beside the rim on average. The game does
  not play that clip in the driven car at all; `EVOVIEW_DRV_IDLE=1` brings it back.
- The relief of a layer's clear coat repeats with the layer (`<L>_CustomClearCoatNormalUV`
  decides, as in the game's shader). In 785 materials, most of them cabin leather and
  plastic, it lay stretched over the whole part: an airbag cover looked crumpled.
- A car's surfaces are seen from their front only where the material says so
  (`cullMode`), as glass already was. `EVOVIEW_CAR_CULL=0` draws both sides.
- Air temperature and steering angle are whole numbers for the cars' screens: one showed
  "26.86400032043457".

### What cars and wet roads mirror

`src/track.wgsl`, `src/track.rs`, `src/probe.rs`. Off a captured frame of a damp pit lane.

- The picture round the car that its paint and a wet road mirror is lit as in the game:
  by the last level of the sky's cube. Walls in it had twice the light, ceilings four
  times; a damp road beside dark garages was up to twice too bright.
- Its maps are read two levels blurrier, and it has no decals (skid marks, dirt).
- A road in it has its rubber, and `Mirror_ColorMultiplier` comes after the water: a wet
  road was nearly black there on tracks that set it. In the mirrors too.
- `EVOVIEW_PROBE_DUMP=<file>` writes that picture out, to put beside a captured one.

### Black flags at the Red Bull Ring

`src/track.rs`.

- A material whose constant layer mix is all zeros shows its own maps. Ten had an empty
  layer over them: those flags, kerbs at Fuji and Brands Hatch, signs, hedges and lines
  at the Nürburgring, buildings at Imola.

### In the car: matte dashes, readable dials, an empty dash view

`src/shader.wgsl`, `src/material.rs`, `src/taa.rs`, `src/taa.wgsl`, `src/render.rs`,
`src/carrig.rs`, `src/headcam.rs`, `src/dash.rs`.

- A cabin's clear coat only mirrors what is round it, as in the game's cabin shader: the
  sun and the lamps had a highlight in it, and a sunlit dash shone like wet plastic.
- Corners darken by the game's present rule (0.3 m round a point, half as strong): the
  older one, 1.5 m, left dials under a deep hood a third of their light.
- The dash camera shows no steering wheel, no shift paddles and no driver.
- The chase cameras stay level with the world on a hill, as in the game: they take 0.6
  of the car's own pitch. Those in the car still go with the road.
- Dash screens show the distance driven (it began at 1234 km) and the weather's
  temperature (it was always 21 degrees).

### Lamps at night, and one at the pit exit

`src/signals.rs`, `src/load.rs`, `src/track.rs`, `src/track.wgsl`.

- The signal at a pit exit lights one lamp of its three, the green one, by the colours
  its mesh gives them. All three were lit. In a race it is the red one.
- The lamp beside it shines as strongly as the track's file says, read off a captured
  frame. It was 64 times too strong at Imola and flooded the pit lane with cyan.
- A lamp's highlight on roads and walls is the game's (GGX with its shadowing and
  Fresnel, times the lamp's own `specular_scale`): the streak below a lamp on a road
  seen flat was missing.

### Light under clouds, and beside buildings

`src/skyclouds.wgsl`, `src/skyclouds.rs`, `src/track.wgsl`, `src/track.rs`.

- Clouds let as much light through as the game's: on its way to the sun a cloud's
  thin edge is taken without the fine noise, a ray ends where a tenth of the light is
  left, and there is no silver lining on a day without sun. An overcast sky gave 14 %
  too much light; it is within 1 % of a captured frame now, and the glaring spot round
  the hidden sun is gone.
- The baked light round buildings is read as in the game: at the height of the cell's
  own ground, not one blended with a roof's, and with each cell's share of the sky
  taken before cells are blended. Yards and walls beside buildings had up to 1.6 times
  the game's light, on sunny days too.

### Night: the car's lamps as in the game

`src/lights.rs`, `src/track.wgsl`, `src/shader.wgsl`, `src/clouds.rs`, `src/load.rs`.

- Head lights throw the game's own pattern on the road (`projection_light_1`, laid
  over the lamp's 100 degrees, mirrored for the left lamp). The light was a plain
  cone: too bright just before the car, too weak from ten metres on.
- A lamp reaches as far as it is strong: 180 m for a race car's low beam, 30 m for
  its yellow day light. All of them reached 300 m.
- The lamp in the cabin is lit (75 cars have one, blue in most race cars).
- Every lamp, the track's too, reaches round roads, ground, fences and lit windows
  that do not face straight away from it, as in the game's shaders; walls of the
  plain material, people and plants do without, as there.
- A dash's screens no longer glare at night.

### The road's own rubber and water, as in the game

`src/dyntrack.rs` (new), `src/track.wgsl`, `src/track.rs`, `src/rain.rs`, `src/post.rs`.

- The game ships a map of every track layout: for each 0.37 m of road the rubber
  that lies there and how much of the weather's water it holds. evoview reads it
  now. In the wet a road is dry on its crown and wet where water gathers, instead
  of the same everywhere with invented puddles, and the tyres feel the same water.
  On a dry road rubber darkens the racing line, wipes the asphalt's patches out
  and gives it its own shine; the white lines and kerbs show their rubbered paint.
- Standing water is a layer over the asphalt, which keeps its own grain below it.
  Before, the asphalt itself turned into water: a damp straight was a grey mirror.
- Tracks without such a map (the free roam map, mods) look as they did.
- `EVOVIEW_RUBBER=0..1` sets how much rubber lies there (the game's Optimum grip, 1,
  is the default, Fast is 0.5). With it the road is as dark as in the game's own
  pictures at every amount of rubber, to 2 %.
- A camera that sees nothing but the driven car takes its exposure from the driver,
  and without him opens up as the game's does. Views into the cabin were four times
  too dark.
- Dash screens are as bright as the game's, by its curves over the sun's height and
  the weather (`src/lights.rs`); by day they were up to 2.8 times too bright.
- Cabins mirror the surroundings as the game's do, without the car's own roof and
  doors in the way (`src/shader.wgsl`; `src/cabin.rs` is gone): roofs, pillars, doors
  and dashboards had half the game's light.

### Materials with a parent as in the game

`src/load.rs`.

- A material file can name a parent. The game then takes everything from the
  parent - shader, how it blends and is cut out, values, textures - but for what
  the file flags as its own; the rest of the file is what the parent once was.
  evoview let the file's own copies through where it had no list of flags or the
  parent had no value, took its shader and blend fields, and asked the parent's
  parent as well. 859 of the game's 2730 such materials change: the BMW M2's
  third rim was missing altogether, the Morgan had green mudguards and another
  livery's number, suede seats a clear coat, spectators and grasses the wrong
  cutout, 38 of the Eifel's road signs white backs. The game's own pictures of
  the M2 and the Morgan agree.
- Car parts whose layers have fixed weights use them when there is a layer map
  as well, as the game's shader does: the carbon bonnets, roofs and mirrors of
  the GT3 RS Weissach, GT4 RS, M2, Purosangue and others were painted (54
  materials, `src/material.rs`). With an opacity map too: about 140 grids,
  nets and stickers had their base alone. And the Red layer is no longer laid
  on twice where it has a colour map that is switched off (alcantara and
  leather of 56 materials were too dark).
- Dials, switch legends and stitches (VehicleLed, 161 materials) have the three
  layers of the shader they are made of: black rings round the GT3 RS's dials
  and numbers on its clock, yellow signs on its paddles, blue badge and yellow
  stitches on the Alpine and the Dallara. Their sheets lost the layers to the
  opacity map before; the game's picture of the GT3 RS shows them. The dials of
  the i30 N, the 205 T16 and the 718 GT4 RS were white or empty and can be read.
- A bump that leans away from the eye keeps its light; it was turned over, black
  patches on alcantara seen at a low angle. The game turns whole faces only.
- Windscreens (VehicleWindshield) are read as the other car glass.
- A converted or edited car whose file forgets a flag looks wrong here too now,
  as it does in the game.

### Light in dull weather and with a low sun, as in the game

`src/track.wgsl`, `src/probe.rs`, `src/skycube.rs`, `src/skyamb.rs`, `src/render.rs`,
`src/skyclouds.rs`, `src/post.rs`, `src/load.rs`.

- How much a surface mirrors comes from the game's own table, for tracks and for
  cars outdoors. The formula in its place gave rough surfaces seen at a low angle
  half of that or less: a dry road towards a sunset had no glow.
- The table's file is read in its right order. Cars in the showroom had parts of
  it mixed up, and mirrored too much or too little.
- The track mirrors a cube of the sky with the game's own blurred levels, in place
  of a formula for them that was too bright and too red near a low sun.
- The light from the sky is measured from the sky that is drawn, clouds, haze and
  all, until it settles. Under rain at Spa it was a seventh too weak: the air that
  the clouds light was left out.
- Roads, walls and windows near the car mirror what stands round it, as in the
  game's shaders: a wet road beside the pits is dark, not as bright as the sky
  over them. From the car's own cameras only (cockpit to chase, onboard); in the
  TV and free cameras the game has it off, and so has evoview, however near the car
  such a camera flies. Each material says how far off a thing may be; a window with
  a room behind it mirrors the sky above it. `EVOVIEW_TRACK_CUBE=0`: as before.
- A large thing comes into the car's reflections over a few metres, not in one
  frame: in the rain a wet road could go dark at once.
- With that the grey floor in the reflections is right on a wet track too. The rule
  that kept it to dry ones is gone.
- From the bonnet and the bumper the car counts for the exposure, as in the game;
  from the driver's seat it does not. With a white bonnet the picture was half a
  stop too bright, with a dark one too dark.
- The sky and the light go by how high a track lies. At the Red Bull Ring (667 m)
  both were 10 % too red.
- A car under a grey sky gets the light it has in the game: a white bonnet was a
  quarter too dark. The clouds' shadow takes no sky light from cars and roads.
- Dark grass has no pink film in dull weather.
- Under a low sun only what stands within about 90 m shades the ground near the
  car, as in the game: a sunset shines down the straight past the trees at its
  end. `EVOVIEW_SHADOW_REACH=far`: as before.

### One picture in all mirrors, cars in them, and the crowd's clothes

`src/mirrors.rs`, `src/carcull.rs`, `src/signals.rs`, `src/load.rs`,
`src/track.rs`, `src/track.wgsl`, `src/shader.wgsl`.

- All mirrors of a car show one picture, as in the game unless told otherwise
  there: that of the camera at the car's back, each glass the part its uvs cut
  out. It is drawn anew every other frame (`EVOVIEW_MIRROR_EVERY=1`: every
  frame); each glass was, one in three.
  `EVOVIEW_MIRROR_OWN=1` gives every mirror a view of its own again.
- The other cars are in the mirrors, out to 200 m; only the track was.
- Opponents have their shadow on the ground under them, in the mirrors too: its
  rows went to the first meshes of the track, and the cars seemed to float in
  dull weather (`src/replayscene.rs`).
- The numbers that pick the clothes of spectators and the colours of props and
  trees are worked out as the client does, in the same single precision, from
  the box the mesh file states, and count copies that stand in one another
  (Bathurst's crowd was dressed wrongly).
- Grass keeps as many tufts far away as in the game: the lower of the setting's
  share and the level's own, not their product, so verges are as green. Tall
  grasses with fine models are thinned like the rest: brown stalks hedged the
  banks at Brands Hatch. Those of the free roam map stand all over it (a cap
  left out the last quarter of its million), and like the other grass they do
  not keep their fine models further out in a narrow view.
- The shadow maps hold what sways in the wind or moves by a clip at rest, and it
  asks them where it stands at rest, in place of a flag's width nearer to the
  sun. Flags look as they did; people and trees have no old shadow of
  themselves on them either.
- Bases laid on by the world lie from three sides or from above as their shader
  has it, their bumps too: the stones in the wire cages at Brands Hatch looked
  crumpled. In mirrors nothing reads its shade maps, as in the game.

### Trees, nets, flags and wires as in the game

`src/track.rs`, `src/track.wgsl`, `src/load.rs`, `src/taa.wgsl`.

- Trees that are one flat picture look at the eye's place, as in the game's
  vertex shaders, so a row of them has the game's outline.
  `EVOVIEW_TRACK_FACING=1` is the old turn, along the view.
- Trees and bushes are cut out by the values their files have for a plain
  test: light comes through the edges of their crowns.
- Plants, flags, tents and road signs are read as their shaders read them, by
  the names without a layer: some trees shone like wet paint, garden flowers
  were all one kind and some road signs showed another sign.
- Flags, tents and tarpaulins let the sun through; they were black against it.
  A waving flag no longer hangs in the shadow it cast in another place.
  More of it comes through leaves: its spread was taken to the wrong base.
- Grasses take the ground's colour only where their maps say so: tall yellow
  stalks were black.
- Most trees and all paddock flags have no glint of the sun, as their files say:
  a flag seen from its edge was a white line.
- Nets and fence bars lose their shine with distance, as in the game: they were
  bright lines against the light. Their pictures are read as sharp as the
  game's (`EVOVIEW_SEETHROUGH_MIP_K=0`: softer).
- Whatever mirrors the ground mirrors the game's grey one (`EVOVIEW_SKY_FLOOR=0`:
  not).
- Power lines thinner than a pixel stay in the picture (`EVOVIEW_TAA_THIN=0`:
  not).

### Mirrors, reflections and rain as the game draws them

`src/cull.rs`, `src/load.rs`, `src/track.wgsl`, `src/taa.wgsl`, `src/shader.wgsl`,
`src/rainfall.rs`.

- What a car mirrors, and what its mirrors show, is what the game puts there.
  Each mesh file says what it is, whether mirrors or reflections leave it out
  and whether mirrors have it from twice as far; mirrors have things to 200 m,
  crowds to 50, trees to 100, the ground to 1000 and no grass, a car's paint
  only what stands round the car. `EVOVIEW_VIEW_LOD=own` is the old rule.
- Both are lit as the game lights them: shadows near the car alone (the main
  view's first cascade), and half the open sky in place of the baked light. A
  mirror's road was twice as bright in dull weather. `EVOVIEW_VIRTUAL_MIRROR=1`
  shows the game's virtual mirror at the top of the picture, to compare with.
- The air in a mirror is the game's thin one for such views, and the driven
  car's own shadow is not in it.
- Damp and wet roads do not mirror what is on the screen: the game on Medium has
  no such reflections. `EVOVIEW_SSR=1` has them back.
- Tinted glass is as dark as in the game where a material names an opacity map
  it does not use: the sky shone through the tower's windows at Brands Hatch.
- The picture in a mirror or a rear-view screen takes no shade from the housing
  round it (a door mirror had a quarter of its light in some cars), a tinted
  side window darkens the mirror behind it, and the glass shows the whole of
  its picture's light (`EVOVIEW_MIRROR_GAIN`, 1).
- A sheet of decals with paint layers keeps its cutout: no white patch behind
  the Audi R8 GT3's grille, no second arrow beside its lamp.
- Roads have their plain colour in both, times the material's
  `Mirror_ColorMultiplier`.
- Walls a few kilometres from a map's origin (the Nordschleife) had blotches of
  their own contact shadow: positions are worked out from the camera now.
- Falling rain is as faint as the game's, and its drops on the paint are few
  and flat; they covered the whole car like hammered metal.

### The game's tracks by night, and what was missing on them

New `src/signals.rs`; `src/load.rs`, `src/track.rs`, `src/track.wgsl`,
`src/lights.rs`.

- The crowds of Spa and Brands Hatch, marshals, light panels, pit exit lights,
  and what a track had more than 200 of (firs, parked cars) are there. The
  Nordschleife has its practice scenery.
- Most copies of a prop, a tree or a spectator have the colour they have in the
  game. (Which of its masks a set of copies takes hangs on the order the game
  read its files in, so a few awnings and carts still have another one's.)
- Lit windows show the rooms behind them; signals are dark but for the pit
  exit's, which lights the wall and the road (green; `EVOVIEW_PIT_LIGHT=red`
  for a race's grid; how strongly is measured from two pictures).
- A car's lamps light the road each in its own colour: day lights, low and high
  beam, tail, brake and rain lights, the nearest opponents' too.
- Materials: a prop has the one its mesh names, the pipeline decides how it
  blends, layers have their opacity and light maps, a splat map its scale.
- Shade under roofs, in garages and in corners is as deep as in the game, a
  glass front mirrors the sky and not the inside of a garage.
- The pit boxes are lit at night.
- Low stars are orange.
- Tyre marks in Spa's pit lane; tan grooves across its grid; coloured fuel rigs
  in every pit lane; stones in the wire cages at Brands Hatch.
- A material's shade and relief are put together as in the game: map times
  strength, each layer's own, the base's over the finished layers. A normal map
  whose scale is below 0 is turned over (Spa's ivy is lit from above now).
- What mirrors the sky mirrors a quarter less of it once the sun is gone, at
  night, in rain and under an overcast sky: a wet road is darker.
- Windows and nets have the air between them and the eye, not that of the sky
  behind them: the windows of Brands Hatch's tower are dark, not white.
- Track editor: a prop that is moved stays in sight and keeps its colour.
- A race has the race's scenery: the start line of the Nordschleife, the grid
  boxes of Donington Park, Road Atlanta, Sebring and Watkins Glen, and no hot
  lap line at COTA, Laguna Seca and Mount Panorama (`EVOVIEW_RACE_SET=1`: for a
  lone car too).
- With all of this a frame takes no longer than in the last release.

### The game's weather, sky and clouds

New `src/weather.rs`, `src/skyclouds.rs`, `src/skyfog.rs`; `src/skyamb.rs`,
`src/sky.rs`, `src/track.wgsl`, `src/taa.wgsl`.

- The game's nine weathers, `--weather NAME` or `EVOVIEW_WEATHER`. Without one
  it is CLEAR, as in the game: thin high cloud, no field of cumulus any more.
- The clouds are the game's own cloud pass with its noises and its map. In the
  pictures of the game they were checked against they stand in the same place.
- An overcast or rainy sky dims the sun and greys the air as the game does it;
  haze and ground fog are the game's, with each track's own settings.
- The light of the sky on the ground takes the clouds into account.
- Haze has the light of the sky behind it: pale blue at the horizon, never dark.
- At night the sky is lit by the moon and has the game's stars.
- The clock knows no daylight saving time, as in the game (its table of it is
  broken), so 13:00 is an hour later by the sun than it was.
- The last ten degrees of the setting sun light the ground less and less.
- The wind and its gusts go with the weather.
- The air is laid over the scene before pixels are mixed, so nothing far off
  has a dark outline in fog or rain.
- Falling rain is fainter and falls as fast as the game's (its particle file).
- A wet AC1 road mirrors the clouds blurred, like the game's roads.
- The chosen weather decides the tyres and the setup too.

### Quicker to open, and a clean-up

- The track editor opens in about two thirds of the time it took, an AC1 car
  alone and a mod track in the viewer as well.
- Static cars on a map keep their colour from one start of the editor to the
  next.
- Gone: the `.evocar` format, the `EVOVIEW_*_OLD` switches (each brought back
  an older behaviour for a comparison) and code nothing used.

### Roads, verges and cabins look as they do in the game

`src/track.wgsl`, `src/track.rs`, `src/shader.wgsl`, `src/material.rs`, `src/cabin.rs`, `src/post.rs`. The
rules come from the game's shaders and files, checked against pictures of the game.

- Views out of the car were up to three times too bright: the picture's brightness is now set by what is
  outside, not by the dark cabin.
- Cabins of the game's cars are lit by the sky as in the game, and roof and doors keep the outside out of what is inside.
  Roofs and pillars were too light.
- Cloth, leather and carbon in the cabin show their weave.
- Asphalt has the game's grain, with dark between the stones. Painted walls, kerbs and lines show the
  bumps, the shine and the wear of each layer, in the same places as in the game: cracks and holes in a
  pit wall are where the game has them.
- The Eifel's tarmac without lines is as dark as the rest of the road; it shone almost white in the sun.
- Verges, sand and trees have no black specks and are lighter where their bumps lean away.
- Grass stands in clumps with bare ground between them. There is as much of it as "Scenery detail" asks
  for: Low 15 %, Medium 35 %, High 75 %, Ultra all (a change shows at once). `EVOVIEW_GRASS_DENSITY=1`
  draws all of it as before.
- Leaves, nets and grilles are as thick as the game draws them.
- Textures seen at a flat angle are read 4 times along the view, as on the game's Medium filtering (was 16):
  the road ahead is streaked across instead of grainy. AC1 tracks and cars and the track editor keep 16.
  `EVOVIEW_ANISOTROPY=16` is the old look. Track textures are sharpened by half a level instead of one, as
  in the game without an upscaler (`EVOVIEW_MIP_BIAS=-1` as before).
- What is seen through a car's windows was too dark: the glass was drawn from both sides.
- A race car's buttons and dials are lit by day too, with less light at night, as in the game.

### Cars look as they do in the game

`src/shader.wgsl`, `src/material.rs`, `src/probe.rs`, `src/contact.rs`, `src/mirrors.rs`, `src/lights.rs`,
`src/carphys.rs`. Held against pictures of the game with 13 cars, the car on the same spot to a few
millimetres; the rules come from the game's shaders and files.

- The body sits as high and as level as in the game. Most cars stood 1 to 6 cm too high.
- Daytime running lights are on with the engine.
- Reflections on the bodywork are the game's: softer, nothing slides over the doors while driving, no
  second sun in them.
- Tyres have the game's black, sheen and shade in the wheel arch, and darken towards the road. A car
  wears the tyres it drives on: soft ones with red letters, wets in the rain.
- Brake discs, headlight housings and bare carbon had the wrong colour or no weave. Ribbed lamp glass
  shows the lamp behind it.
- In the rain the paint keeps its own gloss and takes drops; it was all chrome.
- The shadow under a car lies on the road and is as dark as the game's.
- Mirrors seen from outside show no picture, as in the game: their glass is a dark metal, lit like the
  rest of the car. That saves the time to draw them. A free camera in the driver's seat sees them work.
  An AC1 car's mirrors work from everywhere, as before.
- Grilles, displays and mirror glass without a shade map take the shade their material names.
- For comparisons: `EVOVIEW_HOLD` keeps the car where `EVOVIEW_START` puts it (1: handbrake, 2: foot
  brake with its lamps on, 0: no brake), `EVOVIEW_CAM_LIST=1` prints where its cameras are,
  `EVOVIEW_MIRROR_SEEN=1` keeps the mirrors alive from outside. The reflection cube:
  `EVOVIEW_PROBE_BOX=0` looks into it without the box round the car, `EVOVIEW_PROBE_Y` is its height over
  the car's origin (1.0 m), `EVOVIEW_PROBE_FAR` how far it sees (60 m).

### Track editor: the game's own things

- 256 of the game's own models can be put on a map: tyre walls, start lights,
  pit gear, tents, vehicles, lamps that light up at night, rocks, signs. They
  come from the installed game; a map only names them.
- The ready-made sets use them. New sets: fan zone, building site, playground.
- The little pictures in the list show the whole thing, sizes are given in
  centimetres and tenths where that matters.

### Track editor: the game's own tracks as a start, another car for the test drive

New `src/edit/scenery.rs`, `src/edit/cars.rs`; `src/edit/curve.rs`, `src/cull.rs`, `src/load.rs`.

- A map can be made from one of the game's own tracks. It becomes a track of its
  own; the game's stays as it is. It is shared as a project, which holds only
  the changes.
- The scenery of the track a map is based on can be changed: click a tree, a
  barrier or a stand to move, turn, copy or delete it. "Cleared area" takes away
  everything inside an outline and opens the invisible walls there.
- Roads can be drawn on such a track. They lie along its ground, take on what is
  beside them, and nothing grows through them.
- The car beside Test (F6) chooses what is driven, from all cars on the PC. The
  editor starts again with it, at the same spot, with unsaved changes kept.
- Only what the chosen layout has of its own is offered for change.

### The free roam map: no more hangs, 40 % less time a frame

`src/terrainsplat.rs`, new `src/outpipe.rs`, `src/cull.rs`, `src/simpool.rs`, `src/race.rs`,
`src/render.rs`, `src/track.rs`, `src/vram.rs`, `vendor/wgpu-core`. The same picture to the bit.

- Now and then a frame took 0.1 to 2 s there. The ground under the wheels was
  read 19 MB at a time in the middle of the physics step, and with opponents and
  traffic about, the same pieces again and again. It is read in small pieces now,
  once, far ahead of the cars.
- A line written to the log waited for the disk too. A thread writes them. Nor
  does a full disk end evoview any more.
- Rarely used parts of evoview and of the graphics driver were read from the disk
  when first needed, 0.1 to 0.7 s if that was busy. They are read at the start.
- When evoview cannot start, the last line of its log says why in plain words.
- Replays: a cut to the cockpit no longer begins with a picture from inside the
  driver's face.
- At 3440x1440 with ten opponents and traffic a frame takes 17 ms, was 29. The
  race tracks are limited by the graphics card there and stay as they were; at a
  small size a race start with 20 cars takes 7.0 ms, was 8.6.
- 420 MB less graphics memory there. On a card with 5 GB free the map ran at 5
  frames a second; it runs as on a large one now, with smaller textures. ⚠ 4 GB
  are still too few for it.
- ⚠ A race with opponents no longer depends on how many threads the PC has, but
  differs by a hair from the ones before.

### Everything starts sooner, in less memory

New `src/early.rs`, `src/splash.rs`; `src/load.rs`, `src/pkg.rs`, `src/material.rs`,
`src/render.rs`, `src/cull.rs`, `src/track.rs`, `src/trackdrive.rs`, `vendor/wgpu-core`.
The same picture to the bit, and the same driving. M4 GT3, 1280x720, medians of
three, from a cold file cache (SATA SSD) and a warm one:

| | cold, s | warm, s | first start, s | peak RAM, MB | peak commit, MB | VRAM, MB |
|---|---|---|---|---|---|---|
| M4 GT3 alone | 4.4 -> 2.3 | 2.6 -> 1.2 | 5.0 -> 2.9 | 968 -> 674 | 1558 -> 1275 | 586 -> 586 |
| Imola | 12.1 -> 8.1 | 6.0 -> 2.6 | 17.0 -> 5.7 | 3225 -> 1756 | 4952 -> 4292 | 2696 -> 2759 |
| Mugello (mod) | 6.9 -> 3.3 | 4.5 -> 2.5 | - | 1432 -> 982 | 2539 -> 2329 | 1242 -> 1321 |
| Nurburgring | 26.3 -> 16.6 | 12.3 -> 6.5 | - | 5514 -> 3123 | 8301 -> 7751 | 4662 -> 4662 |
| Eifel free roam | 47.5 -> 29.5 | 29.2 -> 15.7 | - | 7547 -> 6451 | 11579 -> 11170 | 5668 -> 5738 |

- Vulkan is opened as the load starts, not after it (0.7 to 0.9 s), and every
  pipeline is made once meanwhile: the first start of a new build or driver no
  longer waits for its shaders after the scene is read: Imola 17 s, now 5.7.
- A track's and the driven car's textures go to the graphics card as they are
  read, beside the next ones' reading, and are not held in memory; those no
  shader draws are not read.
- The track's light, lamps, decals and animations are read beside its meshes;
  the package's table is read by eight threads and held once, not per car and
  track; culling and instance data are made on several threads.
- wgpu walked every user of a shared texture each time it got one more
  (vendor/wgpu-core/PATCH.md).
- A small window says what is loading from the first tenth of a second on
  (EVOVIEW_SPLASH=0: none).
- Paused, or minimised, offline: 30 and 15 frames a second at most.
- EVOVIEW_BOOT_LOG=1 prints the start-up as a timeline.

### TV cameras where they belong, with the car in the picture

`src/cams.rs`.

- Brands Hatch was filmed from under the ground, and Imola's TV2, Suzuka West's,
  Mount Panorama's and one Nordschleife set cut to the wrong camera: a camera's
  stretch of track is in the world's coordinates already, and evoview moved it
  with the camera (by up to 4.6 km).
- The aim trailed a passing car by a fifth of a second, and one close by at
  110 km/h was out of the picture. It moves with the car now, and the zoom
  follows sooner.

### Opponents hold the wheel still and the tail in line

`src/aidrv.rs`, `src/aigear.rs`, `src/ailaunch.rs`, `src/rigcar.rs`, `src/carphys.rs`,
`src/ac1/ai.rs`, `src/ac1/sweep.rs`, docs/AI_PARITY.md.

- **The wheel.** They shook it 12 to 15 times a second, two to fifteen times as much
  as the game's AI in the same cars. The racing line's direction jumped at each of
  its points, and the game smooths the rate its steering PID works on, over 0.02 s,
  which was missed. It moves as in the recordings now.
- **The gas** out of a corner is no more than the driven tyres have grip for beside
  the corner's, as the game's race plan has it; it was all or nothing, ten times a
  second. `EVOVIEW_AI_GAS_TYRES=0`: as before.
- **Gears.** The torque under the revs a car pulls away at is as the game's plan has
  it, and those revs are the game's own figure, boost included: the 1969 Corvette
  takes 2nd out of Monza's first chicane and slides 14 degrees, not 38. A kick in a
  mod's torque curve below its idle revs is not read (the AC1 718 Spyder RS changed
  up to 5th at 25 km/h).
- **Grip.** ⚠ What the game gives its AI's tyres on the brakes goes over 0.2 s, not in
  one step: they stepped out on it in Imola's top chicane. An AC1 car that only
  shakes on it gets none: the No Hesi NSX-R goes through Monza's first chicane again.
- 154 drives of the stock cars alone 134.9, now 136.0 km/h, none goes wrong (1); 267
  of AC1 cars 138.6, now 139.4, wrong 2 (4), two mods that did before. Beside the
  game's own AI the ten converted cars are 1.65 % off (1.8). Six races of ten: 132
  contacts (133), none stuck.
- Braking was checked against replays of five stock cars: g for the same pedal within
  5 % in the 296 and M4 GT3, 8 % in the 992 GT3 RS and F2004 (the Supra 5 to 19 %, on
  twenty samples); what looked like a gap was the pedal of the
  game's AI, chopped by its limiter.
- ⚠ Left: the TS040 still takes 5.0 s to 100 km/h from a standing start (3.3 in the
  game), its rear wheels let go too often; AC1's R18 is 2.5 % slower than on its own
  auto-shifter, which keeps it under the revs its front motors stop at.

### Green grass at the Nurburgring, Laguna Seca and in free roam

`src/track.rs`, `src/track.wgsl`.

- Their grass was near black, and from a trackside camera the hillsides had dark
  patches all over. Grass takes the colour of the ground from a map laid over
  the track; these three repeat a small one all over the world instead
  (Pigment.world_align), and evoview took one grey pixel of it for all. As the
  game's grass vertex shader does it now (0348d0d0).
- The materials say how much of that colour they take
  (Pigment_BaseColorIntensity, 0.75 to 0.8 there): it was always all of it.

### Less shading for nothing: 1.4 ms a frame

`src/track.wgsl`, `src/shader.wgsl`, `src/render.rs`, `src/track.rs`.

The same picture to the bit, by day, at night, in rain. At 3440x1440 with ten
opponents, held frame:

- Scenery (0.8 ms): it looked up the light volumes twice and kept one, the
  haze's sky twice and kept one, the cloud deck for surfaces too rough to show
  it, and went over ten headlight beams with none lit.
- Cars (0.6 ms in the chase view): materials that never drop a pixel are
  compiled without the discards, as the scenery's are, so what another panel
  hides is not shaded. EVOVIEW_CAR_WHOLE=0: as before.

### Opponents change gear as the game's do, on the tyres it gives them

New `src/aigear.rs`, `src/aidrv.rs`, `src/rigcar.rs`, `src/sctm.rs`,
docs/AI_PARITY.md. Beside recordings of the game's own AI at Imola in ten cars
converted from AC1, evoview driving the same packages.

- **Gears.** They left the box to the car's auto-shifter. The game's race AI does
  not use it: it changes up at 0.99 of the limiter or where the next gear pushes
  harder, and on the brakes goes down through the gears so that it leaves the
  corner in the right one. With a converted car's auto-shifter (which waits for
  4000 rpm less) they came out of every corner in top gear. `EVOVIEW_AI_GEARS=0`:
  as before.
- **Grip.** The game multiplies the sideways force of its AI's tyres by 1.2 on the
  brakes and at or over the target speed, and takes the loss of grip in a slide
  away. Theirs too now; the player's tyres are as they were.
  `EVOVIEW_AI_GRIP=0`: as before.
- Time over the first 1.1 to 1.8 km from 250 m after the start: E30 7.9 % slower
  than the game, now 0.8; S2000 5.0, now 0.2; AE86 6.4, now 1.8; the T-180s 7, now
  2.6. The ten: 4.4 % off on the mean, now 1.8, the worst 2.8.
- 154 drives of the stock cars alone 133.5, now 134.9 km/h, 267 of AC1 cars 137.2,
  now 138.6; gone wrong 6, now 5: right now the F40 LM, 595 SS, 190 Evo II and
  proto Mach 4, wrong the 992 GT3 R Rennsport at Imola's top chicane (it takes it
  in 1st now), the No Hesi NSX-R in Monza's first and the 1969 Corvette (a slide).
  Six races of ten opponents: 125 contacts, were 166; none stuck, were 5.
- ⚠ How early they go down is by the driver's skill in the game; here as most of
  the ten recorded did. Off the brakes the changes have three rules of ours
  (docs).

### Drive a mod car without installing it

`src/pkg.rs`.

EVOVIEW_MOD_PKG=<file.kspkg> lays a car's package over the game's, read where it
is: `--drive-car <its id>` then finds it, its AI data too.

### One-sided scenery is culled by the graphics card

`src/track.rs`, `src/cull.rs`.

- Nearly every solid material shows one side only, which the shader did by
  dropping pixels; so no hidden wall or road was found hidden before it was
  shaded. The card drops the other side itself now, where no placement of the
  mesh is mirrored: 3440x1440, ten opponents, held frame: 1.3 ms less at Monza,
  0.9 at the Nurburgring; from the cockpit, mirrors included, 0.5 to 0.7. The
  same picture on seven tracks. EVOVIEW_OPAQUE_WHOLE=0: as before.
- Tried and left out: the scenery's depth in a pass of its own before (0.4 ms
  less at Spa, 0.2 more at Monza).
- The sky's light over the clouds is kept until the sun moves: 0.5 ms of CPU a
  frame.

### Opponents drive the game's race plan and start as its drivers do

`src/aiplan.rs`, `src/ailaunch.rs`, `src/aidrv.rs`, `src/racecraft.rs`,
`src/race.rs`, `src/rigcar.rs`.

- **The plan.** The game's AI steers along a path ten seconds long, made anew
  every 0.1 s: the offset from the racing line that asks the least extra grip,
  inside the road and clear of the other cars. evoview moved the whole line over
  by one offset, at 2.5 m/s, and straight back after a pass. A car now passes
  along a curve, stays where it is after it, and is back on the line where a
  corner takes the room. 32 races of ten cars: 759 contacts, were 987 (with all
  of this; the plan alone 379 for 469 over 16 of them), at the same pace.
  `EVOVIEW_AI_PLAN=0`: as before.
- **All of the game's steering term** for the game's cars. Only 0.6 of it was
  used, and less and less over 108 km/h, because fast cars turned in early with
  all of it. That was the port: the curve a car on the line would steer along
  ended short, at 0.666 of its way. AC1 cars, whose slip angles are a guess, keep
  it as it was (the Abarth 595s spun). `EVOVIEW_AI_SS_LINE=0`: the short curve.
- The gas still lifts for a front that slides wide: without it 8 of 154 drives go
  wrong, with it one (an F40 LM slides 32 degrees once and drives on).
- **The start.** They held 850 rpm on the grid and let the auto-clutch bite. They
  hold two thirds of the limiter from the first red light, let the clutch out by
  hand so that it slips at the engine's best torque, and hold the wheelspin with
  gas and clutch. Beside recordings of the game's AI at Imola the revs are those
  while it slips (E30 4600 for 4593, S2000 4860 for 4880). 0-100 km/h: Aventador
  4.5 s (was 6.5, the game 4.0), 488 GTB 4.5 (5.5; 4.2), E30 6.8 (7.5; 6.7),
  S2000 6.5 (6.8; 6.5), TS040 5.0 (6.5; 3.3). `EVOVIEW_AI_LAUNCH=0`: as before.
- ⚠ Ours: where the bodies overlap as a car goes past (from both speeds as they
  are now), how fast a car moves over for another (2.5 m/s), and that the revs of the
  start are those of the torque curve's first peak - it fits all six cars
  recorded with a clutch of their own.

### AC1 tracks keep AC1's contrast

`src/ac1/material.rs`, `src/ac1/csp.rs`, `src/ac1/track.rs`, `src/track.wgsl`,
`src/track.rs`. Every AC1 layout here beside AC1's own picture of it.

- AC1 puts texture x light on the screen nearly as it is stored. We decode the
  texture to light and send it through the game's steep tone curve: half as
  bright a surface came out at a third of the tone instead of over half. Roads,
  hedges, banks and walls were nearly black, asphalt all grain. A texel's light
  now goes by AC1's tone (track.wgsl, 12th bit of extra.w), its colour as before.
  This was so for ksTree by its texture's mean; it is all materials now, texel
  by texel.
- ksDiffuse is a material's share of the sun and ksAmbient its share of the
  sky. One number stood for both: tree cards of 0.25 and 0.75 were black
  silhouettes from their shaded side (autodromo_magione, courtland_al33).
- Every track stands at one exposure: those with low numbers all over (Ebisu
  0.13, Montreal 0.2; Kunos 0.3 to 0.4) were that much darker. AC1's automatic
  exposure makes up for it.
- A material whose number is far above its neighbours' (Alabama's road and
  grass, 0.64) is no longer cut off at a white of 1.
- A track's CSP config sets ksAmbient, ksDiffuse and the like for whole
  materials: read, as it is by day (Glen Sheil's woods, Irohazaka's trees,
  Melbourne's grass and roads, the drag strip). A rule for rain gives its
  value for "off". ⚠ Not a season's, and not where it brings another shader
  (Miami's asphalt) or names meshes.
- ⚠ The tone curve as a power of 1.4 to 1.5, off a picture's light at 14:00.

### You can rev on the grid

`src/race.rs`, `src/rigcar.rs`, `src/trackdrive.rs`.

- Until the lights go out the clutch is open and the gas goes to the engine. It
  was cut off, so every start was from idle.

### Cars no longer start over a hole

`src/ac1/trackdata.rs`.

Courtland AL-33 drew its ground as sky: the hot lap's start place has the back
wheels over a gap in the track's ground, the car fell through, and from below
the ground is not drawn. A car starts on the first of the hot lap's, the grid's
and the pits' places with ground under all four wheels. None of 72 other
layouts starts elsewhere than before.

### The same run draws the same picture

`src/rain.rs`, `src/post.rs`, `src/bench.rs`, `src/traffic.rs`.

With `EVOVIEW_FIXED_DT` a race in the rain went another way in one run of three,
with a car elsewhere and more or less spray in the same frame.

- The tyres took water off the road's cells while the cars were stepped on
  several threads, so a car read a cell wetter or drier by who came first. It
  comes off between two frames now.
- The dry line's map was uploaded ten times a second of real time, now of the
  simulated one.
- The exposure eased by the drawing's own time and took its reading when the
  driver delivered it. With a fixed step it goes by that step and waits for the
  reading (not on a held frame, `EVOVIEW_BENCH_HOLD`, whose GPU times stay as
  they were). `EVOVIEW_EXACT=0`: no waiting.
- Free roam's traffic takes seed 1.
- Spa, rain, ten opponents, frame 1200: five runs of five now show the cars and
  the spray alike (0.08 of 255 apart on the mean, was 5.4 between two of the old
  runs). ⚠ Not bit for bit: one pixel in seven is a level or two off, a few at
  bright edges more; where that comes from is not found.

### AC1 trees stand as light as AC1 draws them

`src/ac1/material.rs`, `src/ac1/track.rs`.

Tree walls were nearly black: at ek_tsuchisaka a tone of 9 beside a road of
136, where AC1's own picture of it has 18 to 23 beside 110.

- AC1's ksTree is texture x (ambient x ksAmbient + sun x ksDiffuse x N.L), no
  shadow, and that number goes to the screen by a gamma of 1.2. Ours turned the
  texture and the ks numbers into light and put them through the game's tone
  curve, which is steep in the dark. The material's light is now what gives AC1's
  tone beside the road, by its texture's own mean brightness.
- Trees beside the road's tone (ek_tsuchisaka 0.07, now 0.21; AC1 0.16 to 0.21).
  Kunos' tracks come closer to theirs too: Monza's crowns 48, now 70 (AC1's
  picture 88), Spa's 26, now 46 (52), Brands Hatch's 18, now 40.
- ⚠ The tone curve as a power of 1.5 and the road's texture as 0.45, read off a
  picture at 14:00. ksGrass is as it was.

### Hill roads are timed from start to finish, and races there end

`src/laps.rs`, `src/race.rs`, `src/ac1/trackdata.rs`, `src/ac1/makeline.rs`.

A road that is no lap (a touge, a hill climb, a drag strip) had a lap clock that
never came round and a race that never ended.

- The clock runs from the track's own AC_AB_START gate to AC_AB_FINISH (a drag
  strip: AC_OPEN_FINISH), three sectors on the way, once; back at the start it
  runs again. A layout that borrows its line borrows that layout's gates. With no
  gates: from 100 m up the line to 60 m before its end. Stood just past the
  start, the clock waits for the car to move.
- The best runs are kept per car, track and layout like laps, with the live
  delta. The panel says Run, Not started, Finished.
- A race runs from the lights to the finish gate: the order is by time, the
  board shows the gaps in seconds and stays up as Result when you are in. The
  opponents that are in go to pit places (the road's end would fill up). It is
  over when all are in, or two minutes after the winner.
- The grid stands behind the start gate, as far as there is road.
- ⚠ A race's time counts from the lights, so it is some seconds slower than a
  run from a rolling start; both are kept in one list.

### AC1 tracks: roads no longer black, no veil on the trees

`src/ac1/material.rs`, `src/ac1/track.rs`, `src/ac1/trackdata.rs`. Found by
loading every installed track once (80).

- ksMultilayer's fourth layer counts where the mask's alpha is full: the roads
  of Montreal, Monaco and Ebisu had half their light in AC1's gamma, a fifth
  here. ⚠ An alpha painted in patches is still left out.
- ksTree and ksGrass have no glint of the sun. Their normals point up, so toward
  the sun a wall of trees was all grazing glare: a beige veil (Brands Hatch,
  Spa, Deals Gap, the touge roads).
- A model a track lists but does not have (marshals, a snow set) no longer keeps
  the track from loading: fn_nurburgring, glensheil.

### Finding what a slow frame waited for

`src/bench.rs`, new `src/stallwatch.rs`, `tools/stall_names.py`, `src/main.rs`.

- EVOVIEW_BENCH_HITCH's lines say how long the render thread ran at all, the
  page faults, how busy the machine was, the time of day and what the frame
  took in (plants, terrain, shadow slices).
- EVOVIEW_STALL_STACK=<ms> (`--features stalls`): every thread's stack while a frame hangs;
  tools/stall_names.py names the functions.
- EVOVIEW_DRIVE_LINE=<track>/<layout> follows another track's line: the
  Nordschleife on the free roam map.

### Woods and traffic cost less

`src/cull.rs`, new `src/shadowpatch.rs`, `src/carcull.rs`, `src/render.rs`.

- The plants' cells are tested once for a species and view, not again for
  each of its LODs: in a wood 9 ms of culling a frame, now 4 to 6 (main
  view, mirrors and probe; 3.7 without plants).
- With traffic or opponents about, the near shadow map's cached scenery was
  copied whole every frame (150 MB). Now only the squares where cars stood
  are put back: 0.54 ms in a wood, now 0.23. EVOVIEW_SHADOW_PATCH=0: the copy.
- ⚠ The GPU times printed for a pass can hold the wait for the next command
  buffer when the processor is the slower one ("shadow near" 4 to 7 ms in a
  wood). EVOVIEW_PAR_ENC=0 gives the passes' own times.

### Cars reflect the lit road

`src/track.rs`.

- The car's reflection probe saw the ground under it in the car's own shadow
  (the car itself is not in it), so whatever faces the road mirrored the
  shade. The game's cube shows that ground lit. Imola's pit frame, the M4's
  carbon bumper: 0.53 of the game's light, now 0.85.

### Tracks load faster, in less memory

`src/load.rs`, `src/pkg.rs`, `src/asset.rs`, `src/render.rs`, `src/track.rs`,
`src/planting.rs`, `src/replayscene.rs`.

- From a cold file cache (SATA SSD): the free roam map 101 s, now 56; the
  Nuerburgring 37, now 29; Imola 18, now 15. Peak memory 16.8 GB, now 13.2;
  10.8, now 8.2; 5.7, now 4.7. The loaded meshes, textures, materials, collision and
  walls are the same byte for byte (EVOVIEW_LOAD_HASH=1 prints their hashes).
- Every thread reads the archive through a handle of its own: Windows does
  the reads of one handle one after the other, so eight threads were one.
- Files are read in the order they lie on the disk, neighbours in one piece.
- Read no more: the collision's meshes a second time (they are taken from
  what is drawn), the coarser LODs of a mesh drawn once, and the padding of
  small mip levels (each fills a 64 KB page). 16 GB for the free roam map,
  now 9.
- The collision and the driving ground are built while the textures are
  read, the track's pipelines while its textures go up, the first plants
  while the scene is made (the first frame waited for them, up to 8 s).
- A track's textures and vertex data are freed one by one as the graphics
  card has them, not all at the end.


### The Eifel loads faster

`src/load.rs`.

- From a cold disk: 87 s. The woods had made it 191 (every plant looked for
  among a million placements, one by one).
- A track's scene files are read from the disk once, not up to ten times.

### T-180s round the Nordschleife

`src/aislide.rs`, `src/aidrv.rs`, `src/ac1/ai.rs`.

11 of the 14 drive 200 s of the Nordschleife without leaving the road, at 204
km/h; 12 of 14 left it in the slow, bumpy corners of its first 90 s, and three
of those never got going again. The Augury and the GRX go off once and carry on.

- ⚠ Ours: on a road narrower than 9.5 m they plan on up to a sixth less (all of
  it at 8.5; the Nordschleife is 8.1). Monza (9.9) and Imola (10.3) as before.
- The Talon plans on less, and no more than 220 km/h: Monza and Imola without
  going off, slower at Imola (162 km/h, was 192). At Spa and on the Nordschleife
  it still goes round.
- On their own stunt track (Nordic) evoview's simpler driver takes over: the
  road is steeper than 0.5 there. Both still leave it at its loops.

### Opponents and laps on AC1 tracks that ship no racing line

`src/ac1/makeline.rs` (new), `src/ac1/trackdata.rs`, `src/race.rs`,
`src/trackdrive.rs`, `src/aidrv.rs`.

43 AC1 layouts here have no `ai/fast_lane.ai`: no opponents, no laps by
the line. 23 of them have a line now, made as the track loads (0.1 to 0.4 s) and
kept in memory; the AC1 folder is only read.

- The free roam, stage and mixed layouts of the touge packs (22) take the line
  of another layout of the track: only when all of it lies on this layout's
  road, the way the start faces (parked across the road: the way with more road
  ahead).
- Autodromo Magione's is made from the road's surface: filled from the start
  line in 1 m cells, the way round that keeps clear of the edges, then the least
  bent line within them (1.4 m from the edge). Refused unless it is one road
  through all timing gates: under 5 % of it leading elsewhere, no crest sharper
  than 100 m.
- Without a line still: Aurora Cryopticon (junctions), Tamworth, Brooklyn Park,
  drift, fd_texas2020, EndlessFloor, Minecraft World, No Hesi 415, Shuto Revival,
  Courtland AL-33 (every car flew off its crests), and glensheil's main layout
  (its road is in a model that is missing). `EVOVIEW_AC1_MAKE_LINE=0`: none.
- The game's AI drives on AC1 tracks. It had nothing to read there (the line's
  radius, camber, grade, grip, room to the edges) and evoview's simpler driver
  took its place, unsaid. Alone on the road it is 4 to 30 % faster than that
  one, and as safe: of 92 drives of 4 minutes on 46 layouts 9 left the road, on
  Ahvenisto, Ebisu, the T-180 track, Trento-Bondone and Deals Gap (there the
  M4 GT3, which the simpler driver keeps on it). ⚠ It follows the line moved off the
  grass. `EVOVIEW_AC1_LINE_AI=0`: as before.
- A track with a model file missing loads without it, as in the game (two
  Nurburgrings, glensheil, Melbourne 2025 had no ground at all).
- A road that is no lap (a hill climb): the field starts in two columns up from
  its beginning and stops at its end. It was placed at the far end, "behind" the
  start, and drove into the barrier there. Such a line is cut at the barriers
  across the road's two ends.
- A wall mesh that runs up a hill keeps to its own height all along. Its highest
  point counted for its whole length: a grass skirt under the road stopped every
  car at one hairpin of Akagi.

### Rain spray without hard edges

`src/fx.wgsl`.

Flat grey blobs with a sharp outline lay on the dark road beside a car in rain.
A spray card's texels under 0.004 of opacity were skipped to save time, and a
slow car's cards are 0.011 at their thickest: each one ended where a third of it
was still to come. Skipped is now what is under a twentieth of the card's own
opacity. Neither the quarter-resolution pass (both have the edge) nor the
flipbook was at fault. Particle pass at 3440x1440 in rain, chase camera: 0.02 to
0.04 ms more.

### Opponents brake for what the car can do

`src/aidrv.rs`, `src/ac1/ai.rs`, `src/ac1/sweep.rs`, `src/rigcar.rs`.

77 stock cars, 90 s each at Monza and Imola: drives that leave the road, spin
or stop went from 21 of 154 to none. The SF-25 averages 193 km/h at Imola where it
managed 116. Of 267 AC1 cars at Monza, 11 went wrong and 3 do.

- The game's limit on the AI's brake pedal by how far the tyres slip
  (FUN_1424d06a0), its own ABS: to 0.15 in a car with ABS on, to 0.09 and less
  in a corner without. `EVOVIEW_AI_SLIP_BRAKE=0`: as before.
- ⚠ Ours: the AI plans on no more grip than the car holds on evoview's pad,
  measured as it loads, as for AC1's cars. The SF-25's own figures brake at 6 to
  8 g, the G 63's corner at 1.09 where it holds 0.9. `EVOVIEW_AI_MEASURE=0`:
  the game's figures alone. A few cars lose 2 to 6 % (M3 CSL, 992 GT3 RS).
- The steady-state steering term read the bend ahead where the game reads the
  one at the car, which is put right. ⚠ And only 0.6 of it is used, fading out
  from 108 to 216 km/h: the game has it follow a plan that starts at the car,
  and on the racing line it turned fast cars in early, the F2004 over Monza's
  kerb and on its roof. `EVOVIEW_AI_SS_FF=1`: all of it, `=0`: none.
- ⚠ Ours: the AI lifts, 15 % of the gas for each degree it steers past the
  front tyres' peak. The 935 and the 991 GT2 RS Clubsport pushed wide out of
  Monza's first chicane, flat out into the barrier. `EVOVIEW_AI_LIFT=0`: not.

### T-180s stay on the road above 320 km/h

`src/ac1/cardata.rs`, `src/aislide.rs`.

- They ran on an F1 slick's carcass, 80 kN/m at 10 psi, which is flat at 9 kN a
  wheel. Their script presses them down with 2 t at 340 km/h: the wheels sank
  through the road, half a metre at 400, and in a corner the car was thrown
  off it, the player's as the AI's.
  They have their own data's rate now (270 kN/m); at 400 km/h the tyre gives
  4 cm and the suspension 7 of its 10.
- The AI drives them up to 310 km/h, 290 before.

### Rain has the game's light: a grey deck overhead, a cockpit one can read

`src/post.rs`, `src/sky.rs`, `src/grade.rs`, `src/skyamb.rs`, `src/track.wgsl`.

- The exposure follows the weather's gloominess: the preset's own curve, the
  larger of it and the sun's (client exe 141cb9f20), 0.8 EV up in the rain.
- natural1 names no contrast, gamma or shadow curve by gloominess; the three
  that lay beside it are gone from the grade. They darkened the rain's shade.
- A closed cloud deck is lit as the game's cloud pass lights it, with the
  constants of a captured frame. It hung at a sixth of the light the ground was
  given: the cars and their cabins, lit by the sky one sees, went black under
  it. The ground's sky light comes from the same deck now.
- ⚠ The deck is grey here; by the captured constants, a clear day's, it would be
  blue low down. Its thickness is the mean of the game's weather map.

### The T-180s race: 13 of the 14 lap Monza and Imola without leaving the road

`src/aislide.rs`, `src/aidrv.rs`, `src/ac1/ai.rs`.

- The AI took their speed along the nose, which cornering 30 degrees sideways
  is an eighth short, looked 300 m ahead for a corner to brake for, and planned
  on downforce that grows with the speed's square: 6.8 g at 300 km/h, where
  they hold 5.
- It drives them by what they do on a pad: the wheel asks for a sideways g on
  the path, as much as the line's bend and the way back to it need, the nose is
  damped and kept within 28 degrees, and throttle and brakes get what the
  corner leaves.
- ⚠ No faster than 290 km/h: past 320 the push to the ground is more than some
  cars' springs carry, and they are thrown off the road.
- On the Nordschleife most spin once to three times in two minutes, over its
  bumps.
- The Talon goes round by itself with the wheel on. It drives carefully and
  still spins once a lap in Monza's last corner.
- Only cars whose script steers their wheels; every other car drives as before,
  to the last digit.

### Rain spray by the game's own numbers

`src/fxdata.rs`, `src/particles.rs`. `EVOVIEW_SPRAY_DATA=0`: as before,
`=all`: smoke and dust too.

- A card's end size is in metres in the game's particle shader; evoview took
  it as a multiple of the first, so the long spray behind a car grew to 60 to
  240 m where the file says 15 to 24. That is the veil over the road.
- The strength of the spray is the game's: none at 30 km/h, full at 160, times
  the wetness; the emitters' curves for size, life and speed follow it.
- Emitters let go fewer particles with distance and for other cars, cards near
  the camera shrink, and the spray takes half the car's speed along.
- ⚠ The car's speed stands in for the tyre's.

### Rain spray at a third of the cost

`src/fxgpu.rs`, `src/fxquarter.wgsl`, `src/particles.rs`.

- Cards of 8 m and more (the cars' long spray, dust) are drawn at a quarter of
  the resolution, each texel against one depth instead of four, and put back
  with the edges of the car kept: 2.7 to 1.1 ms in the chase view at 3440 x
  1440 with four cars about, 2.3 to 1.0 in the cockpit. The picture is the
  same to the eye. `EVOVIEW_PARTICLES_QUARTER=0`: as before.
- Sorting the particles costs the processor 1.4 ms where it was 3.5.

### A Graphics page in the Esc menu

`src/gfxset.rs`, `src/pause.rs`.

- Render scale, scenery detail, frame rate, sharpening, motion blur and
  brightness, by keyboard, pad, the wheel's pit buttons or the mouse. A change
  shows at once; only the cars' texture sharpness at a new render scale waits
  for a restart, and the row says so.
- Kept in `%APPDATA%\evoview\graphics.cfg`. An `EVOVIEW_*` variable given at
  launch wins over it and is not saved. `--bench`, `--drive-test` and shots
  take nothing from the file (`EVOVIEW_GFX_SAVED=1`: they do).
- New: `EVOVIEW_BRIGHTNESS` (0.5 to 1.5, a gamma on the finished picture) and
  `EVOVIEW_FPS_CAP`. A cap holds each frame for a whole number of refreshes:
  60 on a 165 Hz screen is 55 frames a second, evenly.
- The wheel's pit buttons work the whole Esc menu.

### Road edges on the free roam map

`src/load.rs`, `src/render.rs`, `src/track.wgsl`.

- 77 materials read a mesh's third or fourth UV set, most of them the free
  roam map's roads. evoview gave them the second or first: every road there
  had a ragged black strip along its edge, and the worn layers of the
  asphalt were stretched. Now each reads its own; the verge crumbles into
  the grass.
- The two sets travel in the bone indices of meshes that have no bones, and
  only where a material reads them (+0.18 GB of video memory on that map).


### Hills shade the valleys

New `src/hills.rs`; `src/track.rs`, `src/track.wgsl`, `src/shader.wgsl`,
`src/render.rs`, `src/terrain.rs`.

- On the free roam map a low sun goes behind the hills: a valley floor lies
  in their shade while the ridge is still lit. Not through the shadow maps
  (the near one ends 800 m towards the sun): a thread works out, for every
  32 m of the 8 km round the camera, the height from which the sun is clear,
  and a pixel compares its own height with it. Ground, woods, houses and
  cars alike.
- ⚠ The cars take one value each frame, the driven car's, for all of them.
  EVOVIEW_HILLS=0 leaves it out.


### Car paint: one reflection, not two

`src/shader.wgsl`.

- Under a clear coat the base layer's own reflection goes, all of it from a
  coat of 0.5 up, as in the game's paint shader: the coat has taken its
  place. evoview added both, which put a film of sky blue on every colour.
- Imola's pit frame, share of the game's light (red, green, blue): red paint
  1.05 1.63 1.62, now 1.05 1.20 1.17; blue paint 2.08 1.27 1.12, now 0.93
  1.06 1.06.


### Woods, scrub and tall grass on the free roam map

New `src/planting.rs`; `src/cull.rs`, `src/track.rs`, `src/track.wgsl`,
`src/terrain.rs`, `src/terrainsplat.rs`, `src/load.rs`, `src/render.rs`.

- The terrain file lists what grows on each ground (150 layers in use: aspen,
  spruce, maple, beech, shrubs, fallen logs, ferns, corn, grasses). They are
  sown as the game sows them (FUN_140c7e2f0): its tiles, random numbers,
  noise, density curve, slopes and cleared strips, so a tree stands where the
  game's does. About 460,000 plants round the camera, kept up by a thread.
- They join the culler's rows of meshes the map already has (no new textures
  for the woods). Cells behind a hill are skipped; trees are drawn in rings,
  nearest first; the ground after them.
- Cost in the Ahr valley: 1.0 ms at 1280x720 (one held frame, with and
  without), 6.92 GB of video memory. All tracks: the cutouts' depth pass
  reads one alpha instead of the whole material.
- ⚠ Ours, for the cost: levels of detail at 0.3 of the scenery's distances,
  trees under 4 px and undergrowth under 12 px of radius left out, grass at
  the game's Medium density, undergrowth without shadows. Not there: the
  plants' tint noise, colliders, swarms of insects.
- The thread that sows them gives way to all others and frees the old stands
  itself, so that new ground does not cost a frame.
- ⚠ Inside a wood they cost more: 1.6 to 2.6 ms, half of it in the shadow map.
- EVOVIEW_PLANTS=0 leaves them out (=2: trees only).


### Banners, guard rails and signs that were black by day

`src/load.rs`, `src/track.rs`, `src/track.wgsl`, `src/material.rs`,
`src/terrain.rs`, `src/rain.rs`, `src/vram.rs`.

- Texture format 35 is BC5, the x and y of a normal; it was read as BC7, so
  86 normal maps held noise. Monza's pit wall banners looked at the ground
  and got no daylight (the lamps lit them at night), Sebring's guard rails
  were black, Oulton Park's signs, huts and windows speckled.
- Normal maps with their own scale and UV set (CustomNormalUV) use them.


### Electric cars do not stall

`src/rigcar.rs`.

- The Alpine A290's motor was held to the rule of an engine without a minimum:
  dead once it touched 0 rpm, so the car crept away from the line at 10 km/h,
  or not at all uphill. Monza's first 40 s: 104 km/h on average.

### Opponents in AC1 cars brake for the corner in time

`src/ac1/ai.rs`.

- The AI plans on 0.72 of the car's straight-line stop, 0.9 before: it brakes
  into the corner, where a light front has less. The small Lotuses, the M3 E30
  and the F1 GTR no longer run wide of Monza's first chicane; 260 of the 267
  cars without a script drive its first 70 seconds without leaving the road.

### Opponents with quick steering stay on the road

`src/aidrv.rs`, `docs/AI_PARITY.md`.

- The AI's steering keeps its front tyres within 1.05 of their peak slip.
  evoview had the September build's correction for that, which overshoots the
  more the less lock a car has: under 18 degrees the wheel went from stop to
  stop and the car off at the first corner. The December game's is round the
  wheel's own angle and by the lock itself. Average speed over two minutes at
  Imola: R8 LMS GT3 60 to 155 km/h, 296 GT3 60 to 158, F2004 113 to 193,
  AC1's Huracan GT3 22 to 146.

### AC1 tyres fade with sliding speed and camber by their own data

`src/ac1/cardata.rs`, `src/sctm.rs`.

- SPEED_SENSITIVITY and CAMBER_GAIN / DCAMBER_0 / DCAMBER_1 go into EVO's
  terms of the same form, in place of the stand-in tyre's. The stock tyres'
  0.2 is what the AC1 values of the cars both games have come to.
  EVOVIEW_AC1_FADE=0: as before.

### Road lines where the game puts them

`src/track.rs`, `src/track.wgsl`.

- A material layer's UVpan, UVcropU / V and RotateUV are used, as in the
  game's Uber shaders; none was read. The free roam roads repeated one
  dashed line some fifteen times across the lanes, also where the material
  has no lines. 269 layers are moved, 362 turned, 37 cut to one picture.
- StaticRoad materials (131, all of the free roam roads) get what the Uber
  family got: Lambert sunlight, constant-colour layers, decals.
- ⚠ A third and fourth UV set (95 layers) still fall back to the second.


### Tyres as dark as the game's

`src/material.rs`.

- Tyre rubber is its colour map times Base_Basecolor (0.515 on the stock
  tyres), as the game's tyre shader has it; the factor was left out. The
  tyre's overall AO map takes its own strength field (GlobalAo_AmbientOcclusion).
- Imola's pit frame, share of the game's light: lower sidewall 1.49 and 1.46,
  now 0.95 and 1.05; upper sidewall 1.17, now 0.79: the game adds a sheen to
  the rubber there whose strength it works out while running. ⚠ Not drawn.


### Tyre marks, stains and painted signs on the tracks

New `src/decals.rs`; `src/track.rs`, `src/track.wgsl`.

- Every stock track places colour decals (30 to 700; 2,800 in all): tyre
  marks in the pit boxes and braking zones, dust, leaks, crossings. They
  were not read. Roads, walls and the terrain take them as in the game's
  shaders: a box each, mixed into the colour before any light.
- Imola's pit frame, share of the game's light: concrete in the car's shadow
  1.27, now 0.97; in the sun 1.29 (1.48 with Lambert light), now 1.12; white
  line 1.08, now 1.05; pit lane 1.03.
- ⚠ The fade towards a decal's lodOut distance is ours (the last tenth).
  EVOVIEW_DECALS=0 leaves them out.


### The free roam map has its ground

New `src/terrain.rs`; `src/track.wgsl`, `src/track.rs`, `src/terrainsplat.rs`,
`src/load.rs`, `src/trackdrive.rs`.

- Eifel's terrain heightfield is drawn: fields, forest floors, hills to the
  horizon. Its houses and trees hung in the air. As the game's terrain
  shaders do it: a vertex per texel of the splatmap's mip, holes where the
  track's own meshes are, each splat material's maps times the aerial photo
  in its near, middle and far bands; lit, shadowed and hazed like the rest.
- 230 quadrants of 2 km are 25 GB; small windows of every level scroll with
  the camera instead (a thread reads them). At the Nürburgring car park:
  6841 to 6892 MB of video memory, frame time inside the noise. In the Ahr
  valley, where the ground fills half the picture: 4.9 to 5.8 ms at 1280x720.
- A wheel on a road mesh stays on it where the heightfield stands up to 25 cm
  higher (2.8 % of Eifel's road is a centimetre or more under it; the ground
  lies 8 cm lower on average). ⚠ The game collides with both.
- ⚠ Ours: the levels' ranges, plain mixing between materials (the game
  roughens the borders), one wetness for all of them. The terrain casts no
  sun shadow, and the trees and grass the game grows on it are not there.
- No other stock track has one. EVOVIEW_TERRAIN=0 leaves it out,
  EVOVIEW_SPLAT_CHECK=1 compares it with the road meshes.


### Sunlight on roads, walls and painted lines

`src/track.rs`, `src/track.wgsl`.

- The game lights roads and every Uber material with plain Lambert (all 49 of
  their pixel shaders); evoview used the cars' roughness-normalised term,
  which took up to a third of the sun off rough surfaces and left them too
  blue. Grass, foliage and the cars keep it, as in the game.
- A splat layer with a colour and no map counts as that colour (509 stock
  layers); it was dropped and its weight went to the Base layer.
- Imola's pit frame, share of the game's light: white line 0.69, now 1.08;
  red wall in the sun 0.91, now 1.05; pit lane 0.92, now 1.06.


### AC1 cars drive as Assetto Corsa's data says: struts, limiter, stops

`src/ac1/cardata.rs`, `src/ac1/tyremap.rs`, `src/rigwish.rs`, `src/rigcar.rs`,
`src/suspkin.rs`, `src/ac1/sweep.rs`.

- Cars with strut suspension (168 of 397: most BMWs, Porsches and small road
  cars) run on the solver EVO's own strut cars run on. Without their rods
  they fell back to a simpler one, leaned on their outside front wheel and
  pushed wide: the Escort Mk1 held 0.80 g for its 1.01, the M3 E30 0.89 for
  1.03. EVOVIEW_AC1_STRUT_RODS=0: as before.
- The rev limiter cuts for as long as LIMITER_HZ says. The rate was turned
  over twice: a 50 Hz limiter cut for 165 ms in place of 18, a 200 Hz one
  for a second (the 1969 Corvette took 8.7 s to 100 km/h, now 4.4).
- Bump stops and packers are springs all the way. They turned solid at once,
  and a car that rests on them stood 2 to 3 cm high.
- A car is set down where its springs hold it, its suspension solved for
  that place, so it no longer drops or hops as it appears.
- Tyres named vintage go by their grip as the others do: EVO's vintage
  family fades far more with heat than AC1's (Escort: 42 to 37 m from
  100 km/h).
- The sweep counts a car whose script steers all four wheels as cornering
  when it goes sideways: the T-180s hold 2.2 g.

### The clouds are drawn every other frame

`src/track.rs`, `src/track.wgsl`.

- Their panorama was gone over every frame for a deck that drifts a texel or
  so a second: 0.47 ms less a frame. Its noise counts the frames it is drawn
  in, so the clouds are as smooth as before. EVOVIEW_PANO_REST=0: every frame.

### Hidden scenery is found hidden before it is shaded

`src/track.rs`, `src/cull.rs`, `src/render.rs`.

- The scenery's shader can drop pixels, for leaves and fades, so the GPU could
  not trust its depth beforehand - for walls and roads either. What never
  drops one has a pipeline without it now, nearest first: 0.15 ms.
- Trees and bushes under 25 pixels are drawn once, not once for depth and once
  for colour: 0.24 ms.

### Mirrors leave out specks a kilometre away

`src/cull.rs`.

- The rear-view camera drew 4 M triangles, more than the main view, most of
  them guard rails and houses behind the next hill. What is over 1 km off and
  could cover only a few pixels of a mirror (by its surface, not by the sphere
  round it) is left out there and in the car's reflections: 2.5 ms less at the
  same spot, no difference to see over a drive. EVOVIEW_VIEW_FAR=m sets the
  distance (the game's own mirror view distance is 200 m on Medium).

### Grass off the screen is no longer drawn

`src/track.rs`.

- The carpet holds the grass some way round the view, so it need not be sorted
  at every turn of the head; all of it went through the GPU, twice. Each frame
  now draws the runs of it in view: 1.0 ms less at 3440x1440 where the
  Nurburgring's grass is thickest.

### The clear sky is drawn when it changes

`src/track.rs`.

- Its panorama was made again every frame from the same sun: 0.29 ms of GPU.

### `--bench` can hold one frame

`src/bench.rs`, `src/pause.rs`, `src/render.rs`.

- EVOVIEW_BENCH_HOLD=N stands the world still at frame N and times that frame;
  EVOVIEW_BENCH_AB=KEY=value takes a switch in and out meanwhile and prints
  the gain pass by pass; EVOVIEW_BENCH_FRAMES=N ends a drive at a frame.
- EVOVIEW_BENCH_SPLIT tells trees from grass, depth from shading.

### The first start compiles its shaders side by side

`src/render.rs`, `src/track.rs`.

- With nothing in the graphics driver's cache (the first start, a new driver)
  the big pipelines took their turn on one thread. They are compiled at the
  same time now: Imola's first load 22.5 to 13.8 s. Later loads as before.

### The grass and the physics ask for less

`src/track.rs`, `src/envc.rs`, `src/rigcar.rs`, `src/trackdrive.rs`.

- The carpet's re-sort at every metre of travel walks the tufts' places side
  by side in memory instead of through their matrices, in memory it keeps:
  0.76 to 0.40 ms a frame on the Nurburgring, the same tufts drawn.
- The 18 switches the physics asked for most are read once a run. With the
  last change ten opponents cost 14 to 16 % less than before, bit for bit.

### The race's physics costs a tenth to a fifth less

`src/envc.rs`, `src/aidrv.rs`, `src/ode/quickstep.rs`.

- Each thread keeps the switches it has read instead of asking a shared,
  locked map a few dozen times a car a step; the AI finds its place on the
  line by the metre; the solver reads each constraint from one block. Ten
  opponents on Imola: 1.54 to 1.22 ms a step (Nurburgring 1.47 to 1.31), and
  every car's state is the same to the last bit.

### CSP's second traction control

`src/ac1/tc2.rs`, `src/rigcar.rs`.

- electronics.ini's [TRACTION_CONTROL_2] with its TC_CONTROLLERs (12 cars):
  tables that lower the goal slip and the throttle by steering, side g, gas
  and yaw. From CSP's wiki and the cars' own tables; how SCALE combines and
  YAW_RATE's unit are guesses. Those 12 cars also carry a server's aero lock
  and crawl at 35 to 50 km/h without it lifted, so it is hardly felt yet.

### Big tracks load faster

`src/load.rs`.

- A track's meshes and colliders are read and decoded side by side, and the
  work done per placement (half a million on the Nurburgring) and per wall
  triangle no longer looks up the same names again: its static meshes take
  1.1 s instead of 2.9, its collision 0.8 to 1.1 instead of 1.4. The picture
  is the same to the last bit.

### No stop as the lights go out

`src/race.rs`, `src/trackdrive.rs`, `src/aidrv.rs`, `src/main.rs`.

- Each opponent moved its racing line off the grass and walls on its first
  step: ten of them held the picture for 0.09 (Imola) to 0.22 s (Nurburgring)
  as the race began. It is done while loading, once for cars alike, and the
  drivers' track and car data are read once for the grid, not once a car.
  A race is the same to the last bit (EVOVIEW_SIM_DUMP).

### The far shadow map no longer stops the picture

`src/farmap.rs`, `src/cull.rs`, `src/render.rs`, `src/track.rs`.

- Every 250 m the Nurburgring's 330,000 trees went into the far shadow map in
  one frame: 22 ms of GPU, up to 19 ms of culling. It is now drawn into a
  second map over up to 16 frames and takes the old one's place when
  complete, a tenth of a second later. The worst frame of a 20 s drive goes
  from 37 to 25 ms; the picture differs by no more than two runs of the same
  build. 64 MB of VRAM, only on tracks that need it. EVOVIEW_FAR_SLICE=0: as
  before.

### Loading reads the package's table once

`src/pkg.rs`, `src/load.rs`.

- A drive opens the game's package some 40 times for a few files each, and
  every time read and decrypted its 64 MB table. It is kept, and read again
  only when the file has changed: 1.6 s of work to 0.3 s.
- `--bench` splits the track's load into finer phases.

### The wings of AC1 cars move where you can see them

`src/ac1/car.rs`, `src/carrig.rs`, `src/replayscene.rs`, `src/render.rs`.

- wing_animations.ini plays by the live angle of each wing, as AC1 plays it:
  the P1's rear wing rises and tips up, the Huayra's flaps lift on the brakes,
  the F1 cars' DRS flap opens (63 clips in the library). Opponents' too.
- An open DRS moves the flap of EVO's cars while driving; only the studio did.
- Six clips name parts their models do not have; CSP's THROTTLES clips and
  cars seen over the network (no wing angle is sent) stay at rest.

### Marshals' light panels stay dark

`src/track.rs`.

- The lamps of flag panels, start and pit exit lights, which the game colours
  by the flag of the moment, are left out: their placeholder magenta lit the
  verges of eleven tracks at night. ⚠ No flag is ever out in evoview.


### Dusk's far hills no brighter than the sky

`src/track.wgsl`.

- Haze takes the sky's colour in the ray's own direction, no longer from 2
  degrees higher and a little brighter: Paul Ricard's hills glowed white in
  front of a red horizon. ⚠ How much it whitens is still by eye.


### Detail roughness and metal

`src/track.rs`, `src/track.wgsl`.

- 760 stock materials (Detail_Roughness) take part of their finished
  roughness, mostly half, back from the base map; 71 likewise their metal.
  Neither was read: Paul Ricard's white run-off mirrored the clouds like
  ice.


### Splat layers take the roughness of their maps

`src/material.rs`, `src/track.rs`.

- A layer's roughness is its map's in the game; evoview read only the
  constant beside it, which is 0 on 1,497 stock layers: plaster, concrete,
  bricks and grass shone. ⚠ The map's mean is used, not the map. Imola's pit
  frame, share of the game's light: garage floor 1.36, now 1.06; red wall
  0.85, now 0.93; pit wall 1.15, now 1.00.


### The real pit lanes at Spa, Red Bull Ring, Mount Panorama, Oulton Park

`src/pits.rs`, `src/cams.rs`.

- Pit stops come from the containers the track's scene places, the pit
  lane's before the practice starts. Spa and the Red Bull Ring had nine
  stops out on the lap, Mount Panorama ten under its ground, Oulton Park an
  unused set.
- Spa's pit zones lie 100 m under its road like its cameras: its pit lane
  was never entered. Each set is moved to the road's height.


### Night light without rainbows

`src/skyamb.rs`, `src/track.rs`, `src/track.wgsl`.

- The baked night light is limited per texel, then blended between texels,
  as in the game's own pass. evoview blended first, and near lamps each
  colour met the limit at a different height: striped walls in Spa's old
  pits and at the Red Bull Ring, a rainbow on Suzuka's garages.


### Roughness maps are the roughness

`src/track.rs`, `src/track.wgsl`, `src/main.rs`.

- A track material's constant scales its roughness map only under the
  game's Modulation flag, and by itself, not by 1.25 (195 materials were a
  quarter too rough). ⚠ AC1 tracks keep the 1.25.
- `EVOVIEW_START=pit[:n]` starts at the track's n-th pit stop.


### Screens show their picture

`src/track.rs`, `src/track.wgsl`.

- The garages' TVs, the big screens, neon signs, warning lights, ponds and
  rivers (34 materials) are the game's Particle shader: a sheet of frames in
  the package, played at its own speed, lit and giving off its colour. They
  were grey panels. The EVO logo runs over Imola's garage screens as in the
  capture. ⚠ Its cutouts (one plant) still show the sheet.


### Bright layer tints are not cut

`src/track.rs`.

- A splat layer's tint was cut at 2.5; 190 stock materials (houses, garages,
  pavements, walls) go to 41, over dark tiles. The game clamps the finished
  colour only. Imola's garage floor had 0.40 of the game's light, now 1.36.


### Lamps, signs and windows of the tracks light up

`src/track.rs`, `src/track.wgsl`.

- A track material's glow is the game's: its emissive map or colour (or its
  base colour where the map masks it), times its intensity, in the scene's
  own light by day and night. Most are 0.01 to 0.05: nothing by day, a lit
  window under the night's exposure. It was one strength by eye without the
  maps, dimmed at night: Imola's pit lights were dark. ⚠ The splat layers'
  own emission (15 materials) is not read.


### Metal and coloured props on the tracks

`src/track.rs`, `src/track.wgsl`.

- The tracks' shaders have metalness, a constant or a map, on some 880 stock
  materials: rails, posts, fences, roofs, tools. It was not read at all, and
  metal was painted in its reflection's colour. ⚠ A layer's own metalness map
  is read as its constant; what metal mirrors below the horizon is a grey
  ground.
- Props that come in several colours (Pigment: carts, crew overalls, seats,
  trucks) take one of their eight, through their mask. ⚠ Which one is ours:
  the game goes by an object number we do not have. Imola's pit frame, share
  of the game's light: cart 4.36, now 1.10; stands 1.71, now 1.43; the red
  wall's shade 1.23, now 0.91.


### AC1 wheels on EVO's carcass

`src/ac1/cardata.rs`, `src/tyretherm.rs`.

- An AC1 car's tyres take the EVO family's radial rate, damping and spin
  inertia (by width x radius^2), as Kunos' own cars did between the games
  (MX-5 0.66 -> 1.70 kg m2, F2004 1.24 -> 3.28) and as the converter does:
  they locked and spun too readily. EVOVIEW_AC1_CARCASS=1: AC1's own.
- The graining / blistering window, the softness and the reference load go
  with the car's own temperature curve (they were the stand-in tyre's).
- 218 of 281 converted cars launch, stop and corner within a few per cent of
  the same car read from AC1's files.

### AC1 cars weigh what they weigh where they weigh it

`src/rigcar.rs`, `src/ac1/cardata.rs`.

- The body of an AC1 car turns as easily as its data says: it had the wheels'
  weight in it a second time, a fifth too lazy on a middling car. The fuel is
  a body of its own at [FUELTANK] POSITION, as in both games, and moves the
  balance as it burns.
- TOE_OUT is on the wheels (four cars in ten have a tenth of a degree or
  more); a live axle's wheels stand square on it, whatever STATIC_CAMBER says.

### AC1 cars leave the line

`src/ac1/cardata.rs`.

- The automatic clutch of an AC1 car whose window lies under its idle bites
  above it, as converted. AC1's engine cannot stall; the game's was dragged to
  400 rpm and the car crawled for seconds (KTM X-Bow GTX: 100 km/h in 4.3 s,
  was 7.0).

### Opponents know their AC1 cars

`src/ac1/ai.rs`, `src/ac1/sweep.rs`, `src/aidrv.rs`.

- The game's AI driver plans with what an AC1 car really holds: it is driven on
  a pad as it loads, for its cornering near 80 and 160 km/h and its braking.
  Every AC1 car was one of 1.2 g to it: an F1 car crept, an Escort slid off
  bend after bend. In 100 s round Monza the Escort gets 3.6 km far instead of
  2.7, a 250F 3.5 for 2.6, the SF70H 5.6 for 5.0. EVOVIEW_AC1_AI=0: as before.

### Wings and anti-roll bars of AC1 cars in the garage

`src/ac1/aero.rs`, `src/ac1/cardata.rs`, `src/pits.rs`.

- The garage menu turns the front and the rear wing of an AC1 car (197 cars
  have one in their setup.ini) and sets its anti-roll bars, in the car's own
  range and steps.

### AC1 aids and rear-wheel steering

`src/ac1/cardata.rs`, `src/ac1/hybrid.rs`.

- 34 cars with [ABS_V2] had no ABS at all; it is AC1's newer section for the
  same thing. An S2000 stops from 100 km/h in 36.6 m, was 45.9.
- The electronic differential lock brakes a spinning driven wheel (135 cars),
  the brake balance follows its controller (54), the brakes steer (19) and the
  rear wheels too (19 cars: a 991's rear slides 1.2 degrees less in a turn).
- The driver's ABS and TC levels are the car's own table (CURVE), starting at
  its own limit.

### Third springs for AC1 cars

`src/ac1/cardata.rs`, `src/rigcar.rs`, `src/carphys.rs`.

- The 16 AC1 cars with [HEAVE_FRONT] / [HEAVE_REAR] (F1, LMP1, Indycars) have
  those springs: under their downforce they sank onto the stops and lost the
  floor's grip.
- A setup's wing angle past 45 degrees is taken (a converted GT3 RS lost its
  rear wing's downforce); a monster truck stands at its own height.

### AC1 live axles

`src/ac1/cardata.rs`, `src/rigcar.rs`.

- The ten AC1 cars with a rigid rear axle (AE86s, Escort, GTA, 250 GTO, 250F..)
  run it as EVO's: one body on its own rods, springs inboard of the wheels,
  leaf springs, and the drive's torque that lifts one wheel. They ran as two
  independent wheels, each with the whole axle's weight. They hold 5 to 30 %
  more in a turn, and pull to one side off the line, as converted.

### AC1 cars have their wings, active ones too

`src/ac1/aero.rs`, `src/lapsim.rs`.

- An AC1 car's wings and fins act where they sit, at their own height over the
  road and in the air as it meets them, like an EVO car's; they were three
  numbers read once at rest. 164 cars have ground effect, 116 lose downforce
  in a slide, 367 lose it with damage, 75 have fins.
- Active aero moves: 87 cars turn wings by speed, brake, throttle, steering or
  sideways g ([DYNAMIC_CONTROLLER_n]: the P1's rear wing rises and tips up as
  an air brake). The DRS key works on the 9 AC1 cars with drs.ini, and shuts
  on the brakes or past LIMIT_G.
- Opponents in AC1 cars have all of it.
- Cars whose aero.ini cannot be driven as it ships (gains of 750, for a script
  of their server to set) keep the still figures. EVOVIEW_AC1_WINGS=0: all do.
- `--ac1-sweep` gives downforce, drag and aero balance at 200 km/h;
  `--ac1-file "*" <file>...` prints a data file of every AC1 car.

### Pit garages and tunnels have their own light

`src/boxprobe.rs` (new), `src/track.rs`, `src/track.wgsl`, `src/sky.rs`,
`src/load.rs`, `src/trackdrive.rs`.

- The tracks' local reflection probes: a box and a cubemap of what is in it,
  shipped with every track (reflection_captures; Imola's 15 garages share
  one). Inside, the cubemap is a surface's ambient light and its reflection,
  by the game's shader: garages are lit by their lamps, not blue from the
  sky. Imola's pit frame, share of the game's light: garage wall 2.10, now
  0.95. ⚠ Their colour at dusk and at night is read off the curve's four
  channels; both captures are of midday. EVOVIEW_BOX_PROBES=0: without.
- Spa's light data (irradiance volumes, probes, lamps) lies 100 m below its
  road: the whole track took the volumes' top layer, shade lit like open
  ground. It is levelled to the racing line.


### Buildings: baked shadows in place, light panels only where they are

`src/track.rs`, `src/track.wgsl`.

- 155 buildings and garages of the tracks bake their AO on the second UV set
  (Base_CustomPbrUV); it was read with the first, another part's shadows.
- A Base layer's emission shows where the Base layer does. Imola's garage
  floors and ceilings glowed as a whole, a pale film over them: ceiling 3.07
  times the game's light, now 0.79. ⚠ The floor is too dark now (0.40, from
  3.14).


### AC1 cars: tail lamps, indicators, reversing lamps

`src/ac1/csplamps.rs` (new), `src/ac1/car.rs`, `src/lights.rs`,
`src/shader.wgsl`, `src/render.rs`, `src/fxstate.rs`.

- A brake lamp's OFF_COLOR, what it shows with the lamps on and the pedal
  up, was not read: the MX-5's tail lamps never lit, nor those of up to 227
  of the 389 cars here.
- The lamps of a car's CSP config ([EMISSIVE_LIGHT / HIGHBEAM / BRAKE /
  TURNSIGNAL_LEFT / _RIGHT / REVERSE_n]) light too. Of 348 cars with brake
  lamps 234 had one that lit, now 339; 129 have indicators, 132 reversing
  lamps. ⚠ Not read: [CustomEmissive] masks, `{ .. }` filters, blink patterns.
- Indicators and hazards (Ctrl+F10) blink while driving, on every car: the
  switch never reached the driven car.
- `--ac1-lamps [part of a name]` lists what each car's lamps light.


### Lamps glow as in the game, without the haze

`src/post.rs`, `src/post.wgsl`.

- The bloom ("veil") is the game's own chain, read from its shaders and the
  constants of two frame captures: strength = the setting's curve to the 4th
  power (0.015 by day, 0.012 at night), its threshold against the light
  before the exposure, bright pixels held back in the first step, its tent on
  the way up, and the setting Soft, the game's default. Ours was five times
  that strong, by eye, and at night began at a fiftieth of white: lit
  buttons, lamps and screens lay in a fog. EVOVIEW_VEIL_CURVE=natural or
  cinematic: the game's other two.


### AC1 tyres: their own grip by temperature

`src/ac1/cardata.rs`.

- PERFORMANCE_CURVE of the car's compound in place of the stand-in tyre's:
  a locked slick cooks, a street tyre does not mind the cold.

### AC1 tyres: one family rule with the converter

`src/ac1/tyremap.rs`, `src/ac1/cardata.rs`, `src/ac1/sweep.rs`.

- The EVO family an AC1 car takes its tyres' heat, wear and sliding fade from
  is the car converter's choice: one for both axles, by the friction they hold
  at the car's weight. Very grippy cars were on the 2025 F1 compound.
- The fall past the peak counts EVO's own fade with sliding speed, instead of
  adding to it: a locked slick held 0.64 of its peak where AC1 says 0.9.
- 204 of 281 converted cars now launch, stop and corner within a few per cent
  of the same car read from AC1's files.

### Sunsets are orange

`src/track.wgsl`, `src/skyamb.rs`, `src/sky.rs`, `src/track.rs`.

- The game's air has its density by the height over a flat ground, not a
  round one: along the horizon the light comes through more haze. By the true
  height, green and blue beside a low sun were up to 1.5 times too strong and
  the sunset pale. Against the game's sums at the sun's +10, +5, +2, 0 and
  -4 degrees (100 points of the sky as drawn): 1.04 1.02 0.98, nine in ten
  within 14 %.
- Clouds take the sun at their own height and glow red after it has set on
  the ground. ⚠ The game's surfaces do so; its cloud shader was not found.
- The sun leaves the ground as its disc sets, not by a fade from +2 to -1
  degrees; sunlight from under the horizon no longer reddens banked roads.


### Car lamps shine as strongly as the game's

`src/lights.rs`, `src/fxdata.rs`, `src/render.rs`.

- A lamp or LED on a track is the game's own sum now: mask x colour x
  intensity x its multiplier over the sun's zenith angle, 1 by day, 0.2
  (lamps) and 0.3 (LEDs) at night. The curve was read upside down (over the
  sun's height), and a guess stood in for it: at dusk and at night the 992's
  light bar glowed at its ends only, dials were too dark to read. The
  multiplier is 1.0 in the frame data of two midday captures.


### Far trees as bright as near ones

`src/track.rs`.

- A tree's billboard shows only its cards' front (cullMode), as in the game;
  the backs, lit from the wrong side, lay among them. Imola's poplars as
  billboards had 0.70 of the light of their meshes, now 0.99.

### Cars are lit as in the game

`src/shader.wgsl`.

- On a track a car's light is the game's own car shader now: the same sun and
  shadow as the track's, not dimmed by the clear coat, with a highlight in the
  coat, AO as micro-shadow, and the sky at the game's strengths in sun and
  shade. It was an older recipe of our own. Against the Imola frame capture
  (linear, share of the game's light): red paint 0.79, now 1.09; blue 0.84,
  now 1.16; carbon 0.88, now 1.06. ⚠ Tyres are too bright beside it (1.5).

### Asphalt and concrete have their dirt, and shine as in the game

`src/track.wgsl`, `src/track.rs`.

- The road shader's Imperfections layer (dirt, oil and wear in world
  coordinates: all of the Nordschleife, Imola and the pit lanes) was missing.
- Its roughness and reflectance are the shader's own sums; they were a guess,
  and sunlit asphalt lacked half its sheen: Imola's pit lane 0.68 of the
  game's light, now 0.90. The detail map's AO counts too.

### Textures are read in their own colour space

`src/load.rs`, `src/material.rs`, `src/asset.rs`.

- A texture's file says whether it is sRGB, and the game's hardware goes by
  that. We went by what the slot is for, so some data maps were read too
  bright: the concrete of Imola's pit lane was 1.3 times the game's, now 1.00.
  AO and roughness maps of cars and props too. The format table is read off a
  frame capture (2432 textures, no exception). EVOVIEW_TEX_SRGB=slot: as
  before.

### The sky and the sun are the game's own

`src/track.wgsl`, `src/skyamb.rs`, `src/sky.rs`, `src/taa.wgsl`, `src/taa.rs`.

- The game's atmosphere, from its shaders and the constants in two frame
  captures: three times our haze (squared), its own phase function, and a
  sky that lights itself. Ours was 1.37 to 1.65 times too bright and pale
  (Imola 13:00, linear: 0.267 0.452 0.664 for the game's 0.163 0.336 0.515,
  now 0.155 0.331 0.531), and the auto exposure darkened everything for it.
- The sun on the ground is its light through that air (4.95 4.55 3.72 at
  Imola, to the third digit); it was a guess, 21 to 35 % too strong and too
  blue. Sunsets light the clouds pink from below.
- The sky's ambient comes from the same sums at every hour, not from a fit
  to two noons.
- The near ground haze no longer lies over the day's sky as well: it took
  16 % of it away.

### Comparing a frame with the game's

`src/post.rs`, `src/render.rs`, `src/camera.rs`, `src/main.rs`.

- EVOVIEW_HDR_DUMP=<file> writes the scene's light before the post chain
  (with EVOVIEW_BENCH_SHOT_FRAME), EVOVIEW_FLY_UP=x,y,z rolls the camera as a
  frame capture's, EVOVIEW_DRIVE_LINE=0 leaves the car where EVOVIEW_START
  put it.

### AC1 cars steer and grip as their own data says; leaf springs hold the axle

`src/ac1/cardata.rs`, `src/rigwish.rs`, `src/ac1/sweep.rs`.

- The front wheels of AC1 cars turn as far as their own rack makes them
  (LINEAR_STEER_ROD_RATIO). It was EVO's default for all: 1.7 times too far
  on a Miata, 1.4 on an E30.
- Each AC1 car has its own tyres' grip, load sensitivity, slip angle at the
  peak, fall past it and braking extra, in EVO's tyre model at EVO's level
  (x 0.98); it used to be the nearest EVO tyre's, one number for a family.
  Heat, wear and the curve up to the peak stay EVO's. EVOVIEW_AC1_GRIP=0: the
  family's grip as before.
- A live axle's leaf springs hold it sideways (the game's FUN_1426b8bc0,
  leafSpringLatK): cars located by them alone (converted 250 GTO, Alfa GTA,
  Maserati 250F) lost their rear axle on a straight launch.
- `--ac1-sweep <folder of .kspkg mods>` drives converted cars the same way:
  of 228, 162 are within a few per cent of the same car read from AC1's files.

### Hybrids and real turbos for AC1 cars

`src/ac1/hybrid.rs`, `src/ac1/cardata.rs`.

- AC1 hybrids have their electric motors: `ers.ini` / `kers.ini` with their
  deploy maps, front motors, heat recovery and battery, run by the game's own
  ERS step. The 919 goes from 4.5 to 2.6 s to 100 km/h, the 918 from 4.4 to
  2.9, TS040, R18, LaFerrari, P1 GTR and the F1 cars with them.
- Boost and wastegate controllers (`ctrl_turbo<n>`, `ctrl_wastegate<n>`) and
  the boost knob: a sequential pair no longer blows with both turbos all the
  time (Supra: 208 kW, as its maker says), and all ten turbos of the 488 GTB
  are read, one pair a gear.

### Every installed AC1 car driven by a test, and what it found

`src/ac1/sweep.rs`, `src/rigcar.rs`, `src/ac1/cardata.rs`.

- `--ac1-sweep [part of a name...]`: each AC1 car stands, launches, stops,
  turns and reverses on a flat pad, one line of numbers a car beside its own
  page's claims. 400 cars in under three minutes, no graphics.
- AC1 engines no longer stall at idle: the Porsche 917/30, the Toyota TS040
  and the X-Bow GTX had never left the line.
- The automatic box of AC1 cars goes down by the engine's revs as AC1's does
  (it went 1-2-1 for good in cars that spin their tyres: a drift car's 39 s
  to 100 km/h is 9 now), and not up into a gear the road is far too slow for.
- A script's torque on the wheels reaches four-wheel-drive cars: the T-180
  with shaft turbines drives.

### AC1 cars' exhaust flames

`src/ac1/flames.rs`, `src/fx.wgsl`, `src/particles.rs`.

- An AC1 car had no flame at all. Its flames.ini and flame_presets.ini burn as
  AC1 burns them: at the car's own pipes, with its own sprites, when it lets a
  backfire off - a flame as long as there was time for fuel to gather, sooner
  only a spit. CSP's flames on flat shifts, on the limiter and with anti-lag
  ([EXHAUST_FLAMES]) come too, where the car asks for them, and its colours
  for them (No Hesi's blue ones). At night the road
  behind lights up. 258 of the 399 cars here have them.
- The T-180s' exhaust smoke is as thin as their script asks: a sixth of CSP's
  default, blown 10 m behind the car. EVOVIEW_SCRIPT_SMOKE=k: k times thicker.
- CSP's [AUDIO_VOLUME] counts for an AC1 car's events.

### AC1's kerbs, grass and knocks

`src/ac1sound.rs`, `src/ac1/trackdata.rs`, `src/trackdrive.rs`.

- An AC1 car's tyres sound on kerbs, turf, grass, gravel and sand with AC1's own
  events, each wheel by what it runs over: an AC1 track says which (surfaces.ini
  WAV), on the game's tracks the surface's type does. Dirt under the floor is
  heard inside, by how dirty the tyres are.
- Knocks and scrapes against the track, objects and cars are AC1's too, by the
  closing speed. The game's cars keep the game's, on every track.

### AC1 cars others drive are heard

`src/ac1sound.rs`, `src/carsound.rs`, `src/main.rs`.

- Opponents, online players and a replay's cars in AC1 cars: engine, gears,
  turbo, limiter, backfires and skids of the nearest ones (as many as of the
  game's cars), each model's bank shared. Nothing of it is loaded in a frame:
  the longest was 0.9 ms with six models coming in.
- AC1 opponents drive on their own car's data (they had a made-up car's gears
  and revs).
- Banks are read from their files as they play; half-gigabyte ones were loaded
  into memory twice over.
- A listener on a slope whose up was not square to its view was dropped by FMOD
  and the replay sound test rendered silence.

### AC1 cars are heard

`src/ac1sound.rs`, `src/carsound.rs`, `src/fmodsys.rs`.

- An AC1 car was silent. It plays its own FMOD bank now, through the game's
  FMOD: engine inside and outside, gear changes, transmission, turbo and
  blow-off, limiter, traction control, backfires, horn, grinding gears, tyres
  rolling and skidding, bodywork and wind. When each plays, how loud, where it
  sits and what drives its parameters are AC1's own rules (its CarAudioFMOD).
- Mods that name another car's events in GUIDs.txt play that car's bank (No
  Hesi's traffic: the Supra Mk IV's); renamed folders find theirs.
- As loud as the game's cars: AC1's mix is taken down 1.4 dB outside and 9 dB
  in the cockpit.
- A car without a bank stays silent and says so once.
- `--ac1-sound-check`: every AC1 car's bank and engine events;
  `--sound-levels <car>`: levels and pitch at three engine speeds, in a file;
  EVOVIEW_SND_WAV=<file>: the window's car sound into a file, unheard.

### The T-180s' sound

`src/scriptsound.rs`, `src/fmodsys.rs`, `src/render.rs`.

- The events a car's graphics script starts - turbines, fuel pumps, its piston
  engine, the jump jacks' charge and bang - play from the car's own AC1 bank
  through the game's FMOD, placed on the car, quieter in the cockpit as the
  script says, their rpm / throttle / afterburner followed every frame, on top
  of the car's other sound (above).
- EVOVIEW_SCRIPT_SOLO=<event>: one event alone.

### The T-180s' jets burn

`src/particles.rs`, `src/fx.wgsl`, `src/track.wgsl`.

- A flame at each exhaust as the graphics script emits it: from 90 % turbine
  throttle, longer, brighter and with shock diamonds on the afterburner, blue
  or orange by its temperature, streaming back with the speed. It is a row of
  soft puffs tied to the car, not particles let go one a frame, so it neither
  breaks up at 300 km/h nor depends on the frame rate. At night it lights the
  road behind. The exhaust's thin smoke too.
- ⚠ CSP documents its flames' settings, not their size, life or brightness in
  metres and seconds: those are by eye.

### What a scripted car shows: its graphics script

`src/carfx.rs`, `src/carfx.lua`, `src/lights.rs`, `src/ac1/car.rs`.

- An AC1 car with a CSP physics script now runs its graphics script
  (extension/, named in ext_config.ini) as well, once a frame, in the same
  kind of sandbox; it reads the physics script's controller inputs. First use:
  the glow of the turbine and of its damaged parts. EVOVIEW_CAR_FX=0: none.
- EVOVIEW_SCRIPT_KEYS=burner,jacks,left,right,front,rear holds the script's
  buttons in pictures, with the line driver too.

### Shaded trees are green, not black

`src/track.wgsl`.

- The vertex colour's ambient occlusion adds the material's offset, as every
  material shader of the game does. It was subtracted, so a leaf inside a
  canopy (Imola's poplars: colour 0, offset 0.001 x 355 = 0.36 of the light)
  got 0: no sky, and none of the sun that comes through the leaves. The AO
  map now goes inside the same clamp. Also under roofs and bridges on Uber
  surfaces: Imola's shaded concrete walls were black.
- Checked against the game's own shader run on pixels of the Imola frame
  capture: a tree's shaded side is 0.0163 here and 0.0160 there before haze,
  sky light, colour and light through the leaves each alike.

### Sky light and AO shadow as the game reads them

`src/track.rs`, `src/track.wgsl`.

- The irradiance volumes' three probe layers are read at 1, 3 and 6.3 m above
  the ground, where the game's shaders put them, not at the 1.5, 5.5 and
  13.5 m they were baked at (EVOVIEW_IV_HEIGHTS=baked: as before).
- MicroShadows, the part of the AO that also shades the sun, is each
  material's own and blended over the splat layers. It was 0.5 everywhere;
  most surfaces have 0.225, Imola's poplars 0.9.

### Force feedback of cars with their own physics script

`src/ffb.rs`, `src/rigcar.rs`.

- The force a script sets (ac.setSteeringFFB: the T-180s steer by servos, so
  their front tyres say nothing useful) goes to the wheel instead of the
  car's own, at the player's strength.

### The T-180s, and all-wheel-drive AC1 cars

`src/carscript.rs`, `src/carscript.lua`, `src/ac1/cardata.rs`, `src/rigcar.rs`.

- A car's own CSP physics script runs live, a step of it with every 3 ms step
  of the car: jets, afterburner (hold T), ground suction, jump jacks (J, with
  an arrow for one side), turbines, and a servo per wheel that turns all the
  way round. In a sandbox: no files, no loading of code, time and memory
  limits; a script that fails is dropped. EVOVIEW_CAR_SCRIPT=0: none.
- AC1's FRONT_SHARE is percent. Read as a share it was capped at 1: every AC1
  car with four driven wheels drove the front ones alone (R8 0-100 9.7 s, now
  4.1). They have their centre, front and rear differentials, and AWD2 cars
  their front clutch (ctrl_awd2.ini).
- Grip given as a curve (DY_CURVE) counts; DY_REF before the old DY0. The
  T-180s had economy tyres.
- CSP's free multibody suspension (TYPE=COSMIC) has its springs and dampers.
- The automatic box shifts at the car's own shift points by road speed, not
  by revs a slipping clutch had flared (1st - 2nd - 1st ten times a second).

### Cabins built from another car's parts

`src/load.rs`.

- Materials a car borrows from another car's folder (the Golf R's whole cabin
  is the GTI's) took the editor's checkerboard for their colour: pale, blotchy
  plastics and squares behind the screens. They skip it like the car's own.

### Mirrors in AC1 cars

`src/ac1/car.rs`.

- The glass mirrors.ini names shows the road behind, like an EVO car's: door
  mirrors, centre mirrors, and screens used as one (the T-180s' steering
  wheel). They were flat grey or black.

### The driver's hands in the cockpit

`src/driver.rs`, `src/ac1/driver.rs`, `src/render.rs`.

- The in-car views hid the whole driver; now only his head and helmet (AC1
  cars: driver3d.ini HIDE_OBJECT_n, as AC1). The body stays, with the hands on
  the wheel, in driving and in onboard replays. B still hides him altogether.

### Active aero and rear steer in a slide

`src/rigcar.rs`, `src/lapsim.rs`.

- The dynamic controllers' speed is the car's whole speed, as in the game
  (car+0x8d94 = |v|), not its forward part: sideways, active wings and the
  rear steer went to their standstill settings.
- The game's fan wings (WingData has_fan / fan_speed): lift from the fan's
  speed, forces at a crawl, none in reverse. No stock car has one; converted
  cars with ground suction do.

### Cockpits of mods

`src/ac1/car.rs`, `src/ac1/texture.rs`, `src/load.rs`.

- An AC1 car whose DRIVEREYES are not behind its steering wheel (drift mods
  that copied another car's: an E36 looked over its own roof, a right-hand
  drive GR86 out of the passenger side) gets eyes there.
- Windows whose material a mod left out are glass, not solid grey.
- An AC1 texture past 8192 px starts at a smaller mip: it stopped the program.

### A bad dash script cannot take evoview down

`src/js.rs`, `src/dash.rs`.

- Limits on nesting, call depth, string and list growth (charged before it is
  done) and timers; a page whose script never ends is stopped for good. A
  mod's page that calls itself for ever ran off the end of the stack.

### AC1 grass and trees by AC1's own shaders

`src/ac1/material.rs`, `src/ac1/track.rs`, `src/ac1/csp.rs`, `src/track.rs`,
`src/track.wgsl`.

- AC1's trees and tufts lost their material strength (a rule for the game's own
  foliage made it 1): Spa's grass was 3.5 times too bright and stood in clumps.
  It has the ground's tone now, as in AC1.
- Layered ground may be stronger than 1, ksGrass takes its variation map (the
  mean), and ksTree cards take no shadow, as AC1's pixel shaders have it.
- Lamp heads on one mast add up to one lamp: Shutoko's parking area was lit
  like a stadium.

### Every car's dash screens run their own page

`src/js.rs`, `src/domjs.rs`, `src/dashcss.rs`, `src/dashlay.rs`,
`src/dashgpu.rs`, `src/dash.wgsl`, `src/dash.rs`, `src/fxgpu.rs`,
`src/fxstate.rs`, `src/rigcar.rs`, `src/lights.rs`.

- A screen's page script now runs, in a small JavaScript interpreter of our own
  (no new crate) over the page's elements and a car model filled from the
  driven car. Needles, rev bars, gear strips, masks, warnings, page and
  performance mode all come from the car's own files. Before, evoview imitated
  the few classes the shared script sets: needles stood still, bars were full
  or missing, and the 296 GTB, Daytona SP3 and Golf R drew several modes on
  top of each other.
- The page itself is laid out properly: flex rows and columns, the engine's
  border-box sizes, transforms, clip paths, image and gradient masks,
  gradients, borders, outlined digits, key-frame animations, stacking order.
  Letters have their
  true size (they were up to 20 % too small) and Windows' line metrics, and
  colours blend as the page's sRGB values like in a browser.
- The car's performance mode sets the page's (and the mode buttons' lamps, LED
  group 37). The key turned with the engine stopped keeps the screens on.
- `EVOVIEW_DASH_SURVEY=<dir> cargo test dash_survey` writes all 100 screens as
  PNGs in about 40 s, with the errors their scripts threw and the lamps a
  healthy car shows. No road car shows a warning lamp at speed.
- ⚠ Values evoview does not simulate (oil, water, battery) are a healthy warm
  car's. Blurs, soft drop shadows and glows round letters are not drawn.

### Dash lamps and screens

`src/lights.rs`, `src/shader.wgsl`, `src/dash.rs`, `src/fxdata.rs`,
`src/fxstate.rs`, `src/render.rs`.

- LedMask is read by the game's own steps (03605230: the 13th is at 0.50, not
  0.51). Every dash lamp past the 12th answered for its neighbour.
- Road cars' warning lamps go out once the engine runs. The ignition lamps are
  a lamp test (engine_not_running lists the same ones) and stayed on at speed.
- New lamps: ABS / TC working and switched off, launch control, handbrake, low
  fuel, DRS, the gear display, wheel slip and lock (by slip ratio, a guess).
- Screens that open with a start-up logo go on to the page their script names
  (Huracan STO, Temerario, Emira, A110, 695 Biposto): it never left.
- Screens get the classes the game's shared script sets: `transition` (about 60
  pages fade parts in on it), ABS / TC working and off, parking brake, low
  fuel, reverse, launch control.

### Tyre smoke, dust and spray by the game's own shader; neutral light in rain

`src/fx.wgsl`, `src/fxdata.rs`, `src/fxgpu.rs`, `src/rain.rs`, `src/sky.rs`,
`src/skyamb.rs`, `src/clouds.rs`, `src/render.rs`, `src/track.rs`,
`src/track.wgsl`.

- Tyre smoke, dust and spray use the game's Smoke shader (0353f8c0, lit in
  034b88f0): its packed 10 x 9 sheet, the sun strongest from behind the puff,
  the open sky's light on top, its depth and camera fades. Tyre smoke was a
  faint grey haze and is now a real cloud. The spray was lit in its material's
  leftover dark blue and glowed (EVOVIEW_SMOKE_GAME=0: as before).
- Under rain the sky's light is neutral once the deck is closed (from rain
  0.65, the game's rain preset), and the sky darkens toward the horizon. It
  stayed half blue, and the grade's own cool white balance turned everything
  blue on top.
- EVOVIEW_SMOKE=0..1 forces the tyres' smoke while driving too.

### Trees after the game's own shaders

`src/track.wgsl`, `src/track.rs`.

- Each tree of a kind takes one of its material's eight colours
  (Pigment_ColorVar0..7) and the material's Basecolor: woods were one flat
  green. ⚠ The game picks by instance number; here by where the tree stands,
  so it is not the same tree that gets a given colour.
- Sun still reaches a shaded canopy (Subsurface_ShadowFactor), the more the
  higher and the less occluded, and card tree lines take less shade when seen
  against the sun (ShadowCameraFacing). Billboards get the subsurface colour too.
- Reflectance under 0.35 fades the grazing-angle reflection (f90 = 50 F0):
  foliage had a grey-blue veil.
- Against the Imola frame capture the shaded side of the trees and the far
  tree line are closer than before; the large tree's lit side is now darker
  than the game's (8-bit green 55 against 67, it was 69).

### Wet road as the game does it

`src/track.wgsl`, `src/track.rs`, `src/rain.rs`.

- The game's DynamicTrack wetness: Wetness_Porosity, the roughness ramp
  (WetnessStart / Full / RampShape) and a layer of water where it stands
  deeper than Water_WetnessRange. The black blotches between evoview's own
  noise puddles are gone: at the rain preset's 0.45 the road is evenly wet and
  shiny, and puddles come where the water runs together as it goes on raining.
- Track surfaces read the track's real wetness (0.45 in the preset). They got
  1, which turned verge grass white in the rain.
- The road's reflection is sampled sharper than its roughness, as the game
  does (trackRoughnessMultiplier 0.55).
- ⚠ The water is blended into the one specular lobe (the game adds a second),
  without the game's water normal maps.

### Grass matches the ground it stands on

`src/track.wgsl`, `src/track.rs`, `src/sky.rs`.

- Verge grass was a dark, clumpy carpet with light ground between the tufts.
  Four causes, all fixed after the game's Grass shader (it had been read from
  the trees' shader): its colour factor (Basecolor, ~2) was missed, so tufts
  had half the ground's brightness; blades were drawn from behind too, lit
  from below (cullMode); a blade whose normal turned from the eye had it
  mirrored into the ground; and the light wrap was ten times too strong.
- LightWrap follows the sun's height (SunElevationParams_*, the game's
  grass_ / surface_material_sun_elevation curves; both frame captures agree)
  and the splat layers' weights: grass ground is softer lit at a low sun.
- GlobalIllumination_DiffuseOcclusion (grass 0.25, sand and tyres up to 1),
  and the game's 1.3 on every reflection: bumps that point into the surface no
  longer pick up open sky.
- EVOVIEW_TRACK_DEBUG=9 shows the pigment map.

### AC1 tracks at night

`src/ac1/csp.rs` (new), `src/ac1/track.rs`, `src/ac1/material.rs`,
`src/track.rs`, `src/track.wgsl`, `src/lights.rs`.

- AC1 tracks were black at night: their lamps are in the track's CSP config
  (extension/ext_config.ini, else the patch's own for that track). It is read
  now: single lamps, one lamp per lamp head for a light series, extra models
  (lamp posts), objects to hide, and what glows when. Shutoko gets 12,500
  lamps. ⚠ Strength, falloff and cone are by eye against the game's own
  lamps. Lamps cast no shadow. EVOVIEW_AC1_CSP=0: off.
- Windows, signs and lamp heads glow at night, by their glow mask where the
  material has one. Blinking lights stay on.
- The lamp grid covers maps over 12 km (its cells grow), and a crowded cell
  keeps the 64 lamps that matter most.

### AC1 tracks: asphalt, grass, trees, jpg textures, less memory

`src/ac1/material.rs`, `src/ac1/track.rs`, `src/ac1/texture.rs`,
`src/ac1/jpeg.rs` (new), `src/ac1/kn5dec.rs`, `src/track.wgsl`.

- ksDiffuse / ksAmbient count against the track's usual level, in gamma space
  as AC1 multiplies them. ksMultilayer's factors likewise (a flat x2.5 stood
  in): Magione's asphalt was near white.
- txMaps on tracks makes a roughness map. ⚠ Elsewhere the diffuse map's alpha
  masks the specular: the Nordschleife's grass shone sky blue.
- Trees and grass tufts were a third brighter than the ground (light wrap on
  top of their upward normals).
- jpg textures inside a kn5 are read (baseline): No Hesi's tree trunks, petrol
  station and shops were white.
- Protected textures are decrypted on four threads, and each file's bytes go
  once its textures are read.
- EVOVIEW_TRACK_DEBUG shows blended decals blended.

### TV cameras, the lap panel in the cockpit

`src/cams.rs`, `src/laps.rs`, `src/render.rs`, `src/main.rs`.

- Spa's TV cameras are stored 100 m below its road and looked up at the car
  from under the ground. They are levelled with the racing line now, as the
  lap line already was.
- AC1 tracks use their own TV cameras (data/cameras.ini). A track with none
  shows the chase view instead of an empty field.
- In a left-hand-drive cockpit the lap panel is at the top left: it covered
  the mirror.

### Power lines

`src/taa.wgsl`, `src/taa.rs`.

- Wires thinner than a pixel were rows of black dots in the sky while driving:
  the anti-aliasing took each hit for a moving object and showed it at full
  strength. They blend now (EVOVIEW_TAA_THIN=0: as before).

### AC1 tracks: protected files open, whole layouts, big meshes, clouds

`src/ac1/`, `src/load.rs`, `src/track.wgsl`.

- AC1 tracks have the game's clouds, cirrus and weather map, and a closed deck
  in rain (it rained from a clear blue sky).
- Cars and tracks protected by their author (CSP kn5 encryption) open: Shutoko
  Revival, No Hesi 4:15, the ek_ touge tracks. Decrypted in memory only, nothing
  is written to disk. They read without an error but their vertices are
  scrambled: Shutoko's collision became 600 million walls and the program ran
  out of memory. A file whose key is not known is refused with a message.
- With no layout named, what is drawn and what is driven on are the same one (a
  "main" layout first). Shutoko drew one of its 15 models.
- A mesh's draw distance counts from its edge, not its middle: Shutoko's road is
  one mesh 7 km across and was missing under the car.
- data.acd also opens with the folder's name in lower case: cars with capitals
  in it were refused.
- Clouds no longer show as sharp patches in the reflection of rough asphalt.

### Time of day grade, rain and spray

`src/grade.rs`, `src/sky.rs`, `src/track.rs`, `src/track.wgsl`, `src/fx.wgsl`,
`src/render.rs`.

- The colour grade follows the sun: the game's white balance, tint, gamma and
  gain curves re-bake the grading LUT as the time of day moves (it was fixed at
  13:00). Dusk is lighter and violet instead of brown-black, nights are blue.
  Rain adds the game's gloomy-weather terms (cooler, more contrast).
- Grass lit from behind uses the game's own formula: the pigmented colour is
  clamped, so verges no longer turn into flat yellow patches in the afternoon.
- Driving panels are more opaque, readable over bright clouds.
- Rain on anything but the road follows the game's own wetness (Porosity,
  MinimumRoughness, UpwardsImportance, HasPuddles, Hydrophobic): puddles on
  grass looked like patches of snow. Trees and grass now get wet too.
- Smoke, dust and spray are lit by the scene's sun and sky. They had a fixed
  strength from the old look, so spray glowed blue and its drops were white.
- Rough surfaces reflect the sky's real colour at that hour instead of a fixed
  pale grey, dimmed as the game does (GlobalIllumination_SpecularOcclusion).

### Eifel starts somewhere sensible, readable driving panels

`src/freeroam.rs`, `src/trackdrive.rs`, `src/main.rs`, `src/hud.rs`,
`src/cluster.rs`, `src/aids.rs`, `src/laps.rs`.

- Eifel has no racing line, so the car started at 0,0,0: on a roof. It now
  starts at the first place of the game's own freeroam_spawns.table (the
  Touristenfahrten car park), free roam is on there by itself, and Esc >
  Places lists the table's named places.
- The cluster, brake / TC / ABS and lap panels are darker with larger, lighter
  labels: they could not be read over a sunlit road. The handbrake lamp only
  shows while the handbrake is on.

### Night: the game's exposure, lamp units and headlights

`src/post.rs`, `src/sky.rs`, `src/track.rs`, `src/track.wgsl`, `src/lights.rs`,
`src/shader.wgsl`, `src/render.rs`.

- Auto exposure follows the game's natural1 curves over the sun angle (key
  and minimum brightness). It was pinned at noon, so nights were black. The
  curves give the exact key of both frame captures.
- Track lamps in the game's units and falloff: radiance = colour x intensity
  / 4 pi, d^-exponent or a windowed inverse square, squared linear cone. The
  old strength was a guess (strict TL2 is gone). EVOVIEW_LAMP_K overrides.
- The driven car's headlights light the track, with the game's front lamp
  (26 / 4 pi, d^-1.2, cone 20..50 degrees) at the car's own lamp positions;
  low beam 0.3, high beam 1.0 from its lighting system. Traffic beams use the
  same lamp. EVOVIEW_BEAM_LOG=1 prints the lamps.
- Track lamps light the driven car (the four strongest, unshadowed).
- Lamp function masks: red and blue were swapped on every car, so tail lamps
  showed as the fog lamp, daytime lights as high beam, and indicators not at
  all.

### Free-roam traffic: no popping, headlight beams, lane overlay

`src/traffic.rs`, `src/render.rs`, `src/track.rs`, `src/track.wgsl`.

- New traffic spawns only where the camera does not see it appear: outside a
  +-60 degree cone of last frame's view, or further than
  EVOVIEW_TRAFFIC_HIDE m down it (200; 0 = anywhere). The first fill is not
  limited.
- Headlight beams: the 8 nearest cars with headlights on light the track
  with a spot each (diffuse, inverse square, 60 m window, cone 14..32
  degrees, dipped 4 degrees). EVOVIEW_TRAFFIC_BEAM=strength (1; 0 off).
  Cost at night with 9x traffic: main pass 4.25 ms vs 4.19 ms off.
- EVOVIEW_TRAFFIC_LANES=1 (or =radius m, default 120) draws the traffic's
  lanes over the frame (grey road, magenta dead ends, blue junction paths,
  yellow ticks every 20 m in the direction of travel) and each car's speed,
  "yield" or "HIT".

### Free-roam traffic: the player's car collides

`src/traffic.rs`, `src/render.rs`.

- The driven car no longer passes through traffic. Contacts use race.rs's
  ground-plane boxes and response (separating-axis overlap, restitution
  0.1, friction 0.3, half-strength yaw kick): the player's car is pushed out
  in full and gets the impulse against the traffic car's mass from the
  traffic settings; the traffic car keeps to its lane, takes the impulse
  along it, then stands for ~6 s with hazards blinking.
- Traffic brakes for the player's car on its lane: its path is tested
  against the player's box (every 1 m, 80 m ahead) instead of a 2.2 m circle
  around the car's origin, and the player counts at their speed along the
  lane (one coming at it or crossing counts as standing).
- `--traffic-test` drives a box into three traffic cars on their own lanes
  (tdu2_s12, fixed seed): rear-end at 42 km/h closing, 7945 N s, player
  70 -> 47 km/h, no overlap left after the push; a standing player: the car
  stops 3.2 m short with brake lamps on, no contact; head-on at 36 km/h:
  player 36 -> 9 km/h, the car stops with hazards. EVOVIEW_TRAFFIC_LOG=1
  logs each contact.
- EVOVIEW_TRAFFIC_RAM=secs,behind_m,closing_kmh: once, at `secs`, the drive
  puts the player behind the nearest moving traffic car and rolls it in
  (a scripted crash for off-screen runs; with EVOVIEW_TRAFFIC_LOG it logs
  speed, yaw rate and any overlap every 0.25 s).

### Free-roam traffic: lamps

`src/traffic.rs`, `src/track.rs`, `src/track.wgsl`, `src/render.rs`,
`src/load.rs`, `src/main.rs`.

- Traffic cars light their lamps the way the game's TrafficVehicleMaterial
  pixel shader does (lifted from its DXIL; the five variants share the
  thresholds): the body's vertex colour x 255 marks the lamp. G over 0.95
  is a front light (ColorFrontLights x FrontLights), R over 0.95 a rear
  light (ColorBackLights x BackLights x 4), B over 0.15 an indicator (orange,
  B over 0.5 on one side, the others on the other). The colours come from
  each material; the game's runtime FrontLights / BackLights values are not
  known, so on = 1 and tail = 0.25 of a brake lamp, times gains
  EVOVIEW_TRAFFIC_LAMPS=front,rear,indicator (default 4,2,3).
- Headlights and tail lights come on with the sky's night value, each car
  at its own threshold (0.3..0.7) so a street does not switch on at once.
  Brake lamps light when a car slows harder than 1.2 m/s^2 or stands (held
  0.4 s, not when parked). Indicators blink at 1.5 Hz for a turn at the next
  junction within 35 m.
- ⚠ OW_car_05 / 06 / 14 / 17 carry white (1 1 1)/255 over half their body.
  Taken literally (as the game's shader reads it) the whole car glows at
  night; white is treated as no lamp. A mesh with no lamp colours at all
  gets no lamps (the stream's fill would read as lamps everywhere).
- `--mesh-info` lists per colour channel the most common raw values with
  their bounding boxes, and per batch the rgb x 255 tuples its triangles use.

### Trackside vegetation on by default

`src/track.rs`, `src/track.wgsl`, `src/load.rs`.

- The big ground-vegetation scenes load by default (Imola
  ground_vegetation, 1.1 M grass tufts; Brands ground_grass; the Ring's
  grass_3 and flowers_2): the verges have the game's grass out to its
  lodOut instead of a bare ground texture. EVOVIEW_LOAD_VEG=0 skips them,
  as before.
- Why they were off: every blade is its own thin alpha-tested triangle,
  many layers deep, and in one pass with the other cutouts the discards put
  the depth test after the fragment stage, so every layer ran the full
  shade(). The carpet now has its own two steps in the main view: a depth
  pass from the alpha alone (a lean vertex stage, alpha-to-coverage under
  MSAA), then shade() compiled without discards at depth Equal, once per
  pixel. EVOVIEW_CARPET_PREPASS=0: the old single pass.
- The carpet's LOD switches past the first use the LOD preset's scale
  without the field-of-view term (at a 45 deg view it held the 105-blade
  LOD1 out to 35 m instead of 20 m); the first switch and the reach keep
  the full scale, so nothing near the camera changes. EVOVIEW_GRASS_LOD=
  game: the old scale.
- The carpet's sets re-sort side by side (Imola: 1.2 -> 0.9 ms CPU per
  frame on the move).
- GPU main pass at 3440x1440 (RTX 4070, bench, vegetation vs none):
  standing on Imola's verge +8.0 -> +2.3-2.9 ms (MSAA fly view), +3.9 -> +2.1
  (no MSAA); driving, Imola grid +0.1, Brands +1.0, the Nordschleife start
  +1.1. Load +~1 s on Imola, VRAM +64 MB on Imola / the Ring, peak RAM
  +150-220 MB. Spa has no such scene.
- Grainy clouds in bench shots are the bench: the default shot is frame 0,
  before the cloud panorama's running average has anything to average
  (EVOVIEW_BENCH_SHOT_FRAME=300 is smooth). In a session they converge
  within a few frames.

### Free-roam traffic: motion vectors

`src/render.rs`, `src/traffic.rs`.

- Traffic cars get per-pixel motion vectors: each car's body and wheel
  matrices are kept by car id, so last frame's rows line up with this
  frame's however the per-type rows were packed, and the motion pass draws
  them like the other cars (traffic meshes keep their interleaved vertex
  for it). TAA trailed every moving car by ~4 px before. Off-screen A/B on
  a free roam mod (fixed dt, same seed, 4 frames, the cars' strip against
  a TAA-off reference): mean difference 2.05 -> 0.68 (0.68 is TAA's own
  anti-aliasing), pixels off by more than 24 levels 1.65 % -> 0.01 %.
  EVOVIEW_TRAFFIC_MV=0 turns them off to compare.
- EVOVIEW_TRAFFIC_SEED=n: the same traffic every run.
- Shadows: traffic meshes are track geometry, so they were drawn into the
  cached scenery of the near cascade (redrawn only when its 32 m cell
  changes) and into the far / middle maps: shadows stayed where the cars
  had been. They now cast only over the cache, every frame, as opponents
  do (with the driven car's hero map the near layer becomes the cache
  copy + the moving casters while traffic exists). The cars' strip of a
  frame matches a full uncached redraw (EVOVIEW_SHADOW_CACHE=0) to 0.05
  levels.
- Body colours: TrafficVehicleMaterial is UberVehicleMaterial's splat with
  map-less constant-colour layers over the shared mask OW_cars_mask (R
  body paint, G rims, B black trim). The track shader dropped every layer
  without a map, so every car showed only its base map, a dark grey. The
  layers are now drawn as the vehicle splat (Base -> Red -> Green -> Blue,
  each a lerp by its own weight, touching only what its override flags
  name), and each car draws one of its vehicle's `body_colors` (the
  traffic settings' field 10: 190 colours over 24 vehicles, weighted) at
  spawn, which replaces the Red layer's grey. The fire truck and the mixer
  have no splat; their colour is in the base map. EVOVIEW_TRAFFIC_PAINT=
  r,g,b paints every car one colour (to see which surfaces take it).
- Time of day: the traffic's hour and weekday come from the drive's clock
  (--tod / --date, the pause menu) instead of a fixed 13 h. They pick the
  vehicle mix (already) and now how many cars: the vehicles' day and week
  curves weighted by probability, over the same at a weekday's busiest
  hour. 3 h on a Saturday 0.11, 13 h on a Thursday 0.75 (1 = the busiest
  weekday hour). The value is logged when the hour changes.

### The grass carpet reaches as far as the game draws it

`src/track.rs`, `src/load.rs`, `src/cull.rs`. The carpet stopped at 1.75x
its last LOD switch (70-105 m); past that the verge was flat texture. Each
tuft set now goes out to its MeshData lodOut x lodDistanceScale (grass:
120-180 m raw) and dithers out over ditheredLodOut (25 m), never past the
video settings' vegetation distance (VideoSettings graphics f53 f4, 300 m
on Medium; read from Saved Games/ACE/video.videosettings,
`EVOVIEW_VEG_DIST=<m>` overrides). The shader's grass fade moves out to the
vegetation distance's last 25 m. `EVOVIEW_VEG_FAR=0`: the old reach.

Paid for twice over: each 16 m cell's tufts are kept in thinning-hash order,
so the re-sort stops at the first tuft no level can keep (Spa's 1.3 M-tuft
set: 4.9 -> 1.6 ms a re-sort at 243 m), and only cells in the view cone
(+0.3 rad, re-sorted after turning half that) are uploaded, where every tuft
all round the eye was before (`EVOVIEW_CARPET_CULL=0`: as before).
`EVOVIEW_CARPET_LOG=1` prints each re-sort and the densest cells.

GPU at 3440x1440 (bench, min of 2): Imola turning on the spot on the verge
14.16 -> 14.13 ms, Brands Hatch on the grid 9.13 -> 9.12 ms.

The big ground-vegetation scenes (`EVOVIEW_LOAD_VEG=1`) still do not load
by default: they are most of Imola's trackside grass (ground_vegetation,
1.1 M tufts) but cost +7.8 ms GPU on that Imola view (+1.4 ms on Brands),
nearly all of it shading the near tufts. `EVOVIEW_LOAD_VEG=0` is accepted
too.

`EVOVIEW_GRASS_DENSITY=k` thins every carpet level to k x its authored
density. For reference, the game's Grass Density setting scales its
terrain-scattered grass by Low 0.15, Medium 0.35, High 0.75, Ultra 1.0
(FUN_141c911e0, 20260907); whether it thins scene carpets is not known.
Imola's veg scenes at 0.35 cost +2.7 ms (0.5: +4.0, 1.0: +7.8) and look
patchy, so the default stays 1.

### A track session holds a quarter less VRAM

`vendor/gpu-alloc`, `src/render.rs`, `src/vram.rs`, `src/track.rs`, the car
and track shaders. Same picture to the bit (bench shots of Imola, Spa and a
free roam mod at 1280x720 and 2560x1440, the showroom shot, all 12 lookcmp
cars), same frame time, same driving (a 60 s line-driver lap of Imola prints
the same state lines).

- wgpu's Vulkan allocator gave every texture and buffer under 32 MB a
  power-of-two block; a mip chain is 4/3 of one, so most textures took half
  as much again. `vendor/gpu-alloc` (gpu-alloc 0.6.2, one change, PATCH.md
  beside it) hands those out at their own size, and wgpu is asked for 8-64 MB
  blocks instead of 128-512 MB ones (`EVOVIEW_GPU_BUDDY=1`,
  `EVOVIEW_MEM_HINTS=perf`: as before).
- The multisampled colour target is 1x1 when nothing is multisampled.
- The driven car's hero shadow map is a 1024 x 1024 texture of its own
  instead of a corner of a fourth 4096 x 4096 layer of the cascade array.
- The VRAM planner is refitted (it assumed the old blocks and ran 1.3 to
  2.3 GB over, dropping the other cars' mips with room to spare).

| session, 2560x1440 | VRAM before | after |
|---|---|---|
| Imola, BMW M4 GT3 | 3,791 MB | 2,750 MB |
| Spa, BMW M4 GT3 | 3,515 MB | 2,521 MB |
| free roam mod (County Road 284), MX-5 | 2,682 MB | 2,004 MB |
| showroom, BMW M4 GT3, 1920x1080 | 886 MB | 628 MB |

### Every splat layer draws its own maps; mods open on their own preset

`src/material.rs`, `src/layers.rs`, `src/shader.wgsl`. Green and Blue layers
now draw their colour and roughness maps exactly as UberVehicleMaterial does
(DXIL 0x035a3710, flags named by cbuffer offset): Enable + weight, Replace /
Multiply_BaseColor, map only with <L>_HasBaseColorMap, Modulation_<L>BaseColor,
the layer UV (UVscale applied when either component is non-zero, RotateUV
angle, UVoffset) and CustomPbrUV / UVscalePbr for roughness. The AC1
converter's tiled detail (leather, carpet, carbon on Blue, multiply) drew
WHITE before. Stays at 20 fragment textures: the layer maps are one
`texture_2d_array` per kind (1 map = a view, 2-3 = resampled, RGBA8 / R8).
Also: every 2-vector `<Layer>_UVscale` is read as a 2-vector (flakes, twill,
roughness tiles had fallen back to 1); `Splatmap_Tighten`; Base_BaseColorMap
is ignored when Base_HasBaseColorMap is 0 (the shader's own test); an
opacity-only part tiles at Base_UVscale (MX-5 ND Cup grille net).

`src/load.rs`, `src/parts.rs`, `src/livery.rs`: a mod's `<pkg>.json` sets the
default mech preset, a chosen mech preset wears its first visual preset, and
the pair's `.carfinalstate` supplies the wheel set, rim design and - when the
mech preset fits nothing itself - the parts (third-party converted cars keep
their body kit only there).

lookcmp 66.13 -> 66.09 (E30 / F40 -0.5..0.7: their seat pattern and oil
detail now render; GR86 / Huracan up). Bench 1080p: GPU +0.0 ms, VRAM +0-32 MB.

### The driver sits in the car

`src/driver.rs`. Every car the game ships (71/71) and AC1-converted mods now
have their driver: helmet, head, suit, gloves and shoes from
`content/characters`, with per-livery helmets and suits where the visual preset
names its own `.driverfinalstate`. Placement needs nothing from the actor's
nodes: the `driver_position` animation's bone locals are already in car space.
Each part is skinned against its OWN bind (the gloves' A_Head rest is 1.5 m off
the suit's), head and helmet hang on A_Head through the rig's axis swap, and
the pose is baked once on the CPU. Cost on the bench (1080p, min of 3): GPU
+0.03 ms, VRAM +30-60 MB (driver maps load one mip down), load +0.1 s.

The goal was showroom quality at Vulkan speed, and a tree that is
entirely ours to ship.

### Ships no game content any more

`assets/` used to carry 85 MB of Kunos files — tyre meshes and materials lifted
out of `content.kspkg`. That is not ours to redistribute, so it is gone.
`src/install.rs` now finds the player's own install through Steam's
`libraryfolders.vdf` and layers their `content.kspkg` under the car folder.

This turned out to be a **correctness fix, not just a licensing one**: the
bundled copy was stale. Reading the real install:

| | bundled assets | player's install |
|---|---|---|
| materials bound (M4 GT3) | 80 | **85** |
| meshes | 10 | **14** (tyres appear) |
| fallback batches | 4 (mirrors unbound) | **0** |
| per-layer roughness maps (M2) | 3 | **11 + 12 red-layer** |

### Lighting: rectangular area lights

Four softboxes, sized and placed from the car's own bounding box, using the
representative-point approximation (Karis, *Real Shading in Unreal Engine 4*,
SIGGRAPH 2013), plus a fifth inside the cabin. Punctual lights were the reason
highlights read as glints instead of the long streaks a real studio gives.

Edges are feathered by how far outside the rectangle the reflection landed —
a hard-clamped rect stamps a crisp-edged bar on the paint that reads as a decal
rather than a light.

### Materials

- Roughness got its own texture binding. `data_i = rough_i.or(ao_i)` gave
  roughness and AO one slot; tracks ship roughness, cars ship **both**, so on
  every car the AO map was silently discarded.
- Bound the per-layer roughness, global AO and clear-coat maps EVO ships.
- Multi-bounce AO (Jimenez et al., SIGGRAPH 2016) instead of `ao * colour`,
  which treats occluded pixels as if light never bounces off the albedo.
- Multiple-scattering energy compensation (Fdez-Aguera, JCGT 2019) so rough
  metal stops going grey.
- Burley diffuse (Disney, SIGGRAPH 2012) in place of Lambert.

### Foliage: EVO has more blend modes than we handled

Every tree had a hard-edged dark polygon around its canopy, and the background
forest was flat slabs. The cause: `blendMode` was mapped for 1 (alpha) and 2
(cutout) only, and **everything else fell through to OPAQUE**.

Mode 4 is the alpha-card mode - `background_trees`, `billboard`, `bb_*`,
`truck2_alpha` - 43 materials across four tracks, all drawn opaque, so each card
rendered its transparent region as a dark polygon. Mode 3 is translucent
(`simpleglasslod`). Both are now mapped.

The alpha-test threshold was also hardcoded at 0.5 while EVO ships its own
`a2cCutoff` - 0.15 on the beech branches, which is a lot more leaf than 0.5
keeps. The material's own cutoff is used when it has one.

### Track textures were loading at half resolution

`read_texture_lod(hdr, mips, 1)` - a flat "drop the top mip" on **every** track
texture. Cars loaded at mip 0, tracks did not, which is most of why a track
render looked soft next to a car render: every map, from a 256px sign to a 4K
asphalt sheet, was rendered at half resolution and a quarter of the texels.

The reason was real - the Ring ships hundreds of 4K maps and keeping every texel
OOM'd it - but the cost was being paid by every texture on every track,
including the ones that were never the problem. The skip is now chosen from the
texture's own size: only maps of 4096px or more give up their top level.

| track | old | size-aware | full mip 0 |
|---|---|---|---|
| nurburgring | 4.78 s | **6.69 s** | 8.27 s |
| spa | 3.29 s | **3.25 s** | 3.35 s |
| brands_hatch | 2.41 s | **2.36 s** | 2.79 s |

Free on a normal circuit, ~2 s on the Ring, and nothing ran out of memory at any
setting. `EVOVIEW_TEX_LOD=0` forces full resolution everywhere, `=1` restores
the old behaviour.

### Terrain tile selection

Which library texture gets tiled over a baked-unwrap terrain surface was scored
on filename alone. Three fixes, all about intent rather than spelling:

- **A texture the track itself references beats an unused one from the shared
  library.** Brands Hatch was picking `grass_wild_1_albedo` - dry straw out of
  common_assets that the track never mentions - while shipping
  `grass_2_general_albedo`, the green tile Spa and Monza both use.
- **The tile has to match the material's family, in both directions.** Monza's
  `sand.material` was being handed a grass tile; Donington's `grass.material`
  was handed `gravelblack2_4x4_albedo`, grey stones on a lawn. Red Bull Ring's
  sand now correctly resolves to `sand_base`.
- Dry/wild/dead/straw/burnt variants are penalised.

The "white pad" rule that tiles a splat terrain is now guarded on the condition
it was written for - every splat layer left at the unset white AND a baked
albedo. It had been firing on every splat terrain and stamping a library tile
over surfaces that already had a good authored one.

### ⚠ Brands Hatch yellow is NOT a tile-selection bug

Worth writing down because two rounds of tile fixes did not move it. Its
`grass_ext` is a full three-layer splat material:

| layer | UV scale | tint |
|---|---|---|
| Base | 1 | 1.373 (a brightener, above 1) |
| Red | 850 | 0.543 |
| Green | 0.1 | (0.381, 0.354, 0.855) |
| Blue | 350 | 0.454 |

...blended through a SpatMap. We collapse all of that into "pick one layer
texture and stamp it at one scale" - and the UV scales differ by four orders of
magnitude, so no single choice can be right. The same limitation is the leading
explanation for the blown-white terrain on Donington, Oulton Park and Red Bull
Ring. Implementing the real per-layer blend (three layer albedos, each with its
own scale and tint, mixed by the SpatMap) is the fix; it is not done.

### Sun shadows on tracks

The biggest thing missing outdoors. Nothing cast, so every tree, grandstand and
barrier sat in its own ambient light and a circuit read as a painted model.

A 4096px orthographic depth map from the sun, 3x3 PCF, slope-scaled bias.

- **The map follows the camera target, not the track.** A circuit is kilometres
  across; one map over the whole thing is about a metre per texel, which cannot
  resolve a kerb or a tree trunk. Covering a 400 m neighbourhood instead gives
  0.1 m/texel, which is what makes the shadows read as contact.
- Faded out over the outer 15% of the map, or its edge draws a hard rectangular
  border across the scenery.
- Alpha-BLENDED surfaces are skipped when filling the map: glass would
  otherwise stamp a solid black rectangle on the ground.
- Front-face culling in the depth pass, so near-flat tarmac does not shadow
  itself.
- Off for cars - the studio is area lights, which this cannot represent, and
  the car already has its contact shadow. Car renders are pixel-identical.

Costs about 105 ms on a full headless track render. `EVOVIEW_NO_SHADOW=1`
disables it.

⚠ The shadow pass reuses `vs_main` by binding a second uniform buffer holding
the light matrix, so skinning and instancing cannot drift between the two
passes. It must bind a 1x1 stand-in at the shadow-map slot, though: a texture
cannot be sampled and depth-written in the same pass.

### Materials resolve by path, and can adopt sibling textures

- **Lookup was keyed on the bare filename, and filenames are not unique.** A
  track ships several `bark_mat.material` in different vegetation folders and
  they overwrote each other - last one loaded won, so a mesh could silently get
  another folder's material. Nurburgring has 26 names that collide with a
  materially different entry, interns 10, Spa and Fuji 3. Mesh batches
  reference materials by full path, so this is decidable; lookup now tries the
  full path first and falls back to the basename.
- **Some materials bind no textures at all and rely on sibling files.**
  `bark_mat.material` sits next to `bark_albedo.texture`,
  `bark_normal.texture`, `bark_roughness.texture` and names none of them. Tree
  trunks rendered flat white on every track shipping only that copy (Brands
  Hatch, Cota, Donington). Generalised from the `companion_alpha_ref` trick
  already used for fence cutouts, and kept narrow: the candidate name must be
  derived from the material's own name, so a glass material cannot adopt a
  neighbour's albedo just by sharing a folder.

### Crash: the `interns` track could not open at all

`partial_cmp().unwrap_or(Equal)` is not a total order once a NaN is in the
data - NaN compares Equal to everything, so `a < b`, `b < c` and `a == c` can
all hold. Rust's sort detects that and panics. Now `total_cmp`, with
non-finite values filtered first.

### `--materials`: a debug world for materials

Minecraft ships a debug world that lays out every block state in a grid,
because the fastest way to find the one that is wrong is to see all of them at
once. Finding the roll-bar padding bug took four `EVOVIEW_MAT_HL` passes just to
work out which material owned the white pixels.

`evoview <src> --materials` replaces the scene with one sphere per material,
alphabetical, lit by **the same shader path the real content uses** - so a car
sheet is lit by the studio and a track sheet by the sun. It prints a legend
whose row/column match the picture, flagging fallback (F), alpha (A), cutout
(C), cabin (I), unused (U) and splat/triplanar (S).

Two flags exist to stop the sheet lying to you:

- **U** - the material file exists but no mesh draws it. Without it you go
  hunting a white sphere that never appears on screen.
- **S** - the colour comes from a SpatMap and world position, and a sphere at
  the origin has neither. 72 of Spa's materials are in this class; they have to
  be judged on the real mesh, not here.

`--grid-radius` sets the sphere size, which matters because world-tiled
materials scale by world size - a 1 m ball shows a fraction of one tile.

**It found two bugs on its first run**, which is the point:

1. **`contains("white")` was throwing away real textures.** The placeholder
   test meant to catch a 1x1 stand-in was also matching `whiteline` (Spa's own
   line markings), `painted_scraped_sheet_white_albedo`,
   `aspen_white_custom_1_albedo` and `tyres_albedo_white` - each rendered flat
   white with its texture switched off. The test now requires the name to BE
   `white`, not merely contain it.
2. A visible lead, not yet a fix: 30 of Spa's 49 untextured materials are
   `UberBiplanarMaterial`, i.e. they get their colour from splat layers we fall
   back out of. Flagged S, and worth chasing next.

### The same material model on tracks

Everything learned from EVO's own showroom renderer lived in the car branch,
because that is where it was written. A material model does not care what is
lighting it, so the outdoor branch now uses the same one:

- Burley diffuse in place of Lambert - retroreflection at grazing angles is
  most of why a hillside reads as a surface rather than a flat photo.
- Multi-bounce AO in place of `ao * albedo`, which treats an occluded pixel as
  if light never bounces off the albedo at all.
- Split-sum ambient specular with multiscatter compensation, in place of a
  flat scalar.
- The sun widened by its own angular radius. It is a half-degree disc, not a
  point, and that is what stops polished metal and wet asphalt showing a
  one-pixel aliasing sparkle instead of a small round highlight.

**The light rig does not transfer.** A circuit is lit by the sun and the sky,
not by four softboxes, so the lighting is unchanged - only the BRDF is. This is
the same split as before: take EVO's material model, keep our own lighting.

Effect is real but modest, and honest about where: ~6-9% of pixels move by more
than 5/255, concentrated on grazing hillsides, the armco line and gravel
run-off. Overall exposure moves about 1%. Track surfaces are mostly diffuse,
and without a shadow map there is only so much for an AO model to work with.

The per-layer roughness maps needed no work - the material binding is shared,
so tracks were already getting them (Spa binds 165 roughness + 81 red-layer).

⚠ **Cabin fill is now car-only.** The `int_*` test is a car naming convention,
and on a track it also catches pit-garage interiors (`box_int_2`,
`box_old_int_a` at Spa). Those were being lit by a cabin source positioned from
a car's bounding box - a phantom light in the middle of a circuit.

### White interiors

Once the glass transmitted, the cabins it revealed had white patches in them -
roll-bar padding, wheel-arch liner, underbody, steering rims. Two causes:

1. **A car reaching the terrain code path.** Those parts bind a shared
   *neutral* detail map (`detail_heatshield_colour`,
   `t_fabric_archliner_colour`, `detail_styrofoam_colour`,
   `detail_noise_mechanical_m`) on `Red_BaseColorMap` and have no base albedo
   at all. That combination promotes the Red map to the albedo - written for
   tracks, where a tiled grass photo should be sampled at full white - and
   forced `base = (1,1,1)`. But those maps are authored grey *on purpose*: the
   material supplies the colour in `Base_Basecolor`. `ext_mech_foam_black`
   settles which one is right - the material is named black, its
   `Base_Basecolor` is 0.133 and its `Red_Basecolor` is 0.355. The promotion
   now keeps `Base_Basecolor` for cars and is unchanged for terrain.
   Roll-bar padding went from 233 to 132 sRGB.

2. **Double-lit cabins.** Interior materials were getting the full outside
   softbox rig *and* the cabin fill on top. A cabin is a closed box; only what
   comes through the glass should reach a dashboard. Invisible on the
   near-black plastic this was tuned against, but it blew light leather and
   alcantara straight to white. The outside rig is now attenuated to 20% on
   cabin materials, and the cabin block's ambient specular and wrap were
   brought down to match.

A missing albedo texture also used to fall through to a white 1x1 with the
"use the texture" flag still set, so it rendered flat white with no cue that
anything was wrong. It now falls back to the material's base colour and the
viewer says which materials are affected.

### Two glass bugs, both of which hid the interior

1. **Mine.** The new rig highlight was added straight into alpha. Reflections
   are HDR and routinely exceed 1, so alpha saturated to fully opaque across
   the whole windscreen. Compressed with `x/(1+x)` before use.
2. **Pre-existing.** `f = 0.04 + 0.96 * fresnel(n_dot_v, 0.04)` double-counted
   F0, because `fresnel()` already returns `F0 + (1-F0)(1-cos)^5`. Every window
   was far more mirror than glass.

With both fixed the cabin — seats, wheel, dash, console — is visible through
the screen, with the softbox reflection still on it.

### Load time

Reading the player's archive instead of a bundled copy costs something: the
table is ~80k entries and all of it has to be scanned. Two fixes took the
regression from +620 ms down to +300 ms:

- `Package::open_filtered` skips non-shared entries *before* allocating. The
  old loop allocated twice per entry - a `to_vec()` to decrypt into and a
  `to_lowercase()` for the key - 160k allocations to reach a few hundred files.
- The archive opens on a worker thread while the car folder is walked.

| | load + first frame |
|---|---|
| original (stale bundled assets) | 1.10 s |
| **this build** (player's install, correct assets) | **1.40 s** |

Steady state is 0.5-1.0 ms/frame (1000-2100 fps uncapped) on a 542k-triangle
car at 1080p, RTX 4070. The area lights and the extra maps cost nothing
measurable - they are a handful of ALU behind uniform branches.

### Housekeeping

- `--version`, `--help`, live fps/frame time in the window title.
- `EVOVIEW_MAT_LOG=1` dumps every material (albedo, resolved base colour,
  params) and `EVOVIEW_MAT_HL=<substr>` paints matching materials magenta.
  Between them they identify which material owns a pixel without guessing.
- `EVOVIEW_NOVSYNC=1` to uncap for measurement.
- An invalid `EVOVIEW_KSPKG` now warns instead of silently using another install.
- `THIRD-PARTY-NOTICES.md` generated from the real dependency tree (219 crates;
  the Apache-2.0 ones carry an attribution obligation into the binary).
- Compiler warnings 22 → 16; the rest are pre-existing dead code.

### Not done

- No shadow map. The car has a contact shadow under it, nothing cast.
- Sheen and anisotropy are still missing; alcantara and brushed metal do not
  get their own lobes.
- No track-side reflection captures — a car on a circuit still reflects the
  analytic sky rather than its surroundings.
