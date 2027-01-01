# The track editor

Make and change tracks for Assetto Corsa EVO without knowing its file formats:
open a map, put things down, press Test, press Build, drive it in the game, host
it. It is a mode of evoview (which already draws, drives and simulates whole
tracks); ACECM starts it from its Track editor page and installs the result.

## Who does what

| Part | Where | Job |
|---|---|---|
| Editor | evoview `src/edit/` | 3D view, tools, undo, saving the project, driving it at once |
| Map builder | aceconv `src/map/` | project -> a complete track mod folder |
| Traffic and people | aceconv `src/map/traffic.rs`, `people.rs` | lane graph, road cache, crowds |
| Page, install, host | ACECM | projects list, new map, Build, install, free roam servers |

The project folder is the only thing they share. The editor never writes game
files; the builder never needs the editor.

## Rules

- Never write into the game, or into the track a project is based on.
- No game content is shipped or copied into a project. A map made from nothing
  uses our own materials, textures and shapes. A project based on a track
  refers to it; Build makes a new track on this PC, under its own name. The one
  it is based on is never changed.
- A track made from one of the game's own goes on using the game's meshes and
  textures where they are; only its small files (scenes, AI lines) are copied.
  It is shared as a project (`.acemap`), which holds only the changes, and not
  as a built track.
- Easy first: every tool works with a click and sensible defaults. Things land on
  the ground by themselves and face along the road. Numbers are there for those
  who want them. Everything can be undone.

## The project: `<name>/map.json` (version 1)

Kept in `Documents\ACECM maps\<id>\`. Positions are metres in the game's own scene
coordinates (y up), exactly as stored in a `.scene`; `yaw` is degrees exactly
as stored there (0 looks along +z, atan2(dx, dz)). Looking along +z, RIGHT is -x.
Unknown fields are kept when a file is read and written again.

```json
{
  "format": "acecm-map", "version": 1,
  "id": "my_map", "name": "My Map", "author": "", "description": "",
  "base": {"kind": "new"},
  "place": {"country": "DE", "lat": 50.3, "lon": 6.9},
  "layout": {"id": "main", "closed": true, "racing_line": "r1"},
  "terrain": {"nx": 513, "nz": 513, "cell": 8.0, "x0": -2048.0, "z0": -2048.0,
              "heights": "terrain.f32", "paint": "terrain.u8"},
  "roads": [{
    "id": "r1", "name": "Main road", "preset": "two_lane", "closed": false,
    "nodes": [{"pos": [0, 0, 0], "width": 7.0, "bank": 0.0, "left": null, "right": null, "tight": false}],
    "surface": "asphalt", "markings": "two_lane", "edge_left": "grass", "edge_right": "grass",
    "lanes": {"forward": 1, "back": 1, "speed_kmh": 80}, "traffic": true, "shape_terrain": 12.0
  }],
  "junctions": [{"id": "j1", "pos": [0, 0, 0], "ends": [["r1", "start"], ["r2", "end"]], "kind": "give_way"}],
  "objects": [{"id": "o1", "kind": "pit_spot", "pos": [0, 0, 0], "yaw": 90.0, "order": 0}],
  "removed": ["name of a scene entity of the base track to leave out"],
  "traffic": {"side": "right", "density": 1.0},
  "crowd": {"density": 1.0}
}
```

`base`: `{"kind": "new"}`, or `{"kind": "track", "folder": "<folder in mods\\content\\tracks, or of one of the game's own tracks>"}`.
With a base `layout.id` names the layout the changes go into (`containers\\layout_<id>.scene`).
`terrain`: `heights` = nx*nz f32 (little endian, row by row in +z), `paint` = nx*nz
bytes, the ground kind: 0 grass, 1 dry grass, 2 dirt, 3 gravel, 4 sand, 5 rock,
6 asphalt, 7 concrete, 8 forest floor.

### Object kinds

| kind | extra fields |
|---|---|
| `pit_spot` | `order` |
| `grid_spot` | `order` (0 = pole) |
| `hotlap_start` | |
| `freeroam_place` | `name`, `type` (parking, gas, garage, landmark), `spots`: [[x,y,z,yaw]...] |
| `start_line`, `finish_line`, `sector_line` | `left`, `right`: [x,y,z] ends; `order` for sectors |
| `pit_zone` | `points`: outline; `entry`, `exit` lines; `speed_kmh` |
| `drs_zone` | `detect`, `start`, `end`: [left, right] ends |
| `tv_camera` | `target`: "car" or [x,y,z]; `fov_near`, `fov_far`, `from`, `to` (m along the line); `set` |
| `flyover_camera` | `keys`: [{pos, look, fov, t}] (the shots shown before a session) |
| `prop` | `asset` (library id), `scale`, `pitch`, `roll`, `solid` |
| `line_of_props` | `asset`, `points`, `spacing`, `solid` (fences, barriers, cones, lamps, trees along a road) |
| `scatter` | `assets`, `points` (outline), `per_100m2`, `seed` (woods) |
| `water` | a lake or a wide river: `points` (outline), `holes` (islands), `course`, `deep`: see "Water" |
| `stream` | `points` (its course, at the height of the water), `width`, `deep` |
| `light` | `color`, `lumens`, `radius`, `cone`, `night_only` |
| `person`, `crowd` | `pose`; crowd: `points`, `per_100m2`, `seed` |
| `parked_car` | `model` |
| `sound` | `event`, `radius` |

### The scenery of a base track

The track's own trees, barriers, stands and signs can be picked like the map's
own things. The same rules hold in the editor (`src/edit/scenery.rs`) and in the
builder (`src/map/scenery.rs`).

| | |
|---|---|
| `removed`: `"<mesh path> @ x y z"` | the thing of that mesh which stands there (within 16 cm) is left out |
| object `scenery` | one of them, moved or copied: `mesh`, `was` (where the track has it), `pivot` (the point it is held by), `yaw0` (its turn then), `scale`, `many` (one of many of its mesh: only those can be copied); `pos` and `yaw` say where it is now. It keeps its collider and distances |
| object `clear_area` | `points`; takes away what the track has inside: `plants`, `things`, `people`; `walls` opens the invisible walls there. A mesh of its own goes only when it lies wholly inside; what is driven on always stays |

Roads on a base track are laid along its ground (`curve.rs` `lay`), 4 cm over it
and leaning with it: the track's ground cannot be shaped. Where a point is
lifted by more than 1.2 m, or between two points marked `bridge`, the road stays
up on pillars.

### Fields the editor adds

All optional; what does not know them loses nothing.

| where | field | meaning |
|---|---|---|
| junction | `through` | `[[road, point number]]`: roads that run on through the crossing, by the point of theirs that lies in it. `ends` holds only real ends (`start`, `end`) and may be empty where two roads cross |
| prop | `float` | true: held in the air on purpose, not set on the ground |
| any object | `from_track` | the scene entity of the base track it was made from (its name is in `removed`) |
| tv_camera | `fixed` | true: `from` / `to` were set by hand; else the editor shares the lap out between the cameras of a set |
| crowd | `look` | [x,y,z] the people look at |
| top level | `origin` | {lat, lon, height}: the place on earth of x = 0, z = 0, and how high level 0 is over the sea; +x is east, -z is north |
| road | `kerbs` | "own": a race track whose kerbs are only where a point's `left` / `right` says "kerb", not in every bend |
| prop | `strewn` | true: came from the brush (which takes only those away again) |
| road | `source` | "osm": came from an OpenStreetMap file |
| road point | `bridge` | true: the road is a bridge from here to the next such point |
| top level | `sea_level` | metres: water at that height round an island |

Positions may lie a little off the built ground: things within 1.5 m of it are
set on it. The curve of a road is `curve.rs`, the same file in the editor and
the builder. Rows of things: see `about` in library.json.

### Asset library

Our own shapes, made by code in the builder (`src/map/library.rs`) so nothing is
copied: barriers (armco, concrete, tyre wall), fence, kerbs, cones, signs,
marshal post, pit wall, garage, grandstand, house, shed, tower block, lamp, tree, bush,
rock, bridge, tunnel, petrol station, billboard. The builder writes a preview
form (`library.json`: id, name, group, size, triangles + colours) that the
editor draws; the project names assets by id. A map maker can add their own
`.obj`/`.glb` files in `assets\`.

Where the game is installed the builder adds 256 of the game's own things
(ids `game_...`: barriers, start lights, pit gear, tents, vehicles, rocks). The
project holds only the id, the built track names the game's mesh; the light
shapes for the editor are read from the installed game.

## Milestones

1. **Change a map you have.** Open an installed mod track; move, add and delete pit
   and grid places, free roam places, lines, zones, TV and flyover cameras, props and lights;
   Build makes a new track; drives in evoview and in the game.
2. **Draw roads.** New map from nothing: ground sculpting and painting, roads as
   curves with width, banking and kerbs, crossings; the ground follows the road.
   Racing line for the AI, start line and pits placed by themselves.
3. **Free roam.** Places to start from, traffic lanes from the roads, parked cars, people,
   petrol stations; one click to host it.
4. **Nice to have.** Bridges and tunnels, importing real places from height data and open
   street maps, importing `.obj`/`.glb`, templates (small circuit, touge, drift
   lot, city block, island), sharing a map.

## How each part is proven

- Editor: a scripted session (`--edit-script`) that places every kind, undoes, saves,
  loads and compares; screenshots of every tool.
- Builder: example projects for each kind; `aceconv validate`; evoview loads the
  result with no missing files, the AI laps it, nothing falls through the ground.
- Game: loads as single player, as a server and as free roam.

## Starting the editor

`evoview <content.kspkg> --edit <project folder>`

| | |
|---|---|
| `--edit-new <what>` | makes the project when the folder has none: `new`, `circuit`, `touge`, `drift`, `straight`, `island`, or the folder name of an installed track |
| `--edit-name <name>` | the new map's name |
| `--drive-car <car>` | the car Test drives; without it the one picked last (F6, or the car beside Test) |
| `--edit-script <file>` | runs commands unseen and ends; exit code 1 when one failed (`src/edit/script.rs` and `view.rs` list them; `shot x.png` writes a picture into `EVOVIEW_EDIT_SHOTS`) |
| `EVOVIEW_MAP_BUILDER` | the builder: Build runs `<it> map build <project> <out>`, and its library is what can be put down |
| `EVOVIEW_MAP_OUT` | `<out>`; else `build` in the project |
| `EVOVIEW_MAP_PROJECTS` | the folder for maps opened from an .acemap by `--edit <file.acemap>`; else `evoview maps` beside the file |
| `EVOVIEW_MAP_TRACKS` | the folder of the installed tracks: a map opened from an .acemap takes none of their ids |
| `EVOVIEW_ACECM` | ACECM's address for the editor, `http://127.0.0.1:<port>/<path>`: see below |
| `EVOVIEW_MAP_LIBRARY` | a library.json to use instead of the builder's |
| `EVOVIEW_EDIT_LOOK=0` | the editor's own drawing only, never the builder's (see "The map as the game shows it") |

## What keeps a map safe

- The files of a map are written beside the old ones first (`*.new`) and take
  their places together: a full disk or a crash leaves the old map whole.
- `backup\<seconds since 1970>\` holds older versions, only whole ones: the
  newest 12, and of older ones the last of each day, 14 days. "Older versions"
  in the F1 window lists them; taking one is a step that Ctrl+Z takes back.
- `autosave\` holds changes that are not saved, every 30 seconds and before
  each test drive. The next start offers them.
- Changes somebody does not want ("Do not save", "The saved map") go to the
  older versions.
- A `map.json` that cannot be read is kept as `backup\damaged_<time>\`, and the
  newest version that can be read opens. Parts nobody can read are told, and
  the file as it was is kept. A map of a newer editor is refused and left alone.
- A `map.json` that another program wrote meanwhile is kept before it is
  written over.
- `editor.lock` is there while an editor has the map open; a second one says so
  and ends.
- When the folder cannot be written, a copy goes to
  `%APPDATA%\evoview\rescued\`, and the window says where.

## Real places

"Bring in a real place..." (in the Ground and Road tools), or a file dropped on
the window. Nothing is fetched: the files come from the disk.

| file | |
|---|---|
| `.tif` | GeoTIFF: 8, 16, 32 bit, whole or decimal, plain, LZW, deflate, PackBits; degrees, UTM or web map metres are understood, other systems count as metres without a place |
| `.asc`, `.hgt` | ESRI grids, SRTM squares (the name says where) |
| `.png`, `.r16`, `.raw` | grey: how wide, how low and how high it is, is asked |
| `.osm` | OpenStreetMap's own export: roads with width, lanes, surface, speed, crossings, bridges; houses; woods; lakes, rivers, streams |

Where both a height map and the roads know their place they fit together. The
land is best brought in first: roads are then laid over it, no steeper than 15 %,
as high as each other where they meet, and bridges over what they cross.
The project folder also gets `preview.png` (640 x 360) after a save.

A height map is often drawn finer than it was measured. `grain` (metres, in
map.json's `origin`) says how far apart its heights really are: a road then
follows the run of the land over six times that to both sides, not each height
(the Col de Turini went up 153 m on its way down with heights 30 m apart, now
51). A coast in the `.osm` file sets the level of the sea.

`evoview <content.kspkg> --edit <project> --edit-make <script>` runs commands
of `script.rs` without a window, saves and ends. ACECM makes maps of real
places with it: it fetches both files, then `land`, `osm` and `settle <country>`
(the side of the road, up to eight start places named after their streets).

Water in the `.osm` file (`src/edit/waters.rs`): areas (`natural=water`,
`waterway=riverbank`, `landuse=reservoir`, also ones made of several ways, with
islands) and the lines of streams, rivers and canals that have no area. Areas
that share an edge are one. What falls dry, runs in a pipe or is smaller than
80 m2 is left out, as are ditches, streams under 60 m, and a stream where the
height map has no valley for it (its channel would be more than 3 m deep). At
most 150 areas and 15 km of streams come in. Roads are laid over the water: a
bridge 3 m over it, any other road beside it or across it on a bank. A stream
gives way first: it is cut lower where a road crosses it. No house is put
into it.

Its level comes from the height map, which is rough over water: a lake stands
where most of it is drawn, but not over the lowest places of its shore. A river
is as high as the lower part of the land drawn in it, every 40 m along its
course, and then made to fall all the way. The lines in the file say which way;
without one, the land does.

## Water

The land is never stored with its waters in it: `src/edit/water.rs`, the same
file in the editor and in the builder (`src/map/water.rs`), cuts them into it.

- `water`: `points` is the shore, `holes` the shores of islands (a list of
  lists). `course` is a list of [x, y, z], and its y are the water's level: one
  point for a lake, a line from the higher end down for a river. At each place
  the nearest part of the course counts, and one that goes uphill is read as
  level from there on. Without a course the lowest of `points` is the level.
  The y of `points` and `holes` mean nothing else. `deep`: metres of water
  a few metres from the shore (1.8 when it is not given), three times that in
  the middle of a wide one.
- `stream`: a channel `width` m wide (3) and `deep` m deep (0.5) along `points`.
- The ground inside is the bed, a slope one can drive out of again. Beside it
  the land is cut back to a bank, or raised to a small dyke where it is lower
  than the water.
- Roads and the level ground under houses are laid over that: a road across a
  river without a bridge gets a bank. A road that lies lower than the water
  stays dry, and the builder and "Check my map" say so.
- The water is a sheet one sees, as the sea round an island is. Cars drive
  through it on the bed (sand: slow); nothing stops them and nobody swims.
- Water that reaches the map's edge goes on for some hundred metres beyond it.
- Only maps with ground of their own have water (not ones based on a track).
  An older editor keeps both kinds and does not show them; an older builder
  leaves them out.

## The map as the game shows it

`src/edit/look.rs`. The editor's own drawing is quick and simple. What the game gets is
the builder's, so that is what is shown:

1. The map has not changed for 0.7 s: its state goes to a folder of its own in the
   temporary files (nothing of the project is touched), and `EVOVIEW_MAP_BUILDER` runs
   `map build <map> <out> --look` with half the processors, below everything else.
   `--look` leaves out what only the game needs (menu pictures, the map page, colliders
   under the ground). For a map based on a track it makes only what the map adds.
2. A thread loads the result as any track and puts it on the graphics card.
3. render.rs takes it into the scene in one frame, after the car's meshes and materials;
   the one before goes.

What was changed since then is marked in a mask of 1024 x 1024 squares (`Mask`). There the
look's things are left out (`Culler::leave_out`), its ground and roads are cut out by the
pixel (edit.wgsl), and the editor draws its own. Things of the library that stand there
are drawn by spare copies of the look's own meshes (`stand_ins`, by the builder's
`ui\look.json`), so a moved house stays a house.

Whatever decides where something stands has to be the same rule in both: `curve.rs`, the
rows and the woods (`things.rs`, the builder's `props.rs`, with the same numbers in the
tests of both).

Scripts draw the simple way; `gamelook on`, then `until gamelook`, shows the look.

## Testing and checking

- Test (F5) drives the map as it is, with the traffic it will have: the lanes
  come from the builder's own rules (`src/edit/lanes/traffic.rs` is its
  `src/map/traffic.rs`; take it over again when that changes), the cars from
  evoview's traffic. `EVOVIEW_TRAFFIC=0` starts without (and a little faster).
- "Check my map" lists what would not work once built, each line with a jump to
  the place. Build shows it first when something is wrong.
- What the editor remembers of a person (favourite things, that the first steps
  were seen) is in `%APPDATA%\evoview\editor.json`.

## From the editor into the game

Build saves, checks, runs the builder and then, when ACECM started the editor
and gave its address in `EVOVIEW_ACECM`, hands the track over. All of it is
JSON over HTTP on this PC (the editor speaks to no other). An answer has `ok`
(true or false) and `message`, words for the map maker; other fields are extra.

| request | body | what it is to do |
|---|---|---|
| `POST <address>/built` | `id`, `name`, `project` (folder), `dir` (the built track) | put the track into the game's mods; `game`: true in the answer when the game is open |
| `POST <address>/drive` | `id` | start the game with that track, or say in `message` what to press when it is open |
| `POST <address>/share` | `id`, `name`, `dir` (the built track) | pack the built track as an .acemod and answer with `file`, its whole path; up to ten minutes |
| `POST <address>/cars` | `{}` | the cars there are to test drive: `cars`: [{`id`, `name`, `mod`, `ac1`}]; without it the game's own are listed |
| `GET <address>/state` | | `game`: true when the game is open (not used yet) |

`built` may take up to two minutes, `drive` one; the editor goes on meanwhile.
A 404 reads as "this ACECM is older".

## A map as one file (.acemap)

"Share", "Pack the project". An ordinary zip with `map.json`, `terrain.f32`,
`terrain.u8`, `preview.png` and the map maker's own shapes in `assets/`
(obj, mtl, glb, gltf, bin, png, jpg, tga). Backups, the built track, other
files and anything of the game's stay out; paths of the PC it was made on are
cut to the file's name (in the map, in obj, mtl, gltf and glb), and pictures
lose what a camera or a program wrote beside them.

It opens when it is dropped on ACECM's window or on the editor's (as a new map beside the one
that is open; the editor starts again with it), or with
`--edit <file.acemap>`, which is what a double click should run. Only those
names are unpacked, into a new folder, and it has to be a map that can be read.
It gets an `id` no map there and no installed track has, so that it never takes the place of another
map in the game; `packed` in map.json says which file it came from, and the
same file opens the same folder again.

## Life

`person`, `crowd` and `parked_car` are shown as the game's own figures and
cars, a crowd standing exactly as the builder stands it (the same dice,
`src/edit/figures.rs`).

One kind is new and wants the builder: **`figure`** - one of the game's meshes
that moves by itself, put down as it is.

| field | |
|---|---|
| `pos`, `yaw` | where; not to be put on the ground again (birds are in the air) |
| `mesh` | the mesh, `content\characters\...`, an ISMesh without a collider as people are |
| `scale` | its size (the game's own tracks have the cows at 0.41) |
| `what` | the editor's word for it: `cow`, `cow_lying`, `cow_walking`, `deer`, `deer_crossing`, `pigeons`, `tube_man` (older maps may have `bird` and `birds`, which the builder leaves out) |

`herd` (`points`, `what`, `per_100m2`, `seed`) and `walkway` (`points`,
`every`, `seed`) are the editor's: when a map is saved they are spread out into
`figure` and `person` objects, which carry `of`, the id of what they came from.
The builder takes those like any other and leaves `herd` and `walkway` alone;
the editor drops everything with `of` when it reads a map, and makes it anew.

## Bridges and tunnels

Road points `bridge: true` and `tunnel: true`: the stretch between two such
points next to each other is one. Where it really is goes by the land without
the road, as in the builder (`src/edit/spans.rs`): a bridge where the road is
more than 0.9 m over it, a tunnel where 6.7 m of it or more lie over the road.
"To the next point" in a road point's panel marks them; "Bridges, tunnels" in a
road's panel puts them where the land asks for them. An .osm file's bridges and
tunnels come with it.

## Sounds

A `sound` object is one of the game's own sounds at a place: `event`, `radius`
(m), `volume` (1 = as it is). The list to choose from (`src/edit/sounds.rs`) is
what the game's own tracks place, with the radius they give it. When a map is
saved the editor adds what the builder needs to know:

| field | |
|---|---|
| `bank` | the bank the event is in: `environment.bank` or `free_roam.bank` |
| `fade` | true: ZoneSoundData field 24 (use fading) - loud within 0.7 of the radius, gone at it. All of the game's zones of these events have it except the whoosh |

Crowds of 12 people and more and cow herds are heard by themselves: they are
spread out into a `sound` with `of` as well, unless their `heard` is false.
In the editor "Listen from here" plays the map's sounds where one looks from; a
test drive has them too.

## Road paint and sets

Arrows, zebra crossings, stop and give way lines, parking bays and grid boxes
are flat shapes the editor makes in the width they are needed in:
`mark_zebra_70` is a zebra crossing for a road 7.0 m wide. A map that uses them
has them as `assets\mark_*.obj` with `road_paint.mtl`, so the builder needs to
know nothing about them; they are props with `solid` false, `pitch` and `roll`
lying on the road.

A set (`%APPDATA%\evoview\sets\*.json`) is `{"format": "acecm-map-set",
"version": 1, "name", "about", "objects", "roads", "junctions"}`: things as in
map.json round their own middle, every height over the ground there. What was
copied last lies beside it (`editor_copied.json`), so it can be pasted into
another map.

