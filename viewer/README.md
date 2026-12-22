# Traffic debug viewer

A basic 2D view for the traffic simulation. It is a debug tool, not the game
graphics. It is separate from the simulation core: it only reads a recording
file, so a game engine can replace it later without changes to the core.

## Parts

| Part | Path | What it does |
|---|---|---|
| View data crate | `crates/traffic-view-api` | Plain Rust data types (`NetworkView`, `FrameView`, `AgentView`) that the core fills from its state. Writes and reads recordings. Has an overlap check (`find_overlaps`) that tests in the core can use. |
| Viewer | `viewer/index.html`, `viewer/viewer.js`, `viewer/detailed.js` | Browser page. No build step, no dependencies, works from `file://`. |
| Test recording | `crates/traffic-view-api/examples/demo_recording.rs` | Writes a **synthetic** recording (one signalised crossroads, cars, trucks, buses, bikes, pedestrians, a tram and a subway train). Its motion rules are crude on purpose and are **not** the simulation model. |

## Use

1. Make a recording. Until the core exports frames, use the test recording:
   ```
   cd crates/traffic-view-api
   cargo run --release --example demo_recording -- 120 0.5 > demo.jsonl
   ```
   (arguments: duration in seconds, seconds between frames)

   With the simulation core, use its `record` example (a 3 x 3 signal grid):
   `cargo run --release --example record -- 600 0.5 > grid.jsonl`
2. Open `viewer/index.html` in a browser. Drop `demo.jsonl` on the page, or
   click **Open**. When the page is served over HTTP, `index.html?src=demo.jsonl`
   also works.

Controls: <kbd>Space</kbd> play/pause, <kbd>,</kbd> / <kbd>.</kbd> step one
frame, <kbd>F</kbd> fit, <kbd>C</kbd> colour by kind or speed, mouse wheel
zoom, drag pan, click an agent to follow it, <kbd>Esc</kbd> stop following.
On a touch screen, drag with one finger to pan, pinch to zoom, and tap an
agent to follow it. Hover an agent to see its speed, lane, position along the lane, load and flags.

## Styles

**Detailed** (default) is a top-down city look. Below about 1.2 pixels per
metre, agents use the simple debug shapes so a whole city stays readable.
Below 2 pixels per metre, a signal is one dot in the colour of the lit lamp,
and below 1.5 buildings are plain footprints.

The parts that do not move (ground, roads, buildings, signs, bridges) are kept
as pictures and drawn again only when the zoom or an option changes, or after
a long pan. Anything new in `drawNetwork` or `drawUpper` must not depend on
the time or the frame. `drawSignals`, `drawAgent` and `drawCrossingGates` run
for each frame and skip what is off the screen.

- Street: grass, sidewalks with kerbs, asphalt, red bus lanes, green bike
  lanes, embedded tram track, street trees, street lights, bus shelters.
- Markings: lane lines, edge lines, centre lines, wide lines at bus and bike
  lanes, stop bars, yield lines (triangles), continental (zebra) crossings,
  signalised crossings, lane-use arrows, BUS ONLY words, bike lane symbols.
- Signs: STOP, ALL WAY plaque, YIELD, SPEED LIMIT, DO NOT ENTER, pedestrian
  crossing. A sign face is true size, but never smaller than 18 pixels.
- Signal heads: 3-lamp vehicle heads; pedestrian heads with a walking person,
  a raised hand, or a flashing hand.
- Vehicles: compact cars, sedans, wagons, SUVs and pickups (body type from
  length), with brake lights and turn signals; rigid trucks and tractors with
  semi-trailers; buses and articulated buses with doors on the kerb side;
  trams and trains in car sections; cyclists and e-scooter riders.
- People: walking adults, children, people with bags, with prams, and in
  wheelchairs.
- Structures (from lane `elevation`): bridges (deck, parapets, shadow),
  embankments (earth slopes with hatching), cuttings with retaining walls,
  tunnel portals, grade labels with an uphill arrow. Agents on a bridge are
  drawn above the agents below it.
- Railways at ground level or on bridges: ballast, sleepers, rails; level
  crossings with crossing panels, gates and flashing lights (down when a
  train is near), crossbucks, stop lines and RXR markings; station
  platforms with a tactile edge and a canopy. Subway stations get a stair
  entrance beside the nearest sidewalk.
- Buildings (network `buildings`): houses with gable or hip roofs, shops
  with awnings, apartments, offices, industry, civic buildings, stations,
  car parks and parking garages, with shadows. Where the recording has no
  buildings, decorative ones are placed along the sidewalks.

**Markings** selects the region style:

- **US** (default): US MUTCD 11th edition (2023). Double yellow centre line,
  yellow left edge on one-way and divided roads, white lane lines 10 ft
  long with 30 ft gaps, signs in mph.
- **International**: white lines, Vienna-convention signs, km/h.

**Trees, lights, shelters, varied people** turns the decoration on or off.
The simulation does not model these things.

Markings are derived from lane geometry, the connector `turn` field, signal
heads and the network `signs` (see the top of `detailed.js`).

`viewer/assets.html` shows every asset at true scale and in each state. It
uses the synthetic street in `viewer/assets-scene.js`.
`node viewer/test/detailed.test.js` checks what `detailed.js` derives from
that street (no dependencies; CI runs it). `node viewer/test/layers.test.js`
checks when the fixed pictures are drawn again and the simple zoomed-out shapes.

**Debug** is the plain style: flat colours by lane and agent kind.

Pages that embed `viewer.js` may leave out any control; missing controls use
their default values. Load `detailed.js` before `viewer.js` to get the
detailed style; without it the viewer uses the debug style.

`detailed.js` only draws. It reads the same recording and has no effect on
the checks.

## What the view shows

- Lanes by kind: road, bus lane, bike lane, sidewalk, crosswalk (stripes),
  tram (two rails), rail/subway (dashed rails). Arrows show lane direction.
- Junction areas, transit stops (B bus, T tram, R rail, U subway), signal
  heads (circle = vehicle, square = pedestrian) in their current state.
- Agents as footprint rectangles (pedestrians as circles) with a front mark.
  Red rear dots = hard braking. Dashed white outline = doors open.
  Underground agents are faded and can be hidden. Junction movement paths
  (connectors) are thin guide lines.
- **Checks:** agents whose footprints overlap get a red ring. "Scan all
  frames" lists every frame with an overlap; click one to jump to it.
  Pedestrian-to-pedestrian overlaps and overlaps between an underground and a
  surface agent are not faults and are not reported (same rules as
  `traffic_view_api::find_overlaps`).

## Recording format (schema version 1)

JSON Lines, UTF-8. Line 1 is `{"type":"network", ...}`, each later line is
`{"type":"frame", "t": <s>, "agents": [...], "signals": [...]}` in time
order. Units are SI. `x` is east, `y` is north, `heading` is radians
counter-clockwise from +x. Agent ids must stay the same for an agent's whole
life, because the viewer interpolates between frames by id. The Rust types in
`crates/traffic-view-api/src/lib.rs` are the reference for every field.

Optional fields (added in schema version 1, old files stay valid):
- `network.signs`: `{id, kind, position, heading, lane, value}`. `kind` is
  `stop`, `all_way_stop`, `yield`, `speed_limit`, `no_entry` or
  `pedestrian_crossing`; an unknown kind reads as `other`. `heading` is the
  travel direction of the traffic that the sign controls. `value` is the
  speed limit in m/s.
- `lane.turn` on connectors: `straight`, `left`, `right` or `u_turn`.
  Without it, the viewer uses the connector geometry.
- `lane.elevation`: height of the lane surface above the local ground at
  each point, metres (negative = below ground). Without it a lane is at
  ground level, except a `rail` lane, which is then a subway (old files).
  Bands: 3 m and more = bridge, 0.5 to 3 m = embankment, -0.5 to -4 m =
  cutting, below -4 m = tunnel.
- `lane.structure`: `bridge` or `tunnel`. Sunken parts of a tunnel lane
  are covered also above 4 m deep. Bridge lanes are drawn by their height.
- `z` on signs, signals and stops: height of the road surface there.
  Items at 0.5 m or more are drawn with the bridge deck; items below
  -4 m (in a tunnel) are not drawn.
- `network.plan_crossings`: points where two roads cross with no junction
  on one level (a network error). The viewer marks each with a red ring.
- `agent.z`: agent height, metres. `find_overlaps` and the viewer scan
  ignore pairs whose `z` differs by `LEVEL_SEPARATION` (2.5 m) or more.
- `network.buildings`: `{id, kind, footprint, height, roof, name}`. `kind`
  is `house`, `shop`, `apartment`, `office`, `industrial`, `civic`,
  `station`, `parking` (or `other`); `roof` is `flat`, `gable` or `hip`.
- Sign kind `railway_crossing` (crossbuck). Where a recording has none, the
  viewer adds them at the level crossings it finds.

## For the simulation core

Depend on `traffic-view-api` by path and implement `ViewSource` (two
read-only methods: `network_view` and `fill_frame_view`). Then write a
recording with `RecordingWriter`. A frame every 0.5 s is enough for the
viewer; it interpolates between frames.
