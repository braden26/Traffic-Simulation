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

**Detailed** (default) is a top-down city look: grass ground, sidewalks with
kerbs, asphalt, red bus lanes, green bike lanes, embedded tram track, lane
markings, stop lines, zebra and signalised crossings, signal heads with lit
lamps, and shaped vehicles (cars in mixed paint colours with glass, head and
tail lights that brighten when braking; trucks with cab and box; buses with
roof units and doors that show when open; trams and trains in car sections;
cyclists and e-scooter riders; walking pedestrians). Below about 1.2 pixels
per metre, agents use the simple debug shapes so a whole city stays readable.
**Markings** selects a white or a yellow (North America) centre line.

Lane markings and stop lines are derived from lane geometry (see the top of
`detailed.js`); the recording has no marking or sign data.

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

## For the simulation core

Depend on `traffic-view-api` by path and implement `ViewSource` (two
read-only methods: `network_view` and `fill_frame_view`). Then write a
recording with `RecordingWriter`. A frame every 0.5 s is enough for the
viewer; it interpolates between frames.
