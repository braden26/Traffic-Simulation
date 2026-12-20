# Scenario editor

A browser tool to build test scenarios for the traffic simulation: draw
roads and junctions, set signals and crossings, and add cars, bicycles,
pedestrians, bus and tram lines and metro lines. **Run** simulates the
scenario with the real core (compiled to WebAssembly) and plays the result in
the debug viewer (`../viewer/`), in the same page.

No server and no install: it works from `file://`, also on a phone.

## Start

```
rustup target add wasm32-unknown-unknown   # once
editor/build.sh                             # builds editor/sim-wasm.js (about 0.8 MB)
```

Then open `editor/index.html`. Without `sim-wasm.js` you can still draw and
save, but the editor cannot check or run. Rebuild after a change to the core.

## Tools

| Tool | Key | Use |
|---|---|---|
| Select | V | Select an object to edit it in the side panel. Drag nodes, bend points, vehicles and walking end points. Drag empty space to pan. Del deletes. |
| Road | R | Pick the road type (lanes, speed, sidewalk) first; change lanes later in the side panel. Two drawing modes (G switches them): **Grid snap**: each click is a node on the 5 m grid. Roads show snap dots every few cells (set "Road snap every", default 4 cells = 20 m); a click on a dot makes a junction there. **Free form**: no grid. Drag to draw a curved road, or click to start, click empty ground for curve points, and click a node or road (or press Enter) to end it. In both modes a click on a node joins it. After each street the tool stops building: drag to move the camera, then click a node (or empty ground) to start the next street. In free form, a drag that starts on a node or road draws a curved street; a drag on empty ground moves the camera. Esc cancels a street. |
| Vehicle | C | Click a lane to place a vehicle at time 0 (front at the click point). Set its destination in the side panel. |
| Flow | D | Click the lanes where vehicles enter, then the lanes where they leave. **Add flows between all road ends** makes demand for the whole network in one click. |
| Walk | P | Click a start and an end point near sidewalks. Points snap to the nearest sidewalk end within 40 m. |
| Stop | S | Click a lane that buses or trams use. |
| Line | L | Click the road sides of the route in order; gaps fill with the shortest path. Enter finishes. Stops on the route are added in order. The last stop is the terminus (passengers only get off). |
| Rail | M | Click the points of a metro line; Enter finishes. Trains run out to the last point and back on a second track. |
| Station | T | Click a rail line to add a station. |

F fits the view, Ctrl+Z / Ctrl+Y undo and redo, Ctrl+S saves. The editor
keeps your work in the browser between visits. **Show built lanes** draws the
lanes, junction paths and sidewalks exactly as the core builds them.

## Check

After each change the core checks the scenario in a background worker, so
you can keep drawing while a check runs (a check of a 30 x 30 block grid
takes about 8 s; nearly all of it is the core network build). A check that
is out of date when it ends is dropped. Problems show in the side
panel with the field they refer to (for example `flows[2].class`); click one
to select the object. Errors (red) stop a run; warnings (yellow) do not. The
checks include unknown references, lanes that do not allow a class, routes
that do not exist, stops off a line route, pedestrians with no sidewalk
nearby, placed vehicles that overlap, and roads too short for their
junctions.

## Files

**Save** downloads a scenario file (JSON). The format is documented in
`crates/traffic-scenario/src/format.rs`. Examples are in `scenarios/`;
`editor/examples.js` is generated from them:

```
cargo run -p traffic-scenario --bin scenario -- examples-js scenarios > editor/examples.js
```

The same files work from the command line:

```
cargo run --release -p traffic-scenario --bin scenario -- check my.json
cargo run --release -p traffic-scenario --bin scenario -- run my.json out.jsonl   # recording for viewer/
cargo run --release -p traffic-scenario --bin scenario -- summary my.json         # totals as JSON
```

In Rust: `traffic_scenario::load(&traffic_scenario::parse(&text)?, Params::default())`.

## Known limits

- Right-hand traffic only (the core default).
- Junction plans are automatic: signal phases come from `signals::auto_plan`,
  lane connections from the network builder. There is no manual lane
  connection or phase editor yet.
- Roundabouts: set the node control to roundabout and give the circulating
  roads a higher priority; there is no roundabout drawing tool yet.
- Trucks longer than 8 m sweep outside their lane on tight turns (a core
  limit); the check warns about truck flows.
