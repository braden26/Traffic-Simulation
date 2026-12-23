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
| Road | R | Pick the road type (lanes, speed, sidewalk) first; change lanes later in the side panel. Two drawing modes (G switches them): **Grid snap**: each click is a node on the 5 m grid. Roads show snap dots every few cells (set "Road snap every", default 4 cells = 20 m); a click on a dot makes a junction there. **Free form**: no grid. Drag to draw a curved road, or click to start, click empty ground for curve points, and click a node or road (or press Enter) to end it. In both modes a click on a node joins it. A street that goes across other streets gets a junction at each of them (where there are 12 m or more to the road ends). After each street the tool stops building: drag to move the camera, then click a node (or empty ground) to start the next street. In free form, a drag that starts on a node or road draws a curved street; a drag on empty ground moves the camera. Esc cancels a street. A street that has only its first click has nothing to finish: Enter, a double-click or another tool also takes that click back (with its node or split). **Level**: a bridge or a tunnel goes over or under other streets without a junction (at least 4.5 m apart). It gets a ramp of 6 % at each end that is on the ground, with a node at the top of each ramp. For a longer bridge, let its new end stay at the height, and start the next street there. The height of each node is in the side panel (Select tool). |
| Roundabout | O | Click a junction: it becomes a roundabout, and flows, stops and lines stay on their streets (vehicles that stand in its area go). Or click a road or empty ground: the new roundabout gets free ends, and a street that you draw to such an end joins it. Set the radius (20 to 80 m) and the number of streets first. The radius grows when the streets need more room. "Room for trucks and buses" makes the parts of the ring long enough for the longest trucks; without it a long truck can stop the traffic on the ring. Where the old junction had crossings, people cross each street on a zebra crossing. The preview is red where there is no room, and the hint says why. |
| Street grid | B | Set the number and size of the blocks, the angle, the street type and the junctions, then click where the middle goes. "Avenue every 3 streets" makes each third street an avenue, with signals. The outer ends are where vehicles come in and go out. Nodes on an old node or street join it, and streets that cross old ones get junctions. |
| Area | A | Drag a box. Then drag inside the box to move what is in it, or copy it (Ctrl+C, then click where the copy goes), delete it (Del), or change the road type, the speed, the junctions or the crossings of all of it. A copy takes flows, vehicles, stops, lines and walks with it when all their roads or points are in the box, and it joins the streets that it meets. In this tool, two fingers or the right mouse button move the camera. |
| Vehicle | C | Click a lane to place a vehicle at time 0 (front at the click point). Set its destination in the side panel. |
| Flow | D | Click the lanes where vehicles enter, then the lanes where they leave. **Add flows between all road ends** makes demand for the whole network in one click; the core leaves out the pairs that have no route. |
| Walk | P | Click a start and an end point near sidewalks. Points snap to the nearest sidewalk end within 40 m. |
| Stop | S | Click a lane that buses or trams use. |
| Line | L | Click the road sides of the route in order; gaps fill with the shortest path. Enter (or Esc) finishes. Stops on the route are added in order; a route that goes round a loop more than once serves its stops on each pass. The last stop is the terminus (passengers only get off, and no passengers wait there). |
| Rail | M | Click the points of a metro line; Enter (or Esc) finishes. Trains run out to the last point and back on a second track. A double-click on a point adds it once. |
| Station | T | Click a rail line to add a station. |

F fits the view, Ctrl+Z / Ctrl+Y undo and redo, Ctrl+S saves. A drag with
the right or middle button moves the camera in every tool. The editor
keeps your work in the browser between visits. **Show built lanes** draws the
lanes, junction paths and sidewalks exactly as the core builds them.

## Run and live run

- **Run** simulates the warm-up and the recording time of the scenario, then
  plays the recording. You can download the recording.
- **Live** simulates while you watch and has no end. The **Traffic** slider
  changes all flows at once (0 to 3 times the scenario; bus, tram and metro
  timetables stay). You can pause, change the speed and go back over the last
  600 frames; **Now** goes to the newest moment. A flow with an end time still
  stops at that time; the others go on for 24 simulated hours. The slider
  does not change the scenario file.

**Junctions** (in the side panel; on a phone, tap **Results**) shows for each
junction, and for each road into it, the vehicles per hour, the mean delay,
the level of service (HCM, A to F) and the longest queue. The worst junction
is first; click one to see it and its roads. A run measures the recording
time; a live run measures the last 10 minutes. A "+" after a queue means that
it filled the road, so the true queue is longer. **Copy table** copies all
values for a spreadsheet. `scenario summary` prints the same values. How they
are measured: `crates/traffic-scenario/src/junctions.rs`.

## Check

After each change the core checks the scenario in a background worker, so
you can keep drawing while a check runs (a check of a 30 x 30 block grid
takes about 2 s; nearly all of it is the core network build). A check that
is out of date when it ends is dropped. Problems show in the side
panel with the field they refer to (for example `flows[2].class`); click one
to select the object. Errors (red) stop a run; warnings (yellow) do not. The
checks include unknown references, lanes that do not allow a class, routes
that do not exist, stops off a line route, pedestrians with no sidewalk
nearby, placed vehicles that overlap, roads too short for their junctions,
two nodes at one place, roads that cross or end on another road without a
junction (their traffic would drive through each other), rail lines that turn back on themselves or cross
(all rail lines are on one level), and flows or trips that start after the
end of the run. While a new check runs, the old problems show dimmed.
Objects with errors show red on the map (bus and tram lines too). A vehicle
or flow with a class that does not exist shows grey; pick a class in the
side panel.

If the core itself fails (a fault in the core, not in the scenario), the
problem list shows "internal error" with the file and line in the core where
it stopped. Please report the scenario file with it.

## Files

**Save** downloads a scenario file (JSON). The format is documented in
`crates/traffic-scenario/src/format.rs`. **Open** fills in the defaults of
the format and refuses a file whose structure is wrong (for example a road
without a `forward` list), with the field in the message; the scenario on
screen stays. Seeds above 2^53 - 1 cannot be kept exactly by the editor. Examples are in `scenarios/`;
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

## Tests

```
node editor/test/editor.test.js      # editor logic in Node (no browser); uses sim-wasm.js when it is built
cargo test -p traffic-scenario       # loader, including 2000 random scenarios that must not panic it or the core
```

The editor test runs `editor.js` with a small stand-in DOM. It edits
scenarios the way the tools do (split, sketch, reverse, delete, flows for
all road ends) and checks the results with the real core. It also checks that
the editor's lane table (classes and widths) matches the core.

## Turn bans

Select a junction (Select tool). The side panel shows the turns from each
road. Push a turn to ban it for motor vehicles, and push it again to permit
it. Bicycles, e-scooters and trams can always make the turn. In the file the
bans are in `turn_bans`: `{ "node", "from", "to" }`.

## Real streets from OpenStreetMap

1. Open <https://www.openstreetmap.org/export>, show the place (about 1 km
   wide) and push Export. An Overpass JSON answer also works.
2. In the editor, push Open (or "Open a map file" in the Scenario panel, or
   drop the file on the page). Undo brings the old scenario back.

`osm.js` reads the file. The editor sends nothing and gets nothing from the
network. It takes the streets for cars with their lanes, one-way rules, speed
limits, cycle lanes, sidewalks, signals, stop signs, crossings, roundabouts,
bridges and tunnels. Where the map does not say, it uses usual values for the
road class. A map draws one junction as many nodes and an avenue as two lines;
the import joins these. If a street is then too short for its junctions, the
import joins more short pieces and tries again, until the check has no error.

Turn bans go to the junctions of the scenario (not those with a way as "via",
those for some hours only, and bans of U-turns, which nobody makes here).

Not used: bus lanes, tram and rail lines, parking, private roads.
Positions can move by some metres. The heights of bridges are not in the map:
the import gives 6 m for each layer, only where two streets cross.

The map data is © OpenStreetMap contributors, under the Open Database License
(ODbL). The import writes this into the name of the scenario. Keep it there
when you give the scenario, or pictures of it, to other people.

## Known limits

- Right-hand traffic only (the core default).
- Junction plans are automatic: signal phases come from `signals::auto_plan`,
  lane connections from the network builder. There is no manual lane
  connection or phase editor yet.
- Roundabouts have one lane on the ring, and no trams. A roundabout is made
  of normal nodes and roads: to take it away, use Undo or delete its nodes.
- Trucks longer than 8 m sweep outside their lane on tight turns (a core
  limit); the check warns about truck flows.
- A road goes at one grade from node to node, and the check refuses more than
  25 %.
- All rail lines are on one level: where two lines (or one line and itself)
  cross, trains that meet overlap. The check warns about crossings.
