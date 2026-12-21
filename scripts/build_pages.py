#!/usr/bin/env python3
"""Build the two live demo pages (demonstration city and Midtown Manhattan).

Each page runs the simulation core in the browser (crates/traffic-live as
WebAssembly) and shows it with the repository's viewer (viewer/viewer.js,
viewer/detailed.js), so viewer fixes reach the pages on each build.

    python3 scripts/build_pages.py [out_dir]      (default: target/pages)

writes out_dir/demo/ and out_dir/midtown/, each with index.html, live.js,
live-wasm.js, viewer.js and detailed.js. Needs the Rust target once:
rustup target add wasm32-unknown-unknown
"""
import base64
import html
import json
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

MARK_INTL_FIRST = '<option value="intl" selected>white centre (international)</option>\n      <option value="us">yellow centre (US)</option>'
MARK_US_FIRST = '<option value="us" selected>US (MUTCD, mph)</option>\n      <option value="intl">international (km/h)</option>'

PAGES = {
    "demo": {
        "title": "Traffic simulation demo",
        "search": (
            "A live traffic simulation of a small city of 4 by 3 blocks that runs in the browser, with a slider for the "
            "amount of traffic. Cars with varied speeds, bicycles, e-scooters, buses, trams, a subway and pedestrians "
            "move through signals, all-way stops, zebra crossings, a roundabout and a freeway with ramps and a bridge. "
            "Live statistics and charts show vehicles and speeds; it looks like a top-down city-builder traffic view."
        ),
        "intro": (
            "The simulation core runs live in this page. A city of 4 × 3 blocks: a signalised main road with bus line 10, "
            "tram line T1, all-way stops with zebra crossings, a T junction with a stop sign, a street at 30°, a Y junction, "
            "a roundabout (east), and a freeway in the north with ramps each way to a street that crosses it on a bridge. "
            "Subway M1 runs under the main road (faded). Move the Traffic slider: new trips follow at once, and queues "
            "grow or clear over the next minutes. Each driver has an own desired speed: about 58 % of drivers want to go "
            "faster than the limit, as speed surveys on US arterials show. Time of day makes the demand follow a "
            "24-hour pattern (traffic into Manhattan): low at night, peaks at 8:00 and 17:00. "
            "Incident: block a lane or close a street with a tap, and see the queue grow and drivers go around. "
            "Streets off the screen run in a fast queue model (the same capacity and speeds). "
            "Pick up: tap a car, bicycle or person to lift it out of the traffic, then tap a street to put it down. "
            "Speed limit: choose a limit and tap a street to make a slow zone. Delay map: colours each street by how fast its traffic moves. "
            "Weather: rain and snow slow the drivers and lower the capacity (FHWA values); at night, headlights light the streets. "
            "The scrub bar goes back over the last 5 minutes. Drag to move "
            "the map, pinch or use + and − to zoom, tap a road user to follow it: a card shows its trip and a blue line the way it goes."
        ),
        "markings": MARK_INTL_FIRST,
        "config": {
            "scenario": 0,
            "name": "demo city",
            "units": "kmh",
            "warmUp": 180,
            "maxScale": 2.5,
            "presets": [
                {"id": "light", "label": "Light", "scale": 0.4, "info": "Light: 0.4 × normal demand"},
                {"id": "normal", "label": "Normal", "scale": 1.0,
                 "info": "Normal: 300 vehicles/h into each end of the main road, 70 into each other street, 900 each way on the freeway"},
                {"id": "busy", "label": "Busy", "scale": 1.6, "info": "Busy: 1.6 × normal demand"},
                {"id": "rush", "label": "Rush hour", "scale": 2.2, "info": "Rush hour: 2.2 × normal demand; queues grow in the streets"},
            ],
        },
    },
    "midtown": {
        "title": "Midtown Manhattan traffic simulation",
        "search": (
            "A live traffic simulation of Midtown Manhattan, river to river from 34th to 57th Street, that runs in the "
            "browser, with a slider for the amount of traffic. Cars with varied speeds, bicycles, e-scooters, buses, "
            "subway trains and pedestrians move on the one-way street grid with protected bike lanes and 90 s signals. "
            "Live statistics and charts show vehicles and speeds, like a top-down city-builder traffic view."
        ),
        "intro": (
            "The simulation core runs live in this page. River to river, 34th St to 57th St (12th Ave to 1st Ave): 410 "
            "junctions with the real one-way streets, lane counts and protected bike lanes from NYC open data, Broadway, "
            "the Park Avenue Viaduct around Grand Central, the Lincoln and Queens-Midtown tunnel approaches, 90 s signals "
            "with no turn on red, seven bus lines and four subway lines (faded). The page first simulates 10 minutes of "
            "traffic (a few seconds). Move the Traffic slider: new trips follow at once. At 1.4 × and more, the demand "
            "is more than the grid can carry and queues grow. Time of day makes the demand follow the 24-hour pattern "
            "of traffic into Manhattan (NYC DOT counts): the evening peak is 1.4 × the midday demand. Each driver has "
            "an own desired speed. Incident: block a lane or close a street with a tap. The scrub bar goes back over "
            "the last 5 minutes. When you zoom in, the streets off the screen run in a fast queue model (the same "
            "capacity and speeds), so the page runs about two times faster. Pick up: tap a car, bicycle or person to "
            "lift it out of the traffic, then tap a street to put it down. Trucks are about 5 % of the traffic, and "
            "some double-park for a delivery (about 10 minutes, some much longer). Speed limit: choose a limit and tap a "
            "street to make a slow zone. Delay map: colours each street by how fast its traffic moves. Weather: rain lowers the "
            "capacity by about 10 %, snow by about 15 % (FHWA values); at night, headlights light the streets. Tap a road user to follow it: a card "
            "shows its trip and a blue line the way it goes. A computer is "
            "best: at 1 × demand 3,000 to 4,000 road users move at once."
        ),
        "markings": MARK_US_FIRST,
        "config": {
            "scenario": 1,
            "name": "Midtown Manhattan",
            "units": "mph",
            "warmUp": 600,
            "maxScale": 1.5,
            "view": None,
            "presets": [
                {"id": "light", "label": "Light", "scale": 0.4, "info": "Light: 0.4 × normal demand"},
                {"id": "moderate", "label": "Moderate", "scale": 0.7, "info": "Moderate: 0.7 × normal demand"},
                {"id": "normal", "label": "Normal", "scale": 1.0,
                 "info": "Normal weekday midday: 800 vehicles/h from the Lincoln Tunnel, 600 from the Queens-Midtown Tunnel"},
                {"id": "rush", "label": "Rush hour", "scale": 1.2, "info": "Rush hour: 1.2 × normal demand; queues grow on the avenues"},
            ],
        },
    },
}


def build_wasm():
    subprocess.run(
        ["cargo", "build", "--release", "--target", "wasm32-unknown-unknown", "-p", "traffic-live",
         "--config", "profile.release.debug=0", "--config", "profile.release.strip=true"],
        cwd=ROOT, check=True)
    target = os.environ.get("CARGO_TARGET_DIR", os.path.join(ROOT, "target"))
    with open(os.path.join(target, "wasm32-unknown-unknown", "release", "traffic_live.wasm"), "rb") as f:
        return f.read()


def main():
    out = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "target", "pages"))
    wasm = build_wasm()
    wasm_js = ("// Generated by scripts/build_pages.py from crates/traffic-live. Do not edit.\n"
               "window.TRAFFIC_LIVE_WASM_BASE64 = \"" + base64.b64encode(wasm).decode() + "\";\n")
    with open(os.path.join(ROOT, "pages", "live.html"), encoding="utf-8") as f:
        template = f.read()
    for name, p in PAGES.items():
        d = os.path.join(out, name)
        os.makedirs(d, exist_ok=True)
        cfg = json.dumps(p["config"], ensure_ascii=False).replace("</", "<\\/")
        page = (template.replace("{{TITLE}}", html.escape(p["title"]))
                .replace("{{SEARCH}}", html.escape(p["search"]))
                .replace("{{INTRO}}", html.escape(p["intro"]))
                .replace("{{MARKINGS}}", p["markings"])
                .replace("{{CONFIG}}", cfg))
        assert "{{" not in page, "unfilled placeholder in " + name
        with open(os.path.join(d, "index.html"), "w", encoding="utf-8") as f:
            f.write(page)
        with open(os.path.join(d, "live-wasm.js"), "w", encoding="utf-8") as f:
            f.write(wasm_js)
        shutil.copy(os.path.join(ROOT, "pages", "live.js"), d)
        for v in ("viewer.js", "detailed.js"):
            shutil.copy(os.path.join(ROOT, "viewer", v), d)
        print(f"wrote {d}: " + ", ".join(f"{x} {os.path.getsize(os.path.join(d, x)) // 1024} KiB" for x in sorted(os.listdir(d))))


if __name__ == "__main__":
    main()
