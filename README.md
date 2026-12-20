# Traffic simulation for a city-builder game

A multimodal microscopic traffic simulation core in Rust: cars, trucks, buses,
trams, bicycles, e-scooters, pedestrians and rail, with signals, priority
junctions, all-way stops, roundabout gaps, zebra and signal crossings and
transit stops. Models and parameters come from the research in
`docs/research/` (the latest pass wins).

- `src/` — simulation core (`traffic_sim`). See `docs/ARCHITECTURE.md`.
- `data/params.json` — parameter registry (generated from `Params::default()`).
- `crates/traffic-view-api` — renderer-neutral view data; `viewer/` — browser debug viewer.
- `crates/traffic-scenario` — scenario file format (JSON) and loader; `editor/` — browser scenario editor
  (draw roads, place agents, run in the browser). `crates/traffic-wasm` — core as WebAssembly for the editor.

```
cargo test --release --workspace                         # all tests
cargo run --release --example demo -- 300 180 0.5 > demo.jsonl # demo city, all modes
cargo run --release --example manhattan -- 180 900 1 1.0 > midtown.jsonl # Midtown Manhattan, 34th-57th St
cargo run --release --example record -- 600 0.5 > grid.jsonl   # recording for viewer/
cargo run --release --example calibrate                  # saturation-flow sweep
cargo run --release --bin dump_params > data/params.json # after changing defaults
editor/build.sh                                          # then open editor/index.html
cargo run --release -p traffic-scenario --bin scenario -- check scenarios/crossroads.json
```

Same seed, same result: all random decisions are keyed draws.

## License

MIT. See `LICENSE`.
