# Traffic simulation for a city-builder game

A multimodal microscopic traffic simulation core in Rust: cars, trucks, buses,
trams, bicycles, e-scooters, pedestrians and rail, with signals, priority
junctions, all-way stops, roundabout gaps, zebra and signal crossings and
transit stops. Models and parameters come from the research in
`docs/research/` (the latest pass wins).

- `src/` — simulation core (`traffic_sim`). See `docs/ARCHITECTURE.md`.
- `data/params.json` — parameter registry (generated from `Params::default()`).
- `crates/traffic-view-api` — renderer-neutral view data; `viewer/` — browser debug viewer.

```
cargo test --release --workspace                         # all tests
cargo run --release --example demo -- 300 180 0.5 > demo.jsonl # demo city, all modes
cargo run --release --example record -- 600 0.5 > grid.jsonl   # recording for viewer/
cargo run --release --example calibrate                  # saturation-flow sweep
cargo run --release --bin dump_params > data/params.json # after changing defaults
```

Same seed, same result: all random decisions are keyed draws.

## License

MIT. See `LICENSE`.
