# Planetary Gear Simulator

A Rust desktop starter for reimplementing the original planetary gear simulator with WGPUI.

## Run

```powershell
cargo run
```

## Structure

- `src/simulation.rs` holds the planetary gear state.
- `src/geometry.rs` holds gear geometry calculations.
- `src/ui.rs` contains the GPUI view.
- `src/main.rs` starts the application window.

The current view includes animated planetary gears, tooth-count sliders, and manual shaft-speed controls. In manual mode, two shaft speeds are user-controlled within ±20 RPM and the selected third speed is derived from the planetary gear constraint. Speeds are displayed in RPM and converted to radians internally; motion advances in fixed 1/120-second steps. Motor simulation and motor-to-gearbox connections are not implemented yet.

WGPUI and WGPUI-Component are pinned to compatible repository revisions. On Windows, `cargo check` currently fails inside `wgpu-hal`: it uses Windows API crate 0.62, while its `gpu-allocator` dependency uses 0.57. A direct Windows 0.62 dependency in this app does not unify those transitive versions, so the framework dependency needs an upstream fix or a compatible WGPU revision before the app can build.

## License

This project is licensed under GNU GPL version 3 only; see [COPYING](./COPYING). Copyright (C) 2026 MysticMalard. Third-party components retain their own licenses; see [THIRD_PARTY_NOTICES](./THIRD_PARTY_NOTICES).
