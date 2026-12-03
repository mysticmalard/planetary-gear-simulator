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

The current view includes static gear drawing and tooth-count sliders with the original solve-for modes. Gear animation and speed controls have not been ported yet.

WGPUI and WGPUI-Component are pinned to compatible repository revisions. On Windows, `cargo check` currently fails inside `wgpu-hal`: it uses Windows API crate 0.62, while its `gpu-allocator` dependency uses 0.57. A direct Windows 0.62 dependency in this app does not unify those transitive versions, so the framework dependency needs an upstream fix or a compatible WGPU revision before the app can build.
