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

The current view is a scaffold; the interactive controls and animated gear drawing have not been ported yet.

WGPUI is pinned to the revision currently referenced by the WGPUI-Component workspace. The component crate is not yet a dependency: its current dependency graph conflicts with WGPUI's ICU version requirements. Also, the current WGPUI revision does not compile on this Windows toolchain because `wgpu-hal` and `gpu-allocator` resolve incompatible Windows API crate versions. Both upstream compatibility issues need resolution before the full app can build with these dependencies.
