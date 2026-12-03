# Planetary Gear Simulator

A Rust desktop starter for reimplementing the original planetary gear simulator with GPUI.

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
