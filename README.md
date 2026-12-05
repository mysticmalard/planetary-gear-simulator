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

The current view includes animated planetary gears, tooth-count sliders, and manual shaft-speed controls. Gear rotation uses a 1/600 baseline visual scale and is adaptively slowed further when needed to keep the fastest shaft or planet rotation at or below 100 visual RPM; angles are interpolated between fixed simulation steps. This does not change drivetrain physics or the displayed simulation RPM. At 12,000 simulated RPM, a gear therefore appears to rotate at 20 RPM unless another component requires the shared scale to be reduced. In manual mode, two shaft speeds are user-controlled within ±20 RPM and the selected third speed is derived from the planetary gear constraint. Speeds are displayed in RPM and converted to radians internally.

Motor mode has two permanent-magnet DC motor models. Each motor can be enabled, supplied with a signed voltage, and connected directly to the sun, carrier, ring, or disconnected. The model uses SI units and the quasi-static equations `I = (V - Ke * omega) / R` and `torque = Kt * I`; the UI keeps `Kt` and `Ke` equal as required for an ideal motor in SI units. Current therefore includes back-EMF and can become negative during regeneration. Motor shafts use a simplified Coulomb friction model with adjustable breakaway (static) and running (kinetic) friction torques; defaults are illustrative (0.02 Nm static and 0.01 Nm kinetic). The simulation uses a fixed 1/120-second step and estimates gear inertia from steel gear bodies with a 10 mm face width and a simplified 2 mm carrier plate. Other motor defaults are illustrative (12 V, 2 ohm, 0.05 Nm/A, 0.0001 kg m^2 rotor inertia); tune them to match a real motor. Armature inductance, external loads, clutches, and connector ratios are not modeled.

Vehicle mode uses a separate simplified race-engine model with accelerator and brake controls. A shaft-layout dropdown assigns the engine, wheel output, and MG1/flywheel to the three planetary members; a mechanical flywheel inertia is coupled to the MG1 shaft, with stored kinetic energy calculated as `0.5 * inertia * angular_speed^2`. A separate high-power DC MG2 drives the selected wheel-output shaft. MG2 uses the back-EMF/current/torque equations with vehicle-scale voltage and winding values, plus adjustable torque and power caps. The electrical energy store supports MG2 assist and regeneration from MG1 and MG2, independently of the flywheel's mechanical energy. The Vehicle-mode dashboard displays battery charge and power, flywheel energy, vehicle speed, and engine RPM. Flywheel inertia and all vehicle defaults are illustrative, not verified Nissan Formula E or Gran Turismo specifications; flywheel overspeed protection is not modeled. The flywheel dashboard bar uses a 1 MJ reference scale, not a physical capacity. The vehicle model includes editable mass, wheel/tire grip, rolling resistance, aerodynamic drag and downforce. Engine torque, power, and redline are adjustable. This is a longitudinal model; it does not simulate gear changes, cornering, suspension, detailed tire slip, or battery thermal/electrical behavior.

Nissan FE mode is a separate, 2019-inspired all-electric twin-motor model based on the [Driver61 article about Nissan's flywheel drivetrain](https://driver61.com/motorsport-engineering/canopy-simulations/). Two motor shafts and the wheel-output shaft occupy the three planetary members and remain mechanically connected; no clutch is modeled. The default layout is traction motor on the sun, flywheel motor/rotor on the ring, and wheel output on the carrier, with a selector for the other shaft permutations. Stored flywheel energy is the second motor's rotor kinetic energy. During acceleration, the flywheel is deployed first once it holds more than 1 kJ; below that threshold, battery-powered traction provides the drive while the flywheel motor controls its shaft reaction and adds a small speed-opposing back-torque (5% of its maximum torque, scaled by throttle) to bias load toward the wheels. Nissan braking is regenerative only: the traction motor charges the battery up to 250 kW, with the flywheel motor absorbing remaining braking power when the battery cannot accept it, subject to flywheel motor limits and capacity. There is no mechanical-brake fallback; if both stores are full, only passive drag and rolling resistance slow the vehicle. A simplified speed governor limits flywheel energy to its configured capacity. The Nissan-mode dashboard shows battery charge/power, flywheel energy/speed, vehicle speed, and motor speeds. The 54 kWh battery, 1 MJ flywheel capacity, motor limits, mass, and aerodynamic values are illustrative model inputs, not verified Nissan hardware specifications. The model omits detailed electrical losses, motor thermal behavior, exact Nissan gear ratios, and validation against factory telemetry.

In Vehicle and Nissan FE modes, hold `W` or `Up Arrow` to accelerate and hold `S`, `Down Arrow`, or `Space` to brake. Braking takes priority when both pedals are held, and the pedals return to zero when the keys are released.

## License

This project is licensed under GNU GPL version 3 only; see [COPYING](./COPYING). Copyright (C) 2026 MysticMalard. Third-party components retain their own licenses; see [THIRD_PARTY_NOTICES](./THIRD_PARTY_NOTICES).
