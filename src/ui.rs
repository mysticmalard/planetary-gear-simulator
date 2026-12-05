// SPDX-FileCopyrightText: 2026 MysticMalard
// SPDX-License-Identifier: GPL-3.0-only

use std::time::{Duration, Instant};

use gpui::{
    AppContext as _, Context, Entity, FocusHandle, KeyDownEvent, KeyUpEvent, PathBuilder, Pixels,
    Point, Render, Rgba, ScrollHandle, Subscription, Timer, Window, canvas, div, point, prelude::*,
    px, rgb,
};
use wgpui_components::resizable::{h_resizable, resizable_panel};
use wgpui_components::slider::{Slider, SliderEvent, SliderState, SliderValue};

use crate::{
    geometry::{self, Point2},
    simulation::{
        DcMotor, DriveMode, DriveShaft, GearMotion, GearPart, GearTeeth, MotorControlMode,
        MotorSystem, ShaftSpeeds, SolveFor, SpeedSolveFor,
    },
    vehicle::{GearboxArrangement, NissanArrangement, NissanDrivetrain, RaceVehicle},
};

const RING_MARGIN: f32 = 20.0;
const MARK_RADIUS: f32 = 2.0;

#[derive(Clone, Copy)]
enum MotorParameter {
    Voltage,
    TargetSpeed,
    Resistance,
    Constant,
    StaticFriction,
    KineticFriction,
}

#[derive(Clone, Copy)]
enum VehicleParameter {
    Throttle,
    Brake,
    Mass,
    PeakTorque,
    PeakPower,
    Redline,
    DragArea,
    DownforceArea,
    RollingResistance,
    TireGrip,
    GeneratorTorque,
    GeneratorPower,
    TractionMotorTorque,
    TractionMotorPower,
    TractionMotorVoltage,
    EnergyCapacity,
}

#[derive(Clone, Copy)]
enum VehicleControlKey {
    AcceleratorW,
    AcceleratorUp,
    BrakeS,
    BrakeDown,
    BrakeSpace,
}

impl VehicleControlKey {
    fn from_key(key: &str) -> Option<Self> {
        match key.to_ascii_lowercase().as_str() {
            "w" => Some(Self::AcceleratorW),
            "up" => Some(Self::AcceleratorUp),
            "s" => Some(Self::BrakeS),
            "down" => Some(Self::BrakeDown),
            "space" => Some(Self::BrakeSpace),
            _ => None,
        }
    }
}

#[derive(Default)]
struct VehicleKeyboardControls {
    accelerator_w: bool,
    accelerator_up: bool,
    brake_s: bool,
    brake_down: bool,
    brake_space: bool,
}

impl VehicleKeyboardControls {
    fn set_pressed(&mut self, key: VehicleControlKey, pressed: bool) -> bool {
        let state = match key {
            VehicleControlKey::AcceleratorW => &mut self.accelerator_w,
            VehicleControlKey::AcceleratorUp => &mut self.accelerator_up,
            VehicleControlKey::BrakeS => &mut self.brake_s,
            VehicleControlKey::BrakeDown => &mut self.brake_down,
            VehicleControlKey::BrakeSpace => &mut self.brake_space,
        };
        if *state == pressed {
            return false;
        }
        *state = pressed;
        true
    }

    fn control_values(&self) -> (f32, f32) {
        let braking = self.brake_s || self.brake_down || self.brake_space;
        let accelerating = self.accelerator_w || self.accelerator_up;
        if braking {
            (0.0, 1.0)
        } else if accelerating {
            (1.0, 0.0)
        } else {
            (0.0, 0.0)
        }
    }

    fn is_active(&self) -> bool {
        self.accelerator_w
            || self.accelerator_up
            || self.brake_s
            || self.brake_down
            || self.brake_space
    }
}

pub(crate) struct SimulatorView {
    gears: GearTeeth,
    motion: GearMotion,
    speeds: ShaftSpeeds,
    manual_speeds: ShaftSpeeds,
    motors: MotorSystem,
    vehicle: RaceVehicle,
    gearbox_arrangement: GearboxArrangement,
    nissan: NissanDrivetrain,
    nissan_arrangement: NissanArrangement,
    focus_handle: FocusHandle,
    vehicle_keyboard_controls: VehicleKeyboardControls,
    gearbox_options_expanded: bool,
    nissan_options_expanded: bool,
    vehicle_setup_expanded: bool,
    drive_mode: DriveMode,
    controls_scroll: ScrollHandle,
    solve_for: SolveFor,
    speed_solve_for: SpeedSolveFor,
    gear_controls_expanded: bool,
    speed_controls_expanded: bool,
    sun_slider: Entity<SliderState>,
    planet_slider: Entity<SliderState>,
    ring_slider: Entity<SliderState>,
    sun_speed_slider: Entity<SliderState>,
    carrier_speed_slider: Entity<SliderState>,
    ring_speed_slider: Entity<SliderState>,
    motor_voltage_sliders: [Entity<SliderState>; 2],
    motor_target_speed_sliders: [Entity<SliderState>; 2],
    motor_resistance_sliders: [Entity<SliderState>; 2],
    motor_constant_sliders: [Entity<SliderState>; 2],
    motor_static_friction_sliders: [Entity<SliderState>; 2],
    motor_kinetic_friction_sliders: [Entity<SliderState>; 2],
    vehicle_throttle_slider: Entity<SliderState>,
    vehicle_brake_slider: Entity<SliderState>,
    vehicle_mass_slider: Entity<SliderState>,
    vehicle_peak_torque_slider: Entity<SliderState>,
    vehicle_peak_power_slider: Entity<SliderState>,
    vehicle_redline_slider: Entity<SliderState>,
    vehicle_drag_area_slider: Entity<SliderState>,
    vehicle_downforce_area_slider: Entity<SliderState>,
    vehicle_rolling_resistance_slider: Entity<SliderState>,
    vehicle_tire_grip_slider: Entity<SliderState>,
    vehicle_generator_torque_slider: Entity<SliderState>,
    vehicle_generator_power_slider: Entity<SliderState>,
    vehicle_traction_motor_torque_slider: Entity<SliderState>,
    vehicle_traction_motor_power_slider: Entity<SliderState>,
    vehicle_traction_motor_voltage_slider: Entity<SliderState>,
    vehicle_energy_capacity_slider: Entity<SliderState>,
    subscriptions: Vec<Subscription>,
}

impl SimulatorView {
    pub(crate) fn new(window: &mut Window, cx: &mut Context<Self>) -> Self {
        let gears = GearTeeth::default();
        let motors = MotorSystem::default();
        let focus_handle = cx.focus_handle();
        window.focus(&focus_handle, cx);
        let mut view = Self {
            gears,
            motion: GearMotion::default(),
            speeds: ShaftSpeeds::default(),
            manual_speeds: ShaftSpeeds::default(),
            motors,
            vehicle: RaceVehicle::default(),
            gearbox_arrangement: GearboxArrangement::default(),
            nissan: NissanDrivetrain::default(),
            nissan_arrangement: NissanArrangement::default(),
            focus_handle,
            vehicle_keyboard_controls: VehicleKeyboardControls::default(),
            gearbox_options_expanded: false,
            nissan_options_expanded: false,
            vehicle_setup_expanded: false,
            drive_mode: DriveMode::Manual,
            controls_scroll: ScrollHandle::new(),
            solve_for: SolveFor::default(),
            speed_solve_for: SpeedSolveFor::default(),
            gear_controls_expanded: false,
            speed_controls_expanded: false,
            sun_slider: cx.new(|_| {
                SliderState::new()
                    .min(4.0)
                    .max(50.0)
                    .step(1.0)
                    .default_value(f32::from(gears.sun))
            }),
            planet_slider: cx.new(|_| {
                SliderState::new()
                    .min(4.0)
                    .max(50.0)
                    .step(1.0)
                    .default_value(f32::from(gears.planet))
            }),
            ring_slider: cx.new(|_| {
                SliderState::new()
                    .min(12.0)
                    .max(150.0)
                    .step(1.0)
                    .default_value(f32::from(gears.ring))
            }),
            sun_speed_slider: cx.new(|_| {
                SliderState::new()
                    .min(-20.0)
                    .max(20.0)
                    .step(0.1)
                    .default_value(0.0)
            }),
            carrier_speed_slider: cx.new(|_| {
                SliderState::new()
                    .min(-20.0)
                    .max(20.0)
                    .step(0.1)
                    .default_value(0.0)
            }),
            ring_speed_slider: cx.new(|_| {
                SliderState::new()
                    .min(-20.0)
                    .max(20.0)
                    .step(0.1)
                    .default_value(0.0)
            }),
            motor_voltage_sliders: [
                cx.new(|_| {
                    SliderState::new()
                        .min(-12.0)
                        .max(12.0)
                        .step(0.1)
                        .default_value(12.0)
                }),
                cx.new(|_| {
                    SliderState::new()
                        .min(-12.0)
                        .max(12.0)
                        .step(0.1)
                        .default_value(12.0)
                }),
            ],
            motor_target_speed_sliders: [
                cx.new(|_| {
                    SliderState::new()
                        .min(-12_000.0)
                        .max(12_000.0)
                        .step(10.0)
                        .default_value(0.0)
                }),
                cx.new(|_| {
                    SliderState::new()
                        .min(-12_000.0)
                        .max(12_000.0)
                        .step(10.0)
                        .default_value(0.0)
                }),
            ],
            motor_resistance_sliders: [
                cx.new(|_| {
                    SliderState::new()
                        .min(0.1)
                        .max(10.0)
                        .step(0.1)
                        .default_value(2.0)
                }),
                cx.new(|_| {
                    SliderState::new()
                        .min(0.1)
                        .max(10.0)
                        .step(0.1)
                        .default_value(2.0)
                }),
            ],
            motor_constant_sliders: [
                cx.new(|_| {
                    SliderState::new()
                        .min(0.01)
                        .max(0.2)
                        .step(0.005)
                        .default_value(0.05)
                }),
                cx.new(|_| {
                    SliderState::new()
                        .min(0.01)
                        .max(0.2)
                        .step(0.005)
                        .default_value(0.05)
                }),
            ],
            motor_static_friction_sliders: [
                cx.new(|_| {
                    SliderState::new()
                        .min(0.0)
                        .max(0.1)
                        .step(0.001)
                        .default_value(0.02)
                }),
                cx.new(|_| {
                    SliderState::new()
                        .min(0.0)
                        .max(0.1)
                        .step(0.001)
                        .default_value(0.02)
                }),
            ],
            motor_kinetic_friction_sliders: [
                cx.new(|_| {
                    SliderState::new()
                        .min(0.0)
                        .max(0.1)
                        .step(0.001)
                        .default_value(0.01)
                }),
                cx.new(|_| {
                    SliderState::new()
                        .min(0.0)
                        .max(0.1)
                        .step(0.001)
                        .default_value(0.01)
                }),
            ],
            vehicle_throttle_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(100.0)
                    .step(1.0)
                    .default_value(0.0)
            }),
            vehicle_brake_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(100.0)
                    .step(1.0)
                    .default_value(0.0)
            }),
            vehicle_mass_slider: cx.new(|_| {
                SliderState::new()
                    .min(600.0)
                    .max(1400.0)
                    .step(10.0)
                    .default_value(850.0)
            }),
            vehicle_peak_torque_slider: cx.new(|_| {
                SliderState::new()
                    .min(300.0)
                    .max(1200.0)
                    .step(10.0)
                    .default_value(800.0)
            }),
            vehicle_peak_power_slider: cx.new(|_| {
                SliderState::new()
                    .min(300_000.0)
                    .max(1_500_000.0)
                    .step(10_000.0)
                    .default_value(1_000_000.0)
            }),
            vehicle_redline_slider: cx.new(|_| {
                SliderState::new()
                    .min(6_000.0)
                    .max(18_000.0)
                    .step(500.0)
                    .default_value(15_000.0)
            }),
            vehicle_drag_area_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.5)
                    .max(3.0)
                    .step(0.1)
                    .default_value(1.5)
            }),
            vehicle_downforce_area_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(10.0)
                    .step(0.2)
                    .default_value(5.0)
            }),
            vehicle_rolling_resistance_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.005)
                    .max(0.03)
                    .step(0.001)
                    .default_value(0.015)
            }),
            vehicle_tire_grip_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.5)
                    .max(3.0)
                    .step(0.1)
                    .default_value(1.5)
            }),
            vehicle_generator_torque_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(500.0)
                    .step(10.0)
                    .default_value(300.0)
            }),
            vehicle_generator_power_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(500_000.0)
                    .step(10_000.0)
                    .default_value(250_000.0)
            }),
            vehicle_traction_motor_torque_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(3_000.0)
                    .step(50.0)
                    .default_value(1_800.0)
            }),
            vehicle_traction_motor_power_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(1_000_000.0)
                    .step(25_000.0)
                    .default_value(500_000.0)
            }),
            vehicle_traction_motor_voltage_slider: cx.new(|_| {
                SliderState::new()
                    .min(0.0)
                    .max(1_000.0)
                    .step(25.0)
                    .default_value(800.0)
            }),
            vehicle_energy_capacity_slider: cx.new(|_| {
                SliderState::new()
                    .min(500_000.0)
                    .max(5_000_000.0)
                    .step(100_000.0)
                    .default_value(2_000_000.0)
            }),
            subscriptions: Vec::new(),
        };
        view.manual_speeds
            .update_derived_speed(gears, view.speed_solve_for);

        cx.spawn(async move |this, cx| {
            let mut last_tick = Instant::now();
            loop {
                Timer::after(Duration::from_millis(8)).await;
                let now = Instant::now();
                let elapsed = now.duration_since(last_tick).as_secs_f32();
                last_tick = now;
                if this
                    .update(cx, |view, cx| {
                        let advanced = match view.drive_mode {
                            DriveMode::Manual => {
                                view.motion.advance(view.gears, view.speeds, elapsed)
                            }
                            DriveMode::Motors => view.motion.advance_with_motors(
                                view.gears,
                                &mut view.speeds,
                                &mut view.motors,
                                elapsed,
                            ),
                            DriveMode::Vehicle => view.motion.advance_with_vehicle(
                                view.gears,
                                &mut view.speeds,
                                &mut view.vehicle,
                                view.gearbox_arrangement,
                                elapsed,
                            ),
                            DriveMode::Nissan => view.motion.advance_with_nissan(
                                view.gears,
                                &mut view.speeds,
                                &mut view.nissan,
                                view.nissan_arrangement,
                                elapsed,
                            ),
                        };
                        if advanced {
                            cx.notify();
                        }
                    })
                    .is_err()
                {
                    break;
                }
            }
        })
        .detach();
        view
    }

    fn subscribe_to_sliders(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if !self.subscriptions.is_empty() {
            return;
        }

        self.subscriptions
            .push(cx.observe_window_activation(window, |view, window, cx| {
                if !window.is_window_active() {
                    view.reset_vehicle_keyboard_controls(window, cx);
                }
            }));

        let sun_slider = self.sun_slider.clone();
        self.subscriptions.push(cx.subscribe_in(
            &sun_slider,
            window,
            |view, _, event: &SliderEvent, window, cx| {
                if let SliderEvent::Change(SliderValue::Single(value)) = event {
                    view.update_tooth_count(GearPart::Sun, *value, window, cx);
                }
            },
        ));

        for index in 0..2 {
            for (parameter, sliders) in [
                (MotorParameter::Voltage, &self.motor_voltage_sliders),
                (
                    MotorParameter::TargetSpeed,
                    &self.motor_target_speed_sliders,
                ),
                (MotorParameter::Resistance, &self.motor_resistance_sliders),
                (MotorParameter::Constant, &self.motor_constant_sliders),
                (
                    MotorParameter::StaticFriction,
                    &self.motor_static_friction_sliders,
                ),
                (
                    MotorParameter::KineticFriction,
                    &self.motor_kinetic_friction_sliders,
                ),
            ] {
                let slider = sliders[index].clone();
                self.subscriptions.push(cx.subscribe_in(
                    &slider,
                    window,
                    move |view, _, event: &SliderEvent, _, cx| {
                        if let SliderEvent::Change(SliderValue::Single(value)) = event {
                            view.update_motor_parameter(index, parameter, *value, cx);
                        }
                    },
                ));
            }
        }

        for (parameter, slider) in [
            (VehicleParameter::Throttle, &self.vehicle_throttle_slider),
            (VehicleParameter::Brake, &self.vehicle_brake_slider),
            (VehicleParameter::Mass, &self.vehicle_mass_slider),
            (
                VehicleParameter::PeakTorque,
                &self.vehicle_peak_torque_slider,
            ),
            (VehicleParameter::PeakPower, &self.vehicle_peak_power_slider),
            (VehicleParameter::Redline, &self.vehicle_redline_slider),
            (VehicleParameter::DragArea, &self.vehicle_drag_area_slider),
            (
                VehicleParameter::DownforceArea,
                &self.vehicle_downforce_area_slider,
            ),
            (
                VehicleParameter::RollingResistance,
                &self.vehicle_rolling_resistance_slider,
            ),
            (VehicleParameter::TireGrip, &self.vehicle_tire_grip_slider),
            (
                VehicleParameter::GeneratorTorque,
                &self.vehicle_generator_torque_slider,
            ),
            (
                VehicleParameter::GeneratorPower,
                &self.vehicle_generator_power_slider,
            ),
            (
                VehicleParameter::TractionMotorTorque,
                &self.vehicle_traction_motor_torque_slider,
            ),
            (
                VehicleParameter::TractionMotorPower,
                &self.vehicle_traction_motor_power_slider,
            ),
            (
                VehicleParameter::TractionMotorVoltage,
                &self.vehicle_traction_motor_voltage_slider,
            ),
            (
                VehicleParameter::EnergyCapacity,
                &self.vehicle_energy_capacity_slider,
            ),
        ] {
            let slider = slider.clone();
            self.subscriptions.push(cx.subscribe_in(
                &slider,
                window,
                move |view, _, event: &SliderEvent, _, cx| {
                    if let SliderEvent::Change(SliderValue::Single(value)) = event {
                        view.update_vehicle_parameter(parameter, *value, cx);
                    }
                },
            ));
        }

        let sun_speed_slider = self.sun_speed_slider.clone();
        self.subscriptions.push(cx.subscribe_in(
            &sun_speed_slider,
            window,
            |view, _, event: &SliderEvent, window, cx| {
                if let SliderEvent::Change(SliderValue::Single(value)) = event {
                    view.update_manual_speed(SpeedSolveFor::Sun, *value, window, cx);
                }
            },
        ));

        let carrier_speed_slider = self.carrier_speed_slider.clone();
        self.subscriptions.push(cx.subscribe_in(
            &carrier_speed_slider,
            window,
            |view, _, event: &SliderEvent, window, cx| {
                if let SliderEvent::Change(SliderValue::Single(value)) = event {
                    view.update_manual_speed(SpeedSolveFor::Carrier, *value, window, cx);
                }
            },
        ));

        let ring_speed_slider = self.ring_speed_slider.clone();
        self.subscriptions.push(cx.subscribe_in(
            &ring_speed_slider,
            window,
            |view, _, event: &SliderEvent, window, cx| {
                if let SliderEvent::Change(SliderValue::Single(value)) = event {
                    view.update_manual_speed(SpeedSolveFor::Ring, *value, window, cx);
                }
            },
        ));

        let planet_slider = self.planet_slider.clone();
        self.subscriptions.push(cx.subscribe_in(
            &planet_slider,
            window,
            |view, _, event: &SliderEvent, window, cx| {
                if let SliderEvent::Change(SliderValue::Single(value)) = event {
                    view.update_tooth_count(GearPart::Planet, *value, window, cx);
                }
            },
        ));

        let ring_slider = self.ring_slider.clone();
        self.subscriptions.push(cx.subscribe_in(
            &ring_slider,
            window,
            |view, _, event: &SliderEvent, window, cx| {
                if let SliderEvent::Change(SliderValue::Single(value)) = event {
                    view.update_tooth_count(GearPart::Ring, *value, window, cx);
                }
            },
        ));
    }

    fn update_tooth_count(
        &mut self,
        gear: GearPart,
        value: f32,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.gears
            .set_tooth_count(self.solve_for, gear, value.round() as u16);
        self.manual_speeds
            .update_derived_speed(self.gears, self.speed_solve_for);
        if self.drive_mode == DriveMode::Manual {
            self.speeds = self.manual_speeds;
        } else {
            self.speeds
                .update_derived_speed(self.gears, self.speed_solve_for);
        }
        self.sync_slider_values(window, cx);
        self.sync_speed_slider_values(window, cx);
        cx.notify();
    }

    fn set_solve_for(&mut self, solve_for: SolveFor, window: &mut Window, cx: &mut Context<Self>) {
        self.solve_for = solve_for;
        self.sync_slider_values(window, cx);
        cx.notify();
    }

    fn update_manual_speed(
        &mut self,
        shaft: SpeedSolveFor,
        value: f32,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.manual_speeds
            .set_manual_speed(self.gears, self.speed_solve_for, shaft, value);
        if self.drive_mode == DriveMode::Manual {
            self.speeds = self.manual_speeds;
        }
        self.sync_speed_slider_values(window, cx);
        cx.notify();
    }

    fn set_speed_solve_for(
        &mut self,
        solve_for: SpeedSolveFor,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.speed_solve_for = solve_for;
        self.manual_speeds
            .update_derived_speed(self.gears, solve_for);
        if self.drive_mode == DriveMode::Manual {
            self.speeds = self.manual_speeds;
        }
        self.sync_speed_slider_values(window, cx);
        cx.notify();
    }

    fn set_drive_mode(&mut self, mode: DriveMode, window: &mut Window, cx: &mut Context<Self>) {
        if matches!(self.drive_mode, DriveMode::Vehicle | DriveMode::Nissan)
            && self.drive_mode != mode
        {
            self.reset_vehicle_keyboard_controls(window, cx);
        }
        self.drive_mode = mode;
        if mode == DriveMode::Manual {
            self.speeds = self.manual_speeds;
            self.sync_speed_slider_values(window, cx);
        } else if matches!(mode, DriveMode::Vehicle | DriveMode::Nissan) {
            self.sync_vehicle_slider_values(window, cx);
        }
        cx.notify();
    }

    fn handle_vehicle_control_key(
        &mut self,
        key: &str,
        pressed: bool,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        if !matches!(self.drive_mode, DriveMode::Vehicle | DriveMode::Nissan) {
            return false;
        }
        let Some(key) = VehicleControlKey::from_key(key) else {
            return false;
        };
        if self.vehicle_keyboard_controls.set_pressed(key, pressed) {
            let (throttle, brake) = self.vehicle_keyboard_controls.control_values();
            match self.drive_mode {
                DriveMode::Nissan => {
                    self.nissan.throttle = throttle;
                    self.nissan.brake = brake;
                }
                _ => {
                    self.vehicle.throttle = throttle;
                    self.vehicle.brake = brake;
                }
            }
            self.sync_vehicle_slider_values(window, cx);
            cx.notify();
        }
        true
    }

    fn reset_vehicle_keyboard_controls(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let was_active = self.vehicle_keyboard_controls.is_active();
        self.vehicle_keyboard_controls = VehicleKeyboardControls::default();
        if was_active {
            self.vehicle.throttle = 0.0;
            self.vehicle.brake = 0.0;
            self.nissan.throttle = 0.0;
            self.nissan.brake = 0.0;
            self.sync_vehicle_slider_values(window, cx);
            cx.notify();
        }
    }

    fn set_motor_connection(&mut self, index: usize, shaft: DriveShaft, cx: &mut Context<Self>) {
        self.motors.motors[index].connection = shaft;
        cx.notify();
    }

    fn toggle_motor(&mut self, index: usize, cx: &mut Context<Self>) {
        self.motors.motors[index].enabled = !self.motors.motors[index].enabled;
        cx.notify();
    }

    fn update_motor_parameter(
        &mut self,
        index: usize,
        parameter: MotorParameter,
        value: f32,
        cx: &mut Context<Self>,
    ) {
        let motor = &mut self.motors.motors[index];
        match (parameter, motor.control_mode) {
            (MotorParameter::Voltage, MotorControlMode::Voltage) => {
                motor.voltage_v = value.clamp(-12.0, 12.0);
            }
            (MotorParameter::TargetSpeed, MotorControlMode::TargetSpeed) => {
                motor.target_speed_rad_s =
                    value.clamp(-12_000.0, 12_000.0) * std::f32::consts::TAU / 60.0;
            }
            (MotorParameter::Resistance, _) => {
                motor.winding_resistance_ohm = value.clamp(0.1, 10.0);
            }
            (MotorParameter::Constant, _) => motor.motor_constant = value.clamp(0.01, 0.2),
            (MotorParameter::StaticFriction, _) => {
                motor.static_friction_torque_nm = value.clamp(0.0, 0.1);
                motor.kinetic_friction_torque_nm = motor
                    .kinetic_friction_torque_nm
                    .min(motor.static_friction_torque_nm);
            }
            (MotorParameter::KineticFriction, _) => {
                motor.kinetic_friction_torque_nm =
                    value.clamp(0.0, motor.static_friction_torque_nm);
            }
            _ => return,
        }
        cx.notify();
    }

    fn update_vehicle_parameter(
        &mut self,
        parameter: VehicleParameter,
        value: f32,
        cx: &mut Context<Self>,
    ) {
        match parameter {
            VehicleParameter::Throttle => match self.drive_mode {
                DriveMode::Nissan => self.nissan.throttle = value.clamp(0.0, 100.0) / 100.0,
                _ => self.vehicle.throttle = value.clamp(0.0, 100.0) / 100.0,
            },
            VehicleParameter::Brake => match self.drive_mode {
                DriveMode::Nissan => self.nissan.brake = value.clamp(0.0, 100.0) / 100.0,
                _ => self.vehicle.brake = value.clamp(0.0, 100.0) / 100.0,
            },
            VehicleParameter::Mass => self.vehicle.mass_kg = value.clamp(600.0, 1_400.0),
            VehicleParameter::PeakTorque => {
                self.vehicle.peak_engine_torque_nm = value.clamp(300.0, 1_200.0)
            }
            VehicleParameter::PeakPower => {
                self.vehicle.peak_engine_power_w = value.clamp(300_000.0, 1_500_000.0)
            }
            VehicleParameter::Redline => {
                self.vehicle.engine_redline_rpm = value.clamp(6_000.0, 18_000.0)
            }
            VehicleParameter::DragArea => self.vehicle.drag_area_m2 = value.clamp(0.5, 3.0),
            VehicleParameter::DownforceArea => {
                self.vehicle.downforce_area_m2 = value.clamp(0.0, 10.0)
            }
            VehicleParameter::RollingResistance => {
                self.vehicle.rolling_resistance_coefficient = value.clamp(0.005, 0.03)
            }
            VehicleParameter::TireGrip => {
                self.vehicle.tire_friction_coefficient = value.clamp(0.5, 3.0)
            }
            VehicleParameter::GeneratorTorque => {
                self.vehicle.generator_max_torque_nm = value.clamp(0.0, 500.0)
            }
            VehicleParameter::GeneratorPower => {
                self.vehicle.generator_max_power_w = value.clamp(0.0, 500_000.0)
            }
            VehicleParameter::TractionMotorTorque => {
                self.vehicle.traction_motor_max_torque_nm = value.clamp(0.0, 3_000.0)
            }
            VehicleParameter::TractionMotorPower => {
                self.vehicle.traction_motor_max_power_w = value.clamp(0.0, 1_000_000.0)
            }
            VehicleParameter::TractionMotorVoltage => {
                self.vehicle.traction_motor_max_voltage_v = value.clamp(0.0, 1_000.0)
            }
            VehicleParameter::EnergyCapacity => {
                self.vehicle.generator_energy_capacity_j = value.clamp(500_000.0, 5_000_000.0);
                self.vehicle.generator_energy_j = self
                    .vehicle
                    .generator_energy_j
                    .min(self.vehicle.generator_energy_capacity_j);
            }
        }
        cx.notify();
    }

    fn set_gearbox_arrangement(&mut self, arrangement: GearboxArrangement, cx: &mut Context<Self>) {
        self.gearbox_arrangement = arrangement;
        self.gearbox_options_expanded = false;
        cx.notify();
    }

    fn toggle_gearbox_options(&mut self, cx: &mut Context<Self>) {
        self.gearbox_options_expanded = !self.gearbox_options_expanded;
        cx.notify();
    }

    fn set_nissan_arrangement(&mut self, arrangement: NissanArrangement, cx: &mut Context<Self>) {
        self.nissan_arrangement = arrangement;
        self.nissan_options_expanded = false;
        cx.notify();
    }

    fn toggle_nissan_options(&mut self, cx: &mut Context<Self>) {
        self.nissan_options_expanded = !self.nissan_options_expanded;
        cx.notify();
    }

    fn toggle_vehicle_setup(&mut self, cx: &mut Context<Self>) {
        self.vehicle_setup_expanded = !self.vehicle_setup_expanded;
        cx.notify();
    }

    fn set_motor_control_mode(
        &mut self,
        index: usize,
        mode: MotorControlMode,
        cx: &mut Context<Self>,
    ) {
        self.motors.motors[index].set_control_mode(mode);
        cx.notify();
    }

    fn reset_motor_target_speed(
        &mut self,
        index: usize,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        self.motors.motors[index].target_speed_rad_s = 0.0;
        self.sync_motor_slider_values(window, cx);
        cx.notify();
    }

    fn sync_slider_values(&self, window: &mut Window, cx: &mut Context<Self>) {
        for (slider, value) in [
            (&self.sun_slider, self.gears.sun),
            (&self.planet_slider, self.gears.planet),
            (&self.ring_slider, self.gears.ring),
        ] {
            slider.update(cx, |state, cx| {
                state.set_value(f32::from(value), window, cx);
            });
        }
    }

    fn sync_speed_slider_values(&self, window: &mut Window, cx: &mut Context<Self>) {
        for (slider, value) in [
            (&self.sun_speed_slider, self.manual_speeds.sun_rps * 60.0),
            (
                &self.carrier_speed_slider,
                self.manual_speeds.carrier_rps * 60.0,
            ),
            (&self.ring_speed_slider, self.manual_speeds.ring_rps * 60.0),
        ] {
            slider.update(cx, |state, cx| {
                state.set_value(value, window, cx);
            });
        }
    }

    fn sync_motor_slider_values(&self, window: &mut Window, cx: &mut Context<Self>) {
        for index in 0..self.motors.motors.len() {
            let motor = self.motors.motors[index];
            let shaft_speed = shaft_speed_rpm(motor.connection, self.speeds);
            let target_speed = match motor.control_mode {
                MotorControlMode::Voltage if motor.enabled => {
                    motor.back_emf_speed_rad_s() * 60.0 / std::f32::consts::TAU
                }
                MotorControlMode::Voltage => shaft_speed,
                MotorControlMode::TargetSpeed => {
                    motor.target_speed_rad_s * 60.0 / std::f32::consts::TAU
                }
            };
            let voltage = match motor.control_mode {
                MotorControlMode::Voltage => motor.voltage_v,
                MotorControlMode::TargetSpeed => motor.applied_voltage_v,
            };

            sync_motor_slider_value(
                &self.motor_voltage_sliders[index],
                voltage.clamp(-12.0, 12.0),
                0.1,
                window,
                cx,
            );
            sync_motor_slider_value(
                &self.motor_target_speed_sliders[index],
                target_speed.clamp(-12_000.0, 12_000.0),
                10.0,
                window,
                cx,
            );
            sync_motor_slider_value(
                &self.motor_static_friction_sliders[index],
                motor.static_friction_torque_nm,
                0.001,
                window,
                cx,
            );
            sync_motor_slider_value(
                &self.motor_kinetic_friction_sliders[index],
                motor.kinetic_friction_torque_nm,
                0.001,
                window,
                cx,
            );
        }
    }

    fn sync_vehicle_slider_values(&self, window: &mut Window, cx: &mut Context<Self>) {
        let (throttle, brake) = if self.drive_mode == DriveMode::Nissan {
            (self.nissan.throttle, self.nissan.brake)
        } else {
            (self.vehicle.throttle, self.vehicle.brake)
        };
        for (slider, value, step) in [
            (&self.vehicle_throttle_slider, throttle * 100.0, 1.0),
            (&self.vehicle_brake_slider, brake * 100.0, 1.0),
            (&self.vehicle_mass_slider, self.vehicle.mass_kg, 10.0),
            (
                &self.vehicle_peak_torque_slider,
                self.vehicle.peak_engine_torque_nm,
                10.0,
            ),
            (
                &self.vehicle_peak_power_slider,
                self.vehicle.peak_engine_power_w,
                10_000.0,
            ),
            (
                &self.vehicle_redline_slider,
                self.vehicle.engine_redline_rpm,
                500.0,
            ),
            (
                &self.vehicle_drag_area_slider,
                self.vehicle.drag_area_m2,
                0.1,
            ),
            (
                &self.vehicle_downforce_area_slider,
                self.vehicle.downforce_area_m2,
                0.2,
            ),
            (
                &self.vehicle_rolling_resistance_slider,
                self.vehicle.rolling_resistance_coefficient,
                0.001,
            ),
            (
                &self.vehicle_tire_grip_slider,
                self.vehicle.tire_friction_coefficient,
                0.1,
            ),
            (
                &self.vehicle_generator_torque_slider,
                self.vehicle.generator_max_torque_nm,
                10.0,
            ),
            (
                &self.vehicle_generator_power_slider,
                self.vehicle.generator_max_power_w,
                10_000.0,
            ),
            (
                &self.vehicle_traction_motor_torque_slider,
                self.vehicle.traction_motor_max_torque_nm,
                50.0,
            ),
            (
                &self.vehicle_traction_motor_power_slider,
                self.vehicle.traction_motor_max_power_w,
                25_000.0,
            ),
            (
                &self.vehicle_traction_motor_voltage_slider,
                self.vehicle.traction_motor_max_voltage_v,
                25.0,
            ),
            (
                &self.vehicle_energy_capacity_slider,
                self.vehicle.generator_energy_capacity_j,
                100_000.0,
            ),
        ] {
            sync_motor_slider_value(slider, value, step, window, cx);
        }
    }
}

fn sync_motor_slider_value(
    slider: &Entity<SliderState>,
    value: f32,
    step: f32,
    window: &mut Window,
    cx: &mut Context<SimulatorView>,
) {
    let value = (value / step).round() * step;
    slider.update(cx, |state, cx| {
        let current_value = match state.value() {
            SliderValue::Single(value) => value,
            SliderValue::Range(_, _) => return,
        };
        if (current_value - value).abs() >= step * 0.5 {
            state.set_value(value, window, cx);
        }
    });
}

impl Render for SimulatorView {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.subscribe_to_sliders(window, cx);
        self.sync_motor_slider_values(window, cx);
        self.sync_vehicle_slider_values(window, cx);
        let gears = self.gears;
        let sun_outline = geometry::external_gear_outline(gears.sun);
        let planet_outline = geometry::external_gear_outline(gears.planet);
        let ring_inner_outline = geometry::internal_gear_outline(gears.ring);
        let ring_outer_outline =
            geometry::circle_outline(geometry::pitch_radius(gears.ring) + RING_MARGIN, 128);
        let motion = self.motion;
        let [sun_angle_rad, carrier_angle_rad, ring_angle_rad] = motion.rendered_angles();
        let planets = gears.planet_poses_at(sun_angle_rad, ring_angle_rad, carrier_angle_rad);

        let gear_summary = format!(
            "{} sun / {} planet / {} ring teeth, {} planets",
            gears.sun, gears.planet, gears.ring, gears.num_planets
        );

        let gear_controls_toggle = div()
            .id("gear-controls-toggle")
            .flex()
            .justify_between()
            .px_2()
            .py_1()
            .text_sm()
            .rounded_md()
            .cursor_pointer()
            .bg(rgb(0x273449))
            .on_click(cx.listener(|view, _, _, cx| {
                view.gear_controls_expanded = !view.gear_controls_expanded;
                cx.notify();
            }))
            .child("Gear setup")
            .child(if self.gear_controls_expanded {
                "v"
            } else {
                ">"
            });
        let speed_controls_toggle = div()
            .id("speed-controls-toggle")
            .flex()
            .justify_between()
            .px_3()
            .py_2()
            .rounded_md()
            .cursor_pointer()
            .bg(rgb(0x374151))
            .on_click(cx.listener(|view, _, _, cx| {
                view.speed_controls_expanded = !view.speed_controls_expanded;
                cx.notify();
            }))
            .child("Manual shaft speeds (RPM)")
            .child(if self.speed_controls_expanded {
                "v"
            } else {
                ">"
            });
        let gear_controls = div()
            .flex()
            .flex_col()
            .gap_2()
            .child(div().text_sm().child("Solve for"))
            .child(
                div()
                    .flex()
                    .gap_1()
                    .child(solve_mode_button("Sun", SolveFor::Sun, self.solve_for, cx))
                    .child(solve_mode_button(
                        "Planet",
                        SolveFor::Planet,
                        self.solve_for,
                        cx,
                    ))
                    .child(solve_mode_button(
                        "Ring",
                        SolveFor::Ring,
                        self.solve_for,
                        cx,
                    )),
            )
            .child(tooth_slider(
                "Sun teeth",
                gears.sun,
                &self.sun_slider,
                self.solve_for == SolveFor::Sun,
                rgb(0x44dddd),
            ))
            .child(tooth_slider(
                "Planet teeth",
                gears.planet,
                &self.planet_slider,
                self.solve_for == SolveFor::Planet,
                rgb(0xff00ff),
            ))
            .child(tooth_slider(
                "Ring teeth",
                gears.ring,
                &self.ring_slider,
                self.solve_for == SolveFor::Ring,
                rgb(0x88ff88),
            ));
        let speed_controls = div()
            .flex()
            .flex_col()
            .gap_2()
            .child(
                div()
                    .flex()
                    .gap_1()
                    .child(speed_solve_mode_button(
                        "Sun",
                        SpeedSolveFor::Sun,
                        self.speed_solve_for,
                        cx,
                    ))
                    .child(speed_solve_mode_button(
                        "Carrier",
                        SpeedSolveFor::Carrier,
                        self.speed_solve_for,
                        cx,
                    ))
                    .child(speed_solve_mode_button(
                        "Ring",
                        SpeedSolveFor::Ring,
                        self.speed_solve_for,
                        cx,
                    )),
            )
            .child(manual_speed_slider(
                "Sun speed",
                self.manual_speeds.sun_rps * 60.0,
                &self.sun_speed_slider,
                self.speed_solve_for == SpeedSolveFor::Sun,
                rgb(0x44dddd),
            ))
            .child(manual_speed_slider(
                "Carrier speed",
                self.manual_speeds.carrier_rps * 60.0,
                &self.carrier_speed_slider,
                self.speed_solve_for == SpeedSolveFor::Carrier,
                rgb(0xff8888),
            ))
            .child(manual_speed_slider(
                "Ring speed",
                self.manual_speeds.ring_rps * 60.0,
                &self.ring_speed_slider,
                self.speed_solve_for == SpeedSolveFor::Ring,
                rgb(0x88ff88),
            ));
        let motor_controls = div()
            .flex()
            .flex_col()
            .gap_4()
            .child(motor_control_panel(
                "Motor 1",
                0,
                self.motors.motors[0],
                shaft_speed_rpm(self.motors.motors[0].connection, self.speeds),
                &self.motor_target_speed_sliders[0],
                &self.motor_voltage_sliders[0],
                &self.motor_static_friction_sliders[0],
                &self.motor_kinetic_friction_sliders[0],
                &self.motor_resistance_sliders[0],
                &self.motor_constant_sliders[0],
                cx,
            ))
            .child(motor_control_panel(
                "Motor 2",
                1,
                self.motors.motors[1],
                shaft_speed_rpm(self.motors.motors[1].connection, self.speeds),
                &self.motor_target_speed_sliders[1],
                &self.motor_voltage_sliders[1],
                &self.motor_static_friction_sliders[1],
                &self.motor_kinetic_friction_sliders[1],
                &self.motor_resistance_sliders[1],
                &self.motor_constant_sliders[1],
                cx,
            ));

        let mut controls = gpui::Styled::scrollbar_width(
            div()
                .id("simulator-controls")
                .flex()
                .flex_col()
                .gap_4()
                .w_full()
                .h_full()
                .overflow_y_scroll(),
            px(6.0),
        )
        .track_scroll(&self.controls_scroll)
        .flex_shrink_0()
        .child(div().text_xl().child("Planetary Gear Simulator"))
        .child(div().text_sm().child("Drive mode"))
        .child(
            div()
                .flex()
                .gap_1()
                .child(drive_mode_button(
                    "Manual",
                    DriveMode::Manual,
                    self.drive_mode,
                    cx,
                ))
                .child(drive_mode_button(
                    "Motors",
                    DriveMode::Motors,
                    self.drive_mode,
                    cx,
                ))
                .child(drive_mode_button(
                    "Vehicle",
                    DriveMode::Vehicle,
                    self.drive_mode,
                    cx,
                ))
                .child(drive_mode_button(
                    "Nissan FE",
                    DriveMode::Nissan,
                    self.drive_mode,
                    cx,
                )),
        );
        match self.drive_mode {
            DriveMode::Manual => {
                controls = controls.child(
                    div()
                        .text_xs()
                        .child("Drive motors are inactive in manual mode."),
                );
                controls = controls.child(speed_controls_toggle);
                if self.speed_controls_expanded {
                    controls = controls.child(speed_controls);
                }
            }
            DriveMode::Motors => {
                controls = controls.child(div().text_sm().child("Drive motors"));
                controls = controls.child(div().text_xs().child(
                    "DC motors with back-EMF and shaft friction; no inductance or external load.",
                ));
                controls = controls.child(motor_controls);
            }
            DriveMode::Vehicle => {
                controls = controls.child(div().text_sm().child("Vehicle powertrain"));
                controls = controls.child(div().text_xs().child(
                    "Longitudinal race-car model with a planetary power split, tire grip, aero, and regenerative braking.",
                ));
                controls = controls.child(vehicle_control_panel(self, cx));
            }
            DriveMode::Nissan => {
                controls =
                    controls.child(div().text_sm().child("Nissan Formula E (2019-inspired)"));
                controls = controls.child(div().text_xs().child(
                    "Two always-connected planetary inputs: battery traction motor and kinetic flywheel motor. Illustrative model, not factory specifications.",
                ));
                controls = controls.child(nissan_control_panel(self, cx));
            }
        }
        controls = controls.child(
            div()
                .text_xs()
                .child(format!("Current gearing: {gear_summary}")),
        );
        controls = controls.child(gear_controls_toggle);
        if self.gear_controls_expanded {
            controls = controls.child(gear_controls);
        }

        let gear_canvas = canvas(
            |_bounds, _window, _cx| {},
            move |bounds, _state, window, _cx| {
                let center = point(
                    bounds.origin.x + bounds.size.width / 2.0,
                    bounds.origin.y + bounds.size.height / 2.0,
                );

                let sun_angle = sun_angle_rad.to_degrees() - 90.0;
                let ring_angle =
                    ring_angle_rad.to_degrees() - 90.0 + gears.ring_phase_offset_degrees();

                paint_ring(
                    window,
                    center,
                    &ring_outer_outline,
                    &ring_inner_outline,
                    gears.ring,
                    ring_angle,
                );

                for planet in &planets {
                    let arm = carrier_arm(planet.center, 8.0);
                    paint_polygon(window, center, &arm, 0.0, rgb(0xff8888), Point2::default());
                    paint_circle(window, center, planet.center, 9.0, 0.0, rgb(0xff8888));
                }

                paint_external_gear(
                    window,
                    center,
                    Point2::default(),
                    &sun_outline,
                    gears.sun,
                    sun_angle,
                    rgb(0x44dddd),
                );

                for planet in &planets {
                    paint_external_gear(
                        window,
                        center,
                        planet.center,
                        &planet_outline,
                        gears.planet,
                        planet.angle_deg,
                        rgb(0xff00ff),
                    );
                }
            },
        );
        let mut scene = div().flex().flex_col().flex_1();
        match self.drive_mode {
            DriveMode::Vehicle => {
                scene = scene
                    .child(gear_canvas.flex_1().w_full())
                    .child(vehicle_telemetry_hud(self.vehicle));
            }
            DriveMode::Nissan => {
                scene = scene
                    .child(gear_canvas.flex_1().w_full())
                    .child(nissan_telemetry_hud(self.nissan));
            }
            _ => {
                scene = scene
                    .justify_center()
                    .items_center()
                    .child(gear_canvas.size_full());
            }
        }

        div()
            .id("simulator-root")
            .track_focus(&self.focus_handle)
            .capture_key_down(cx.listener(|view, event: &KeyDownEvent, window, cx| {
                if !event.keystroke.modifiers.modified()
                    && view.handle_vehicle_control_key(&event.keystroke.key, true, window, cx)
                {
                    cx.stop_propagation();
                    window.prevent_default();
                }
            }))
            .capture_key_up(cx.listener(|view, event: &KeyUpEvent, window, cx| {
                if view.handle_vehicle_control_key(&event.keystroke.key, false, window, cx) {
                    cx.stop_propagation();
                    window.prevent_default();
                }
            }))
            .p_6()
            .bg(rgb(0x1f2937))
            .size_full()
            .text_color(rgb(0xffffff))
            .child(
                h_resizable("simulator-panels")
                    .child(
                        resizable_panel()
                            .size(px(270.0))
                            .size_range(px(220.0)..px(480.0))
                            .child(controls),
                    )
                    .child(
                        resizable_panel()
                            .size_range(px(360.0)..px(10_000.0))
                            .child(scene),
                    ),
            )
    }
}

fn solve_mode_button(
    label: &'static str,
    mode: SolveFor,
    selected: SolveFor,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    div()
        .id(label)
        .px_3()
        .py_2()
        .rounded_md()
        .cursor_pointer()
        .bg(if mode == selected {
            rgb(0x2563eb)
        } else {
            rgb(0x374151)
        })
        .on_click(cx.listener(move |view, _, window, cx| {
            view.set_solve_for(mode, window, cx);
        }))
        .child(label)
}

fn drive_mode_button(
    label: &'static str,
    mode: DriveMode,
    selected: DriveMode,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    div()
        .id(label)
        .px_2()
        .py_2()
        .rounded_md()
        .cursor_pointer()
        .bg(if mode == selected {
            rgb(0x2563eb)
        } else {
            rgb(0x374151)
        })
        .on_click(cx.listener(move |view, _, window, cx| {
            view.set_drive_mode(mode, window, cx);
        }))
        .child(label)
}

fn speed_solve_mode_button(
    label: &'static str,
    mode: SpeedSolveFor,
    selected: SpeedSolveFor,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    div()
        .id((
            "speed-solve-for",
            match mode {
                SpeedSolveFor::Sun => 0_u32,
                SpeedSolveFor::Carrier => 1,
                SpeedSolveFor::Ring => 2,
            },
        ))
        .px_3()
        .py_2()
        .rounded_md()
        .cursor_pointer()
        .bg(if mode == selected {
            rgb(0x2563eb)
        } else {
            rgb(0x374151)
        })
        .on_click(cx.listener(move |view, _, window, cx| {
            view.set_speed_solve_for(mode, window, cx);
        }))
        .child(label)
}

fn motor_control_panel(
    label: &'static str,
    index: usize,
    motor: DcMotor,
    speed_rpm: f32,
    target_speed_slider: &Entity<SliderState>,
    voltage_slider: &Entity<SliderState>,
    static_friction_slider: &Entity<SliderState>,
    kinetic_friction_slider: &Entity<SliderState>,
    resistance_slider: &Entity<SliderState>,
    constant_slider: &Entity<SliderState>,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    let connection_buttons = div()
        .flex()
        .gap_1()
        .child(motor_connection_button(
            index,
            "Off",
            DriveShaft::Disconnected,
            motor.connection,
            cx,
        ))
        .child(motor_connection_button(
            index,
            "Sun",
            DriveShaft::Sun,
            motor.connection,
            cx,
        ))
        .child(motor_connection_button(
            index,
            "Carrier",
            DriveShaft::Carrier,
            motor.connection,
            cx,
        ))
        .child(motor_connection_button(
            index,
            "Ring",
            DriveShaft::Ring,
            motor.connection,
            cx,
        ));

    let control_mode_buttons = div()
        .flex()
        .gap_1()
        .child(motor_control_mode_button(
            index,
            "Voltage",
            MotorControlMode::Voltage,
            motor.control_mode,
            cx,
        ))
        .child(motor_control_mode_button(
            index,
            "Target speed",
            MotorControlMode::TargetSpeed,
            motor.control_mode,
            cx,
        ));

    let (voltage_label, voltage_value, voltage_disabled, target_speed_label, target_speed_value) =
        match motor.control_mode {
            MotorControlMode::Voltage => {
                let derived_speed_rpm = if motor.enabled {
                    motor.back_emf_speed_rad_s() * 60.0 / std::f32::consts::TAU
                } else {
                    speed_rpm
                };
                (
                    "Supply voltage",
                    motor.voltage_v,
                    false,
                    "Speed from back-EMF",
                    derived_speed_rpm.clamp(-12_000.0, 12_000.0),
                )
            }
            MotorControlMode::TargetSpeed => (
                "Applied voltage",
                motor.applied_voltage_v,
                true,
                "Target speed",
                motor.target_speed_rad_s * 60.0 / std::f32::consts::TAU,
            ),
        };
    let target_speed_disabled = motor.control_mode == MotorControlMode::Voltage;
    let control_result = format!(
        "{speed_rpm:.1} RPM actual | {:.2} A | {:.3} Nm",
        motor.current_a, motor.torque_nm
    );

    let mut panel = div()
        .flex()
        .flex_col()
        .gap_2()
        .p_2()
        .rounded_md()
        .bg(rgb(0x273449))
        .child(
            div()
                .flex()
                .justify_between()
                .items_center()
                .child(div().text_sm().child(label))
                .child(motor_enabled_button(index, motor.enabled, cx)),
        )
        .child(div().text_xs().child("Connect to"))
        .child(connection_buttons)
        .child(div().text_xs().child("Control by"))
        .child(control_mode_buttons)
        .child(motor_parameter_slider(
            voltage_label,
            voltage_value,
            "V",
            voltage_slider,
            rgb(0xfbbf24),
            voltage_disabled,
        ))
        .child(motor_parameter_slider(
            target_speed_label,
            target_speed_value,
            "RPM",
            target_speed_slider,
            rgb(0xfbbf24),
            target_speed_disabled,
        ));
    if motor.control_mode == MotorControlMode::TargetSpeed {
        panel = panel.child(motor_target_reset_button(index, cx));
    }
    panel
        .child(motor_parameter_slider(
            "Winding resistance",
            motor.winding_resistance_ohm,
            "ohm",
            resistance_slider,
            rgb(0xf97316),
            false,
        ))
        .child(motor_parameter_slider(
            "Motor constant (Kt = Ke)",
            motor.motor_constant,
            "Nm/A",
            constant_slider,
            rgb(0xf472b6),
            false,
        ))
        .child(motor_parameter_slider(
            "Breakaway friction",
            motor.static_friction_torque_nm,
            "Nm",
            static_friction_slider,
            rgb(0xa78bfa),
            false,
        ))
        .child(motor_parameter_slider(
            "Running friction",
            motor.kinetic_friction_torque_nm,
            "Nm",
            kinetic_friction_slider,
            rgb(0x818cf8),
            false,
        ))
        .child(div().text_xs().child(control_result))
}

fn vehicle_control_panel(
    view: &SimulatorView,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    let vehicle = view.vehicle;
    let energy_percent = if vehicle.generator_energy_capacity_j > 0.0 {
        vehicle.generator_energy_j / vehicle.generator_energy_capacity_j * 100.0
    } else {
        0.0
    };
    let arrangement = div()
        .id("gearbox-arrangement-toggle")
        .flex()
        .justify_between()
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(rgb(0x374151))
        .on_click(cx.listener(|view, _, _, cx| view.toggle_gearbox_options(cx)))
        .child(view.gearbox_arrangement.label())
        .child(if view.gearbox_options_expanded {
            "v"
        } else {
            ">"
        });

    let mut controls = div()
        .flex()
        .flex_col()
        .gap_2()
        .p_2()
        .rounded_md()
        .bg(rgb(0x273449))
        .child(div().text_xs().child("Engine / wheels / MG1 shafts"))
        .child(arrangement);
    if view.gearbox_options_expanded {
        for option in GearboxArrangement::ALL {
            controls = controls.child(
                div()
                    .id(("gearbox-arrangement-option", option as u32))
                    .px_2()
                    .py_1()
                    .rounded_md()
                    .cursor_pointer()
                    .bg(if option == view.gearbox_arrangement {
                        rgb(0x2563eb)
                    } else {
                        rgb(0x374151)
                    })
                    .on_click(cx.listener(move |view, _, _, cx| {
                        view.set_gearbox_arrangement(option, cx);
                    }))
                    .child(option.label()),
            );
        }
    }

    controls = controls
        .child(
            div()
                .text_xs()
                .child("Hold W / Up to accelerate; hold S / Down / Space to brake."),
        )
        .child(vehicle_parameter_slider(
            "Accelerator",
            format!("{:.0}%", vehicle.throttle * 100.0),
            &view.vehicle_throttle_slider,
            rgb(0x22c55e),
        ))
        .child(vehicle_parameter_slider(
            "Brake",
            format!("{:.0}%", vehicle.brake * 100.0),
            &view.vehicle_brake_slider,
            rgb(0xef4444),
        ));

    let setup_toggle = div()
        .id("vehicle-setup-toggle")
        .flex()
        .justify_between()
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(rgb(0x374151))
        .on_click(cx.listener(|view, _, _, cx| view.toggle_vehicle_setup(cx)))
        .child("Vehicle setup")
        .child(if view.vehicle_setup_expanded {
            "v"
        } else {
            ">"
        });
    controls = controls.child(setup_toggle);
    if view.vehicle_setup_expanded {
        controls = controls
            .child(vehicle_parameter_slider(
                "Vehicle mass",
                format!("{:.0} kg", vehicle.mass_kg),
                &view.vehicle_mass_slider,
                rgb(0x60a5fa),
            ))
            .child(vehicle_parameter_slider(
                "Peak engine torque",
                format!("{:.0} Nm", vehicle.peak_engine_torque_nm),
                &view.vehicle_peak_torque_slider,
                rgb(0xf97316),
            ))
            .child(vehicle_parameter_slider(
                "Peak engine power",
                format!("{:.0} kW", vehicle.peak_engine_power_w / 1_000.0),
                &view.vehicle_peak_power_slider,
                rgb(0xf97316),
            ))
            .child(vehicle_parameter_slider(
                "Engine redline",
                format!("{:.0} RPM", vehicle.engine_redline_rpm),
                &view.vehicle_redline_slider,
                rgb(0xf97316),
            ))
            .child(vehicle_parameter_slider(
                "Tire grip",
                format!("{:.2} mu", vehicle.tire_friction_coefficient),
                &view.vehicle_tire_grip_slider,
                rgb(0xa3e635),
            ))
            .child(vehicle_parameter_slider(
                "Aerodynamic drag area",
                format!("{:.2} m2", vehicle.drag_area_m2),
                &view.vehicle_drag_area_slider,
                rgb(0x38bdf8),
            ))
            .child(vehicle_parameter_slider(
                "Downforce area",
                format!("{:.2} m2", vehicle.downforce_area_m2),
                &view.vehicle_downforce_area_slider,
                rgb(0x38bdf8),
            ))
            .child(vehicle_parameter_slider(
                "Rolling resistance",
                format!("{:.3}", vehicle.rolling_resistance_coefficient),
                &view.vehicle_rolling_resistance_slider,
                rgb(0x94a3b8),
            ))
            .child(vehicle_parameter_slider(
                "MG1 generator torque",
                format!("{:.0} Nm", vehicle.generator_max_torque_nm),
                &view.vehicle_generator_torque_slider,
                rgb(0xc084fc),
            ))
            .child(vehicle_parameter_slider(
                "MG1 generator power",
                format!("{:.0} kW", vehicle.generator_max_power_w / 1_000.0),
                &view.vehicle_generator_power_slider,
                rgb(0xc084fc),
            ))
            .child(vehicle_parameter_slider(
                "MG2 drive torque",
                format!("{:.0} Nm", vehicle.traction_motor_max_torque_nm),
                &view.vehicle_traction_motor_torque_slider,
                rgb(0x22c55e),
            ))
            .child(vehicle_parameter_slider(
                "MG2 drive power",
                format!("{:.0} kW", vehicle.traction_motor_max_power_w / 1_000.0),
                &view.vehicle_traction_motor_power_slider,
                rgb(0x22c55e),
            ))
            .child(vehicle_parameter_slider(
                "MG2 maximum voltage",
                format!("{:.0} V", vehicle.traction_motor_max_voltage_v),
                &view.vehicle_traction_motor_voltage_slider,
                rgb(0x22c55e),
            ))
            .child(vehicle_parameter_slider(
                "Energy store capacity",
                format!(
                    "{:.1} MJ",
                    vehicle.generator_energy_capacity_j / 1_000_000.0
                ),
                &view.vehicle_energy_capacity_slider,
                rgb(0xc084fc),
            ));
    }

    controls
        .child(div().text_xs().child(format!(
            "{:.1} km/h | {:.0} RPM engine | {:.0} kW engine",
            vehicle.speed_m_s * 3.6,
            vehicle.engine_rpm,
            vehicle.engine_power_w / 1_000.0
        )))
        .child(div().text_xs().child(format!(
            "MG1 {:+.0} kW | MG2 {:+.0} kW | energy {:.0}% | tire force {:.0} N",
            vehicle.generator_power_w / 1_000.0,
            vehicle.traction_motor_power_w / 1_000.0,
            energy_percent,
            vehicle.tire_force_n
        )))
        .child(div().text_xs().child(format!(
            "Acceleration {:.2} m/s2 | distance {:.0} m",
            vehicle.acceleration_m_s2, vehicle.distance_m
        )))
        .child(
            div()
                .text_xs()
                .child("MG1 power-split and wheel-connected MG2; longitudinal model only."),
        )
}

fn nissan_control_panel(view: &SimulatorView, cx: &mut Context<SimulatorView>) -> impl IntoElement {
    let nissan = view.nissan;
    let arrangement = div()
        .id("nissan-arrangement-toggle")
        .flex()
        .justify_between()
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(rgb(0x374151))
        .on_click(cx.listener(|view, _, _, cx| view.toggle_nissan_options(cx)))
        .child(view.nissan_arrangement.label())
        .child(if view.nissan_options_expanded {
            "v"
        } else {
            ">"
        });
    let mut controls = div()
        .flex()
        .flex_col()
        .gap_2()
        .p_2()
        .rounded_md()
        .bg(rgb(0x273449))
        .child(div().text_xs().child("Traction / wheels / flywheel shafts"))
        .child(arrangement);
    if view.nissan_options_expanded {
        for option in NissanArrangement::ALL {
            controls = controls.child(
                div()
                    .id(("nissan-arrangement-option", option as u32))
                    .px_2()
                    .py_1()
                    .rounded_md()
                    .cursor_pointer()
                    .bg(if option == view.nissan_arrangement {
                        rgb(0x2563eb)
                    } else {
                        rgb(0x374151)
                    })
                    .on_click(cx.listener(move |view, _, _, cx| {
                        view.set_nissan_arrangement(option, cx);
                    }))
                    .child(option.label()),
            );
        }
    }

    controls = controls
        .child(
            div()
                .text_xs()
                .child("Hold W / Up to accelerate; hold S / Down / Space to brake."),
        )
        .child(vehicle_parameter_slider(
            "Accelerator",
            format!("{:.0}%", nissan.throttle * 100.0),
            &view.vehicle_throttle_slider,
            rgb(0x22c55e),
        ))
        .child(vehicle_parameter_slider(
            "Brake",
            format!("{:.0}%", nissan.brake * 100.0),
            &view.vehicle_brake_slider,
            rgb(0xef4444),
        ))
        .child(div().text_xs().child(format!(
            "{:.1} km/h | traction {:.0} RPM | flywheel {:.0} RPM",
            nissan.speed_m_s * 3.6,
            nissan.traction_motor_rpm,
            nissan.flywheel_motor_rpm
        )))
        .child(div().text_xs().child(format!(
            "Battery {:+.0} kW | flywheel {:+.0} kW | acceleration {:.2} m/s2",
            nissan.battery_power_w / 1_000.0,
            -nissan.flywheel_motor_power_w / 1_000.0,
            nissan.acceleration_m_s2
        )))
        .child(div().text_xs().child(format!(
            "Distance {:.0} m | tire force {:.0} N",
            nissan.distance_m, nissan.tire_force_n
        )));
    controls
}

fn vehicle_parameter_slider(
    label: &'static str,
    value: String,
    slider: &Entity<SliderState>,
    color: Rgba,
) -> impl IntoElement {
    div()
        .flex()
        .flex_col()
        .gap_1()
        .child(div().flex().justify_between().child(label).child(value))
        .child(
            Slider::new(slider)
                .w_full()
                .h(px(24.0))
                .bg(color)
                .text_color(rgb(0xffffff)),
        )
}

fn motor_target_reset_button(
    motor_index: usize,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    div()
        .id(("motor-target-reset", motor_index as u32))
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(rgb(0x374151))
        .on_click(cx.listener(move |view, _, window, cx| {
            view.reset_motor_target_speed(motor_index, window, cx);
        }))
        .child("Reset target to 0 RPM")
}

fn motor_control_mode_button(
    motor_index: usize,
    label: &'static str,
    mode: MotorControlMode,
    selected: MotorControlMode,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    let mode_id = match mode {
        MotorControlMode::Voltage => 0_u32,
        MotorControlMode::TargetSpeed => 1,
    };
    div()
        .id(("motor-control-mode", (motor_index * 2) as u32 + mode_id))
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(if mode == selected {
            rgb(0x2563eb)
        } else {
            rgb(0x374151)
        })
        .on_click(cx.listener(move |view, _, _, cx| {
            view.set_motor_control_mode(motor_index, mode, cx);
        }))
        .child(label)
}

fn motor_connection_button(
    motor_index: usize,
    label: &'static str,
    shaft: DriveShaft,
    selected: DriveShaft,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    let shaft_id = match shaft {
        DriveShaft::Disconnected => 0_u32,
        DriveShaft::Sun => 1,
        DriveShaft::Carrier => 2,
        DriveShaft::Ring => 3,
    };
    div()
        .id(("motor-connection", (motor_index * 4) as u32 + shaft_id))
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(if shaft == selected {
            rgb(0x2563eb)
        } else {
            rgb(0x374151)
        })
        .on_click(cx.listener(move |view, _, _, cx| {
            view.set_motor_connection(motor_index, shaft, cx);
        }))
        .child(label)
}

fn motor_enabled_button(
    motor_index: usize,
    enabled: bool,
    cx: &mut Context<SimulatorView>,
) -> impl IntoElement {
    div()
        .id(("motor-enabled", motor_index as u32))
        .px_2()
        .py_1()
        .rounded_md()
        .cursor_pointer()
        .bg(if enabled {
            rgb(0x15803d)
        } else {
            rgb(0x374151)
        })
        .on_click(cx.listener(move |view, _, _, cx| {
            view.toggle_motor(motor_index, cx);
        }))
        .child(if enabled { "Enabled" } else { "Disabled" })
}

fn vehicle_telemetry_hud(vehicle: RaceVehicle) -> impl IntoElement {
    let battery_charge = if vehicle.generator_energy_capacity_j > 0.0 {
        (vehicle.generator_energy_j / vehicle.generator_energy_capacity_j).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let battery_power = vehicle.battery_power_w();
    let battery_power_color = if battery_power >= 0.0 {
        rgb(0xf97316)
    } else {
        rgb(0x22c55e)
    };
    let battery_power_label = if battery_power >= 0.0 {
        format!("{:.0} kW discharge", battery_power / 1_000.0)
    } else {
        format!("{:.0} kW charge", -battery_power / 1_000.0)
    };

    div()
        .flex()
        .flex_col()
        .gap_2()
        .w_full()
        .p_2()
        .bg(rgb(0x111827))
        .child(
            div()
                .flex()
                .gap_2()
                .child(telemetry_card(
                    "Battery charge",
                    format!(
                        "{:.0}%  ({:.2} MJ)",
                        battery_charge * 100.0,
                        vehicle.generator_energy_j / 1_000_000.0
                    ),
                    battery_charge,
                    rgb(0x22c55e),
                ))
                .child(telemetry_card(
                    "Battery power",
                    battery_power_label,
                    battery_power.abs() / 1_000_000.0,
                    battery_power_color,
                ))
                .child(telemetry_card(
                    "Flywheel energy (1 MJ scale)",
                    format!("{:.0} kJ", vehicle.flywheel_energy_j / 1_000.0),
                    vehicle.flywheel_energy_j / 1_000_000.0,
                    rgb(0xc084fc),
                )),
        )
        .child(
            div()
                .flex()
                .gap_2()
                .child(telemetry_card(
                    "Vehicle speed",
                    format!("{:.0} km/h", vehicle.speed_m_s * 3.6),
                    vehicle.speed_m_s.max(0.0) * 3.6 / 400.0,
                    rgb(0x38bdf8),
                ))
                .child(telemetry_card(
                    "Engine RPM",
                    format!(
                        "{:.0} / {:.0}",
                        vehicle.engine_rpm, vehicle.engine_redline_rpm
                    ),
                    vehicle.engine_rpm / vehicle.engine_redline_rpm,
                    rgb(0xfbbf24),
                )),
        )
}

fn nissan_telemetry_hud(nissan: NissanDrivetrain) -> impl IntoElement {
    let battery_charge = (nissan.battery_energy_j / nissan.battery_capacity_j).clamp(0.0, 1.0);
    let flywheel_charge = (nissan.flywheel_energy_j / nissan.flywheel_capacity_j).clamp(0.0, 1.0);
    let battery_power_color = if nissan.battery_power_w >= 0.0 {
        rgb(0xf97316)
    } else {
        rgb(0x22c55e)
    };
    let battery_power_label = if nissan.battery_power_w >= 0.0 {
        format!("{:.0} kW discharge", nissan.battery_power_w / 1_000.0)
    } else {
        format!("{:.0} kW charge", -nissan.battery_power_w / 1_000.0)
    };

    div()
        .flex()
        .flex_col()
        .gap_2()
        .w_full()
        .p_2()
        .bg(rgb(0x111827))
        .child(
            div()
                .flex()
                .gap_2()
                .child(telemetry_card(
                    "Battery charge",
                    format!(
                        "{:.0}% ({:.1} kWh)",
                        battery_charge * 100.0,
                        nissan.battery_energy_j / 3_600_000.0
                    ),
                    battery_charge,
                    rgb(0x22c55e),
                ))
                .child(telemetry_card(
                    "Battery power",
                    battery_power_label,
                    nissan.battery_power_w.abs() / 500_000.0,
                    battery_power_color,
                ))
                .child(telemetry_card(
                    "Flywheel energy",
                    format!(
                        "{:.0} kJ / {:.0} kJ",
                        nissan.flywheel_energy_j / 1_000.0,
                        nissan.flywheel_capacity_j / 1_000.0
                    ),
                    flywheel_charge,
                    rgb(0xc084fc),
                )),
        )
        .child(
            div()
                .flex()
                .gap_2()
                .child(telemetry_card(
                    "Vehicle speed",
                    format!("{:.0} km/h", nissan.speed_m_s * 3.6),
                    nissan.speed_m_s.max(0.0) * 3.6 / 400.0,
                    rgb(0x38bdf8),
                ))
                .child(telemetry_card(
                    "Traction motor RPM",
                    format!("{:.0}", nissan.traction_motor_rpm),
                    nissan.traction_motor_rpm / 100_000.0,
                    rgb(0xfbbf24),
                ))
                .child(telemetry_card(
                    "Flywheel motor RPM",
                    format!("{:.0}", nissan.flywheel_motor_rpm.abs()),
                    nissan.flywheel_motor_rpm.abs() / 100_000.0,
                    rgb(0xc084fc),
                )),
        )
}

fn telemetry_card(
    label: &'static str,
    value: String,
    fraction: f32,
    color: Rgba,
) -> impl IntoElement {
    div()
        .flex_1()
        .flex()
        .flex_col()
        .gap_1()
        .p_2()
        .rounded_md()
        .bg(rgb(0x273449))
        .child(div().text_xs().child(label))
        .child(div().text_sm().child(value))
        .child(
            div()
                .w(px(90.0))
                .h(px(5.0))
                .rounded_sm()
                .bg(rgb(0x111827))
                .child(
                    div()
                        .w(px(90.0 * fraction.clamp(0.0, 1.0)))
                        .h(px(5.0))
                        .rounded_sm()
                        .bg(color),
                ),
        )
}

fn motor_parameter_slider(
    label: &'static str,
    value: f32,
    unit: &'static str,
    slider: &Entity<SliderState>,
    color: Rgba,
    disabled: bool,
) -> impl IntoElement {
    div()
        .flex()
        .flex_col()
        .gap_1()
        .child(
            div()
                .flex()
                .justify_between()
                .child(label)
                .child(if unit == "RPM" {
                    format!("{value:.0} {unit}")
                } else {
                    format!("{value:.3} {unit}")
                }),
        )
        .child(
            Slider::new(slider)
                .w_full()
                .h(px(24.0))
                .bg(color)
                .text_color(rgb(0xffffff))
                .disabled(disabled),
        )
}

fn shaft_speed_rpm(shaft: DriveShaft, speeds: ShaftSpeeds) -> f32 {
    match shaft {
        DriveShaft::Disconnected => 0.0,
        DriveShaft::Sun => speeds.sun_rps * 60.0,
        DriveShaft::Carrier => speeds.carrier_rps * 60.0,
        DriveShaft::Ring => speeds.ring_rps * 60.0,
    }
}

fn tooth_slider(
    label: &'static str,
    value: u16,
    slider: &Entity<SliderState>,
    disabled: bool,
    color: Rgba,
) -> impl IntoElement {
    div()
        .flex()
        .flex_col()
        .gap_1()
        .child(
            div()
                .flex()
                .justify_between()
                .child(label)
                .child(value.to_string()),
        )
        .child(
            Slider::new(slider)
                .w_full()
                .h(px(28.0))
                .bg(color)
                .text_color(rgb(0xffffff))
                .disabled(disabled),
        )
}

fn manual_speed_slider(
    label: &'static str,
    value: f32,
    slider: &Entity<SliderState>,
    disabled: bool,
    color: Rgba,
) -> impl IntoElement {
    div()
        .flex()
        .flex_col()
        .gap_1()
        .child(
            div()
                .flex()
                .justify_between()
                .child(label)
                .child(format!("{value:.2} RPM")),
        )
        .child(
            Slider::new(slider)
                .w_full()
                .h(px(28.0))
                .bg(color)
                .text_color(rgb(0xffffff))
                .disabled(disabled),
        )
}

fn paint_ring(
    window: &mut Window,
    center: Point<Pixels>,
    outer_outline: &[Point2],
    inner_outline: &[Point2],
    ring_teeth: u16,
    angle_deg: f32,
) {
    let mut inner_outline = inner_outline.to_vec();
    if geometry::signed_area(outer_outline) * geometry::signed_area(&inner_outline) > 0.0 {
        inner_outline.reverse();
    }

    let mut builder = PathBuilder::fill();
    append_contour(
        &mut builder,
        center,
        outer_outline,
        Point2::default(),
        angle_deg,
    );
    append_contour(
        &mut builder,
        center,
        &inner_outline,
        Point2::default(),
        angle_deg,
    );
    let path = builder.build().expect("ring path should be valid");
    window.paint_path(path, rgb(0x88ff88));

    let mark = rotate(
        Point2::new(
            0.0,
            -(geometry::pitch_radius(ring_teeth) + RING_MARGIN / 2.0),
        ),
        angle_deg,
    );
    paint_circle(window, center, mark, MARK_RADIUS, 0.0, rgb(0x000000));
}

fn paint_external_gear(
    window: &mut Window,
    center: Point<Pixels>,
    translation: Point2,
    outline: &[Point2],
    teeth: u16,
    angle_deg: f32,
    color: Rgba,
) {
    paint_polygon(window, center, outline, angle_deg, color, translation);

    let axle_radius = (geometry::pitch_radius(teeth) - 20.0).clamp(1.0, 20.0);
    paint_circle(
        window,
        center,
        translation,
        axle_radius,
        angle_deg,
        rgb(0xffffff),
    );

    let marker = rotate(
        Point2::new(0.0, -(geometry::pitch_radius(teeth) - 10.0)),
        angle_deg,
    );
    let marker = Point2::new(translation.x + marker.x, translation.y + marker.y);
    paint_circle(window, center, marker, MARK_RADIUS, 0.0, rgb(0x000000));
}

fn paint_polygon(
    window: &mut Window,
    center: Point<Pixels>,
    outline: &[Point2],
    angle_deg: f32,
    color: Rgba,
    translation: Point2,
) {
    if outline.len() < 3 {
        return;
    }

    let mut builder = PathBuilder::fill();
    append_contour(&mut builder, center, outline, translation, angle_deg);
    let path = builder.build().expect("gear path should be valid");
    window.paint_path(path, color);
}

fn paint_circle(
    window: &mut Window,
    center: Point<Pixels>,
    translation: Point2,
    radius: f32,
    angle_deg: f32,
    color: Rgba,
) {
    let outline = geometry::circle_outline(radius, 48);
    paint_polygon(window, center, &outline, angle_deg, color, translation);
}

fn append_contour(
    builder: &mut PathBuilder,
    center: Point<Pixels>,
    outline: &[Point2],
    translation: Point2,
    angle_deg: f32,
) {
    let mut points = outline.iter().copied();
    let Some(first) = points.next() else {
        return;
    };

    builder.move_to(to_screen(center, transform(first, translation, angle_deg)));
    for point in points {
        builder.line_to(to_screen(center, transform(point, translation, angle_deg)));
    }
    builder.close();
}

fn transform(point: Point2, translation: Point2, angle_deg: f32) -> Point2 {
    let rotated = rotate(point, angle_deg);
    Point2::new(rotated.x + translation.x, rotated.y + translation.y)
}

fn rotate(point: Point2, angle_deg: f32) -> Point2 {
    let (sin, cos) = angle_deg.to_radians().sin_cos();
    Point2::new(point.x * cos - point.y * sin, point.x * sin + point.y * cos)
}

fn to_screen(center: Point<Pixels>, local: Point2) -> Point<Pixels> {
    point(center.x + px(local.x), center.y + px(local.y))
}

fn carrier_arm(planet_center: Point2, width: f32) -> [Point2; 4] {
    let length = planet_center.length();
    let direction = Point2::new(planet_center.x / length, planet_center.y / length);
    let perpendicular = Point2::new(-direction.y * width / 2.0, direction.x * width / 2.0);
    let start = Point2::new(direction.x * 22.0, direction.y * 22.0);
    let end = Point2::new(
        planet_center.x - direction.x * 6.0,
        planet_center.y - direction.y * 6.0,
    );

    [
        Point2::new(start.x + perpendicular.x, start.y + perpendicular.y),
        Point2::new(end.x + perpendicular.x, end.y + perpendicular.y),
        Point2::new(end.x - perpendicular.x, end.y - perpendicular.y),
        Point2::new(start.x - perpendicular.x, start.y - perpendicular.y),
    ]
}

#[cfg(test)]
mod tests {
    use super::{VehicleControlKey, VehicleKeyboardControls};

    #[test]
    fn vehicle_keyboard_controls_hold_release_and_prioritize_braking() {
        let mut controls = VehicleKeyboardControls::default();

        assert!(controls.set_pressed(VehicleControlKey::AcceleratorW, true));
        assert_eq!(controls.control_values(), (1.0, 0.0));

        assert!(controls.set_pressed(VehicleControlKey::BrakeSpace, true));
        assert_eq!(controls.control_values(), (0.0, 1.0));

        assert!(controls.set_pressed(VehicleControlKey::BrakeSpace, false));
        assert_eq!(controls.control_values(), (1.0, 0.0));

        assert!(controls.set_pressed(VehicleControlKey::AcceleratorW, false));
        assert_eq!(controls.control_values(), (0.0, 0.0));
    }

    #[test]
    fn vehicle_keyboard_alternative_keys_remain_pressed_independently() {
        let mut controls = VehicleKeyboardControls::default();

        assert!(controls.set_pressed(VehicleControlKey::AcceleratorW, true));
        assert!(controls.set_pressed(VehicleControlKey::AcceleratorUp, true));
        assert!(controls.set_pressed(VehicleControlKey::AcceleratorW, false));
        assert_eq!(controls.control_values(), (1.0, 0.0));

        assert!(controls.set_pressed(VehicleControlKey::AcceleratorUp, false));
        assert_eq!(controls.control_values(), (0.0, 0.0));
    }

    #[test]
    fn vehicle_control_keys_match_gpui_key_names() {
        assert!(matches!(
            VehicleControlKey::from_key("W"),
            Some(VehicleControlKey::AcceleratorW)
        ));
        assert!(matches!(
            VehicleControlKey::from_key("up"),
            Some(VehicleControlKey::AcceleratorUp)
        ));
        assert!(matches!(
            VehicleControlKey::from_key("down"),
            Some(VehicleControlKey::BrakeDown)
        ));
        assert!(matches!(
            VehicleControlKey::from_key("space"),
            Some(VehicleControlKey::BrakeSpace)
        ));
        assert!(VehicleControlKey::from_key("escape").is_none());
    }
}
