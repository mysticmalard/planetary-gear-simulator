// SPDX-FileCopyrightText: 2026 MysticMalard
// SPDX-License-Identifier: GPL-3.0-only
// Planetary animation logic also contains MIT-licensed material; see THIRD_PARTY_NOTICES.

use std::f32::consts::PI;

use crate::geometry::Point2;
use crate::vehicle::{GearboxArrangement, NissanArrangement, NissanDrivetrain, RaceVehicle};

const REVOLUTIONS_TO_RADIANS: f32 = 2.0 * PI;
const FIXED_STEP_SECONDS: f32 = 1.0 / 120.0;
const VISUAL_ROTATION_SCALE: f32 = 1.0 / 600.0;
const MAX_VISUAL_GEAR_RPM: f32 = 100.0;
const MAX_MOTOR_VOLTAGE_V: f32 = 12.0;
const SPEED_CONTROLLER_BANDWIDTH_RAD_S: f32 = 30.0;
const SPEED_CONTROLLER_DERIVATIVE_TIME_CONSTANT_SECONDS: f32 = 0.02;
const STATIC_FRICTION_SPEED_EPSILON_RAD_S: f32 = 0.0001;
const STEEL_DENSITY_KG_M3: f32 = 7_850.0;
const GEAR_FACE_WIDTH_M: f32 = 0.01;
const CARRIER_PLATE_WIDTH_M: f32 = 0.002;

#[derive(Clone, Copy)]
pub(crate) struct GearTeeth {
    pub sun: u16,
    pub planet: u16,
    pub ring: u16,
    pub num_planets: usize,
}

#[derive(Clone, Copy)]
pub(crate) struct PlanetPose {
    pub center: Point2,
    pub angle_deg: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum SolveFor {
    Sun,
    #[default]
    Planet,
    Ring,
}

#[derive(Clone, Copy)]
pub(crate) enum GearPart {
    Sun,
    Planet,
    Ring,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum SpeedSolveFor {
    Sun,
    #[default]
    Carrier,
    Ring,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum DriveMode {
    #[default]
    Manual,
    Motors,
    Vehicle,
    Nissan,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum DriveShaft {
    #[default]
    Disconnected,
    Sun,
    Carrier,
    Ring,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum MotorControlMode {
    #[default]
    Voltage,
    TargetSpeed,
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ShaftSpeeds {
    pub sun_rps: f32,
    pub carrier_rps: f32,
    pub ring_rps: f32,
}

impl ShaftSpeeds {
    pub(crate) fn angular_speeds(self) -> [f32; 3] {
        [
            self.sun_rps * REVOLUTIONS_TO_RADIANS,
            self.carrier_rps * REVOLUTIONS_TO_RADIANS,
            self.ring_rps * REVOLUTIONS_TO_RADIANS,
        ]
    }

    pub(crate) fn set_manual_speed(
        &mut self,
        gears: GearTeeth,
        solve_for: SpeedSolveFor,
        shaft: SpeedSolveFor,
        revolutions_per_minute: f32,
    ) {
        if shaft == solve_for {
            return;
        }

        let value = revolutions_per_minute.clamp(-20.0, 20.0) / 60.0;
        match shaft {
            SpeedSolveFor::Sun => self.sun_rps = value,
            SpeedSolveFor::Carrier => self.carrier_rps = value,
            SpeedSolveFor::Ring => self.ring_rps = value,
        }
        self.update_derived_speed(gears, solve_for);
    }

    pub(crate) fn update_derived_speed(&mut self, gears: GearTeeth, solve_for: SpeedSolveFor) {
        let sun_teeth = f32::from(gears.sun);
        let ring_teeth = f32::from(gears.ring);
        let total_teeth = sun_teeth + ring_teeth;

        match solve_for {
            SpeedSolveFor::Sun => {
                self.sun_rps =
                    (total_teeth * self.carrier_rps - ring_teeth * self.ring_rps) / sun_teeth;
            }
            SpeedSolveFor::Carrier => {
                self.carrier_rps =
                    (sun_teeth * self.sun_rps + ring_teeth * self.ring_rps) / total_teeth;
            }
            SpeedSolveFor::Ring => {
                self.ring_rps =
                    (total_teeth * self.carrier_rps - sun_teeth * self.sun_rps) / ring_teeth;
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct DcMotor {
    pub connection: DriveShaft,
    pub enabled: bool,
    pub control_mode: MotorControlMode,
    pub voltage_v: f32,
    pub applied_voltage_v: f32,
    pub target_speed_rad_s: f32,
    pub winding_resistance_ohm: f32,
    pub motor_constant: f32,
    pub rotor_inertia_kg_m2: f32,
    pub static_friction_torque_nm: f32,
    pub kinetic_friction_torque_nm: f32,
    pub current_a: f32,
    pub torque_nm: f32,
    previous_speed_rad_s: Option<f32>,
}

impl DcMotor {
    pub(crate) fn back_emf_speed_rad_s(self) -> f32 {
        (self.applied_voltage_v - self.current_a * self.winding_resistance_ohm)
            / self.motor_constant
    }

    fn electrical_output_at_voltage(self, voltage_v: f32, shaft_speed_rad_s: f32) -> (f32, f32) {
        if !self.enabled || self.connection == DriveShaft::Disconnected {
            return (0.0, 0.0);
        }

        let current =
            (voltage_v - self.motor_constant * shaft_speed_rad_s) / self.winding_resistance_ohm;
        (current, self.motor_constant * current)
    }

    fn command_voltage(&mut self, shaft_speed_rad_s: f32, elapsed_seconds: f32) -> f32 {
        if !self.enabled || self.connection == DriveShaft::Disconnected {
            self.applied_voltage_v = 0.0;
            self.previous_speed_rad_s = None;
            return 0.0;
        }

        let voltage = match self.control_mode {
            MotorControlMode::Voltage => self.voltage_v,
            MotorControlMode::TargetSpeed => {
                // Feed-forward offsets back-EMF and running friction.
                let speed_error = self.target_speed_rad_s - shaft_speed_rad_s;
                let proportional_gain = self.motor_constant
                    + self.winding_resistance_ohm
                        * self.rotor_inertia_kg_m2
                        * SPEED_CONTROLLER_BANDWIDTH_RAD_S
                        / self.motor_constant;
                let derivative_gain =
                    proportional_gain * SPEED_CONTROLLER_DERIVATIVE_TIME_CONSTANT_SECONDS;
                let speed_derivative = self
                    .previous_speed_rad_s
                    .map(|previous| (shaft_speed_rad_s - previous) / elapsed_seconds)
                    .unwrap_or(0.0);
                self.previous_speed_rad_s = Some(shaft_speed_rad_s);
                let feed_forward_voltage = self.motor_constant * self.target_speed_rad_s
                    + self.winding_resistance_ohm * self.kinetic_friction_torque_nm
                        / self.motor_constant
                        * self.target_speed_rad_s.signum();
                feed_forward_voltage + proportional_gain * speed_error
                    - derivative_gain * speed_derivative
            }
        }
        .clamp(-MAX_MOTOR_VOLTAGE_V, MAX_MOTOR_VOLTAGE_V);
        self.applied_voltage_v = voltage;
        voltage
    }

    pub(crate) fn set_control_mode(&mut self, mode: MotorControlMode) {
        if self.control_mode != mode {
            self.control_mode = mode;
            self.previous_speed_rad_s = None;
        }
    }
}

impl Default for DcMotor {
    fn default() -> Self {
        Self {
            connection: DriveShaft::Disconnected,
            enabled: false,
            control_mode: MotorControlMode::Voltage,
            voltage_v: 12.0,
            applied_voltage_v: 0.0,
            target_speed_rad_s: 0.0,
            winding_resistance_ohm: 2.0,
            motor_constant: 0.05,
            rotor_inertia_kg_m2: 0.0001,
            static_friction_torque_nm: 0.02,
            kinetic_friction_torque_nm: 0.01,
            current_a: 0.0,
            torque_nm: 0.0,
            previous_speed_rad_s: None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct MotorSystem {
    pub motors: [DcMotor; 2],
}

impl Default for MotorSystem {
    fn default() -> Self {
        let mut first = DcMotor::default();
        first.connection = DriveShaft::Sun;
        first.enabled = true;
        let mut second = DcMotor::default();
        second.connection = DriveShaft::Carrier;
        Self {
            motors: [first, second],
        }
    }
}

impl MotorSystem {
    fn advance_one_step(&mut self, gears: GearTeeth, speeds: &mut ShaftSpeeds) {
        let shaft_speeds = speeds.angular_speeds();
        let mut shaft_torques = [0.0; 3];
        let mut static_friction_limits = [0.0; 3];
        let mut kinetic_friction_torques = [0.0; 3];
        for motor in &mut self.motors {
            let shaft_index = match motor.connection {
                DriveShaft::Disconnected => None,
                DriveShaft::Sun => Some(0),
                DriveShaft::Carrier => Some(1),
                DriveShaft::Ring => Some(2),
            };
            let Some(shaft_index) = shaft_index else {
                motor.current_a = 0.0;
                motor.torque_nm = 0.0;
                motor.applied_voltage_v = 0.0;
                motor.previous_speed_rad_s = None;
                continue;
            };

            static_friction_limits[shaft_index] += motor.static_friction_torque_nm;
            kinetic_friction_torques[shaft_index] += motor.kinetic_friction_torque_nm;
            let voltage = motor.command_voltage(shaft_speeds[shaft_index], FIXED_STEP_SECONDS);
            let (current, torque) =
                motor.electrical_output_at_voltage(voltage, shaft_speeds[shaft_index]);
            motor.current_a = current;
            motor.torque_nm = torque;
            shaft_torques[shaft_index] += torque;
        }

        let sun_teeth = f32::from(gears.sun);
        let ring_teeth = f32::from(gears.ring);
        let total_teeth = sun_teeth + ring_teeth;
        let carrier_weights = [sun_teeth / total_teeth, ring_teeth / total_teeth];
        let [mut mass_00, mut mass_01, mut mass_11] = planetary_mass_matrix(gears);

        for motor in self.motors {
            let weights = match motor.connection {
                DriveShaft::Disconnected => None,
                DriveShaft::Sun => Some([1.0, 0.0]),
                DriveShaft::Carrier => Some(carrier_weights),
                DriveShaft::Ring => Some([0.0, 1.0]),
            };
            if let Some([weight_0, weight_1]) = weights {
                mass_00 += motor.rotor_inertia_kg_m2 * weight_0.powi(2);
                mass_01 += motor.rotor_inertia_kg_m2 * weight_0 * weight_1;
                mass_11 += motor.rotor_inertia_kg_m2 * weight_1.powi(2);
            }
        }

        let motor_shaft_torques = shaft_torques;
        let mut static_friction_candidates = [false; 3];
        for shaft_index in 0..3 {
            if shaft_speeds[shaft_index].abs() <= STATIC_FRICTION_SPEED_EPSILON_RAD_S {
                static_friction_candidates[shaft_index] = static_friction_limits[shaft_index] > 0.0;
            } else {
                shaft_torques[shaft_index] -=
                    kinetic_friction_torques[shaft_index] * shaft_speeds[shaft_index].signum();
            }
        }

        let torque_0 = shaft_torques[0] + shaft_torques[1] * carrier_weights[0];
        let torque_1 = shaft_torques[2] + shaft_torques[1] * carrier_weights[1];
        let ([acceleration_sun, acceleration_ring], statically_held) = solve_with_static_friction(
            [mass_00, mass_01, mass_11],
            [torque_0, torque_1],
            &mut shaft_torques,
            static_friction_limits,
            carrier_weights,
            static_friction_candidates,
        );

        let mut updated = speeds.angular_speeds();
        updated[0] += acceleration_sun * FIXED_STEP_SECONDS;
        updated[2] += acceleration_ring * FIXED_STEP_SECONDS;
        updated[1] = (sun_teeth * updated[0] + ring_teeth * updated[2]) / total_teeth;

        let mut locked_shafts = statically_held;
        for shaft_index in 0..3 {
            if !locked_shafts[shaft_index]
                && static_friction_limits[shaft_index] > 0.0
                && shaft_speeds[shaft_index].abs() > STATIC_FRICTION_SPEED_EPSILON_RAD_S
                && shaft_speeds[shaft_index] * updated[shaft_index] <= 0.0
                && motor_shaft_torques[shaft_index].abs() <= static_friction_limits[shaft_index]
            {
                locked_shafts[shaft_index] = true;
            }
        }
        apply_static_friction_locks(gears, &mut updated, locked_shafts);
        for motor in &mut self.motors {
            let shaft_index = match motor.connection {
                DriveShaft::Disconnected => None,
                DriveShaft::Sun => Some(0),
                DriveShaft::Carrier => Some(1),
                DriveShaft::Ring => Some(2),
            };
            if shaft_index
                .map(|index| locked_shafts[index])
                .unwrap_or(false)
            {
                motor.previous_speed_rad_s = None;
            }
        }

        speeds.sun_rps = updated[0] / REVOLUTIONS_TO_RADIANS;
        speeds.carrier_rps = updated[1] / REVOLUTIONS_TO_RADIANS;
        speeds.ring_rps = updated[2] / REVOLUTIONS_TO_RADIANS;
    }
}

pub(crate) fn planetary_mass_matrix(gears: GearTeeth) -> [f32; 3] {
    let sun_teeth = f32::from(gears.sun);
    let ring_teeth = f32::from(gears.ring);
    let total_teeth = sun_teeth + ring_teeth;
    let carrier_weights = [sun_teeth / total_teeth, ring_teeth / total_teeth];
    let orbit_radius_m = crate::geometry::pitch_radius(gears.sun + gears.planet) / 1_000.0;

    let sun_inertia = solid_disk_inertia(
        crate::geometry::pitch_radius(gears.sun) / 1_000.0,
        GEAR_FACE_WIDTH_M,
    );
    let ring_pitch_radius_m = crate::geometry::pitch_radius(gears.ring) / 1_000.0;
    let ring_inertia = annular_inertia(
        ring_pitch_radius_m + 0.004,
        ring_pitch_radius_m + 0.020,
        GEAR_FACE_WIDTH_M,
    );
    let carrier_inertia = solid_disk_inertia(orbit_radius_m, CARRIER_PLATE_WIDTH_M);
    let planet_radius_m = crate::geometry::pitch_radius(gears.planet) / 1_000.0;
    let planet_mass = STEEL_DENSITY_KG_M3 * PI * planet_radius_m.powi(2) * GEAR_FACE_WIDTH_M;
    let planet_spin_inertia = 0.5 * planet_mass * planet_radius_m.powi(2);
    let planet_count = gears.num_planets.max(1) as f32;
    let orbit_inertia = planet_count * planet_mass * orbit_radius_m.powi(2);
    let ring_to_planet_ratio = ring_teeth / f32::from(gears.planet);
    let planet_spin_weights = [
        (1.0 - ring_to_planet_ratio) * carrier_weights[0],
        (1.0 - ring_to_planet_ratio) * carrier_weights[1] + ring_to_planet_ratio,
    ];

    let mut mass_00 = sun_inertia + (carrier_inertia + orbit_inertia) * carrier_weights[0].powi(2);
    let mut mass_01 = (carrier_inertia + orbit_inertia) * carrier_weights[0] * carrier_weights[1];
    let mut mass_11 = (carrier_inertia + orbit_inertia) * carrier_weights[1].powi(2) + ring_inertia;
    mass_00 += planet_count * planet_spin_inertia * planet_spin_weights[0].powi(2);
    mass_01 += planet_count * planet_spin_inertia * planet_spin_weights[0] * planet_spin_weights[1];
    mass_11 += planet_count * planet_spin_inertia * planet_spin_weights[1].powi(2);
    [mass_00, mass_01, mass_11]
}

fn solve_with_static_friction(
    mass_matrix: [f32; 3],
    mut generalized_torques: [f32; 2],
    shaft_torques: &mut [f32; 3],
    static_friction_limits: [f32; 3],
    carrier_weights: [f32; 2],
    mut candidates: [bool; 3],
) -> ([f32; 2], [bool; 3]) {
    let [mass_00, mass_01, mass_11] = mass_matrix;
    let determinant = mass_00 * mass_11 - mass_01.powi(2);
    let inverse_mass = [
        [mass_11 / determinant, -mass_01 / determinant],
        [-mass_01 / determinant, mass_00 / determinant],
    ];

    loop {
        let free_acceleration = [
            inverse_mass[0][0] * generalized_torques[0]
                + inverse_mass[0][1] * generalized_torques[1],
            inverse_mass[1][0] * generalized_torques[0]
                + inverse_mass[1][1] * generalized_torques[1],
        ];
        let mut candidate_indices = [0; 2];
        let mut candidate_count = 0;
        for (index, candidate) in candidates.iter().enumerate() {
            if *candidate && candidate_count < candidate_indices.len() {
                candidate_indices[candidate_count] = index;
                candidate_count += 1;
            }
        }

        if candidate_count == 0 {
            return (free_acceleration, candidates);
        }

        let shaft_weights = |index| match index {
            0 => [1.0, 0.0],
            1 => carrier_weights,
            _ => [0.0, 1.0],
        };
        let inverse_mass_times = |weights: [f32; 2]| {
            [
                inverse_mass[0][0] * weights[0] + inverse_mass[0][1] * weights[1],
                inverse_mass[1][0] * weights[0] + inverse_mass[1][1] * weights[1],
            ]
        };
        let dot = |left: [f32; 2], right: [f32; 2]| left[0] * right[0] + left[1] * right[1];

        let first_index = candidate_indices[0];
        let first_weights = shaft_weights(first_index);
        let first_inverse_mass = inverse_mass_times(first_weights);
        let mut reactions = [0.0; 2];
        let mut constrained_acceleration = free_acceleration;

        if candidate_count == 1 {
            reactions[0] =
                -dot(first_weights, free_acceleration) / dot(first_weights, first_inverse_mass);
            constrained_acceleration[0] += first_inverse_mass[0] * reactions[0];
            constrained_acceleration[1] += first_inverse_mass[1] * reactions[0];
        } else {
            let second_index = candidate_indices[1];
            let second_weights = shaft_weights(second_index);
            let second_inverse_mass = inverse_mass_times(second_weights);
            let matrix_00 = dot(first_weights, first_inverse_mass);
            let matrix_01 = dot(first_weights, second_inverse_mass);
            let matrix_11 = dot(second_weights, second_inverse_mass);
            let rhs_0 = -dot(first_weights, free_acceleration);
            let rhs_1 = -dot(second_weights, free_acceleration);
            let constraint_determinant = matrix_00 * matrix_11 - matrix_01.powi(2);
            reactions[0] = (rhs_0 * matrix_11 - matrix_01 * rhs_1) / constraint_determinant;
            reactions[1] = (matrix_00 * rhs_1 - matrix_01 * rhs_0) / constraint_determinant;
            constrained_acceleration[0] +=
                first_inverse_mass[0] * reactions[0] + second_inverse_mass[0] * reactions[1];
            constrained_acceleration[1] +=
                first_inverse_mass[1] * reactions[0] + second_inverse_mass[1] * reactions[1];
        }

        let exceeded_candidate = (0..candidate_count).find(|candidate| {
            reactions[*candidate].abs() > static_friction_limits[candidate_indices[*candidate]]
        });
        if let Some(candidate) = exceeded_candidate {
            let index = candidate_indices[candidate];
            let friction_torque = reactions[candidate].signum() * static_friction_limits[index];
            let weights = shaft_weights(index);
            shaft_torques[index] += friction_torque;
            generalized_torques[0] += weights[0] * friction_torque;
            generalized_torques[1] += weights[1] * friction_torque;
            candidates[index] = false;
        } else {
            return (constrained_acceleration, candidates);
        }
    }
}

fn apply_static_friction_locks(
    gears: GearTeeth,
    shaft_speeds: &mut [f32; 3],
    locked_shafts: [bool; 3],
) {
    let locked_count = locked_shafts.iter().filter(|locked| **locked).count();
    if locked_count == 0 {
        return;
    }
    if locked_count > 1 {
        *shaft_speeds = [0.0; 3];
        return;
    }

    let sun_teeth = f32::from(gears.sun);
    let ring_teeth = f32::from(gears.ring);
    let total_teeth = sun_teeth + ring_teeth;
    if locked_shafts[0] {
        shaft_speeds[0] = 0.0;
        shaft_speeds[1] = ring_teeth * shaft_speeds[2] / total_teeth;
    } else if locked_shafts[1] {
        shaft_speeds[1] = 0.0;
        shaft_speeds[2] = -sun_teeth * shaft_speeds[0] / ring_teeth;
    } else {
        shaft_speeds[2] = 0.0;
        shaft_speeds[1] = sun_teeth * shaft_speeds[0] / total_teeth;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct GearMotion {
    previous_sun_angle_rad: f32,
    previous_carrier_angle_rad: f32,
    previous_ring_angle_rad: f32,
    pub sun_angle_rad: f32,
    pub carrier_angle_rad: f32,
    pub ring_angle_rad: f32,
    accumulator_seconds: f32,
}

impl GearMotion {
    pub(crate) fn advance(
        &mut self,
        gears: GearTeeth,
        speeds: ShaftSpeeds,
        elapsed_seconds: f32,
    ) -> bool {
        let steps = self.take_fixed_steps(elapsed_seconds);
        for _ in 0..steps {
            self.advance_angles(gears, speeds);
        }
        steps > 0
    }

    pub(crate) fn advance_with_vehicle(
        &mut self,
        gears: GearTeeth,
        speeds: &mut ShaftSpeeds,
        vehicle: &mut RaceVehicle,
        arrangement: GearboxArrangement,
        elapsed_seconds: f32,
    ) -> bool {
        let steps = self.take_fixed_steps(elapsed_seconds);
        for _ in 0..steps {
            vehicle.advance_one_step(gears, speeds, arrangement, FIXED_STEP_SECONDS);
            self.advance_angles(gears, *speeds);
        }
        steps > 0
    }

    pub(crate) fn advance_with_nissan(
        &mut self,
        gears: GearTeeth,
        speeds: &mut ShaftSpeeds,
        nissan: &mut NissanDrivetrain,
        arrangement: NissanArrangement,
        elapsed_seconds: f32,
    ) -> bool {
        let steps = self.take_fixed_steps(elapsed_seconds);
        for _ in 0..steps {
            nissan.advance_one_step(gears, speeds, arrangement, FIXED_STEP_SECONDS);
            self.advance_angles(gears, *speeds);
        }
        steps > 0
    }

    pub(crate) fn advance_with_motors(
        &mut self,
        gears: GearTeeth,
        speeds: &mut ShaftSpeeds,
        motors: &mut MotorSystem,
        elapsed_seconds: f32,
    ) -> bool {
        let steps = self.take_fixed_steps(elapsed_seconds);
        for _ in 0..steps {
            motors.advance_one_step(gears, speeds);
            self.advance_angles(gears, *speeds);
        }
        steps > 0
    }

    fn take_fixed_steps(&mut self, elapsed_seconds: f32) -> u32 {
        if !elapsed_seconds.is_finite() || elapsed_seconds <= 0.0 {
            return 0;
        }

        self.accumulator_seconds += elapsed_seconds.min(0.1);
        let mut steps = 0;
        while self.accumulator_seconds >= FIXED_STEP_SECONDS {
            self.accumulator_seconds -= FIXED_STEP_SECONDS;
            steps += 1;
        }
        steps
    }

    fn advance_angles(&mut self, gears: GearTeeth, speeds: ShaftSpeeds) {
        let step =
            FIXED_STEP_SECONDS * REVOLUTIONS_TO_RADIANS * visual_rotation_scale(gears, speeds);
        self.previous_sun_angle_rad = self.sun_angle_rad;
        self.previous_carrier_angle_rad = self.carrier_angle_rad;
        self.previous_ring_angle_rad = self.ring_angle_rad;
        self.sun_angle_rad += speeds.sun_rps * step;
        self.carrier_angle_rad += speeds.carrier_rps * step;
        self.ring_angle_rad += speeds.ring_rps * step;
    }

    pub(crate) fn rendered_angles(self) -> [f32; 3] {
        let interpolation = (self.accumulator_seconds / FIXED_STEP_SECONDS).clamp(0.0, 1.0);
        [
            self.previous_sun_angle_rad
                + (self.sun_angle_rad - self.previous_sun_angle_rad) * interpolation,
            self.previous_carrier_angle_rad
                + (self.carrier_angle_rad - self.previous_carrier_angle_rad) * interpolation,
            self.previous_ring_angle_rad
                + (self.ring_angle_rad - self.previous_ring_angle_rad) * interpolation,
        ]
    }
}

fn visual_rotation_scale(gears: GearTeeth, speeds: ShaftSpeeds) -> f32 {
    let planet_rps =
        f32::from(gears.ring) / f32::from(gears.planet) * (speeds.ring_rps - speeds.carrier_rps);
    let maximum_rps = speeds
        .sun_rps
        .abs()
        .max(speeds.carrier_rps.abs())
        .max(speeds.ring_rps.abs())
        .max(planet_rps.abs());
    if maximum_rps == 0.0 {
        return VISUAL_ROTATION_SCALE;
    }

    let maximum_visual_rps = MAX_VISUAL_GEAR_RPM / 60.0;
    VISUAL_ROTATION_SCALE.min(maximum_visual_rps / maximum_rps)
}

fn solid_disk_inertia(radius_m: f32, width_m: f32) -> f32 {
    let mass = STEEL_DENSITY_KG_M3 * PI * radius_m.powi(2) * width_m;
    0.5 * mass * radius_m.powi(2)
}

fn annular_inertia(inner_radius_m: f32, outer_radius_m: f32, width_m: f32) -> f32 {
    let mass =
        STEEL_DENSITY_KG_M3 * PI * (outer_radius_m.powi(2) - inner_radius_m.powi(2)) * width_m;
    0.5 * mass * (inner_radius_m.powi(2) + outer_radius_m.powi(2))
}

impl Default for GearTeeth {
    fn default() -> Self {
        Self {
            sun: 36,
            planet: 18,
            ring: 72,
            num_planets: 4,
        }
    }
}

impl GearTeeth {
    pub(crate) fn set_tooth_count(
        &mut self,
        solve_for: SolveFor,
        changed_gear: GearPart,
        requested: u16,
    ) {
        match solve_for {
            SolveFor::Sun => match changed_gear {
                GearPart::Planet => {
                    let min = 4_u16.max(self.ring.saturating_sub(50).div_ceil(2));
                    let max = 50_u16.min(self.ring.saturating_sub(4) / 2);
                    self.planet = requested.clamp(min, max);
                    self.sun = self.ring - 2 * self.planet;
                }
                GearPart::Ring => {
                    let min = 12_u16.max(self.planet * 2 + 4);
                    let max = 150_u16.min(self.planet * 2 + 50);
                    self.ring = requested.clamp(min, max);
                    self.sun = self.ring - 2 * self.planet;
                }
                GearPart::Sun => {}
            },
            SolveFor::Planet => match changed_gear {
                GearPart::Sun => {
                    let min = 4_u16.max(self.ring.saturating_sub(100));
                    let max = 50_u16.min(self.ring.saturating_sub(8));
                    self.sun = clamp_with_parity(requested, min, max, self.ring % 2);
                    self.planet = (self.ring - self.sun) / 2;
                }
                GearPart::Ring => {
                    let min = 12_u16.max(self.sun + 8);
                    let max = 150_u16.min(self.sun + 100);
                    self.ring = clamp_with_parity(requested, min, max, self.sun % 2);
                    self.planet = (self.ring - self.sun) / 2;
                }
                GearPart::Planet => {}
            },
            SolveFor::Ring => match changed_gear {
                GearPart::Sun => {
                    self.sun = requested.clamp(4, 50);
                    self.ring = self.sun + 2 * self.planet;
                }
                GearPart::Planet => {
                    self.planet = requested.clamp(4, 50);
                    self.ring = self.sun + 2 * self.planet;
                }
                GearPart::Ring => {}
            },
        }
    }

    pub(crate) fn planet_poses_at(
        self,
        sun_angle_rad: f32,
        ring_angle_rad: f32,
        carrier_angle_rad: f32,
    ) -> Vec<PlanetPose> {
        let orbit_radius = crate::geometry::pitch_radius(self.sun + self.planet);
        let count = self.num_planets.max(1);
        let sun_angle_deg = sun_angle_rad.to_degrees();
        let ring_angle_deg = ring_angle_rad.to_degrees() + self.ring_phase_offset_degrees();
        let carrier_angle_deg = carrier_angle_rad.to_degrees();

        (0..count)
            .map(|index| {
                let mut position_deg = carrier_angle_deg + 360.0 * index as f32 / count as f32;
                let sun_mesh_angle = f32::from(self.sun) * (position_deg - sun_angle_deg);
                let ring_mesh_angle = f32::from(self.ring) * (ring_angle_deg - position_deg);
                let offset = wrap_degrees(ring_mesh_angle - sun_mesh_angle)
                    / f32::from(self.ring + self.sun);
                position_deg += offset;

                let spin_angle_deg = f32::from(self.ring) / f32::from(self.planet)
                    * (ring_angle_deg - position_deg)
                    + 90.0
                    + 180.0 / f32::from(self.planet);
                let angle_deg = position_deg + spin_angle_deg;

                let position_rad = position_deg * PI / 180.0;
                PlanetPose {
                    center: Point2::new(
                        orbit_radius * position_rad.cos(),
                        orbit_radius * position_rad.sin(),
                    ),
                    angle_deg,
                }
            })
            .collect()
    }

    pub(crate) fn ring_phase_offset_degrees(self) -> f32 {
        -f32::from(self.planet % 2) * 180.0 / f32::from(self.ring)
    }
}

fn clamp_with_parity(value: u16, min: u16, max: u16, parity: u16) -> u16 {
    let min = if min % 2 == parity { min } else { min + 1 };
    let max = if max % 2 == parity { max } else { max - 1 };
    let value = value.clamp(min, max);
    if value % 2 == parity {
        value
    } else {
        let lower = value - 1;
        let upper = value + 1;
        if lower < min {
            upper
        } else if upper > max || value - lower < upper - value {
            lower
        } else {
            upper
        }
    }
}

fn wrap_degrees(angle: f32) -> f32 {
    (angle + 180.0).rem_euclid(360.0) - 180.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_planets_are_evenly_spaced_on_the_pitch_orbit() {
        let planets = GearTeeth::default().planet_poses_at(0.0, 0.0, 0.0);
        let orbit_radius = crate::geometry::pitch_radius(54);

        assert_eq!(planets.len(), 4);
        for (index, planet) in planets.iter().enumerate() {
            assert!((planet.center.length() - orbit_radius).abs() < 0.001);
            let expected_angle = index as f32 * 90.0;
            let actual_angle = planet.center.y.atan2(planet.center.x) * 180.0 / PI;
            assert!((wrap_degrees(actual_angle - expected_angle)).abs() < 0.01);
        }
    }

    #[test]
    fn ring_phase_offset_aligns_planet_teeth_for_even_and_odd_counts() {
        let even_gears = GearTeeth::default();
        let even_planet_pitch = 360.0 / f32::from(even_gears.planet);
        let even_planet_tooth_phase =
            (180.0 + 180.0 / f32::from(even_gears.planet)).rem_euclid(even_planet_pitch);
        assert!((even_planet_tooth_phase - even_planet_pitch / 2.0).abs() < 0.001);
        assert!(even_gears.ring_phase_offset_degrees().abs() < 0.001);

        let odd_gears = GearTeeth {
            sun: 34,
            planet: 19,
            ..even_gears
        };
        let odd_planet_pitch = 360.0 / f32::from(odd_gears.planet);
        let odd_planet_tooth_phase =
            (180.0 + 180.0 / f32::from(odd_gears.planet)).rem_euclid(odd_planet_pitch);
        let odd_ring_pitch = 360.0 / f32::from(odd_gears.ring);
        assert!(odd_planet_tooth_phase.min(odd_planet_pitch - odd_planet_tooth_phase) < 0.001);
        assert!((odd_gears.ring_phase_offset_degrees() + odd_ring_pitch / 2.0).abs() < 0.001);
    }

    #[test]
    fn planet_teeth_align_at_both_meshes_at_each_cardinal_position() {
        let gears = GearTeeth::default();
        let planet_pitch = 360.0 / f32::from(gears.planet);
        let half_pitch = planet_pitch / 2.0;
        let planets = gears.planet_poses_at(0.0, 0.0, 0.0);

        assert_eq!(planets.len(), 4);
        for planet in planets {
            let position_deg = planet.center.y.atan2(planet.center.x).to_degrees();
            let tooth_phase_deg = planet.angle_deg + 90.0;
            let inner_contact_phase =
                (tooth_phase_deg - position_deg - 180.0).rem_euclid(planet_pitch);
            let outer_contact_phase = (tooth_phase_deg - position_deg).rem_euclid(planet_pitch);

            assert!((inner_contact_phase - half_pitch).abs() < 0.001);
            assert!((outer_contact_phase - half_pitch).abs() < 0.001);
        }
    }

    #[test]
    fn tooth_count_changes_preserve_the_meshing_relationship() {
        let mut gears = GearTeeth::default();

        gears.set_tooth_count(SolveFor::Sun, GearPart::Planet, 22);
        assert_eq!(gears.sun, 28);
        assert_eq!(gears.ring, gears.sun + 2 * gears.planet);

        gears.set_tooth_count(SolveFor::Planet, GearPart::Sun, 35);
        assert_eq!(gears.sun, 36);
        assert_eq!(gears.planet, 18);
        assert_eq!(gears.ring, gears.sun + 2 * gears.planet);

        gears.set_tooth_count(SolveFor::Ring, GearPart::Sun, 40);
        assert_eq!(gears.sun, 40);
        assert_eq!(gears.ring, gears.sun + 2 * gears.planet);
    }

    #[test]
    fn slider_boundaries_keep_all_tooth_counts_valid() {
        let mut gears = GearTeeth::default();

        gears.set_tooth_count(SolveFor::Sun, GearPart::Ring, 12);
        assert!((4..=50).contains(&gears.sun));
        assert_eq!(gears.ring, gears.sun + 2 * gears.planet);

        gears.set_tooth_count(SolveFor::Planet, GearPart::Ring, 150);
        assert!((4..=50).contains(&gears.planet));
        assert_eq!(gears.ring, gears.sun + 2 * gears.planet);

        gears.set_tooth_count(SolveFor::Ring, GearPart::Planet, 50);
        assert!((12..=150).contains(&gears.ring));
        assert_eq!(gears.ring, gears.sun + 2 * gears.planet);
    }

    #[test]
    fn manual_speed_modes_derive_the_selected_shaft() {
        let gears = GearTeeth::default();
        let mut speeds = ShaftSpeeds {
            sun_rps: 4.0,
            carrier_rps: 0.0,
            ring_rps: -1.0,
        };

        speeds.update_derived_speed(gears, SpeedSolveFor::Carrier);
        assert!((speeds.carrier_rps - (36.0 * 4.0 - 72.0) / 108.0).abs() < 0.0001);

        speeds.set_manual_speed(gears, SpeedSolveFor::Sun, SpeedSolveFor::Ring, 2.0);
        assert!(
            (gears.sun as f32 * speeds.sun_rps + gears.ring as f32 * speeds.ring_rps
                - (gears.sun + gears.ring) as f32 * speeds.carrier_rps)
                .abs()
                < 0.0001
        );

        speeds.set_manual_speed(gears, SpeedSolveFor::Ring, SpeedSolveFor::Sun, -3.0);
        assert!(
            (gears.sun as f32 * speeds.sun_rps + gears.ring as f32 * speeds.ring_rps
                - (gears.sun + gears.ring) as f32 * speeds.carrier_rps)
                .abs()
                < 0.0001
        );
    }

    #[test]
    fn manual_speed_controls_clamp_inputs_and_fixed_step_motion_is_consistent() {
        let gears = GearTeeth::default();
        let mut speeds = ShaftSpeeds::default();
        speeds.set_manual_speed(gears, SpeedSolveFor::Carrier, SpeedSolveFor::Sun, 25.0);
        assert_eq!(speeds.sun_rps, 20.0 / 60.0);

        let mut one_step = GearMotion::default();
        let mut two_half_steps = GearMotion::default();
        assert!(one_step.advance(gears, speeds, FIXED_STEP_SECONDS));
        assert!(!two_half_steps.advance(gears, speeds, FIXED_STEP_SECONDS / 2.0));
        assert!(two_half_steps.advance(gears, speeds, FIXED_STEP_SECONDS / 2.0));
        assert!((one_step.sun_angle_rad - two_half_steps.sun_angle_rad).abs() < 0.000001);
    }

    #[test]
    fn gear_animation_renders_simulated_twelve_thousand_rpm_at_twenty_rpm() {
        let gears = GearTeeth::default();
        let speeds = ShaftSpeeds {
            sun_rps: 200.0,
            carrier_rps: 100.0,
            ring_rps: 50.0,
        };
        let mut motion = GearMotion::default();

        for _ in 0..120 {
            motion.advance(gears, speeds, FIXED_STEP_SECONDS);
        }

        let simulated_sun_rpm = motion.sun_angle_rad * 60.0 / REVOLUTIONS_TO_RADIANS;
        assert!((simulated_sun_rpm - 20.0).abs() < 0.001);
        assert_eq!(speeds.sun_rps, 200.0);
    }

    #[test]
    fn adaptive_visual_speed_cap_limits_fastest_gear_to_one_hundred_rpm() {
        let gears = GearTeeth::default();
        let speeds = ShaftSpeeds {
            sun_rps: 6_000.0,
            carrier_rps: 2_000.0,
            ring_rps: 0.0,
        };
        let mut motion = GearMotion::default();

        for _ in 0..120 {
            motion.advance(gears, speeds, FIXED_STEP_SECONDS);
        }

        let sun_rpm = motion.sun_angle_rad.abs() * 60.0 / REVOLUTIONS_TO_RADIANS;
        let carrier_rpm = motion.carrier_angle_rad.abs() * 60.0 / REVOLUTIONS_TO_RADIANS;
        let ring_rpm = motion.ring_angle_rad.abs() * 60.0 / REVOLUTIONS_TO_RADIANS;
        let planet_rpm = (f32::from(gears.ring) / f32::from(gears.planet)
            * (motion.ring_angle_rad - motion.carrier_angle_rad))
            .abs()
            * 60.0
            / REVOLUTIONS_TO_RADIANS;

        assert!(sun_rpm <= MAX_VISUAL_GEAR_RPM + 0.001);
        assert!(carrier_rpm <= MAX_VISUAL_GEAR_RPM + 0.001);
        assert!(ring_rpm <= MAX_VISUAL_GEAR_RPM + 0.001);
        assert!((planet_rpm - MAX_VISUAL_GEAR_RPM).abs() < 0.001);
    }

    #[test]
    fn rendered_angles_interpolate_between_fixed_simulation_steps() {
        let gears = GearTeeth::default();
        let speeds = ShaftSpeeds {
            sun_rps: 200.0,
            carrier_rps: 100.0,
            ring_rps: 50.0,
        };
        let mut motion = GearMotion::default();

        assert!(motion.advance(gears, speeds, FIXED_STEP_SECONDS));
        assert!(!motion.advance(gears, speeds, FIXED_STEP_SECONDS / 2.0));
        let [rendered_sun_angle, _, _] = motion.rendered_angles();
        let expected_angle =
            200.0 * FIXED_STEP_SECONDS * 0.5 * REVOLUTIONS_TO_RADIANS * VISUAL_ROTATION_SCALE;

        assert!((rendered_sun_angle - expected_angle).abs() < 0.000001);
        assert!(motion.sun_angle_rad > rendered_sun_angle);
    }

    #[test]
    fn dc_motor_back_emf_reduces_current_at_no_load_speed() {
        let motor = DcMotor {
            connection: DriveShaft::Sun,
            enabled: true,
            ..DcMotor::default()
        };
        let (stall_current, stall_torque) =
            motor.electrical_output_at_voltage(motor.voltage_v, 0.0);
        assert!((stall_current - 6.0).abs() < 0.001);
        assert!((stall_torque - 0.3).abs() < 0.001);

        let (no_load_current, no_load_torque) =
            motor.electrical_output_at_voltage(motor.voltage_v, 12.0 / 0.05);
        assert!(no_load_current.abs() < 0.001);
        assert!(no_load_torque.abs() < 0.001);

        let (regenerative_current, _) = motor.electrical_output_at_voltage(motor.voltage_v, 300.0);
        assert!(regenerative_current < 0.0);
    }

    #[test]
    fn back_emf_speed_includes_winding_voltage_drop() {
        let motor = DcMotor {
            connection: DriveShaft::Sun,
            enabled: true,
            applied_voltage_v: 8.0,
            winding_resistance_ohm: 2.0,
            motor_constant: 0.05,
            current_a: 2.0,
            ..DcMotor::default()
        };

        assert!((motor.back_emf_speed_rad_s() - 80.0).abs() < 0.001);
    }

    #[test]
    fn target_speed_control_tracks_speed_and_stays_within_supply_voltage() {
        let gears = GearTeeth::default();
        let mut motion = GearMotion::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();
        motors.motors[0].control_mode = MotorControlMode::TargetSpeed;

        for target_speed_rad_s in [100.0, -100.0] {
            motors.motors[0].target_speed_rad_s = target_speed_rad_s;
            for _ in 0..120 * 30 {
                assert!(motion.advance_with_motors(
                    gears,
                    &mut speeds,
                    &mut motors,
                    FIXED_STEP_SECONDS
                ));
            }

            let actual_speed_rad_s = speeds.sun_rps * REVOLUTIONS_TO_RADIANS;
            assert!(
                (actual_speed_rad_s - target_speed_rad_s).abs() < 2.0,
                "target {target_speed_rad_s} rad/s, actual {actual_speed_rad_s} rad/s, voltage {} V, current {} A",
                motors.motors[0].applied_voltage_v,
                motors.motors[0].current_a
            );
            assert!(motors.motors[0].applied_voltage_v.abs() <= MAX_MOTOR_VOLTAGE_V);
            assert!((motors.motors[0].current_a - 0.2 * target_speed_rad_s.signum()).abs() < 0.1);
            assert!(
                (gears.sun as f32 * speeds.sun_rps + gears.ring as f32 * speeds.ring_rps
                    - (gears.sun + gears.ring) as f32 * speeds.carrier_rps)
                    .abs()
                    < 0.001
            );
        }
    }

    #[test]
    fn target_speed_controller_limits_overshoot_and_target_crossings() {
        let gears = GearTeeth::default();
        let mut motion = GearMotion::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();
        motors.motors[0].control_mode = MotorControlMode::TargetSpeed;
        motors.motors[0].target_speed_rad_s = 100.0;

        let mut positive_peak = f32::NEG_INFINITY;
        let mut positive_crossings = 0;
        let mut previous_speed = 0.0;
        for _ in 0..120 * 10 {
            motion.advance_with_motors(gears, &mut speeds, &mut motors, FIXED_STEP_SECONDS);
            let speed = speeds.sun_rps * REVOLUTIONS_TO_RADIANS;
            positive_peak = positive_peak.max(speed);
            if (previous_speed - 100.0) * (speed - 100.0) < 0.0 {
                positive_crossings += 1;
            }
            previous_speed = speed;
        }

        motors.motors[0].target_speed_rad_s = -100.0;
        let mut negative_peak = f32::INFINITY;
        let mut negative_crossings = 0;
        for _ in 0..120 * 10 {
            motion.advance_with_motors(gears, &mut speeds, &mut motors, FIXED_STEP_SECONDS);
            let speed = speeds.sun_rps * REVOLUTIONS_TO_RADIANS;
            negative_peak = negative_peak.min(speed);
            if (previous_speed + 100.0) * (speed + 100.0) < 0.0 {
                negative_crossings += 1;
            }
            previous_speed = speed;
        }

        assert!(positive_peak <= 110.0, "positive peak was {positive_peak}");
        assert!(negative_peak >= -110.0, "negative peak was {negative_peak}");
        assert!(
            positive_crossings <= 1,
            "positive crossings: {positive_crossings}"
        );
        assert!(
            negative_crossings <= 1,
            "negative crossings: {negative_crossings}"
        );
    }

    #[test]
    fn target_speed_controller_uses_derivative_damping() {
        let mut motor = DcMotor {
            connection: DriveShaft::Sun,
            enabled: true,
            control_mode: MotorControlMode::TargetSpeed,
            target_speed_rad_s: 100.0,
            ..DcMotor::default()
        };
        let steady_voltage = motor.command_voltage(100.0, FIXED_STEP_SECONDS);

        let mut accelerating_motor = DcMotor {
            connection: DriveShaft::Sun,
            enabled: true,
            control_mode: MotorControlMode::TargetSpeed,
            target_speed_rad_s: 100.0,
            ..DcMotor::default()
        };
        accelerating_motor.command_voltage(99.0, FIXED_STEP_SECONDS);
        let accelerating_voltage = accelerating_motor.command_voltage(100.0, FIXED_STEP_SECONDS);

        assert!(accelerating_voltage < steady_voltage);
    }

    #[test]
    fn target_speed_controller_clamps_unreachable_target_voltage() {
        let mut motor = DcMotor {
            connection: DriveShaft::Sun,
            enabled: true,
            control_mode: MotorControlMode::TargetSpeed,
            target_speed_rad_s: 1_000.0,
            ..DcMotor::default()
        };

        for _ in 0..1_000 {
            motor.command_voltage(0.0, FIXED_STEP_SECONDS);
        }

        assert_eq!(motor.applied_voltage_v, MAX_MOTOR_VOLTAGE_V);
    }

    #[test]
    fn connected_motors_accelerate_the_geartrain_without_breaking_its_constraint() {
        let gears = GearTeeth::default();
        let mut motion = GearMotion::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();

        for _ in 0..120 {
            assert!(motion.advance_with_motors(
                gears,
                &mut speeds,
                &mut motors,
                FIXED_STEP_SECONDS
            ));
        }

        assert!(speeds.sun_rps > 0.0);
        assert!(motion.sun_angle_rad > 0.0);
        assert!(motors.motors[0].current_a > 0.0);
        assert!(
            (gears.sun as f32 * speeds.sun_rps + gears.ring as f32 * speeds.ring_rps
                - (gears.sun + gears.ring) as f32 * speeds.carrier_rps)
                .abs()
                < 0.001
        );
    }

    #[test]
    fn static_friction_holds_below_breakaway_torque() {
        let gears = GearTeeth::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();
        motors.motors[0].voltage_v = 0.5;
        motors.motors[1].connection = DriveShaft::Disconnected;

        for _ in 0..120 {
            motors.advance_one_step(gears, &mut speeds);
        }

        assert!(speeds.sun_rps.abs() < 0.000001);
        assert!(speeds.carrier_rps.abs() < 0.000001);
        assert!(speeds.ring_rps.abs() < 0.000001);
        assert!((motors.motors[0].torque_nm - 0.0125).abs() < 0.0001);
    }

    #[test]
    fn motor_moves_when_torque_exceeds_static_friction() {
        let gears = GearTeeth::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();
        motors.motors[0].voltage_v = 2.0;
        motors.motors[1].connection = DriveShaft::Disconnected;

        motors.advance_one_step(gears, &mut speeds);

        assert!(speeds.sun_rps > 0.0);
        assert!(
            (gears.sun as f32 * speeds.sun_rps + gears.ring as f32 * speeds.ring_rps
                - (gears.sun + gears.ring) as f32 * speeds.carrier_rps)
                .abs()
                < 0.001
        );
    }

    #[test]
    fn target_speed_zero_settles_without_reversing() {
        let gears = GearTeeth::default();
        let mut motion = GearMotion::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();
        motors.motors[0].control_mode = MotorControlMode::TargetSpeed;
        motors.motors[0].target_speed_rad_s = 100.0;
        motors.motors[1].connection = DriveShaft::Disconnected;

        for _ in 0..120 * 5 {
            motion.advance_with_motors(gears, &mut speeds, &mut motors, FIXED_STEP_SECONDS);
        }
        assert!(speeds.sun_rps > 0.0);

        motors.motors[0].target_speed_rad_s = 0.0;
        let mut minimum_speed = f32::INFINITY;
        for _ in 0..120 * 10 {
            motion.advance_with_motors(gears, &mut speeds, &mut motors, FIXED_STEP_SECONDS);
            minimum_speed = minimum_speed.min(speeds.sun_rps);
        }

        assert!(
            minimum_speed >= -0.0001,
            "minimum speed was {minimum_speed}"
        );
        assert!(
            speeds.sun_rps.abs() < 0.01,
            "final speed was {}",
            speeds.sun_rps
        );
        assert!(
            (gears.sun as f32 * speeds.sun_rps + gears.ring as f32 * speeds.ring_rps
                - (gears.sun + gears.ring) as f32 * speeds.carrier_rps)
                .abs()
                < 0.001
        );
    }

    #[test]
    fn connector_can_drive_each_gearbox_shaft() {
        let gears = GearTeeth::default();
        for shaft in [DriveShaft::Sun, DriveShaft::Carrier, DriveShaft::Ring] {
            let mut speeds = ShaftSpeeds::default();
            let mut motors = MotorSystem::default();
            motors.motors[0].connection = shaft;
            motors.motors[1].connection = DriveShaft::Disconnected;

            motors.advance_one_step(gears, &mut speeds);

            assert!(speeds.sun_rps != 0.0 || speeds.carrier_rps != 0.0 || speeds.ring_rps != 0.0);
            assert!(motors.motors[0].current_a > 0.0);
        }
    }

    #[test]
    fn disconnected_motors_apply_no_torque() {
        let gears = GearTeeth::default();
        let mut speeds = ShaftSpeeds::default();
        let mut motors = MotorSystem::default();
        for motor in &mut motors.motors {
            motor.connection = DriveShaft::Disconnected;
            motor.applied_voltage_v = 7.0;
            motor.previous_speed_rad_s = Some(42.0);
        }

        motors.advance_one_step(gears, &mut speeds);

        assert_eq!(speeds.sun_rps, 0.0);
        assert_eq!(speeds.carrier_rps, 0.0);
        assert_eq!(speeds.ring_rps, 0.0);
        assert!(motors.motors.iter().all(|motor| motor.current_a == 0.0));
        assert!(
            motors
                .motors
                .iter()
                .all(|motor| motor.applied_voltage_v == 0.0)
        );
        assert!(
            motors
                .motors
                .iter()
                .all(|motor| motor.previous_speed_rad_s.is_none())
        );
    }
}
