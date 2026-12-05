// SPDX-FileCopyrightText: 2026 MysticMalard
// SPDX-License-Identifier: GPL-3.0-only

use std::f32::consts::TAU;

use crate::simulation::{DriveShaft, GearTeeth, ShaftSpeeds, planetary_mass_matrix};

const AIR_DENSITY_KG_M3: f32 = 1.225;
const GRAVITY_M_S2: f32 = 9.81;
const TIRE_LONGITUDINAL_STIFFNESS_N_PER_M_S: f32 = 8_000.0;
const MAX_BRAKE_TORQUE_NM: f32 = 15_000.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum GearboxArrangement {
    #[default]
    SunEngineCarrierWheelsRingGenerator,
    SunEngineRingWheelsCarrierGenerator,
    RingEngineCarrierWheelsSunGenerator,
    RingEngineSunWheelsCarrierGenerator,
    CarrierEngineSunWheelsRingGenerator,
    CarrierEngineRingWheelsSunGenerator,
}

impl GearboxArrangement {
    pub(crate) const ALL: [Self; 6] = [
        Self::SunEngineCarrierWheelsRingGenerator,
        Self::SunEngineRingWheelsCarrierGenerator,
        Self::RingEngineCarrierWheelsSunGenerator,
        Self::RingEngineSunWheelsCarrierGenerator,
        Self::CarrierEngineSunWheelsRingGenerator,
        Self::CarrierEngineRingWheelsSunGenerator,
    ];

    fn roles(self) -> (DriveShaft, DriveShaft, DriveShaft) {
        match self {
            Self::SunEngineCarrierWheelsRingGenerator => {
                (DriveShaft::Sun, DriveShaft::Carrier, DriveShaft::Ring)
            }
            Self::SunEngineRingWheelsCarrierGenerator => {
                (DriveShaft::Sun, DriveShaft::Ring, DriveShaft::Carrier)
            }
            Self::RingEngineCarrierWheelsSunGenerator => {
                (DriveShaft::Ring, DriveShaft::Carrier, DriveShaft::Sun)
            }
            Self::RingEngineSunWheelsCarrierGenerator => {
                (DriveShaft::Ring, DriveShaft::Sun, DriveShaft::Carrier)
            }
            Self::CarrierEngineSunWheelsRingGenerator => {
                (DriveShaft::Carrier, DriveShaft::Sun, DriveShaft::Ring)
            }
            Self::CarrierEngineRingWheelsSunGenerator => {
                (DriveShaft::Carrier, DriveShaft::Ring, DriveShaft::Sun)
            }
        }
    }

    pub(crate) fn label(self) -> &'static str {
        let (engine, wheels, generator) = self.roles();
        match (engine, wheels, generator) {
            (DriveShaft::Sun, DriveShaft::Carrier, DriveShaft::Ring) => {
                "Engine Sun / Wheels Carrier / MGU Ring"
            }
            (DriveShaft::Sun, DriveShaft::Ring, DriveShaft::Carrier) => {
                "Engine Sun / Wheels Ring / MGU Carrier"
            }
            (DriveShaft::Ring, DriveShaft::Carrier, DriveShaft::Sun) => {
                "Engine Ring / Wheels Carrier / MGU Sun"
            }
            (DriveShaft::Ring, DriveShaft::Sun, DriveShaft::Carrier) => {
                "Engine Ring / Wheels Sun / MGU Carrier"
            }
            (DriveShaft::Carrier, DriveShaft::Sun, DriveShaft::Ring) => {
                "Engine Carrier / Wheels Sun / MGU Ring"
            }
            (DriveShaft::Carrier, DriveShaft::Ring, DriveShaft::Sun) => {
                "Engine Carrier / Wheels Ring / MGU Sun"
            }
            _ => unreachable!("gearbox arrangements assign each shaft exactly once"),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct RaceVehicle {
    pub throttle: f32,
    pub brake: f32,
    pub speed_m_s: f32,
    pub distance_m: f32,
    pub acceleration_m_s2: f32,
    pub mass_kg: f32,
    pub wheel_radius_m: f32,
    pub peak_engine_torque_nm: f32,
    pub peak_engine_power_w: f32,
    pub engine_redline_rpm: f32,
    pub drag_area_m2: f32,
    pub downforce_area_m2: f32,
    pub rolling_resistance_coefficient: f32,
    pub tire_friction_coefficient: f32,
    pub engine_inertia_kg_m2: f32,
    pub wheel_inertia_kg_m2: f32,
    pub generator_inertia_kg_m2: f32,
    pub flywheel_inertia_kg_m2: f32,
    pub traction_motor_inertia_kg_m2: f32,
    pub generator_max_torque_nm: f32,
    pub generator_max_power_w: f32,
    pub traction_motor_max_torque_nm: f32,
    pub traction_motor_max_power_w: f32,
    pub traction_motor_max_voltage_v: f32,
    pub traction_motor_winding_resistance_ohm: f32,
    pub traction_motor_constant: f32,
    pub generator_energy_capacity_j: f32,
    pub generator_energy_j: f32,
    pub generator_efficiency: f32,
    pub flywheel_energy_j: f32,
    pub engine_rpm: f32,
    pub engine_torque_nm: f32,
    pub engine_power_w: f32,
    pub generator_torque_nm: f32,
    pub generator_power_w: f32,
    pub traction_motor_torque_nm: f32,
    pub traction_motor_power_w: f32,
    pub tire_force_n: f32,
}

impl Default for RaceVehicle {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            brake: 0.0,
            speed_m_s: 0.0,
            distance_m: 0.0,
            acceleration_m_s2: 0.0,
            mass_kg: 850.0,
            wheel_radius_m: 0.33,
            peak_engine_torque_nm: 800.0,
            peak_engine_power_w: 1_000_000.0,
            engine_redline_rpm: 15_000.0,
            drag_area_m2: 1.5,
            downforce_area_m2: 5.0,
            rolling_resistance_coefficient: 0.015,
            tire_friction_coefficient: 1.5,
            engine_inertia_kg_m2: 0.35,
            wheel_inertia_kg_m2: 2.2,
            generator_inertia_kg_m2: 0.08,
            flywheel_inertia_kg_m2: 0.5,
            traction_motor_inertia_kg_m2: 0.12,
            generator_max_torque_nm: 300.0,
            generator_max_power_w: 250_000.0,
            traction_motor_max_torque_nm: 1_800.0,
            traction_motor_max_power_w: 500_000.0,
            traction_motor_max_voltage_v: 800.0,
            traction_motor_winding_resistance_ohm: 0.08,
            traction_motor_constant: 0.2,
            generator_energy_capacity_j: 2_000_000.0,
            generator_energy_j: 1_000_000.0,
            generator_efficiency: 0.9,
            flywheel_energy_j: 0.0,
            engine_rpm: 0.0,
            engine_torque_nm: 0.0,
            engine_power_w: 0.0,
            generator_torque_nm: 0.0,
            generator_power_w: 0.0,
            traction_motor_torque_nm: 0.0,
            traction_motor_power_w: 0.0,
            tire_force_n: 0.0,
        }
    }
}

impl RaceVehicle {
    pub(crate) fn advance_one_step(
        &mut self,
        gears: GearTeeth,
        speeds: &mut ShaftSpeeds,
        arrangement: GearboxArrangement,
        dt_seconds: f32,
    ) {
        let (engine_shaft, wheel_shaft, generator_shaft) = arrangement.roles();
        let engine_weights =
            generalized_shaft_weights(engine_shaft, wheel_shaft, generator_shaft, gears);
        let wheel_weights =
            generalized_shaft_weights(wheel_shaft, wheel_shaft, generator_shaft, gears);
        let generator_weights =
            generalized_shaft_weights(generator_shaft, wheel_shaft, generator_shaft, gears);
        let mut coordinates = [
            shaft_speed_rad_s(*speeds, wheel_shaft),
            shaft_speed_rad_s(*speeds, generator_shaft),
        ];

        let [base_mass_00, base_mass_01, base_mass_11] = planetary_mass_matrix(gears);
        let sun_weights =
            generalized_shaft_weights(DriveShaft::Sun, wheel_shaft, generator_shaft, gears);
        let ring_weights =
            generalized_shaft_weights(DriveShaft::Ring, wheel_shaft, generator_shaft, gears);
        let base_mass = [[base_mass_00, base_mass_01], [base_mass_01, base_mass_11]];
        let base_coordinates = [
            [sun_weights[0], ring_weights[0]],
            [sun_weights[1], ring_weights[1]],
        ];
        let mut mass_matrix = [
            [
                quadratic_mass(base_coordinates[0], base_mass, base_coordinates[0]),
                quadratic_mass(base_coordinates[0], base_mass, base_coordinates[1]),
            ],
            [0.0; 2],
        ];
        mass_matrix[1][0] = mass_matrix[0][1];
        mass_matrix[1][1] = quadratic_mass(base_coordinates[1], base_mass, base_coordinates[1]);

        add_inertia(&mut mass_matrix, engine_weights, self.engine_inertia_kg_m2);
        add_inertia(&mut mass_matrix, wheel_weights, self.wheel_inertia_kg_m2);
        add_inertia(
            &mut mass_matrix,
            generator_weights,
            self.generator_inertia_kg_m2,
        );
        add_inertia(
            &mut mass_matrix,
            generator_weights,
            self.flywheel_inertia_kg_m2,
        );
        add_inertia(
            &mut mass_matrix,
            wheel_weights,
            self.traction_motor_inertia_kg_m2,
        );

        let inverse_mass = inverse_mass_matrix(mass_matrix);
        let wheel_forward_sign = engine_weights[0].signum();
        let engine_speed = dot(engine_weights, coordinates);
        let engine_torque_curve = self.engine_torque_at_speed(engine_speed);
        let mut engine_torque = engine_torque_curve * self.throttle * (1.0 - self.brake);

        let wheel_speed = coordinates[0] * wheel_forward_sign;
        let wheel_surface_speed = wheel_speed * self.wheel_radius_m;
        let slip_speed = wheel_surface_speed - self.speed_m_s;
        let downforce_n = 0.5 * AIR_DENSITY_KG_M3 * self.downforce_area_m2 * self.speed_m_s.powi(2);
        let normal_force_n = self.mass_kg * GRAVITY_M_S2 + downforce_n;
        let tire_limit_n = self.tire_friction_coefficient * normal_force_n;
        let drag_force =
            0.5 * AIR_DENSITY_KG_M3 * self.drag_area_m2 * self.speed_m_s * self.speed_m_s.abs();
        let rolling_force = if self.speed_m_s.abs() > 0.01 {
            self.rolling_resistance_coefficient * normal_force_n * self.speed_m_s.signum()
        } else {
            0.0
        };
        let brake_direction = if wheel_speed.abs() > 0.0001 {
            wheel_speed.signum()
        } else {
            self.speed_m_s.signum()
        };
        let wheel_brake_torque =
            -MAX_BRAKE_TORQUE_NM * self.brake * brake_direction * wheel_forward_sign;
        let road_load_force = drag_force + rolling_force;
        let generator_torque_request =
            -coordinates[1].signum() * self.generator_max_torque_nm * self.throttle.max(self.brake);
        let generator_torque =
            self.limit_generator_torque(generator_torque_request, coordinates[1]);
        let traction_motor_voltage = if self.brake > 0.0 {
            -brake_direction * self.traction_motor_max_voltage_v * self.brake
        } else if self.throttle > 0.0 {
            self.traction_motor_max_voltage_v * self.throttle
        } else {
            self.traction_motor_constant * wheel_speed
        };
        let traction_motor_current = (traction_motor_voltage
            - self.traction_motor_constant * wheel_speed)
            / self.traction_motor_winding_resistance_ohm;
        let traction_motor_torque = self.traction_motor_constant * traction_motor_current;
        let traction_motor_torque =
            self.limit_traction_motor_torque(traction_motor_torque, wheel_speed);
        let traction_motor_coordinate_torque = traction_motor_torque * wheel_forward_sign;
        let engine_acceleration_per_nm =
            dot(engine_weights, multiply(inverse_mass, engine_weights));
        if engine_speed >= 0.0 && engine_acceleration_per_nm > 1e-5 {
            let external_generalized_torques = [
                wheel_brake_torque
                    + generator_weights[0] * generator_torque
                    + traction_motor_coordinate_torque,
                generator_weights[1] * generator_torque,
            ];
            let engine_acceleration_without_engine = dot(
                engine_weights,
                multiply(inverse_mass, external_generalized_torques),
            );
            let redline_speed = self.engine_redline_rpm * 0.995 * TAU / 60.0;
            let maximum_engine_acceleration = (redline_speed - engine_speed) / dt_seconds;
            let maximum_engine_torque = ((maximum_engine_acceleration
                - engine_acceleration_without_engine)
                / engine_acceleration_per_nm)
                .max(0.0);
            engine_torque = engine_torque.min(maximum_engine_torque);
        }
        let engine_generalized_torques = [
            engine_weights[0] * engine_torque,
            engine_weights[1] * engine_torque,
        ];
        let base_generalized_torques = [
            engine_generalized_torques[0] + wheel_brake_torque,
            engine_generalized_torques[1],
        ];

        let mut generator_torque_limited = generator_torque;
        let mut traction_motor_torque_limited = traction_motor_coordinate_torque;
        let evaluate_torques = |generator_torque: f32, traction_torque: f32| {
            let generalized_torques_without_tire = [
                base_generalized_torques[0]
                    + generator_weights[0] * generator_torque
                    + traction_torque,
                base_generalized_torques[1] + generator_weights[1] * generator_torque,
            ];
            let free_acceleration = multiply(inverse_mass, generalized_torques_without_tire);
            let slip_without_tire = slip_speed
                + (wheel_forward_sign * free_acceleration[0] * self.wheel_radius_m
                    + road_load_force / self.mass_kg)
                    * dt_seconds;
            let tire_force = (TIRE_LONGITUDINAL_STIFFNESS_N_PER_M_S * slip_without_tire
                / (1.0
                    + TIRE_LONGITUDINAL_STIFFNESS_N_PER_M_S
                        * dt_seconds
                        * (inverse_mass[0][0] * self.wheel_radius_m.powi(2) + 1.0 / self.mass_kg)))
                .clamp(-tire_limit_n, tire_limit_n);
            let generalized_torques = [
                generalized_torques_without_tire[0]
                    - tire_force * self.wheel_radius_m * wheel_forward_sign,
                generalized_torques_without_tire[1],
            ];
            let acceleration = multiply(inverse_mass, generalized_torques);
            let generator_speed_after = coordinates[1] + acceleration[1] * dt_seconds;
            let generator_speed_average = (coordinates[1] + generator_speed_after) * 0.5;
            let wheel_speed_average =
                (coordinates[0] + coordinates[0] + acceleration[0] * dt_seconds) * 0.5;
            let energy = self.energy_after_step(
                generator_torque,
                generator_speed_average,
                traction_torque,
                wheel_speed_average,
                dt_seconds,
            );
            let vehicle_acceleration = (tire_force - road_load_force) / self.mass_kg;
            (
                acceleration,
                energy,
                tire_force,
                vehicle_acceleration,
                generator_speed_average,
                wheel_speed_average,
            )
        };
        let (
            mut acceleration,
            mut new_energy,
            mut tire_force,
            mut vehicle_acceleration,
            mut generator_speed_average,
            mut wheel_speed_average,
        ) = evaluate_torques(generator_torque_limited, traction_motor_torque_limited);
        if new_energy < 0.0 || new_energy > self.generator_energy_capacity_j {
            let mut minimum_scale = 0.0;
            let mut maximum_scale = 1.0;
            for _ in 0..24 {
                let scale = (minimum_scale + maximum_scale) * 0.5;
                let (_, candidate_energy, _, _, _, _) = evaluate_torques(
                    generator_torque * scale,
                    traction_motor_coordinate_torque * scale,
                );
                if (0.0..=self.generator_energy_capacity_j).contains(&candidate_energy) {
                    minimum_scale = scale;
                } else {
                    maximum_scale = scale;
                }
            }
            generator_torque_limited = generator_torque * minimum_scale;
            traction_motor_torque_limited = traction_motor_coordinate_torque * minimum_scale;
            (
                acceleration,
                new_energy,
                tire_force,
                vehicle_acceleration,
                generator_speed_average,
                wheel_speed_average,
            ) = evaluate_torques(generator_torque_limited, traction_motor_torque_limited);
        }

        coordinates[0] += acceleration[0] * dt_seconds;
        coordinates[1] += acceleration[1] * dt_seconds;
        let next_base_speeds = [
            dot(sun_weights, coordinates),
            dot(ring_weights, coordinates),
        ];
        let sun_rps = next_base_speeds[0] / TAU;
        let ring_rps = next_base_speeds[1] / TAU;
        let sun_teeth = f32::from(gears.sun);
        let ring_teeth = f32::from(gears.ring);
        speeds.sun_rps = sun_rps;
        speeds.ring_rps = ring_rps;
        speeds.carrier_rps =
            (sun_teeth * sun_rps + ring_teeth * ring_rps) / (sun_teeth + ring_teeth);

        let next_speed = self.speed_m_s + vehicle_acceleration * dt_seconds;
        self.distance_m += (self.speed_m_s + next_speed) * 0.5 * dt_seconds;
        self.speed_m_s = next_speed;
        self.acceleration_m_s2 = vehicle_acceleration;
        self.engine_rpm = shaft_speed_rad_s(*speeds, engine_shaft).abs() * 60.0 / TAU;
        let flywheel_speed_rad_s = shaft_speed_rad_s(*speeds, generator_shaft);
        self.flywheel_energy_j =
            rotational_kinetic_energy(self.flywheel_inertia_kg_m2, flywheel_speed_rad_s);
        self.engine_torque_nm = engine_torque;
        self.engine_power_w = engine_torque * engine_speed;
        self.generator_torque_nm = generator_torque_limited;
        self.generator_power_w = generator_torque_limited * generator_speed_average;
        self.traction_motor_torque_nm = traction_motor_torque_limited * wheel_forward_sign;
        self.traction_motor_power_w = traction_motor_torque_limited * wheel_speed_average;
        self.generator_energy_j = new_energy.clamp(0.0, self.generator_energy_capacity_j);
        self.tire_force_n = tire_force;
    }

    fn engine_torque_at_speed(&self, engine_speed_rad_s: f32) -> f32 {
        let rpm = engine_speed_rad_s.abs() * 60.0 / TAU;
        if rpm >= self.engine_redline_rpm {
            return 0.0;
        }
        self.peak_engine_torque_nm
            .min(self.peak_engine_power_w / engine_speed_rad_s.abs().max(1.0))
    }

    fn limit_generator_torque(&self, requested: f32, generator_speed_rad_s: f32) -> f32 {
        if requested == 0.0 {
            return 0.0;
        }
        let power_limited_torque =
            self.generator_max_power_w / generator_speed_rad_s.abs().max(1.0);
        let limit = self.generator_max_torque_nm.min(power_limited_torque);
        requested.clamp(-limit, limit)
    }

    fn limit_traction_motor_torque(&self, requested: f32, wheel_speed_rad_s: f32) -> f32 {
        if requested == 0.0 {
            return 0.0;
        }
        let power_limited_torque =
            self.traction_motor_max_power_w / wheel_speed_rad_s.abs().max(1.0);
        let limit = self.traction_motor_max_torque_nm.min(power_limited_torque);
        requested.clamp(-limit, limit)
    }

    fn energy_after_step(
        &self,
        generator_torque_nm: f32,
        generator_speed_rad_s: f32,
        traction_torque_nm: f32,
        wheel_speed_rad_s: f32,
        dt_seconds: f32,
    ) -> f32 {
        let generator_energy =
            self.energy_change(generator_torque_nm * generator_speed_rad_s * dt_seconds);
        let traction_energy =
            self.energy_change(traction_torque_nm * wheel_speed_rad_s * dt_seconds);
        self.generator_energy_j + generator_energy + traction_energy
    }

    fn energy_change(&self, mechanical_energy_j: f32) -> f32 {
        if mechanical_energy_j >= 0.0 {
            -mechanical_energy_j / self.generator_efficiency
        } else {
            -mechanical_energy_j * self.generator_efficiency
        }
    }

    pub(crate) fn battery_power_w(&self) -> f32 {
        self.battery_power_change(self.generator_power_w)
            + self.battery_power_change(self.traction_motor_power_w)
    }

    fn battery_power_change(&self, mechanical_power_w: f32) -> f32 {
        if mechanical_power_w >= 0.0 {
            mechanical_power_w / self.generator_efficiency
        } else {
            mechanical_power_w * self.generator_efficiency
        }
    }
}

fn rotational_kinetic_energy(inertia_kg_m2: f32, angular_speed_rad_s: f32) -> f32 {
    0.5 * inertia_kg_m2 * angular_speed_rad_s.powi(2)
}

fn shaft_speed_rad_s(speeds: ShaftSpeeds, shaft: DriveShaft) -> f32 {
    let angular_speeds = speeds.angular_speeds();
    match shaft {
        DriveShaft::Sun => angular_speeds[0],
        DriveShaft::Carrier => angular_speeds[1],
        DriveShaft::Ring => angular_speeds[2],
        DriveShaft::Disconnected => 0.0,
    }
}

fn shaft_weights(shaft: DriveShaft, gears: GearTeeth) -> [f32; 2] {
    match shaft {
        DriveShaft::Sun => [1.0, 0.0],
        DriveShaft::Carrier => {
            let total_teeth = f32::from(gears.sun + gears.ring);
            [
                f32::from(gears.sun) / total_teeth,
                f32::from(gears.ring) / total_teeth,
            ]
        }
        DriveShaft::Ring => [0.0, 1.0],
        DriveShaft::Disconnected => [0.0, 0.0],
    }
}

fn generalized_shaft_weights(
    shaft: DriveShaft,
    wheel_shaft: DriveShaft,
    generator_shaft: DriveShaft,
    gears: GearTeeth,
) -> [f32; 2] {
    let shaft = shaft_weights(shaft, gears);
    let wheel = shaft_weights(wheel_shaft, gears);
    let generator = shaft_weights(generator_shaft, gears);
    let determinant = wheel[0] * generator[1] - wheel[1] * generator[0];
    [
        (shaft[0] * generator[1] - shaft[1] * generator[0]) / determinant,
        (shaft[1] * wheel[0] - shaft[0] * wheel[1]) / determinant,
    ]
}

fn quadratic_mass(left: [f32; 2], mass: [[f32; 2]; 2], right: [f32; 2]) -> f32 {
    left[0] * (mass[0][0] * right[0] + mass[0][1] * right[1])
        + left[1] * (mass[1][0] * right[0] + mass[1][1] * right[1])
}

fn add_inertia(mass: &mut [[f32; 2]; 2], weights: [f32; 2], inertia: f32) {
    mass[0][0] += inertia * weights[0].powi(2);
    mass[0][1] += inertia * weights[0] * weights[1];
    mass[1][0] += inertia * weights[0] * weights[1];
    mass[1][1] += inertia * weights[1].powi(2);
}

fn inverse_mass_matrix(mass: [[f32; 2]; 2]) -> [[f32; 2]; 2] {
    let determinant = mass[0][0] * mass[1][1] - mass[0][1].powi(2);
    [
        [mass[1][1] / determinant, -mass[0][1] / determinant],
        [-mass[1][0] / determinant, mass[0][0] / determinant],
    ]
}

fn multiply(matrix: [[f32; 2]; 2], vector: [f32; 2]) -> [f32; 2] {
    [
        matrix[0][0] * vector[0] + matrix[0][1] * vector[1],
        matrix[1][0] * vector[0] + matrix[1][1] * vector[1],
    ]
}

fn dot(left: [f32; 2], right: [f32; 2]) -> f32 {
    left[0] * right[0] + left[1] * right[1]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_shaft_arrangement_preserves_the_planetary_constraint() {
        let gears = GearTeeth::default();
        for arrangement in GearboxArrangement::ALL {
            let (engine, wheel, generator) = arrangement.roles();
            let wheel_weights = generalized_shaft_weights(wheel, wheel, generator, gears);
            let generator_weights = generalized_shaft_weights(generator, wheel, generator, gears);
            let sun_weights = generalized_shaft_weights(DriveShaft::Sun, wheel, generator, gears);
            let ring_weights = generalized_shaft_weights(DriveShaft::Ring, wheel, generator, gears);
            let coordinates = [10.0, -4.0];
            let sun_speed = dot(sun_weights, coordinates);
            let ring_speed = dot(ring_weights, coordinates);
            let carrier_speed = (f32::from(gears.sun) * sun_speed
                + f32::from(gears.ring) * ring_speed)
                / f32::from(gears.sun + gears.ring);

            assert!((dot(wheel_weights, coordinates) - 10.0).abs() < 0.0001);
            assert!((dot(generator_weights, coordinates) + 4.0).abs() < 0.0001);
            let engine_speed = dot(
                generalized_shaft_weights(engine, wheel, generator, gears),
                coordinates,
            );
            let actual_engine_speed = match engine {
                DriveShaft::Sun => sun_speed,
                DriveShaft::Carrier => carrier_speed,
                DriveShaft::Ring => ring_speed,
                DriveShaft::Disconnected => unreachable!(),
            };
            assert!((engine_speed - actual_engine_speed).abs() < 0.0001);
            assert!(
                (f32::from(gears.sun) * sun_speed + f32::from(gears.ring) * ring_speed
                    - f32::from(gears.sun + gears.ring) * carrier_speed)
                    .abs()
                    < 0.0001
            );
        }
    }

    #[test]
    fn throttle_accelerates_the_vehicle_without_violating_gear_kinematics() {
        let gears = GearTeeth::default();
        for arrangement in GearboxArrangement::ALL {
            let mut vehicle = RaceVehicle::default();
            vehicle.throttle = 1.0;
            let mut speeds = ShaftSpeeds::default();
            for _ in 0..120 * 3 {
                vehicle.advance_one_step(gears, &mut speeds, arrangement, 1.0 / 120.0);
            }

            assert!(
                vehicle.speed_m_s > 15.0,
                "{} only reached {} m/s",
                arrangement.label(),
                vehicle.speed_m_s
            );
            assert!(
                vehicle.engine_rpm <= vehicle.engine_redline_rpm * 1.02,
                "{} exceeded engine redline: {} RPM",
                arrangement.label(),
                vehicle.engine_rpm
            );
            assert!(
                vehicle.generator_energy_j >= 0.0
                    && vehicle.generator_energy_j <= vehicle.generator_energy_capacity_j
            );
            assert!(
                vehicle.traction_motor_power_w.abs() <= vehicle.traction_motor_max_power_w * 1.1,
                "{} exceeded MG2 power limit: {} W",
                arrangement.label(),
                vehicle.traction_motor_power_w
            );
            assert!(
                vehicle.tire_force_n.abs()
                    <= vehicle.tire_friction_coefficient
                        * (vehicle.mass_kg * GRAVITY_M_S2
                            + 0.5
                                * AIR_DENSITY_KG_M3
                                * vehicle.downforce_area_m2
                                * vehicle.speed_m_s.powi(2))
                        + 10.0,
                "{} tire force {} N exceeded grip at {} m/s",
                arrangement.label(),
                vehicle.tire_force_n,
                vehicle.speed_m_s
            );
            assert!(
                (f32::from(gears.sun) * speeds.sun_rps + f32::from(gears.ring) * speeds.ring_rps
                    - f32::from(gears.sun + gears.ring) * speeds.carrier_rps)
                    .abs()
                    < 0.001
            );
        }
    }

    #[test]
    fn braking_slows_the_vehicle_and_recovers_energy_within_capacity() {
        let gears = GearTeeth::default();
        let mut vehicle = RaceVehicle::default();
        vehicle.throttle = 1.0;
        let mut speeds = ShaftSpeeds::default();
        let arrangement = GearboxArrangement::SunEngineCarrierWheelsRingGenerator;

        for _ in 0..120 * 3 {
            vehicle.advance_one_step(gears, &mut speeds, arrangement, 1.0 / 120.0);
        }
        let speed_before_braking = vehicle.speed_m_s;
        let energy_before_braking = vehicle.generator_energy_j;

        vehicle.throttle = 0.0;
        vehicle.brake = 1.0;
        for _ in 0..120 {
            vehicle.advance_one_step(gears, &mut speeds, arrangement, 1.0 / 120.0);
        }

        assert!(vehicle.speed_m_s < speed_before_braking);
        assert!(vehicle.generator_energy_j > energy_before_braking);
        assert!(vehicle.generator_energy_j <= vehicle.generator_energy_capacity_j);
        assert!(vehicle.generator_power_w <= 0.0);
    }

    #[test]
    fn shared_energy_store_stays_bounded_at_empty_and_full_charge() {
        let gears = GearTeeth::default();
        let arrangement = GearboxArrangement::SunEngineCarrierWheelsRingGenerator;

        let mut depleted = RaceVehicle::default();
        depleted.generator_energy_j = 0.0;
        depleted.throttle = 1.0;
        let mut depleted_speeds = ShaftSpeeds::default();
        for _ in 0..120 {
            depleted.advance_one_step(gears, &mut depleted_speeds, arrangement, 1.0 / 120.0);
        }
        assert!(depleted.generator_energy_j >= 0.0);
        assert!(depleted.generator_energy_j <= depleted.generator_energy_capacity_j);
        assert!(depleted.engine_rpm <= depleted.engine_redline_rpm * 1.02);

        let mut full = RaceVehicle::default();
        full.throttle = 1.0;
        let mut full_speeds = ShaftSpeeds::default();
        for _ in 0..120 {
            full.advance_one_step(gears, &mut full_speeds, arrangement, 1.0 / 120.0);
        }
        full.generator_energy_j = full.generator_energy_capacity_j;
        full.throttle = 0.0;
        full.brake = 1.0;
        for _ in 0..120 {
            full.advance_one_step(gears, &mut full_speeds, arrangement, 1.0 / 120.0);
        }
        assert!(full.generator_energy_j >= 0.0);
        assert!(full.generator_energy_j <= full.generator_energy_capacity_j);
    }

    #[test]
    fn wheel_connected_motor_regenerates_during_braking() {
        let gears = GearTeeth::default();
        let arrangement = GearboxArrangement::SunEngineCarrierWheelsRingGenerator;
        let mut vehicle = RaceVehicle::default();
        vehicle.speed_m_s = 20.0;
        vehicle.brake = 1.0;

        let mut speeds = ShaftSpeeds::default();
        speeds.carrier_rps = vehicle.speed_m_s / vehicle.wheel_radius_m / TAU;
        speeds.sun_rps =
            f32::from(gears.sun + gears.ring) * speeds.carrier_rps / f32::from(gears.sun);
        let energy_before_braking = vehicle.generator_energy_j;

        vehicle.advance_one_step(gears, &mut speeds, arrangement, 1.0 / 120.0);

        assert!(vehicle.traction_motor_power_w < 0.0);
        assert!(vehicle.generator_energy_j > energy_before_braking);
    }

    #[test]
    fn flywheel_energy_tracks_the_mg1_shaft_rotational_energy() {
        let gears = GearTeeth::default();
        let arrangement = GearboxArrangement::SunEngineCarrierWheelsRingGenerator;
        let mut vehicle = RaceVehicle::default();
        let mut speeds = ShaftSpeeds::default();
        speeds.ring_rps = 60.0 / TAU;

        vehicle.advance_one_step(gears, &mut speeds, arrangement, 1.0 / 120.0);

        let generator_speed_rad_s = speeds.ring_rps * TAU;
        let expected_energy_j =
            rotational_kinetic_energy(vehicle.flywheel_inertia_kg_m2, generator_speed_rad_s);
        assert!((vehicle.flywheel_energy_j - expected_energy_j).abs() < 0.001);
        assert!(vehicle.flywheel_energy_j > 0.0);
    }

    #[test]
    fn battery_power_reports_discharge_positive_and_charging_negative() {
        let mut vehicle = RaceVehicle::default();
        vehicle.generator_power_w = 90_000.0;
        vehicle.traction_motor_power_w = -50_000.0;

        assert!((vehicle.battery_power_w() - 55_000.0).abs() < 0.001);

        vehicle.generator_power_w = -90_000.0;
        vehicle.traction_motor_power_w = 40_500.0;
        assert!((vehicle.battery_power_w() - (-36_000.0)).abs() < 0.001);
    }
}
