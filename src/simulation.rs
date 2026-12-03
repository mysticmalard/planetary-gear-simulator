use std::f32::consts::PI;

use crate::geometry::Point2;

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

    pub(crate) fn planet_poses(self) -> Vec<PlanetPose> {
        let orbit_radius = crate::geometry::pitch_radius(self.sun + self.planet);
        let count = self.num_planets.max(1);

        (0..count)
            .map(|index| {
                let mut position_deg = 360.0 * index as f32 / count as f32;
                let sun_angle_deg = 0.0;
                let ring_angle_deg = 0.0;
                let sun_mesh_angle = f32::from(self.sun) * (position_deg - sun_angle_deg);
                let ring_mesh_angle = f32::from(self.ring) * (ring_angle_deg - position_deg);
                let offset = wrap_degrees(ring_mesh_angle - sun_mesh_angle)
                    / f32::from(self.ring + self.sun);
                position_deg += offset;

                let angle_deg = f32::from(self.ring) / f32::from(self.planet)
                    * (ring_angle_deg - position_deg)
                    + 90.0
                    + 180.0 / f32::from(self.planet);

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
        let planets = GearTeeth::default().planet_poses();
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
}
