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
}
