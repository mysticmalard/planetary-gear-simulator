// SPDX-FileCopyrightText: 2026 MysticMalard
// SPDX-License-Identifier: GPL-3.0-only

use std::f32::consts::PI;

const MM_PER_TOOTH: f32 = 4.0 * PI;
const PRESSURE_ANGLE: f32 = 20.0 * PI / 180.0;
const CLEARANCE: f32 = 2.0;
const BACKLASH: f32 = 2.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Point2 {
    pub x: f32,
    pub y: f32,
}

impl Point2 {
    pub(crate) fn new(x: f32, y: f32) -> Self {
        Self { x, y }
    }

    pub(crate) fn length(self) -> f32 {
        self.x.hypot(self.y)
    }
}

pub(crate) fn pitch_radius(teeth: u16) -> f32 {
    MM_PER_TOOTH * f32::from(teeth) / PI / 2.0
}

pub(crate) fn external_gear_outline(teeth: u16) -> Vec<Point2> {
    let tooth_count = usize::from(teeth);
    if tooth_count < 4 {
        return Vec::new();
    }

    let pitch = pitch_radius(teeth);
    let outer = pitch + MM_PER_TOOTH / PI - CLEARANCE;
    let base = pitch * PRESSURE_ANGLE.cos();
    let root = pitch - (outer - pitch) - CLEARANCE;
    let tooth_thickness = MM_PER_TOOTH / 2.0 - BACKLASH / 2.0;
    let involute_offset = -involute_angle(base, pitch) - tooth_thickness / 2.0 / pitch;
    let half_tooth_angle = PI / tooth_count as f32;

    let mut tooth = vec![
        polar(root, -half_tooth_angle),
        polar(
            root,
            if root < base {
                involute_offset
            } else {
                -half_tooth_angle
            },
        ),
    ];

    for step in 0..=5 {
        tooth.push(involute_point(
            step as f32 / 5.0,
            root,
            base,
            outer,
            involute_offset,
            1.0,
        ));
    }
    for step in (0..=5).rev() {
        tooth.push(involute_point(
            step as f32 / 5.0,
            root,
            base,
            outer,
            involute_offset,
            -1.0,
        ));
    }

    tooth.push(polar(
        root,
        if root < base {
            -involute_offset
        } else {
            half_tooth_angle
        },
    ));
    tooth.push(polar(root, half_tooth_angle));

    let points_per_tooth = tooth.len();
    let mut outline = Vec::with_capacity(points_per_tooth * tooth_count);
    for index in 0..tooth_count {
        let rotation = -(index as f32) * 2.0 * PI / tooth_count as f32;
        outline.extend(tooth.iter().copied().map(|point| rotate(point, rotation)));
    }

    outline
}

pub(crate) fn internal_gear_outline(teeth: u16) -> Vec<Point2> {
    let pitch = pitch_radius(teeth);
    external_gear_outline(teeth)
        .into_iter()
        .map(|point| {
            let radius = point.length();
            let reflected_radius = 2.0 * pitch - radius;
            Point2::new(
                point.x * reflected_radius / radius,
                point.y * reflected_radius / radius,
            )
        })
        .collect()
}

pub(crate) fn circle_outline(radius: f32, segments: usize) -> Vec<Point2> {
    (0..segments)
        .map(|index| {
            let angle = index as f32 * 2.0 * PI / segments as f32;
            Point2::new(radius * angle.cos(), radius * angle.sin())
        })
        .collect()
}

pub(crate) fn signed_area(points: &[Point2]) -> f32 {
    if points.len() < 3 {
        return 0.0;
    }

    let mut area = 0.0;
    for index in 0..points.len() {
        let current = points[index];
        let next = points[(index + 1) % points.len()];
        area += current.x * next.y - next.x * current.y;
    }
    area / 2.0
}

fn polar(radius: f32, angle: f32) -> Point2 {
    Point2::new(radius * angle.sin(), radius * angle.cos())
}

fn involute_angle(radius1: f32, radius2: f32) -> f32 {
    ((radius2 / radius1).powi(2) - 1.0).sqrt() - (radius1 / radius2).acos()
}

fn involute_point(
    fraction: f32,
    root: f32,
    base: f32,
    outer: f32,
    offset: f32,
    side: f32,
) -> Point2 {
    let radius = (1.0 - fraction) * base.max(root) + fraction * outer;
    polar(radius, side * (involute_angle(base, radius) + offset))
}

fn rotate(point: Point2, angle: f32) -> Point2 {
    let (sin, cos) = angle.sin_cos();
    Point2::new(point.x * cos - point.y * sin, point.y * cos + point.x * sin)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn external_profile_has_expected_radius_and_point_count() {
        let teeth = 36;
        let outline = external_gear_outline(teeth);

        assert_eq!(pitch_radius(teeth), 72.0);
        assert_eq!(outline.len(), usize::from(teeth) * 16);
        assert!(outline.iter().all(|point| {
            let radius = point.length();
            (67.999..=74.001).contains(&radius)
        }));
    }

    #[test]
    fn internal_profile_reflects_tooth_depth_around_pitch_circle() {
        let outline = internal_gear_outline(72);

        assert_eq!(outline.len(), 72 * 16);
        assert!(outline.iter().all(|point| {
            let radius = point.length();
            (141.999..=148.001).contains(&radius)
        }));
    }

    #[test]
    fn rejects_profiles_with_too_few_teeth() {
        assert!(external_gear_outline(3).is_empty());
        assert!(internal_gear_outline(3).is_empty());
    }
}
