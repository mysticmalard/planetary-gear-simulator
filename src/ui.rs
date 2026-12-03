use gpui::{
    Context, PathBuilder, Pixels, Point, Render, Rgba, Window, canvas, div, point, prelude::*, px,
    rgb,
};

use crate::{
    geometry::{self, Point2},
    simulation::GearTeeth,
};

const SCENE_WIDTH: f32 = 620.0;
const SCENE_HEIGHT: f32 = 520.0;
const RING_MARGIN: f32 = 20.0;
const MARK_RADIUS: f32 = 2.0;

#[derive(Default)]
pub(crate) struct SimulatorView {
    gears: GearTeeth,
}

impl Render for SimulatorView {
    fn render(&mut self, _window: &mut Window, _cx: &mut Context<Self>) -> impl IntoElement {
        let gears = self.gears;
        let sun_outline = geometry::external_gear_outline(gears.sun);
        let planet_outline = geometry::external_gear_outline(gears.planet);
        let ring_inner_outline = geometry::internal_gear_outline(gears.ring);
        let ring_outer_outline =
            geometry::circle_outline(geometry::pitch_radius(gears.ring) + RING_MARGIN, 128);
        let planets = gears.planet_poses();

        let gear_summary = format!(
            "{} sun / {} planet / {} ring teeth, {} planets",
            gears.sun, gears.planet, gears.ring, gears.num_planets
        );

        div()
            .flex()
            .flex_col()
            .gap_3()
            .bg(rgb(0x1f2937))
            .size_full()
            .justify_center()
            .items_center()
            .text_color(rgb(0xffffff))
            .child(div().text_xl().child("Planetary Gear Simulator"))
            .child(
                canvas(
                    |_bounds, _window, _cx| {},
                    move |bounds, _state, window, _cx| {
                        let center = point(
                            bounds.origin.x + bounds.size.width / 2.0,
                            bounds.origin.y + bounds.size.height / 2.0,
                        );

                        let sun_angle = -90.0;
                        let ring_angle =
                            -90.0 - f32::from(1 - gears.planet % 2) * 180.0 / f32::from(gears.ring);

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
                            paint_polygon(
                                window,
                                center,
                                &arm,
                                0.0,
                                rgb(0xff8888),
                                Point2::default(),
                            );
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
                )
                .w(px(SCENE_WIDTH))
                .h(px(SCENE_HEIGHT)),
            )
            .child(div().child(gear_summary))
    }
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
