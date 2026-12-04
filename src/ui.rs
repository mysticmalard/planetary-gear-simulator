// SPDX-FileCopyrightText: 2026 MysticMalard
// SPDX-License-Identifier: GPL-3.0-only

use std::time::{Duration, Instant};

use gpui::{
    AppContext as _, Context, Entity, PathBuilder, Pixels, Point, Render, Rgba, Subscription,
    Timer, Window, canvas, div, point, prelude::*, px, rgb,
};
use wgpui_components::slider::{Slider, SliderEvent, SliderState, SliderValue};

use crate::{
    geometry::{self, Point2},
    simulation::{GearMotion, GearPart, GearTeeth, ShaftSpeeds, SolveFor, SpeedSolveFor},
};

const SCENE_WIDTH: f32 = 620.0;
const SCENE_HEIGHT: f32 = 520.0;
const RING_MARGIN: f32 = 20.0;
const MARK_RADIUS: f32 = 2.0;

pub(crate) struct SimulatorView {
    gears: GearTeeth,
    motion: GearMotion,
    speeds: ShaftSpeeds,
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
    subscriptions: Vec<Subscription>,
}

impl SimulatorView {
    pub(crate) fn new(cx: &mut Context<Self>) -> Self {
        let gears = GearTeeth::default();
        let mut view = Self {
            gears,
            motion: GearMotion::default(),
            speeds: ShaftSpeeds::default(),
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
            subscriptions: Vec::new(),
        };
        view.speeds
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
                        if view.motion.advance(view.speeds, elapsed) {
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

    fn subscribe_to_sliders(&mut self, window: &Window, cx: &mut Context<Self>) {
        if !self.subscriptions.is_empty() {
            return;
        }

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
        self.speeds
            .update_derived_speed(self.gears, self.speed_solve_for);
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
        self.speeds
            .set_manual_speed(self.gears, self.speed_solve_for, shaft, value);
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
        self.speeds.update_derived_speed(self.gears, solve_for);
        self.sync_speed_slider_values(window, cx);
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
            (&self.sun_speed_slider, self.speeds.sun_rps * 60.0),
            (&self.carrier_speed_slider, self.speeds.carrier_rps * 60.0),
            (&self.ring_speed_slider, self.speeds.ring_rps * 60.0),
        ] {
            slider.update(cx, |state, cx| {
                state.set_value(value, window, cx);
            });
        }
    }
}

impl Render for SimulatorView {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.subscribe_to_sliders(window, cx);
        let gears = self.gears;
        let sun_outline = geometry::external_gear_outline(gears.sun);
        let planet_outline = geometry::external_gear_outline(gears.planet);
        let ring_inner_outline = geometry::internal_gear_outline(gears.ring);
        let ring_outer_outline =
            geometry::circle_outline(geometry::pitch_radius(gears.ring) + RING_MARGIN, 128);
        let motion = self.motion;
        let planets = gears.planet_poses_at(
            motion.sun_angle_rad,
            motion.ring_angle_rad,
            motion.carrier_angle_rad,
        );

        let gear_summary = format!(
            "{} sun / {} planet / {} ring teeth, {} planets",
            gears.sun, gears.planet, gears.ring, gears.num_planets
        );

        let gear_controls_toggle = div()
            .id("gear-controls-toggle")
            .flex()
            .justify_between()
            .px_3()
            .py_2()
            .rounded_md()
            .cursor_pointer()
            .bg(rgb(0x374151))
            .on_click(cx.listener(|view, _, _, cx| {
                view.gear_controls_expanded = !view.gear_controls_expanded;
                cx.notify();
            }))
            .child("Gear teeth")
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
                self.speeds.sun_rps * 60.0,
                &self.sun_speed_slider,
                self.speed_solve_for == SpeedSolveFor::Sun,
                rgb(0x44dddd),
            ))
            .child(manual_speed_slider(
                "Carrier speed",
                self.speeds.carrier_rps * 60.0,
                &self.carrier_speed_slider,
                self.speed_solve_for == SpeedSolveFor::Carrier,
                rgb(0xff8888),
            ))
            .child(manual_speed_slider(
                "Ring speed",
                self.speeds.ring_rps * 60.0,
                &self.ring_speed_slider,
                self.speed_solve_for == SpeedSolveFor::Ring,
                rgb(0x88ff88),
            ));

        let mut controls = div()
            .flex()
            .flex_col()
            .gap_4()
            .w(px(270.0))
            .h_full()
            .overflow_y_scroll()
            .flex_shrink_0()
            .child(div().text_xl().child("Planetary Gear Simulator"))
            .child(gear_controls_toggle);
        if self.gear_controls_expanded {
            controls = controls.child(gear_controls);
        }
        controls = controls
            .child(div().text_sm().child(gear_summary))
            .child(speed_controls_toggle);
        if self.speed_controls_expanded {
            controls = controls.child(speed_controls);
        }

        let scene = div()
            .flex()
            .flex_col()
            .flex_1()
            .justify_center()
            .items_center()
            .child(
                canvas(
                    |_bounds, _window, _cx| {},
                    move |bounds, _state, window, _cx| {
                        let center = point(
                            bounds.origin.x + bounds.size.width / 2.0,
                            bounds.origin.y + bounds.size.height / 2.0,
                        );

                        let sun_angle = motion.sun_angle_rad.to_degrees() - 90.0;
                        let ring_angle = motion.ring_angle_rad.to_degrees() - 90.0
                            + gears.ring_phase_offset_degrees();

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
            );

        div()
            .flex()
            .flex_row()
            .gap_6()
            .p_6()
            .bg(rgb(0x1f2937))
            .size_full()
            .items_center()
            .text_color(rgb(0xffffff))
            .child(controls)
            .child(scene)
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
