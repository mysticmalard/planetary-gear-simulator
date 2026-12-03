use gpui::{Context, Render, Window, div, prelude::*, px, rgb};

use crate::{geometry, simulation::GearTeeth};

#[derive(Default)]
pub(crate) struct SimulatorView {
    gears: GearTeeth,
}

impl Render for SimulatorView {
    fn render(&mut self, _window: &mut Window, _cx: &mut Context<Self>) -> impl IntoElement {
        let pitch_radii = format!(
            "Pitch radii: sun {:.0} px, planet {:.0} px, ring {:.0} px",
            geometry::pitch_radius(self.gears.sun),
            geometry::pitch_radius(self.gears.planet),
            geometry::pitch_radius(self.gears.ring),
        );

        div()
            .flex()
            .flex_col()
            .gap_3()
            .bg(rgb(0x1f2937))
            .size(px(600.0))
            .justify_center()
            .items_center()
            .text_color(rgb(0xffffff))
            .child(div().text_xl().child("Planetary Gear Simulator"))
            .child(div().child("GPUI starter - controls and animated gear drawing go here."))
            .child(div().child(pitch_radii))
    }
}
