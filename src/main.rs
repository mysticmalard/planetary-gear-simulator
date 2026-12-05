// SPDX-FileCopyrightText: 2026 MysticMalard
// SPDX-License-Identifier: GPL-3.0-only

mod geometry;
mod simulation;
mod ui;
mod vehicle;

use gpui::{App, AppContext, Application, Bounds, WindowBounds, WindowOptions, px, size};

fn main() {
    Application::new().run(|cx: &mut App| {
        wgpui_components::init(cx);
        let bounds = Bounds::centered(None, size(px(1000.0), px(700.0)), cx);
        cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                ..Default::default()
            },
            |window, cx| cx.new(|cx| ui::SimulatorView::new(window, cx)),
        )
        .expect("failed to open the simulator window");
    });
}
