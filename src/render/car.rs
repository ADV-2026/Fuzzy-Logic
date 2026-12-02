//! Car scene layout and car drawing.

use eframe::egui::{Color32, Painter, Shape, Stroke};
use fuzzy_parking::car::sim::{
    Pose, CAR_LENGTH, CAR_WIDTH, GARAGE_BACK_Y, GARAGE_X, SLOT_CENTER_X, SLOT_DEPTH, WORLD_X,
};

use super::{oriented_rect, steered, View, DARK_RED, GLASS, HEADLIGHT, RED, TYRE};

/// Distance of both axles from the vehicle centre.
const AXLE: f64 = 0.3;

/// Visible part of the world. Larger than the reference scene (x 0..10, y -1..5),
/// because the car can swing out of that area while manoeuvring.
pub const LAYOUT: super::Layout = super::Layout {
    view_x: (-1.0, 11.0),
    view_y: (-1.3, 9.0),
    world_x: WORLD_X,
    label_every: 1,
    garage_x: GARAGE_X,
    garage_back_y: GARAGE_BACK_Y,
    slot_center_x: SLOT_CENTER_X,
    slot_depth: SLOT_DEPTH,
};

pub fn draw(painter: &Painter, view: &View, pose: Pose, steering: f64) {
    let fwd = pose.heading();
    let left = (-fwd.1, fwd.0);
    // Point in the car's frame -> world.
    let at = |f: f64, l: f64| {
        (
            pose.x + f * fwd.0 + l * left.0,
            pose.y + f * fwd.1 + l * left.1,
        )
    };

    // Wheels. A positive steering angle turns the front wheels to the right.
    let front_dir = steered(fwd, steering);
    for (f, dir) in [(AXLE, front_dir), (-AXLE, fwd)] {
        for side in [-1.0, 1.0] {
            let wheel = oriented_rect(view, at(f, side * 0.5 * CAR_WIDTH), dir, 0.15, 0.055);
            painter.add(Shape::convex_polygon(wheel, TYRE, Stroke::NONE));
        }
    }

    // Body.
    let body = oriented_rect(
        view,
        (pose.x, pose.y),
        fwd,
        0.5 * CAR_LENGTH,
        0.5 * CAR_WIDTH - 0.04,
    );
    painter.add(Shape::convex_polygon(
        body,
        RED,
        Stroke::new(1.5_f32, DARK_RED),
    ));

    // Windscreen (front) and rear window.
    let windscreen = oriented_rect(view, at(0.2, 0.0), fwd, 0.09, 0.2);
    painter.add(Shape::convex_polygon(windscreen, GLASS, Stroke::NONE));
    let rear_window = oriented_rect(view, at(-0.36, 0.0), fwd, 0.05, 0.18);
    painter.add(Shape::convex_polygon(rear_window, GLASS, Stroke::NONE));

    // Headlights mark the nose.
    for side in [-1.0, 1.0] {
        let (x, y) = at(0.5 * CAR_LENGTH - 0.04, side * 0.17);
        painter.circle_filled(view.to_screen(x, y), 0.05 * view.scale, HEADLIGHT);
    }

    // Vehicle centre: the point the controller steers.
    painter.circle_filled(view.to_screen(pose.x, pose.y), 2.5, Color32::WHITE);
}
