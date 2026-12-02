//! Truck scene layout and drawing of the tractor with semi-trailer.

use eframe::egui::{Color32, Painter, Shape, Stroke};
use fuzzy_parking::truck::sim::{
    Truck, GARAGE_BACK_Y, GARAGE_X, KINGPIN_SETBACK, SLOT_CENTER_X, SLOT_DEPTH, TRACTOR_AXLE,
    TRACTOR_LENGTH, TRACTOR_WIDTH, TRAILER_LENGTH, TRAILER_WIDTH, WORLD_X,
};

use super::{oriented_rect, steered, View, DARK_RED, GLASS, HEADLIGHT, RED, TRAIL, TYRE};

const TRAILER: Color32 = Color32::from_rgb(236, 236, 240);
const TRAILER_EDGE: Color32 = Color32::from_gray(90);

/// Visible part of the world. Larger than the scene (x 0..25, y -2.5..12.5),
/// because the truck swings out of that area while manoeuvring, and deep enough
/// to show the whole garage.
pub const LAYOUT: super::Layout = super::Layout {
    view_x: (-3.0, 28.0),
    view_y: (-4.4, 23.0),
    world_x: WORLD_X,
    label_every: 5,
    garage_x: GARAGE_X,
    garage_back_y: GARAGE_BACK_Y,
    slot_center_x: SLOT_CENTER_X,
    slot_depth: SLOT_DEPTH,
};

fn tyre(painter: &Painter, view: &View, centre: (f64, f64), dir: (f64, f64)) {
    let wheel = oriented_rect(view, centre, dir, 0.13, 0.05);
    painter.add(Shape::convex_polygon(wheel, TYRE, Stroke::NONE));
}

/// Tractor with semi-trailer. The trailer is drawn over the tractor's rear
/// (fifth wheel), the cab on top.
pub fn draw(painter: &Painter, view: &View, truck: Truck, steering: f64) {
    let tractor = truck.tractor;
    let fwd = tractor.heading();

    // Tractor wheels. A positive steering angle turns the front wheels to the right.
    let front_dir = steered(fwd, steering);
    for (f, dir) in [(TRACTOR_AXLE, front_dir), (-TRACTOR_AXLE, fwd)] {
        for side in [-1.0, 1.0] {
            tyre(painter, view, tractor.at(f, side * 0.5 * TRACTOR_WIDTH), dir);
        }
    }

    // Tractor chassis and fifth wheel (mostly hidden under the trailer).
    let chassis = oriented_rect(view, tractor.at(-0.25, 0.0), fwd, 0.35, 0.2);
    painter.add(Shape::convex_polygon(
        chassis,
        Color32::from_gray(70),
        Stroke::NONE,
    ));
    let (hx, hy) = truck.hitch();
    painter.circle_filled(
        view.to_screen(hx, hy),
        0.12 * view.scale,
        Color32::from_gray(110),
    );

    // Trailer: axle group of two axles around the steered point, then the body.
    let axle = truck.trailer_axle();
    let tfwd = axle.heading();
    for f in [-0.16, 0.16] {
        for side in [-1.0, 1.0] {
            tyre(painter, view, axle.at(f, side * 0.5 * TRAILER_WIDTH), tfwd);
        }
    }
    let centre = truck.trailer_centre();
    let body = oriented_rect(
        view,
        (centre.x, centre.y),
        tfwd,
        0.5 * TRAILER_LENGTH,
        0.5 * TRAILER_WIDTH - 0.03,
    );
    painter.add(Shape::convex_polygon(
        body,
        TRAILER,
        Stroke::new(1.5_f32, TRAILER_EDGE),
    ));
    // Kingpin, seen through the trailer floor.
    let (kx, ky) = centre.at(0.5 * TRAILER_LENGTH - KINGPIN_SETBACK, 0.0);
    painter.circle_stroke(
        view.to_screen(kx, ky),
        2.5,
        Stroke::new(1.0_f32, TRAILER_EDGE),
    );

    // Cab: the front part of the tractor, in front of the trailer.
    let cab_len = 0.62;
    let cab = oriented_rect(
        view,
        tractor.at(0.5 * TRACTOR_LENGTH - 0.5 * cab_len, 0.0),
        fwd,
        0.5 * cab_len,
        0.5 * TRACTOR_WIDTH - 0.03,
    );
    painter.add(Shape::convex_polygon(
        cab,
        RED,
        Stroke::new(1.5_f32, DARK_RED),
    ));
    let windscreen = oriented_rect(view, tractor.at(0.43, 0.0), fwd, 0.07, 0.22);
    painter.add(Shape::convex_polygon(windscreen, GLASS, Stroke::NONE));

    // Headlights mark the nose.
    for side in [-1.0, 1.0] {
        let (x, y) = tractor.at(0.5 * TRACTOR_LENGTH - 0.03, side * 0.19);
        painter.circle_filled(view.to_screen(x, y), 0.045 * view.scale, HEADLIGHT);
    }

    // Trailer axle: the point the controller steers when reversing.
    painter.circle_filled(view.to_screen(axle.x, axle.y), 3.0, TRAIL);
}
