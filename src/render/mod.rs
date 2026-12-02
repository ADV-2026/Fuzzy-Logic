//! Drawing: the scene (grid, garage or parking slot, trail, vehicle) and the
//! two indicators. The scene layout is shared; each vehicle draws itself in
//! `car.rs` / `truck.rs`.

pub mod car;
pub mod truck;

use eframe::egui::{pos2, vec2, Align2, Color32, FontId, Painter, Pos2, Rect, Shape, Stroke};

pub(crate) const GRID: Color32 = Color32::from_gray(225);
pub(crate) const INK: Color32 = Color32::from_gray(60);
pub(crate) const RED: Color32 = Color32::from_rgb(214, 40, 40);
pub(crate) const DARK_RED: Color32 = Color32::from_rgb(120, 20, 20);
pub(crate) const TYRE: Color32 = Color32::from_gray(30);
pub(crate) const GLASS: Color32 = Color32::from_rgb(40, 50, 70);
pub(crate) const TRAIL: Color32 = Color32::from_rgb(90, 140, 220);
pub(crate) const HEADLIGHT: Color32 = Color32::from_rgb(255, 220, 90);
const PAVEMENT: Color32 = Color32::from_gray(205);

/// Parking target, independent of the vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Target {
    Garage,
    ParkingSlot { width: f64 },
}

/// Scene dimensions of one vehicle, in its own world units.
#[derive(Debug, Clone, Copy)]
pub struct Layout {
    /// Visible part of the world (larger than the scene, so the vehicle stays
    /// visible while manoeuvring).
    pub view_x: (f64, f64),
    pub view_y: (f64, f64),
    /// The scene itself; grid labels are drawn only inside it along x.
    pub world_x: (f64, f64),
    /// Grid labels every this many world units.
    pub label_every: i32,
    pub garage_x: (f64, f64),
    pub garage_back_y: f64,
    pub slot_center_x: f64,
    pub slot_depth: f64,
}

/// Maps world coordinates (y up) to screen coordinates (y down).
pub struct View {
    origin: Pos2,
    pub scale: f32,
    view_x0: f64,
    view_y0: f64,
}

impl View {
    fn fit(rect: Rect, layout: &Layout) -> Self {
        let (vx, vy) = (layout.view_x, layout.view_y);
        let (w, h) = ((vx.1 - vx.0) as f32, (vy.1 - vy.0) as f32);
        let scale = (rect.width() / w).min(rect.height() / h);
        // Centre the world in the available rectangle.
        let origin = pos2(
            rect.center().x - 0.5 * w * scale,
            rect.center().y + 0.5 * h * scale,
        );
        Self {
            origin,
            scale,
            view_x0: vx.0,
            view_y0: vy.0,
        }
    }

    pub fn to_screen(&self, x: f64, y: f64) -> Pos2 {
        pos2(
            self.origin.x + (x - self.view_x0) as f32 * self.scale,
            self.origin.y - (y - self.view_y0) as f32 * self.scale,
        )
    }
}

/// Draw the whole scene: grid, garage or slot, trail and vehicle (G-01, G-03).
/// `tip` is the current position of the traced point (end of the trail);
/// `vehicle` draws the vehicle itself.
pub fn scene(
    painter: &Painter,
    rect: Rect,
    layout: &Layout,
    target: Target,
    trail: &[(f64, f64)],
    tip: (f64, f64),
    vehicle: impl FnOnce(&Painter, &View),
) {
    painter.rect_filled(rect, 0.0, Color32::WHITE);
    let view = View::fit(rect, layout);
    let (vx, vy) = (layout.view_x, layout.view_y);

    if let Target::ParkingSlot { width } = target {
        pavement(painter, &view, layout, width);
    }

    // Grid, one line per world unit.
    let font = FontId::proportional(11.0);
    for i in (vx.0.ceil() as i32)..=(vx.1.floor() as i32) {
        let x = i as f64;
        painter.line_segment(
            [view.to_screen(x, vy.0), view.to_screen(x, vy.1)],
            Stroke::new(1.0_f32, GRID),
        );
        if i % layout.label_every == 0 && (layout.world_x.0..=layout.world_x.1).contains(&x) {
            let p = view.to_screen(x, vy.0) + vec2(0.0, -2.0);
            painter.text(
                p,
                Align2::CENTER_BOTTOM,
                i.to_string(),
                font.clone(),
                Color32::GRAY,
            );
        }
    }
    for i in (vy.0.ceil() as i32)..=(vy.1.floor() as i32) {
        let y = i as f64;
        painter.line_segment(
            [view.to_screen(vx.0, y), view.to_screen(vx.1, y)],
            Stroke::new(1.0_f32, GRID),
        );
        if i % layout.label_every == 0 {
            let p = view.to_screen(vx.0, y) + vec2(3.0, 0.0);
            painter.text(
                p,
                Align2::LEFT_CENTER,
                i.to_string(),
                font.clone(),
                Color32::GRAY,
            );
        }
    }

    match target {
        Target::Garage => garage(painter, &view, layout),
        Target::ParkingSlot { width } => parking_slot(painter, &view, layout, width),
    }

    // Path driven so far, ending at the vehicle's current (interpolated) position.
    if !trail.is_empty() {
        let mut points: Vec<Pos2> = trail.iter().map(|&(x, y)| view.to_screen(x, y)).collect();
        // The last simulated point lies ahead of the interpolated vehicle; replace it.
        if points.len() > 1 {
            points.pop();
        }
        points.push(view.to_screen(tip.0, tip.1));
        painter.add(Shape::line(points, Stroke::new(1.5_f32, TRAIL)));
    }

    vehicle(painter, &view);
}

fn garage(painter: &Painter, view: &View, layout: &Layout) {
    let wall = Stroke::new(4.0_f32, INK);
    let (l, r, back, front) = (
        layout.garage_x.0,
        layout.garage_x.1,
        layout.garage_back_y,
        0.15,
    );
    painter.line_segment([view.to_screen(l, front), view.to_screen(l, back)], wall);
    painter.line_segment([view.to_screen(r, front), view.to_screen(r, back)], wall);
    painter.line_segment([view.to_screen(l, back), view.to_screen(r, back)], wall);
    painter.text(
        view.to_screen(0.5 * (l + r), back) + vec2(0.0, 4.0),
        Align2::CENTER_TOP,
        "GARAGE",
        FontId::proportional(13.0),
        INK,
    );
}

/// Everything below the road edge `y = 0`, except the slot itself.
fn pavement(painter: &Painter, view: &View, layout: &Layout, width: f64) {
    let (vx, vy) = (layout.view_x, layout.view_y);
    let (l, r) = (
        layout.slot_center_x - 0.5 * width,
        layout.slot_center_x + 0.5 * width,
    );
    let blocks = [
        ((vx.0, 0.0), (l, vy.0)),
        ((r, 0.0), (vx.1, vy.0)),
        ((l, -layout.slot_depth), (r, vy.0)),
    ];
    for (a, b) in blocks {
        let rect = Rect::from_two_pos(view.to_screen(a.0, a.1), view.to_screen(b.0, b.1));
        painter.rect_filled(rect, 0.0, PAVEMENT);
    }
}

/// Kerb line with the recess of the parking slot.
fn parking_slot(painter: &Painter, view: &View, layout: &Layout, width: f64) {
    let vx = layout.view_x;
    let (c, depth) = (layout.slot_center_x, layout.slot_depth);
    let (l, r) = (c - 0.5 * width, c + 0.5 * width);
    let kerb = [
        (vx.0, 0.0),
        (l, 0.0),
        (l, -depth),
        (r, -depth),
        (r, 0.0),
        (vx.1, 0.0),
    ];
    let points: Vec<Pos2> = kerb.iter().map(|&(x, y)| view.to_screen(x, y)).collect();
    painter.add(Shape::line(points, Stroke::new(3.0_f32, INK)));
    painter.text(
        view.to_screen(c, -depth) + vec2(0.0, 4.0),
        Align2::CENTER_TOP,
        "PARKING SLOT",
        FontId::proportional(13.0),
        INK,
    );
}

/// A rectangle given in a local frame: half-length along `forward`, half-width across it.
pub(crate) fn oriented_rect(
    view: &View,
    centre: (f64, f64),
    forward: (f64, f64),
    half_len: f64,
    half_width: f64,
) -> Vec<Pos2> {
    let left = (-forward.1, forward.0);
    [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(sf, sl)| {
            let (f, l) = (sf * half_len, sl * half_width);
            view.to_screen(
                centre.0 + f * forward.0 + l * left.0,
                centre.1 + f * forward.1 + l * left.1,
            )
        })
        .collect()
}

/// Direction of the front wheels: a positive steering angle turns them to the right.
pub(crate) fn steered(fwd: (f64, f64), steering: f64) -> (f64, f64) {
    let theta = fwd.1.atan2(fwd.0) - steering.to_radians();
    (theta.cos(), theta.sin())
}

/// Compass-style dial showing the vehicle orientation (G-02) as a red needle.
/// For the truck, `trailer_beta` adds a grey needle for the trailer.
/// As in the reference: 0 = left, 90 = up, 180 = right, 270 = down.
pub fn angle_dial(painter: &Painter, rect: Rect, beta: f64, trailer_beta: Option<f64>) {
    let c = rect.center();
    let r = 0.5 * rect.width().min(rect.height()) - 16.0;
    painter.circle_filled(c, r, Color32::WHITE);
    painter.circle_stroke(c, r, Stroke::new(2.0_f32, INK));

    // Screen direction of an orientation angle.
    let dir = |deg: f64| {
        let a = deg.to_radians();
        vec2(-a.cos() as f32, -a.sin() as f32)
    };

    for i in 0..12 {
        let d = dir(i as f64 * 30.0);
        let len = if i % 3 == 0 { 8.0 } else { 4.0 };
        painter.line_segment([c + d * (r - len), c + d * r], Stroke::new(1.0_f32, INK));
    }
    let font = FontId::proportional(11.0);
    for deg in [0, 90, 180, 270] {
        painter.text(
            c + dir(deg as f64) * (r + 10.0),
            Align2::CENTER_CENTER,
            deg.to_string(),
            font.clone(),
            INK,
        );
    }

    if let Some(trailer_beta) = trailer_beta {
        let d = dir(trailer_beta);
        painter.line_segment(
            [c - d * (0.25 * r), c + d * (r - 18.0)],
            Stroke::new(5.0_f32, Color32::from_gray(150)),
        );
    }
    let d = dir(beta);
    painter.line_segment(
        [c - d * (0.25 * r), c + d * (r - 10.0)],
        Stroke::new(3.0_f32, RED),
    );
    painter.circle_filled(c, 4.0, INK);
}

/// Steering wheel that turns with the steering angle (G-02).
pub fn steering_wheel(painter: &Painter, rect: Rect, steering: f64) {
    /// The wheel turns further than the road wheels, as in a real vehicle.
    const RATIO: f64 = 3.0;

    let c = rect.center();
    let r = 0.5 * rect.width().min(rect.height()) - 14.0;
    let rim = Stroke::new(9.0_f32, Color32::from_gray(40));
    painter.circle_stroke(c, r, rim);

    // Positive steering = turn right = clockwise on screen.
    let turn = (steering * RATIO).to_radians();
    let spoke = Stroke::new(8.0_f32, Color32::from_gray(40));
    for base in [0.0_f64, 180.0, 90.0] {
        let a = base.to_radians() + turn;
        let d = vec2(a.cos() as f32, a.sin() as f32);
        painter.line_segment([c, c + d * r], spoke);
    }
    painter.circle_filled(c, 0.26 * r, Color32::from_gray(40));
    painter.circle_filled(c, 0.09 * r, Color32::from_gray(200));

    // Marker at the top of the rim shows the rotation clearly.
    let a = (-90.0_f64).to_radians() + turn;
    let d = vec2(a.cos() as f32, a.sin() as f32);
    painter.circle_filled(c + d * r, 3.5, RED);
}
