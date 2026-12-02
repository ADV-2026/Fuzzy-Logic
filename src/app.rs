//! The eframe application: vehicle and parking-type selection, layout, buttons
//! and the animation loop.

use eframe::egui;
use fuzzy_parking::{car, truck};

use crate::render::{self, Target};

const SIDE_PANEL_WIDTH: f32 = 230.0;
const DIAL_SIZE: f32 = 130.0;
/// Display only: the steering shown on the wheel and the front wheels turns
/// towards the controller's steering at most this fast (road-wheel degrees per
/// second at speed 1.0; the steering wheel turns three times as far)...
const STEER_RATE: f64 = 120.0;
/// ...and slows down near the target (approach rate, 1/s), as hands on a wheel do.
const STEER_EASE: f64 = 8.0;
/// Simulation step period, the same for both vehicles (reference: 120 ms).
const STEP_SECONDS: f64 = truck::sim::STEP_SECONDS;

/// Vehicle chosen in the side panel. Truck is the default.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VehicleKind {
    Car,
    #[default]
    Truck,
}

/// Parking method chosen in the side panel. Backward (into the garage) is the default.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ParkKind {
    #[default]
    Backward,
    Parallel,
}

/// Random numbers for start poses (both vehicles use the same generator).
type Rng = truck::sim::Rng;

/// Values shown in the side panel for the vehicle at its drawn position.
struct Readout {
    /// Orientation of the car, or of the tractor.
    beta: f64,
    /// Trailer orientation and hitch angle (truck only).
    trailer: Option<(f64, f64)>,
    /// Point traced by the trail, and its name.
    point: (f64, f64),
    point_name: &'static str,
}

/// One vehicle with its simulation, start pose and trail. Both vehicles are kept,
/// so switching between them keeps each one's state.
trait Run {
    /// Place the vehicle at a new random start pose (F-03, F-06) and reset.
    fn randomize(&mut self, rng: &mut Rng);
    /// Put the vehicle back at the start pose.
    fn restart(&mut self);
    /// Change the parking target and restart from the same pose.
    fn set_target(&mut self, target: Target);
    fn slot_width_range(&self) -> (f64, f64);
    fn arrived(&self) -> bool;
    /// One simulation step; the state before it is kept for the animation.
    fn step(&mut self);
    /// Forget the previous state (after the last step has been shown).
    fn settle(&mut self);
    fn driving_forward(&self) -> bool;
    fn steps(&self) -> u32;
    fn steering(&self) -> f64;
    /// Readout for the vehicle `t` (0..1) of the way through the current step.
    fn readout(&self, t: f64) -> Readout;
    /// Draw the scene with the vehicle `t` of the way through the current step.
    fn paint(&self, painter: &egui::Painter, rect: egui::Rect, t: f64, steering: f64);
}

struct CarRun {
    sim: car::sim::Simulation,
    start: car::sim::Pose,
    /// Pose before the most recent step, for interpolation.
    prev: car::sim::Pose,
    /// Path of the vehicle centre since the start.
    trail: Vec<(f64, f64)>,
    target: Target,
}

impl CarRun {
    fn new(rng: &mut Rng) -> Self {
        let start = car::sim::Pose::random(|| rng.uniform());
        Self {
            sim: car::sim::Simulation::new(start),
            start,
            prev: start,
            trail: vec![(start.x, start.y)],
            target: Target::Garage,
        }
    }

    /// Pose interpolated between the last two simulation steps (G-03).
    fn shown(&self, t: f64) -> car::sim::Pose {
        let (a, b) = (self.prev, self.sim.pose);
        // Shortest way round for the angle, in case it wrapped during the step.
        let mut d = b.beta - a.beta;
        if d > 180.0 {
            d -= 360.0;
        } else if d < -180.0 {
            d += 360.0;
        }
        car::sim::Pose {
            x: a.x + (b.x - a.x) * t,
            y: a.y + (b.y - a.y) * t,
            beta: a.beta + d * t,
        }
    }
}

impl Run for CarRun {
    fn randomize(&mut self, rng: &mut Rng) {
        self.start = car::sim::Pose::random(|| rng.uniform());
        self.restart();
    }

    fn restart(&mut self) {
        self.sim.reset(self.start);
        self.prev = self.start;
        self.trail.clear();
        self.trail.push((self.start.x, self.start.y));
    }

    fn set_target(&mut self, target: Target) {
        self.target = target;
        self.sim.set_scenario(match target {
            Target::Garage => car::sim::Scenario::Garage,
            Target::ParkingSlot { width } => car::sim::Scenario::ParkingSlot { width },
        });
        self.restart();
    }

    fn slot_width_range(&self) -> (f64, f64) {
        car::sim::SLOT_WIDTH_RANGE
    }

    fn arrived(&self) -> bool {
        self.sim.arrived()
    }

    fn step(&mut self) {
        self.prev = self.sim.pose;
        self.sim.step();
        self.trail.push((self.sim.pose.x, self.sim.pose.y));
    }

    fn settle(&mut self) {
        self.prev = self.sim.pose;
    }

    fn driving_forward(&self) -> bool {
        self.sim.direction == car::sim::Direction::Forward
    }

    fn steps(&self) -> u32 {
        self.sim.steps
    }

    fn steering(&self) -> f64 {
        self.sim.steering
    }

    fn readout(&self, t: f64) -> Readout {
        let pose = self.shown(t);
        Readout {
            beta: pose.beta,
            trailer: None,
            point: (pose.x, pose.y),
            point_name: "car centre",
        }
    }

    fn paint(&self, painter: &egui::Painter, rect: egui::Rect, t: f64, steering: f64) {
        let pose = self.shown(t);
        render::scene(
            painter,
            rect,
            &render::car::LAYOUT,
            self.target,
            &self.trail,
            (pose.x, pose.y),
            |p, view| render::car::draw(p, view, pose, steering),
        );
    }
}

struct TruckRun {
    sim: truck::sim::Simulation,
    start: truck::sim::Truck,
    /// Truck before the most recent step, for the animation.
    prev: truck::sim::Truck,
    /// Path of the trailer axle since the start.
    trail: Vec<(f64, f64)>,
    target: Target,
}

impl TruckRun {
    fn new(rng: &mut Rng) -> Self {
        let start = truck::sim::Truck::random(|| rng.uniform());
        let axle = start.trailer_axle();
        Self {
            sim: truck::sim::Simulation::new(start),
            start,
            prev: start,
            trail: vec![(axle.x, axle.y)],
            target: Target::Garage,
        }
    }

    /// Truck part-way through the current step (G-03). The step is re-simulated
    /// up to that point, so tractor and trailer move exactly as the model does.
    fn shown(&self, t: f64) -> truck::sim::Truck {
        if self.prev == self.sim.truck {
            return self.prev;
        }
        truck::sim::simulate_truck_part(self.prev, self.sim.steering, self.sim.direction, t)
    }
}

impl Run for TruckRun {
    fn randomize(&mut self, rng: &mut Rng) {
        self.start = truck::sim::Truck::random(|| rng.uniform());
        self.restart();
    }

    fn restart(&mut self) {
        self.sim.reset(self.start);
        self.prev = self.start;
        let axle = self.start.trailer_axle();
        self.trail.clear();
        self.trail.push((axle.x, axle.y));
    }

    fn set_target(&mut self, target: Target) {
        self.target = target;
        self.sim.set_scenario(match target {
            Target::Garage => truck::sim::Scenario::Garage,
            Target::ParkingSlot { width } => truck::sim::Scenario::ParkingSlot { width },
        });
        self.restart();
    }

    fn slot_width_range(&self) -> (f64, f64) {
        truck::sim::SLOT_WIDTH_RANGE
    }

    fn arrived(&self) -> bool {
        self.sim.arrived()
    }

    fn step(&mut self) {
        self.prev = self.sim.truck;
        self.sim.step();
        let axle = self.sim.truck.trailer_axle();
        self.trail.push((axle.x, axle.y));
    }

    fn settle(&mut self) {
        self.prev = self.sim.truck;
    }

    fn driving_forward(&self) -> bool {
        self.sim.direction == truck::sim::Direction::Forward
    }

    fn steps(&self) -> u32 {
        self.sim.steps
    }

    fn steering(&self) -> f64 {
        self.sim.steering
    }

    fn readout(&self, t: f64) -> Readout {
        let truck = self.shown(t);
        let axle = truck.trailer_axle();
        Readout {
            beta: truck.tractor.beta,
            trailer: Some((truck.trailer_beta, truck.hitch_angle())),
            point: (axle.x, axle.y),
            point_name: "trailer axle",
        }
    }

    fn paint(&self, painter: &egui::Painter, rect: egui::Rect, t: f64, steering: f64) {
        let truck = self.shown(t);
        let axle = truck.trailer_axle();
        render::scene(
            painter,
            rect,
            &render::truck::LAYOUT,
            self.target,
            &self.trail,
            (axle.x, axle.y),
            |p, view| render::truck::draw(p, view, truck, steering),
        );
    }
}

pub struct ParkingApp {
    rng: Rng,
    vehicle: VehicleKind,
    park: ParkKind,
    car: CarRun,
    truck: TruckRun,
    /// Slot width per vehicle (their scenes have different scales).
    car_slot_width: f64,
    truck_slot_width: f64,
    /// Time accumulated towards the next simulation step, in seconds.
    acc: f64,
    running: bool,
    /// Animation speed relative to the reference (one step per 120 ms).
    speed: f32,
    /// Steering angle as drawn (wheel and front wheels). Follows the simulation's
    /// steering smoothly; the simulation itself is not affected.
    shown_steering: f64,
}

impl ParkingApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.set_visuals(egui::Visuals::light());
        let mut rng = Rng::new(seed());
        // F-03: random position and angle at start.
        let car = CarRun::new(&mut rng);
        let truck = TruckRun::new(&mut rng);
        Self {
            rng,
            vehicle: VehicleKind::default(),
            park: ParkKind::default(),
            car,
            truck,
            car_slot_width: car::sim::SLOT_WIDTH_DEFAULT,
            truck_slot_width: truck::sim::SLOT_WIDTH_DEFAULT,
            acc: 0.0,
            running: false,
            speed: 1.0,
            shown_steering: 0.0,
        }
    }

    fn run(&self) -> &dyn Run {
        match self.vehicle {
            VehicleKind::Car => &self.car,
            VehicleKind::Truck => &self.truck,
        }
    }

    fn run_mut(&mut self) -> &mut dyn Run {
        match self.vehicle {
            VehicleKind::Car => &mut self.car,
            VehicleKind::Truck => &mut self.truck,
        }
    }

    fn slot_width_mut(&mut self) -> &mut f64 {
        match self.vehicle {
            VehicleKind::Car => &mut self.car_slot_width,
            VehicleKind::Truck => &mut self.truck_slot_width,
        }
    }

    fn target(&self) -> Target {
        match self.park {
            ParkKind::Backward => Target::Garage,
            ParkKind::Parallel => Target::ParkingSlot {
                width: match self.vehicle {
                    VehicleKind::Car => self.car_slot_width,
                    VehicleKind::Truck => self.truck_slot_width,
                },
            },
        }
    }

    fn stop(&mut self) {
        self.running = false;
        self.acc = 0.0;
    }

    /// F-06: stop any run and place the selected vehicle at a new random pose.
    fn randomize(&mut self) {
        self.stop();
        match self.vehicle {
            VehicleKind::Car => self.car.randomize(&mut self.rng),
            VehicleKind::Truck => self.truck.randomize(&mut self.rng),
        }
    }

    /// Apply the parking type / slot width to the selected vehicle and restart
    /// it from the same start pose, so both manoeuvres can be compared.
    fn apply_target(&mut self) {
        self.stop();
        let target = self.target();
        self.run_mut().set_target(target);
    }

    /// Advance the simulation by the frame time `dt` (seconds).
    fn advance(&mut self, dt: f64) {
        self.acc += dt * self.speed as f64;
        while self.acc >= STEP_SECONDS {
            self.acc -= STEP_SECONDS;
            if self.run().arrived() {
                // The last step has been fully shown: stop.
                self.stop();
                self.run_mut().settle();
                break;
            }
            self.run_mut().step();
        }
    }

    /// Fraction of the current step already shown.
    fn fraction(&self) -> f64 {
        (self.acc / STEP_SECONDS).clamp(0.0, 1.0)
    }

    fn side_panel(&mut self, ui: &mut egui::Ui, steering: f64) {
        let readout = self.run().readout(self.fraction());
        ui.vertical_centered(|ui| {
            ui.add_space(8.0);

            // Vehicle and parking method. Changing either stops the run.
            let (old_vehicle, old_park) = (self.vehicle, self.park);
            egui::Grid::new("selection")
                .num_columns(2)
                .spacing([8.0, 6.0])
                .show(ui, |ui| {
                    ui.label("Auto Type");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.vehicle, VehicleKind::Car, "Car");
                        ui.selectable_value(&mut self.vehicle, VehicleKind::Truck, "Truck");
                    });
                    ui.end_row();
                    ui.label("Park Type");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.park, ParkKind::Backward, "Backward");
                        ui.selectable_value(&mut self.park, ParkKind::Parallel, "Parallel");
                    });
                    ui.end_row();
                });
            let range = self.run().slot_width_range();
            let parallel = self.park == ParkKind::Parallel;
            let width = self.slot_width_mut();
            let old_width = *width;
            ui.add_enabled(
                parallel,
                egui::Slider::new(width, range.0..=range.1)
                    .fixed_decimals(2)
                    .text("slot width"),
            );
            let width_changed = *self.slot_width_mut() != old_width;
            // A newly selected vehicle keeps its start pose and takes over the parking type.
            if self.vehicle != old_vehicle || self.park != old_park || width_changed {
                self.apply_target();
            }

            ui.add_space(6.0);
            ui.separator();
            ui.add_space(6.0);

            ui.label(egui::RichText::new("Vehicle Angle").strong());
            let (resp, painter) =
                ui.allocate_painter(egui::vec2(DIAL_SIZE, DIAL_SIZE), egui::Sense::hover());
            render::angle_dial(
                &painter,
                resp.rect,
                readout.beta,
                readout.trailer.map(|(b, _)| b),
            );
            match readout.trailer {
                Some((trailer_beta, hitch)) => {
                    ui.label(format!(
                        "tractor {:.1}°   trailer {:.1}°",
                        readout.beta, trailer_beta
                    ));
                    ui.label(format!("hitch angle {:.1}°", hitch));
                }
                None => {
                    ui.label(format!("{:.1}°", readout.beta));
                }
            }

            ui.add_space(10.0);

            ui.label(egui::RichText::new("Steering Wheel").strong());
            let (resp, painter) =
                ui.allocate_painter(egui::vec2(DIAL_SIZE, DIAL_SIZE), egui::Sense::hover());
            render::steering_wheel(&painter, resp.rect, steering);
            ui.label(format!("{:.1}°", steering));

            ui.add_space(14.0);

            let button = |text: &str| {
                egui::Button::new(egui::RichText::new(text).size(18.0).strong())
                    .min_size(egui::vec2(SIDE_PANEL_WIDTH - 40.0, 40.0))
            };

            // F-05: movement starts with the Start button.
            let can_start = !self.running && !self.run().arrived();
            if ui.add_enabled(can_start, button("START")).clicked() {
                self.running = true;
            }
            ui.add_space(6.0);
            if ui.add(button("RANDOMIZE")).clicked() {
                self.randomize();
            }

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(6.0);

            let (status, color) = if self.run().arrived() && !self.running {
                ("Arrived", egui::Color32::from_rgb(40, 160, 60))
            } else if self.running {
                if self.run().driving_forward() {
                    ("Driving forward", egui::Color32::from_rgb(40, 90, 200))
                } else {
                    ("Driving backward", egui::Color32::from_rgb(200, 110, 20))
                }
            } else {
                ("Ready", egui::Color32::GRAY)
            };
            ui.label(egui::RichText::new(status).size(16.0).strong().color(color));
            ui.label(format!(
                "{}  x = {:.2}   y = {:.2}",
                readout.point_name, readout.point.0, readout.point.1
            ));
            ui.label(format!("steps: {}", self.run().steps()));

            ui.add_space(10.0);
            ui.add(egui::Slider::new(&mut self.speed, 0.25..=4.0).text("speed"));
        });
    }
}

impl eframe::App for ParkingApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if self.running {
            // Cap the frame time so a paused window does not cause a jump.
            let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
            self.advance(dt);
            ctx.request_repaint();
        }

        // As in the reference, the steering is zero while the controller is not active.
        let target = if self.running {
            self.run().steering()
        } else {
            0.0
        };
        // Display only: turn the drawn steering towards the target like a real
        // steering wheel instead of jumping, e.g. when the direction changes.
        let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64 * self.speed as f64;
        let diff = target - self.shown_steering;
        let rate = STEER_RATE.min(STEER_EASE * diff.abs());
        let turn = (rate * dt).min(diff.abs());
        self.shown_steering += turn.copysign(diff);
        if (target - self.shown_steering).abs() < 0.05 {
            self.shown_steering = target;
        } else {
            ctx.request_repaint();
        }
        let steering = self.shown_steering;

        egui::SidePanel::right("controls")
            .resizable(false)
            .exact_width(SIDE_PANEL_WIDTH)
            .show(ctx, |ui| self.side_panel(ui, steering));

        let t = self.fraction();
        egui::CentralPanel::default().show(ctx, |ui| {
            let (resp, painter) = ui.allocate_painter(ui.available_size(), egui::Sense::hover());
            self.run().paint(&painter, resp.rect, t, steering);
        });
    }
}

/// Seed for the random start poses.
#[cfg(not(target_arch = "wasm32"))]
fn seed() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(1)
}

/// Seed for the random start poses (the system clock is not available on the web).
#[cfg(target_arch = "wasm32")]
fn seed() -> u64 {
    (js_sys::Math::random() * 9_007_199_254_740_992.0) as u64
}
