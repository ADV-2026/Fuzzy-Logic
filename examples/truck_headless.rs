//! Headless run: park from a start pose and print the trajectory.
//! `cargo run --example headless -- <x> <y> <beta>` (tractor centre, truck straight)
//! or `cargo run --example headless -- <seed>` for a random start.

use fuzzy_parking::truck::sim::{Pose, Rng, Simulation, Truck, CENTER_X, WORLD_SCALE};

fn main() {
    let args: Vec<f64> = std::env::args()
        .skip(1)
        .filter_map(|a| a.parse().ok())
        .collect();
    let start = match args[..] {
        [x, y, beta] => Truck::straight(Pose::new(x, y, beta)),
        [seed] => {
            let mut rng = Rng::new(seed as u64);
            Truck::random(|| rng.uniform())
        }
        // Start pose of car.gif, scaled to the truck's scene.
        _ => Truck::straight(Pose::new(
            CENTER_X - 2.5 * WORLD_SCALE,
            3.5 * WORLD_SCALE,
            0.0,
        )),
    };

    let mut sim = Simulation::new(start);
    println!("step  dir       tractor x/y/beta          trailer axle x/y/beta     hitch  steering");
    let row = |steps: u32, dir: &str, sim: &Simulation| {
        let (t, a) = (sim.truck.tractor, sim.truck.trailer_axle());
        println!(
            "{steps:4}  {dir:8}  {:6.2} {:6.2} {:7.2}    {:6.2} {:6.2} {:7.2}  {:6.1}  {:7.2}",
            t.x,
            t.y,
            t.beta,
            a.x,
            a.y,
            a.beta,
            sim.truck.hitch_angle(),
            sim.steering
        );
    };
    row(0, "-", &sim);
    while !sim.arrived() && sim.steps < 2000 {
        sim.step();
        row(sim.steps, &format!("{:?}", sim.direction), &sim);
    }
    println!(
        "{}",
        if sim.arrived() {
            "arrived"
        } else {
            "step limit reached"
        }
    );
}
