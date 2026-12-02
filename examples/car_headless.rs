//! Headless run: park from a start pose and print the trajectory.
//! `cargo run --example headless -- <x> <y> <beta>`

use fuzzy_parking::car::sim::{Pose, Rng, Simulation};

fn main() {
    let args: Vec<f64> = std::env::args()
        .skip(1)
        .filter_map(|a| a.parse().ok())
        .collect();
    let start = match args[..] {
        [x, y, beta] => Pose::new(x, y, beta),
        [seed] => {
            let mut rng = Rng::new(seed as u64);
            Pose::random(|| rng.uniform())
        }
        _ => Pose::new(2.5, 3.5, 0.0),
    };

    let mut sim = Simulation::new(start);
    println!("step  dir        x       y     beta  steering");
    println!(
        "{:4}  {:8}  {:6.3}  {:6.3}  {:7.2}",
        0, "-", start.x, start.y, start.beta
    );
    while !sim.arrived() && sim.steps < 2000 {
        sim.step();
        println!(
            "{:4}  {:8}  {:6.3}  {:6.3}  {:7.2}  {:8.3}",
            sim.steps,
            format!("{:?}", sim.direction),
            sim.pose.x,
            sim.pose.y,
            sim.pose.beta,
            sim.steering
        );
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
