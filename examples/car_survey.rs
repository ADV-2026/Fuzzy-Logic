//! Park from many random start poses and report how the runs end.
use fuzzy_parking::car::sim::{Pose, Rng, Simulation, GARAGE_X};

fn main() {
    let mut rng = Rng::new(2026);
    let n = 20000;
    let (mut ok, mut timeout, mut missed) = (0, 0, 0);
    let (mut max_steps, mut sum_steps) = (0u32, 0u64);
    let (mut xmin, mut xmax, mut ymax) = (f64::MAX, f64::MIN, f64::MIN);
    let (mut worst_dx, mut worst_db) = (0f64, 0f64);
    let mut shown = 0;
    let mut left_scene = 0;
    for _ in 0..n {
        let start = Pose::random(|| rng.uniform());
        let mut sim = Simulation::new(start);
        let mut out = false;
        while !sim.arrived() && sim.steps < 3000 {
            sim.step();
            xmin = xmin.min(sim.pose.x);
            xmax = xmax.max(sim.pose.x);
            ymax = ymax.max(sim.pose.y);
            out |= sim.pose.y > 5.0 || sim.pose.x < 0.0 || sim.pose.x > 10.0;
        }
        if out {
            left_scene += 1;
        }
        if !sim.arrived() {
            timeout += 1;
            if shown < 5 {
                shown += 1;
                println!("timeout from {start:?} at {:?}", sim.pose);
            }
            continue;
        }
        max_steps = max_steps.max(sim.steps);
        sum_steps += sim.steps as u64;
        if sim.pose.x > GARAGE_X.0 && sim.pose.x < GARAGE_X.1 {
            ok += 1;
            worst_dx = worst_dx.max((sim.pose.x - 5.0).abs());
            worst_db = worst_db.max((sim.pose.beta - 90.0).abs());
        } else {
            missed += 1;
            if shown < 5 {
                shown += 1;
                println!("missed from {start:?} at {:?}", sim.pose);
            }
        }
    }
    println!("runs {n}: parked {ok}, missed garage {missed}, step limit {timeout}");
    println!(
        "steps: mean {:.0}, max {max_steps}",
        sum_steps as f64 / (ok + missed).max(1) as f64
    );
    println!("trajectory extent: x {xmin:.2}..{xmax:.2}, y max {ymax:.2}");
    println!("runs whose car centre left the scene (x 0..10, y <= 5): {left_scene}");
    println!("at arrival: max |x-5| {worst_dx:.3}, max |beta-90| {worst_db:.2}");
}
