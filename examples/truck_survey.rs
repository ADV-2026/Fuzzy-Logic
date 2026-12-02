//! Garage: park from many random start poses and report how the runs end.
use fuzzy_parking::truck::sim::{
    Rng, Simulation, Truck, CENTER_X, GARAGE_BACK_Y, GARAGE_X, WORLD_X, WORLD_Y,
};

fn main() {
    let mut rng = Rng::new(2026);
    let n = 20000;
    let (mut ok, mut timeout, mut touched) = (0, 0, 0);
    let (mut max_steps, mut sum_steps) = (0u32, 0u64);
    let (mut xmin, mut xmax, mut ymax) = (f64::MAX, f64::MIN, f64::MIN);
    let (mut worst_dx, mut worst_db, mut worst_hitch) = (0f64, 0f64, 0f64);
    let mut clearance = f64::MAX;
    let mut shown = 0;
    let mut left_scene = 0;
    for _ in 0..n {
        let start = Truck::random(|| rng.uniform());
        let mut sim = Simulation::new(start);
        let (mut out, mut touch) = (false, false);
        while !sim.arrived() && sim.steps < 3000 {
            sim.step();
            worst_hitch = worst_hitch.max(sim.truck.hitch_angle().abs());
            for (x, y) in sim.truck.outline() {
                xmin = xmin.min(x);
                xmax = xmax.max(x);
                ymax = ymax.max(y);
                out |= y > WORLD_Y.1 || x < WORLD_X.0 || x > WORLD_X.1;
                if y < 0.0 {
                    clearance = clearance.min(x - GARAGE_X.0).min(GARAGE_X.1 - x);
                    touch |= x <= GARAGE_X.0 || x >= GARAGE_X.1 || y <= GARAGE_BACK_Y;
                }
            }
        }
        left_scene += out as u32;
        if !sim.arrived() {
            timeout += 1;
            if shown < 5 {
                shown += 1;
                println!("timeout from {start:?} at {:?}", sim.truck);
            }
            continue;
        }
        max_steps = max_steps.max(sim.steps);
        sum_steps += sim.steps as u64;
        if touch {
            touched += 1;
        } else {
            ok += 1;
        }
        let axle = sim.truck.trailer_axle();
        worst_dx = worst_dx.max((axle.x - CENTER_X).abs());
        worst_db = worst_db
            .max((axle.beta - 90.0).abs())
            .max((sim.truck.tractor.beta - 90.0).abs());
    }
    println!("runs {n}: parked {ok}, touched garage wall {touched}, step limit {timeout}");
    println!(
        "steps: mean {:.0}, max {max_steps}",
        sum_steps as f64 / (ok + touched).max(1) as f64
    );
    println!("truck extent: x {xmin:.2}..{xmax:.2}, y max {ymax:.2}");
    println!(
        "runs that left the scene (x {:.0}..{:.0}, y <= {:.1}): {left_scene}",
        WORLD_X.0, WORLD_X.1, WORLD_Y.1
    );
    println!("smallest clearance to a garage wall: {clearance:.3}");
    println!("largest hitch angle on the way: {worst_hitch:.1} deg");
    println!(
        "at arrival: max |trailer axle x - centre| {worst_dx:.3}, max |beta - 90| {worst_db:.2}"
    );
}
