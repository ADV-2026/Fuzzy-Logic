//! Parallel parking from many random start poses, for several slot widths.
//! `cargo run --release --example slot_survey [runs] [trace-seed width]`
use fuzzy_parking::truck::sim::{
    collides, simulate_truck_part, Phase, Rng, Scenario, Simulation, Truck, SLOT_WIDTH_RANGE,
};

fn main() {
    let args: Vec<f64> = std::env::args()
        .skip(1)
        .filter_map(|a| a.parse().ok())
        .collect();
    let n = args.first().copied().unwrap_or(2000.0) as usize;
    if args.len() >= 3 {
        trace(args[1] as u64, args[2]);
        return;
    }
    println!(
        "width  parked  collided  timeout  steps(mean/max)  park-collisions  approach-collisions"
    );
    let steps = ((SLOT_WIDTH_RANGE.1 - SLOT_WIDTH_RANGE.0) / 0.5).round() as usize;
    let widths: Vec<f64> = (0..=steps)
        .map(|i| SLOT_WIDTH_RANGE.0 + 0.5 * i as f64)
        .collect();
    for width in widths {
        let mut rng = Rng::new(2026);
        let (mut ok, mut hit, mut timeout, mut sum, mut max) = (0, 0, 0, 0u64, 0u32);
        let (mut hit_park, mut hit_app) = (0, 0);
        let mut first_bad: Option<usize> = None;
        for i in 0..n {
            let start = Truck::random(|| rng.uniform());
            let mut sim = Simulation::with_scenario(start, Scenario::ParkingSlot { width });
            let (mut c_park, mut c_app) = (false, false);
            while !sim.arrived() && sim.steps < 2000 {
                let before = sim.truck;
                sim.step();
                // Also check half-way through the step.
                let mid = simulate_truck_part(before, sim.steering, sim.direction, 0.5);
                if sim.collides() || collides(&mid, sim.scenario()) {
                    if sim.phase == Phase::Park {
                        c_park = true
                    } else {
                        c_app = true
                    }
                    if std::env::var("V").is_ok() {
                        println!("hit {:?} run {i} at {:?}", sim.phase, sim.truck);
                    }
                }
            }
            if !sim.arrived() {
                timeout += 1;
                first_bad.get_or_insert(i);
                continue;
            }
            if c_park || c_app {
                hit += 1;
                hit_park += c_park as u32;
                hit_app += c_app as u32;
                first_bad.get_or_insert(i);
            } else {
                ok += 1;
            }
            sum += sim.steps as u64;
            max = max.max(sim.steps);
        }
        println!("{width:5.1}  {ok:6}  {hit:8}  {timeout:7}  {:6.0}/{max:<5}  {hit_park:8}  {hit_app:8}   first bad run: {first_bad:?}",
            sum as f64 / (ok + hit).max(1) as f64);
    }
}

fn trace(index: u64, width: f64) {
    let mut rng = Rng::new(2026);
    let mut start = Truck::random(|| rng.uniform());
    for _ in 0..index {
        start = Truck::random(|| rng.uniform());
    }
    let mut sim = Simulation::with_scenario(start, Scenario::ParkingSlot { width });
    println!("start {start:?}");
    while !sim.arrived() && sim.steps < 1000 {
        sim.step();
        let (t, a) = (sim.truck.tractor, sim.truck.trailer_axle());
        println!(
            "{:4} {:?} {:8?} tractor {:6.2} {:6.2} {:7.2}  axle {:6.2} {:6.2} {:7.2}  hitch {:6.1}  phi {:6.2} {}",
            sim.steps,
            sim.phase,
            sim.direction,
            t.x,
            t.y,
            t.beta,
            a.x,
            a.y,
            a.beta,
            sim.truck.hitch_angle(),
            sim.steering,
            if sim.collides() { "COLLISION" } else { "" }
        );
    }
}
