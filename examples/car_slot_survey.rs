//! Parallel parking from many random start poses, for several slot widths.
//! `cargo run --release --example slot_survey [runs] [trace-seed width]`
use fuzzy_parking::car::sim::{collides, wrap_180, Phase, Pose, Rng, Scenario, Simulation};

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
    let widths: Vec<f64> = (0..=18).map(|i| 2.2 + 0.1 * i as f64).collect();
    for width in widths {
        let mut rng = Rng::new(2026);
        let (mut ok, mut hit, mut timeout, mut sum, mut max) = (0, 0, 0, 0u64, 0u32);
        let (mut hit_park, mut hit_app) = (0, 0);
        let mut first_bad: Option<usize> = None;
        for i in 0..n {
            let start = Pose::random(|| rng.uniform());
            let mut sim = Simulation::with_scenario(start, Scenario::ParkingSlot { width });
            let (mut c_park, mut c_app) = (false, false);
            while !sim.arrived() && sim.steps < 1500 {
                let before = sim.pose;
                sim.step();
                // Also check half-way through the step.
                let mid = Pose::new(
                    0.5 * (before.x + sim.pose.x),
                    0.5 * (before.y + sim.pose.y),
                    before.beta + 0.5 * wrap_180(sim.pose.beta - before.beta),
                );
                if sim.collides() || collides(mid, sim.scenario()) {
                    if sim.phase == Phase::Park {
                        c_park = true
                    } else {
                        c_app = true
                    }
                    if std::env::var("V").is_ok() {
                        println!("hit {:?} run {i} at {:?}", sim.phase, sim.pose);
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
    let mut start = Pose::random(|| rng.uniform());
    for _ in 0..index {
        start = Pose::random(|| rng.uniform());
    }
    let mut sim = Simulation::with_scenario(start, Scenario::ParkingSlot { width });
    println!("start {start:?}");
    while !sim.arrived() && sim.steps < 200 {
        sim.step();
        println!(
            "{:4} {:?} {:8?} x {:6.3} y {:6.3} beta {:7.2} phi {:6.2} {}",
            sim.steps,
            sim.phase,
            sim.direction,
            sim.pose.x,
            sim.pose.y,
            sim.pose.beta,
            sim.steering,
            if sim.collides() { "COLLISION" } else { "" }
        );
    }
}
