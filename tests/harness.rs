//! Validation harness: reproducible driving scenarios with CSV telemetry and
//! printed metrics. Used for physics calibration and regression guardrails.
//!
//! Usage (run from the repo root):
//! ```text
//! cargo run --example harness -- accel
//! cargo run --example harness -- braking            # ABS on
//! cargo run --example harness -- braking --off        # ABS off
//! cargo run --example harness -- skidpad
//! cargo run --example harness -- slalom
//! cargo run --example harness -- coastdown
//! cargo run --example harness -- wear
//! cargo run --example harness -- all
//! ```
//!
//! CSV telemetry rows are written to `target/harness/<scenario>.csv`, and one
//! `METRIC name=value` line is printed per measured result for scripting/CI.

use galawww::{GearMode, Input, Telemetry, Vehicle, VehicleParams};
use std::env;
use std::fs;
use std::path::PathBuf;

const DT: f64 = 1.0 / 60.0;
const G: f64 = 9.81;

const DRIVE_HEADER: &str = "t_s,speed_kph,rpm,gear,long_g,lat_g,slip_fl,slip_fr,slip_rl,slip_rr,ground_fl,ground_fr,ground_rl,ground_rr\n";
const BRAKE_HEADER: &str = "t_s,speed_kph,rpm,gear,long_g,lat_g,slip_fl,slip_fr,slip_rl,slip_rr,ground_fl,ground_fr,ground_rl,ground_rr\n";
const SKID_HEADER: &str = "t_s,speed_kph,rpm,gear,long_g,lat_g,steer,slip_fl,slip_fr,slip_rl,slip_rr,ground_fl,ground_fr,ground_rl,ground_rr\n";

fn output_dir() -> PathBuf {
    let dir = PathBuf::from("target").join("harness");
    let _ = fs::create_dir_all(&dir);
    dir
}

fn write_csv(name: &str, header: &str, rows: &[String]) {
    let mut body = String::from(header);
    for row in rows {
        body.push_str(row);
    }
    let path = output_dir().join(format!("{}.csv", name));
    if fs::write(&path, body).is_ok() {
        println!("CSV -> {}", path.display());
    }
}

fn metric(key: &str, value: f64) {
    println!("METRIC {}={:.4}", key, value);
}

fn default_params() -> VehicleParams {
    VehicleParams::default()
}

fn row_drive(t: &Telemetry, step: usize) -> String {
    format!(
        "{:.3},{:.1},{:.0},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{},{},{},{}\n",
        step as f64 * DT,
        t.speed_kph,
        t.rpm,
        t.gear,
        t.long_accel / G,
        t.lat_accel / G,
        t.slip_ratios[0],
        t.slip_ratios[1],
        t.slip_ratios[2],
        t.slip_ratios[3],
        t.grounded[0] as u8,
        t.grounded[1] as u8,
        t.grounded[2] as u8,
        t.grounded[3] as u8,
    )
}

fn row_skid(t: &Telemetry, step: usize, steer: f64) -> String {
    format!(
        "{:.3},{:.1},{:.0},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{},{},{},{}\n",
        step as f64 * DT,
        t.speed_kph,
        t.rpm,
        t.gear,
        t.long_accel / G,
        t.lat_accel / G,
        steer,
        t.slip_ratios[0],
        t.slip_ratios[1],
        t.slip_ratios[2],
        t.slip_ratios[3],
        t.grounded[0] as u8,
        t.grounded[1] as u8,
        t.grounded[2] as u8,
        t.grounded[3] as u8,
    )
}

/// Full-throttle launch to top speed. Metrics: 0–100 km/h, top speed, peak
/// longitudinal g, peak rear slip ratio (wheelspin under power).
fn scenario_accel() {
    let mut car = Vehicle::new(default_params(), 0.0, 0.0, 0.0);
    let mut rows = Vec::new();
    let mut t100 = None;
    let mut top_kph: f64 = 0.0;
    let mut max_long_g: f64 = 0.0;
    let mut max_rear_slip: f64 = 0.0;

    for i in 1..=2400 {
        let t = car.step(
            &Input {
                throttle: 1.0,
                traction_control: true,
                abs: true,
                stability_control: true,
                ..Default::default()
            },
            DT,
        );
        top_kph = top_kph.max(t.speed_kph);
        max_long_g = max_long_g.max(t.long_accel.abs() / G);
        max_rear_slip = max_rear_slip.max(t.slip_ratios[2].abs().max(t.slip_ratios[3].abs()));
        if t100.is_none() && t.speed >= 100.0 / 3.6 {
            t100 = Some(i as f64 * DT);
        }
        rows.push(row_drive(&t, i));
    }

    write_csv("accel", DRIVE_HEADER, &rows);
    metric("accel.t0_100_s", t100.unwrap_or(f64::NAN));
    metric("accel.top_kph", top_kph);
    metric("accel.max_long_g", max_long_g);
    metric("accel.max_rear_slip", max_rear_slip);
}

/// Brake from 100 km/h to rest, ABS on or off. Metrics: stop distance, stop
/// time, minimum deceleration, locked-wheel flag.
fn scenario_braking(abs_on: bool) {
    let mut car = Vehicle::new(default_params(), 0.0, 0.0, 0.0);
    while car.telemetry().speed < 100.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let start_x = car.pos.x;
    let mut rows = Vec::new();
    let mut locked = false;
    let mut min_dec_g: f64 = 0.0;
    let mut stop_t = None;

    for i in 1..=3000 {
        let t = car.step(
            &Input {
                brake: 1.0,
                abs: abs_on,
                ..Default::default()
            },
            DT,
        );
        if t.speed > 2.0 && t.wheel_spin.iter().any(|s| s.abs() < 1.0) {
            locked = true;
        }
        min_dec_g = min_dec_g.min(t.long_accel / G);
        if t.speed.abs() < 0.05 {
            stop_t = Some(i as f64 * DT);
            break;
        }
        rows.push(row_drive(&t, i));
    }

    let tag = if abs_on { "abs_on" } else { "abs_off" };
    write_csv(&format!("braking_{}", tag), BRAKE_HEADER, &rows);
    metric(&format!("braking.{}.distance_m", tag), car.pos.x - start_x);
    metric(&format!("braking.{}.stop_time_s", tag), stop_t.unwrap_or(f64::NAN));
    metric(&format!("braking.{}.min_decel_g", tag), min_dec_g);
    metric(&format!("braking.{}.locked_wheel", tag), locked as u8 as f64);
}

/// Steady cornering at 60 km/h with fixed steer. Metrics: average steady
/// lateral g (last 2 s), max yaw rate, max roll, heading change.
fn scenario_skidpad() {
    let mut car = Vehicle::new(default_params(), 0.0, 0.0, 0.0);
    while car.telemetry().speed < 60.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let start_yaw = car.q.to_yaw();
    let mut rows = Vec::new();
    let mut lat_sum = 0.0;
    let mut lat_n = 0;
    let mut max_yaw: f64 = 0.0;
    let mut max_roll: f64 = 0.0;
    let steer = 0.12;

    for i in 1..=360 {
        let t = car.step(
            &Input {
                throttle: 0.35,
                steer,
                gear: GearMode::Auto,
                ..Default::default()
            },
            DT,
        );
        if i > 120 {
            lat_sum += t.lat_accel.abs() / G;
            lat_n += 1;
        }
        max_yaw = max_yaw.max(t.yaw_rate.abs());
        max_roll = max_roll.max(t.roll.abs());
        rows.push(row_skid(&t, i, steer));
    }

    let heading_change = (car.q.to_yaw() - start_yaw).to_degrees();
    write_csv("skidpad", SKID_HEADER, &rows);
    metric("skidpad.steady_lat_g", lat_sum / lat_n.max(1) as f64);
    metric("skidpad.max_yaw_rate", max_yaw);
    metric("skidpad.max_roll_deg", max_roll.to_degrees());
    metric("skidpad.heading_change_deg", heading_change);
}

/// Sine-steer slalom after a launch run. Metrics: peak lateral g, peak roll,
/// end speed.
fn scenario_slalom() {
    let mut car = Vehicle::new(default_params(), 0.0, 0.0, 0.0);
    for _ in 0..300 {
        car.step(&Input::driving(0.6, 0.0), DT);
    }
    let mut rows = Vec::new();
    let mut max_lat_g: f64 = 0.0;
    let mut max_roll: f64 = 0.0;
    let mut time: f64 = 0.0;

    for i in 1..=720 {
        let steer = 0.25 * (time * 1.5).sin();
        let t = car.step(
            &Input {
                throttle: 0.45,
                steer,
                ..Default::default()
            },
            DT,
        );
        time += DT;
        max_lat_g = max_lat_g.max(t.lat_accel.abs() / G);
        max_roll = max_roll.max(t.roll.abs());
        rows.push(row_skid(&t, i, steer));
    }

    write_csv("slalom", SKID_HEADER, &rows);
    metric("slalom.max_lat_g", max_lat_g);
    metric("slalom.max_roll_deg", max_roll.to_degrees());
    metric("slalom.end_kph", car.telemetry().speed_kph);
}

/// Lift throttle into neutral from 120 km/h. Metrics: speed lost over 10 s.
fn scenario_coastdown() {
    let mut car = Vehicle::new(default_params(), 0.0, 0.0, 0.0);
    while car.telemetry().speed < 120.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let start_kph = car.telemetry().speed_kph;
    let mut rows = Vec::new();

    for i in 1..=600 {
        let t = car.step(
            &Input {
                gear: GearMode::Manual(0),
                throttle: 0.0,
                brake: 0.0,
                ..Default::default()
            },
            DT,
        );
        rows.push(row_drive(&t, i));
    }

    let end_kph = car.telemetry().speed_kph;
    write_csv("coastdown", DRIVE_HEADER, &rows);
    metric("coastdown.start_kph", start_kph);
    metric("coastdown.end_kph", end_kph);
    metric("coastdown.drop_kph", start_kph - end_kph);
}

/// New car vs 30%-worn car launch comparison. Runs to completion and tracks
/// both 0–100 time and actual top speed.
fn run_worn(condition: f64) -> (Option<f64>, f64) {
    let mut car = Vehicle::new(default_params(), 0.0, 0.0, 0.0);
    car.conditions.tires = [condition; 4];
    car.conditions.brakes = [condition; 4];
    car.conditions.engine = condition;

    let mut t100 = None;
    let mut top_kph: f64 = 0.0;
    for i in 1..=2400 {
        let t = car.step(&Input::driving(1.0, 0.0), DT);
        top_kph = top_kph.max(t.speed_kph);
        if t100.is_none() && t.speed >= 100.0 / 3.6 {
            t100 = Some(i as f64 * DT);
        }
    }
    (t100, top_kph)
}

fn scenario_wear() {
    let (new_t, new_top) = run_worn(1.0);
    let (worn_t, worn_top) = run_worn(0.3);
    metric("wear.new.t0_100_s", new_t.unwrap_or(f64::NAN));
    metric("wear.worn.t0_100_s", worn_t.unwrap_or(f64::NAN));
    metric("wear.new.top_kph", new_top);
    metric("wear.worn.top_kph", worn_top);
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let command = args.get(1).map(|s| s.as_str()).unwrap_or("all");
    let abs_off = args.iter().any(|a| a == "--off");

    match command {
        "accel" => scenario_accel(),
        "braking" => scenario_braking(!abs_off),
        "skidpad" => scenario_skidpad(),
        "slalom" => scenario_slalom(),
        "coastdown" => scenario_coastdown(),
        "wear" => scenario_wear(),
        "all" => {
            scenario_accel();
            scenario_braking(true);
            scenario_braking(false);
            scenario_skidpad();
            scenario_slalom();
            scenario_coastdown();
            scenario_wear();
        }
        other => {
            eprintln!(
                "Unknown scenario '{}'. Use: accel | braking [--off] | skidpad | slalom | coastdown | wear | all",
                other
            );
            std::process::exit(1);
        }
    }
}
