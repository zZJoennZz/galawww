//! Scenario-level sanity bands for the default car.
//!
//! These guard against silent physics regressions (a parameter change that
//! quietly makes the car too fast, unbrakable, unstable or NaN-prone). Bands
//! are deliberately wide before calibration; tighten them once reference cars
//! have target numbers (see README-harness.md).

use galawww::{GearMode, Input, Vehicle, VehicleParams};

const DT: f64 = 1.0 / 60.0;

fn default_car() -> Vehicle {
    Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0)
}

/// Full-throttle launch with aids on; returns 0–100 km/h time if reached.
fn launch_to_100(car: &mut Vehicle) -> Option<f64> {
    for i in 1..=3000 {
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
        if t.speed >= 100.0 / 3.6 {
            return Some(i as f64 * DT);
        }
    }
    None
}

#[test]
fn default_car_zero_to_100_in_band() {
    let mut car = default_car();
    let t = launch_to_100(&mut car).expect("default car should reach 100 km/h");
    assert!(
        (4.0..=18.0).contains(&t),
        "0–100 km/h in {:.2} s, outside band 4.0–18.0 s",
        t
    );
}

#[test]
fn default_car_top_speed_in_band_and_finite() {
    let mut car = default_car();
    let mut top_kph: f64 = 0.0;
    for _ in 0..=3600 {
        let t = car.step(&Input::driving(1.0, 0.0), DT);
        top_kph = top_kph.max(t.speed_kph);
    }
    assert!(
        (120.0..=360.0).contains(&top_kph),
        "top speed {:.1} km/h outside band 120–360",
        top_kph
    );
    assert!(top_kph.is_finite());
}

#[test]
fn braking_from_100_stops_in_band_distance() {
    let mut car = default_car();
    while car.telemetry().speed < 100.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let start_x = car.pos.x;
    for _ in 0..3600 {
        let t = car.step(
            &Input {
                brake: 1.0,
                abs: true,
                ..Default::default()
            },
            DT,
        );
        if t.speed.abs() < 0.05 {
            break;
        }
    }
    let distance = car.pos.x - start_x;
    assert!(
        (15.0..=85.0).contains(&distance),
        "100–0 braking distance {:.1} m outside band 15–85 m",
        distance
    );
}

#[test]
fn abs_prevents_wheel_lock_above_2_mps() {
    let mut car = default_car();
    while car.telemetry().speed < 100.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let mut locked = false;
    for _ in 0..3600 {
        let t = car.step(
            &Input {
                brake: 1.0,
                abs: true,
                ..Default::default()
            },
            DT,
        );
        if t.speed > 2.0 && t.wheel_spin.iter().any(|s| s.abs() < 1.0) {
            locked = true;
        }
        if t.speed.abs() < 0.05 {
            break;
        }
    }
    assert!(!locked, "ABS let a wheel lock while moving above 2 m/s");
}

#[test]
fn skidpad_holds_lateral_g_and_actually_turns() {
    let mut car = default_car();
    while car.telemetry().speed < 60.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let yaw0 = car.q.to_yaw();
    let mut lat_sum = 0.0;
    let mut samples = 0;
    for i in 1..=360 {
        let t = car.step(
            &Input {
                throttle: 0.35,
                steer: 0.12,
                gear: GearMode::Auto,
                ..Default::default()
            },
            DT,
        );
        if i > 120 {
            lat_sum += t.lat_accel.abs() / 9.81;
            samples += 1;
        }
    }
    let steady_g = lat_sum / samples.max(1) as f64;
    assert!(
        (0.45..=1.25).contains(&steady_g),
        "steady skidpad lateral g {:.2} outside band 0.45–1.25",
        steady_g
    );
    assert!(
        (car.q.to_yaw() - yaw0).abs() > 0.25,
        "car barely turned during the skidpad run"
    );
}

#[test]
fn coastdown_loses_speed_through_resistance() {
    let mut car = default_car();
    while car.telemetry().speed < 120.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let start_speed = car.telemetry().speed;
    for _ in 1..=600 {
        car.step(
            &Input {
                gear: GearMode::Manual(0),
                throttle: 0.0,
                brake: 0.0,
                ..Default::default()
            },
            DT,
        );
    }
    let drop = start_speed - car.telemetry().speed;
    assert!(
        drop > 0.5,
        "coastdown removed only {:.2} m/s over 10 s; drag/rolling resistance too weak",
        drop
    );
}

#[test]
fn worn_car_is_not_faster_than_new_car() {
    let launch = |condition: f64| -> (Option<f64>, f64) {
        let mut car = default_car();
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
    };

    let (new_t, new_top) = launch(1.0);
    let (worn_t, worn_top) = launch(0.3);
    if let (Some(new_t), Some(worn_t)) = (new_t, worn_t) {
        assert!(
            worn_t >= new_t - 0.5,
            "worn car 0–100 {:.2} s beat new car {:.2} s",
            worn_t,
            new_t
        );
    }
    assert!(
        worn_top <= new_top + 2.0,
        "worn top speed {:.1} km/h exceeded new top {:.1} km/h",
        worn_top,
        new_top
    );
}

#[test]
fn telemetry_stays_finite_through_a_mixed_run() {
    let mut car = default_car();
    for _ in 0..=3000 {
        let t = car.step(
            &Input {
                throttle: 1.0,
                steer: 0.05,
                abs: true,
                traction_control: true,
                ..Default::default()
            },
            DT,
        );
        assert!(t.speed.is_finite(), "non-finite speed");
        assert!(t.rpm.is_finite(), "non-finite rpm");
        for v in t
            .wheel_loads
            .iter()
            .chain(t.slip_ratios.iter())
            .chain(t.slip_angles.iter())
        {
            assert!(v.is_finite(), "non-finite wheel state");
        }
    }
}
