use carphys::{GearMode, Input, Vehicle, VehicleParams};

const DT: f64 = 1.0 / 60.0;

fn run(car: &mut Vehicle, input: &Input, seconds: f64) -> carphys::Telemetry {
    let n = (seconds / DT).round() as usize;
    let mut t = car.telemetry();
    for _ in 0..n {
        t = car.step(input, DT);
    }
    t
}

fn assert_state_finite(car: &Vehicle) {
    let t = car.telemetry();
    let vals = [
        car.pos.x, car.pos.y, car.pos.z, car.vel.x, car.vel.y, car.vel.z, car.omega.x, car.omega.y, car.omega.z,
        car.q.w, car.q.x, car.q.y, car.q.z, t.rpm, t.speed,
    ];
    assert!(vals.iter().all(|v| v.is_finite()), "non-finite state: {:?}", vals);
    assert!(car.wheels.iter().all(|w| w.spin.is_finite() && w.load.is_finite() && w.compression.is_finite()));
}

#[test]
fn rests_at_static_ride_height() {
    let params = VehicleParams::default();
    let car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
    assert!((car.pos.z - 0.47).abs() < 0.03, "start z = {}", car.pos.z);

    let mut car = car;
    let t = run(&mut car, &Input::default(), 3.0);
    assert_state_finite(&car);
    assert!(car.vel.length() < 0.05, "car drifts at rest: {:?}", car.vel);
    assert!((t.speed).abs() < 0.05);
    // Static wheel loads add up to the weight.
    let total: f64 = t.wheel_loads.iter().sum();
    let weight = params.chassis.mass * params.chassis.gravity;
    assert!((total - weight).abs() / weight < 0.05, "loads {} vs weight {}", total, weight);
    // Front axle carries the bias.
    let front = t.wheel_loads[0] + t.wheel_loads[1];
    assert!(
        (front / total - params.chassis.front_weight_bias).abs() < 0.03,
        "front bias {}",
        front / total
    );
    // Car stays at the same ride height.
    assert!((car.pos.z - 0.47).abs() < 0.02, "settled z = {}", car.pos.z);
}

#[test]
fn accelerates_straight_and_shifts_up() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    let t = run(&mut car, &Input::driving(1.0, 0.0), 10.0);
    assert_state_finite(&car);
    assert!(t.speed > 35.0, "speed after 10 s = {} m/s", t.speed);
    assert!(t.speed_kph < 350.0, "speed too high: {}", t.speed_kph);
    assert!(t.gear > 1, "gearbox did not shift up: gear {}", t.gear);
    assert!(car.pos.y.abs() < 0.5, "car drifted sideways: {}", car.pos.y);
    assert!(car.q.to_yaw().abs() < 0.02, "car yawed: {}", car.q.to_yaw());
    // Launch acceleration is limited by tire grip (about 1 g or less).
    assert!(t.long_accel < 12.0 && t.long_accel > -2.0);
}

#[test]
fn brakes_to_a_stop() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), 8.0);
    assert!(car.telemetry().speed_kph > 100.0, "not up to speed: {}", car.telemetry().speed_kph);
    let start_x = car.pos.x;
    let mut stopped_at = None;
    for i in 1..=1200 {
        let t = car.step(&Input::braking(1.0), DT);
        if t.speed.abs() < 0.1 && stopped_at.is_none() {
            stopped_at = Some(i as f64 * DT);
        }
    }
    assert_state_finite(&car);
    let t = car.telemetry();
    let stop_time = stopped_at.expect("car did not stop within 20 s");
    let distance = car.pos.x - start_x;
    assert!(t.speed.abs() < 0.05, "car moves after stop: {} m/s", t.speed);
    assert!(distance < 90.0, "braking distance too long: {} m", distance);
    assert!(stop_time > 1.5, "stopped unrealistically fast: {} s", stop_time);
}

#[test]
fn corners_with_lateral_grip_and_stays_upright() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), 6.0);
    let steer = 0.12;
    let mut t = car.telemetry();
    for _ in 0..8 {
        t = run(&mut car, &Input { throttle: 0.35, steer, gear: GearMode::Auto, ..Default::default() }, 1.0);
    }
    assert_state_finite(&car);
    assert!(t.yaw_rate > 0.1, "car does not turn left: yaw rate {}", t.yaw_rate);
    assert!(t.lat_accel > 3.0 && t.lat_accel < 12.0, "lateral accel {} m/s^2", t.lat_accel);
    assert!(t.roll.abs() < 0.15, "roll angle too large: {} rad", t.roll);
    assert!(t.grounded.iter().all(|g| *g), "wheels lifted off the ground");
    // Turning left moves the car to the left (+y).
    assert!(car.pos.y > 1.0, "car did not move left: y = {}", car.pos.y);
}

#[test]
fn handbrake_slides_the_rear() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), 5.0);
    let t = run(&mut car, &Input { steer: 0.3, handbrake: 1.0, ..Default::default() }, 1.0);
    assert_state_finite(&car);
    assert!(t.slip_ratios[2] < -0.5 && t.slip_ratios[3] < -0.5, "rear wheels not locked: {:?}", t.slip_ratios);
    assert!(t.speed_kph < 100.0, "handbrake does not slow the car: {} km/h", t.speed_kph);
}

#[test]
fn reverse_gear_drives_backwards() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    let t = run(&mut car, &Input { throttle: 0.5, gear: GearMode::Manual(-1), ..Default::default() }, 3.0);
    assert_state_finite(&car);
    assert!(t.speed < -2.0, "reverse speed = {} m/s", t.speed);
    assert!(car.pos.x < -1.0, "car did not move backwards: x = {}", car.pos.x);
}

#[test]
fn coasting_slows_down_and_stays_stable() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    let start = run(&mut car, &Input::driving(1.0, 0.0), 5.0).speed;
    let end = run(&mut car, &Input::default(), 10.0).speed;
    assert_state_finite(&car);
    assert!(end < start - 3.0, "coasting does not slow the car: {} -> {}", start, end);
    assert!(end > 0.0, "car stopped while coasting");
}

#[test]
fn all_wheel_drive_and_other_layouts_work() {
    for driven in [[true, true, true, true], [true, true, false, false], [false, false, true, true]] {
        let mut params = VehicleParams::default();
        params.driven = driven;
        let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
        let t = run(&mut car, &Input::driving(1.0, 0.0), 6.0);
        assert_state_finite(&car);
        assert!(t.speed > 15.0, "layout {:?} too slow: {} m/s", driven, t.speed);
    }
}
