use galawww::{Input, Telemetry, TireParams, Vehicle, VehicleParams};

const DT: f64 = 1.0 / 60.0;

fn run(car: &mut Vehicle, input: &Input, seconds: f64) -> Telemetry {
    let n = (seconds / DT).round() as usize;
    let mut t = car.telemetry();
    for _ in 0..n {
        t = car.step(input, DT);
    }
    t
}

fn corner(params: VehicleParams) -> (Vehicle, Telemetry) {
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), 5.0);
    let t = run(
        &mut car,
        &Input {
            throttle: 0.35,
            steer: 0.12,
            ..Default::default()
        },
        4.0,
    );
    (car, t)
}

#[test]
fn anti_roll_bars_reduce_roll() {
    let mut soft = VehicleParams::default();
    soft.suspension.anti_roll_front = 0.0;
    soft.suspension.anti_roll_rear = 0.0;
    let (_, soft_t) = corner(soft);

    let mut stiff = VehicleParams::default();
    stiff.suspension.anti_roll_front = 30000.0;
    stiff.suspension.anti_roll_rear = 30000.0;
    let (_, stiff_t) = corner(stiff);

    assert!(
        stiff_t.roll.abs() < soft_t.roll.abs() * 0.85,
        "stiff bars do not reduce roll: stiff {} vs soft {}",
        stiff_t.roll,
        soft_t.roll
    );
    assert!(stiff_t.grounded.iter().all(|g| *g), "a wheel lifted off the ground");
}

#[test]
fn anti_roll_bars_shift_axle_load_transfer() {
    // Front bar only: the front axle should take more of the load difference.
    let mut front_bar = VehicleParams::default();
    front_bar.suspension.anti_roll_front = 30000.0;
    front_bar.suspension.anti_roll_rear = 0.0;
    let (_, front_t) = corner(front_bar);
    let front_diff = (front_t.wheel_loads[1] - front_t.wheel_loads[0]).abs();
    let rear_diff = (front_t.wheel_loads[3] - front_t.wheel_loads[2]).abs();

    // Rear bar only: the rear axle should take more of the load difference.
    let mut rear_bar = VehicleParams::default();
    rear_bar.suspension.anti_roll_front = 0.0;
    rear_bar.suspension.anti_roll_rear = 30000.0;
    let (_, rear_t) = corner(rear_bar);
    let rear_front_diff = (rear_t.wheel_loads[1] - rear_t.wheel_loads[0]).abs();
    let rear_rear_diff = (rear_t.wheel_loads[3] - rear_t.wheel_loads[2]).abs();

    assert!(
        front_diff > rear_diff,
        "front bar should load the front axle more: front {} rear {}",
        front_diff,
        rear_diff
    );
    assert!(
        rear_rear_diff > rear_front_diff,
        "rear bar should load the rear axle more: front {} rear {}",
        rear_front_diff,
        rear_rear_diff
    );
    assert!(
        front_diff > rear_front_diff,
        "front bar should give more front load transfer than the rear bar car: {} vs {}",
        front_diff,
        rear_front_diff
    );
}

#[test]
fn bump_stop_force_is_progressive() {
    let s = VehicleParams::default().suspension;
    let over = 0.03;
    let f1 = s.bump_stop_force(0, s.max_travel + over);
    let f2 = s.bump_stop_force(0, s.max_travel + 2.0 * over);
    assert!(f1 > 0.0, "bump stop gives no force past max travel");
    assert!(f2 > 2.0 * f1, "bump stop is not progressive: f1 {} f2 {}", f1, f2);
    assert_eq!(s.bump_stop_force(0, s.max_travel * 0.5), 0.0);
}

#[test]
fn stiff_bump_stop_holds_the_car_higher() {
    let mut soft = VehicleParams::default();
    soft.suspension.max_travel = 0.02;
    soft.suspension.bump_stop_front = 20000.0;
    soft.suspension.bump_stop_rear = 20000.0;
    let mut soft_car = Vehicle::new(soft, 0.0, 0.0, 0.0);
    run(&mut soft_car, &Input::default(), 3.0);

    let mut stiff = VehicleParams::default();
    stiff.suspension.max_travel = 0.02;
    stiff.suspension.bump_stop_front = 500000.0;
    stiff.suspension.bump_stop_rear = 500000.0;
    let mut stiff_car = Vehicle::new(stiff, 0.0, 0.0, 0.0);
    run(&mut stiff_car, &Input::default(), 3.0);

    assert!(
        stiff_car.pos.z > soft_car.pos.z + 0.01,
        "stiff bump stop does not hold the car higher: stiff {} vs soft {}",
        stiff_car.pos.z,
        soft_car.pos.z
    );
    assert!(soft_car.wheels.iter().all(|w| w.grounded));
    assert!(stiff_car.wheels.iter().all(|w| w.grounded));
}

#[test]
fn ackermann_steering_turns_the_inner_wheel_more() {
    let mut p = VehicleParams::default();
    p.steering.ackermann = 1.0;
    let angle = 0.3;
    let (left, right) = p.front_steer_angles(angle);
    assert!(left > angle && right < angle, "left {} right {} center {}", left, right, angle);
    assert!(left > right, "inner wheel should turn more: left {} right {}", left, right);

    // Negative steering (right turn): the right wheel is the inner wheel.
    let (left_neg, right_neg) = p.front_steer_angles(-angle);
    assert!(right_neg.abs() > left_neg.abs(), "right turn inner wheel: {} vs {}", right_neg, left_neg);

    // Parallel steering gives equal angles.
    p.steering.ackermann = 0.0;
    let (pl, pr) = p.front_steer_angles(angle);
    assert!((pl - angle).abs() < 1e-12 && (pr - angle).abs() < 1e-12);
}

#[test]
fn ackermann_lowers_front_slip_difference() {
    let mut parallel = VehicleParams::default();
    parallel.steering.ackermann = 0.0;
    let mut parallel_car = Vehicle::new(parallel, 0.0, 0.0, 0.0);
    run(&mut parallel_car, &Input::driving(0.4, 0.0), 1.2);
    let p_t = run(
        &mut parallel_car,
        &Input {
            throttle: 0.2,
            steer: 0.35,
            ..Default::default()
        },
        2.5,
    );

    let mut ackermann = VehicleParams::default();
    ackermann.steering.ackermann = 1.0;
    let mut ackermann_car = Vehicle::new(ackermann, 0.0, 0.0, 0.0);
    run(&mut ackermann_car, &Input::driving(0.4, 0.0), 1.2);
    let a_t = run(
        &mut ackermann_car,
        &Input {
            throttle: 0.2,
            steer: 0.35,
            ..Default::default()
        },
        2.5,
    );

    let p_diff = (p_t.slip_angles[0] - p_t.slip_angles[1]).abs();
    let a_diff = (a_t.slip_angles[0] - a_t.slip_angles[1]).abs();
    assert!(
        a_diff < p_diff,
        "Ackermann should reduce front slip difference: ackermann {} vs parallel {}",
        a_diff,
        p_diff
    );
}

#[test]
fn toe_in_gives_opposite_front_slip_angles() {
    let p = VehicleParams::default();
    assert_eq!(p.wheel_toe(0), 0.0);

    let mut toe = VehicleParams::default();
    toe.suspension.toe_front = 0.04;
    assert!(toe.wheel_toe(0) < 0.0 && toe.wheel_toe(1) > 0.0, "toe-in wheel signs are wrong");
    let left_toe = toe.wheel_toe(0);
    let right_toe = toe.wheel_toe(1);
    assert!((left_toe + right_toe).abs() < 1e-12, "toe should be symmetric");

    let mut car = Vehicle::new(toe, 0.0, 0.0, 0.0);
    run(&mut car, &Input::default(), 1.0);
    let t = run(&mut car, &Input::driving(0.25, 0.0), 3.0);
    assert!(
        t.slip_angles[0] * t.slip_angles[1] < 0.0,
        "toe-in should give opposite front slip angles: {:?}",
        &t.slip_angles[..2]
    );
    assert!(
        t.yaw_rate.abs() < 0.05,
        "toe-in should not turn the car: yaw rate {}",
        t.yaw_rate
    );
}

#[test]
fn camber_leans_with_compression_and_makes_thrust() {
    let p = VehicleParams::default();
    let static_camber = p.wheel_camber(0, 0.0);
    assert!(static_camber < 0.0, "default front camber should be negative: {}", static_camber);
    let compressed = p.wheel_camber(0, 0.1);
    assert!(
        compressed < static_camber,
        "compression should add negative camber: {} -> {}",
        static_camber,
        compressed
    );
    assert!((p.wheel_camber(0, 0.1) - p.wheel_camber(1, 0.1)).abs() < 1e-12);

    // Camber thrust pushes toward the lean and changes sign with camber.
    let tire = TireParams::default();
    let fz = 3000.0;
    let positive = tire.camber_thrust(0.05, fz);
    let negative = tire.camber_thrust(-0.05, fz);
    assert!(positive > 0.0 && negative < 0.0);
    assert!((positive + negative).abs() < 1e-9);
}

#[test]
fn negative_camber_adds_cornering_grip() {
    let mut flat = VehicleParams::default();
    flat.suspension.camber_front = 0.0;
    flat.suspension.camber_rear = 0.0;
    let (_, flat_t) = corner(flat);

    let mut cambered = VehicleParams::default();
    cambered.suspension.camber_front = -3.0_f64.to_radians();
    cambered.suspension.camber_rear = -2.0_f64.to_radians();
    let (_, cambered_t) = corner(cambered);

    assert!(
        cambered_t.lat_accel > flat_t.lat_accel,
        "negative camber should add lateral grip: cambered {} vs flat {}",
        cambered_t.lat_accel,
        flat_t.lat_accel
    );
}
