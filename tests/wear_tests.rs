use carphys::{Input, PartConditions, Vehicle, VehicleParams, NEW_CONDITION};

const DT: f64 = 1.0 / 60.0;

fn run(car: &mut Vehicle, input: &Input, seconds: f64) {
    let n = (seconds / DT).round() as usize;
    for _ in 0..n {
        car.step(input, DT);
    }
}

fn speed_after(params: VehicleParams, seconds: f64) -> f64 {
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), seconds);
    car.telemetry().speed
}

fn brake_from_100(params: VehicleParams, prep: impl Fn(&mut Vehicle)) -> f64 {
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    prep(&mut car);
    while car.telemetry().speed < 100.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    let start_x = car.pos.x;
    let brake = Input {
        brake: 1.0,
        abs: true,
        ..Default::default()
    };
    for _ in 0..(30.0 / DT) as usize {
        let t = car.step(&brake, DT);
        if t.speed.abs() < 0.05 {
            break;
        }
    }
    car.pos.x - start_x
}

#[test]
fn telemetry_reports_part_conditions() {
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    car.conditions.tires = [0.9, 0.8, 0.7, 0.6];
    car.conditions.brakes = [0.5, 0.4, 0.3, 0.2];
    car.conditions.engine = 0.65;
    let t = car.telemetry();
    assert_eq!(t.tire_conditions, [0.9, 0.8, 0.7, 0.6]);
    assert_eq!(t.brake_conditions, [0.5, 0.4, 0.3, 0.2]);
    assert_eq!(t.engine_condition, 0.65);
}

#[test]
fn new_car_starts_at_full_condition_and_full_performance() {
    let params = VehicleParams::default();
    let conditions = PartConditions::default();
    assert_eq!(conditions.tires, [NEW_CONDITION; 4]);
    assert_eq!(conditions.brakes, [NEW_CONDITION; 4]);
    assert_eq!(conditions.engine, NEW_CONDITION);

    // Full condition gives exactly the new-part factors.
    assert_eq!(params.wear.tire_grip(1.0), 1.0);
    assert_eq!(params.wear.brake_torque(1.0), 1.0);
    assert_eq!(params.wear.engine_torque(1.0), 1.0);
    // A fully worn part gets its worn factor.
    assert_eq!(params.wear.tire_grip(0.0), params.wear.worn_tire_grip);
    assert_eq!(params.wear.brake_torque(0.0), params.wear.worn_brake_torque);
    assert_eq!(params.wear.engine_torque(0.0), params.wear.worn_engine_torque);
    // Conditioning is clamped.
    assert_eq!(params.wear.tire_grip(-1.0), params.wear.worn_tire_grip);
    assert_eq!(params.wear.tire_grip(2.0), 1.0);

    let car = Vehicle::new(params, 0.0, 0.0, 0.0);
    assert_eq!(car.conditions.tires, [1.0; 4]);
    assert_eq!(car.conditions.brakes, [1.0; 4]);
    assert_eq!(car.conditions.engine, 1.0);
}

#[test]
fn worn_tires_lengthen_braking() {
    let fresh = brake_from_100(VehicleParams::default(), |_| {});
    let worn = brake_from_100(VehicleParams::default(), |car| {
        car.conditions.tires = [0.2; 4];
    });
    assert!(
        worn > fresh + 3.0,
        "worn tires should brake longer: worn {} m vs fresh {} m",
        worn,
        fresh
    );
}

#[test]
fn worn_brakes_lengthen_braking() {
    let fresh = brake_from_100(VehicleParams::default(), |_| {});
    let worn = brake_from_100(VehicleParams::default(), |car| {
        car.conditions.brakes = [0.2; 4];
    });
    assert!(
        worn > fresh + 3.0,
        "worn brakes should brake longer: worn {} m vs fresh {} m",
        worn,
        fresh
    );
}

#[test]
fn worn_engine_lowers_acceleration() {
    let fresh = speed_after(VehicleParams::default(), 6.0);
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    car.conditions.engine = 0.2;
    run(&mut car, &Input::driving(1.0, 0.0), 6.0);
    let worn = car.telemetry().speed;
    assert!(worn < fresh - 1.0, "worn engine should be slower: worn {} vs fresh {}", worn, fresh);
}

#[test]
fn tires_wear_from_use_and_slip() {
    let mut params = VehicleParams::default();
    params.wear.tire_roll_wear = 1.0e-3;
    params.wear.tire_slip_wear = 1.0e-3;
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    run(&mut car, &Input::default(), 0.5);
    // At rest the tires barely wear from settling.
    assert!(
        car.conditions.tires.iter().all(|c| *c > 0.999),
        "tires wore too much at rest: {:?}",
        car.conditions.tires
    );

    run(&mut car, &Input::driving(1.0, 0.0), 2.0);
    let t = car.conditions.tires;
    assert!(t.iter().all(|c| *c < 1.0 && *c > 0.0), "tires did not wear: {:?}", t);
    // Driven rear wheels slip more, so they wear more than the front wheels.
    assert!(t[2] < t[0] && t[3] < t[1], "rear should wear more: {:?}", t);
}

#[test]
fn brakes_wear_under_braking() {
    let mut params = VehicleParams::default();
    params.wear.brake_wear_per_joule = 1.0e-6;
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    while car.telemetry().speed < 100.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), DT);
    }
    // Driving does not wear the brakes.
    assert_eq!(car.conditions.brakes, [1.0; 4]);

    let brake = Input {
        brake: 1.0,
        abs: true,
        ..Default::default()
    };
    for _ in 0..(10.0 / DT) as usize {
        let t = car.step(&brake, DT);
        if t.speed.abs() < 0.05 {
            break;
        }
    }
    let b = car.conditions.brakes;
    assert!(b.iter().all(|c| *c < 1.0 && *c > 0.0), "brakes did not wear: {:?}", b);
    // Front brakes do more work, so they wear more.
    assert!(b[0] < b[2] && b[1] < b[3], "front should wear more: {:?}", b);
}

#[test]
fn engine_wears_under_load_and_condition_clamps_at_zero() {
    let mut params = VehicleParams::default();
    params.wear.engine_wear_per_second = 0.1;
    let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::default(), 1.0);
    // Idle, closed throttle: no wear.
    assert_eq!(car.conditions.engine, 1.0);

    run(&mut car, &Input::driving(1.0, 0.0), 2.0);
    let engine = car.conditions.engine;
    assert!(engine < 1.0 && engine > 0.0, "engine did not wear: {}", engine);

    // Wear cannot push condition below zero.
    params.wear.tire_roll_wear = 10.0;
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    car.conditions.tires[2] = 0.001;
    run(&mut car, &Input::driving(1.0, 0.0), 1.0);
    assert_eq!(car.conditions.tires[2], 0.0);
}
