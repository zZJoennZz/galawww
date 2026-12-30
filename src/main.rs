//! Demo runs: straight acceleration, braking, skidpad cornering and a slalom.

use galawww::{
    BodyMaterial, CrankMaterial, EngineSpec, GearMode, HeadType, Input, Telemetry, Vehicle,
    VehicleParams,
};

fn run(car: &mut Vehicle, input: &Input, seconds: f64) -> Telemetry {
    let dt = 1.0 / 60.0;
    let n = (seconds / dt).round() as usize;
    let mut t = car.telemetry();
    for _ in 0..n {
        t = car.step(input, dt);
    }
    t
}

fn main() {
    let dt = 1.0 / 60.0;

    println!("== 1. Full throttle from rest ==");
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    println!("{:>5} {:>8} {:>6} {:>4} {:>8} {:>7}", "t s", "km/h", "rpm", "gear", "long g", "slip r");
    for step in 0..=12 {
        let t = car.telemetry();
        if step == 0 || (step >= 1 && step <= 12) {
            println!(
                "{:>5.1} {:>8.1} {:>6.0} {:>4} {:>8.2} {:>7.2}",
                t.time,
                t.speed_kph,
                t.rpm,
                t.gear,
                t.long_accel / 9.81,
                t.slip_ratios[2]
            );
        }
        run(&mut car, &Input::driving(1.0, 0.0), 1.0);
    }

    println!("\n== 2. Full brake from high speed ==");
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), 20.0);
    let t = car.telemetry();
    println!("start speed {:.1} km/h", t.speed_kph);
    let start_x = car.pos.x;
    for i in 1..=1200 {
        let t = car.step(&Input::braking(1.0), dt);
        if t.speed.abs() < 0.05 {
            println!("stopped at {:.2} s, distance {:.1} m", i as f64 * dt, car.pos.x - start_x);
            break;
        }
    }

    println!("\n== 3. Steady cornering (skidpad) ==");
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(1.0, 0.0), 6.0);
    let speed = car.telemetry().speed;
    let steer = 0.12;
    println!("entry speed {:.1} km/h, steer {:.2} rad", speed * 3.6, steer);
    println!("{:>5} {:>8} {:>8} {:>8} {:>8} {:>7}", "t s", "km/h", "lat g", "yaw rad/s", "roll deg", "rpm");
    for step in 0..=6 {
        let input = Input { throttle: 0.35, steer, gear: GearMode::Auto, ..Default::default() };
        let t = run(&mut car, &input, 1.0);
        println!(
            "{:>5.1} {:>8.1} {:>8.2} {:>8.2} {:>8.2} {:>7.0}",
            (step + 1) as f64,
            t.speed_kph,
            t.lat_accel / 9.81,
            t.yaw_rate,
            t.roll.to_degrees(),
            t.rpm
        );
    }

    println!("\n== 4. Slalom (steer sine, 60 km/h) ==");
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    run(&mut car, &Input::driving(0.6, 0.0), 5.0);
    let mut max_roll: f64 = 0.0;
    let mut max_lat: f64 = 0.0;
    let mut time: f64 = 0.0;
    for _ in 0..600 {
        let steer = 0.25 * (time * 1.5).sin();
        let t = car.step(&Input { throttle: 0.45, steer, ..Default::default() }, dt);
        time += dt;
        max_roll = max_roll.max(t.roll.abs());
        max_lat = max_lat.max(t.lat_accel.abs());
    }
    let t = car.telemetry();
    println!(
        "end {:.1} km/h, yaw {:.1} deg, max lat {:.2} g, max roll {:.2} deg, all wheels grounded: {}",
        t.speed_kph,
        car.q.to_yaw_degrees(),
        max_lat / 9.81,
        max_roll.to_degrees(),
        t.grounded.iter().all(|g| *g)
    );

    println!("\n== 5. Engine layout and materials comparison ==");
    let specs = [
        ("I4 2.0", EngineSpec::inline(4, 2.0)),
        (
            "I6 3.0",
            EngineSpec::inline(6, 3.0).with_crank(CrankMaterial::ForgedSteel),
        ),
        ("V6 3.5", EngineSpec::v(6, 3.5)),
        (
            "V8 5.0",
            EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel),
        ),
        (
            "V8 6.2 OHV",
            EngineSpec::v(8, 6.2)
                .with_head(HeadType::Ohv)
                .with_crank(CrankMaterial::ForgedSteel),
        ),
        (
            "V10 5.2",
            EngineSpec::v(10, 5.2).with_crank(CrankMaterial::ForgedSteel),
        ),
        (
            "V12 6.5",
            EngineSpec::v(12, 6.5).with_crank(CrankMaterial::ForgedSteel),
        ),
        ("Flat-4 2.0", EngineSpec::flat(4, 2.0)),
        (
            "Flat-6 4.0",
            EngineSpec::flat(6, 4.0).with_crank(CrankMaterial::ForgedSteel),
        ),
    ];
    println!(
        "{:<11} {:<4} {:<8} {:>5} {:>5} {:>7} {:>7} {:>7} {:>7} {:>9} {:>9} {:>8} {:>8} {:>8} {:>6}",
        "engine", "head", "block", "gears", "final", "mass kg", "redline", "peak Nm", "peak kW",
        "0-100 off", "0-100 TC", "1/4 off", "1/4 TC", "top km/h", "cg mm"
    );
    for (name, spec) in &specs {
        let build = spec.build();
        let params = spec.vehicle_params();
        let (t100_off, tq_off, top) = straight_line(&params, false);
        let (t100_on, tq_on, _) = straight_line(&params, true);
        let fmt = |v: Option<f64>| v.map(|x| format!("{:.2}", x)).unwrap_or_else(|| "-".to_string());
        println!(
            "{:<11} {:<4} {:<8} {:>5} {:>5.2} {:>7.0} {:>7.0} {:>7.0} {:>7.1} {:>9} {:>9} {:>8} {:>8} {:>8.0} {:>6.1}",
            name,
            format!("{:?}", spec.head),
            format!("{:?}", spec.block),
            params.gearbox.gear_ratios.len(),
            params.gearbox.final_drive,
            params.chassis.mass,
            build.params.redline_rpm,
            build.peak_torque_nm,
            build.peak_power_kw,
            fmt(t100_off),
            fmt(t100_on),
            fmt(tq_off),
            fmt(tq_on),
            top,
            params.chassis.cg_drop * 1000.0
        );
    }

    println!("\n== 6. Body material comparison (V8 5.0) ==");
    let engine = EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel);
    println!(
        "{:<11} {:>8} {:>6} {:>9} {:>9} {:>8}",
        "body", "mass kg", "final", "0-100 off", "0-100 TC", "top km/h"
    );
    for body in [
        BodyMaterial::Steel,
        BodyMaterial::Aluminum,
        BodyMaterial::Fiberglass,
        BodyMaterial::CarbonFiber,
    ] {
        let params = engine.vehicle_params_with_body(body);
        let (t100_off, _, top) = straight_line(&params, false);
        let (t100_on, _, _) = straight_line(&params, true);
        let fmt = |v: Option<f64>| v.map(|x| format!("{:.2}", x)).unwrap_or_else(|| "-".to_string());
        println!(
            "{:<11} {:>8.0} {:>6.2} {:>9} {:>9} {:>8.0}",
            format!("{:?}", body),
            params.chassis.mass,
            params.gearbox.final_drive,
            fmt(t100_off),
            fmt(t100_on),
            top
        );
    }

    println!("\n== 7. Braking from 100 km/h: ABS off vs on (V8 5.0) ==");
    let v8 = EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel).vehicle_params();
    for abs in [false, true] {
        let (dist, locked) = brake_from_100(&v8, abs);
        println!(
            "ABS {:<3}: distance {:5.1} m, wheels locked above 2 m/s: {}",
            if abs { "on" } else { "off" },
            dist,
            locked
        );
    }

    println!("\n== 8. Stability control in a power-on corner (V8 5.0, 80 km/h) ==");
    println!(
        "{:<6} {:>13} {:>10} {:>9} {:>11}",
        "ESC", "max rear slip", "max yaw", "max lat g", "heading deg"
    );
    for esc in [false, true] {
        let (rear_slip, yaw_rate, lat_g, heading) = corner_run(&v8, esc);
        println!(
            "{:<6} {:>12.1}° {:>10.2} {:>9.2} {:>11.1}",
            if esc { "on" } else { "off" },
            rear_slip.to_degrees(),
            yaw_rate,
            lat_g,
            heading
        );
    }

    println!("\n== 9. Wear: new car vs worn car ==");
    println!(
        "{:<11} {:>8} {:>8} {:>8} {:>9} {:>9} {:>11} {:>11}",
        "state", "engine", "tires", "brakes", "0-100 s", "100-0 m", "tires end", "engine end"
    );
    for (name, condition) in [("new", 1.0), ("worn 30%", 0.3)] {
        let (t100, distance, start, end) = wear_run(condition);
        let avg = |a: [f64; 4]| a.iter().sum::<f64>() / 4.0;
        let t100 = t100.map(|v| format!("{:.2}", v)).unwrap_or_else(|| "-".to_string());
        println!(
            "{:<11} {:>8.4} {:>8.4} {:>8.4} {:>9} {:>9.1} {:>11.5} {:>11.5}",
            name,
            start.engine_condition,
            avg(start.tire_conditions),
            avg(start.brake_conditions),
            t100,
            distance,
            avg(end.tire_conditions),
            end.engine_condition
        );
    }
}

/// Wear check: set all parts to `condition`, run 0-100 km/h, then brake to rest.
/// Returns (0-100 time, braking distance, telemetry before, telemetry after).
fn wear_run(condition: f64) -> (Option<f64>, f64, Telemetry, Telemetry) {
    let dt = 1.0 / 60.0;
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    car.conditions.tires = [condition; 4];
    car.conditions.brakes = [condition; 4];
    car.conditions.engine = condition;
    let start = car.telemetry();
    let mut t100 = None;
    for i in 1..=1200 {
        let t = car.step(&Input::driving(1.0, 0.0), dt);
        if t100.is_none() && t.speed >= 100.0 / 3.6 {
            t100 = Some(i as f64 * dt);
            break;
        }
    }
    let start_x = car.pos.x;
    let mut end = car.telemetry();
    let brake = Input {
        brake: 1.0,
        abs: true,
        ..Default::default()
    };
    for _ in 0..(30.0 / dt) as usize {
        end = car.step(&brake, dt);
        if end.speed.abs() < 0.05 {
            break;
        }
    }
    (t100, car.pos.x - start_x, start, end)
}

/// Full-throttle run from rest: 0-100 km/h time, 1/4 mile time and top speed.
fn straight_line(params: &VehicleParams, aids: bool) -> (Option<f64>, Option<f64>, f64) {
    let dt = 1.0 / 60.0;
    let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
    let mut t100 = None;
    let mut t_quarter = None;
    let mut top = 0.0_f64;
    for i in 1..=3000 {
        let input = Input {
            throttle: 1.0,
            traction_control: aids,
            abs: aids,
            stability_control: aids,
            ..Default::default()
        };
        let t = car.step(&input, dt);
        let time = i as f64 * dt;
        top = top.max(t.speed);
        if t100.is_none() && t.speed >= 100.0 / 3.6 {
            t100 = Some(time);
        }
        if t_quarter.is_none() && car.pos.x >= 402.336 {
            t_quarter = Some(time);
        }
    }
    (t100, t_quarter, top * 3.6)
}

/// Brake from 100 km/h to rest: stop distance and whether a wheel locked above 2 m/s.
fn brake_from_100(params: &VehicleParams, abs: bool) -> (f64, bool) {
    let dt = 1.0 / 60.0;
    let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
    while car.telemetry().speed < 100.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), dt);
    }
    let start_x = car.pos.x;
    let mut locked = false;
    for _ in 0..(30.0 / dt) as usize {
        let t = car.step(&Input { brake: 1.0, abs, ..Default::default() }, dt);
        if t.speed > 2.0 && t.wheel_spin.iter().any(|s| s.abs() < 1.0) {
            locked = true;
        }
        if t.speed.abs() < 0.05 {
            break;
        }
    }
    (car.pos.x - start_x, locked)
}

/// Accelerate to 80 km/h, then hold 0.35 steer and 0.9 throttle for 3 s.
/// Returns max rear slip angle (rad), max yaw rate (rad/s), max lateral g and heading change (deg).
fn corner_run(params: &VehicleParams, esc: bool) -> (f64, f64, f64, f64) {
    let dt = 1.0 / 60.0;
    let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
    while car.telemetry().speed < 80.0 / 3.6 {
        car.step(&Input::driving(1.0, 0.0), dt);
    }
    let start_yaw = car.q.to_yaw();
    let mut max_rear: f64 = 0.0;
    let mut max_yaw: f64 = 0.0;
    let mut max_lat: f64 = 0.0;
    for _ in 0..(3.0 / dt) as usize {
        let t = car.step(
            &Input {
                throttle: 0.9,
                steer: 0.35,
                stability_control: esc,
                ..Default::default()
            },
            dt,
        );
        max_rear = max_rear.max(t.slip_angles[2].abs()).max(t.slip_angles[3].abs());
        max_yaw = max_yaw.max(t.yaw_rate.abs());
        max_lat = max_lat.max(t.lat_accel.abs());
    }
    let heading = (car.q.to_yaw() - start_yaw).to_degrees();
    (max_rear, max_yaw, max_lat / 9.81, heading)
}
