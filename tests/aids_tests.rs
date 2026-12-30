use galawww::{CrankMaterial, EngineSpec, Input, Vehicle, VehicleParams};

const DT: f64 = 1.0 / 60.0;

fn full_throttle(tc: bool) -> Input {
    Input { throttle: 1.0, traction_control: tc, ..Default::default() }
}

fn v8_params() -> VehicleParams {
    EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel).vehicle_params()
}

#[test]
fn aids_are_off_by_default() {
    let input = Input::default();
    assert!(!input.traction_control);
    assert!(!input.abs);
    assert!(!input.stability_control);
}

#[test]
fn traction_control_cuts_wheelspin_and_improves_launch() {
    let params = v8_params();

    let run = |tc: bool, seconds: f64| -> (f64, f64) {
        let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
        let mut max_slip = 0.0_f64;
        let mut speed = 0.0;
        for _ in 0..(seconds / DT).round() as usize {
            let t = car.step(&full_throttle(tc), DT);
            for i in 0..4 {
                if car.params.driven[i] && t.grounded[i] {
                    max_slip = max_slip.max(t.slip_ratios[i]);
                }
            }
            speed = t.speed;
            assert!(speed.is_finite() && max_slip.is_finite());
        }
        (speed, max_slip)
    };

    let (speed_off, slip_off) = run(false, 4.0);
    let (speed_on, slip_on) = run(true, 4.0);
    assert!(slip_off > 2.0 * slip_on, "slip off {} vs on {}", slip_off, slip_on);
    assert!(speed_on > speed_off, "speed off {} vs on {}", speed_off, speed_on);

    let time_to_100 = |tc: bool| -> f64 {
        let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
        for i in 1..=1200 {
            let t = car.step(&full_throttle(tc), DT);
            if t.speed >= 100.0 / 3.6 {
                return i as f64 * DT;
            }
        }
        999.0
    };
    let off = time_to_100(false);
    let on = time_to_100(true);
    assert!(on < off - 0.3, "TC 0-100 {} s vs off {} s", on, off);
}

#[test]
fn abs_prevents_wheel_lock_and_shortens_braking() {
    let params = v8_params();

    let brake_from_100 = |abs: bool| -> (f64, f64) {
        let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
        while car.telemetry().speed < 100.0 / 3.6 {
            car.step(&Input::driving(1.0, 0.0), DT);
        }
        let start_x = car.pos.x;
        let mut min_spin = f64::INFINITY;
        for _ in 0..(30.0 / DT) as usize {
            let t = car.step(&Input { brake: 1.0, abs, ..Default::default() }, DT);
            if t.speed > 2.0 {
                for s in t.wheel_spin {
                    min_spin = min_spin.min(s.abs());
                }
            }
            if t.speed.abs() < 0.05 {
                break;
            }
        }
        (car.pos.x - start_x, min_spin)
    };

    let (dist_off, min_spin_off) = brake_from_100(false);
    let (dist_on, min_spin_on) = brake_from_100(true);
    assert!(min_spin_off < 1.0, "no lock without ABS: min spin {}", min_spin_off);
    assert!(min_spin_on > min_spin_off, "ABS min spin {} vs off {}", min_spin_on, min_spin_off);
    assert!(min_spin_on > 2.0, "ABS wheel almost locked: {}", min_spin_on);
    assert!(dist_on < dist_off, "ABS distance {} vs off {}", dist_on, dist_off);

    // Handbrake still locks the rear wheels when ABS is on.
    let mut car = Vehicle::new(VehicleParams::default(), 0.0, 0.0, 0.0);
    let mut t = car.telemetry();
    for _ in 0..300 {
        t = car.step(&Input::driving(1.0, 0.0), DT);
    }
    assert!(t.speed > 10.0);
    for _ in 0..60 {
        t = car.step(&Input { handbrake: 1.0, abs: true, ..Default::default() }, DT);
    }
    assert!(
        t.slip_ratios[2] < -0.5 && t.slip_ratios[3] < -0.5,
        "handbrake did not lock the rear wheels: {:?}",
        t.slip_ratios
    );
}

#[test]
fn stability_control_brakes_a_wheel_and_reduces_the_slide() {
    let params = v8_params();

    let corner = |esc: bool| -> (f64, f64, f64) {
        let mut car = Vehicle::new(params.clone(), 0.0, 0.0, 0.0);
        while car.telemetry().speed < 80.0 / 3.6 {
            car.step(&Input::driving(1.0, 0.0), DT);
        }
        let mut max_rear_slip = 0.0_f64;
        let mut max_yaw = 0.0_f64;
        let mut min_slip = f64::INFINITY;
        for _ in 0..(3.0 / DT) as usize {
            let t = car.step(
                &Input {
                    throttle: 0.9,
                    steer: 0.35,
                    stability_control: esc,
                    ..Default::default()
                },
                DT,
            );
            max_rear_slip = max_rear_slip.max(t.slip_angles[2].abs()).max(t.slip_angles[3].abs());
            max_yaw = max_yaw.max(t.yaw_rate.abs());
            for s in t.slip_ratios {
                min_slip = min_slip.min(s);
            }
            assert!(max_yaw.is_finite() && max_rear_slip.is_finite());
        }
        (max_rear_slip, max_yaw, min_slip)
    };

    let (rear_off, yaw_off, min_slip_off) = corner(false);
    let (rear_on, yaw_on, min_slip_on) = corner(true);
    assert!(
        yaw_on < yaw_off * 0.6,
        "yaw rate with ESC {} vs off {}",
        yaw_on,
        yaw_off
    );
    assert!(
        rear_on < rear_off * 0.75,
        "rear slip with ESC {} vs off {}",
        rear_on,
        rear_off
    );
    // A negative brake slip shows that one wheel got brake torque without pedal input.
    assert!(
        min_slip_on < -0.02,
        "ESC did not brake a wheel: min slip {}",
        min_slip_on
    );
    assert!(
        min_slip_on < min_slip_off - 0.01,
        "min slip with ESC {} vs off {}",
        min_slip_on,
        min_slip_off
    );
}
