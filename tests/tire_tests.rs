use carphys::{
    Input, TireCompound, TireParams, TireSize, TireSpec, Vehicle, VehicleParams, REFERENCE_LOAD_N,
};

const DT: f64 = 1.0 / 60.0;

#[test]
fn default_specs_keep_the_old_car() {
    let p = VehicleParams::default();
    assert!((p.chassis.mass - 1400.0).abs() < 1e-9);
    assert!((p.chassis.wheelbase - 2.6).abs() < 1e-9);
    assert!((p.suspension.spring_front - 35000.0).abs() < 1e-9);
    assert!((p.steering.max_angle - 0.55).abs() < 1e-9);
    assert!((p.brakes.torque_front - 1700.0).abs() < 1e-9);
    assert_eq!(p.driven, [false, false, true, true]);
    assert_eq!(p.front_tire.compound, TireCompound::Street);
    assert_eq!(p.rear_tire.compound, TireCompound::Street);
    // Default 225/45 R18 tire gives the old wheel radius of about 0.33 m.
    assert!((p.front_tire.radius_m() - 0.33).abs() < 0.002);
    assert!((p.front_tire.wheel_inertia() - 1.3).abs() < 0.1);
    assert!((TireParams::default().mu - 1.0).abs() < 1e-9);
}

#[test]
fn tire_size_comes_from_sidewall_markings() {
    let tire = TireSize::new(225.0, 45.0, 18.0);
    // 18 inch rim + 225 mm * 45% sidewall.
    let expected = 18.0 * 0.0254 * 0.5 + 0.225 * 0.45;
    assert!((tire.radius_m() - expected).abs() < 1e-12);
    assert!((tire.width_m() - 0.225).abs() < 1e-12);

    // A larger rim makes the tire larger; a lower aspect ratio makes it smaller.
    let big_rim = TireSize::new(225.0, 45.0, 19.0);
    assert!(big_rim.radius_m() > tire.radius_m());
    let low_profile = TireSize::new(225.0, 35.0, 18.0);
    assert!(low_profile.radius_m() < tire.radius_m());

    // Wider tire gives more wheel inertia.
    let wide = TireSpec::new(TireSize::new(275.0, 40.0, 18.0), TireCompound::Sport);
    let narrow = TireSpec::new(TireSize::new(195.0, 65.0, 15.0), TireCompound::Street);
    assert!(wide.wheel_inertia() > narrow.wheel_inertia());
}

#[test]
fn compound_classes_raise_grip_in_order() {
    let compounds = [
        TireCompound::Street,
        TireCompound::Sport,
        TireCompound::SemiSlick,
        TireCompound::Slick,
    ];
    let params: Vec<TireParams> = compounds.iter().map(|c| c.params()).collect();
    for w in params.windows(2) {
        assert!(w[1].mu > w[0].mu, "mu {:?} should rise", compounds);
        assert!(w[1].rolling_resistance < w[0].rolling_resistance);
        assert!(w[1].load_sensitivity < w[0].load_sensitivity);
        // Peak lateral force at a fixed load and slip angle also rises.
        let f0 = w[0].lateral_force(0.12, REFERENCE_LOAD_N).abs();
        let f1 = w[1].lateral_force(0.12, REFERENCE_LOAD_N).abs();
        assert!(f1 > f0, "lateral force should rise with compound");
    }
}

#[test]
fn load_sensitivity_reduces_grip_per_newton_at_high_load() {
    let street = TireCompound::Street.params();
    let slick = TireCompound::Slick.params();

    // Friction coefficient falls as load rises above the reference load.
    assert!(street.effective_mu(REFERENCE_LOAD_N) > street.effective_mu(REFERENCE_LOAD_N * 2.0));
    // Doubling the load gives less than double the peak force.
    let low = street.combined_force(0.0, 0.12, REFERENCE_LOAD_N).fy.abs();
    let high = street.combined_force(0.0, 0.12, REFERENCE_LOAD_N * 2.0).fy.abs();
    assert!(high < 2.0 * low, "high load force {} vs low {}", high, low);
    // Slicks lose a smaller share of grip under load than street tires.
    let street_loss = street.effective_mu(REFERENCE_LOAD_N * 2.0) / street.mu;
    let slick_loss = slick.effective_mu(REFERENCE_LOAD_N * 2.0) / slick.mu;
    assert!(slick_loss > street_loss, "slick {} vs street {}", slick_loss, street_loss);
}

#[test]
fn per_axle_tires_feed_radius_inertia_and_gearing() {
    let mut p = VehicleParams::default();
    p.front_tire = TireSpec::new(TireSize::new(225.0, 45.0, 18.0), TireCompound::Sport);
    p.rear_tire = TireSpec::new(TireSize::new(265.0, 35.0, 19.0), TireCompound::SemiSlick);

    assert!(p.wheel_radius(0) < p.wheel_radius(2));
    assert!(p.wheel_inertia(2) > 0.0 && p.wheel_inertia(0) > 0.0);
    // Rear-wheel drive uses the rear tire radius for gearing and top speed.
    assert!((p.driven_wheel_radius() - p.rear_tire.radius_m()).abs() < 1e-12);
    // Rolling resistance and nominal grip are load-weighted between the axles.
    let rr = p.rolling_resistance();
    assert!(rr > p.rear_tire.params().rolling_resistance);
    assert!(rr < p.front_tire.params().rolling_resistance);
    let mu = p.peak_mu();
    assert!(mu > p.front_tire.params().mu);
    assert!(mu < p.rear_tire.params().mu);

    // The car still builds and drives with different front and rear tires.
    let mut car = Vehicle::new(p, 0.0, 0.0, 0.0);
    for _ in 0..180 {
        let t = car.step(&Input::driving(0.5, 0.0), DT);
        assert!(t.speed.is_finite());
    }
    assert!(car.vel.length() > 1.0);
}

#[test]
fn better_compound_shortens_braking() {
    let stop_distance = |compound: TireCompound| -> f64 {
        let mut p = VehicleParams::default();
        p.front_tire = p.front_tire.with_compound(compound);
        p.rear_tire = p.rear_tire.with_compound(compound);
        let mut car = Vehicle::new(p, 0.0, 0.0, 0.0);
        while car.telemetry().speed < 100.0 / 3.6 {
            car.step(&Input::driving(1.0, 0.0), DT);
        }
        let start_x = car.pos.x;
        for _ in 0..(30.0 / DT) as usize {
            let t = car.step(
                &Input { brake: 1.0, abs: true, ..Default::default() },
                DT,
            );
            if t.speed.abs() < 0.05 {
                break;
            }
        }
        car.pos.x - start_x
    };

    let street = stop_distance(TireCompound::Street);
    let sport = stop_distance(TireCompound::Sport);
    let slick = stop_distance(TireCompound::Slick);
    assert!(sport < street, "sport {} m vs street {} m", sport, street);
    assert!(slick < sport, "slick {} m vs sport {} m", slick, sport);
}
