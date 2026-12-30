use galawww::{
    CrankMaterial, EngineSpec, EngineTuning, Input, TuningPart, Vehicle,
};

const DT: f64 = 1.0 / 60.0;

fn v8() -> EngineSpec {
    EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel)
}

#[test]
fn neutral_tuning_keeps_the_stock_build() {
    let base = v8().build();
    let neutral_part = TuningPart::new("stock");
    assert!(neutral_part.effect.is_neutral());
    assert_eq!(neutral_part.effect, EngineTuning::default());

    let tuned = v8()
        .with_tuning(EngineTuning::default())
        .with_part(&neutral_part)
        .build();
    assert_eq!(tuned.peak_torque_nm, base.peak_torque_nm);
    assert_eq!(tuned.peak_power_kw, base.peak_power_kw);
    assert_eq!(tuned.peak_torque_rpm, base.peak_torque_rpm);
    assert_eq!(tuned.peak_power_rpm, base.peak_power_rpm);
    assert_eq!(tuned.mass_kg, base.mass_kg);
    assert_eq!(tuned.params.redline_rpm, base.params.redline_rpm);
    assert_eq!(tuned.params.friction_torque, base.params.friction_torque);
    assert_eq!(tuned.params.inertia, base.params.inertia);
    assert_eq!(tuned.params.torque_curve, base.params.torque_curve);
}

#[test]
fn flow_part_raises_torque_and_power() {
    let base = v8().build();
    let cam = TuningPart {
        name: "Sport cams and intake".into(),
        effect: EngineTuning {
            torque_mult: 1.10,
            peak_rpm_mult: 1.05,
            low_end_add: -0.04,
            ..Default::default()
        },
    };
    assert!(!cam.effect.is_neutral());
    let tuned = v8().with_part(&cam).build();
    let ratio = tuned.peak_torque_nm / base.peak_torque_nm;
    assert!((ratio - 1.10).abs() < 1e-9, "torque ratio {}", ratio);
    assert!(tuned.peak_power_kw > base.peak_power_kw);
    assert!(tuned.peak_torque_rpm >= base.peak_torque_rpm);
    // The cam loses low-end torque share: low-rpm torque relative to peak drops.
    let low_base = base.params.peak_torque_at_rpm(1500.0) / base.peak_torque_nm;
    let low_tuned = tuned.params.peak_torque_at_rpm(1500.0) / tuned.peak_torque_nm;
    assert!(low_tuned < low_base, "low end {} vs base {}", low_tuned, low_base);
}

#[test]
fn rev_parts_raise_the_redline() {
    let base = v8().build();
    let valve_springs = TuningPart {
        name: "Valve springs".into(),
        effect: EngineTuning { valve_float_mult: 1.2, ..Default::default() },
    };
    let rods = TuningPart {
        name: "Forged rods".into(),
        effect: EngineTuning { piston_speed_mult: 1.12, ..Default::default() },
    };
    let ecu = TuningPart {
        name: "ECU rev limit".into(),
        effect: EngineTuning { redline_mult: 1.02, ..Default::default() },
    };
    let tuned = v8()
        .with_part(&valve_springs)
        .with_part(&rods)
        .with_part(&ecu)
        .build();
    assert!(
        tuned.params.redline_rpm > base.params.redline_rpm + 500.0,
        "redline {} vs base {}",
        tuned.params.redline_rpm,
        base.params.redline_rpm
    );
}

#[test]
fn light_parts_lower_mass_inertia_and_friction() {
    let base_spec = v8();
    let base = base_spec.build();
    let light = TuningPart {
        name: "Light rotating assembly".into(),
        effect: EngineTuning {
            mass_mult: 0.8,
            inertia_mult: 0.6,
            friction_mult: 0.7,
            idle_rpm_mult: 1.2,
            ..Default::default()
        },
    };
    let spec = base_spec.clone().with_part(&light);
    let tuned = spec.build();
    assert!((tuned.mass_kg / base.mass_kg - 0.8).abs() < 1e-9);
    assert!((tuned.params.inertia / base.params.inertia - 0.6).abs() < 1e-9);
    assert!((tuned.params.friction_torque / base.params.friction_torque - 0.7).abs() < 1e-9);
    assert!(tuned.params.idle_rpm > base.params.idle_rpm);

    // The lighter engine makes the car lighter too.
    let stock_car = base_spec.vehicle_params();
    let tuned_car = spec.vehicle_params();
    assert!(tuned_car.chassis.mass < stock_car.chassis.mass - 50.0);
}

#[test]
fn parts_stack_and_improve_acceleration() {
    let a = TuningPart {
        name: "A".into(),
        effect: EngineTuning { torque_mult: 1.10, ..Default::default() },
    };
    let b = TuningPart {
        name: "B".into(),
        effect: EngineTuning { torque_mult: 1.05, ..Default::default() },
    };
    let base = v8();
    let stacked = base.clone().with_part(&a).with_part(&b).build();
    let ratio = stacked.peak_torque_nm / base.build().peak_torque_nm;
    assert!((ratio - 1.10 * 1.05).abs() < 1e-9, "stack ratio {}", ratio);

    // Also works by building the tuning block first.
    let tuning = EngineTuning::default().with_part(&a).with_part(&b);
    let from_tuning = base.clone().with_tuning(tuning).build();
    assert_eq!(from_tuning.peak_torque_nm, stacked.peak_torque_nm);

    let speed_after = |spec: EngineSpec| -> f64 {
        let mut car = Vehicle::new(spec.vehicle_params(), 0.0, 0.0, 0.0);
        for _ in 0..(20.0 / DT) as usize {
            car.step(&Input::driving(1.0, 0.0), DT);
        }
        car.telemetry().speed
    };
    let stock = speed_after(base);
    let fast = speed_after(v8().with_part(&a).with_part(&b));
    assert!(fast > stock + 1.0, "tuned {} m/s vs stock {} m/s", fast, stock);
}
