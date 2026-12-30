use galawww::{
    BodyMaterial, CrankMaterial, EngineSpec, GearboxParams, HeadType, Input, Material, Vehicle,
    VehicleParams,
};

const DT: f64 = 1.0 / 60.0;

fn speed_after(params: VehicleParams, seconds: f64) -> f64 {
    let mut car = Vehicle::new(params, 0.0, 0.0, 0.0);
    let n = (seconds / DT).round() as usize;
    let mut t = car.telemetry();
    for _ in 0..n {
        t = car.step(&Input::driving(1.0, 0.0), DT);
    }
    assert!(t.speed.is_finite(), "non-finite speed: {}", t.speed);
    t.speed
}

#[test]
fn built_engines_have_plausible_curves() {
    for spec in [
        EngineSpec::inline(4, 2.0),
        EngineSpec::inline(6, 3.0).with_crank(CrankMaterial::ForgedSteel),
        EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel),
        EngineSpec::v(8, 6.2)
            .with_head(HeadType::Ohv)
            .with_crank(CrankMaterial::ForgedSteel),
        EngineSpec::v(12, 6.5).with_crank(CrankMaterial::ForgedSteel),
        EngineSpec::flat(6, 4.0).with_crank(CrankMaterial::ForgedSteel),
    ] {
        let b = spec.build();
        assert!(
            (6500.0..=9000.0).contains(&b.params.redline_rpm),
            "{:?} {:.1}L redline {}",
            spec.layout,
            spec.displacement_l,
            b.params.redline_rpm
        );
        assert!(b.peak_power_kw > 50.0);
        assert!(b.peak_power_rpm > b.peak_torque_rpm);
        assert!(b.peak_power_rpm <= b.params.redline_rpm);
        assert!(b.peak_torque_nm > 50.0);
        assert!(b.mass_kg > 100.0 && b.mass_kg < 600.0);
        assert!(b.params.idle_rpm < b.peak_torque_rpm);
        assert!(b.params.torque_curve.iter().all(|&(rpm, tq)| rpm > 0.0 && tq > 0.0));
        // The curve passes through the peak torque.
        let curve_peak = b.params.torque_curve.iter().map(|p| p.1).fold(0.0_f64, f64::max);
        assert!(
            (curve_peak - b.peak_torque_nm).abs() / b.peak_torque_nm < 0.01,
            "curve peak {} vs {}",
            curve_peak,
            b.peak_torque_nm
        );
        assert!((b.params.peak_torque_at_rpm(b.peak_torque_rpm) - b.peak_torque_nm).abs() < 1.0);
        // Reported peak power matches the torque curve at the reported speed.
        let tq = b.params.peak_torque_at_rpm(b.peak_power_rpm);
        let kw = tq * b.peak_power_rpm * std::f64::consts::TAU / 60.0 / 1000.0;
        assert!(
            (kw - b.peak_power_kw).abs() < 2.0,
            "peak power {} kW vs curve {} kW",
            b.peak_power_kw,
            kw
        );
    }
}

#[test]
fn materials_and_head_type_change_the_numbers() {
    let base = EngineSpec::inline(4, 2.0);

    // Crank material sets the piston speed limit.
    let cast = base.clone().build();
    let forged = base.clone().with_crank(CrankMaterial::ForgedSteel).build();
    let titanium = base.clone().with_crank(CrankMaterial::Titanium).build();
    assert!(
        forged.params.redline_rpm > cast.params.redline_rpm,
        "forged {} vs cast {}",
        forged.params.redline_rpm,
        cast.params.redline_rpm
    );
    assert!(titanium.params.redline_rpm >= forged.params.redline_rpm);
    assert!(titanium.params.inertia < cast.params.inertia);

    // Head type sets flow (torque), peak torque speed and valve float.
    let dohc = base.clone().with_head(HeadType::Dohc).build();
    let sohc = base.clone().with_head(HeadType::Sohc).build();
    let ohv = base
        .clone()
        .with_head(HeadType::Ohv)
        .with_crank(CrankMaterial::ForgedSteel)
        .build();
    assert!(dohc.peak_torque_nm > sohc.peak_torque_nm);
    assert!(sohc.peak_torque_nm > ohv.peak_torque_nm);
    assert!(dohc.peak_torque_rpm > ohv.peak_torque_rpm);
    // Pushrods float the valves early even with a forged crank.
    assert!(ohv.params.redline_rpm <= 6500.0);
    assert!(ohv.params.friction_torque < sohc.params.friction_torque);

    // Block and head density set the mass.
    let al = EngineSpec::inline(6, 3.0).build();
    let iron = EngineSpec::inline(6, 3.0)
        .with_block(Material::GreyCastIron)
        .with_head_material(Material::GreyCastIron)
        .build();
    let cgi = EngineSpec::inline(6, 3.0)
        .with_block(Material::CompactedGraphiteIron)
        .build();
    let mg = EngineSpec::inline(6, 3.0)
        .with_block(Material::Magnesium)
        .with_head_material(Material::Magnesium)
        .build();
    assert!(iron.mass_kg > al.mass_kg, "iron {} vs aluminum {}", iron.mass_kg, al.mass_kg);
    assert!(cgi.mass_kg > al.mass_kg);
    assert!(mg.mass_kg < al.mass_kg, "magnesium {} vs aluminum {}", mg.mass_kg, al.mass_kg);
}

#[test]
fn layout_sets_expected_character() {
    let i4 = EngineSpec::inline(4, 2.0).build();
    let f4 = EngineSpec::flat(4, 2.0).build();
    let i6 = EngineSpec::inline(6, 3.0).build();
    let v6 = EngineSpec::v(6, 3.0).build();
    let v8 = EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel).build();
    let f6 = EngineSpec::flat(6, 4.0).with_crank(CrankMaterial::ForgedSteel).build();

    // The flat layout uses a shorter stroke and revs higher than an inline-4.
    assert!(f4.params.redline_rpm > i4.params.redline_rpm);
    // A very large engine hits the piston speed cap and revs lower.
    let big = EngineSpec::v(8, 8.0).build();
    assert!(
        big.params.redline_rpm < 7000.0,
        "big V8 redline {}",
        big.params.redline_rpm
    );

    // Displacement gives torque, and power follows.
    assert!(i6.peak_torque_nm > i4.peak_torque_nm);
    assert!(v8.peak_power_kw > f6.peak_power_kw);
    assert!(f6.peak_power_kw > i4.peak_power_kw);

    // For the same size, flat and V engines are heavier than inline.
    assert!(f4.mass_kg > i4.mass_kg);
    assert!(v6.mass_kg > i6.mass_kg);

    // Crank inertia and friction grow with cylinder count and size.
    assert!(v8.params.inertia > i4.params.inertia);
    assert!(v8.params.friction_torque > i4.params.friction_torque);

    // Flat-6 has more low-rpm torque drop than the inline-4, as a fraction of peak.
    let low_i4 = i4.params.peak_torque_at_rpm(i4.params.redline_rpm * 0.2) / i4.peak_torque_nm;
    let low_f6 = f6.params.peak_torque_at_rpm(f6.params.redline_rpm * 0.2) / f6.peak_torque_nm;
    assert!(low_f6 < low_i4, "flat low-end {} vs inline {}", low_f6, low_i4);
}

#[test]
fn layout_changes_car_mass_and_cg() {
    let inline = EngineSpec::inline(4, 2.0).vehicle_params();
    let v = EngineSpec::v(8, 5.0).vehicle_params();
    let flat = EngineSpec::flat(6, 4.0).vehicle_params();

    // The reference inline-4 2.0 keeps the default car mass.
    assert!(
        (inline.chassis.mass - 1400.0).abs() < 0.01,
        "inline mass {}",
        inline.chassis.mass
    );
    assert!(
        v.chassis.mass > inline.chassis.mass,
        "V8 mass {} vs {}",
        v.chassis.mass,
        inline.chassis.mass
    );
    assert!(flat.chassis.mass > inline.chassis.mass);
    assert_eq!(inline.chassis.cg_drop, 0.0);
    assert!(v.chassis.cg_drop > 0.0, "V engine should lower CG");
    assert!(flat.chassis.cg_drop > v.chassis.cg_drop, "flat engine should lower CG most");
    assert!(flat.chassis.cg_drop < 0.03, "CG shift too large: {}", flat.chassis.cg_drop);

    // The flat engine car rests at a lower center of gravity.
    let z_inline = Vehicle::new(inline, 0.0, 0.0, 0.0).pos.z;
    let flat_car = Vehicle::new(flat, 0.0, 0.0, 0.0);
    assert!(flat_car.pos.z < z_inline - 0.005, "flat cg {} inline {}", flat_car.pos.z, z_inline);
    // It still settles at rest without drifting.
    let mut car = flat_car;
    for _ in 0..180 {
        car.step(&Input::default(), DT);
    }
    assert!(car.vel.length() < 0.05, "car drifts: {:?}", car.vel);
}

#[test]
fn body_material_changes_mass_and_gearing() {
    let engine = EngineSpec::v(8, 5.0).with_crank(CrankMaterial::ForgedSteel);
    let steel = engine.vehicle_params_with_body(BodyMaterial::Steel);
    let al = engine.vehicle_params_with_body(BodyMaterial::Aluminum);
    let fiber = engine.vehicle_params_with_body(BodyMaterial::Fiberglass);
    let carbon = engine.vehicle_params_with_body(BodyMaterial::CarbonFiber);

    assert!(
        al.chassis.mass < steel.chassis.mass - 100.0,
        "aluminum {} vs steel {}",
        al.chassis.mass,
        steel.chassis.mass
    );
    assert!(carbon.chassis.mass < fiber.chassis.mass && fiber.chassis.mass < al.chassis.mass);
    assert!(al.chassis.cg_drop > steel.chassis.cg_drop);
    assert!(carbon.chassis.cg_drop > al.chassis.cg_drop);

    // A lighter body raises the top speed target, so top gear gets taller.
    let top_total = |p: &VehicleParams| {
        p.gearbox.gear_ratios.last().unwrap() * p.gearbox.final_drive
    };
    assert!(
        top_total(&carbon) < top_total(&steel),
        "carbon {} vs steel {}",
        top_total(&carbon),
        top_total(&steel)
    );
}

#[test]
fn gearbox_matches_engine_character() {
    let g_i4 = EngineSpec::inline(4, 2.0).vehicle_params().gearbox;
    let g_v8 = EngineSpec::v(8, 5.0)
        .with_crank(CrankMaterial::ForgedSteel)
        .vehicle_params()
        .gearbox;
    let g_v12 = EngineSpec::v(12, 6.5)
        .with_crank(CrankMaterial::ForgedSteel)
        .vehicle_params()
        .gearbox;
    let g_f6 = EngineSpec::flat(6, 4.0)
        .with_crank(CrankMaterial::ForgedSteel)
        .vehicle_params()
        .gearbox;
    let g_i3 = EngineSpec::inline(3, 1.5).vehicle_params().gearbox;

    let all = [
        ("i4", &g_i4),
        ("v8", &g_v8),
        ("v12", &g_v12),
        ("f6", &g_f6),
        ("i3", &g_i3),
    ];
    for (name, g) in all {
        assert!(
            g.final_drive > 2.0 && g.final_drive < 7.0,
            "{} final drive {}",
            name,
            g.final_drive
        );
        assert!(
            g.gear_ratios.windows(2).all(|w| w[0] > w[1]),
            "{} ratios not decreasing: {:?}",
            name,
            g.gear_ratios
        );
        assert!(
            g.gear_ratios.iter().all(|r| *r > 0.4 && *r < 5.0),
            "{} odd ratio: {:?}",
            name,
            g.gear_ratios
        );
        assert!(g.clutch_capacity > 0.0 && g.upshift_rpm > g.downshift_rpm);
    }

    // High-revving engines get 7 close ratios; small engines get fewer gears.
    assert_eq!(g_v12.gear_ratios.len(), 7);
    assert_eq!(g_f6.gear_ratios.len(), 7);
    assert_eq!(g_v8.gear_ratios.len(), 6);
    assert_eq!(g_i3.gear_ratios.len(), 5);
    let spread = |g: &GearboxParams| g.gear_ratios[0] / g.gear_ratios.last().unwrap();
    assert!(spread(&g_v12) < spread(&g_i4));

    // The torque-rich V8 uses a taller first gear than the inline-4.
    let first_total = |g: &GearboxParams| g.gear_ratios[0] * g.final_drive;
    assert!(
        first_total(&g_v8) < first_total(&g_i4),
        "v8 first total {} vs i4 {}",
        first_total(&g_v8),
        first_total(&g_i4)
    );

    // Shift points follow the redline, and the clutch can hold peak torque.
    let v12 = EngineSpec::v(12, 6.5)
        .with_crank(CrankMaterial::ForgedSteel)
        .build();
    let redline = v12.params.redline_rpm;
    assert!((g_v12.upshift_rpm - redline * 0.91).abs() < 1e-6);
    assert!(g_v12.clutch_capacity > v12.peak_torque_nm);
}

#[test]
fn bigger_engine_makes_the_car_faster() {
    let slow = speed_after(EngineSpec::inline(4, 2.0).vehicle_params(), 8.0);
    let fast = speed_after(
        EngineSpec::v(8, 5.0)
            .with_crank(CrankMaterial::ForgedSteel)
            .vehicle_params(),
        8.0,
    );
    let flat = speed_after(
        EngineSpec::flat(6, 4.0)
            .with_crank(CrankMaterial::ForgedSteel)
            .vehicle_params(),
        8.0,
    );
    assert!(slow > 15.0, "inline-4 too slow: {} m/s", slow);
    assert!(fast > slow + 5.0, "V8 {} m/s vs inline-4 {} m/s", fast, slow);
    assert!(flat > slow, "flat-6 {} m/s vs inline-4 {} m/s", flat, slow);
}
