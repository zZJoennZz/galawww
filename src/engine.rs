//! Engine layouts, materials and computed engine parameters.
//!
//! An [`EngineSpec`] describes an engine by layout (inline, V, flat), cylinder
//! count, displacement, cylinder head type and materials. No performance value
//! is fixed per layout: [`EngineSpec::build`] computes them from the inputs.
//!
//! Computation outline:
//! * Bore and stroke come from displacement, cylinder count and the layout
//!   bore/stroke ratio.
//! * Rev limit is the lower of:
//!   - the mean piston speed limit from the crank material and block strength,
//!   - the valve float speed from the head type and head material cooling.
//! * Peak torque = specific torque (head type, layout, head heat rejection) × liters.
//! * Peak torque speed follows gas speed: shorter stroke and a better-flowing
//!   head move the torque peak up.
//! * Peak power and its speed come from a scan of the torque curve.
//! * Mass comes from cylinder count, displacement, head type and the density of
//!   block, head and crank material.
//! * Friction and rotating inertia scale with valvetrain type and crank material.
//!
//! [`EngineSpec::vehicle_params`] and [`EngineSpec::vehicle_params_with_body`]
//! install the engine in the default car. Body material sets the body mass and
//! center-of-gravity change. Gearing, acceleration and top speed are computed
//! from the resulting car mass and aerodynamics.

use std::f64::consts::{PI, TAU};

use crate::drivetrain::{EngineParams, GearboxParams};
use crate::materials::{BodyMaterial, CrankMaterial, HeadType, Material};
use crate::tuning::{EngineTuning, TuningPart};
use crate::vehicle::VehicleParams;

/// Calibration for peak torque speed: peak torque rpm × stroke, rpm*m.
const TORQUE_PEAK_RPM_M: f64 = 370.0;
/// Calibration for first gear: first gear total ratio × sqrt(peak torque, Nm).
const LAUNCH_FACTOR: f64 = 220.0;
/// The engine that the default car's mass is based on: inline-4, 2.0 L.
const REFERENCE_CYLINDERS: u32 = 4;
const REFERENCE_DISPLACEMENT_L: f64 = 2.0;
/// Share of the non-engine car mass that is the body shell.
const BODY_MASS_SHARE: f64 = 0.35;

/// Cylinder arrangement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngineLayout {
    /// All cylinders in one row.
    Inline,
    /// Two rows set at an angle.
    V,
    /// Two rows set flat against each other (boxer).
    Flat,
}

impl EngineLayout {
    /// Bore / stroke ratio. Flat engines are oversquare for high rpm.
    fn bore_stroke_ratio(self) -> f64 {
        match self {
            EngineLayout::Inline => 1.0,
            EngineLayout::V => 1.0,
            EngineLayout::Flat => 1.15,
        }
    }

    /// Breathing factor: two banks flow a little better.
    fn breathing_factor(self) -> f64 {
        match self {
            EngineLayout::Inline => 1.0,
            EngineLayout::V => 1.01,
            EngineLayout::Flat => 1.03,
        }
    }

    /// How early the torque peak falls, relative to a single bank.
    fn peak_rpm_factor(self) -> f64 {
        match self {
            EngineLayout::Inline => 1.0,
            EngineLayout::V => 1.02,
            EngineLayout::Flat => 1.06,
        }
    }

    /// Torque at 12% of redline, as a fraction of peak torque.
    fn low_end_fraction(self) -> f64 {
        match self {
            EngineLayout::Inline => 0.72,
            EngineLayout::V => 0.76,
            EngineLayout::Flat => 0.62,
        }
    }

    /// Torque drop from peak to redline, as a fraction of peak torque.
    fn torque_falloff(self) -> f64 {
        match self {
            EngineLayout::Inline => 0.20,
            EngineLayout::V => 0.18,
            EngineLayout::Flat => 0.24,
        }
    }

    /// Layout friction: two banks have more bearings and heads.
    fn friction_scale(self) -> f64 {
        match self {
            EngineLayout::Inline => 1.0,
            EngineLayout::V => 1.05,
            EngineLayout::Flat => 1.10,
        }
    }

    /// Mass multiplier relative to an inline engine of the same size.
    fn mass_factor(self) -> f64 {
        match self {
            EngineLayout::Inline => 1.0,
            EngineLayout::V => 1.15,
            EngineLayout::Flat => 1.10,
        }
    }

    /// Engine center-of-gravity height relative to an inline engine, m
    /// (positive = lower).
    fn engine_cg_offset(self) -> f64 {
        match self {
            EngineLayout::Inline => 0.0,
            EngineLayout::V => 0.03,
            EngineLayout::Flat => 0.08,
        }
    }

    /// Idle speed reduction from the layout, rpm.
    fn idle_bonus(self) -> f64 {
        match self {
            EngineLayout::Inline => 0.0,
            EngineLayout::V => 20.0,
            EngineLayout::Flat => 30.0,
        }
    }
}

/// Description of an engine to build.
#[derive(Clone, Debug)]
pub struct EngineSpec {
    pub layout: EngineLayout,
    pub cylinders: u32,
    pub displacement_l: f64,
    /// Cylinder head and valvetrain type.
    pub head: HeadType,
    /// Block material.
    pub block: Material,
    /// Cylinder head material.
    pub head_material: Material,
    /// Crankshaft and rotating assembly material.
    pub crank: CrankMaterial,
    /// Changes from stacked tuning parts. Neutral by default.
    pub tuning: EngineTuning,
}

/// Built engine data: drivetrain parameters plus physical effects on the car.
#[derive(Clone, Debug)]
pub struct EngineBuild {
    /// Engine parameters for the drivetrain model.
    pub params: EngineParams,
    /// Mass of the complete engine, kg.
    pub mass_kg: f64,
    /// Peak brake torque, Nm.
    pub peak_torque_nm: f64,
    /// Engine speed at peak torque, rpm.
    pub peak_torque_rpm: f64,
    /// Peak power, kW.
    pub peak_power_kw: f64,
    /// Engine speed at peak power, rpm.
    pub peak_power_rpm: f64,
}

impl EngineSpec {
    /// Create a spec with common modern defaults: DOHC, aluminum block and
    /// head, cast iron crank. Panics if the cylinder count or displacement is
    /// not positive.
    pub fn new(layout: EngineLayout, cylinders: u32, displacement_l: f64) -> Self {
        assert!(cylinders >= 1, "engine needs at least one cylinder");
        assert!(
            displacement_l > 0.0 && displacement_l.is_finite(),
            "displacement must be positive"
        );
        Self {
            layout,
            cylinders,
            displacement_l,
            head: HeadType::Dohc,
            block: Material::Aluminum,
            head_material: Material::Aluminum,
            crank: CrankMaterial::CastIron,
            tuning: EngineTuning::default(),
        }
    }

    /// Inline engine, liters.
    pub fn inline(cylinders: u32, displacement_l: f64) -> Self {
        Self::new(EngineLayout::Inline, cylinders, displacement_l)
    }

    /// V engine, liters.
    pub fn v(cylinders: u32, displacement_l: f64) -> Self {
        Self::new(EngineLayout::V, cylinders, displacement_l)
    }

    /// Flat (boxer) engine, liters.
    pub fn flat(cylinders: u32, displacement_l: f64) -> Self {
        Self::new(EngineLayout::Flat, cylinders, displacement_l)
    }

    /// Set the cylinder head and valvetrain type.
    pub fn with_head(mut self, head: HeadType) -> Self {
        self.head = head;
        self
    }

    /// Set the block material.
    pub fn with_block(mut self, block: Material) -> Self {
        self.block = block;
        self
    }

    /// Set the cylinder head material.
    pub fn with_head_material(mut self, head_material: Material) -> Self {
        self.head_material = head_material;
        self
    }

    /// Set the crankshaft and rotating assembly material.
    pub fn with_crank(mut self, crank: CrankMaterial) -> Self {
        self.crank = crank;
        self
    }

    /// Replace the stacked tuning changes.
    pub fn with_tuning(mut self, tuning: EngineTuning) -> Self {
        self.tuning = tuning;
        self
    }

    /// Stack one tuning part on the engine.
    pub fn with_part(mut self, part: &TuningPart) -> Self {
        self.tuning.add_part(part);
        self
    }

    /// Build the engine parameters.
    pub fn build(&self) -> EngineBuild {
        let layout = self.layout;
        let n = self.cylinders as f64;
        let d = self.displacement_l;
        let tuning = &self.tuning;
        let torque_mult = tuning.torque_mult.max(0.0);
        let peak_rpm_mult = tuning.peak_rpm_mult.max(0.05);
        let redline_mult = tuning.redline_mult.max(0.1);
        let valve_float_mult = tuning.valve_float_mult.max(0.1);
        let piston_speed_mult = tuning.piston_speed_mult.max(0.1);
        let friction_mult = tuning.friction_mult.max(0.0);
        let inertia_mult = tuning.inertia_mult.max(1e-6);
        let idle_mult = tuning.idle_rpm_mult.max(0.1);

        // Bore and stroke from displacement, cylinder count and bore/stroke ratio.
        let vc = d * 0.001 / n;
        let ratio = layout.bore_stroke_ratio();
        let stroke = (4.0 * vc / (PI * ratio * ratio)).cbrt();

        // Rev limit: mean piston speed (crank and block) or valve float (head type
        // and head cooling), then the tuning rev limiter. Floor to 100 rpm so the
        // cap is never passed.
        let piston_speed =
            self.crank.max_piston_speed() * self.block.block_strength() * piston_speed_mult;
        let rpm_piston = piston_speed * 60.0 / (2.0 * stroke);
        let rpm_valves =
            self.head.valve_float_rpm() * self.head_material.head_thermal() * valve_float_mult;
        let redline = ((rpm_piston.min(rpm_valves) * redline_mult / 100.0).floor() * 100.0)
            .max(100.0);

        // Peak torque: head flow, layout breathing and head heat rejection.
        let specific_torque = self.head.specific_torque()
            * layout.breathing_factor()
            * self.head_material.head_thermal()
            * torque_mult;
        let peak_torque = specific_torque * d;

        // Peak torque speed: short stroke and a better-flowing head move it up.
        let peak_rpm_raw = TORQUE_PEAK_RPM_M
            * self.head.peak_rpm_factor()
            * layout.peak_rpm_factor()
            * peak_rpm_mult
            / stroke;
        let peak_rpm = (peak_rpm_raw
            .clamp(redline * 0.25, redline * 0.80)
            / 50.0)
            .round()
            * 50.0;
        let xp = peak_rpm / redline;
        let low_end = (layout.low_end_fraction() + self.head.low_end_adjust() + tuning.low_end_add)
            .clamp(0.4, 0.9);
        let falloff =
            (layout.torque_falloff() + self.head.falloff_adjust() + tuning.falloff_add)
                .clamp(0.05, 0.4);

        // Normalized torque: quadratic rise from low rpm to peak, then a gentle fall.
        let torque_at = |rpm: f64| -> f64 {
            let x = (rpm / redline).clamp(0.05, 1.0);
            let frac = if x <= xp {
                let t = (xp - x) / (xp - 0.12);
                1.0 - (1.0 - low_end) * t * t
            } else {
                let t = (x - xp) / (1.0 - xp);
                1.0 - falloff * t * t
            };
            peak_torque * frac
        };

        // Torque curve points: every 500 rpm plus the peak and the redline.
        let mut rpms: Vec<f64> = Vec::new();
        let mut rpm = 1000.0_f64.min(peak_rpm * 0.25);
        while rpm < redline {
            rpms.push(rpm);
            rpm += 500.0;
        }
        rpms.push(peak_rpm);
        rpms.push(redline);
        rpms.sort_by(|a, b| a.partial_cmp(b).unwrap());
        rpms.dedup_by(|a, b| (*a - *b).abs() < 0.5);
        let torque_curve: Vec<(f64, f64)> = rpms.into_iter().map(|r| (r, torque_at(r))).collect();

        // Peak power from the same curve.
        let mut peak_power_kw = 0.0_f64;
        let mut peak_power_rpm = redline;
        let mut rpm = 500.0;
        while rpm <= redline + 1e-6 {
            let kw = torque_at(rpm) * rpm * TAU / 60.0 / 1000.0;
            if kw > peak_power_kw {
                peak_power_kw = kw;
                peak_power_rpm = rpm;
            }
            rpm += 10.0;
        }
        peak_power_rpm = ((peak_power_rpm / 50.0).round() * 50.0).min(redline);
        // Report power at the rounded speed, so the two values always match.
        peak_power_kw = torque_at(peak_power_rpm) * peak_power_rpm * TAU / 60.0 / 1000.0;

        // Smoothness from more cylinders and layout lets idle speed drop.
        let idle_raw = (1000.0 - 20.0 * n - layout.idle_bonus()) * idle_mult;
        let idle_rpm = idle_raw.max(550.0).min(peak_rpm * 0.6);

        let friction_torque = ((4.0 + 3.0 * n + 2.0 * d)
            * layout.friction_scale()
            * self.head.friction_factor()
            * friction_mult)
            .max(0.0);
        let inertia = ((0.08 + 0.06 * d + 0.012 * n)
            * self.head.inertia_factor()
            * self.crank.inertia_factor()
            * inertia_mult)
            .max(1e-6);
        let mass_kg = engine_mass_kg(self);

        EngineBuild {
            params: EngineParams {
                idle_rpm,
                redline_rpm: redline,
                torque_curve,
                inertia,
                friction_torque,
                idle_gain: 0.35,
            },
            mass_kg,
            peak_torque_nm: peak_torque,
            peak_torque_rpm: peak_rpm,
            peak_power_kw,
            peak_power_rpm,
        }
    }

    /// Build a gearbox for this engine in the given car.
    ///
    /// * First gear is taller for a torque-rich engine: total ratio = 220 /
    ///   sqrt(peak torque in Nm). This lets it spin its wheels less at launch.
    /// * Top gear reaches the drag-limited top speed at the peak power speed.
    /// * Ratios are evenly spaced between first and top gear.
    /// * High-revving engines (redline 8000 rpm or more) get 7 close ratios.
    pub fn gearbox_for(&self, car: &VehicleParams) -> GearboxParams {
        let build = self.build();
        self.gearbox_with(&build, car)
    }

    fn gearbox_with(&self, build: &EngineBuild, car: &VehicleParams) -> GearboxParams {
        let redline = build.params.redline_rpm;
        let gears = if redline >= 8000.0 {
            7
        } else if self.cylinders <= 3 {
            5
        } else {
            6
        };
        let top_gear = if gears == 7 { 0.78 } else { 0.75 };

        let efficiency = car.gearbox.efficiency;
        let radius = car.driven_wheel_radius();

        // First gear: taller for a torque-rich engine so it spins less on launch.
        let first_total = LAUNCH_FACTOR / build.peak_torque_nm.sqrt();

        // Top gear: reach the drag-limited top speed at peak power speed.
        let v_max = top_speed_mps(build.peak_power_kw * 1000.0 * efficiency, car);
        let omega_peak_power = build.peak_power_rpm * TAU / 60.0;
        let top_total = radius * omega_peak_power / v_max;

        let final_drive = top_total / top_gear;
        let step = (first_total / top_total).powf(1.0 / (gears - 1) as f64);
        let mut gear_ratios = Vec::with_capacity(gears);
        let mut total = first_total;
        for _ in 0..gears {
            gear_ratios.push(total / final_drive);
            total /= step;
        }

        GearboxParams {
            reverse_ratio: -gear_ratios[0],
            gear_ratios,
            final_drive,
            efficiency,
            upshift_rpm: redline * 0.91,
            downshift_rpm: redline * 0.35,
            shift_time: car.gearbox.shift_time,
            clutch_capacity: (build.peak_torque_nm * 1.02).max(car.gearbox.clutch_capacity),
            launch_rpm: build.params.idle_rpm + 0.22 * (redline - build.params.idle_rpm),
            clutch_slip_scale: car.gearbox.clutch_slip_scale,
        }
    }

    /// Default car parameters with this engine installed and a steel body.
    pub fn vehicle_params(&self) -> VehicleParams {
        self.vehicle_params_with_body(BodyMaterial::Steel)
    }

    /// Default car parameters with this engine and the given body material.
    ///
    /// The engine mass replaces the reference inline-4 mass in the default car.
    /// The layout lowers the center of gravity in proportion to the engine mass
    /// share, and the body material adds its own change. The gearbox is built
    /// with [`EngineSpec::gearbox_for`] from the resulting car mass.
    pub fn vehicle_params_with_body(&self, body: BodyMaterial) -> VehicleParams {
        let build = self.build();
        let reference = EngineSpec::inline(REFERENCE_CYLINDERS, REFERENCE_DISPLACEMENT_L);
        let reference_mass = engine_mass_kg(&reference);
        let mut p = VehicleParams::default();
        let non_engine_mass = p.chassis.mass - reference_mass;
        p.chassis.mass = non_engine_mass * (1.0 - BODY_MASS_SHARE * (1.0 - body.mass_factor()))
            + build.mass_kg;
        p.chassis.cg_drop = build.mass_kg / p.chassis.mass * self.layout.engine_cg_offset()
            + body.cg_drop_m();
        p.gearbox = self.gearbox_with(&build, &p);
        p.engine = build.params;
        p
    }
}

/// Complete engine mass from layout, cylinder count, head type, materials and tuning, kg.
fn engine_mass_kg(spec: &EngineSpec) -> f64 {
    let n = spec.cylinders as f64;
    let d = spec.displacement_l;
    let metal = 0.45
        + 0.30 * spec.block.density_ratio()
        + 0.25 * spec.head_material.density_ratio();
    let base = 55.0 + spec.head.mass_per_cylinder() * n + 18.0 * d * metal;
    base * spec.layout.mass_factor()
        * spec.crank.mass_factor()
        * spec.tuning.mass_mult.max(1e-6)
}

/// Top speed from wheel power, drag and rolling resistance, m/s.
fn top_speed_mps(power_w: f64, car: &VehicleParams) -> f64 {
    let drag = 0.5 * car.chassis.air_density * car.chassis.drag_area;
    let rolling = car.rolling_resistance() * car.chassis.mass * car.chassis.gravity;
    let mut lo = 1.0;
    let mut hi = 200.0;
    for _ in 0..60 {
        let v = 0.5 * (lo + hi);
        if drag * v * v * v + rolling * v < power_w {
            lo = v;
        } else {
            hi = v;
        }
    }
    0.5 * (lo + hi)
}
