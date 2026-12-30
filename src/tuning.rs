//! Tuning parts for engines.
//!
//! A [`TuningPart`] holds a name and an [`EngineTuning`] block of changes.
//! Game code can define parts as data and stack them on an
//! [`EngineSpec`](crate::engine::EngineSpec) with `with_part`, or build one
//! [`EngineTuning`] from several parts and set it with `with_tuning`.
//!
//! All values are neutral by default: multipliers are 1 and additions are 0.
//! A car with no tuning parts therefore builds exactly like a stock car.

/// Changes that tuning parts make to an engine build.
///
/// Multiplier fields scale the base value. Addition fields add to the base
/// fraction. Clamps in the engine build still apply.
#[derive(Clone, Debug)]
pub struct EngineTuning {
    /// Multiplier on head flow and peak torque (cams, porting, intake, exhaust, boost).
    pub torque_mult: f64,
    /// Multiplier on peak torque speed (cam timing, intake length).
    pub peak_rpm_mult: f64,
    /// Multiplier on the final rev limit (ECU limiter).
    pub redline_mult: f64,
    /// Multiplier on valve float speed (valve springs, retainers).
    pub valve_float_mult: f64,
    /// Multiplier on max mean piston speed (rods, pistons, crank strength).
    pub piston_speed_mult: f64,
    /// Add to low-rpm torque fraction. Negative loses low-end torque.
    pub low_end_add: f64,
    /// Add to top-end torque falloff. Positive gives a sharper top-end drop.
    pub falloff_add: f64,
    /// Multiplier on engine friction torque (lightweight internals, low-friction parts).
    pub friction_mult: f64,
    /// Multiplier on rotating inertia (lightweight flywheel, crank, pistons).
    pub inertia_mult: f64,
    /// Multiplier on engine mass.
    pub mass_mult: f64,
    /// Multiplier on idle speed (race cams and light flywheels idle higher).
    pub idle_rpm_mult: f64,
}

impl Default for EngineTuning {
    fn default() -> Self {
        Self {
            torque_mult: 1.0,
            peak_rpm_mult: 1.0,
            redline_mult: 1.0,
            valve_float_mult: 1.0,
            piston_speed_mult: 1.0,
            low_end_add: 0.0,
            falloff_add: 0.0,
            friction_mult: 1.0,
            inertia_mult: 1.0,
            mass_mult: 1.0,
            idle_rpm_mult: 1.0,
        }
    }
}

impl EngineTuning {
    /// True when the block changes nothing.
    pub fn is_neutral(&self) -> bool {
        *self == Self::default()
    }

    /// Stack one tuning part on top of the current changes.
    pub fn add_part(&mut self, part: &TuningPart) {
        let e = &part.effect;
        self.torque_mult *= e.torque_mult;
        self.peak_rpm_mult *= e.peak_rpm_mult;
        self.redline_mult *= e.redline_mult;
        self.valve_float_mult *= e.valve_float_mult;
        self.piston_speed_mult *= e.piston_speed_mult;
        self.low_end_add += e.low_end_add;
        self.falloff_add += e.falloff_add;
        self.friction_mult *= e.friction_mult;
        self.inertia_mult *= e.inertia_mult;
        self.mass_mult *= e.mass_mult;
        self.idle_rpm_mult *= e.idle_rpm_mult;
    }

    /// Return a copy with one part stacked on top.
    pub fn with_part(mut self, part: &TuningPart) -> Self {
        self.add_part(part);
        self
    }
}

impl PartialEq for EngineTuning {
    fn eq(&self, other: &Self) -> bool {
        self.torque_mult == other.torque_mult
            && self.peak_rpm_mult == other.peak_rpm_mult
            && self.redline_mult == other.redline_mult
            && self.valve_float_mult == other.valve_float_mult
            && self.piston_speed_mult == other.piston_speed_mult
            && self.low_end_add == other.low_end_add
            && self.falloff_add == other.falloff_add
            && self.friction_mult == other.friction_mult
            && self.inertia_mult == other.inertia_mult
            && self.mass_mult == other.mass_mult
            && self.idle_rpm_mult == other.idle_rpm_mult
    }
}

/// One tuning part: a name for the game UI and the changes it makes.
#[derive(Clone, Debug, Default)]
pub struct TuningPart {
    /// Part name for display in the game.
    pub name: String,
    /// Changes this part makes to the engine.
    pub effect: EngineTuning,
}

impl TuningPart {
    /// Create a neutral part with the given name.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            effect: EngineTuning::default(),
        }
    }
}
