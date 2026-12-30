//! Materials and part types found on real production car engines and bodies.
//!
//! Block and head materials are the main metal families used in manufactured
//! car engines: grey cast iron, compacted graphite iron (CGI), aluminum alloy
//! and magnesium alloy. Crankshaft material is cast iron, forged steel or
//! titanium. Cylinder heads are pushrod (OHV), single overhead cam (SOHC) or
//! dual overhead cam (DOHC). Car bodies are steel, aluminum, fiberglass or
//! carbon fiber.

/// Material of an engine block or cylinder head.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Material {
    /// Grey cast iron. Common in older engines and diesel blocks. Heavy.
    GreyCastIron,
    /// Compacted graphite iron (CGI). Stronger than grey iron. Used in modern diesel blocks.
    CompactedGraphiteIron,
    /// Aluminum alloy (for example A319 or A356). Common in modern car engines. Light.
    Aluminum,
    /// Magnesium alloy. Rare and very light. Used in some air-cooled and racing engines.
    Magnesium,
}

impl Material {
    /// Density, g/cm^3.
    fn density_g_cm3(self) -> f64 {
        match self {
            Material::GreyCastIron => 7.15,
            Material::CompactedGraphiteIron => 7.10,
            Material::Aluminum => 2.70,
            Material::Magnesium => 1.81,
        }
    }

    /// Density relative to aluminum.
    pub(crate) fn density_ratio(self) -> f64 {
        self.density_g_cm3() / 2.70
    }

    /// How much mean piston speed the block can take, relative to grey iron.
    pub(crate) fn block_strength(self) -> f64 {
        match self {
            Material::GreyCastIron => 1.0,
            Material::CompactedGraphiteIron => 1.05,
            Material::Aluminum => 0.96,
            Material::Magnesium => 0.88,
        }
    }

    /// Heat rejection of a head, relative to aluminum (1.0 = best).
    /// It sets both the valve float speed and the charge cooling.
    pub(crate) fn head_thermal(self) -> f64 {
        match self {
            Material::GreyCastIron => 0.95,
            Material::CompactedGraphiteIron => 0.97,
            Material::Aluminum => 1.0,
            Material::Magnesium => 0.92,
        }
    }
}

/// Cylinder head and valvetrain type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeadType {
    /// Overhead valve (pushrod), 2 valves per cylinder. Low rev limit, simple, light.
    Ohv,
    /// Single overhead cam, 2 valves per cylinder.
    Sohc,
    /// Dual overhead cam, 4 valves per cylinder. High rev limit, best flow, heavier.
    Dohc,
}

impl HeadType {
    /// Peak torque per liter with an aluminum head, Nm/L.
    pub(crate) fn specific_torque(self) -> f64 {
        match self {
            HeadType::Ohv => 88.0,
            HeadType::Sohc => 95.0,
            HeadType::Dohc => 102.0,
        }
    }

    /// Valve float speed with an aluminum head, rpm.
    pub(crate) fn valve_float_rpm(self) -> f64 {
        match self {
            HeadType::Ohv => 6500.0,
            HeadType::Sohc => 8000.0,
            HeadType::Dohc => 9000.0,
        }
    }

    /// How well the head flows at low piston speed (moves the torque peak).
    pub(crate) fn peak_rpm_factor(self) -> f64 {
        match self {
            HeadType::Ohv => 0.90,
            HeadType::Sohc => 1.0,
            HeadType::Dohc => 1.10,
        }
    }

    /// Valvetrain friction relative to SOHC.
    pub(crate) fn friction_factor(self) -> f64 {
        match self {
            HeadType::Ohv => 0.92,
            HeadType::Sohc => 1.0,
            HeadType::Dohc => 1.08,
        }
    }

    /// Valvetrain rotating inertia relative to SOHC.
    pub(crate) fn inertia_factor(self) -> f64 {
        match self {
            HeadType::Ohv => 0.85,
            HeadType::Sohc => 1.0,
            HeadType::Dohc => 1.10,
        }
    }

    /// Head and valvetrain mass per cylinder, kg.
    pub(crate) fn mass_per_cylinder(self) -> f64 {
        match self {
            HeadType::Ohv => 12.0,
            HeadType::Sohc => 15.0,
            HeadType::Dohc => 18.0,
        }
    }

    /// Change to low-rpm torque fraction.
    pub(crate) fn low_end_adjust(self) -> f64 {
        match self {
            HeadType::Ohv => 0.04,
            HeadType::Sohc => 0.0,
            HeadType::Dohc => -0.02,
        }
    }

    /// Change to torque falloff from peak to redline.
    pub(crate) fn falloff_adjust(self) -> f64 {
        match self {
            HeadType::Ohv => -0.03,
            HeadType::Sohc => 0.0,
            HeadType::Dohc => 0.01,
        }
    }
}

/// Crankshaft and rotating assembly material.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrankMaterial {
    /// Cast iron. Standard production cranks. Lower piston speed limit.
    CastIron,
    /// Forged steel. Performance engines. Higher piston speed limit.
    ForgedSteel,
    /// Titanium. Rare, high-end engines. Very light, highest piston speed limit.
    Titanium,
}

impl CrankMaterial {
    /// Maximum mean piston speed, m/s.
    pub(crate) fn max_piston_speed(self) -> f64 {
        match self {
            CrankMaterial::CastIron => 20.0,
            CrankMaterial::ForgedSteel => 25.0,
            CrankMaterial::Titanium => 27.5,
        }
    }

    /// Rotating assembly mass relative to cast iron.
    pub(crate) fn mass_factor(self) -> f64 {
        match self {
            CrankMaterial::CastIron => 1.0,
            CrankMaterial::ForgedSteel => 0.98,
            CrankMaterial::Titanium => 0.82,
        }
    }

    /// Rotating inertia relative to cast iron.
    pub(crate) fn inertia_factor(self) -> f64 {
        match self {
            CrankMaterial::CastIron => 1.0,
            CrankMaterial::ForgedSteel => 0.95,
            CrankMaterial::Titanium => 0.65,
        }
    }
}

/// Car body material.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyMaterial {
    /// Steel body. The default car.
    Steel,
    /// Aluminum body. Lighter than steel.
    Aluminum,
    /// Glass-reinforced plastic (fiberglass) body. Used on small-volume sports cars.
    Fiberglass,
    /// Carbon fiber reinforced plastic body. Lightest, used on supercars.
    CarbonFiber,
}

impl BodyMaterial {
    /// Body shell mass relative to steel.
    pub(crate) fn mass_factor(self) -> f64 {
        match self {
            BodyMaterial::Steel => 1.0,
            BodyMaterial::Aluminum => 0.60,
            BodyMaterial::Fiberglass => 0.50,
            BodyMaterial::CarbonFiber => 0.35,
        }
    }

    /// How far the body material lowers the car center of gravity, m.
    pub(crate) fn cg_drop_m(self) -> f64 {
        match self {
            BodyMaterial::Steel => 0.0,
            BodyMaterial::Aluminum => 0.010,
            BodyMaterial::Fiberglass => 0.015,
            BodyMaterial::CarbonFiber => 0.025,
        }
    }
}
