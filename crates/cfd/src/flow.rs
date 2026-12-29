//! Fluide, conditions d'écoulement, grandeurs de référence et coefficients.

use crate::Loads;
use glam::DVec3;

#[derive(Clone, Debug, PartialEq)]
pub struct Fluid {
    pub name: String,
    /// kg/m³
    pub density: f64,
    /// Viscosité dynamique, Pa·s
    pub viscosity: f64,
    /// m/s
    pub sound_speed: f64,
    /// K
    pub temperature: f64,
    /// Pa
    pub pressure: f64,
}

impl Fluid {
    /// Atmosphère standard (ISA, altitude géopotentielle) entre 0 et 20 km ; `delta_t` = écart de température en K.
    pub fn air_at(altitude: f64, delta_t: f64) -> Self {
        const G: f64 = 9.80665;
        const R: f64 = 287.052_87;
        let h = altitude.clamp(-1000.0, 20_000.0);
        let (t_std, p) = if h <= 11_000.0 {
            let t = 288.15 - 0.0065 * h;
            (t, 101_325.0 * (t / 288.15).powf(G / (R * 0.0065)))
        } else {
            let p11 = 101_325.0 * (216.65_f64 / 288.15).powf(G / (R * 0.0065));
            (216.65, p11 * (-G * (h - 11_000.0) / (R * 216.65)).exp())
        };
        let t = (t_std + delta_t).max(150.0);
        Self {
            name: if altitude.abs() < 1.0 { "Air au niveau de la mer".into() } else { format!("Air à {altitude:.0} m") },
            density: p / (R * t),
            viscosity: 1.716e-5 * (t / 273.15).powf(1.5) * (273.15 + 110.4) / (t + 110.4),
            sound_speed: (1.4 * R * t).sqrt(),
            temperature: t,
            pressure: p,
        }
    }

    pub fn water() -> Self {
        Self {
            name: "Eau douce à 20 °C".into(),
            density: 998.2,
            viscosity: 1.002e-3,
            sound_speed: 1482.0,
            temperature: 293.15,
            pressure: 101_325.0,
        }
    }

    /// Viscosité cinématique, m²/s
    pub fn kinematic_viscosity(&self) -> f64 {
        self.viscosity / self.density
    }
}

/// Plancher de la soufflerie (plan z = 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ground {
    /// Vol libre : pas de sol.
    None,
    /// Sol immobile par rapport à l'objet (soufflerie classique, bâtiment).
    Fixed,
    /// Tapis roulant à la vitesse du vent (véhicule sur route).
    Moving,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FlowConditions {
    /// Vitesse du vent, m/s
    pub speed: f64,
    pub fluid: Fluid,
}

impl FlowConditions {
    /// q = ½ρV², Pa
    pub fn dynamic_pressure(&self) -> f64 {
        0.5 * self.fluid.density * self.speed * self.speed
    }
    pub fn reynolds(&self, length: f64) -> f64 {
        self.speed * length / self.fluid.kinematic_viscosity()
    }
    pub fn mach(&self) -> f64 {
        self.speed / self.fluid.sound_speed
    }
}

/// Grandeurs qui rendent les coefficients sans dimension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reference {
    /// m²
    pub area: f64,
    /// m
    pub length: f64,
}

/// Coefficients dans les axes de la soufflerie.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coefficients {
    /// Traînée (selon +X)
    pub cx: f64,
    /// Force latérale (selon +Y)
    pub cy: f64,
    /// Portance (selon +Z)
    pub cz: f64,
    /// Moments autour de X (roulis), Y (tangage, positif à cabrer) et Z (lacet)
    pub cl: f64,
    pub cm: f64,
    pub cn: f64,
}

impl Coefficients {
    pub fn new(loads: &Loads, flow: &FlowConditions, reference: &Reference) -> Self {
        let qs = (flow.dynamic_pressure() * reference.area).max(f64::MIN_POSITIVE);
        let f: DVec3 = loads.force / qs;
        let m = loads.moment / (qs * reference.length);
        Self { cx: f.x, cy: f.y, cz: f.z, cl: m.x, cm: m.y, cn: m.z }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isa_matches_published_table() {
        let sea = Fluid::air_at(0.0, 0.0);
        assert!((sea.density - 1.225).abs() < 1e-3 && (sea.sound_speed - 340.29).abs() < 0.05);
        assert!((sea.viscosity - 1.789e-5).abs() < 2e-8);
        let h11 = Fluid::air_at(11_000.0, 0.0);
        assert!((h11.density - 0.3639).abs() < 5e-4 && (h11.pressure - 22_632.0).abs() < 20.0);
        // valeur de la table pour une altitude géopotentielle de 15 km (0,1948 correspond à l'altitude géométrique)
        let h15 = Fluid::air_at(15_000.0, 0.0);
        assert!((h15.density - 0.193_67).abs() < 1e-4);
    }
}
