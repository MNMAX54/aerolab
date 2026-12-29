//! Matériaux isotropes élastiques linéaires.

#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Nom affiché, en français
    pub name: String,
    /// Module d'Young, Pa
    pub young: f64,
    pub poisson: f64,
    /// kg/m³
    pub density: f64,
    /// Limite d'élasticité (ou contrainte admissible pour un matériau fragile), Pa
    pub yield_strength: f64,
    /// Résistance à la rupture, Pa
    pub ultimate_strength: f64,
}

impl Material {
    /// Résistance entre les couches d'une pièce imprimée, rapportée à celle de la matière : 45 % pour un filament déposé, 90 % pour une
    /// poudre frittée ou une résine. 1 pour une matière qui n'est pas imprimée, ou inconnue.
    pub fn layer_strength(&self) -> f64 {
        let named = |list: &[&str]| list.iter().any(|n| self.name.contains(n));
        match () {
            () if named(&["PLA", "PETG", "ABS", "ASA"]) => 0.45,
            () if named(&["Nylon", "Résine"]) => 0.9,
            () => 1.0,
        }
    }
}

/// Bibliothèque de matériaux courants, valeurs typiques de fiches techniques.
///
/// Pour les matériaux anisotropes (impressions 3D, composites, bois), ce sont les valeurs dans la direction indiquée par le
/// nom : ils sont nettement plus faibles dans les autres (entre couches, hors du plan, en travers du fil).
pub fn material_library() -> Vec<Material> {
    // nom, module d'Young, Poisson, masse volumique, limite d'élasticité, résistance à la rupture
    [
        ("PLA (impression 3D, à plat)", 3.3e9, 0.35, 1240.0, 5e7, 5.7e7),
        ("LW-PLA (PLA expansé, valeurs indicatives)", 1e9, 0.33, 540.0, 1e7, 1.2e7),
        ("LW-ASA (ASA expansé, valeurs indicatives)", 6.5e8, 0.35, 600.0, 1e7, 1.2e7),
        ("PETG (impression 3D, à plat)", 2e9, 0.38, 1270.0, 4.5e7, 5e7),
        ("ABS (impression 3D, à plat)", 2.1e9, 0.37, 1050.0, 3.7e7, 4.2e7),
        ("Nylon PA12 (frittage SLS)", 1.7e9, 0.4, 950.0, 3.8e7, 4.8e7),
        ("Résine standard (SLA)", 2.6e9, 0.37, 1180.0, 4.5e7, 6e7),
        ("Aluminium 6061-T6", 6.89e10, 0.33, 2700.0, 2.76e8, 3.1e8),
        ("Aluminium 7075-T6", 7.17e10, 0.33, 2810.0, 5.03e8, 5.72e8),
        ("Acier S235", 2.1e11, 0.3, 7850.0, 2.35e8, 3.6e8),
        ("Acier inox 304", 1.93e11, 0.29, 8000.0, 2.15e8, 5.05e8),
        ("Titane Ti-6Al-4V (recuit)", 1.138e11, 0.342, 4430.0, 8.8e8, 9.5e8),
        ("Carbone/époxy quasi-isotrope (plan du stratifié)", 5e10, 0.31, 1580.0, 3.5e8, 5e8),
        ("Tube carbone pultrudé (sens des fibres)", 1.2e11, 0.3, 1550.0, 9e8, 1.2e9),
        ("Fibre de verre/époxy (tissu, plan du stratifié)", 2.2e10, 0.15, 1850.0, 2e8, 3.2e8),
        ("Balsa (sens du fil, réduit à isotrope)", 3.4e9, 0.3, 160.0, 1.4e7, 2e7),
        ("Contreplaqué bouleau (plan, réduit à isotrope)", 9e9, 0.3, 680.0, 4e7, 6e7),
        ("Mousse EPP 30 g/L", 1e7, 0.1, 30.0, 1.5e5, 4e5),
    ]
    .into_iter()
    .map(|(name, young, poisson, density, yield_strength, ultimate_strength)| Material {
        name: name.to_string(),
        young,
        poisson,
        density,
        yield_strength,
        ultimate_strength,
    })
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_printed_material_is_weaker_between_its_layers() {
        let of = |name: &str| material_library().into_iter().find(|m| m.name.starts_with(name)).unwrap().layer_strength();
        for filament in ["PLA", "LW-PLA", "LW-ASA", "PETG", "ABS"] {
            assert_eq!(of(filament), 0.45, "{filament}");
        }
        assert_eq!([of("Nylon"), of("Résine")], [0.9; 2]);
        for whole in ["Aluminium 6061", "Acier", "Tube carbone", "Carbone", "Fibre de verre", "Balsa", "Contreplaqué", "Mousse"]
        {
            assert_eq!(of(whole), 1.0, "{whole}");
        }
    }
}
