//! Échelles de couleur, partagées par les shaders et par la légende de l'interface.
//!
//! Chaque échelle est décrite par quelques points de passage (clarté, chroma, teinte OKLCh) interpolés dans l'espace
//! perceptuel OKLab. La clarté est monotone sur chaque branche : l'ordre reste lisible en niveaux de gris et pour un daltonien.

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Colormap {
    /// Divergente bleu-blanc-rouge (Cp : dépression en bleu, surpression en rouge)
    Pressure,
    /// Séquentielle perceptuelle (vitesse)
    Speed,
    /// Séquentielle pour les contraintes, du neutre au rouge chaud
    Stress,
    /// Rouge (< 1) / orange / vert pour le coefficient de sécurité ; seuils exacts avec la plage [`Colormap::SAFETY_RANGE`]
    Safety,
}

/// Point de passage : (position, clarté, chroma, teinte en degrés).
type Anchor = (f32, f32, f32, f32);

const PRESSURE: &[Anchor] = &[
    (0.0, 0.40, 0.150, 262.0),
    (0.25, 0.66, 0.120, 248.0),
    (0.5, 0.93, 0.0, 0.0),
    (0.75, 0.68, 0.140, 38.0),
    (1.0, 0.42, 0.160, 26.0),
];
const SPEED: &[Anchor] = &[
    (0.0, 0.38, 0.120, 275.0),
    (0.25, 0.52, 0.125, 250.0),
    (0.5, 0.67, 0.105, 218.0),
    (0.75, 0.82, 0.105, 165.0),
    (1.0, 0.95, 0.110, 110.0),
];
const STRESS: &[Anchor] = &[
    (0.0, 0.91, 0.004, 90.0),
    (0.25, 0.86, 0.080, 88.0),
    (0.5, 0.74, 0.140, 60.0),
    (0.75, 0.58, 0.185, 34.0),
    (1.0, 0.42, 0.165, 25.0),
];
const SAFETY: &[Anchor] = &[
    (0.0, 0.36, 0.135, 24.0),
    (1.0 / 3.0, 0.55, 0.190, 27.0),
    (0.45, 0.69, 0.165, 48.0),
    (0.62, 0.82, 0.125, 82.0),
    (0.8, 0.85, 0.100, 150.0),
    (1.0, 0.90, 0.060, 170.0),
];

impl Colormap {
    pub const ALL: [Colormap; 4] = [Colormap::Pressure, Colormap::Speed, Colormap::Stress, Colormap::Safety];
    /// Couleur d'un sommet sans valeur exploitable (NaN, champ absent).
    pub const NO_DATA: [u8; 3] = [118, 120, 124];
    /// Plage pour laquelle le rouge s'arrête exactement à un coefficient de sécurité de 1 (orange ensuite, vert dès 2,2).
    pub const SAFETY_RANGE: (f32, f32) = (0.0, 3.0);

    /// Couleur sRGB pour `t` dans 0..1.
    pub fn sample(self, t: f32) -> [u8; 3] {
        if t.is_nan() {
            return Self::NO_DATA;
        }
        linear_from_oklab(interpolate(self.anchors(), t.clamp(0.0, 1.0)))
            .map(|c| (srgb_from_linear(c.clamp(0.0, 1.0)) * 255.0).round() as u8)
    }

    /// Ligne de cette échelle dans la table des shaders.
    pub(crate) fn row(self) -> u32 {
        self as u32
    }

    /// Table RGBA sRGB des shaders : une ligne de `width` couleurs par échelle, extrémités comprises.
    pub(crate) fn table(width: u32) -> Vec<u8> {
        let row = |map: Colormap| (0..width).flat_map(move |i| opaque(map.sample(i as f32 / (width - 1) as f32)));
        Self::ALL.into_iter().flat_map(row).collect()
    }

    fn anchors(self) -> &'static [Anchor] {
        match self {
            Colormap::Pressure => PRESSURE,
            Colormap::Speed => SPEED,
            Colormap::Stress => STRESS,
            Colormap::Safety => SAFETY,
        }
    }
}

fn opaque([r, g, b]: [u8; 3]) -> [u8; 4] {
    [r, g, b, 255]
}

/// Interpolation cubique monotone (Fritsch-Carlson) dans OKLab : pas de rupture de pente, donc pas de liseré visible.
fn interpolate(anchors: &[Anchor], t: f32) -> [f32; 3] {
    let lab = |i: usize| {
        let (_, l, c, h) = anchors[i];
        [l, c * h.to_radians().cos(), c * h.to_radians().sin()]
    };
    let last = anchors.len() - 1;
    let i = anchors[1..last].iter().take_while(|a| a.0 < t).count();
    let step = |k: usize| anchors[k + 1].0 - anchors[k].0;
    let u = (t - anchors[i].0) / step(i);
    std::array::from_fn(|axis| {
        let slope = |k: usize| (lab(k + 1)[axis] - lab(k)[axis]) / step(k);
        let tangent = |k: usize| match k {
            0 => slope(0),
            k if k == last => slope(last - 1),
            k => {
                let (before, after) = (slope(k - 1), slope(k));
                let (w0, w1) = (2.0 * step(k) + step(k - 1), step(k) + 2.0 * step(k - 1));
                if before * after <= 0.0 { 0.0 } else { (w0 + w1) / (w0 / before + w1 / after) }
            }
        };
        let (u2, u3) = (u * u, u * u * u);
        (2.0 * u3 - 3.0 * u2 + 1.0) * lab(i)[axis]
            + (u3 - 2.0 * u2 + u) * step(i) * tangent(i)
            + (3.0 * u2 - 2.0 * u3) * lab(i + 1)[axis]
            + (u3 - u2) * step(i) * tangent(i + 1)
    })
}

/// OKLab (Björn Ottosson, 2020) vers sRGB linéaire.
fn linear_from_oklab([l, a, b]: [f32; 3]) -> [f32; 3] {
    let x = (l + 0.396_337_78 * a + 0.215_803_76 * b).powi(3);
    let y = (l - 0.105_561_346 * a - 0.063_854_17 * b).powi(3);
    let z = (l - 0.089_484_18 * a - 1.291_485_5 * b).powi(3);
    [
        4.076_741_7 * x - 3.307_711_6 * y + 0.230_969_94 * z,
        -1.268_438 * x + 2.609_757_4 * y - 0.341_319_38 * z,
        -0.004_196_086 * x - 0.703_418_6 * y + 1.707_614_7 * z,
    ]
}

fn srgb_from_linear(c: f32) -> f32 {
    if c <= 0.003_130_8 { 12.92 * c } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Matrices de Machado, Oliveira et Fernandes (2009), sévérité 1, sur sRGB linéaire.
    const PROTANOPIA: [[f32; 3]; 3] =
        [[0.152_286, 1.052_583, -0.204_868], [0.114_503, 0.786_281, 0.099_216], [-0.003_882, -0.048_116, 1.051_998]];
    const DEUTERANOPIA: [[f32; 3]; 3] =
        [[0.367_322, 0.860_646, -0.227_968], [0.280_085, 0.672_501, 0.047_413], [-0.011_82, 0.042_94, 0.968_881]];
    const NORMAL: [[f32; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    fn linear_from_srgb(c: f32) -> f32 {
        if c <= 0.040_45 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
    }

    fn oklab(rgb: [u8; 3], vision: [[f32; 3]; 3]) -> [f32; 3] {
        let linear = rgb.map(|c| linear_from_srgb(f32::from(c) / 255.0));
        let [r, g, b] = vision.map(|m| (m[0] * linear[0] + m[1] * linear[1] + m[2] * linear[2]).clamp(0.0, 1.0));
        let x = (0.412_221_46 * r + 0.536_332_55 * g + 0.051_445_995 * b).cbrt();
        let y = (0.211_903_5 * r + 0.680_699_5 * g + 0.107_396_96 * b).cbrt();
        let z = (0.088_302_46 * r + 0.281_718_85 * g + 0.629_978_7 * b).cbrt();
        [
            0.210_454_26 * x + 0.793_617_8 * y - 0.004_072_047 * z,
            1.977_998_5 * x - 2.428_592_2 * y + 0.450_593_7 * z,
            0.025_904_037 * x + 0.782_771_77 * y - 0.808_675_77 * z,
        ]
    }

    fn distance(a: [f32; 3], b: [f32; 3]) -> f32 {
        100.0 * a.iter().zip(b).map(|(x, y)| (x - y).powi(2)).sum::<f32>().sqrt()
    }

    #[test]
    fn lightness_is_monotone_along_every_branch() {
        let lightness = |map: Colormap, i: usize| oklab(map.sample(i as f32 / 64.0), NORMAL)[0];
        for i in 0..64 {
            assert!(lightness(Colormap::Speed, i + 1) > lightness(Colormap::Speed, i));
            assert!(lightness(Colormap::Safety, i + 1) > lightness(Colormap::Safety, i) - 1e-3);
            assert!(lightness(Colormap::Stress, i + 1) < lightness(Colormap::Stress, i) + 1e-3);
            let rising = lightness(Colormap::Pressure, i + 1) - lightness(Colormap::Pressure, i);
            assert!(if i < 32 { rising > -2e-3 } else { rising < 2e-3 });
        }
    }

    #[test]
    fn distinct_values_stay_distinct_for_colour_blind_readers() {
        for map in Colormap::ALL {
            for vision in [NORMAL, PROTANOPIA, DEUTERANOPIA] {
                let colors: Vec<_> = (0..=20).map(|i| oklab(map.sample(i as f32 / 20.0), vision)).collect();
                for i in 0..=20 {
                    for j in i + 5..=20 {
                        assert!(distance(colors[i], colors[j]) > 7.5, "{map:?} : {i} et {j} se confondent");
                    }
                }
            }
        }
    }

    #[test]
    fn pressure_is_neutral_at_the_middle() {
        let [r, g, b] = Colormap::Pressure.sample(0.5);
        assert!(r.abs_diff(g) <= 1 && g.abs_diff(b) <= 1 && r > 220);
        let ([r0, _, b0], [r1, _, b1]) = (Colormap::Pressure.sample(0.0), Colormap::Pressure.sample(1.0));
        assert!(b0 > 2 * r0 && r1 > 2 * b1, "bleu en dépression, rouge en surpression");
    }

    #[test]
    fn safety_turns_from_red_to_orange_at_one() {
        let at = |factor: f32| Colormap::Safety.sample(factor / Colormap::SAFETY_RANGE.1);
        let [r, g, b] = at(0.95);
        assert!(r > 180 && g < 70 && b < 70, "rouge sous 1 : {r} {g} {b}");
        let [r, g, _] = at(1.35);
        assert!(r > 220 && (90..170).contains(&g), "orange juste au-dessus : {r} {g}");
        let [r, g, _] = at(2.5);
        assert!(g > r, "vert au-delà de 2,2");
    }

    #[test]
    fn out_of_range_values_are_clamped() {
        for map in Colormap::ALL {
            assert_eq!(map.sample(-3.0), map.sample(0.0));
            assert_eq!(map.sample(f32::INFINITY), map.sample(1.0));
            assert_eq!(map.sample(f32::NAN), Colormap::NO_DATA);
        }
        assert_eq!(Colormap::table(256).len(), 256 * 4 * 4);
    }
}
