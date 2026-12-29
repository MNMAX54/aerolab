//! Combinaison linéaire des cas : l'interface change vitesse ou facteur de charge sans relancer le calcul.

use crate::{FemResult, Material};
use rayon::prelude::*;

const CHUNK: usize = 4096;

#[derive(Clone, Debug, Default)]
pub struct Combined {
    pub displacement: Vec<[f32; 3]>,
    /// Contrainte équivalente de von Mises par point, Pa
    pub von_mises: Vec<f32>,
    /// Maximum hors zones singulières, et son point
    pub max_von_mises: f32,
    pub max_von_mises_at: usize,
    /// Maximum brut, zones singulières comprises
    pub max_von_mises_raw: f32,
    pub max_displacement: f32,
    pub max_displacement_at: usize,
    /// Limite d'élasticité / maximum hors zones singulières ; infini sans contrainte
    pub safety_factor: f32,
}

/// `factors[i]` multiplie le cas `i` ; un facteur manquant vaut 0.
pub fn combine(result: &FemResult, factors: &[f64], material: &Material) -> Combined {
    let terms: Vec<_> = result.cases.iter().zip(factors).filter(|(_, f)| **f != 0.0).map(|(c, &f)| (c, f as f32)).collect();
    let points = result.cases.first().map_or(0, |c| c.displacement.len());
    let mut displacement = vec![[0.0; 3]; points];
    let mut von_mises = vec![0.0; points];
    let peaks: Vec<Peaks> = displacement
        .par_chunks_mut(CHUNK)
        .zip(von_mises.par_chunks_mut(CHUNK))
        .enumerate()
        .map(|(chunk, (displacement, von_mises))| {
            let first = chunk * CHUNK;
            let mut stress = [[0.0; 6]; CHUNK];
            for &(case, factor) in &terms {
                add_scaled(displacement, &case.displacement[first..], factor);
                add_scaled(&mut stress[..von_mises.len()], &case.stress[first..], factor);
            }
            let mut peaks = Peaks::default();
            for (i, (out, stress)) in von_mises.iter_mut().zip(&stress).enumerate() {
                *out = equivalent(stress);
                peaks.raw = peaks.raw.max(*out);
                if !result.singular[first + i] {
                    peaks.stress.raise(*out, first + i);
                }
                let [x, y, z] = displacement[i];
                peaks.displacement.raise((x * x + y * y + z * z).sqrt(), first + i);
            }
            peaks
        })
        .collect();
    let mut all = Peaks::default();
    for p in peaks {
        all.raw = all.raw.max(p.raw);
        all.stress.raise(p.stress.value, p.stress.at);
        all.displacement.raise(p.displacement.value, p.displacement.at);
    }
    Combined {
        displacement,
        von_mises,
        max_von_mises: all.stress.value,
        max_von_mises_at: all.stress.at,
        max_von_mises_raw: all.raw,
        max_displacement: all.displacement.value,
        max_displacement_at: all.displacement.at,
        safety_factor: if all.stress.value > 0.0 { material.yield_strength as f32 / all.stress.value } else { f32::INFINITY },
    }
}

#[derive(Clone, Copy, Default)]
struct Peak {
    value: f32,
    at: usize,
}

impl Peak {
    fn raise(&mut self, value: f32, at: usize) {
        if value > self.value {
            *self = Self { value, at };
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Peaks {
    raw: f32,
    stress: Peak,
    displacement: Peak,
}

fn add_scaled<const N: usize>(out: &mut [[f32; N]], values: &[[f32; N]], factor: f32) {
    out.as_flattened_mut().iter_mut().zip(values.as_flattened()).for_each(|(o, v)| *o += factor * v);
}

/// Contrainte équivalente de von Mises.
fn equivalent(&[xx, yy, zz, xy, yz, zx]: &[f32; 6]) -> f32 {
    let normal = (xx - yy).powi(2) + (yy - zz).powi(2) + (zz - xx).powi(2);
    (0.5 * normal + 3.0 * (xy * xy + yz * yz + zx * zx)).sqrt()
}
