//! Efforts instantanés, moyennes, incertitude statistique et critère d'arrêt.

use crate::Quality;
use glam::DVec3;

/// Efforts exercés par le fluide sur l'objet (N et N·m, repère soufflerie, moment autour du point choisi).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Loads {
    pub force: DVec3,
    pub moment: DVec3,
    /// Part de `force` due au frottement ; le reste vient de la pression.
    pub friction: DVec3,
}

#[derive(Clone, Copy, Debug)]
pub struct ForceSample {
    /// Temps physique simulé, s
    pub time: f64,
    /// Distance parcourue par l'air depuis le départ, en longueurs d'objet
    pub t_star: f64,
    pub loads: Loads,
}

#[derive(Clone, Copy, Debug)]
pub struct MeanLoads {
    pub loads: Loads,
    /// Erreur statistique à 95 % sur la force moyenne (bruit de turbulence, pas l'erreur du modèle).
    pub force_ci95: DVec3,
    /// Durée de la fenêtre de moyenne, en longueurs d'objet
    pub window: f64,
}

/// Règle d'arrêt selon la finesse demandée (durées en longueurs d'objet).
#[derive(Clone, Copy, Debug)]
pub(crate) struct StopRule {
    pub settle: f64,
    pub min_window: f64,
    pub max_time: f64,
    /// Incertitude relative visée sur l'effort
    pub tolerance: f64,
}

impl StopRule {
    pub fn for_quality(q: Quality) -> Self {
        let (settle, min_window, tolerance) = match q {
            Quality::Preview => (3.0, 4.0, 0.03),
            Quality::Normal => (4.0, 6.0, 0.02),
            Quality::Fine => (4.0, 7.0, 0.015),
            Quality::VeryFine => (4.0, 8.0, 0.015),
        };
        Self { settle, min_window, max_time: 30.0, tolerance }
    }
}

/// Lots servant à estimer l'incertitude, et quantile de Student correspondant (97,5 %, 9 degrés de liberté).
const LOTS: usize = 10;
const STUDENT: f64 = 2.262;

fn mean(samples: &[ForceSample]) -> Loads {
    let mut m = Loads::default();
    for s in samples {
        m.force += s.loads.force;
        m.moment += s.loads.moment;
        m.friction += s.loads.friction;
    }
    let k = 1.0 / samples.len().max(1) as f64;
    Loads { force: m.force * k, moment: m.moment * k, friction: m.friction * k }
}

/// Moyenne par lots : la turbulence est corrélée dans le temps, diviser l'écart-type par √n serait bien trop optimiste.
pub(crate) fn summarize(samples: &[ForceSample]) -> Option<MeanLoads> {
    let size = samples.len() / LOTS;
    if size == 0 {
        return None;
    }
    let loads = mean(samples);
    let var: DVec3 = samples[samples.len() - size * LOTS..]
        .chunks_exact(size)
        .map(|lot| (mean(lot).force - loads.force).powf(2.0))
        .sum::<DVec3>()
        / (LOTS - 1) as f64;
    let window = samples[samples.len() - 1].t_star - samples[0].t_star;
    Some(MeanLoads { loads, force_ci95: var.powf(0.5) * (STUDENT / (LOTS as f64).sqrt()), window })
}

impl MeanLoads {
    /// Incertitude de la plus incertaine des composantes, rapportée à l'effort total.
    pub fn relative_error(&self) -> f64 {
        self.force_ci95.max_element() / self.loads.force.length().max(f64::MIN_POSITIVE)
    }
}

/// La force dérive-t-elle encore entre les deux moitiés de la fenêtre ? (sillage pas encore établi)
pub(crate) fn drifting(samples: &[ForceSample]) -> bool {
    let (a, b) = samples.split_at(samples.len() / 2);
    let (a, b) = (mean(a).force, mean(b).force);
    (a - b).length() > 0.06 * a.length().max(b.length())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn series(f: impl Fn(f64) -> f64) -> Vec<ForceSample> {
        let sample = |i: usize| {
            let t = i as f64 * 0.01;
            ForceSample { time: t, t_star: t, loads: Loads { force: DVec3::new(f(t), 0.0, 0.0), ..Default::default() } }
        };
        (0..2000).map(sample).collect()
    }

    #[test]
    fn confidence_interval_covers_the_true_mean() {
        // oscillation de période 1,7 autour de 5 : la moyenne vraie doit tomber dans l'intervalle, et il doit rester étroit
        let m = summarize(&series(|t| 5.0 + (t * std::f64::consts::TAU / 1.7).sin())).unwrap();
        assert!((m.loads.force.x - 5.0).abs() <= m.force_ci95.x.max(1e-3), "{m:?}");
        assert!(m.relative_error() < 0.03);
    }

    #[test]
    fn drift_is_detected() {
        assert!(drifting(&series(|t| 5.0 - 0.1 * t)));
        assert!(!drifting(&series(|t| 5.0 + (t * 4.0).sin())));
    }
}
