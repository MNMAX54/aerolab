//! Avancement et annulation partagés entre un calcul de fond et l'interface.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

#[derive(Default)]
struct Inner {
    fraction: AtomicU32,
    cancelled: AtomicBool,
    stage: Mutex<String>,
}

/// Poignée clonable : le calcul écrit, l'interface lit (et peut annuler).
#[derive(Clone, Default)]
pub struct Progress(Arc<Inner>);

impl Progress {
    pub fn new() -> Self {
        Self::default()
    }

    /// Avancement global entre 0 et 1.
    pub fn set(&self, fraction: f32) {
        self.0.fraction.store(fraction.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    }

    pub fn fraction(&self) -> f32 {
        f32::from_bits(self.0.fraction.load(Ordering::Relaxed))
    }

    /// Libellé court, en français, de l'étape en cours (affiché tel quel).
    pub fn stage(&self, label: impl Into<String>) {
        *self.0.stage.lock().unwrap() = label.into();
    }

    pub fn current_stage(&self) -> String {
        self.0.stage.lock().unwrap().clone()
    }

    pub fn cancel(&self) {
        self.0.cancelled.store(true, Ordering::Relaxed);
    }

    pub fn is_cancelled(&self) -> bool {
        self.0.cancelled.load(Ordering::Relaxed)
    }

    /// À appeler régulièrement dans les boucles longues.
    pub fn check(&self) -> anyhow::Result<()> {
        if self.is_cancelled() {
            anyhow::bail!("calcul annulé");
        }
        Ok(())
    }
}
