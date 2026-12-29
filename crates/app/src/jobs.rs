//! Calculs en arrière-plan : un fil par tâche, avancement, annulation, et jamais de panique qui remonte à l'interface.

use aero_geom::Progress;
use anyhow::{Result, anyhow};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::time::Instant;

pub struct Job<T> {
    rx: Receiver<Result<T>>,
    pub progress: Progress,
    pub started: Instant,
}

impl<T: Send + 'static> Job<T> {
    /// Lance `work` ; `wake` est appelé à la fin (réveil de l'interface).
    pub fn spawn(wake: impl Fn() + Send + 'static, work: impl FnOnce(&Progress) -> Result<T> + Send + 'static) -> Self {
        let (tx, rx) = channel();
        let progress = Progress::new();
        let shared = progress.clone();
        std::thread::spawn(move || {
            let out = catch_unwind(AssertUnwindSafe(|| work(&shared)))
                .unwrap_or_else(|_| Err(anyhow!("Le calcul s'est arrêté sur une erreur interne. Essaie un autre réglage.")));
            let _ = tx.send(out);
            wake();
        });
        Self { rx, progress, started: Instant::now() }
    }

    /// Résultat s'il est prêt (une seule fois).
    pub fn poll(&self) -> Option<Result<T>> {
        match self.rx.try_recv() {
            Ok(r) => Some(r),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(Err(anyhow!("Le calcul s'est interrompu."))),
        }
    }
}

impl<T> Drop for Job<T> {
    fn drop(&mut self) {
        self.progress.cancel();
    }
}

/// Récupère le résultat d'une tâche facultative et la retire quand elle est finie.
pub fn take_finished<T: Send + 'static>(slot: &mut Option<Job<T>>) -> Option<Result<T>> {
    let done = slot.as_ref()?.poll()?;
    *slot = None;
    Some(done)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_panicking_job_becomes_an_error() {
        let mut slot = Some(Job::<u32>::spawn(|| {}, |_| panic!("test")));
        let result = loop {
            if let Some(r) = take_finished(&mut slot) {
                break r;
            }
            std::thread::yield_now();
        };
        assert!(result.is_err() && slot.is_none());
    }

    #[test]
    fn dropping_a_job_cancels_it() {
        let job = Job::<()>::spawn(
            || {},
            |p| loop {
                p.check()?
            },
        );
        let progress = job.progress.clone();
        drop(job);
        assert!(progress.is_cancelled());
    }
}
