//! Accès au GPU, partagé entre le solveur et le rendu.

use crate::solver::Kernels;
use anyhow::Context;
use std::sync::{Arc, OnceLock};

/// Poignées wgpu (clones bon marché : ce sont des références comptées).
#[derive(Clone)]
pub struct Gpu {
    pub adapter: wgpu::Adapter,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    kernels: Arc<OnceLock<Kernels>>,
}

impl Gpu {
    /// Fonctions du GPU sans lesquelles le solveur ne peut pas tourner.
    const REQUIRED: wgpu::Features = wgpu::Features::IMMEDIATES;

    pub fn new(adapter: wgpu::Adapter, device: wgpu::Device, queue: wgpu::Queue) -> Self {
        Self { adapter, device, queue, kernels: Arc::default() }
    }

    /// Noyaux du solveur, compilés au premier besoin puis réutilisés.
    pub(crate) fn kernels(&self) -> &Kernels {
        self.kernels.get_or_init(|| Kernels::new(self))
    }

    /// Descripteur à utiliser pour créer le périphérique (également fourni à eframe) : limites maximales de la carte.
    pub fn device_descriptor(adapter: &wgpu::Adapter) -> wgpu::DeviceDescriptor<'static> {
        let wanted = Self::REQUIRED | wgpu::Features::TIMESTAMP_QUERY;
        wgpu::DeviceDescriptor {
            label: Some("aerolab"),
            required_features: adapter.features() & wanted,
            required_limits: adapter.limits(),
            ..Default::default()
        }
    }

    /// GPU sans fenêtre : ligne de commande, tests, images de rapport.
    pub fn headless() -> anyhow::Result<Self> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            ..Default::default()
        }))
        .context("aucun GPU compatible trouvé")?;
        let (device, queue) = pollster::block_on(adapter.request_device(&Self::device_descriptor(&adapter)))
            .context("impossible d'ouvrir le GPU")?;
        Ok(Self::new(adapter, device, queue))
    }

    pub fn name(&self) -> String {
        self.adapter.get_info().name
    }

    /// Bloque jusqu'à la fin de tout le travail GPU soumis.
    pub fn wait(&self) {
        let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
    }
}
