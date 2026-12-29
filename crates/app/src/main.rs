//! Sans argument (ou avec un fichier), ouvre la fenêtre ; `aerolab calc ...` calcule sans fenêtre.

use aerolab::app::App;
use aerolab::cli::{self, Command};
use std::process::ExitCode;
use std::sync::Arc;

fn main() -> ExitCode {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    match cli::parse(&args) {
        Ok(Command::Window(start)) => match window(start) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("AéroLab n'a pas pu ouvrir sa fenêtre : {e}");
                ExitCode::from(1)
            }
        },
        Ok(Command::Print(text)) => {
            println!("{text}");
            ExitCode::SUCCESS
        }
        Ok(Command::Assemble(out, parts)) => match aerolab::assembly::run(&out, &parts) {
            Ok(text) => {
                println!("{text}");
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("Erreur : {e:#}");
                ExitCode::from(1)
            }
        },
        Ok(Command::Piece(options)) => match aerolab::workshop::run(&options) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("Erreur : {e:#}");
                ExitCode::from(1)
            }
        },
        Ok(Command::Calc(options)) => match cli::run(&options) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("Erreur : {e:#}");
                ExitCode::from(1)
            }
        },
        Err(e) => {
            eprintln!("{e:#}\n\nAide : aerolab --help");
            ExitCode::from(2)
        }
    }
}

fn window(start: Option<Box<cli::Options>>) -> eframe::Result {
    let mut setup = egui_wgpu::WgpuSetupCreateNew::without_display_handle();
    setup.power_preference = wgpu::PowerPreference::HighPerformance;
    setup.device_descriptor = Arc::new(aero_cfd::Gpu::device_descriptor);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("AéroLab")
            .with_app_id("aerolab")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([1100.0, 700.0])
            .with_drag_and_drop(true),
        renderer: eframe::Renderer::Wgpu,
        wgpu_options: egui_wgpu::WgpuConfiguration { wgpu_setup: egui_wgpu::WgpuSetup::CreateNew(setup), ..Default::default() },
        centered: true,
        ..Default::default()
    };
    eframe::run_native("AéroLab", options, Box::new(move |cc| Ok(Box::new(App::new(cc, start)?))))
}
