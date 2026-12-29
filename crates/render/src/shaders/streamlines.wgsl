// Lignes de courant instantanées, tracées en Runge-Kutta 4 avec un pas de longueur constante, dessinées comme des tubes.

struct LineParams {
    // pas (m), rayon des tubes (m), rayon minimal (px)
    step: f32,
    radius: f32,
    min_pixels: f32,
    lines: u32,
    points: u32,
}
@group(2) @binding(0) var<uniform> params: LineParams;
@group(2) @binding(1) var<storage, read> seeds: array<vec4<f32>>;
