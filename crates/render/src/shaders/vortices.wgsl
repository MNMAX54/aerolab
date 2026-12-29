// Structures tourbillonnaires : isosurface du critère Q (Hunt, 1988) parcourue par lancer de rayons.

struct VortexParams {
    origin: vec4<f32>,
    // taille du volume, m ; w = maille, m
    size: vec4<f32>,
    // seuil sur Q (V/D)^-2, opacité, D (m)
    level: vec4<f32>,
}
@group(2) @binding(0) var<uniform> vortex: VortexParams;
