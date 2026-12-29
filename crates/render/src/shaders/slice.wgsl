// Coupe plane à travers la veine.

struct SliceParams {
    corner: vec4<f32>,
    // côtés du rectangle ; w de `first` : grandeur (0 vitesse, 1 pression, 2 vorticité) ; w de `second` : opacité
    first: vec4<f32>,
    second: vec4<f32>,
    // ligne de palette, 1 / vorticité du haut de l'échelle (m, vorticité rapportée à V)
    scale: vec4<f32>,
}
@group(2) @binding(0) var<uniform> slice: SliceParams;

struct Plane {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
}
@vertex fn vs_main(@builtin(vertex_index) i: u32) -> Plane {
    let c = quad_corner(i);
    let p = slice.corner.xyz + slice.first.xyz * f32(c & 1u) + slice.second.xyz * f32(c >> 1u);
    return Plane(frame.view_proj * vec4<f32>(p, 1.0), p);
}
@fragment fn fs_main(in: Plane) -> @location(0) vec4<f32> {
    // Un cheveu à l'intérieur : la face du domaine appartient encore à la grille.
    let p = clamp(in.world, vis.domain_min.xyz + 1e-3 * vis.levels[0].h, vis.domain_max.xyz - 1e-3 * vis.levels[0].h);
    let quantity = u32(slice.first.w);
    var t = 0.0;
    var alpha = slice.second.w;
    if (quantity == 0u) {
        t = (length(open_flow_at(p).xyz) - frame.flow_scale.x) * frame.flow_scale.y;
    } else if (quantity == 1u) {
        t = (open_flow_at(p).w - frame.flow_scale.z) * frame.flow_scale.w;
    } else {
        t = length(vorticity(velocity_gradient(p, flow_cell(p)))) * slice.scale.y;
        // Fluide irrotationnel : laissé presque transparent, seules les couches de mélange ressortent.
        alpha *= mix(0.05, 1.0, smoothstep(0.01, 0.20, t));
    }
    let known = is_finite(t);
    let color = select(NO_DATA, palette_color(u32(slice.scale.x), select(0.0, t, known)), known);
    alpha *= above_platform(in.world);
    return vec4<f32>(color * (0.86 * alpha), alpha);
}
