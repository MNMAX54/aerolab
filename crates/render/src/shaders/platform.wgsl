// Plateau tournant gradué et quadrillage métrique, dans le plan z = 0.

struct Floor {
    @builtin(position) clip: vec4<f32>,
    @location(0) p: vec2<f32>,
}
@vertex fn vs_main(@builtin(vertex_index) i: u32) -> Floor {
    let c = quad_corner(i);
    let p = (vec2<f32>(f32(c & 1u), f32(c >> 1u)) * 2.0 - 1.0) * (5.5 * frame.platform.x);
    return Floor(frame.view_proj * vec4<f32>(p, 0.0, 1.0), p);
}

// Trait de `width` px à la distance `d` (m) quand un pixel couvre `footprint` m.
fn rule(d: f32, footprint: f32, width: f32) -> f32 {
    return clamp(0.5 * width + 0.5 - abs(d) / max(footprint, 1e-12), 0.0, 1.0) * min(1.0, width);
}
fn grid(p: vec2<f32>, footprint: vec2<f32>, spacing: f32, width: f32) -> f32 {
    let d = (abs(fract(p / spacing - 0.5) - 0.5)) * spacing;
    // Effacé avant que les traits se touchent, sinon moirage à l'horizon.
    let visible = smoothstep(vec2<f32>(6.0), vec2<f32>(22.0), spacing / footprint);
    return max(rule(d.x, footprint.x, width) * visible.x, rule(d.y, footprint.y, width) * visible.y);
}

// Pénombre qui s'élargit avec la hauteur de ce qui fait l'ombre.
fn floor_visibility(p: vec3<f32>) -> f32 {
    var q = (frame.shadow * vec4<f32>(p, 1.0)).xyz;
    // Sol plus loin que la carte : elle ne contient que l'objet, la comparaison reste valable à sa limite.
    q.z = min(q.z, 0.9999);
    if (any(q.xy <= vec2<f32>(0.0)) || any(q.xy >= vec2<f32>(1.0))) { return 1.0; }
    let size = f32(textureDimensions(shadow_map).x);
    let reach = 26.0 / size;
    var gap = 0.0;
    var found = 0.0;
    for (var i = 0; i < 12; i++) {
        let z = textureLoad(shadow_map, vec2<i32>(clamp(q.xy + DISK[i] * reach, vec2<f32>(0.0), vec2<f32>(0.9999)) * size), 0);
        if (z < q.z) { gap += q.z - z; found += 1.0; }
    }
    if (found == 0.0) { return 1.0; }
    let radius = clamp(0.055 * gap / found, 1.6 / size, reach);
    var lit = 0.0;
    for (var i = 0; i < 28; i++) {
        let r = sqrt((f32(i) + 0.5) / 28.0) * radius;
        let a = 2.39996323 * f32(i);
        lit += textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + r * vec2<f32>(cos(a), sin(a)), q.z - 2e-4);
    }
    return lit / 28.0;
}

@fragment fn fs_main(in: Floor) -> @location(0) vec4<f32> {
    let p = in.p;
    let dx = dpdx(p);
    let dy = dpdy(p);
    let footprint = max(length(vec2<f32>(dx.x, dy.x)), 1e-12);
    let footprint_y = max(length(vec2<f32>(dx.y, dy.y)), 1e-12);
    let cell = vec2<f32>(footprint, footprint_y);
    let r = length(p);
    let radius = frame.platform.x;
    let radial = p / max(r, 1e-9);
    let tangent = vec2<f32>(-radial.y, radial.x);
    let across = max(length(vec2<f32>(dot(dx, radial), dot(dy, radial))), 1e-12);
    let along = max(length(vec2<f32>(dot(dx, tangent), dot(dy, tangent))), 1e-12);
    let on_table = clamp(0.5 + (radius - r) / across, 0.0, 1.0);

    // Quadrillage : la décade juste sous le rayon du plateau, sa subdivision, puis une plus fine quand on s'approche.
    let major = pow(10.0, floor(log(radius * 0.7) / log(10.0)));
    var lines = 0.50 * grid(p, cell, major, 1.0);
    lines = max(lines, 0.20 * grid(p, cell, 0.1 * major, 1.0));
    lines = max(lines, 0.12 * grid(p, cell, 0.01 * major, 1.0));

    // Graduations : 1, 5, 10 et 30 degrés, depuis le bord vers le centre.
    let degrees = atan2(p.y, p.x) * (180.0 / PI);
    let depth = (radius * 0.988 - r) / radius;
    var ticks = 0.0;
    let marks = array<vec3<f32>, 4>(vec3<f32>(1.0, 0.012, 0.34), vec3<f32>(5.0, 0.020, 0.5), vec3<f32>(10.0, 0.030, 0.62), vec3<f32>(30.0, 0.048, 0.9));
    for (var i = 0; i < 4; i++) {
        let m = marks[i];
        let arc = m.x * (PI / 180.0) * r;
        let d = abs(fract(degrees / m.x - 0.5) - 0.5) * arc;
        let inside = clamp(0.5 + depth * radius / across, 0.0, 1.0) * clamp(0.5 + (m.y - depth) * radius / across, 0.0, 1.0);
        ticks = max(ticks, m.z * rule(d, along, 1.1) * inside * smoothstep(3.0, 7.0, arc / along));
    }
    let rings = max(0.85 * rule(r - radius, across, 1.6), 0.30 * rule(r - 0.988 * radius, across, 1.0));
    let axes = 0.42 * max(rule(p.x, footprint, 1.0), rule(p.y, footprint_y, 1.0)) * on_table * step(r, 0.94 * radius);
    // Index d'incidence nulle : petit triangle côté vent.
    let index_depth = (r - 1.012 * radius) / (0.045 * radius);
    let index_half = 0.020 * radius * index_depth;
    let index_mark = select(0.0, clamp(0.5 + (index_half - abs(p.y)) / footprint_y, 0.0, 1.0), p.x < 0.0 && index_depth > 0.0 && index_depth < 1.0);
    let ink = max(max(max(lines * mix(0.8, 0.7, on_table), axes), max(ticks * on_table, rings)), 0.8 * index_mark);

    let fade = platform_fade(p);
    if (frame.platform.w < 0.5) {
        // Vu de dessous : verre fumé, l'objet reste lisible au travers.
        let glass = mix(0.10, 0.34, on_table) * fade;
        let alpha = max(glass, 0.38 * ink * fade);
        return vec4<f32>(mix(vec3<f32>(0.040, 0.043, 0.048), vec3<f32>(0.34, 0.37, 0.41), clamp(1.1 * ink, 0.0, 1.0)) * alpha, alpha);
    }
    var lit = 1.0;
    var open = 1.0;
    if (frame.ground.w > 0.5) {
        lit = floor_visibility(vec3<f32>(p, 0.0));
        let uv = (p - frame.ground.xy) / (2.0 * frame.ground.z);
        let edge = 1.0 - smoothstep(0.40, 0.5, max(abs(uv.x), abs(uv.y)));
        open = mix(1.0, textureSampleLevel(ground_occlusion, smooth_sampler, vec2<f32>(0.5 + uv.x, 0.5 - uv.y), 0.0).r, edge);
    }
    let light = KEY * (KEY_DIR.z * lit) + SKY * (open * open);
    let albedo = mix(0.030, 0.082, on_table) * (1.0 - 0.32 * smoothstep(0.0, 1.0, r / radius) * on_table);
    let base = vec3<f32>(albedo) * vec3<f32>(0.965, 0.99, 1.04);
    let color = mix(base, vec3<f32>(0.36, 0.39, 0.43), 0.60 * ink) * light;
    return vec4<f32>(color * fade, fade);
}
