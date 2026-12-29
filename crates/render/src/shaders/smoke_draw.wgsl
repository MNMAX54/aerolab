@group(2) @binding(2) var<storage, read> particles: array<vec4<f32>>;

struct Filament {
    @builtin(position) clip: vec4<f32>,
    @location(0) across: f32,
    @location(1) color: vec4<f32>,
    @location(2) half_width: f32,
}

// Point de rang `age` (0 = buse) sur le filet d'une buse.
fn point(nozzle: u32, age: i32) -> vec4<f32> {
    if (age <= 0) { return vec4<f32>(nozzles[nozzle].xyz, 2.0); }
    if (age > i32(smoke.ring)) { return vec4<f32>(0.0); }
    return particles[nozzle * smoke.ring + (smoke.head + smoke.ring - u32(age - 1)) % smoke.ring];
}

@vertex fn vs_main(@builtin(vertex_index) corner: u32, @builtin(instance_index) instance: u32) -> Filament {
    let hidden = Filament(vec4<f32>(0.0, 0.0, 2.0, 1.0), 0.0, vec4<f32>(0.0), 1.0);
    let nozzle = instance / smoke.ring;
    let first = i32(instance % smoke.ring);
    let end = i32(corner & 1u);
    let age = first + end;
    let here = point(nozzle, age);
    let there = point(nozzle, first + 1 - end);
    if (here.w <= 0.0 || there.w <= 0.0) { return hidden; }
    // Le voisin au-delà du segment donne la même tangente aux deux segments qui se touchent : ni trou, ni recouvrement.
    let beyond = point(nozzle, age + 2 * end - 1);
    let known = beyond.w > 0.0 && age > 0;
    let clip = frame.view_proj * vec4<f32>(here.xyz, 1.0);
    let clip_there = frame.view_proj * vec4<f32>(there.xyz, 1.0);
    let clip_beyond = frame.view_proj * vec4<f32>(select(here.xyz, beyond.xyz, known), 1.0);
    if (min(clip.w, min(clip_there.w, clip_beyond.w)) <= 0.0) { return hidden; }
    let half_size = 0.5 * frame.viewport.xy;
    let direction = select(-1.0, 1.0, end == 1);
    let along = direction * (clip_beyond.xy / clip_beyond.w - clip_there.xy / clip_there.w) * half_size;
    let size = length(along);
    let dir = select(vec2<f32>(1.0, 0.0), along / size, size > 1e-4);

    let lifetime = f32(age) / f32(smoke.ring);
    // Masse conservée : un filet étiré est moins dense.
    let stretch = distance(here.xyz, there.xyz) / smoke.rest;
    let reach = select(stretch, 0.5 * (stretch + distance(here.xyz, beyond.xyz) / smoke.rest), known);
    let density = select(clamp(pow(max(reach, 0.3), -0.9), 0.0, 1.25), 1.0, age <= 1) * smoothstep(9.0, 3.0, reach);
    let fade = smoothstep(0.0, 0.035, lifetime) * (1.0 - smoothstep(0.62, 1.0, lifetime));

    let tangent = normalize(there.xyz - here.xyz + vec3<f32>(1e-9));
    let shine = sqrt(max(1.0 - pow(dot(tangent, KEY_DIR), 2.0), 0.0));
    let light = (0.50 + 0.30 * shine + 0.20 * nozzles[nozzle].w) * mix(0.55, 1.0, key_visibility_fast(here.xyz));
    let tint = select(vec3<f32>(0.80, 0.84, 0.90), speed_color(here.w - 1.0), smoke.colored == 1u);

    let half_width = 0.70 + 0.80 * sqrt(lifetime);
    let side = select(-1.0, 1.0, corner >= 2u) * (2.0 * half_width + 0.5);
    let offset = vec2<f32>(-dir.y, dir.x) * side;
    let alpha = smoke.opacity * density * fade * above_platform(here.xyz) * 0.38 / half_width;
    return Filament(clip + vec4<f32>(offset / half_size * clip.w, 0.0, 0.0), side, vec4<f32>(tint * light, alpha), half_width);
}

@fragment fn fs_main(in: Filament) -> @location(0) vec4<f32> {
    let x = in.across / in.half_width;
    let alpha = clamp(in.color.a * exp(-0.7 * x * x), 0.0, 1.0);
    return vec4<f32>(in.color.rgb * alpha, alpha);
}
