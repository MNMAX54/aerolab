// Occultation de contact : part du ciel que l'objet cache à chaque point du sol, d'après la hauteur de son dessous.

struct Ground {
    // rayon de l'objet, demi-côté de la carte, hauteur couverte par la carte de profondeur, 0
    size: vec4<f32>,
}
@group(0) @binding(0) var<uniform> ground: Ground;
@group(0) @binding(1) var source: texture_2d<f32>;
@group(0) @binding(2) var lowest: texture_depth_2d;
@group(0) @binding(3) var linear_sampler: sampler;

struct Screen { @builtin(position) clip: vec4<f32>, @location(0) uv: vec2<f32> }
@vertex fn vs_main(@builtin(vertex_index) i: u32) -> Screen {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    return Screen(vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0), uv);
}

const DIRECTIONS: i32 = 40;
const STEPS: i32 = 9;

@fragment fn fs_gather(in: Screen) -> @location(0) vec4<f32> {
    let size = vec2<f32>(textureDimensions(lowest));
    let radius = ground.size.x;
    var open = 0.0;
    for (var i = 0; i < DIRECTIONS; i++) {
        // Directions réparties selon le cosinus (spirale de Fibonacci).
        let s2 = (f32(i) + 0.5) / f32(DIRECTIONS);
        let angle = 2.39996323 * f32(i);
        let across = sqrt(s2) * vec2<f32>(cos(angle), sin(angle));
        let up = sqrt(1.0 - s2);
        var clear = 1.0;
        var previous = 0.0;
        for (var k = 1; k <= STEPS; k++) {
            let t = 2.2 * radius * pow(f32(k) / f32(STEPS), 2.2);
            let uv = in.uv + vec2<f32>(across.x, -across.y) * (t / (2.0 * ground.size.y));
            if (any(uv < vec2<f32>(0.0)) || any(uv >= vec2<f32>(1.0))) { break; }
            let depth = textureLoad(lowest, vec2<i32>(uv * size), 0);
            let height = depth * ground.size.z;
            // Dessous traversé entre deux pas, avec une épaisseur supposée d'un dixième de l'objet.
            if (depth < 1.0 && up * t >= height && up * previous <= height + 0.1 * radius) { clear = 0.0; break; }
            previous = t;
        }
        open += clear;
    }
    return vec4<f32>(open / f32(DIRECTIONS), 0.0, 0.0, 1.0);
}

@fragment fn fs_blur(in: Screen) -> @location(0) vec4<f32> {
    let texel = 1.0 / vec2<f32>(textureDimensions(source));
    var sum = 0.0;
    var weight = 0.0;
    for (var y = -2; y <= 2; y++) {
        for (var x = -2; x <= 2; x++) {
            let w = exp(-0.28 * f32(x * x + y * y));
            sum += w * textureSampleLevel(source, linear_sampler, in.uv + vec2<f32>(f32(x), f32(y)) * texel, 0.0).r;
            weight += w;
        }
    }
    return vec4<f32>(sum / weight, 0.0, 0.0, 1.0);
}
