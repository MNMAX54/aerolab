@group(2) @binding(1) var volume: texture_3d<f32>;
@group(2) @binding(2) var body_depth: texture_depth_2d;

struct Screen { @builtin(position) clip: vec4<f32>, @location(0) ndc: vec2<f32> }
@vertex fn vs_main(@builtin(vertex_index) i: u32) -> Screen {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    let ndc = vec2<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    return Screen(vec4<f32>(ndc, 0.5, 1.0), ndc);
}
struct Hit { @location(0) color: vec4<f32>, @builtin(frag_depth) depth: f32 }

fn unproject(ndc: vec3<f32>) -> vec3<f32> {
    let p = frame.inv_view_proj * vec4<f32>(ndc, 1.0);
    return p.xyz / p.w;
}
fn q_at(p: vec3<f32>) -> vec2<f32> {
    return textureSampleLevel(volume, smooth_sampler, (p - vortex.origin.xyz) / vortex.size.xyz, 0.0).xy;
}
fn q_normal(p: vec3<f32>) -> vec3<f32> {
    let e = vec2<f32>(0.9 * vortex.size.w, 0.0);
    let g = vec3<f32>(q_at(p + e.xyy).x - q_at(p - e.xyy).x, q_at(p + e.yxy).x - q_at(p - e.yxy).x, q_at(p + e.yyx).x - q_at(p - e.yyx).x);
    return -g / max(length(g), 1e-9);
}

@fragment fn fs_main(in: Screen) -> Hit {
    let nothing = Hit(vec4<f32>(0.0), 1.0);
    let near = select(frame.eye.xyz, unproject(vec3<f32>(in.ndc, 0.0)), frame.eye.w > 0.5);
    let ray = unproject(vec3<f32>(in.ndc, 0.5)) - near;
    let dir = ray / length(ray);
    // Traversée de la boîte du volume, en évitant les divisions par zéro.
    let safe = select(dir, vec3<f32>(1e-7), abs(dir) < vec3<f32>(1e-7));
    let a = (vortex.origin.xyz - near) / safe;
    let b = (vortex.origin.xyz + vortex.size.xyz - near) / safe;
    let lo = min(a, b);
    let hi = max(a, b);
    var t = max(max(lo.x, max(lo.y, lo.z)), 0.0);
    var end = min(hi.x, min(hi.y, hi.z));
    let blocked = textureLoad(body_depth, vec2<i32>(in.clip.xy), 0);
    if (blocked < 1.0) { end = min(end, distance(unproject(vec3<f32>(in.ndc, blocked)), near)); }
    if (end <= t) { return nothing; }

    let level = log2(1.0 + vortex.level.x);
    let coarse = max(1.3 * vortex.size.w, (end - t) / 300.0);
    let fine = max(0.35 * vortex.size.w, (end - t) / 900.0);
    // Décalage par pixel : transforme les bandes d'échantillonnage en grain imperceptible.
    t += coarse * fract(52.9829189 * fract(dot(floor(in.clip.xy), vec2<f32>(0.06711056, 0.00583715))));
    var before = q_at(near + dir * t).x - level;
    var out = vec4<f32>(0.0);
    var depth = 1.0;
    for (var i = 0; i < 420 && t < end && out.a < 0.97; i++) {
        // Pas serré à l'approche de la surface, sinon les tubes minces sont manqués et leurs bords se déchirent.
        let next = min(t + select(coarse, fine, before > -0.55 * level), end);
        let now = q_at(near + dir * next).x - level;
        if ((before > 0.0) != (now > 0.0)) {
            var s0 = t;
            var s1 = next;
            var f0 = before;
            var f1 = now;
            for (var k = 0; k < 3; k++) {
                let s = mix(s0, s1, clamp(f0 / (f0 - f1), 0.05, 0.95));
                let f = q_at(near + dir * s).x - level;
                if ((f > 0.0) == (f0 > 0.0)) { s0 = s; f0 = f; } else { s1 = s; f1 = f; }
            }
            let p = near + dir * mix(s0, s1, f0 / (f0 - f1));
            let v = -dir;
            var n = q_normal(p);
            n = select(-n, n, dot(n, v) >= 0.0);
            let facing = max(dot(n, v), 0.0);
            let relief = mix(0.50, 1.0, facing) * mix(0.75, 1.10, 0.5 + 0.5 * n.z);
            let color = shade_data(speed_color(q_at(p).y), n, v, mix(0.5, 1.0, key_visibility_fast(p)), 1.0) * relief;
            let shine = 0.18 * pow(max(dot(n, normalize(KEY_DIR + v)), 0.0), 30.0);
            let alpha = vortex.level.y * smoothstep(0.0, 0.22, facing) * above_platform(p);
            out += (1.0 - out.a) * vec4<f32>((color + vec3<f32>(shine)) * alpha, alpha);
            if (depth == 1.0) {
                let clip = frame.view_proj * vec4<f32>(p, 1.0);
                depth = clamp(clip.z / clip.w, 0.0, 1.0);
            }
        }
        before = now;
        t = next;
    }
    return Hit(out, depth);
}

@group(2) @binding(0) var layer: texture_2d<f32>;
@group(2) @binding(1) var layer_depth: texture_depth_2d;

@fragment fn fs_composite(in: Screen) -> Hit {
    let uv = vec2<f32>(0.5 + 0.5 * in.ndc.x, 0.5 - 0.5 * in.ndc.y);
    let size = vec2<f32>(textureDimensions(layer_depth));
    let g = uv * size - 0.5;
    var depth = 1.0;
    for (var i = 0; i < 4; i++) {
        let c = clamp(vec2<i32>(floor(g)) + vec2<i32>(i & 1, i >> 1), vec2<i32>(0), vec2<i32>(size) - 1);
        depth = min(depth, textureLoad(layer_depth, c, 0));
    }
    return Hit(textureSampleLevel(layer, smooth_sampler, uv, 0.0), depth);
}
