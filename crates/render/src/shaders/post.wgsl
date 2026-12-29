// Fond de la vue, puis passage de l'image HDR à l'écran.

struct Screen {
    @builtin(position) clip: vec4<f32>,
    // 0 en haut, 1 en bas
    @location(0) uv: vec2<f32>,
}
@vertex fn vs_main(@builtin(vertex_index) i: u32) -> Screen {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    return Screen(vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 1.0, 1.0), uv);
}

@fragment fn fs_background(in: Screen) -> @location(0) vec4<f32> {
    let top = vec3<f32>(0.0152, 0.0168, 0.0194);
    let bottom = vec3<f32>(0.0300, 0.0325, 0.0365);
    return vec4<f32>(mix(top, bottom, smoothstep(0.0, 1.0, in.uv.y)), 1.0);
}

@group(2) @binding(0) var hdr: texture_2d<f32>;

fn to_srgb(c: vec3<f32>) -> vec3<f32> {
    return select(1.055 * pow(c, vec3<f32>(1.0 / 2.4)) - 0.055, 12.92 * c, c <= vec3<f32>(0.0031308));
}
fn to_linear(c: vec3<f32>) -> vec3<f32> {
    return select(pow((c + 0.055) / 1.055, vec3<f32>(2.4)), c / 12.92, c <= vec3<f32>(0.04045));
}

// Identité jusqu'à 0,72 pour que les couleurs de légende restent exactes ; au-delà, épaule douce vers le blanc à teinte constante.
fn tone_map(color: vec3<f32>) -> vec3<f32> {
    let knee = 0.72;
    let peak = max(color.r, max(color.g, color.b));
    if (peak <= knee) { return color; }
    let compressed = knee + (1.0 - knee) * (1.0 - exp(-(peak - knee) / (1.0 - knee)));
    let scaled = color * (compressed / peak);
    return mix(scaled, vec3<f32>(compressed), 1.0 - 1.0 / (0.25 * (peak - compressed) + 1.0));
}

@fragment fn fs_tone_map(in: Screen) -> @location(0) vec4<f32> {
    let color = textureLoad(hdr, vec2<i32>(in.clip.xy), 0).rgb;
    let shown = to_srgb(tone_map(max(select(color, vec3<f32>(0.0), color != color), vec3<f32>(0.0))));
    // Tramage d'un demi-pas de quantification : pas de bandes dans les dégradés sombres.
    let noise = fract(52.9829189 * fract(dot(floor(in.clip.xy), vec2<f32>(0.06711056, 0.00583715)))) - 0.5;
    return vec4<f32>(to_linear(clamp(shown + noise / 255.0, vec3<f32>(0.0), vec3<f32>(1.0))), 1.0);
}
