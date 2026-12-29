// Tronc commun : image courante, palettes, éclairage de studio, traits d'épaisseur constante à l'écran.

struct Frame {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    // monde -> carte d'ombre : uv en xy, profondeur en z
    shadow: mat4x4<f32>,
    // w = 1 en projection orthographique
    eye: vec4<f32>,
    // w = taille d'un pixel à 1 m de l'œil (perspective)
    forward: vec4<f32>,
    // w = taille d'un pixel (orthographique)
    right: vec4<f32>,
    // w = taille d'un texel de la carte d'ombre, m
    up: vec4<f32>,
    // largeur, hauteur, inverses
    viewport: vec4<f32>,
    // vitesse : minimum, 1 / étendue ; Cp : minimum, 1 / étendue
    flow_scale: vec4<f32>,
    // rayon du plateau, plateforme visible (0 ou 1), temps (s), 1 si l'œil est au-dessus du plateau
    platform: vec4<f32>,
    // carte d'occultation du sol : centre xy, demi-côté, présence d'un objet (0 ou 1)
    ground: vec4<f32>,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(0) @binding(1) var palette: texture_2d<f32>;
@group(0) @binding(2) var smooth_sampler: sampler;
@group(0) @binding(3) var shadow_map: texture_depth_2d;
@group(0) @binding(4) var shadow_sampler: sampler_comparison;
@group(0) @binding(5) var ground_occlusion: texture_2d<f32>;

const PI: f32 = 3.14159265;
const PRESSURE: u32 = 0u;
const SPEED: u32 = 1u;
// Identique à Colormap::NO_DATA (118, 120, 124), en linéaire.
const NO_DATA: vec3<f32> = vec3<f32>(0.181, 0.188, 0.202);

fn palette_color(row: u32, t: f32) -> vec3<f32> {
    let size = vec2<f32>(textureDimensions(palette));
    let u = (clamp(t, 0.0, 1.0) * (size.x - 1.0) + 0.5) / size.x;
    return textureSampleLevel(palette, smooth_sampler, vec2<f32>(u, (f32(row) + 0.5) / size.y), 0.0).rgb;
}
fn speed_color(speed: f32) -> vec3<f32> {
    return palette_color(SPEED, (speed - frame.flow_scale.x) * frame.flow_scale.y);
}

// Test sur les bits : le compilateur Metal suppose qu'il n'y a pas de NaN et supprimerait « x == x ».
fn is_finite(x: f32) -> bool {
    return (bitcast<u32>(x) & 0x7f800000u) != 0x7f800000u;
}
fn all_finite(v: vec4<f32>) -> bool {
    return all((bitcast<vec4<u32>>(v) & vec4<u32>(0x7f800000u)) != vec4<u32>(0x7f800000u));
}

fn to_eye(p: vec3<f32>) -> vec3<f32> {
    return select(normalize(frame.eye.xyz - p), -frame.forward.xyz, frame.eye.w > 0.5);
}
fn metres_per_pixel(p: vec3<f32>) -> f32 {
    return select(frame.forward.w * max(dot(p - frame.eye.xyz, frame.forward.xyz), 1e-6), frame.right.w, frame.eye.w > 0.5);
}

// --- Éclairage : une grande source principale, un ciel doux, un appoint depuis l'œil.

const KEY_DIR: vec3<f32> = vec3<f32>(-0.4191, -0.4990, 0.7585);
const KEY: vec3<f32> = vec3<f32>(1.02, 1.00, 0.96);
const SKY: vec3<f32> = vec3<f32>(0.26, 0.275, 0.30);
const BOUNCE: vec3<f32> = vec3<f32>(0.085, 0.085, 0.09);
const HEADLIGHT: f32 = 0.13;

// Pièce vue par réflexion : dégradé de ciel et boîte à lumière au plafond.
fn studio(d: vec3<f32>) -> vec3<f32> {
    let sky = mix(vec3<f32>(0.10, 0.103, 0.11), vec3<f32>(0.46, 0.48, 0.51), smoothstep(-0.35, 0.9, d.z));
    let panel = smoothstep(0.72, 0.97, dot(d, vec3<f32>(-0.2747, -0.3297, 0.9032)));
    return sky + vec3<f32>(1.5 * panel);
}

const DISK: array<vec2<f32>, 12> = array<vec2<f32>, 12>(
    vec2<f32>(-0.326, -0.406), vec2<f32>(-0.840, -0.074), vec2<f32>(-0.696, 0.457), vec2<f32>(-0.203, 0.621),
    vec2<f32>(0.962, -0.195), vec2<f32>(0.473, -0.480), vec2<f32>(0.519, 0.767), vec2<f32>(0.185, -0.893),
    vec2<f32>(0.507, 0.064), vec2<f32>(0.896, 0.412), vec2<f32>(-0.322, -0.933), vec2<f32>(-0.792, -0.598));

// Part de la source principale visible depuis p (filtre d'environ 3 texels de rayon).
fn key_visibility(p: vec3<f32>, n: vec3<f32>) -> f32 {
    let texel = 1.0 / f32(textureDimensions(shadow_map).x);
    // Décalage le long de la normale : supprime l'acné sans décoller l'ombre.
    let q = (frame.shadow * vec4<f32>(p + n * (2.2 * frame.up.w), 1.0)).xyz;
    if (any(q.xy <= vec2<f32>(0.0)) || any(q.xy >= vec2<f32>(1.0)) || q.z >= 1.0) { return 1.0; }
    var lit = textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy, q.z);
    for (var i = 0; i < 12; i++) {
        lit += textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy + DISK[i] * (3.2 * texel), q.z);
    }
    return lit / 13.0;
}

// Ombre d'un point de l'espace, sans filtre (fumée, flèches).
fn key_visibility_fast(p: vec3<f32>) -> f32 {
    let q = (frame.shadow * vec4<f32>(p, 1.0)).xyz;
    if (any(q.xy <= vec2<f32>(0.0)) || any(q.xy >= vec2<f32>(1.0)) || q.z >= 1.0) { return 1.0; }
    return textureSampleCompareLevel(shadow_map, shadow_sampler, q.xy, q.z);
}

// Ramène vers l'œil une normale lissée qui regarde derrière la silhouette.
fn facing_normal(n: vec3<f32>, v: vec3<f32>) -> vec3<f32> {
    let d = dot(n, v);
    return select(n, normalize(n + v * (0.02 - d)), d < 0.02);
}

fn shade(albedo: vec3<f32>, n: vec3<f32>, v: vec3<f32>, lit: f32, occlusion: f32, gloss: f32) -> vec3<f32> {
    let ndl = max(dot(n, KEY_DIR), 0.0);
    let ndv = max(dot(n, v), 0.02);
    let ambient = (mix(BOUNCE, SKY, smoothstep(-1.0, 1.0, n.z)) + HEADLIGHT * ndv) * occlusion;
    let diffuse = albedo * (KEY * (ndl * lit) + ambient);
    // Reflet GGX, rugosité 0,42 ; visibilité de Kelemen.
    let h = normalize(KEY_DIR + v);
    let ndh = max(dot(n, h), 0.0);
    let ldh = max(dot(KEY_DIR, h), 0.1);
    let a2 = 0.0311;
    let lobe = a2 / (PI * pow(ndh * ndh * (a2 - 1.0) + 1.0, 2.0));
    let highlight = KEY * (0.04 * lobe * ndl * lit / (4.0 * ldh * ldh));
    let fresnel = 0.04 + 0.30 * pow(1.0 - ndv, 5.0);
    let mirror = studio(reflect(-v, n)) * (fresnel * occlusion * (0.35 + 0.65 * lit));
    return diffuse + gloss * (highlight + mirror);
}

// Éclairage d'une couleur de légende : assez doux pour que la teinte se lise contre l'échelle, assez marqué pour le relief.
fn shade_data(color: vec3<f32>, n: vec3<f32>, v: vec3<f32>, lit: f32, occlusion: f32) -> vec3<f32> {
    let key = max(dot(n, KEY_DIR), 0.0) * lit;
    let dome = 0.5 + 0.5 * n.z;
    let light = 0.46 + 0.34 * key + 0.20 * dome + 0.12 * max(dot(n, v), 0.0);
    let edge = pow(1.0 - max(dot(n, v), 0.0), 5.0);
    return color * (light * mix(0.62, 1.0, occlusion)) + vec3<f32>(0.05 * edge * occlusion);
}

// --- Plateau : part de lumière arrêtée entre l'œil et p quand p est sous le plateau (couches dessinées après lui).

fn platform_fade(p: vec2<f32>) -> f32 {
    return 1.0 - smoothstep(1.1, 4.2, length(p) / frame.platform.x);
}
fn above_platform(p: vec3<f32>) -> f32 {
    if (p.z >= 0.0 || frame.platform.y < 0.5 || frame.platform.w < 0.5) { return 1.0; }
    let v = to_eye(p);
    return 1.0 - platform_fade(p.xy - v.xy * (p.z / max(v.z, 1e-4)));
}

// --- Traits : segment élargi de `width` pixels autour de sa projection, plus un pixel de lissage.

struct Stroke {
    clip: vec4<f32>,
    // distance signée à l'axe, px
    across: f32,
}
fn stroke(a: vec3<f32>, b: vec3<f32>, corner: u32, width: f32) -> Stroke {
    var ca = frame.view_proj * vec4<f32>(a, 1.0);
    var cb = frame.view_proj * vec4<f32>(b, 1.0);
    // Extrémité derrière l'œil : ramenée sur le plan proche avant la division perspective.
    let near = 1e-4 * max(abs(ca.w), abs(cb.w));
    if (ca.w < near && cb.w < near) { return Stroke(vec4<f32>(0.0, 0.0, 2.0, 1.0), 0.0); }
    if (ca.w < near) { ca = mix(ca, cb, (near - ca.w) / (cb.w - ca.w)); }
    if (cb.w < near) { cb = mix(cb, ca, (near - cb.w) / (ca.w - cb.w)); }
    let half_size = 0.5 * frame.viewport.xy;
    let along = (cb.xy / cb.w - ca.xy / ca.w) * half_size;
    let size = length(along);
    let dir = select(vec2<f32>(1.0, 0.0), along / size, size > 1e-6);
    let end = (corner & 1u) == 1u;
    let side = select(-1.0, 1.0, corner >= 2u);
    let reach = 0.5 * width + 1.0;
    let base = select(ca, cb, end);
    let offset = vec2<f32>(-dir.y, dir.x) * (side * reach) + dir * select(-0.5, 0.5, end);
    return Stroke(base + vec4<f32>(offset / half_size * base.w, 0.0, 0.0), side * reach);
}
fn stroke_coverage(across: f32, width: f32) -> f32 {
    return clamp(0.5 * width + 0.5 - abs(across), 0.0, 1.0);
}
// Coins 0..3 d'un quadrilatère à partir de six sommets.
fn quad_corner(i: u32) -> u32 {
    return array<u32, 6>(0u, 1u, 2u, 2u, 1u, 3u)[i % 6u];
}
