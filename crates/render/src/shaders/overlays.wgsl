// Repères : flèches pleines, sphères de fixation, marqueurs de taille constante.

struct Item {
    // position ; w = longueur (flèche) ou rayon (sphère)
    at: vec4<f32>,
    // direction ; w = rayon de la hampe
    direction: vec4<f32>,
    color: vec4<f32>,
}
@group(2) @binding(0) var<storage, read> items: array<Item>;

struct Solid {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) @interpolate(flat) color: vec4<f32>,
}
const SIDES: u32 = 24u;

// Profil d'une flèche le long de son axe : (rayon, abscisse), en unités de rayon de hampe ; l'abscisse part de la base de la pointe.
@vertex fn vs_arrow(@builtin(vertex_index) i: u32, @builtin(instance_index) k: u32) -> Solid {
    let item = items[k];
    let axis = item.direction.xyz;
    // Une flèche lointaine garde une hampe d'au moins un pixel et demi.
    let r = max(item.direction.w, 0.8 * metres_per_pixel(item.at.xyz));
    let head = min(7.5 * r, 0.55 * item.at.w);
    let wide = head * 0.38;
    let shaft = min(r, 0.6 * wide);
    let ring = i / 18u;
    let corner = quad_corner(i);
    let part = (i % 18u) / 6u;
    let turn = 2.0 * PI * f32((ring + (corner & 1u)) % SIDES) / f32(SIDES);
    let far = (corner >> 1u) == 1u;
    let base = item.at.w - head;
    let e1 = normalize(cross(axis, select(vec3<f32>(0.0, 0.0, 1.0), vec3<f32>(1.0, 0.0, 0.0), abs(axis.z) > 0.9)));
    let out = cos(turn) * e1 + sin(turn) * cross(axis, e1);
    var at: vec2<f32>;
    var normal: vec3<f32>;
    if (part == 0u) {
        at = select(vec2<f32>(shaft, 0.0), vec2<f32>(shaft, base), far);
        normal = out;
    } else if (part == 1u) {
        at = select(vec2<f32>(shaft * 0.5, base), vec2<f32>(wide, base), far);
        normal = -axis;
    } else {
        at = select(vec2<f32>(wide, base), vec2<f32>(0.0, item.at.w), far);
        normal = normalize(out * head + axis * wide);
    }
    let world = item.at.xyz + axis * at.y + out * at.x;
    return Solid(frame.view_proj * vec4<f32>(world, 1.0), world, normal, item.color);
}
@fragment fn fs_arrow(in: Solid) -> @location(0) vec4<f32> {
    let v = to_eye(in.world);
    let n = facing_normal(normalize(in.normal), v);
    return vec4<f32>(shade(in.color.rgb, n, v, 1.0, 1.0, 0.6), 1.0);
}
// Partie de la flèche cachée par l'objet : en transparence.
@fragment fn fs_arrow_hidden(in: Solid) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color.rgb * 0.13, 0.16);
}

@vertex fn vs_sphere(@builtin(vertex_index) i: u32, @builtin(instance_index) k: u32) -> Solid {
    let item = items[k];
    let corner = quad_corner(i);
    let cell = i / 6u;
    let lon = 2.0 * PI * f32((cell % 40u + (corner & 1u)) % 40u) / 40.0;
    let lat = PI * f32(cell / 40u + (corner >> 1u)) / 20.0 - 0.5 * PI;
    let n = vec3<f32>(cos(lat) * cos(lon), cos(lat) * sin(lon), sin(lat));
    let world = item.at.xyz + n * item.at.w;
    return Solid(frame.view_proj * vec4<f32>(world, 1.0), world, n, item.color);
}
@fragment fn fs_sphere(in: Solid) -> @location(0) vec4<f32> {
    let v = to_eye(in.world);
    let n = normalize(in.normal);
    let grazing = 1.0 - max(dot(n, v), 0.0);
    let alpha = clamp(in.color.a * (0.30 + 0.75 * pow(grazing, 2.2)), 0.0, 1.0) * above_platform(in.world);
    return vec4<f32>(in.color.rgb * ((0.65 + 0.35 * max(dot(n, KEY_DIR), 0.0)) * alpha), alpha);
}

struct Badge {
    @builtin(position) clip: vec4<f32>,
    @location(0) offset: vec2<f32>,
    @location(1) @interpolate(flat) color: vec4<f32>,
}
const BADGE: f32 = 13.0;
@vertex fn vs_marker(@builtin(vertex_index) i: u32, @builtin(instance_index) k: u32) -> Badge {
    let item = items[k];
    let c = quad_corner(i);
    let offset = (vec2<f32>(f32(c & 1u), f32(c >> 1u)) * 2.0 - 1.0) * BADGE;
    let clip = frame.view_proj * vec4<f32>(item.at.xyz, 1.0);
    return Badge(clip + vec4<f32>(offset * 2.0 * frame.viewport.zw * clip.w, 0.0, 0.0), offset, item.color);
}
// Pastille cerclée : point plein, anneau, liseré sombre pour rester lisible sur toute couleur.
@fragment fn fs_marker(in: Badge) -> @location(0) vec4<f32> {
    let r = length(in.offset);
    let mark = max(clamp(3.6 - r, 0.0, 1.0), clamp(1.5 - abs(r - 8.0), 0.0, 1.0));
    let halo = max(clamp(5.0 - r, 0.0, 1.0), clamp(2.9 - abs(r - 8.0), 0.0, 1.0));
    let alpha = in.color.a * max(mark, 0.75 * halo);
    return vec4<f32>(mix(vec3<f32>(0.008), in.color.rgb, mark) * alpha, alpha);
}
