struct Surface {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    // valeur sur l'échelle de couleur, part de sommets valides
    @location(2) value: vec2<f32>,
    // occultation côté endroit et côté envers
    @location(3) occlusion: vec2<f32>,
    // position non déformée
    @location(4) rest: vec3<f32>,
    // coordonnées barycentriques, pour le tracé du maillage (1 partout = pas de tracé)
    @location(5) corner: vec3<f32>,
}

fn surface_vertex(i: u32, amount: f32) -> Surface {
    let s = shaded[i];
    var out: Surface;
    out.world = world_position(s.x, amount);
    out.rest = world_position(s.x, 0.0);
    out.clip = frame.view_proj * vec4<f32>(out.world, 1.0);
    out.normal = world_normal(s.y);
    let open = occlusion[i];
    out.occlusion = select(vec2<f32>(1.0), open.xz / max(open.yw, vec2<f32>(1e-6)), open.yw > vec2<f32>(0.0));
    out.corner = vec3<f32>(1.0);
    if (object.scale.z >= 0.0) {
        let raw = bitcast<f32>(values[s.x * u32(object.scale.w)]);
        let valid = is_finite(raw);
        out.value = vec2<f32>(select(0.0, clamp((raw - object.scale.x) * object.scale.y, -1.0, 2.0), valid), select(0.0, 1.0, valid));
    }
    return out;
}

@vertex fn vs_main(@builtin(vertex_index) i: u32) -> Surface {
    return surface_vertex(i, object.amount);
}
// Dessin sans index : chaque coin connaît son rang, d'où les coordonnées barycentriques.
@vertex fn vs_wire(@builtin(vertex_index) i: u32) -> Surface {
    var out = surface_vertex(indices[i], object.amount);
    out.corner = vec3<f32>(vec3<u32>(i % 3u) == vec3<u32>(0u, 1u, 2u));
    return out;
}
// Forme d'origine ; `rest` porte ici la position déformée, pour effacer le fantôme là où rien n'a bougé.
@vertex fn vs_ghost(@builtin(vertex_index) i: u32) -> Surface {
    var out = surface_vertex(i, 0.0);
    out.rest = world_position(shaded[i].x, object.amount);
    return out;
}

// Normale lissée de la forme déformée : on lui applique la rotation subie par la facette. Exacte quand la facette est petite
// devant le rayon de courbure du champ de déplacement, sans rien recalculer côté processeur.
fn deformed_normal(in: Surface) -> vec3<f32> {
    let n = normalize(in.normal);
    if (object.amount == 0.0) { return n; }
    let before = cross(dpdx(in.rest), dpdy(in.rest));
    let after = cross(dpdx(in.world), dpdy(in.world));
    let scale = length(before) * length(after);
    if (scale <= 0.0) { return n; }
    let axis = cross(before, after) / scale;
    let c = dot(before, after) / scale;
    if (c <= -0.99) { return n; }
    return normalize(n * c + cross(axis, n) + axis * (dot(axis, n) / (1.0 + c)));
}

const MATTER: vec3<f32> = vec3<f32>(0.375, 0.385, 0.40);

@fragment fn fs_main(in: Surface, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let v = to_eye(in.world);
    var n = deformed_normal(in);
    n = facing_normal(select(-n, n, front), v);
    let open = select(in.occlusion.y, in.occlusion.x, front);
    let lit = key_visibility(in.world, n);
    var color: vec3<f32>;
    if (object.scale.z < 0.0) {
        color = shade(MATTER, n, v, lit, open, 1.0);
    } else {
        let mapped = palette_color(u32(object.scale.z), in.value.x);
        color = shade_data(select(NO_DATA, mapped, in.value.y > 0.999), n, v, lit, open);
    }
    return vec4<f32>(mix(color, color * 0.45, mesh_lines(in.corner)), 1.0);
}

// Côtés des triangles : trait d'un demi-pixel, effacé quand les mailles deviennent trop petites à l'écran.
fn mesh_lines(corner: vec3<f32>) -> f32 {
    let width = vec3<f32>(length(vec2<f32>(dpdx(corner.x), dpdy(corner.x))), length(vec2<f32>(dpdx(corner.y), dpdy(corner.y))),
        length(vec2<f32>(dpdx(corner.z), dpdy(corner.z))));
    let widest = max(width.x, max(width.y, width.z));
    if (widest <= 0.0) { return 0.0; }
    let d = corner / max(width, vec3<f32>(1e-9));
    let line = clamp(1.0 - min(d.x, min(d.y, d.z)), 0.0, 1.0);
    return 0.6 * line * smoothstep(5.0, 14.0, 1.0 / widest);
}

// Forme d'origine en transparence : seuls ses contours ressortent.
@fragment fn fs_ghost(in: Surface) -> @location(0) vec4<f32> {
    let grazing = 1.0 - abs(dot(normalize(in.normal), to_eye(in.world)));
    let moved = smoothstep(0.002, 0.02, distance(in.world, in.rest) / frame.platform.x);
    let alpha = (0.07 + 0.45 * pow(grazing, 2.5)) * moved * above_platform(in.world);
    return vec4<f32>(vec3<f32>(0.62, 0.70, 0.80) * alpha, alpha);
}

struct EdgeStroke {
    @builtin(position) clip: vec4<f32>,
    @location(0) across: f32,
    @location(1) @interpolate(flat) open: u32,
}
const EDGE_WIDTH: f32 = 1.1;

@vertex fn vs_edge(@builtin(vertex_index) i: u32, @builtin(instance_index) edge: u32) -> EdgeStroke {
    let e = vec3<u32>(edges[3u * edge], edges[3u * edge + 1u], edges[3u * edge + 2u]);
    let s = stroke(world_position(e.x, object.amount), world_position(e.y, object.amount), quad_corner(i), EDGE_WIDTH);
    var clip = s.clip;
    // Tiré vers l'œil pour passer devant les deux facettes qu'il borde.
    clip.z -= 4e-6 * clip.w;
    return EdgeStroke(clip, s.across, e.z);
}
@fragment fn fs_edge(in: EdgeStroke) -> @location(0) vec4<f32> {
    let sharp = vec4<f32>(0.012, 0.013, 0.015, 0.85);
    // Bord d'un trou du maillage : signalé en ambre.
    let hole = vec4<f32>(0.86, 0.42, 0.06, 0.95);
    let color = select(sharp, hole, in.open == 1u);
    let alpha = color.a * stroke_coverage(in.across, EDGE_WIDTH);
    return vec4<f32>(color.rgb * alpha, alpha);
}
