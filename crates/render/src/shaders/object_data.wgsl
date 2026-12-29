// Maillage de l'objet, lu directement dans les tampons (la numérotation des sommets est celle de l'appelant).

struct ObjectParams {
    model: mat4x4<f32>,
    // cofacteur de `model` : transporte les normales, y compris par un miroir
    cofactor: mat3x3<f32>,
    // valeurs : minimum, 1 / étendue ; ligne de palette (< 0 : matière neutre) ; nombre de réels par sommet
    scale: vec4<f32>,
    // amplification du déplacement
    amount: f32,
}

@group(2) @binding(0) var<uniform> object: ObjectParams;
@group(2) @binding(1) var<storage, read> positions: array<f32>;
@group(2) @binding(2) var<storage, read> shaded: array<vec2<u32>>;
@group(2) @binding(3) var<storage, read> indices: array<u32>;
@group(2) @binding(4) var<storage, read> edges: array<u32>;
// Ouverture vers le ciel, côté endroit puis côté envers : (somme pondérée dégagée, somme des poids) x 2
@group(2) @binding(5) var<storage, read> occlusion: array<vec4<f32>>;
@group(2) @binding(6) var<storage, read> values: array<u32>;
@group(2) @binding(7) var<storage, read> displacement: array<f32>;

fn world_position(v: u32, amount: f32) -> vec3<f32> {
    let p = vec3<f32>(positions[3u * v], positions[3u * v + 1u], positions[3u * v + 2u]);
    var world = (object.model * vec4<f32>(p, 1.0)).xyz;
    if (amount != 0.0) {
        world += amount * vec3<f32>(displacement[3u * v], displacement[3u * v + 1u], displacement[3u * v + 2u]);
    }
    return world;
}
fn object_normal(packed: u32) -> vec3<f32> {
    let e = unpack2x16snorm(packed);
    var n = vec3<f32>(e, 1.0 - abs(e.x) - abs(e.y));
    let t = max(-n.z, 0.0);
    n.x += select(t, -t, n.x >= 0.0);
    n.y += select(t, -t, n.y >= 0.0);
    return normalize(n);
}
fn world_normal(packed: u32) -> vec3<f32> {
    return normalize(object.cofactor * object_normal(packed));
}
