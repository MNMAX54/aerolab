// Passes de profondeur seule : ombre portée, carte des hauteurs, occultation, masque des tourbillons.

@group(0) @binding(0) var<uniform> projection: mat4x4<f32>;

fn flattened(clip: vec4<f32>) -> vec4<f32> {
    // Ce qui dépasse devant le plan proche est ramené dessus au lieu d'être coupé.
    return vec4<f32>(clip.xy, max(clip.z, 0.0), clip.w);
}
@vertex fn vs_world(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return flattened(projection * vec4<f32>(world_position(shaded[i].x, object.amount), 1.0));
}
// Forme au repos, repère de l'objet.
@vertex fn vs_rest(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let v = 3u * shaded[i].x;
    return flattened(projection * vec4<f32>(positions[v], positions[v + 1u], positions[v + 2u], 1.0));
}
// Vue de l'écran : ce qui est derrière l'œil doit rester coupé.
@vertex fn vs_screen(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    return projection * vec4<f32>(world_position(shaded[i].x, object.amount), 1.0);
}
