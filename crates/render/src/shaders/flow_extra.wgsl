// Grandeurs dérivées du champ.

fn flow_texel(l: i32, c: vec3<i32>) -> vec4<f32> {
    switch l {
        case 0: { return textureLoad(vis_tex0, c, 0); }
        case 1: { return textureLoad(vis_tex1, c, 0); }
        case 2: { return textureLoad(vis_tex2, c, 0); }
        default: { return textureLoad(vis_tex3, c, 0); }
    }
}
// Champ interpolé sans les cellules solides (vitesse exactement nulle), qui feraient un faux liseré crénelé le long de la paroi.
fn open_flow_at(p: vec3<f32>) -> vec4<f32> {
    let l = flow_level(p);
    if (l < 0) { return flow_at(p); }
    let v = vis.levels[l];
    let g = (p - v.origin) / v.h - 0.5;
    let base = floor(g);
    let f = g - base;
    let top = vec3<i32>(v.dims) - 1;
    var sum = vec4<f32>(0.0);
    var weight = 0.0;
    for (var i = 0; i < 8; i++) {
        let o = vec3<i32>(i & 1, (i >> 1) & 1, i >> 2);
        let t = flow_texel(l, clamp(vec3<i32>(base) + o, vec3<i32>(0), top));
        let w3 = mix(1.0 - f, f, vec3<f32>(o));
        let w = w3.x * w3.y * w3.z * select(0.0, 1.0, any(t.xyz != vec3<f32>(0.0)));
        sum += w * t;
        weight += w;
    }
    return sum / max(weight, 1e-6);
}
// Gradient de u/V par différences centrées à l'échelle de la grille locale : colonne j = dérivée selon l'axe j, en 1/m.
fn velocity_gradient(p: vec3<f32>, h: f32) -> mat3x3<f32> {
    let e = vec2<f32>(h, 0.0);
    return mat3x3<f32>(
        flow_at(p + e.xyy).xyz - flow_at(p - e.xyy).xyz,
        flow_at(p + e.yxy).xyz - flow_at(p - e.yxy).xyz,
        flow_at(p + e.yyx).xyz - flow_at(p - e.yyx).xyz) * (0.5 / h);
}
fn vorticity(j: mat3x3<f32>) -> vec3<f32> {
    return vec3<f32>(j[1].z - j[2].y, j[2].x - j[0].z, j[0].y - j[1].x);
}
