// Position en xyz ; w = 1 + vitesse locale (en multiples de V), 0 si la particule n'existe pas ou plus.
@group(2) @binding(2) var<storage, read_write> particles: array<vec4<f32>>;

fn velocity(p: vec3<f32>) -> vec3<f32> { return flow_at(p).xyz; }

@compute @workgroup_size(256)
fn main(@builtin(workgroup_id) group: vec3<u32>, @builtin(num_workgroups) groups: vec3<u32>, @builtin(local_invocation_index) local: u32) {
    let i = (group.y * groups.x + group.x) * 256u + local;
    if (i >= smoke.nozzles * smoke.ring) { return; }
    var state = particles[i];
    var advance = smoke.step;
    if (smoke.born == 1u && i % smoke.ring == smoke.head) {
        state = vec4<f32>(nozzles[i / smoke.ring].xyz, 1.0);
        advance = smoke.birth;
    }
    if (state.w <= 0.0) { return; }
    // Runge-Kutta d'ordre 2 (point milieu)
    let u = velocity(state.xyz + 0.5 * advance * velocity(state.xyz));
    let p = state.xyz + advance * u;
    let speed = length(u);
    let inside = all(p > vis.domain_min.xyz) && all(p < vis.domain_max.xyz);
    let near_body = all(p > vis.body_min.xyz) && all(p < vis.body_max.xyz);
    // Vitesse nulle dans la boîte de l'objet : la particule est entrée dans la paroi.
    let alive = inside && is_finite(speed) && !(near_body && speed < 0.015);
    particles[i] = select(vec4<f32>(0.0), vec4<f32>(p, 1.0 + speed), alive);
}
