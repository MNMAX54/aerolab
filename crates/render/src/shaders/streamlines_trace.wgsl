// Position en xyz ; w = vitesse (en multiples de V). La ligne arrêtée répète son dernier point.
@group(2) @binding(2) var<storage, read_write> path: array<vec4<f32>>;

const STOP: f32 = 0.02;

fn heading(p: vec3<f32>) -> vec3<f32> {
    let u = flow_at(p).xyz;
    return u / max(length(u), STOP);
}
fn inside(p: vec3<f32>) -> bool {
    return all(p > vis.domain_min.xyz) && all(p < vis.domain_max.xyz);
}

@compute @workgroup_size(16)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    if (id.x >= params.lines) { return; }
    var p = seeds[id.x].xyz;
    var speed = length(flow_at(p).xyz);
    var alive = is_finite(speed) && speed > STOP;
    speed = select(0.0, speed, alive);
    let h = params.step;
    for (var k = 0u; k < params.points; k++) {
        path[id.x * params.points + k] = vec4<f32>(p, speed);
        if (!alive) { continue; }
        let k1 = heading(p);
        let k2 = heading(p + 0.5 * h * k1);
        let k3 = heading(p + 0.5 * h * k2);
        let k4 = heading(p + h * k3);
        let next = p + h / 6.0 * (k1 + 2.0 * (k2 + k3) + k4);
        let s = length(flow_at(next).xyz);
        alive = is_finite(s) && s > STOP && inside(next);
        if (alive) { p = next; speed = s; }
    }
}
