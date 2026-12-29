// Moyennes et réductions. Un seul fichier, trois points d'entrée ; chacun n'utilise que ses propres liaisons.
struct Acc { force: vec4<f32>, shear: vec4<f32> }
struct Run { weight: f32, accumulate: f32, slot: u32 }
var<immediate> run: Run;

@group(0) @binding(0) var<storage, read> m: array<vec4<f32>>;
@group(0) @binding(1) var<storage, read_write> mean: array<vec4<f32>>;
@compute @workgroup_size(256)
fn average(@builtin(global_invocation_id) q: vec3<u32>, @builtin(num_workgroups) g: vec3<u32>) {
    let i = q.x + q.y * g.x * 256u;
    if (i >= arrayLength(&m)) { return; }
    mean[i] += (m[i] - mean[i]) * run.weight;
}

// Efforts : `acc` (depuis le dernier échantillon) -> sommes partielles de 64 cellules -> un résultat ; cumul long pour les charges.
@group(0) @binding(0) var<storage, read_write> acc: array<Acc>;
@group(0) @binding(1) var<storage, read_write> long: array<Acc>;
@group(0) @binding(2) var<storage, read> arms: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read_write> partial: array<array<vec4<f32>, 3>>;
@group(0) @binding(4) var<storage, read_write> result: array<array<vec4<f32>, 3>>;
@compute @workgroup_size(64)
fn gather(@builtin(global_invocation_id) q: vec3<u32>) {
    if (q.x >= arrayLength(&partial)) { return; }
    var force = vec4<f32>(0.0); var moment = vec4<f32>(0.0); var shear = vec4<f32>(0.0);
    let last = min(64u * q.x + 64u, arrayLength(&arms));
    for (var i = 64u * q.x; i < last; i++) {
        let a = acc[i];
        force += a.force; shear += a.shear; moment += vec4<f32>(cross(arms[i].xyz, a.force.xyz), 0.0);
        if (run.accumulate > 0.0) { long[i].force += a.force; long[i].shear += a.shear; }
        acc[i] = Acc(vec4<f32>(0.0), vec4<f32>(0.0));
    }
    partial[q.x] = array<vec4<f32>, 3>(force, moment, shear);
}
@compute @workgroup_size(1)
fn total() {
    var s = array<vec4<f32>, 3>();
    for (var i = 0u; i < arrayLength(&partial); i++) { for (var k = 0; k < 3; k++) { s[k] += partial[i][k]; } }
    result[run.slot] = s;
}
