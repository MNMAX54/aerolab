// Fumée : chaque buse émet des particules à intervalle régulier ; reliées dans l'ordre d'émission, elles forment une ligne
// d'émission (streakline), comme les filets d'un peigne en soufflerie.

struct SmokeParams {
    // avance d'une particule à la vitesse V pendant ce pas, puis avance déjà faite par la particule qui vient de naître, m
    step: f32,
    birth: f32,
    // longueur d'un segment non étiré, m
    rest: f32,
    opacity: f32,
    // rang de la plus jeune particule dans l'anneau ; 1 si elle naît à ce pas
    head: u32,
    born: u32,
    ring: u32,
    nozzles: u32,
    // 1 = couleur selon la vitesse
    colored: u32,
}
@group(2) @binding(0) var<uniform> smoke: SmokeParams;
@group(2) @binding(1) var<storage, read> nozzles: array<vec4<f32>>;
