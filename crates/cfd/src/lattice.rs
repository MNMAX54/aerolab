//! Réseau D3Q27 : poids, et génération des fragments WGSL communs à tous les noyaux.
//!
//! Collision « cumulants, taux unité » (Geier et al., 2015) : les moments centraux d'ordre 2 relaxent vers l'équilibre, ceux
//! d'ordre supérieur prennent directement la valeur d'une gaussienne de même covariance. L'état après collision ne dépend donc que
//! de la densité, de la vitesse et de six moments d'ordre 2 ; c'est ce qui rend simple le raccord entre grilles emboîtées.
//!
//! Les populations sont stockées en écart au repos, `g_i = f_i - w_i`, pour ne pas perdre de précision en f32.

use aero_geom::DIRS;
use std::fmt::Write;

/// Poids D3Q27 selon |c|² : 8/27, 2/27, 1/54, 1/216.
pub const fn weight(i: usize) -> f64 {
    let c = DIRS[i];
    match c[0] * c[0] + c[1] * c[1] + c[2] * c[2] {
        0 => 8.0 / 27.0,
        1 => 2.0 / 27.0,
        2 => 1.0 / 54.0,
        _ => 1.0 / 216.0,
    }
}

pub const fn opposite(i: usize) -> usize {
    26 - i
}

/// Expression WGSL du décalage d'index `base + sign * c_i` avec les pas `sx`, `sy`, `sz`.
pub fn neighbour(base: &str, i: usize, sign: i32) -> String {
    let mut s = base.to_string();
    for (c, stride) in DIRS[i].iter().zip(["1u", "sy", "sz"]) {
        match c * sign {
            1 => write!(s, "+{stride}").unwrap(),
            -1 => write!(s, "-{stride}").unwrap(),
            _ => {}
        }
    }
    s
}

/// `f0..f26` -> `dr`, `rho`, `ir`, `u` et les écarts à l'équilibre des moments centraux d'ordre 2 `cxx..cyz`
/// (partie `rho/3` soustraite).
pub fn moments() -> String {
    let mut s = String::new();
    for z in 0..3 {
        for y in 0..3 {
            let b = 3 * y + 9 * z;
            writeln!(s, "let p{y}{z}=f{}+f{b}; let d{y}{z}=f{}-f{b}; let t{y}{z}=p{y}{z}+f{};", b + 2, b + 2, b + 1).unwrap();
        }
        writeln!(
            s,
            "let a{z}=t0{z}+t1{z}+t2{z}; let b{z}=t2{z}-t0{z}; let e{z}=t2{z}+t0{z}; let g{z}=d0{z}+d1{z}+d2{z}; let h{z}=d2{z}-d0{z}; let l{z}=p0{z}+p1{z}+p2{z};"
        )
        .unwrap();
    }
    s + "let dr=clamp(a0+a1+a2, -0.4, 0.4); let rho=1.0+dr; let ir=1.0/rho;
let u=bounded(vec3<f32>(g0+g1+g2, b0+b1+b2, a2-a0)*ir);
let cxx=l0+l1+l2-rho*u.x*u.x-dr/3.0; let cyy=e0+e1+e2-rho*u.y*u.y-dr/3.0; let czz=a2+a0-rho*u.z*u.z-dr/3.0;
let cxy=h0+h1+h2-rho*u.x*u.y; let cxz=g2-g0-rho*u.x*u.z; let cyz=b2-b0-rho*u.y*u.z;
"
}

/// Relaxation des moments d'ordre 2 avec le taux `om` (viscosité de volume : taux 1), corrections d'invariance galiléenne comprises
/// (Geier et al. 2015, éq. 58 à 63). Produit `ax ay az` (écarts à 1/3) et `pxy pxz pyz` après collision.
pub const RELAX: &str = "let trc=cxx+cyy+czz;
let dux=-0.5*ir*(om*(2.0*cxx-cyy-czz)+trc); let dvy=dux+1.5*om*ir*(cxx-cyy); let dwz=dux+1.5*om*ir*(cxx-czz);
let gx=u.x*u.x*dux; let gy=u.y*u.y*dvy; let gz=u.z*u.z*dwz; let cf=3.0*rho*(1.0-0.5*om);
let r1=(1.0-om)*(cxx-cyy)-cf*(gx-gy); let r2=(1.0-om)*(cxx-czz)-cf*(gx-gz); let r3=dr-1.5*rho*(gx+gy+gz);
let ax=(r3+r1+r2)/3.0; let ay=ax-r1; let az=ax-r2; let pxy=(1.0-om)*cxy; let pxz=(1.0-om)*cxz; let pyz=(1.0-om)*cyz;
";

/// Une ligne de trois populations à partir de trois moments centraux 1D ; `k0` = constante de repos (conditionnement).
fn backward(s: &mut String, k0: f64, m: [&str; 3], u: &str, out: [String; 3]) {
    let [d0, k1, d2] = m;
    let [a, b, c] = out;
    writeln!(
        s,
        "let {a}c={d0}+{k0:.12}; let {a}s={d2}+{a}c*{u}*{u}; let {a}t=2.0*{k1}*{u}; let {a}o={a}c*{u}+{k1}; let {a}=0.5*({a}s+{a}t-{a}o); let {b}={d0}-{a}s-{a}t; let {c}=0.5*({a}s+{a}t+{a}o);"
    )
    .unwrap();
}

/// Populations après collision à partir de `dr, u, ax, ay, az, pxy, pxz, pyz`, écrites par `store(i, expression)`.
pub fn reconstruct(store: impl Fn(usize, &str) -> String) -> String {
    let mut s = String::from(
        "let qr=1.0+dr; let qi=1.0/qr; let hx=1.0/3.0+ax; let hy=1.0/3.0+ay; let hz=1.0/3.0+az;
let k220=((ax+ay)/3.0+ax*ay+2.0*pxy*pxy-dr/9.0)*qi; let k202=((ax+az)/3.0+ax*az+2.0*pxz*pxz-dr/9.0)*qi; let k022=((ay+az)/3.0+ay*az+2.0*pyz*pyz-dr/9.0)*qi;
let k211=(hx*pyz+2.0*pxy*pxz)*qi; let k121=(hy*pxz+2.0*pxy*pyz)*qi; let k112=(hz*pxy+2.0*pxz*pyz)*qi;
let k222=(hx*hy*hz+2.0*(hx*pyz*pyz+hy*pxz*pxz+hz*pxy*pxy)+8.0*pxy*pxz*pyz-qr*qr/27.0)*qi*qi;
",
    );
    let central = |a: usize, b: usize, c: usize| match (a, b, c) {
        (0, 0, 0) => "dr",
        (2, 0, 0) => "ax",
        (0, 2, 0) => "ay",
        (0, 0, 2) => "az",
        (1, 1, 0) => "pxy",
        (1, 0, 1) => "pxz",
        (0, 1, 1) => "pyz",
        (2, 2, 0) => "k220",
        (2, 0, 2) => "k202",
        (0, 2, 2) => "k022",
        (2, 1, 1) => "k211",
        (1, 2, 1) => "k121",
        (1, 1, 2) => "k112",
        (2, 2, 2) => "k222",
        _ => "0.0",
    };
    let rest = [1.0, 0.0, 1.0 / 3.0];
    let w1 = [1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0];
    for a in 0..3 {
        for b in 0..3 {
            let m = [central(a, b, 0), central(a, b, 1), central(a, b, 2)];
            backward(&mut s, rest[a] * rest[b], m, "u.z", [0, 1, 2].map(|z| format!("z{a}{b}{z}")));
        }
    }
    for (a, ra) in rest.iter().enumerate() {
        for (z, wz) in w1.iter().enumerate() {
            let m = [0, 1, 2].map(|b| format!("z{a}{b}{z}"));
            backward(&mut s, ra * wz, [&m[0], &m[1], &m[2]], "u.y", [0, 1, 2].map(|y| format!("y{a}{y}{z}")));
        }
    }
    for z in 0..3 {
        for y in 0..3 {
            let m = [0, 1, 2].map(|a| format!("y{a}{y}{z}"));
            backward(&mut s, w1[y] * w1[z], [&m[0], &m[1], &m[2]], "u.x", [0, 1, 2].map(|x| format!("n{}", x + 3 * y + 9 * z)));
        }
    }
    for i in 0..27 {
        s += &store(i, &format!("n{i}"));
        s.push('\n');
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_are_isotropic() {
        let sum = |f: &dyn Fn([f64; 3]) -> f64| (0..27).map(|i| weight(i) * f(DIRS[i].map(f64::from))).sum::<f64>();
        assert!((sum(&|_| 1.0) - 1.0).abs() < 1e-15);
        assert!((sum(&|c| c[0] * c[0]) - 1.0 / 3.0).abs() < 1e-15);
        assert!((sum(&|c| c[0] * c[0] * c[1] * c[1]) - 1.0 / 9.0).abs() < 1e-15);
        assert!((0..27).all(|i| DIRS[opposite(i)] == DIRS[i].map(|c| -c)));
    }
}
