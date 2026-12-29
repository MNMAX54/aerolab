        // hors équilibre après collision : -(2/3) rho (tau - 1) S, avec S déviateur du taux de déformation
        let tr = (gx.x + gy.y + gz.z) / 3.0;
        let sd = vec3<f32>(gx.x, gy.y, gz.z) - vec3<f32>(tr);
        let so = 0.5 * vec3<f32>(gx.y + gy.x, gx.z + gz.x, gy.z + gz.y);
        let tau = lv_tau0 + 3.0 * lv_smag2 * sqrt(2.0 * dot(sd, sd) + 4.0 * dot(so, so));
        let kn = -(2.0 / 3.0) * (1.0 + dr) * (tau - 1.0);
        let ax = dr / 3.0 + kn * sd.x; let ay = dr / 3.0 + kn * sd.y; let az = dr / 3.0 + kn * sd.z;
        let pxy = kn * so.x; let pxz = kn * so.y; let pyz = kn * so.z;
