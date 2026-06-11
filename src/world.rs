use crate::math::{fbm, lerpf, rightv, v3, Rng, Vec3};
use crate::mesh::{mat, mat_e, Material, MeshBuf};
use crate::network::Network;

pub const WATER_Y: f32 = 0.8;
pub const MAP_EXTENT: f32 = 1400.0;

pub const KIND_CAR: usize = 0;
pub const KIND_LAMP: usize = 1;
pub const KIND_BEACON: usize = 2;
pub const KIND_CLOUD: usize = 3;
pub const KIND_PERSON: usize = 4;
pub const KIND_SHADOW: usize = 5;

pub struct World {
    pub static_mesh: MeshBuf,
    pub dyn_mesh: MeshBuf,
    /// (first_index, index_count) per dynamic mesh kind, flattened
    pub kinds: Vec<u32>,
    /// first index of the water grid within static_mesh (drawn with its own
    /// animated shader; excluded from the shadow pass)
    pub water_idx_start: u32,
    pub map_pts: Vec<f32>,
    pub map_stn: Vec<f32>,
    pub names: Vec<u8>,
    pub clouds: Vec<(Vec3, Vec3)>,
}

struct Terrain {
    seed: u32,
    /// (x, z, radius, target_h) flattened plateaus for districts
    centers: Vec<(f32, f32, f32, f32)>,
    /// (x, z, y) samples along every track edge, for corridor carving
    track: Vec<(f32, f32, f32)>,
}

impl Terrain {
    fn h(&self, x: f32, z: f32) -> f32 {
        let mut h = fbm(x * 0.0011, z * 0.0011, self.seed, 4) * 30.0 - 7.5;
        // park hill inside the loop
        let dh = ((x + 430.0) * (x + 430.0) + (z + 190.0) * (z + 190.0)) / (190.0 * 190.0);
        h += 30.0 * (-dh).exp();
        // river winding west-east through the middle
        let zr = 60.0 * (x * 0.003).sin() + 25.0 * (x * 0.0011 + 2.0).sin();
        let dr = (z - zr) / 95.0;
        h -= 15.0 * (-dr * dr).exp();
        // bay in the east
        let bx = (x - 1050.0) / 300.0;
        let bz = (z + 60.0) / 280.0;
        h -= 26.0 * (-(bx * bx + bz * bz)).exp();
        // district plateaus
        for &(cx, cz, r, th) in &self.centers {
            let d2 = ((x - cx) * (x - cx) + (z - cz) * (z - cz)) / (r * r);
            let w = (-d2 * d2).exp();
            h = lerpf(h, th, w * 0.92);
        }
        // keep terrain clear of the viaduct deck
        let mut cap = f32::MAX;
        for &(tx, tz, ty) in &self.track {
            let dx = x - tx;
            let dz = z - tz;
            let d2 = dx * dx + dz * dz;
            if d2 < 110.0 * 110.0 {
                let c = (ty - 5.0) + 0.30 * d2.sqrt();
                if c < cap {
                    cap = c;
                }
            }
        }
        h.min(cap).max(-9.0)
    }

    fn track_dist(&self, x: f32, z: f32) -> f32 {
        let mut best = f32::MAX;
        for &(tx, tz, _) in &self.track {
            let dx = x - tx;
            let dz = z - tz;
            let d2 = dx * dx + dz * dz;
            if d2 < best {
                best = d2;
            }
        }
        best.sqrt()
    }
}

pub fn build(net: &Network, seed: u32) -> World {
    let mut rng = Rng::new(seed ^ 0x9e37_79b9);
    let mut sm = MeshBuf::default();

    // ---- gather track samples & district centers ----
    let mut track = Vec::new();
    for e in &net.edges {
        let mut s = 0.0;
        while s < e.path.len {
            let (p, _) = e.path.at(s);
            track.push((p.x, p.z, p.y));
            s += 8.0;
        }
    }

    let mut centers = Vec::new();
    let mut stn_ground: Vec<Vec3> = Vec::new();
    for st in &net.stations {
        let (p, _) = net.edges[st.edge].path.at(st.s_center);
        stn_ground.push(p);
        centers.push((p.x, p.z, 220.0, 2.6));
    }
    let stadium_c = v3(300.0, 0.0, -650.0);
    centers.push((stadium_c.x, stadium_c.z, 170.0, 2.8));

    let terr = Terrain { seed, centers, track };

    // ---- terrain grid ----
    let n = 100usize;
    let cell = MAP_EXTENT * 2.0 / n as f32;
    let mut hs = vec![0.0f32; (n + 1) * (n + 1)];
    for j in 0..=n {
        for i in 0..=n {
            let x = -MAP_EXTENT + i as f32 * cell;
            let z = -MAP_EXTENT + j as f32 * cell;
            hs[j * (n + 1) + i] = terr.h(x, z);
        }
    }
    for j in 0..n {
        for i in 0..n {
            let x0 = -MAP_EXTENT + i as f32 * cell;
            let z0 = -MAP_EXTENT + j as f32 * cell;
            let h00 = hs[j * (n + 1) + i];
            let h10 = hs[j * (n + 1) + i + 1];
            let h11 = hs[(j + 1) * (n + 1) + i + 1];
            let h01 = hs[(j + 1) * (n + 1) + i];
            let avg = (h00 + h10 + h11 + h01) * 0.25;
            let slope = ((h00 - h11).abs() + (h10 - h01).abs()) / cell;
            let jit = value_jit(i as u32, j as u32, seed);
            let m = if avg < WATER_Y + 0.7 {
                mat(0.78 + jit * 0.04, 0.71, 0.52)
            } else if slope > 0.55 {
                mat(0.52 + jit * 0.05, 0.50 + jit * 0.05, 0.47)
            } else if avg > 19.0 {
                mat(0.55 + jit * 0.06, 0.58, 0.46)
            } else {
                mat(0.42 + jit * 0.07, 0.60 + jit * 0.06, 0.34)
            };
            sm.quad(
                v3(x0, h00, z0),
                v3(x0, h01, z0 + cell),
                v3(x0 + cell, h11, z0 + cell),
                v3(x0 + cell, h10, z0),
                m,
            );
        }
    }

    // (water is appended last so it can be drawn with its own shader)

    // ---- track viaduct ----
    for ed in &net.edges {
        let p = &ed.path;
        let l = p.len;
        // deck slab, ballast, parapets
        sm.strip(p, 0.0, l, 7.0, -3.3, 3.3, -1.4, 0.0, mat(0.70, 0.69, 0.67));
        sm.strip(p, 0.0, l, 7.0, -2.2, 2.2, 0.0, 0.22, mat(0.45, 0.42, 0.40));
        sm.strip(p, 0.0, l, 7.0, -3.3, -3.05, 0.0, 0.95, mat(0.76, 0.75, 0.73));
        sm.strip(p, 0.0, l, 7.0, 3.05, 3.3, 0.0, 0.95, mat(0.76, 0.75, 0.73));
        // rails
        sm.strip(p, 0.0, l, 3.5, -0.77, -0.67, 0.25, 0.45, mat(0.75, 0.78, 0.82));
        sm.strip(p, 0.0, l, 3.5, 0.67, 0.77, 0.25, 0.45, mat(0.75, 0.78, 0.82));
        // overhead contact wire
        sm.strip(p, 0.0, l, 6.0, -0.035, 0.035, 5.18, 5.24, mat(0.22, 0.22, 0.24));
        // sleepers (top faces only)
        let mut s = 0.0;
        while s < l {
            let (pp, t) = p.at(s);
            let r = rightv(t);
            let a = pp + r * -1.15 + v3(0.0, 0.24, 0.0);
            let b = pp + r * 1.15 + v3(0.0, 0.24, 0.0);
            let f = t * 0.14;
            sm.quad(a - f, a + f, b + f, b - f, mat(0.35, 0.30, 0.26));
            s += 1.7;
        }
        // pylons
        let mut s = 4.0;
        while s < l {
            let (pp, t) = p.at(s);
            let g = terr.h(pp.x, pp.z).min(pp.y - 3.0);
            let top = pp.y - 1.5;
            let hh = (top - g + 1.0) * 0.5;
            sm.boxx(
                v3(pp.x, top - hh, pp.z),
                v3(1.05, hh, 1.05),
                0.0,
                mat(0.72, 0.70, 0.68),
            );
            let yaw = t.x.atan2(t.z);
            sm.boxx(v3(pp.x, top, pp.z), v3(3.1, 0.28, 1.3), yaw, mat(0.68, 0.66, 0.64));
            s += 30.0;
        }
        // catenary masts with cantilever arms over the track
        let mut s = 13.0;
        while s < l {
            let (pp, t) = p.at(s);
            let r = rightv(t);
            let base = pp - r * 2.95;
            let mast = mat(0.30, 0.32, 0.36);
            sm.boxx(v3(base.x, pp.y + 2.7, base.z), v3(0.07, 2.7, 0.07), 0.0, mast);
            let arm_c = pp - r * 1.45 + v3(0.0, 5.32, 0.0);
            let yaw = r.x.atan2(r.z);
            sm.boxx(v3(arm_c.x, arm_c.y, arm_c.z), v3(0.05, 0.05, 1.55), yaw, mast);
            s += 32.0;
        }
    }

    // ---- station platforms ----
    for st in &net.stations {
        let p = &net.edges[st.edge].path;
        let (s0, s1) = (st.s_center - 36.0, st.s_center + 36.0);
        sm.strip(p, s0, s1, 6.0, 1.85, 7.0, -2.2, 0.85, mat(0.80, 0.78, 0.74));
        sm.strip(p, s0, s1, 6.0, 2.05, 2.32, 0.85, 0.90, mat_e(0.80, 0.66, 0.22, 0.2));
        sm.strip(p, s0, s1, 6.0, 2.8, 7.4, 5.25, 5.45, mat(0.42, 0.47, 0.54));
        // lit strip under the canopy
        sm.strip(p, s0, s1, 8.0, 3.6, 6.6, 5.16, 5.21, mat_e(1.0, 0.93, 0.78, 0.85));
        // roof columns + a lit sign board
        let mut s = s0 + 6.0;
        while s < s1 {
            let (pp, t) = p.at(s);
            let r = rightv(t);
            let base = pp + r * 5.4;
            sm.boxx(v3(base.x, pp.y + 2.7, base.z), v3(0.16, 1.9, 0.16), 0.0, mat(0.45, 0.47, 0.5));
            s += 12.0;
        }
        let (pc, tc) = p.at(st.s_center);
        let rc = rightv(tc);
        let sign = pc + rc * 6.6 + v3(0.0, 3.6, 0.0);
        let yaw = tc.x.atan2(tc.z);
        sm.boxx(sign, v3(0.18, 0.5, 2.6), yaw, mat_e(0.20, 0.45, 0.75, 0.8));
        // benches + a glowing vending machine
        for ds in [-22.0f32, -8.0, 8.0, 22.0] {
            let (bp, bt) = p.at(st.s_center + ds);
            let br = rightv(bt);
            let byaw = bt.x.atan2(bt.z);
            let bc = bp + br * 5.6 + v3(0.0, 0.85, 0.0);
            sm.boxx(v3(bc.x, bc.y + 0.42, bc.z), v3(0.35, 0.06, 1.5), byaw, mat(0.55, 0.40, 0.28));
            sm.boxx(v3(bc.x, bc.y + 0.2, bc.z), v3(0.28, 0.2, 1.3), byaw, mat(0.35, 0.36, 0.4));
        }
        let (vp, vt) = p.at(st.s_center + 30.0);
        let vr = rightv(vt);
        let vc = vp + vr * 6.3 + v3(0.0, 0.85, 0.0);
        sm.boxx(v3(vc.x, vc.y + 0.95, vc.z), v3(0.5, 0.95, 0.4), vt.x.atan2(vt.z), mat_e(0.85, 0.3, 0.25, 0.5));
    }

    // ---- signal poles & heads ----
    for sig in &net.signals {
        let p = &net.edges[sig.edge].path;
        let (pp, t) = p.at((sig.s + 3.0).min(p.len - 2.0));
        let r = rightv(t);
        let base = pp - r * 3.1;
        sm.boxx(v3(base.x, pp.y + 1.55, base.z), v3(0.09, 1.55, 0.09), 0.0, mat(0.25, 0.26, 0.28));
        let yaw = t.x.atan2(t.z);
        sm.boxx(v3(base.x, pp.y + 3.3, base.z), v3(0.24, 0.5, 0.2), yaw, mat(0.12, 0.12, 0.14));
    }

    // ---- city districts ----
    let palettes: [(Material, f32, f32); 8] = [
        (mat(0.85, 0.83, 0.80), 10.0, 42.0), // Old Town - actually set per station below
        (mat(0.82, 0.74, 0.62), 8.0, 20.0),
        (mat(0.62, 0.44, 0.38), 8.0, 18.0),
        (mat(0.47, 0.52, 0.60), 14.0, 48.0),
        (mat(0.58, 0.63, 0.64), 10.0, 30.0),
        (mat(0.78, 0.70, 0.58), 8.0, 24.0),
        (mat(0.70, 0.72, 0.74), 12.0, 36.0),
        (mat(0.66, 0.58, 0.52), 8.0, 22.0),
    ];
    for (si, st) in net.stations.iter().enumerate() {
        let c = stn_ground[si];
        let (hmin, hmax, radius) = match st.name {
            "Central" => (16.0, 58.0, 230.0),
            "Old Town" => (7.0, 14.0, 200.0),
            "Harbor" => (7.0, 16.0, 130.0),
            _ => (8.0, 26.0, 190.0),
        };
        // streets: terrain-following dark strips along the district grid
        let steps = (radius / 52.0) as i32;
        let road = mat(0.30, 0.30, 0.33);
        for gi in -steps..=steps {
            for axis in 0..2 {
                let mut prev: Option<(Vec3, Vec3)> = None;
                let mut d = -radius;
                while d <= radius {
                    let (x, z) = if axis == 0 {
                        (c.x + d, c.z + gi as f32 * 52.0 + 26.0)
                    } else {
                        (c.x + gi as f32 * 52.0 + 26.0, c.z + d)
                    };
                    let g = terr.h(x, z);
                    let ok = g > WATER_Y + 0.8
                        && terr.track_dist(x, z) > 12.0
                        && (d * d + (gi as f32 * 52.0).powi(2)).sqrt() < radius;
                    let (w0, w1) = if axis == 0 {
                        (v3(x, g + 0.12, z - 3.2), v3(x, g + 0.12, z + 3.2))
                    } else {
                        (v3(x - 3.2, g + 0.12, z), v3(x + 3.2, g + 0.12, z))
                    };
                    if ok {
                        if let Some((p0, p1)) = prev {
                            sm.quad(p0, p1, w1, w0, road);
                        }
                        prev = Some((w0, w1));
                        // streetlights (warm heads glow after dark)
                        if (d / 26.0).rem_euclid(4.0) < 0.5 && gi.rem_euclid(2) == 0 {
                            let lp = if axis == 0 { v3(x, g, z + 4.0) } else { v3(x + 4.0, g, z) };
                            sm.boxx(lp + v3(0.0, 2.4, 0.0), v3(0.08, 2.4, 0.08), 0.0, mat(0.35, 0.36, 0.4));
                            sm.boxx(lp + v3(0.0, 4.85, 0.0), v3(0.3, 0.12, 0.18), 0.0, mat_e(1.0, 0.85, 0.55, 0.9));
                        }
                    } else {
                        prev = None;
                    }
                    d += 26.0;
                }
            }
        }
        for gz in -steps..=steps {
            for gx in -steps..=steps {
                let x = c.x + gx as f32 * 52.0 + rng.range(-9.0, 9.0);
                let z = c.z + gz as f32 * 52.0 + rng.range(-9.0, 9.0);
                let d = ((x - c.x).powi(2) + (z - c.z).powi(2)).sqrt();
                if d > radius || rng.f() < 0.28 + d / radius * 0.5 {
                    continue;
                }
                if x.abs() > MAP_EXTENT - 60.0 || z.abs() > MAP_EXTENT - 60.0 {
                    continue;
                }
                let g = terr.h(x, z);
                if g < WATER_Y + 0.9 || g > 17.0 {
                    continue;
                }
                if terr.track_dist(x, z) < 18.0 {
                    continue;
                }
                let falloff = 1.0 - d / radius;
                let h = rng.range(hmin, hmin + (hmax - hmin) * (0.25 + 0.75 * falloff));
                let wx = rng.range(8.0, 15.0);
                let wz = rng.range(8.0, 15.0);
                let pal = palettes[(rng.next_u32() as usize) % palettes.len()].0;
                let yaw = rng.range(-0.07, 0.07);
                building(&mut sm, &mut rng, v3(x, g, z), wx, wz, h, yaw, pal);
            }
        }
    }

    // ---- stadium ----
    {
        let g = terr.h(stadium_c.x, stadium_c.z);
        let c = v3(stadium_c.x, g, stadium_c.z);
        sm.quad(
            c + v3(-62.0, 0.4, -42.0),
            c + v3(-62.0, 0.4, 42.0),
            c + v3(62.0, 0.4, 42.0),
            c + v3(62.0, 0.4, -42.0),
            mat(0.30, 0.55, 0.28),
        );
        let segs = 26;
        for i in 0..segs {
            let a = i as f32 / segs as f32 * std::f32::consts::TAU;
            let px = c.x + 85.0 * a.cos();
            let pz = c.z + 62.0 * a.sin();
            let h = 6.0 + 4.0 * a.cos().abs();
            // box z-axis along the ellipse tangent
            let yaw = (-85.0 * a.sin()).atan2(62.0 * a.cos());
            sm.boxx(v3(px, g + h, pz), v3(9.5, h, 4.0), yaw, mat(0.82, 0.81, 0.79));
        }
        for (dx, dz) in [(-70.0, -50.0), (70.0, -50.0), (-70.0, 50.0), (70.0, 50.0)] {
            sm.boxx(v3(c.x + dx, g + 13.0, c.z + dz), v3(0.3, 13.0, 0.3), 0.0, mat(0.4, 0.4, 0.42));
            sm.boxx(v3(c.x + dx, g + 26.5, c.z + dz), v3(1.6, 0.6, 0.5), 0.0, mat_e(1.0, 0.98, 0.9, 1.5));
        }
    }

    // ---- harbor props ----
    {
        let quay = v3(905.0, WATER_Y + 0.9, -120.0);
        sm.boxx(quay, v3(60.0, 1.7, 75.0), 0.0, mat(0.62, 0.61, 0.60));
        for (ox, oz) in [(-25.0, -40.0), (-25.0, 30.0)] {
            let b = quay + v3(ox, 0.0, oz);
            sm.boxx(b + v3(0.0, 9.0, 0.0), v3(1.4, 8.0, 1.4), 0.0, mat(0.85, 0.30, 0.20));
            sm.boxx(b + v3(-9.0, 17.5, 0.0), v3(11.0, 0.7, 1.0), 0.0, mat(0.85, 0.30, 0.20));
            sm.boxx(b + v3(0.0, 19.2, 0.0), v3(1.8, 1.0, 1.8), 0.0, mat(0.75, 0.72, 0.70));
        }
        let cols = [mat(0.75, 0.25, 0.2), mat(0.2, 0.4, 0.65), mat(0.85, 0.55, 0.15), mat(0.3, 0.55, 0.35)];
        for i in 0..10 {
            let x = quay.x + rng.range(-40.0, 45.0);
            let z = quay.z + rng.range(-60.0, 60.0);
            let st = 1 + (rng.next_u32() % 3) as i32;
            for k in 0..st {
                sm.boxx(v3(x, quay.y + 1.7 + 1.25 + k as f32 * 2.5, z), v3(3.1, 1.25, 1.3), (i as f32) * 0.1, *rng.pick(&cols));
            }
        }
        for (bx, bz, yaw) in [(1020.0, -40.0, 0.5), (1060.0, -160.0, 2.2), (980.0, -250.0, 1.2)] {
            let b = v3(bx, WATER_Y, bz);
            sm.boxx(b + v3(0.0, 1.0, 0.0), v3(3.0, 1.0, 9.5), yaw, mat(0.92, 0.92, 0.94));
            sm.boxx(b + v3(0.0, 2.6, -2.0), v3(2.2, 0.9, 3.0), yaw, mat(0.25, 0.35, 0.5));
        }
    }

    // ---- trees ----
    for attempt in 0..1100 {
        let (x, z) = if attempt < 350 {
            (rng.range(-700.0, -160.0), rng.range(-420.0, 40.0))
        } else {
            (rng.range(-MAP_EXTENT + 80.0, MAP_EXTENT - 80.0), rng.range(-MAP_EXTENT + 80.0, MAP_EXTENT - 80.0))
        };
        let g = terr.h(x, z);
        if g < WATER_Y + 0.9 {
            continue;
        }
        let mut near_city = false;
        for &(cx, cz, r, _) in &terr.centers {
            if ((x - cx).powi(2) + (z - cz).powi(2)).sqrt() < r * 0.55 {
                near_city = true;
                break;
            }
        }
        if near_city || terr.track_dist(x, z) < 14.0 {
            continue;
        }
        let scale = rng.range(0.8, 1.6);
        let p = v3(x, g - 0.3, z);
        sm.boxx(p + v3(0.0, 1.2 * scale, 0.0), v3(0.3, 1.2 * scale, 0.3), 0.0, mat(0.42, 0.32, 0.24));
        if g > 12.0 || rng.f() < 0.35 {
            let green = mat(0.20 + rng.f() * 0.08, 0.42 + rng.f() * 0.1, 0.25);
            sm.pyramid(p + v3(0.0, 1.6 * scale, 0.0), 2.0 * scale, 3.6 * scale, rng.f(), green);
            sm.pyramid(p + v3(0.0, 3.4 * scale, 0.0), 1.4 * scale, 2.6 * scale, rng.f(), green);
        } else {
            let green = mat(0.30 + rng.f() * 0.12, 0.52 + rng.f() * 0.12, 0.27);
            sm.boxx(p + v3(0.0, 3.2 * scale, 0.0), v3(1.8 * scale, 1.5 * scale, 1.8 * scale), rng.f(), green);
            sm.boxx(p + v3(0.0, 4.0 * scale, 0.0), v3(1.2 * scale, 1.0 * scale, 1.2 * scale), rng.f() * 2.0, green);
        }
    }

    // ---- dynamic mesh kinds ----
    let mut dm = MeshBuf::default();
    let mut kinds = Vec::new();
    let mark = |dm: &MeshBuf, kinds: &mut Vec<u32>| kinds.push(dm.idx.len() as u32);

    // KIND_CAR
    mark(&dm, &mut kinds);
    build_car(&mut dm);
    kinds.push(dm.idx.len() as u32 - kinds[KIND_CAR * 2]);

    // KIND_LAMP
    mark(&dm, &mut kinds);
    dm.boxx(v3(0.0, 0.0, 0.0), v3(0.17, 0.17, 0.12), 0.0, mat_e(1.0, 1.0, 1.0, 1.0));
    kinds.push(dm.idx.len() as u32 - kinds[KIND_LAMP * 2]);

    // KIND_BEACON (octahedron-ish marker)
    mark(&dm, &mut kinds);
    dm.pyramid(v3(0.0, 0.0, 0.0), 1.0, 1.5, 0.0, mat_e(1.0, 1.0, 1.0, 1.0));
    dm.pyramid(v3(0.0, 0.0, 0.0), 1.0, -1.5, 0.0, mat_e(1.0, 1.0, 1.0, 1.0));
    kinds.push(dm.idx.len() as u32 - kinds[KIND_BEACON * 2]);

    // KIND_CLOUD
    mark(&dm, &mut kinds);
    let cw = mat_e(0.97, 0.97, 1.0, 0.30);
    dm.boxx(v3(0.0, 0.0, 0.0), v3(0.75, 0.42, 0.55), 0.0, cw);
    dm.boxx(v3(0.45, 0.10, 0.10), v3(0.45, 0.34, 0.40), 0.4, cw);
    dm.boxx(v3(-0.42, 0.06, -0.06), v3(0.48, 0.30, 0.38), -0.3, cw);
    kinds.push(dm.idx.len() as u32 - kinds[KIND_CLOUD * 2]);

    // KIND_PERSON
    mark(&dm, &mut kinds);
    build_person(&mut dm);
    kinds.push(dm.idx.len() as u32 - kinds[KIND_PERSON * 2]);

    // KIND_SHADOW (unit ground quad, drawn with the blend pipeline)
    mark(&dm, &mut kinds);
    dm.quad(
        v3(-1.0, 0.0, -1.0),
        v3(-1.0, 0.0, 1.0),
        v3(1.0, 0.0, 1.0),
        v3(1.0, 0.0, -1.0),
        mat(0.0, 0.0, 0.0),
    );
    kinds.push(dm.idx.len() as u32 - kinds[KIND_SHADOW * 2]);

    // ---- clouds ----
    let mut clouds = Vec::new();
    for _ in 0..14 {
        clouds.push((
            v3(rng.range(-1600.0, 1600.0), rng.range(150.0, 260.0), rng.range(-1400.0, 1400.0)),
            v3(rng.range(45.0, 110.0), rng.range(10.0, 22.0), rng.range(35.0, 70.0)),
        ));
    }

    // ---- water grid (appended last; animated in its own shader) ----
    let water_idx_start = sm.idx.len() as u32;
    {
        let e = MAP_EXTENT + 600.0;
        let n = 56;
        let cell = e * 2.0 / n as f32;
        let wm = mat(0.10, 0.27, 0.42);
        for j in 0..n {
            for i in 0..n {
                let x0 = -e + i as f32 * cell;
                let z0 = -e + j as f32 * cell;
                sm.quad(
                    v3(x0, WATER_Y, z0),
                    v3(x0, WATER_Y, z0 + cell),
                    v3(x0 + cell, WATER_Y, z0 + cell),
                    v3(x0 + cell, WATER_Y, z0),
                    wm,
                );
            }
        }
    }

    // ---- minimap data ----
    let mut map_pts = vec![net.edges.len() as f32];
    for ed in &net.edges {
        let count = (ed.path.len / 15.0) as usize + 2;
        map_pts.push(count as f32);
        for i in 0..count {
            let s = (i as f32 * 15.0).min(ed.path.len);
            let (p, _) = ed.path.at(s);
            map_pts.push(p.x);
            map_pts.push(p.z);
        }
    }
    let mut map_stn = Vec::new();
    let mut names = Vec::new();
    for (i, st) in net.stations.iter().enumerate() {
        let (p, _) = net.edges[st.edge].path.at(st.s_center);
        map_stn.push(p.x);
        map_stn.push(p.z);
        if i > 0 {
            names.push(b'\n');
        }
        names.extend_from_slice(st.name.as_bytes());
    }

    World {
        static_mesh: sm,
        dyn_mesh: dm,
        kinds,
        water_idx_start,
        map_pts,
        map_stn,
        names,
        clouds,
    }
}

fn value_jit(i: u32, j: u32, seed: u32) -> f32 {
    let mut h = i.wrapping_mul(747_796_405) ^ j.wrapping_mul(2_891_336_453) ^ seed;
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h >> 16) & 0xff) as f32 / 255.0
}

fn building(sm: &mut MeshBuf, rng: &mut Rng, base: Vec3, wx: f32, wz: f32, h: f32, yaw: f32, m: Material) {
    // some tall buildings get a podium + set-back tower silhouette
    let mut wx = wx;
    let mut wz = wz;
    if h > 24.0 && rng.f() < 0.45 {
        let ph = rng.range(5.0, 9.0);
        sm.boxx(base + v3(0.0, ph * 0.5, 0.0), v3(wx * 0.62, ph * 0.5, wz * 0.62), yaw, m);
        sm.boxx(base + v3(0.0, ph + 0.12, 0.0), v3(wx * 0.62 - 0.4, 0.12, wz * 0.62 - 0.4), yaw, mat(m.color[0] * 0.7, m.color[1] * 0.7, m.color[2] * 0.7));
        wx *= 0.78;
        wz *= 0.78;
    }
    sm.boxx(base + v3(0.0, h * 0.5, 0.0), v3(wx * 0.5, h * 0.5, wz * 0.5), yaw, m);
    // roof cap slightly darker + rooftop clutter
    let dark = mat(m.color[0] * 0.7, m.color[1] * 0.7, m.color[2] * 0.7);
    sm.boxx(base + v3(0.0, h + 0.15, 0.0), v3(wx * 0.5 - 0.4, 0.15, wz * 0.5 - 0.4), yaw, dark);
    if rng.f() < 0.6 {
        let bx = rng.range(-wx * 0.2, wx * 0.2);
        let bz = rng.range(-wz * 0.2, wz * 0.2);
        sm.boxx(base + v3(bx, h + 1.0, bz), v3(1.4, 1.0, 1.8), yaw, mat(0.5, 0.5, 0.52));
    }
    if h > 34.0 && rng.f() < 0.5 {
        sm.boxx(base + v3(0.0, h + 3.4, 0.0), v3(0.12, 3.4, 0.12), 0.0, mat(0.6, 0.6, 0.62));
        sm.boxx(base + v3(0.0, h + 6.9, 0.0), v3(0.3, 0.3, 0.3), 0.0, mat_e(1.0, 0.2, 0.2, 1.6));
    }
    // window bands every floor on all four sides; some lit, some dark
    let (s, co) = (yaw.sin(), yaw.cos());
    let rot = |x: f32, z: f32| v3(base.x + x * co - z * s, 0.0, base.z + x * s + z * co);
    let mut fy = base.y + 2.3;
    while fy < base.y + h - 1.6 {
        let lit = rng.f() < 0.55;
        let wm = if lit {
            // muted glass by day, warm glow at night (shader scales emissive)
            mat_e(0.62, 0.55, 0.42, 0.90)
        } else {
            mat_e(0.10, 0.13, 0.18, 0.0)
        };
        let hx = wx * 0.5 + 0.06;
        let hz = wz * 0.5 + 0.06;
        let ix = wx * 0.5 - 1.0;
        let iz = wz * 0.5 - 1.0;
        let y0 = fy;
        let y1 = fy + 1.15;
        let f = |p: Vec3, y: f32| v3(p.x, y, p.z);
        // +x / -x faces
        let (a, b) = (rot(hx, -iz), rot(hx, iz));
        sm.quad(f(a, y0), f(b, y0), f(b, y1), f(a, y1), wm);
        let (a, b) = (rot(-hx, iz), rot(-hx, -iz));
        sm.quad(f(a, y0), f(b, y0), f(b, y1), f(a, y1), wm);
        // +z / -z faces
        let (a, b) = (rot(ix, hz), rot(-ix, hz));
        sm.quad(f(a, y0), f(b, y0), f(b, y1), f(a, y1), wm);
        let (a, b) = (rot(-ix, -hz), rot(ix, -hz));
        sm.quad(f(a, y0), f(b, y0), f(b, y1), f(a, y1), wm);
        fy += 3.1;
    }
}

/// Metro car, local +z forward, origin at rail-top center. ~17m long.
fn build_car(dm: &mut MeshBuf) {
    let body = mat(0.96, 0.96, 0.97);
    let glass = mat_e(0.07, 0.10, 0.14, 0.45);
    let dark = mat(0.16, 0.17, 0.19);
    // bogies
    dm.boxx(v3(0.0, 0.45, -5.1), v3(1.0, 0.45, 1.6), 0.0, dark);
    dm.boxx(v3(0.0, 0.45, 5.1), v3(1.0, 0.45, 1.6), 0.0, dark);
    // under-skirt
    dm.boxx(v3(0.0, 0.85, 0.0), v3(1.2, 0.25, 7.8), 0.0, dark);
    // body shell
    dm.boxx(v3(0.0, 2.55, 0.0), v3(1.42, 1.55, 8.4), 0.0, body);
    // roof equipment
    dm.boxx(v3(0.0, 4.25, 0.0), v3(1.05, 0.17, 6.4), 0.0, mat(0.55, 0.57, 0.60));
    // side window bands
    for sx in [-1.0f32, 1.0] {
        let x = 1.43 * sx;
        dm.quad(
            v3(x, 2.55, -7.7 * sx),
            v3(x, 2.55, 7.7 * sx),
            v3(x, 3.6, 7.7 * sx),
            v3(x, 3.6, -7.7 * sx),
            glass,
        );
        // doors
        for dz in [-5.0f32, 0.0, 5.0] {
            dm.quad(
                v3(x, 1.05, dz - 0.75 * sx),
                v3(x, 1.05, dz + 0.75 * sx),
                v3(x, 3.5, dz + 0.75 * sx),
                v3(x, 3.5, dz - 0.75 * sx),
                mat(0.72, 0.76, 0.80),
            );
        }
        // livery stripe (white -> takes instance tint strongly)
        dm.quad(
            v3(x, 1.15, -8.3 * sx),
            v3(x, 1.15, 8.3 * sx),
            v3(x, 1.85, 8.3 * sx),
            v3(x, 1.85, -8.3 * sx),
            mat(1.0, 1.0, 1.0),
        );
    }
    // pantograph hint on the roof
    dm.boxx(v3(0.0, 4.55, -2.2), v3(0.07, 0.28, 0.5), 0.3, dark);
    dm.boxx(v3(0.0, 4.86, -2.2), v3(0.7, 0.04, 0.06), 0.0, dark);

    // tapered cab ends: slanted windshield, nose, destination display, lights
    for e in [-1.0f32, 1.0] {
        let q = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], m: Material, dm: &mut MeshBuf| {
            dm.quad(
                v3(a[0], a[1], a[2] * e),
                v3(b[0], b[1], b[2] * e),
                v3(c[0], c[1], c[2] * e),
                v3(d[0], d[1], d[2] * e),
                m,
            );
        };
        // slanted windshield (leans back toward the roof)
        q([-1.08, 2.3, 9.12], [1.08, 2.3, 9.12], [0.92, 3.92, 8.5], [-0.92, 3.92, 8.5], glass, dm);
        // lower front panel
        q([-1.15, 0.95, 9.12], [1.15, 0.95, 9.12], [1.08, 2.3, 9.12], [-1.08, 2.3, 9.12], body, dm);
        // nose underside taper
        q([-1.15, 0.95, 9.12], [-1.0, 0.6, 8.42], [1.0, 0.6, 8.42], [1.15, 0.95, 9.12], dark, dm);
        // roof closure above windshield
        q([-0.92, 3.92, 8.5], [0.92, 3.92, 8.5], [1.0, 4.1, 8.4], [-1.0, 4.1, 8.4], body, dm);
        // side cheeks joining body to nose
        for sx in [-1.0f32, 1.0] {
            q(
                [1.42 * sx, 0.95, 8.4],
                [1.42 * sx, 4.1, 8.4],
                [1.0 * sx, 3.92, 8.55],
                [1.13 * sx, 0.95, 9.12],
                body,
                dm,
            );
        }
        // destination display (always lit)
        q([-0.5, 3.95, 8.53], [0.5, 3.95, 8.53], [0.45, 4.08, 8.48], [-0.45, 4.08, 8.48], mat_e(1.0, 0.95, 0.8, 1.2), dm);
        // headlights on the lower panel
        for sx in [-0.72f32, 0.72] {
            q(
                [sx - 0.2, 1.35, 9.13],
                [sx + 0.2, 1.35, 9.13],
                [sx + 0.2, 1.66, 9.13],
                [sx - 0.2, 1.66, 9.13],
                mat_e(1.0, 0.98, 0.88, 1.4),
                dm,
            );
        }
    }
}

/// Low-poly commuter: dark legs, tintable torso/arms, skin head. ~1.75 m tall,
/// facing +z, origin at the feet.
fn build_person(dm: &mut MeshBuf) {
    let legs = mat(0.20, 0.22, 0.28);
    let torso = mat(1.0, 1.0, 1.0); // takes the instance tint
    let skin = mat(0.88, 0.72, 0.60);
    let hair = mat(0.25, 0.20, 0.16);
    dm.boxx(v3(0.0, 0.38, 0.0), v3(0.13, 0.38, 0.09), 0.0, legs);
    dm.boxx(v3(0.0, 1.12, 0.0), v3(0.19, 0.38, 0.12), 0.0, torso);
    for sx in [-1.0f32, 1.0] {
        dm.boxx(v3(0.26 * sx, 1.16, 0.0), v3(0.055, 0.32, 0.07), 0.0, torso);
    }
    dm.boxx(v3(0.0, 1.62, 0.0), v3(0.105, 0.115, 0.105), 0.0, skin);
    dm.boxx(v3(0.0, 1.76, -0.01), v3(0.11, 0.04, 0.11), 0.0, hair);
}
