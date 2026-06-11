use crate::math::{rightv, v3, Vec3};
use crate::spline::Path;

/// Interleaved flat-shaded mesh: pos(3) normal(3) color(3) emissive(1) = 10 floats/vertex.
pub const VTX_FLOATS: usize = 10;

#[derive(Default)]
pub struct MeshBuf {
    pub verts: Vec<f32>,
    pub idx: Vec<u32>,
}

#[derive(Clone, Copy)]
pub struct Material {
    pub color: [f32; 3],
    pub emissive: f32,
}

pub fn mat(r: f32, g: f32, b: f32) -> Material {
    Material {
        color: [r, g, b],
        emissive: 0.0,
    }
}

pub fn mat_e(r: f32, g: f32, b: f32, e: f32) -> Material {
    Material {
        color: [r, g, b],
        emissive: e,
    }
}

impl MeshBuf {
    pub fn vcount(&self) -> u32 {
        (self.verts.len() / VTX_FLOATS) as u32
    }

    fn push_vert(&mut self, p: Vec3, n: Vec3, m: Material) {
        self.verts.extend_from_slice(&[
            p.x, p.y, p.z, n.x, n.y, n.z, m.color[0], m.color[1], m.color[2], m.emissive,
        ]);
    }

    /// Quad a-b-c-d (in order around the face); normal from winding.
    pub fn quad(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3, m: Material) {
        let n = (b - a).cross(d - a).norm();
        let base = self.vcount();
        for p in [a, b, c, d] {
            self.push_vert(p, n, m);
        }
        self.idx
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    pub fn tri(&mut self, a: Vec3, b: Vec3, c: Vec3, m: Material) {
        let n = (b - a).cross(c - a).norm();
        let base = self.vcount();
        for p in [a, b, c] {
            self.push_vert(p, n, m);
        }
        self.idx.extend_from_slice(&[base, base + 1, base + 2]);
    }

    /// Axis-aligned box given center and half extents, optionally rotated around Y.
    pub fn boxx(&mut self, c: Vec3, h: Vec3, yaw: f32, m: Material) {
        let (s, co) = (yaw.sin(), yaw.cos());
        let rot = |p: Vec3| -> Vec3 {
            v3(
                c.x + p.x * co - p.z * s,
                c.y + p.y,
                c.z + p.x * s + p.z * co,
            )
        };
        let p = [
            rot(v3(-h.x, -h.y, -h.z)),
            rot(v3(h.x, -h.y, -h.z)),
            rot(v3(h.x, -h.y, h.z)),
            rot(v3(-h.x, -h.y, h.z)),
            rot(v3(-h.x, h.y, -h.z)),
            rot(v3(h.x, h.y, -h.z)),
            rot(v3(h.x, h.y, h.z)),
            rot(v3(-h.x, h.y, h.z)),
        ];
        self.quad(p[4], p[5], p[6], p[7], m); // top
        self.quad(p[0], p[3], p[2], p[1], m); // bottom
        self.quad(p[0], p[1], p[5], p[4], m); // -z
        self.quad(p[2], p[3], p[7], p[6], m); // +z
        self.quad(p[1], p[2], p[6], p[5], m); // +x
        self.quad(p[3], p[0], p[4], p[7], m); // -x
    }

    /// 4-sided pyramid (pine trees, beacons). h>0 points up, h<0 points down.
    pub fn pyramid(&mut self, base_c: Vec3, half: f32, h: f32, yaw: f32, m: Material) {
        let (s, co) = (yaw.sin(), yaw.cos());
        let rot = |x: f32, z: f32| -> Vec3 {
            v3(
                base_c.x + x * co - z * s,
                base_c.y,
                base_c.z + x * s + z * co,
            )
        };
        let tip = v3(base_c.x, base_c.y + h, base_c.z);
        let b = [
            rot(-half, -half),
            rot(half, -half),
            rot(half, half),
            rot(-half, half),
        ];
        if h >= 0.0 {
            for i in 0..4 {
                self.tri(b[i], b[(i + 1) % 4], tip, m);
            }
            self.quad(b[3], b[2], b[1], b[0], m);
        } else {
            for i in 0..4 {
                self.tri(b[(i + 1) % 4], b[i], tip, m);
            }
            self.quad(b[0], b[1], b[2], b[3], m);
        }
    }

    /// Extrude a lateral box-strip along [s0,s1] of a path: cross-section
    /// spans [x0,x1] laterally and [y0,y1] vertically relative to the path
    /// point. Emits top, bottom and both side faces, flat shaded per segment.
    #[allow(clippy::too_many_arguments)]
    pub fn strip(&mut self, path: &Path, s0: f32, s1: f32, s_step: f32, x0: f32, x1: f32, y0: f32, y1: f32, m: Material) {
        let s0 = s0.clamp(0.0, path.len);
        let s1 = s1.clamp(0.0, path.len);
        let n = (((s1 - s0) / s_step).ceil() as usize).max(1);
        let mut prev: Option<[Vec3; 4]> = None;
        for i in 0..=n {
            let s = (s0 + i as f32 * s_step).min(s1);
            let (p, t) = path.at(s);
            let r = rightv(t);
            let cur = [
                p + r * x0 + v3(0.0, y0, 0.0),
                p + r * x1 + v3(0.0, y0, 0.0),
                p + r * x1 + v3(0.0, y1, 0.0),
                p + r * x0 + v3(0.0, y1, 0.0),
            ];
            if let Some(pr) = prev {
                // top
                self.quad(pr[3], pr[2], cur[2], cur[3], m);
                // bottom
                self.quad(pr[1], pr[0], cur[0], cur[1], m);
                // sides
                self.quad(pr[0], pr[3], cur[3], cur[0], m);
                self.quad(pr[2], pr[1], cur[1], cur[2], m);
            }
            prev = Some(cur);
        }
    }
}
