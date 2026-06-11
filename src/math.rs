use std::ops::{Add, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

pub const fn v3(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3 { x, y, z }
}

pub const UP: Vec3 = v3(0.0, 1.0, 0.0);

impl Vec3 {
    pub fn dot(self, o: Vec3) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: Vec3) -> Vec3 {
        v3(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn len(self) -> f32 {
        self.dot(self).sqrt()
    }
    pub fn norm(self) -> Vec3 {
        let l = self.len();
        if l > 1e-8 {
            self * (1.0 / l)
        } else {
            v3(0.0, 0.0, 1.0)
        }
    }
    pub fn lerp(self, o: Vec3, t: f32) -> Vec3 {
        self + (o - self) * t
    }
    pub fn dist_xz(self, o: Vec3) -> f32 {
        let dx = self.x - o.x;
        let dz = self.z - o.z;
        (dx * dx + dz * dz).sqrt()
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, o: Vec3) -> Vec3 {
        v3(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, o: Vec3) -> Vec3 {
        v3(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f32> for Vec3 {
    type Output = Vec3;
    fn mul(self, s: f32) -> Vec3 {
        v3(self.x * s, self.y * s, self.z * s)
    }
}
impl Neg for Vec3 {
    type Output = Vec3;
    fn neg(self) -> Vec3 {
        v3(-self.x, -self.y, -self.z)
    }
}

/// Right vector for a forward tangent, horizontal-ish, consistent everywhere.
pub fn rightv(fwd: Vec3) -> Vec3 {
    UP.cross(fwd).norm()
}

/// Column-major 4x4 matrix, matching WebGPU/WGSL layout.
#[derive(Clone, Copy)]
pub struct Mat4(pub [f32; 16]);

impl Mat4 {
    #[allow(dead_code)]
    pub fn identity() -> Mat4 {
        let mut m = [0.0; 16];
        m[0] = 1.0;
        m[5] = 1.0;
        m[10] = 1.0;
        m[15] = 1.0;
        Mat4(m)
    }

    pub fn mul(&self, o: &Mat4) -> Mat4 {
        let a = &self.0;
        let b = &o.0;
        let mut r = [0.0f32; 16];
        for c in 0..4 {
            for row in 0..4 {
                let mut s = 0.0;
                for k in 0..4 {
                    s += a[k * 4 + row] * b[c * 4 + k];
                }
                r[c * 4 + row] = s;
            }
        }
        Mat4(r)
    }

    /// WebGPU-style perspective, depth range 0..1, right-handed.
    pub fn perspective(fovy: f32, aspect: f32, zn: f32, zf: f32) -> Mat4 {
        let f = 1.0 / (fovy * 0.5).tan();
        let mut m = [0.0f32; 16];
        m[0] = f / aspect;
        m[5] = f;
        m[10] = zf / (zn - zf);
        m[11] = -1.0;
        m[14] = zn * zf / (zn - zf);
        Mat4(m)
    }

    /// Symmetric orthographic projection, WebGPU depth 0..1, right-handed.
    pub fn ortho(half: f32, zn: f32, zf: f32) -> Mat4 {
        let mut m = [0.0f32; 16];
        m[0] = 1.0 / half;
        m[5] = 1.0 / half;
        m[10] = 1.0 / (zn - zf);
        m[14] = zn / (zn - zf);
        m[15] = 1.0;
        Mat4(m)
    }

    pub fn look_at(eye: Vec3, ctr: Vec3, up: Vec3) -> Mat4 {
        let f = (ctr - eye).norm();
        let s = f.cross(up).norm();
        let u = s.cross(f);
        let mut m = [0.0f32; 16];
        m[0] = s.x;
        m[4] = s.y;
        m[8] = s.z;
        m[1] = u.x;
        m[5] = u.y;
        m[9] = u.z;
        m[2] = -f.x;
        m[6] = -f.y;
        m[10] = -f.z;
        m[12] = -s.dot(eye);
        m[13] = -u.dot(eye);
        m[14] = f.dot(eye);
        m[15] = 1.0;
        Mat4(m)
    }

    /// Build from orthonormal basis columns (right, up, fwd) and translation.
    pub fn from_basis(right: Vec3, up: Vec3, fwd: Vec3, pos: Vec3) -> Mat4 {
        Mat4([
            right.x, right.y, right.z, 0.0, //
            up.x, up.y, up.z, 0.0, //
            fwd.x, fwd.y, fwd.z, 0.0, //
            pos.x, pos.y, pos.z, 1.0,
        ])
    }

    /// Basis from a forward direction + scale + translation; world-up aligned.
    pub fn from_fwd_pos_scale(fwd: Vec3, pos: Vec3, scale: Vec3) -> Mat4 {
        let f = fwd.norm();
        let r = rightv(f);
        let u = f.cross(r).norm();
        Mat4::from_basis(r * scale.x, u * scale.y, f * scale.z, pos)
    }

    /// Like from_fwd_pos_scale but rolled around the forward axis
    /// (superelevation/banking through curves).
    pub fn from_fwd_pos_roll(fwd: Vec3, pos: Vec3, roll: f32) -> Mat4 {
        let f = fwd.norm();
        let r0 = rightv(f);
        let u0 = f.cross(r0).norm();
        let (s, c) = (roll.sin(), roll.cos());
        let r = r0 * c + u0 * s;
        let u = u0 * c - r0 * s;
        Mat4::from_basis(r, u, f, pos)
    }
}

pub fn clampf(v: f32, lo: f32, hi: f32) -> f32 {
    v.max(lo).min(hi)
}

pub fn lerpf(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// Exponential damping factor for frame-rate independent smoothing.
pub fn damp(rate: f32, dt: f32) -> f32 {
    1.0 - (-rate * dt).exp()
}

/// Tiny deterministic RNG (xorshift32).
pub struct Rng(pub u32);

impl Rng {
    pub fn new(seed: u32) -> Rng {
        Rng(seed | 1)
    }
    pub fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }
    /// uniform in [0,1)
    pub fn f(&mut self) -> f32 {
        (self.next_u32() >> 8) as f32 / 16_777_216.0
    }
    /// uniform in [a,b)
    pub fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.f()
    }
    pub fn pick<'a, T>(&mut self, items: &'a [T]) -> &'a T {
        &items[(self.next_u32() as usize) % items.len()]
    }
}

/// 2D value-noise helpers for terrain.
fn hash2(ix: i32, iy: i32, seed: u32) -> f32 {
    let mut h = (ix as u32).wrapping_mul(374_761_393)
        ^ (iy as u32).wrapping_mul(668_265_263)
        ^ seed.wrapping_mul(2_246_822_519);
    h = (h ^ (h >> 13)).wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0x00ff_ffff) as f32 / 16_777_216.0
}

fn smooth(t: f32) -> f32 {
    t * t * (3.0 - 2.0 * t)
}

pub fn value_noise(x: f32, y: f32, seed: u32) -> f32 {
    let ix = x.floor() as i32;
    let iy = y.floor() as i32;
    let fx = smooth(x - x.floor());
    let fy = smooth(y - y.floor());
    let a = hash2(ix, iy, seed);
    let b = hash2(ix + 1, iy, seed);
    let c = hash2(ix, iy + 1, seed);
    let d = hash2(ix + 1, iy + 1, seed);
    lerpf(lerpf(a, b, fx), lerpf(c, d, fx), fy)
}

pub fn fbm(x: f32, y: f32, seed: u32, octaves: u32) -> f32 {
    let mut amp = 0.5;
    let mut freq = 1.0;
    let mut sum = 0.0;
    for o in 0..octaves {
        sum += amp * value_noise(x * freq, y * freq, seed.wrapping_add(o * 101));
        amp *= 0.5;
        freq *= 2.07;
    }
    sum
}
