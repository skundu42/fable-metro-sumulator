use crate::math::Vec3;

/// Arc-length parameterised track path: Catmull-Rom through control points,
/// resampled to a uniform step so position lookups are O(1).
pub struct Path {
    pub pts: Vec<Vec3>,
    pub tans: Vec<Vec3>,
    pub step: f32,
    pub len: f32,
}

fn catmull(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: f32) -> Vec3 {
    let t2 = t * t;
    let t3 = t2 * t;
    (p1 * 2.0
        + (p2 - p0) * t
        + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2
        + ((p1 - p2) * 3.0 + p3 - p0) * t3)
        * 0.5
}

impl Path {
    pub fn from_ctrl(ctrl: &[Vec3], step: f32) -> Path {
        assert!(ctrl.len() >= 2);
        let n = ctrl.len() as i32;
        let get = |i: i32| ctrl[i.clamp(0, n - 1) as usize];
        let mut raw: Vec<Vec3> = Vec::new();
        for seg in 0..n - 1 {
            let (p0, p1, p2, p3) = (get(seg - 1), get(seg), get(seg + 1), get(seg + 2));
            let sub = 24;
            for k in 0..sub {
                raw.push(catmull(p0, p1, p2, p3, k as f32 / sub as f32));
            }
        }
        raw.push(ctrl[(n - 1) as usize]);

        let mut cum = vec![0.0f32];
        for i in 1..raw.len() {
            cum.push(cum[i - 1] + (raw[i] - raw[i - 1]).len());
        }
        let total = *cum.last().unwrap();

        let count = (total / step).ceil() as usize + 1;
        let mut pts = Vec::with_capacity(count);
        let mut j = 0usize;
        for i in 0..count {
            let s = (i as f32 * step).min(total);
            while j < cum.len() - 2 && cum[j + 1] < s {
                j += 1;
            }
            let span = cum[j + 1] - cum[j];
            let t = if span > 1e-6 { (s - cum[j]) / span } else { 0.0 };
            pts.push(raw[j].lerp(raw[j + 1], t));
        }

        let m = pts.len();
        let tans: Vec<Vec3> = (0..m)
            .map(|i| {
                let a = pts[i.saturating_sub(1)];
                let b = pts[(i + 1).min(m - 1)];
                (b - a).norm()
            })
            .collect();

        Path {
            pts,
            tans,
            step,
            len: total,
        }
    }

    pub fn at(&self, s: f32) -> (Vec3, Vec3) {
        let s = s.clamp(0.0, self.len);
        let f = s / self.step;
        let i = (f as usize).min(self.pts.len() - 2);
        let t = (f - i as f32).clamp(0.0, 1.0);
        (
            self.pts[i].lerp(self.pts[i + 1], t),
            self.tans[i].lerp(self.tans[i + 1], t).norm(),
        )
    }

    /// Arc-length position of the sample nearest (in XZ) to a target point.
    pub fn nearest_s(&self, target: Vec3) -> f32 {
        let mut best = 0usize;
        let mut bd = f32::MAX;
        for (i, p) in self.pts.iter().enumerate() {
            let d = p.dist_xz(target);
            if d < bd {
                bd = d;
                best = i;
            }
        }
        (best as f32 * self.step).min(self.len)
    }
}
