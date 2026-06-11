use crate::math::Vec3;
use crate::network::Network;

pub const CAR_LEN: f32 = 18.4;
pub const CARS: usize = 3;
pub const TRAIN_LEN: f32 = CAR_LEN * CARS as f32;

pub const MAX_ACCEL: f32 = 1.1;
pub const MAX_BRAKE: f32 = 1.25;
pub const EB_BRAKE: f32 = 3.0;

pub struct Train {
    pub edge: usize,
    pub s: f32,
    pub speed: f32, // m/s
    pub color: [f32; 3],
    pub is_player: bool,
    /// recently traversed edges, most recent last: (edge, length)
    pub hist: Vec<(usize, f32)>,
    // player driving state
    pub notch: i32, // -4..4, negative = brake
    pub eb: bool,
    // AI state
    pub dwell: f32,
    pub last_station: i32,
    /// signals on the previous edge segment crossed this tick (for SPAD checks)
    pub crossed_red: bool,
}

pub struct Lookahead {
    pub sig_dist: f32,
    pub sig_aspect: u8,
    pub stn_dist: f32, // to platform center
    pub stn_id: i32,
    pub jct_node: i32,
    pub jct_dist: f32,
    pub limit_now: f32,
}

impl Train {
    pub fn new(edge: usize, s: f32, color: [f32; 3], is_player: bool) -> Train {
        Train {
            edge,
            s,
            speed: 0.0,
            color,
            is_player,
            hist: Vec::new(),
            notch: 0,
            eb: false,
            dwell: 0.0,
            last_station: -1,
            crossed_red: false,
        }
    }

    /// World position+tangent at `back` meters behind the head.
    pub fn pos_back(&self, net: &Network, back: f32) -> (Vec3, Vec3) {
        let mut s = self.s - back;
        if s >= 0.0 {
            return net.edges[self.edge].path.at(s);
        }
        for &(e, elen) in self.hist.iter().rev() {
            s += elen;
            if s >= 0.0 {
                return net.edges[e].path.at(s);
            }
        }
        net.edges[self.edge].path.at(0.0)
    }

    /// Advance along the track, taking switches as currently set.
    /// Records red-signal violations between old and new position.
    pub fn advance(&mut self, net: &Network, dist: f32) {
        self.crossed_red = false;
        let mut remaining = dist;
        let mut fresh_edge = false;
        loop {
            let elen = net.edges[self.edge].path.len;
            let target = self.s + remaining;
            let seg_end = target.min(elen);
            // check signals crossed in (lo, seg_end]; on a freshly entered
            // edge the entry signal sits exactly at s = 0 and must count
            let lo = if fresh_edge { -0.5 } else { self.s };
            for &sigi in &net.edges[self.edge].block_sig {
                let sg = &net.signals[sigi];
                if sg.s > lo && sg.s <= seg_end && sg.aspect == 3 {
                    self.crossed_red = true;
                }
            }
            if target < elen {
                self.s = target;
                break;
            }
            remaining = target - elen;
            self.hist.push((self.edge, elen));
            if self.hist.len() > 6 {
                self.hist.remove(0);
            }
            self.edge = net.next_edge(self.edge);
            self.s = 0.0;
            fresh_edge = true;
        }
    }

    pub fn mark_occupancy(&self, net: &mut Network) {
        let tail = self.s - TRAIN_LEN - 4.0;
        net.occupy(self.edge, tail.max(0.0), self.s);
        if tail < 0.0 {
            let mut rem = -tail;
            for &(e, elen) in self.hist.iter().rev() {
                let s0 = (elen - rem).max(0.0);
                net.occupy(e, s0, elen);
                if rem <= elen {
                    break;
                }
                rem -= elen;
            }
        }
    }

    /// Scan forward along the projected route for the next signal, station,
    /// and facing junction.
    pub fn lookahead(&self, net: &Network, max_dist: f32) -> Lookahead {
        let mut la = Lookahead {
            sig_dist: f32::MAX,
            sig_aspect: 0,
            stn_dist: f32::MAX,
            stn_id: -1,
            jct_node: -1,
            jct_dist: f32::MAX,
            limit_now: net.edges[self.edge].limit,
        };
        let mut base = 0.0f32;
        let mut e = self.edge;
        let mut s = self.s;
        let mut first = true;
        while base < max_dist {
            let ed = &net.edges[e];
            // on later edges the entry signal at s = 0 counts too
            let lo = if first { s } else { s - 0.5 };
            if la.sig_aspect == 0 {
                for &sigi in &ed.block_sig {
                    let sg = &net.signals[sigi];
                    if sg.s > lo {
                        la.sig_dist = base + sg.s - s;
                        la.sig_aspect = sg.aspect;
                        break;
                    }
                }
            }
            if la.stn_id < 0 {
                // nearest station ahead; it stays "next" until its stop marker
                // zone is passed, so braking curves hold all the way to the mark
                for (i, st) in net.stations.iter().enumerate() {
                    if st.edge == e && st.s_center + 38.0 > s {
                        let d = base + st.s_center - s;
                        if d < la.stn_dist {
                            la.stn_dist = d;
                            la.stn_id = i as i32;
                        }
                    }
                }
            }
            let to = ed.to;
            if la.jct_node < 0 && net.nodes[to].out_edges.len() > 1 {
                la.jct_node = to as i32;
                la.jct_dist = base + ed.path.len - s;
            }
            if la.sig_aspect != 0 && la.stn_id >= 0 && la.jct_node >= 0 {
                break;
            }
            base += ed.path.len - s;
            e = net.next_edge(e);
            s = 0.0;
            first = false;
        }
        la
    }

    /// Simple AI driver: respect signals, stop at stations, keep to limits.
    pub fn drive_ai(&mut self, net: &Network, dt: f32) {
        if self.dwell > 0.0 {
            self.dwell -= dt;
            self.speed = 0.0;
            return;
        }
        let la = self.lookahead(net, 700.0);
        let mut target = net.edges[self.edge].limit;

        // signal constraint
        if la.sig_aspect == 3 {
            let stop_d = (la.sig_dist - 14.0).max(0.0);
            target = target.min((2.0 * 0.9 * stop_d).sqrt());
        } else if la.sig_aspect == 2 {
            target = target.min(12.0_f32.max((2.0 * 0.9 * la.sig_dist).sqrt() * 0.7));
        }

        // station stop constraint (aim for the platform stop marker)
        if la.stn_id >= 0 && la.stn_id != self.last_station && la.stn_dist < 500.0 {
            let stop_d = (la.stn_dist + 26.0).max(0.0);
            target = target.min((2.0 * 0.85 * stop_d).sqrt());
            if stop_d < 1.5 && self.speed < 0.3 {
                self.speed = 0.0;
                self.dwell = 4.5;
                self.last_station = la.stn_id;
                return;
            }
        }

        if self.speed < target - 0.2 {
            self.speed += 0.9 * dt;
        } else if self.speed > target + 0.2 {
            self.speed = (self.speed - 1.15 * dt).max(target.min(self.speed));
        }
        self.speed = self.speed.max(0.0);
        if target < 0.4 && self.speed < 0.4 {
            self.speed = 0.0;
        }
        let v = self.speed;
        self.advance(net, v * dt);
    }
}
