use crate::math::{v3, Vec3};
use crate::spline::Path;

pub const BLOCK_LEN: f32 = 240.0;

pub struct Station {
    pub name: &'static str,
    pub edge: usize,
    pub s_center: f32,
}

pub struct Signal {
    pub edge: usize,
    pub s: f32,
    pub lamp_pos: Vec3,
    pub aspect: u8, // 1 green, 2 yellow, 3 red
}

pub struct Edge {
    pub path: Path,
    pub to: usize,
    pub limit: f32, // m/s
    /// block start arc-lengths (block i spans block_s[i] .. block_s[i+1] or len)
    pub block_s: Vec<f32>,
    pub block_occ: Vec<bool>,
    /// signal index (into Network::signals) protecting entry of each block
    pub block_sig: Vec<usize>,
}

pub struct Node {
    pub pos: Vec3,
    pub out_edges: Vec<usize>,
    pub sel: usize,
    pub name: &'static str,
}

pub struct Network {
    pub nodes: Vec<Node>,
    pub edges: Vec<Edge>,
    pub stations: Vec<Station>,
    pub signals: Vec<Signal>,
}

impl Network {
    pub fn build() -> Network {
        let mut nodes = vec![
            Node { pos: v3(-60.0, 12.0, 470.0), out_edges: vec![], sel: 0, name: "North Jct" },
            Node { pos: v3(40.0, 10.0, -500.0), out_edges: vec![], sel: 0, name: "South Jct" },
            Node { pos: v3(600.0, 9.0, 180.0), out_edges: vec![], sel: 0, name: "Bay Jct" },
            Node { pos: v3(560.0, 8.0, -380.0), out_edges: vec![], sel: 0, name: "Dock Jct" },
        ];

        // Control points are (x, elevation, z). Directed; all traffic flows one
        // way. Direction changes are spread over many points so the resulting
        // Catmull-Rom curves keep mainline-sized radii (~150 m+) — no kinks.
        let defs: Vec<(usize, usize, f32, Vec<Vec3>)> = vec![
            // E0: North Jct -> Bay Jct (outer, via Old Town)
            (0, 2, 22.2, vec![
                v3(-60.0, 12.0, 470.0),
                v3(60.0, 11.7, 466.0),
                v3(190.0, 11.4, 452.0),
                v3(320.0, 11.0, 425.0),
                v3(440.0, 10.5, 382.0),
                v3(530.0, 10.0, 320.0),
                v3(583.0, 9.5, 250.0),
                v3(600.0, 9.0, 180.0),
            ]),
            // E1: Bay Jct -> Dock Jct (direct, via Seaside)
            (2, 3, 19.4, vec![
                v3(600.0, 9.0, 180.0),
                v3(597.0, 8.8, 60.0),
                v3(588.0, 8.5, -80.0),
                v3(575.0, 8.2, -230.0),
                v3(563.0, 8.1, -330.0),
                v3(560.0, 8.0, -380.0),
            ]),
            // E2: Bay Jct -> Dock Jct (harbor detour over the bay)
            (2, 3, 16.7, vec![
                v3(600.0, 9.0, 180.0),
                v3(622.0, 8.7, 120.0),
                v3(663.0, 8.3, 62.0),
                v3(718.0, 7.8, 4.0),
                v3(768.0, 7.2, -68.0),
                v3(798.0, 6.8, -150.0),
                v3(790.0, 6.8, -235.0),
                v3(737.0, 7.1, -305.0),
                v3(652.0, 7.5, -355.0),
                v3(560.0, 8.0, -380.0),
            ]),
            // E3: Dock Jct -> South Jct (via Stadium)
            (3, 1, 19.4, vec![
                v3(560.0, 8.0, -380.0),
                v3(470.0, 8.4, -432.0),
                v3(360.0, 8.8, -468.0),
                v3(240.0, 9.3, -492.0),
                v3(130.0, 9.7, -500.0),
                v3(40.0, 10.0, -500.0),
            ]),
            // E4: South Jct -> North Jct (long western arc: Market, Central, University)
            (1, 0, 25.0, vec![
                v3(40.0, 10.0, -500.0),
                v3(-120.0, 10.3, -498.0),
                v3(-300.0, 10.7, -478.0),
                v3(-460.0, 11.0, -440.0),
                v3(-580.0, 11.4, -380.0),
                v3(-668.0, 11.8, -290.0),
                v3(-715.0, 12.2, -180.0),
                v3(-728.0, 12.5, -60.0),
                v3(-722.0, 12.5, 80.0),
                v3(-700.0, 12.2, 200.0),
                v3(-650.0, 11.8, 310.0),
                v3(-565.0, 11.3, 398.0),
                v3(-450.0, 10.8, 455.0),
                v3(-310.0, 11.0, 478.0),
                v3(-160.0, 11.5, 480.0),
                v3(-60.0, 12.0, 470.0),
            ]),
            // E5: North Jct -> South Jct (city chord over the river, via Riverside)
            (0, 1, 19.4, vec![
                v3(-60.0, 12.0, 470.0),
                v3(40.0, 12.4, 452.0),
                v3(95.0, 12.9, 398.0),
                v3(112.0, 13.4, 320.0),
                v3(105.0, 13.8, 220.0),
                v3(88.0, 14.0, 90.0),
                v3(72.0, 13.6, -80.0),
                v3(60.0, 12.6, -240.0),
                v3(50.0, 11.2, -380.0),
                v3(40.0, 10.0, -500.0),
            ]),
        ];

        let mut edges = Vec::new();
        let mut signals = Vec::new();
        for (from, to, limit, ctrl) in defs {
            let path = Path::from_ctrl(&ctrl, 2.0);
            let eidx = edges.len();
            nodes[from].out_edges.push(eidx);

            let nblocks = ((path.len / BLOCK_LEN).round() as usize).max(2);
            let bl = path.len / nblocks as f32;
            let mut block_s = Vec::new();
            let mut block_sig = Vec::new();
            for b in 0..nblocks {
                let s0 = b as f32 * bl;
                block_s.push(s0);
                // logical position exactly at the block boundary (a train's own
                // head must never be inside the block its next signal protects);
                // the lamp/pole visual sits a few metres further along
                let vis_s = (s0 + 3.0).min(path.len - 2.0);
                let (p, t) = path.at(vis_s);
                let r = crate::math::rightv(t);
                let lamp = p - r * 3.1 + v3(0.0, 3.3, 0.0) - t * 0.3;
                block_sig.push(signals.len());
                signals.push(Signal { edge: eidx, s: s0, lamp_pos: lamp, aspect: 1 });
            }
            edges.push(Edge {
                path,
                to,
                limit,
                block_occ: vec![false; nblocks],
                block_s,
                block_sig,
            });
        }

        let mut stations = Vec::new();
        let mut add_st = |name: &'static str, edge: usize, near: Vec3, edges: &Vec<Edge>| {
            let s = edges[edge].path.nearest_s(near);
            stations.push(Station { name, edge, s_center: s });
        };
        add_st("Old Town", 0, v3(320.0, 0.0, 425.0), &edges);
        add_st("Seaside", 1, v3(588.0, 0.0, -80.0), &edges);
        add_st("Harbor", 2, v3(798.0, 0.0, -150.0), &edges);
        add_st("Stadium", 3, v3(240.0, 0.0, -492.0), &edges);
        add_st("Market", 4, v3(-460.0, 0.0, -440.0), &edges);
        add_st("Central", 4, v3(-725.0, 0.0, 10.0), &edges);
        add_st("University", 4, v3(-450.0, 0.0, 455.0), &edges);
        add_st("Riverside", 5, v3(80.0, 0.0, 10.0), &edges);

        Network { nodes, edges, stations, signals }
    }

    /// The edge a train will take after `e`, given current switch settings.
    pub fn next_edge(&self, e: usize) -> usize {
        let n = &self.nodes[self.edges[e].to];
        n.out_edges[n.sel.min(n.out_edges.len() - 1)]
    }

    pub fn block_of(&self, e: usize, s: f32) -> usize {
        let ed = &self.edges[e];
        let mut b = 0;
        for (i, &bs) in ed.block_s.iter().enumerate() {
            if s >= bs {
                b = i;
            }
        }
        b
    }

    /// Recompute every signal aspect from block occupancy + switch settings.
    pub fn update_aspects(&mut self) {
        for e in 0..self.edges.len() {
            let nb = self.edges[e].block_occ.len();
            for b in 0..nb {
                let occ_here = self.edges[e].block_occ[b];
                let occ_next = if b + 1 < nb {
                    self.edges[e].block_occ[b + 1]
                } else {
                    let ne = self.next_edge(e);
                    self.edges[ne].block_occ[0]
                };
                let aspect = if occ_here {
                    3
                } else if occ_next {
                    2
                } else {
                    1
                };
                let sig = self.edges[e].block_sig[b];
                self.signals[sig].aspect = aspect;
            }
        }
    }

    pub fn clear_occupancy(&mut self) {
        for e in self.edges.iter_mut() {
            for o in e.block_occ.iter_mut() {
                *o = false;
            }
        }
    }

    /// Mark [s0,s1] of edge `e` occupied.
    pub fn occupy(&mut self, e: usize, s0: f32, s1: f32) {
        let ed = &mut self.edges[e];
        let nb = ed.block_s.len();
        for b in 0..nb {
            let bs = ed.block_s[b];
            let be = if b + 1 < nb { ed.block_s[b + 1] } else { ed.path.len };
            if s1 >= bs && s0 <= be {
                ed.block_occ[b] = true;
            }
        }
    }
}
