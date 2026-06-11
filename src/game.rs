use crate::math::{clampf, damp, lerpf, rightv, v3, Mat4, Rng, Vec3, UP};
use crate::network::Network;
use crate::train::{Train, CARS, CAR_LEN, EB_BRAKE, MAX_ACCEL, MAX_BRAKE};
use crate::world::{self, World, KIND_BEACON, KIND_CAR, KIND_CLOUD, KIND_LAMP, KIND_PERSON};

pub const EV_NOTCH_UP: u32 = 1;
pub const EV_NOTCH_DN: u32 = 2;
pub const EV_EB: u32 = 4;
pub const EV_ROUTE_L: u32 = 8;
pub const EV_ROUTE_R: u32 = 16;
pub const EV_HORN: u32 = 32;
pub const EV_CAM0: u32 = 64;
pub const EV_CAM1: u32 = 128;
pub const EV_CAM2: u32 = 256;
pub const EV_PAUSE: u32 = 512;
pub const EV_AUTO: u32 = 1024;

const VMAX: f32 = 33.5; // m/s hard cap

const DWELL: f32 = 7.0;
const WALK_SPEED: f32 = 1.55;

#[derive(Clone, Copy, PartialEq)]
enum PersonMode {
    Waiting,
    ToDoor,
    Leaving,
}

struct Person {
    pos: Vec3,
    target: Vec3,
    face: Vec3,
    mode: PersonMode,
    station: usize,
    tint: [f32; 3],
    phase: f32,
}

pub struct Game {
    pub net: Network,
    pub world: World,
    pub trains: Vec<Train>,
    rng: Rng,
    time: f32,
    day_t: f32,
    score: f32,
    paused: bool,

    cam_mode: u8,
    orbit_yaw: f32,
    orbit_pitch: f32,
    orbit_dist: f32,
    eye: Vec3,
    look: Vec3,

    door_t: f32,
    eb_hold: f32,
    overspeed: bool,
    dispatcher_t: f32,
    autopilot: bool,
    serving_stn: i32,
    door_cam: bool,
    boarded: u32,
    persons: Vec<Person>,
    spawn_t: Vec<f32>,
    stn_pos: Vec<Vec3>,

    // out-buffers read by JS
    pub uni: [f32; 72],
    pub inst: Vec<f32>,
    pub cmds: Vec<u32>,
    pub hud: [f32; 40],
    pub map_dyn: Vec<f32>,
    pub msg_buf: [u8; 256],
    msg_len: u32,
    msg_gen: f32,
    msg_sev: f32,
    horn_ct: f32,
    chime_ct: f32,
    spad_ct: f32,
    click_ct: f32,
    buzz_ct: f32,
}

impl Game {
    pub fn new(seed: u32) -> Game {
        let net = Network::build();
        let world = world::build(&net, seed);
        let central = net
            .stations
            .iter()
            .find(|s| s.name == "Central")
            .map(|s| (s.edge, s.s_center))
            .unwrap();
        let mut trains = vec![Train::new(central.0, central.1 - 420.0, [0.40, 0.85, 0.76], true)];
        trains.push(Train::new(0, 250.0, [0.96, 0.62, 0.32], false));
        trains.push(Train::new(2, 350.0, [0.55, 0.72, 0.96], false));
        trains.push(Train::new(5, 500.0, [0.80, 0.62, 0.93], false));

        let stn_pos: Vec<Vec3> = net
            .stations
            .iter()
            .map(|st| net.edges[st.edge].path.at(st.s_center).0)
            .collect();
        let n_st = net.stations.len();

        let (p0, t0) = net.edges[central.0].path.at(central.1 - 420.0);
        let mut g = Game {
            net,
            world,
            trains,
            rng: Rng::new(seed ^ 0xc0ffee),
            time: 0.0,
            day_t: 0.30,
            score: 0.0,
            paused: false,
            cam_mode: 0,
            orbit_yaw: 0.8,
            orbit_pitch: 0.5,
            orbit_dist: 90.0,
            eye: p0 - t0 * 30.0 + UP * 12.0,
            look: p0,
            door_t: 0.0,
            eb_hold: 0.0,
            overspeed: false,
            dispatcher_t: 30.0,
            autopilot: false,
            serving_stn: -1,
            door_cam: false,
            boarded: 0,
            persons: Vec::new(),
            spawn_t: vec![0.0; n_st],
            stn_pos,
            uni: [0.0; 72],
            inst: Vec::with_capacity(64 * 20),
            cmds: Vec::new(),
            hud: [0.0; 40],
            map_dyn: Vec::new(),
            msg_buf: [0u8; 256],
            msg_len: 0,
            msg_gen: 0.0,
            msg_sev: 0.0,
            horn_ct: 0.0,
            chime_ct: 0.0,
            spad_ct: 0.0,
            click_ct: 0.0,
            buzz_ct: 0.0,
        };
        for st in 0..n_st {
            let n = 3 + (g.rng.next_u32() % 4) as usize;
            for _ in 0..n {
                g.spawn_waiter(st);
            }
        }
        g.msg(1, "Welcome aboard! Serve every station on your route.");
        g
    }

    const TINTS: [[f32; 3]; 8] = [
        [0.92, 0.55, 0.50],
        [0.55, 0.70, 0.92],
        [0.95, 0.85, 0.55],
        [0.60, 0.85, 0.65],
        [0.85, 0.65, 0.90],
        [0.95, 0.75, 0.55],
        [0.70, 0.80, 0.85],
        [0.90, 0.90, 0.92],
    ];

    fn spawn_waiter(&mut self, st: usize) {
        let stn = &self.net.stations[st];
        let path = &self.net.edges[stn.edge].path;
        let s = stn.s_center + self.rng.range(-28.0, 28.0);
        let lat = self.rng.range(3.0, 5.4);
        let (p, t) = path.at(s);
        let r = rightv(t);
        let pos = p + r * lat + UP * 0.85;
        let tint = *self.rng.pick(&Self::TINTS);
        let phase = self.rng.range(0.0, 6.28);
        self.persons.push(Person {
            pos,
            target: pos,
            face: -r,
            mode: PersonMode::Waiting,
            station: st,
            tint,
            phase,
        });
    }

    /// World positions just outside each platform-side door of the player train.
    fn player_door_points(&self) -> Vec<Vec3> {
        let t = &self.trains[0];
        let mut pts = Vec::with_capacity(CARS * 3);
        for c in 0..CARS {
            let head = c as f32 * (CAR_LEN + 0.5);
            let (pf, _) = t.pos_back(&self.net, head + 1.2);
            let (pr, _) = t.pos_back(&self.net, head + CAR_LEN - 1.2);
            let center = (pf + pr) * 0.5;
            let fwd = (pf - pr).norm();
            let r = rightv(fwd);
            for dz in [-5.0f32, 0.0, 5.0] {
                pts.push(center + fwd * dz + r * 1.9 + UP * 0.85);
            }
        }
        pts
    }

    fn doors_opened(&mut self, st: usize) {
        self.serving_stn = st as i32;
        self.door_cam = true;
        self.boarded = 0;
        let doors = self.player_door_points();
        // waiting passengers head for their nearest door
        for p in self.persons.iter_mut() {
            if p.mode == PersonMode::Waiting && p.station == st {
                let mut best = doors[0];
                let mut bd = f32::MAX;
                for d in &doors {
                    let dist = p.pos.dist_xz(*d);
                    if dist < bd {
                        bd = dist;
                        best = *d;
                    }
                }
                p.mode = PersonMode::ToDoor;
                p.target = best;
            }
        }
        // alighting passengers step out and head for the exits
        let stn = &self.net.stations[st];
        let path = &self.net.edges[stn.edge].path;
        let n_out = 2 + (self.rng.next_u32() % 4) as usize;
        for k in 0..n_out {
            let door = doors[(self.rng.next_u32() as usize) % doors.len()];
            let exit_s = stn.s_center + if k % 2 == 0 { 32.0 } else { -32.0 };
            let (ep, et) = path.at(exit_s);
            let er = rightv(et);
            let target = ep + er * self.rng.range(5.8, 6.6) + UP * 0.85;
            let tint = *self.rng.pick(&Self::TINTS);
            let phase = self.rng.range(0.0, 6.28);
            self.persons.push(Person {
                pos: door,
                target,
                face: (target - door).norm(),
                mode: PersonMode::Leaving,
                station: st,
                tint,
                phase,
            });
        }
    }

    fn doors_closed(&mut self) {
        let st = self.serving_stn;
        self.serving_stn = -1;
        self.door_cam = false;
        // anyone who didn't reach the doors goes back to waiting
        for p in self.persons.iter_mut() {
            if p.mode == PersonMode::ToDoor && p.station as i32 == st {
                p.mode = PersonMode::Waiting;
                p.target = p.pos;
            }
        }
        let pts = self.boarded * 5;
        self.score += pts as f32;
        if self.boarded > 0 {
            self.msg(2, &format!("+{}  Doors closed - {} passengers aboard", pts, self.boarded));
        } else {
            self.msg(1, "Doors closed - ready to depart");
        }
    }

    fn persons_tick(&mut self, dt: f32) {
        let mut i = 0;
        while i < self.persons.len() {
            let p = &mut self.persons[i];
            match p.mode {
                PersonMode::Waiting => {
                    i += 1;
                }
                PersonMode::ToDoor | PersonMode::Leaving => {
                    let to = p.target - p.pos;
                    let d = v3(to.x, 0.0, to.z);
                    let dist = d.len();
                    if dist < 0.35 {
                        let boarding = p.mode == PersonMode::ToDoor;
                        self.persons.swap_remove(i);
                        if boarding {
                            self.boarded += 1;
                        }
                    } else {
                        let dir = d * (1.0 / dist);
                        p.pos = p.pos + dir * WALK_SPEED * dt;
                        p.face = p.face.lerp(dir, damp(8.0, dt)).norm();
                        i += 1;
                    }
                }
            }
        }
        // replenish platforms while the player is away
        for st in 0..self.spawn_t.len() {
            self.spawn_t[st] -= dt;
            if self.spawn_t[st] > 0.0 {
                continue;
            }
            self.spawn_t[st] = self.rng.range(5.0, 12.0);
            let count = self
                .persons
                .iter()
                .filter(|p| p.station == st && p.mode == PersonMode::Waiting)
                .count();
            let pp = self.stn_pos[st];
            let (hp, _) = self.net.edges[self.trains[0].edge].path.at(self.trains[0].s);
            if count < 6 && hp.dist_xz(pp) > 150.0 {
                self.spawn_waiter(st);
            }
        }
    }

    /// Jump the day/night cycle (0..1, 0.5 = sunset side); for testing/fun.
    pub fn set_day(&mut self, t: f32) {
        self.day_t = t.fract().abs();
    }

    fn msg(&mut self, sev: u8, text: &str) {
        let bytes = text.as_bytes();
        let n = bytes.len().min(255);
        self.msg_buf[..n].copy_from_slice(&bytes[..n]);
        self.msg_len = n as u32;
        self.msg_sev = sev as f32;
        self.msg_gen += 1.0;
    }

    fn route_label(&self, edge: usize) -> &'static str {
        for st in &self.net.stations {
            if st.edge == edge {
                return st.name;
            }
        }
        "Outer Loop"
    }

    /// Whether out-edge `oe` diverges to the driver's right at node `node`,
    /// arriving via `in_edge`.
    fn is_right_turn(&self, in_edge: usize, oe: usize) -> bool {
        let inp = &self.net.edges[in_edge].path;
        let (_, tin) = inp.at(inp.len - 2.0);
        let (_, tout) = self.net.edges[oe].path.at(8.0);
        tout.dot(UP.cross(tin)) > 0.0
    }

    pub fn tick(&mut self, dt: f32, events: u32, mdx: f32, mdy: f32, wheel: f32, aspect: f32) {
        let dt = clampf(dt, 0.0001, 0.05);
        // --- camera & meta input, always live ---
        if events & EV_CAM0 != 0 {
            self.cam_mode = 0;
            self.door_cam = false;
        }
        if events & EV_CAM1 != 0 {
            self.cam_mode = 1;
            self.door_cam = false;
        }
        if events & EV_CAM2 != 0 {
            self.cam_mode = 2;
            self.door_cam = false;
        }
        if events & EV_PAUSE != 0 {
            self.paused = !self.paused;
        }
        if events & EV_HORN != 0 {
            self.horn_ct += 1.0;
        }
        self.orbit_yaw += mdx * 0.006;
        self.orbit_pitch = clampf(self.orbit_pitch + mdy * 0.004, 0.06, 1.35);
        self.orbit_dist = clampf(self.orbit_dist * (wheel * 0.0012).exp(), 14.0, 700.0);

        if !self.paused {
            self.sim(dt, events);
            self.time += dt;
            self.day_t = (self.day_t + dt / 480.0).fract();
        }

        let la = self.trains[0].lookahead(&self.net, 2500.0);
        self.camera(dt, aspect);
        self.build_instances(&la);
        self.build_hud(&la);
    }

    fn sim(&mut self, dt: f32, events: u32) {
        // ---------- player driving ----------
        let la = self.trains[0].lookahead(&self.net, 2500.0);
        if events & EV_AUTO != 0 {
            self.autopilot = !self.autopilot;
            self.click_ct += 1.0;
            if self.autopilot {
                self.msg(1, "Autopilot engaged - sit back and ride");
            } else {
                self.msg(1, "Manual control");
            }
        }
        {
            let pl = &mut self.trains[0];
            if events & EV_NOTCH_UP != 0 && pl.notch < 4 {
                pl.notch += 1;
                self.autopilot = false;
            }
            if events & EV_NOTCH_DN != 0 && pl.notch > -4 {
                pl.notch -= 1;
                self.autopilot = false;
            }
            if events & EV_EB != 0 {
                pl.eb = true;
                self.eb_hold = 1.5;
                self.autopilot = false;
            }
        }
        if self.autopilot {
            // drive the notch toward a braking-curve target speed
            let pl = &self.trains[0];
            let mut desired = self.net.edges[pl.edge].limit;
            if la.sig_aspect == 3 {
                let d = (la.sig_dist - 14.0).max(0.0);
                desired = desired.min((2.0 * 0.85 * d).sqrt());
            } else if la.sig_aspect == 2 {
                desired = desired.min(13.0);
            }
            if la.stn_id >= 0 && la.stn_id != pl.last_station {
                let d = (la.stn_dist + 26.0).max(0.0);
                desired = desired.min((2.0 * 0.80 * d).sqrt());
            }
            let err = desired - pl.speed;
            let want = if self.door_t > 0.0 {
                0
            } else if desired < 0.3 && pl.speed < 1.0 {
                -4
            } else if err > 0.4 {
                (err * 2.0).min(4.0) as i32
            } else if err < -0.3 {
                -(((-err) * 2.5).min(4.0) as i32 + 1).max(-4)
            } else {
                0
            };
            self.trains[0].notch = want.clamp(-4, 4);
        }

        // doors: cancel if the train moves, count down otherwise
        if self.door_t > 0.0 {
            if self.trains[0].speed > 0.5 {
                self.score -= 40.0;
                self.door_t = 0.0;
                self.msg(3, "-40  Departed with doors open!");
                self.doors_closed();
            } else {
                self.trains[0].speed = 0.0;
                self.door_t -= dt;
                if self.door_t <= 0.0 {
                    self.chime_ct += 1.0;
                    self.doors_closed();
                }
            }
        }

        // physics
        let pl = &mut self.trains[0];
        let limit = self.net.edges[pl.edge].limit;
        let drag = 0.012 + 0.0035 * pl.speed * pl.speed / VMAX;
        let mut acc = -drag;
        if pl.eb {
            acc = -EB_BRAKE;
        } else if pl.notch > 0 {
            acc += pl.notch as f32 / 4.0 * MAX_ACCEL * (1.0 - 0.55 * pl.speed / VMAX);
        } else if pl.notch < 0 {
            acc += pl.notch as f32 / 4.0 * MAX_BRAKE;
        }
        pl.speed = clampf(pl.speed + acc * dt, 0.0, VMAX);
        let mut eb_released = false;
        if pl.eb && pl.speed < 0.05 {
            self.eb_hold -= dt;
            if self.eb_hold <= 0.0 {
                pl.eb = false;
                pl.notch = 0;
                eb_released = true;
            }
        }
        let dist = pl.speed * dt;
        let prev_edge = pl.edge;
        let prev_s = pl.s;
        if dist > 0.0 {
            pl.advance(&self.net, dist);
        }
        if pl.crossed_red {
            pl.eb = true;
            self.eb_hold = 3.0;
            self.score -= 200.0;
            self.spad_ct += 1.0;
            self.msg(3, "-200  SIGNAL PASSED AT DANGER! Emergency brake!");
        } else if eb_released {
            self.msg(1, "Emergency brake released");
        }

        // overspeed
        let v = self.trains[0].speed;
        if v > limit + 2.3 {
            if !self.overspeed {
                self.overspeed = true;
                self.buzz_ct += 1.0;
            }
            self.score -= 3.0 * dt;
        } else {
            self.overspeed = false;
        }

        // ---------- station serving ----------
        let pl_edge = self.trains[0].edge;
        let pl_s = self.trains[0].s;
        let pl_speed = self.trains[0].speed;
        let mut serve: Option<(usize, f32)> = None;
        let mut missed: Option<usize> = None;
        for (i, st) in self.net.stations.iter().enumerate() {
            if st.edge != pl_edge {
                continue;
            }
            let marker = st.s_center + 26.0;
            let off = marker - pl_s;
            if self.trains[0].last_station == i as i32 {
                continue;
            }
            if off.abs() <= 9.0 && pl_speed < 0.05 && self.door_t <= 0.0 {
                serve = Some((i, off));
            } else if prev_edge == pl_edge && prev_s <= marker + 15.0 && pl_s > marker + 15.0 {
                missed = Some(i);
            }
        }
        if let Some((i, off)) = serve {
            let pts = 60.0 + (9.0 - off.abs()) * 8.0;
            self.score += pts;
            self.door_t = DWELL;
            self.chime_ct += 1.0;
            self.trains[0].last_station = i as i32;
            let name = self.net.stations[i].name;
            self.msg(2, &format!("+{}  {} - doors opening ({:+.1} m)", pts as i32, name, -off));
            self.doors_opened(i);
        } else if let Some(i) = missed {
            self.score -= 60.0;
            self.trains[0].last_station = i as i32;
            let name = self.net.stations[i].name;
            self.msg(3, &format!("-60  Missed {}!", name));
        }

        // ---------- junction control ----------
        if la.jct_node >= 0 && la.jct_dist < 420.0 && events & (EV_ROUTE_L | EV_ROUTE_R) != 0 {
            if la.jct_dist < 70.0 {
                self.msg(3, "Junction locked - too close to change route");
            } else {
                let node = la.jct_node as usize;
                let in_edge = self.player_in_edge_for(node);
                let outs = self.net.nodes[node].out_edges.clone();
                let want_right = events & EV_ROUTE_R != 0;
                for (k, &oe) in outs.iter().enumerate() {
                    if self.is_right_turn(in_edge, oe) == want_right {
                        if self.net.nodes[node].sel != k {
                            self.net.nodes[node].sel = k;
                            self.click_ct += 1.0;
                            let label = self.route_label(oe);
                            let dirw = if want_right { "right" } else { "left" };
                            self.msg(2, &format!("Route set {} - via {}", dirw, label));
                        }
                        break;
                    }
                }
            }
        }

        // ---------- dispatcher reroutes ----------
        self.dispatcher_t -= dt;
        if self.dispatcher_t <= 0.0 {
            self.dispatcher_t = self.rng.range(35.0, 75.0);
            let facing: Vec<usize> = (0..self.net.nodes.len())
                .filter(|&n| self.net.nodes[n].out_edges.len() > 1)
                .collect();
            let node = facing[(self.rng.next_u32() as usize) % facing.len()];
            let near_player = la.jct_node == node as i32 && la.jct_dist < 350.0;
            if !near_player {
                let n_out = self.net.nodes[node].out_edges.len();
                let new_sel = (self.net.nodes[node].sel + 1) % n_out;
                self.net.nodes[node].sel = new_sel;
                let oe = self.net.nodes[node].out_edges[new_sel];
                let label = self.route_label(oe);
                let nname = self.net.nodes[node].name;
                self.msg(1, &format!("Dispatcher: {} now routes via {}", nname, label));
            }
        }

        // ---------- AI trains ----------
        let (net, trains) = (&self.net, &mut self.trains);
        for t in trains.iter_mut().skip(1) {
            t.drive_ai(net, dt);
        }

        // ---------- occupancy & signals ----------
        self.net.clear_occupancy();
        let (net, trains) = (&mut self.net, &self.trains);
        for t in trains.iter() {
            t.mark_occupancy(net);
        }
        self.net.update_aspects();

        // ---------- passengers ----------
        self.persons_tick(dt);
    }

    fn player_in_edge_for(&self, node: usize) -> usize {
        // walk the projected route from the player's edge to find which edge
        // arrives at `node`
        let mut e = self.trains[0].edge;
        for _ in 0..12 {
            if self.net.edges[e].to == node {
                return e;
            }
            e = self.net.next_edge(e);
        }
        self.trains[0].edge
    }

    fn camera(&mut self, dt: f32, aspect: f32) {
        let net = &self.net;
        let pl = &self.trains[0];
        let (hp, ht) = net.edges[pl.edge].path.at(pl.s);
        if self.door_cam && self.serving_stn >= 0 {
            // standing-on-the-platform view of the doors while passengers board
            let st = &net.stations[self.serving_stn as usize];
            let path = &net.edges[st.edge].path;
            let (cp, ct) = path.at(st.s_center + 26.0);
            let cr = rightv(ct);
            let de = cp + cr * 6.4 + UP * 2.7;
            let (lp, _) = path.at(st.s_center - 8.0);
            let dl = lp + cr * 1.0 + UP * 1.9;
            self.eye = self.eye.lerp(de, damp(2.5, dt));
            self.look = self.look.lerp(dl, damp(5.0, dt));
            self.fill_uniforms(0.92, aspect);
            return;
        }
        let fov: f32;
        match self.cam_mode {
            0 => {
                let de = hp - ht * 32.0 + UP * 11.5;
                let dl = hp + ht * 16.0 + UP * 3.0;
                self.eye = self.eye.lerp(de, damp(3.0, dt));
                self.look = self.look.lerp(dl, damp(6.0, dt));
                fov = 0.96;
            }
            1 => {
                let (ahead, _) = net.edges[pl.edge].path.at((pl.s + 45.0).min(net.edges[pl.edge].path.len));
                let sway = (self.time * 6.1).sin() * 0.05 * (pl.speed / VMAX);
                let r = crate::math::rightv(ht);
                // just outside the windshield so the car body doesn't fill the view
                self.eye = hp + ht * 1.0 + UP * 3.05 + r * sway;
                self.look = ahead + UP * 2.4;
                fov = 1.19;
            }
            _ => {
                let target = hp + UP * 2.0;
                self.look = self.look.lerp(target, damp(6.0, dt));
                let cy = self.orbit_yaw;
                let cp = self.orbit_pitch;
                let d = self.orbit_dist;
                let off = v3(cy.cos() * cp.cos(), cp.sin(), cy.sin() * cp.cos()) * d;
                self.eye = self.look + off;
                fov = 1.05;
            }
        }
        self.fill_uniforms(fov, aspect);
    }

    fn fill_uniforms(&mut self, fov: f32, aspect: f32) {
        let view = Mat4::look_at(self.eye, self.look, UP);
        let proj = Mat4::perspective(fov, aspect.max(0.1), 0.5, 4200.0);
        let vp = proj.mul(&view);

        // --- sun & sky ---
        let ang = (self.day_t - 0.25) * std::f32::consts::TAU;
        let elev = ang.sin();
        let day = clampf(elev * 4.0 + 0.25, 0.0, 1.0);
        let night = 1.0 - day;
        let dusk = (-(elev * 3.5) * (elev * 3.5)).exp();
        let sun_dir = if elev > -0.05 {
            v3(ang.cos(), elev.max(0.06), 0.45).norm()
        } else {
            v3(0.35, 0.55, 0.45).norm() // moon
        };
        let mix3 = |a: [f32; 3], b: [f32; 3], t: f32| {
            [lerpf(a[0], b[0], t), lerpf(a[1], b[1], t), lerpf(a[2], b[2], t)]
        };
        let mut sun_col = mix3([1.0, 0.50, 0.28], [1.0, 0.96, 0.88], clampf(elev * 3.0, 0.0, 1.0));
        sun_col = mix3([0.20, 0.26, 0.42], sun_col, day); // moonlight at night
        let mut sky_top = mix3([0.035, 0.055, 0.12], [0.27, 0.50, 0.84], day);
        sky_top = mix3(sky_top, [0.36, 0.30, 0.52], dusk * 0.6);
        let mut horizon = mix3([0.10, 0.13, 0.20], [0.72, 0.83, 0.92], day);
        horizon = mix3(horizon, [0.98, 0.62, 0.40], dusk * 0.75);
        let ambient = mix3([0.16, 0.18, 0.28], [0.40, 0.44, 0.52], day);
        let fog_d = lerpf(1.0 / 1300.0, 1.0 / 2200.0, day);

        let fwd = (self.look - self.eye).norm();
        let right = fwd.cross(UP).norm();
        let up2 = right.cross(fwd).norm();
        let tan_half = (fov * 0.5).tan();

        let u = &mut self.uni;
        u[..16].copy_from_slice(&vp.0);
        u[16..20].copy_from_slice(&[self.eye.x, self.eye.y, self.eye.z, self.time]);
        u[20..24].copy_from_slice(&[right.x, right.y, right.z, tan_half]);
        u[24..28].copy_from_slice(&[up2.x, up2.y, up2.z, aspect]);
        u[28..32].copy_from_slice(&[fwd.x, fwd.y, fwd.z, night]);
        u[32..36].copy_from_slice(&[sun_dir.x, sun_dir.y, sun_dir.z, 0.0]);
        u[36..40].copy_from_slice(&[sun_col[0], sun_col[1], sun_col[2], 0.0]);
        u[40..44].copy_from_slice(&[ambient[0], ambient[1], ambient[2], 0.0]);
        u[44..48].copy_from_slice(&[horizon[0], horizon[1], horizon[2], fog_d]);
        u[48..52].copy_from_slice(&[sky_top[0], sky_top[1], sky_top[2], 0.0]);

        // --- sun shadow camera: ortho box centered on the train, texel-snapped ---
        let (hp, _) = self.net.edges[self.trains[0].edge].path.at(self.trains[0].s);
        let ldir = sun_dir;
        let up_l = if ldir.y.abs() > 0.9 { v3(0.0, 0.0, 1.0) } else { UP };
        let r = 300.0;
        let texel = r * 2.0 / 2048.0;
        let fwd_l = -ldir;
        let right_l = fwd_l.cross(up_l).norm();
        let up2_l = right_l.cross(fwd_l).norm();
        let snap = |v: f32| (v / texel).floor() * texel;
        let center =
            right_l * snap(hp.dot(right_l)) + up2_l * snap(hp.dot(up2_l)) + fwd_l * hp.dot(fwd_l);
        let lview = Mat4::look_at(center + ldir * 400.0, center, up_l);
        let lvp = Mat4::ortho(r, 1.0, 800.0).mul(&lview);
        let u = &mut self.uni;
        u[52..68].copy_from_slice(&lvp.0);
        u[68] = texel;
        u[69] = lerpf(0.55, 0.93, day); // shadow strength (softer moon shadows)
        u[70] = 0.0;
        u[71] = 0.0;
    }

    fn push_inst(inst: &mut Vec<f32>, m: &Mat4, color: [f32; 3], e: f32) {
        inst.extend_from_slice(&m.0);
        inst.extend_from_slice(&[color[0], color[1], color[2], e]);
    }

    fn build_instances(&mut self, la: &crate::train::Lookahead) {
        self.inst.clear();
        self.cmds.clear();

        // cars, banked into curves (superelevation); the shadow map handles
        // their ground shadows now
        let first = 0u32;
        let mut count = 0u32;
        for t in &self.trains {
            for c in 0..CARS {
                let head = c as f32 * (CAR_LEN + 0.5);
                let (pf, tf) = t.pos_back(&self.net, head + 1.2);
                let (pr, tr) = t.pos_back(&self.net, head + CAR_LEN - 1.2);
                let center = (pf + pr) * 0.5;
                let fwd = (pf - pr).norm();
                let turn = tr.cross(tf).y; // + when curving left over the car length
                let roll = clampf(turn * 2.2, -0.085, 0.085);
                let m = Mat4::from_fwd_pos_roll(fwd, center + UP * 0.45, roll);
                Self::push_inst(&mut self.inst, &m, t.color, 1.0);
                count += 1;
            }
        }
        self.cmds.extend_from_slice(&[KIND_CAR as u32, first, count]);

        // signal lamps
        let first = count;
        let mut n = 0u32;
        for sig in &self.net.signals {
            let col = match sig.aspect {
                3 => [1.0, 0.10, 0.08],
                2 => [1.0, 0.75, 0.10],
                _ => [0.05, 0.95, 0.25],
            };
            let m = Mat4::from_fwd_pos_scale(v3(0.0, 0.0, 1.0), sig.lamp_pos, v3(1.0, 1.0, 1.0));
            Self::push_inst(&mut self.inst, &m, col, 3.0);
            n += 1;
        }
        self.cmds.extend_from_slice(&[KIND_LAMP as u32, first, n]);

        // next-station beacon (hidden once you're basically there)
        if la.stn_id >= 0 && la.stn_dist > 90.0 && self.door_t <= 0.0 {
            let st = &self.net.stations[la.stn_id as usize];
            let (p, _) = self.net.edges[st.edge].path.at(st.s_center);
            let bob = (self.time * 2.0).sin() * 1.5;
            let yaw = self.time * 1.2;
            let m = Mat4::from_fwd_pos_scale(
                v3(yaw.sin(), 0.0, yaw.cos()),
                p + UP * (21.0 + bob),
                v3(1.5, 1.5, 1.5),
            );
            Self::push_inst(&mut self.inst, &m, [0.2, 0.95, 0.85], 1.6);
            self.cmds.extend_from_slice(&[KIND_BEACON as u32, first + n, 1]);
        }

        // clouds
        let first = (self.inst.len() / 20) as u32;
        for (p, sc) in self.world.clouds.iter_mut() {
            p.x += 0.016 * 2.2; // gentle drift, dt-ish
            if p.x > 1700.0 {
                p.x = -1700.0;
            }
            let m = Mat4::from_fwd_pos_scale(v3(0.0, 0.0, 1.0), *p, *sc);
            Self::push_inst(&mut self.inst, &m, [1.0, 1.0, 1.0], 1.0);
        }
        self.cmds
            .extend_from_slice(&[KIND_CLOUD as u32, first, self.world.clouds.len() as u32]);

        // passengers (bob while walking, sway while waiting)
        let first = (self.inst.len() / 20) as u32;
        let mut np = 0u32;
        for p in &self.persons {
            let walking = p.mode != PersonMode::Waiting;
            let bob = if walking {
                ((self.time * 9.0 + p.phase).sin()).abs() * 0.06
            } else {
                ((self.time * 1.3 + p.phase).sin()) * 0.015
            };
            let m = Mat4::from_fwd_pos_scale(p.face, p.pos + UP * bob, v3(1.0, 1.0, 1.0));
            Self::push_inst(&mut self.inst, &m, p.tint, 1.0);
            np += 1;
        }
        if np > 0 {
            self.cmds.extend_from_slice(&[KIND_PERSON as u32, first, np]);
        }

        // minimap dynamic data
        self.map_dyn.clear();
        for t in &self.trains {
            let (p, tan) = self.net.edges[t.edge].path.at(t.s);
            self.map_dyn.extend_from_slice(&[
                p.x,
                p.z,
                tan.x.atan2(tan.z),
                if t.is_player { 1.0 } else { 0.0 },
            ]);
        }
        let mut njct = 0;
        let facing: Vec<usize> = (0..self.net.nodes.len())
            .filter(|&n| self.net.nodes[n].out_edges.len() > 1)
            .collect();
        for node in facing {
            let nd = &self.net.nodes[node];
            let oe = nd.out_edges[nd.sel.min(nd.out_edges.len() - 1)];
            let (_, t) = self.net.edges[oe].path.at(10.0);
            self.map_dyn.extend_from_slice(&[nd.pos.x, nd.pos.z, t.x, t.z]);
            njct += 1;
        }
        self.hud[25] = njct as f32;
    }

    fn build_hud(&mut self, la: &crate::train::Lookahead) {
        let pl = &self.trains[0];
        let limit = self.net.edges[pl.edge].limit;

        // signed distance to the stop marker when inside a platform zone
        let mut platform_off = f32::NAN;
        for st in &self.net.stations {
            if st.edge == pl.edge {
                let off = st.s_center + 26.0 - pl.s;
                if off.abs() < 120.0 {
                    platform_off = off;
                }
            }
        }

        let jct_sel_right = if la.jct_node >= 0 {
            let node = la.jct_node as usize;
            let in_edge = self.player_in_edge_for(node);
            let nd = &self.net.nodes[node];
            let oe = nd.out_edges[nd.sel.min(nd.out_edges.len() - 1)];
            if self.is_right_turn(in_edge, oe) {
                1.0
            } else {
                0.0
            }
        } else {
            0.0
        };

        let h = &mut self.hud;
        h[0] = pl.speed * 3.6;
        h[1] = limit * 3.6;
        h[2] = pl.notch as f32;
        h[3] = la.sig_aspect as f32;
        h[4] = if la.sig_dist.is_finite() { la.sig_dist } else { -1.0 };
        h[5] = if platform_off.is_nan() { 9999.0 } else { platform_off };
        h[6] = la.stn_id as f32;
        h[7] = self.door_t.max(0.0);
        h[8] = self.score;
        h[9] = self.cam_mode as f32;
        h[10] = if self.paused { 1.0 } else { 0.0 };
        h[11] = self.day_t;
        h[12] = self.horn_ct;
        h[13] = self.chime_ct;
        h[14] = self.spad_ct;
        h[15] = self.click_ct;
        h[16] = if la.jct_node >= 0 && la.jct_dist < 420.0 { 1.0 } else { 0.0 };
        h[17] = if la.jct_dist.is_finite() { la.jct_dist } else { -1.0 };
        h[18] = jct_sel_right;
        h[19] = if la.jct_dist < 70.0 { 1.0 } else { 0.0 };
        h[20] = if self.overspeed { 1.0 } else { 0.0 };
        h[21] = self.msg_gen;
        h[22] = self.msg_len as f32;
        h[23] = self.msg_sev;
        h[24] = self.trains.len() as f32;
        // h[25] set in build_instances (junction count)
        h[26] = if pl.eb { 1.0 } else { 0.0 };
        h[27] = self.buzz_ct;
        h[28] = pl.speed;
        h[29] = if la.stn_dist.is_finite() { la.stn_dist + 26.0 } else { -1.0 };
        h[30] = if self.autopilot { 1.0 } else { 0.0 };
    }
}
