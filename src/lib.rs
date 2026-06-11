//! Fable Metro Simulator — a WebGPU/WASM metro driving simulator.
//! The whole simulation + world generation lives in Rust; JavaScript is only
//! a thin WebGPU presentation layer reading these exported buffers.

mod game;
mod math;
mod mesh;
mod network;
mod spline;
mod train;
mod world;

pub use game::Game;

use std::cell::RefCell;

thread_local! {
    static GAME: RefCell<Option<Game>> = const { RefCell::new(None) };
}

fn with<R>(f: impl FnOnce(&mut Game) -> R) -> R {
    GAME.with(|g| f(g.borrow_mut().as_mut().expect("init() not called")))
}

#[no_mangle]
pub extern "C" fn init(seed: u32) {
    GAME.with(|g| *g.borrow_mut() = Some(Game::new(seed)));
}

#[no_mangle]
pub extern "C" fn tick(dt: f32, events: u32, mdx: f32, mdy: f32, wheel: f32, aspect: f32) {
    with(|g| g.tick(dt, events, mdx, mdy, wheel, aspect));
}

#[no_mangle]
pub extern "C" fn set_day(t: f32) {
    with(|g| g.set_day(t));
}

// ---- static world geometry (upload once) ----
#[no_mangle]
pub extern "C" fn svtx_ptr() -> *const f32 {
    with(|g| g.world.static_mesh.verts.as_ptr())
}
#[no_mangle]
pub extern "C" fn svtx_len() -> u32 {
    with(|g| g.world.static_mesh.verts.len() as u32)
}
#[no_mangle]
pub extern "C" fn sidx_ptr() -> *const u32 {
    with(|g| g.world.static_mesh.idx.as_ptr())
}
#[no_mangle]
pub extern "C" fn sidx_len() -> u32 {
    with(|g| g.world.static_mesh.idx.len() as u32)
}
#[no_mangle]
pub extern "C" fn water_idx_start() -> u32 {
    with(|g| g.world.water_idx_start)
}

// ---- dynamic mesh kinds (upload once) ----
#[no_mangle]
pub extern "C" fn dvtx_ptr() -> *const f32 {
    with(|g| g.world.dyn_mesh.verts.as_ptr())
}
#[no_mangle]
pub extern "C" fn dvtx_len() -> u32 {
    with(|g| g.world.dyn_mesh.verts.len() as u32)
}
#[no_mangle]
pub extern "C" fn didx_ptr() -> *const u32 {
    with(|g| g.world.dyn_mesh.idx.as_ptr())
}
#[no_mangle]
pub extern "C" fn didx_len() -> u32 {
    with(|g| g.world.dyn_mesh.idx.len() as u32)
}
#[no_mangle]
pub extern "C" fn kinds_ptr() -> *const u32 {
    with(|g| g.world.kinds.as_ptr())
}
#[no_mangle]
pub extern "C" fn kinds_len() -> u32 {
    with(|g| g.world.kinds.len() as u32)
}

// ---- per-frame outputs ----
#[no_mangle]
pub extern "C" fn uni_ptr() -> *const f32 {
    with(|g| g.uni.as_ptr())
}
#[no_mangle]
pub extern "C" fn inst_ptr() -> *const f32 {
    with(|g| g.inst.as_ptr())
}
#[no_mangle]
pub extern "C" fn inst_len() -> u32 {
    with(|g| g.inst.len() as u32)
}
#[no_mangle]
pub extern "C" fn cmds_ptr() -> *const u32 {
    with(|g| g.cmds.as_ptr())
}
#[no_mangle]
pub extern "C" fn cmds_len() -> u32 {
    with(|g| g.cmds.len() as u32)
}
#[no_mangle]
pub extern "C" fn hud_ptr() -> *const f32 {
    with(|g| g.hud.as_ptr())
}
#[no_mangle]
pub extern "C" fn msg_ptr() -> *const u8 {
    with(|g| g.msg_buf.as_ptr())
}

// ---- minimap ----
#[no_mangle]
pub extern "C" fn map_pts_ptr() -> *const f32 {
    with(|g| g.world.map_pts.as_ptr())
}
#[no_mangle]
pub extern "C" fn map_pts_len() -> u32 {
    with(|g| g.world.map_pts.len() as u32)
}
#[no_mangle]
pub extern "C" fn map_stn_ptr() -> *const f32 {
    with(|g| g.world.map_stn.as_ptr())
}
#[no_mangle]
pub extern "C" fn map_stn_len() -> u32 {
    with(|g| g.world.map_stn.len() as u32)
}
#[no_mangle]
pub extern "C" fn map_dyn_ptr() -> *const f32 {
    with(|g| g.map_dyn.as_ptr())
}
#[no_mangle]
pub extern "C" fn map_dyn_len() -> u32 {
    with(|g| g.map_dyn.len() as u32)
}
#[no_mangle]
pub extern "C" fn names_ptr() -> *const u8 {
    with(|g| g.world.names.as_ptr())
}
#[no_mangle]
pub extern "C" fn names_len() -> u32 {
    with(|g| g.world.names.len() as u32)
}

#[cfg(test)]
mod tests {
    use super::game::{EV_AUTO, EV_ROUTE_R};
    use super::*;

    #[test]
    fn smoke_run() {
        let mut g = Game::new(12345);
        assert!(g.world.static_mesh.verts.len() > 10000);
        assert!(g.world.static_mesh.idx.len() % 3 == 0);
        assert!(g.world.dyn_mesh.idx.len() % 3 == 0);
        assert_eq!(g.world.kinds.len(), 12);

        // ride the autopilot for ~6 simulated minutes at 60 fps
        let mut last_gen = 0.0;
        let mut ai_moved = [0.0f32; 8];
        let mut ai_prev: Vec<(usize, f32)> =
            g.trains.iter().map(|t| (t.edge, t.s)).collect();
        for i in 0..21_600 {
            let ev = match i {
                5 => EV_AUTO,
                3000 => EV_ROUTE_R,
                _ => 0,
            };
            g.tick(1.0 / 60.0, ev, 0.0, 0.0, 0.0, 16.0 / 9.0);
            for (k, t) in g.trains.iter().enumerate() {
                let (pe, ps) = ai_prev[k];
                ai_moved[k] += if pe == t.edge { (t.s - ps).abs() } else { t.s };
                ai_prev[k] = (t.edge, t.s);
            }
            if g.hud[21] != last_gen {
                last_gen = g.hud[21];
                let n = g.hud[22] as usize;
                let txt = std::str::from_utf8(&g.msg_buf[..n]).unwrap();
                println!(
                    "t={:>5.1}s v={:>3.0}km/h edge={} s={:>6.0} score={:>6.0} | {}",
                    i as f32 / 60.0,
                    g.hud[0],
                    g.trains[0].edge,
                    g.trains[0].s,
                    g.hud[8],
                    txt
                );
            }
        }
        let kmh = g.hud[0];
        assert!(kmh.is_finite());
        assert!(!g.inst.is_empty());
        assert!(g.inst.len() % 20 == 0);
        assert!(!g.cmds.is_empty());
        // uniforms sane
        for v in g.uni.iter() {
            assert!(v.is_finite(), "non-finite uniform");
        }
        // all trains still on valid track, AI trains actually circulating
        for (k, t) in g.trains.iter().enumerate() {
            assert!(t.s >= 0.0);
            assert!(t.edge < g.net.edges.len());
            assert!(t.s <= g.net.edges[t.edge].path.len);
            if !t.is_player {
                assert!(ai_moved[k] > 800.0, "AI train {} barely moved: {}m", k, ai_moved[k]);
            }
        }
        println!("travel: {:?}", &ai_moved[..g.trains.len()]);
        println!(
            "static verts: {}k floats, idx {}k, speed {:.0} km/h, score {}",
            g.world.static_mesh.verts.len() / 1000,
            g.world.static_mesh.idx.len() / 1000,
            kmh,
            g.hud[8]
        );
    }
}
