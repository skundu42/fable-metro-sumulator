# Fable Metro Simulator

<img src="web/logo.svg" width="96" align="right" alt="Fable Metro Simulator logo">

A lightweight 3D metro driving simulator for Chrome, built with **Rust → WebAssembly + WebGPU**.

![stack](https://img.shields.io/badge/rust-wasm32-orange) ![gpu](https://img.shields.io/badge/renderer-WebGPU-blue)

You drive an elevated metro line around a procedurally generated coastal city — river, bay,
harbor cranes, stadium, park hill, day/night cycle. Block signalling is enforced (pass a red
and the emergency brake slams on), the dispatcher re-routes the network while you drive, and
three AI trains share the tracks, so the signals actually mean something.

## Run it

```sh
./build.sh    # cargo build --release --target wasm32-unknown-unknown (+ copies the .wasm)
./serve.sh    # python http server on :8000
```

Open **http://localhost:8000** in Chrome (113+, WebGPU on by default). The `.wasm` is ~120 KB;
there are no JS dependencies, no bundler, no npm.

## How to play

| Key | Action |
| --- | --- |
| `W` / `↑` | throttle up a notch (P1–P4) |
| `S` / `↓` | brake a notch (B1–B4) |
| `Space` | emergency brake |
| `A` / `D` | set the junction ahead to the left / right route |
| `1` `2` `3` | chase / cab / orbit camera (drag + scroll in orbit) |
| `O` | autopilot — sit back and ride the line |
| `H` | horn |
| `P` / `Esc` | pause |

When you stop at a platform the camera steps out onto the platform: waiting passengers
walk to your doors and board (+5 each), arriving passengers step off and head for the
exits. A compact key guide sits at the bottom of the screen — hide it with ✕ (remembered).

- **Stop on the mark**: ease into each platform and stop inside the green zone — the closer
  to the mark, the more points. Blowing through a station costs you.
- **Obey signals**: yellow means the next block is occupied; red means stop. A SPAD
  (signal passed at danger) is −200 and an automatic emergency stop.
- **Watch the dispatcher**: junctions get thrown remotely ("Bay Jct now routes via Harbor"),
  changing which stations are on your route — the beacon and minimap always show your next stop.
- **Mind the limit**: the red roundel is the line speed; overspeed drains your score.

URL knobs: `?seed=123` (world variation), `?day=0.95` (jump to night), `?auto=1` (start on
autopilot), `?scale=0.8` (pin the render resolution), `?scaleMax=2` (raise/lower the adaptive
resolution ceiling, up to your display DPR), `?shadow=4096` (override shadow-map quality),
`?test=1` (autostart).

Rendering: a 3072² sun shadow map (texel-snapped ortho box tracking the train, 4-tap PCF,
clouds included so their shadows drift over the city), animated water with fresnel +
sun glitter in its own shader pass, ACES filmic tonemapping, height fog with sun
in-scattering, and a procedural sky with sun disc and night stars — all in two render
passes plus sky, 4×MSAA.

Performance: the renderer adapts its resolution at runtime to hold ~60 fps — it starts
at up to 2× CSS pixels by default (or your display DPR, if lower) and steps down 18% whenever
frame times slip under ~53 fps (and recovers cautiously; see the "fps · render" readout under
the score). The minimap now uses a high-DPI backing store too, while DOM/minimap updates stay
throttled off the render loop and the HUD avoids backdrop blurs entirely.

## Architecture

Everything that *is* the game lives in Rust, compiled to a zero-dependency `cdylib`
(no wasm-bindgen — a plain C ABI over shared linear memory):

```
src/
  math.rs     vectors, matrices (WebGPU 0..1 depth), RNG, value noise
  spline.rs   Catmull-Rom track paths, arc-length parameterised
  network.rs  directed track graph: edges, junctions/switches, blocks, signals, stations
  train.rs    train physics, occupancy marking, route lookahead, AI drivers
  world.rs    procedural terrain/city/harbor/stadium + all mesh generation
  game.rs     scoring, doors, dispatcher, SPAD logic, cameras, per-frame buffers
  lib.rs      C-ABI exports + native smoke test (cargo test)
web/
  gpu.js      thin WebGPU layer: 2 pipelines (scene + procedural sky), 4×MSAA
  main.js     input, HUD, minimap, WebAudio synth
  index.html  HUD layout
```

Per frame, JS calls `tick(dt, events, …)` and then reads straight out of WASM memory:
a 208-byte uniform block (camera, sun, fog, sky), an instance buffer (train cars, signal
lamps, clouds, the next-stop beacon), draw commands, HUD state, and minimap positions.
The static world (~9 MB of flat-shaded geometry: viaduct, rails, sleepers, terrain,
buildings with window strips, trees) is generated in Rust at init and uploaded once.

The signalling is a real block system: edges are divided into ~240 m track-circuit blocks,
occupancy is recomputed from every train's head/tail span each tick, and each signal shows
red/yellow/green from the occupancy of the blocks beyond it — through whatever way the
junctions currently point.

## Deploy

The game is a fully static site — everything deployable lives in `web/` (no runtime JS
dependencies, no bundler, no server code). The generated `web/metro_sim.wasm` is committed
so repository-based static deployments include it. After changing Rust code, run
`./build.sh` and commit the refreshed WASM file.

```sh
./build.sh    # refresh web/metro_sim.wasm from the Rust sources

# Cloudflare Workers static assets:
npm install
npm run deploy

# Other static hosts:
#   Cloudflare Pages / Netlify : drag-and-drop the web/ folder
#   GitHub Pages               : publish web/ as the site root
#   Vercel                     : `vercel deploy web/`
#   any nginx/caddy            : serve web/ as the docroot
```

For a Git-connected Cloudflare Worker, use the repository root, leave the dashboard build
command empty, and keep the default deploy command (`npx wrangler deploy`). The Worker name
must match the `name` in `wrangler.jsonc`.

Requirements on the host: HTTPS (WebGPU needs a secure context; localhost is exempt) and
nothing else. The loader validates the downloaded WASM before starting, and all asset paths
are relative so it works from a subpath.

## Tests

`cargo test` runs the whole simulation natively (no browser): builds the world, rides the
autopilot for 6 simulated minutes, and asserts stations get served, AI trains keep
circulating and every output buffer stays sane.

## Credits

Created by **Sandipan Kundu** — [@SandipanKundu42](https://x.com/SandipanKundu42).
Built with Rust, WebAssembly and WebGPU; no external assets or libraries.
