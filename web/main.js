import { initGPU } from './gpu.js';

// event bits, matching src/game.rs
const EV = {
  NOTCH_UP: 1, NOTCH_DN: 2, EB: 4, ROUTE_L: 8, ROUTE_R: 16,
  HORN: 32, CAM0: 64, CAM1: 128, CAM2: 256, PAUSE: 512, AUTO: 1024,
};
// hud slot indices, matching src/game.rs build_hud()
const H = {
  SPEED: 0, LIMIT: 1, NOTCH: 2, SIG_ASPECT: 3, SIG_DIST: 4, PLAT_OFF: 5,
  STN_ID: 6, DOOR_T: 7, SCORE: 8, CAM: 9, PAUSED: 10, DAY: 11,
  HORN_CT: 12, CHIME_CT: 13, SPAD_CT: 14, CLICK_CT: 15,
  JCT_ON: 16, JCT_DIST: 17, JCT_RIGHT: 18, JCT_LOCK: 19, OVERSPEED: 20,
  MSG_GEN: 21, MSG_LEN: 22, MSG_SEV: 23, EB: 26, BUZZ_CT: 27,
  SPEED_MS: 28, STN_DIST: 29,
};

const qs = new URLSearchParams(location.search);
const TEST = qs.has('test');
const $ = (id) => document.getElementById(id);
const clamp = (x, lo, hi) => Math.max(lo, Math.min(x, hi));

function fatal(msg) {
  const el = $('fatal');
  el.textContent = 'Fable Metro Simulator could not start:\n\n' + msg;
  el.style.display = 'block';
  if (TEST) document.title = 'METRO_ERR ' + msg;
}
window.addEventListener('error', (e) => fatal(e.message));
window.addEventListener('unhandledrejection', (e) => fatal(String(e.reason)));

// ---------------- sound ----------------
class SoundKit {
  start() {
    try {
      const ctx = new (window.AudioContext || window.webkitAudioContext)();
      this.ctx = ctx;
      this.master = ctx.createGain();
      this.master.gain.value = 0.5;
      this.master.connect(ctx.destination);
      const len = ctx.sampleRate * 1.2;
      const buf = ctx.createBuffer(1, len, ctx.sampleRate);
      const d = buf.getChannelData(0);
      for (let i = 0; i < len; i++) d[i] = Math.random() * 2 - 1;
      const src = ctx.createBufferSource();
      src.buffer = buf;
      src.loop = true;
      this.bp = ctx.createBiquadFilter();
      this.bp.type = 'bandpass';
      this.bp.frequency.value = 300;
      this.bp.Q.value = 0.7;
      this.roll = ctx.createGain();
      this.roll.gain.value = 0;
      src.connect(this.bp).connect(this.roll).connect(this.master);
      src.start();
      this.ok = true;
    } catch (e) { /* sound is optional */ }
  }
  update(v) {
    if (!this.ok) return;
    this.roll.gain.value = Math.min(0.15, v * 0.005);
    this.bp.frequency.value = 230 + v * 16;
  }
  beep(freq, dur, type = 'sine', vol = 0.2, slide = 0) {
    if (!this.ok) return;
    const ctx = this.ctx;
    const o = ctx.createOscillator();
    o.type = type;
    o.frequency.setValueAtTime(freq, ctx.currentTime);
    if (slide) o.frequency.linearRampToValueAtTime(Math.max(40, freq + slide), ctx.currentTime + dur);
    const g = ctx.createGain();
    g.gain.setValueAtTime(0.0001, ctx.currentTime);
    g.gain.linearRampToValueAtTime(vol, ctx.currentTime + 0.02);
    g.gain.exponentialRampToValueAtTime(0.001, ctx.currentTime + dur);
    o.connect(g).connect(this.master);
    o.start();
    o.stop(ctx.currentTime + dur + 0.05);
  }
  horn() { this.beep(233, 1.0, 'sawtooth', 0.22); this.beep(311, 1.0, 'sawtooth', 0.18); }
  chime() { this.beep(880, 0.22, 'sine', 0.16); setTimeout(() => this.beep(659, 0.3, 'sine', 0.16), 170); }
  spad() { this.beep(170, 1.1, 'square', 0.22, -90); }
  buzz() { this.beep(220, 0.3, 'square', 0.1); }
  click() { this.beep(1300, 0.05, 'triangle', 0.12); }
}

// ---------------- boot ----------------
const stage = (s) => { if (TEST) document.title = 'STAGE:' + s; };

async function loadWasm() {
  const url = new URL('./metro_sim.wasm', import.meta.url);
  const response = await fetch(url);
  if (!response.ok) {
    throw new Error(
      `Could not load ${url.pathname}: HTTP ${response.status} ${response.statusText}. ` +
      'Run ./build.sh before deploying and include web/metro_sim.wasm in the deployment.'
    );
  }

  // Buffering this small module also lets us detect hosts that return an empty
  // response or an HTML fallback with a misleading 200 status.
  const bytes = await response.arrayBuffer();
  const magic = new Uint8Array(bytes, 0, Math.min(4, bytes.byteLength));
  if (bytes.byteLength < 4 || magic[0] !== 0x00 || magic[1] !== 0x61 ||
      magic[2] !== 0x73 || magic[3] !== 0x6d) {
    throw new Error(
      `${url.pathname} returned ${bytes.byteLength} bytes, but not a WebAssembly module. ` +
      'Run ./build.sh before deploying and include web/metro_sim.wasm in the deployment.'
    );
  }

  return WebAssembly.instantiate(bytes, {});
}

async function boot() {
  stage('fetch');
  const { instance } = await loadWasm();
  const wasm = instance.exports;
  const seed = qs.has('seed') ? Number(qs.get('seed')) >>> 0 : (TEST ? 12345 : (Date.now() & 0xffffffff) >>> 0);
  stage('init');
  wasm.init(seed);
  if (qs.has('day')) wasm.set_day(Number(qs.get('day')));

  const canvas = $('gl');
  const dpr = window.devicePixelRatio || 1;
  const scaleMaxQ = Number(qs.get('scaleMax'));
  const shadowSizeQ = Number(qs.get('shadow'));
  const fixedScale = Number(qs.get('scale'));
  const hasFixedScale = Number.isFinite(fixedScale);
  const scaleMax = clamp(Number.isFinite(scaleMaxQ) ? scaleMaxQ : Math.min(dpr, 2.0), 0.5, dpr);
  const shadowSize = Math.round(clamp(Number.isFinite(shadowSizeQ) ? shadowSizeQ : 3072, 1024, 4096) / 256) * 256;
  stage('gpu');
  const gpu = await initGPU(canvas, wasm, { initialScale: scaleMax, shadowSize });
  stage('ready');

  const mem = () => wasm.memory.buffer;
  const hud = () => new Float32Array(mem(), wasm.hud_ptr(), 40);
  const names = new TextDecoder()
    .decode(new Uint8Array(mem(), wasm.names_ptr(), wasm.names_len()))
    .split('\n');
  const mapPts = Array.from(new Float32Array(mem(), wasm.map_pts_ptr(), wasm.map_pts_len()));
  const mapStn = Array.from(new Float32Array(mem(), wasm.map_stn_ptr(), wasm.map_stn_len()));

  // ---------------- input ----------------
  let events = 0;
  let mdx = 0, mdy = 0, wheel = 0;
  const keyBits = {
    KeyW: EV.NOTCH_UP, ArrowUp: EV.NOTCH_UP,
    KeyS: EV.NOTCH_DN, ArrowDown: EV.NOTCH_DN,
    Space: EV.EB,
    KeyA: EV.ROUTE_L, ArrowLeft: EV.ROUTE_L,
    KeyD: EV.ROUTE_R, ArrowRight: EV.ROUTE_R,
    KeyH: EV.HORN,
    Digit1: EV.CAM0, Digit2: EV.CAM1, Digit3: EV.CAM2,
    KeyP: EV.PAUSE, Escape: EV.PAUSE,
    KeyO: EV.AUTO,
  };
  window.addEventListener('keydown', (e) => {
    const bit = keyBits[e.code];
    if (bit !== undefined) {
      if (e.repeat && bit !== EV.NOTCH_UP && bit !== EV.NOTCH_DN) return;
      events |= bit;
      e.preventDefault();
    }
  });
  let dragging = false;
  canvas.addEventListener('pointerdown', (e) => { dragging = true; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointerup', () => { dragging = false; });
  canvas.addEventListener('pointermove', (e) => {
    if (dragging) { mdx += e.movementX; mdy += e.movementY; }
  });
  window.addEventListener('wheel', (e) => { wheel += e.deltaY; }, { passive: true });

  // ---------------- HUD elements ----------------
  const notchEl = $('notch');
  const bars = [];
  for (let i = -4; i <= 4; i++) {
    const b = document.createElement('i');
    b.className = i === 0 ? 'n' : i > 0 ? 'p' : 'b';
    b.dataset.lvl = i;
    notchEl.appendChild(b);
    bars.push(b);
  }
  const toasts = $('toasts');
  function toast(text, sev) {
    const t = document.createElement('div');
    t.className = 'toast' + (sev === 2 ? ' good' : sev === 3 ? ' bad' : '');
    t.textContent = text;
    toasts.prepend(t);
    while (toasts.children.length > 3) toasts.lastChild.remove();
    setTimeout(() => { t.style.opacity = '0'; }, 3200);
    setTimeout(() => t.remove(), 4000);
  }

  // ---------------- minimap ----------------
  const map = $('map');
  const mctx = map.getContext('2d');
  const MAP_W = map.width;
  const MAP_H = map.height;
  function resizeMapCanvas() {
    const dpr = window.devicePixelRatio || 1;
    map.style.width = MAP_W + 'px';
    map.style.height = MAP_H + 'px';
    map.width = Math.max(1, Math.round(MAP_W * dpr));
    map.height = Math.max(1, Math.round(MAP_H * dpr));
    mctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
  resizeMapCanvas();
  window.addEventListener('resize', resizeMapCanvas);
  let mnx = 1e9, mxx = -1e9, mnz = 1e9, mxz = -1e9;
  {
    let i = 1;
    const nPolys = mapPts[0];
    for (let p = 0; p < nPolys; p++) {
      const n = mapPts[i++];
      for (let k = 0; k < n; k++) {
        const x = mapPts[i++], z = mapPts[i++];
        mnx = Math.min(mnx, x); mxx = Math.max(mxx, x);
        mnz = Math.min(mnz, z); mxz = Math.max(mxz, z);
      }
    }
  }
  const PAD = 14;
  const mscale = Math.min((MAP_W - PAD * 2) / (mxx - mnx), (MAP_H - PAD * 2) / (mxz - mnz));
  const mox = (MAP_W - (mxx - mnx) * mscale) / 2;
  const moz = (MAP_H - (mxz - mnz) * mscale) / 2;
  const MX = (x) => mox + (x - mnx) * mscale;
  const MZ = (z) => MAP_H - (moz + (z - mnz) * mscale);

  function drawMap(h) {
    const dpr = window.devicePixelRatio || 1;
    mctx.setTransform(1, 0, 0, 1, 0, 0);
    mctx.clearRect(0, 0, map.width, map.height);
    mctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    mctx.lineWidth = 2;
    mctx.strokeStyle = 'rgba(140,160,175,0.85)';
    mctx.lineJoin = 'round';
    let i = 1;
    const nPolys = mapPts[0];
    for (let p = 0; p < nPolys; p++) {
      const n = mapPts[i++];
      mctx.beginPath();
      for (let k = 0; k < n; k++) {
        const x = MX(mapPts[i++]), y = MZ(mapPts[i++]);
        k === 0 ? mctx.moveTo(x, y) : mctx.lineTo(x, y);
      }
      mctx.stroke();
    }
    // stations
    const nextId = h[H.STN_ID] | 0;
    for (let s = 0; s < mapStn.length / 2; s++) {
      const x = MX(mapStn[s * 2]), y = MZ(mapStn[s * 2 + 1]);
      mctx.fillStyle = '#dfe7ec';
      mctx.beginPath();
      mctx.arc(x, y, 2.6, 0, 7);
      mctx.fill();
      if (s === nextId) {
        mctx.strokeStyle = '#3fe0c5';
        mctx.lineWidth = 2;
        mctx.beginPath();
        mctx.arc(x, y, 5.5 + Math.sin(performance.now() / 220) * 1.5, 0, 7);
        mctx.stroke();
      }
    }
    // trains + junction chevrons
    const dynLen = wasm.map_dyn_len();
    const dyn = new Float32Array(mem(), wasm.map_dyn_ptr(), dynLen);
    const nTrains = h[24];
    for (let t = 0; t < nTrains; t++) {
      const x = MX(dyn[t * 4]), y = MZ(dyn[t * 4 + 1]);
      const hd = dyn[t * 4 + 2];
      const isPl = dyn[t * 4 + 3] > 0.5;
      if (isPl) {
        const dx = Math.sin(hd), dz = Math.cos(hd);
        const ux = dx, uy = -dz; // screen dir
        const px = -uy, py = ux;
        mctx.fillStyle = '#3fe0c5';
        mctx.beginPath();
        mctx.moveTo(x + ux * 7, y + uy * 7);
        mctx.lineTo(x + px * 4 - ux * 5, y + py * 4 - uy * 5);
        mctx.lineTo(x - px * 4 - ux * 5, y - py * 4 - uy * 5);
        mctx.fill();
      } else {
        mctx.fillStyle = '#ffb02e';
        mctx.beginPath();
        mctx.arc(x, y, 3.4, 0, 7);
        mctx.fill();
      }
    }
    const nJct = h[25];
    for (let j = 0; j < nJct; j++) {
      const o = nTrains * 4 + j * 4;
      const x = MX(dyn[o]), y = MZ(dyn[o + 1]);
      const ux = dyn[o + 2], uy = -dyn[o + 3];
      const l = Math.hypot(ux, uy) || 1;
      const dx = ux / l, dy = uy / l;
      mctx.strokeStyle = '#7fd4ff';
      mctx.lineWidth = 2;
      mctx.beginPath();
      mctx.moveTo(x, y);
      mctx.lineTo(x + dx * 11, y + dy * 11);
      mctx.moveTo(x + dx * 11, y + dy * 11);
      mctx.lineTo(x + dx * 6 - dy * 3.5, y + dy * 6 + dx * 3.5);
      mctx.moveTo(x + dx * 11, y + dy * 11);
      mctx.lineTo(x + dx * 6 + dy * 3.5, y + dy * 6 - dx * 3.5);
      mctx.stroke();
    }
  }

  // ---------------- per-frame HUD ----------------
  const sound = new SoundKit();
  const prevCt = { horn: 0, chime: 0, spad: 0, click: 0, buzz: 0 };
  let lastGen = 0;

  function updateHud(h) {
    $('speed').firstChild.textContent = Math.round(h[H.SPEED]);
    const limitEl = $('limit');
    limitEl.textContent = Math.round(h[H.LIMIT]);
    limitEl.classList.toggle('over', h[H.OVERSPEED] > 0.5);
    const notch = h[H.NOTCH] | 0;
    for (const b of bars) {
      const lvl = +b.dataset.lvl;
      b.classList.toggle('on', lvl !== 0 && ((lvl > 0 && notch >= lvl) || (lvl < 0 && notch <= lvl)));
    }
    $('eblamp').classList.toggle('on', h[H.EB] > 0.5);
    $('autochip').classList.toggle('on', h[30] > 0.5);

    // clock + score
    const mins = (h[H.DAY] * 24 * 60) | 0;
    $('clock').textContent = String((mins / 60) | 0).padStart(2, '0') + ':' + String(mins % 60).padStart(2, '0');
    $('score').textContent = Math.round(h[H.SCORE]);

    // next station
    const sid = h[H.STN_ID] | 0;
    $('stname').textContent = sid >= 0 ? names[sid] : '—';
    $('stdist').textContent = sid >= 0 && h[H.STN_DIST] >= 0 ? Math.max(0, Math.round(h[H.STN_DIST])) + ' m' : '';

    // signal
    const asp = h[H.SIG_ASPECT] | 0;
    const lamp = $('siglamp');
    const colors = ['#222', '#3ddc6f', '#ffb02e', '#ff4d4f'];
    lamp.style.background = colors[asp] || '#222';
    lamp.style.boxShadow = asp ? `0 0 14px ${colors[asp]}` : 'none';
    $('sigdist').textContent = asp && h[H.SIG_DIST] >= 0 ? Math.round(h[H.SIG_DIST]) + ' m' : '—';

    // junction widget
    const jct = $('jct');
    if (h[H.JCT_ON] > 0.5) {
      jct.style.display = 'block';
      jct.classList.toggle('locked', h[H.JCT_LOCK] > 0.5);
      $('jl').classList.toggle('sel', h[H.JCT_RIGHT] < 0.5);
      $('jr').classList.toggle('sel', h[H.JCT_RIGHT] > 0.5);
      $('jname').textContent =
        (h[H.JCT_LOCK] > 0.5 ? 'LOCKED · ' : 'JUNCTION · ') + Math.round(h[H.JCT_DIST]) + ' m';
    } else {
      jct.style.display = 'none';
    }

    // platform alignment
    const off = h[H.PLAT_OFF];
    const plat = $('platform');
    if (Math.abs(off) < 110 && h[H.DOOR_T] <= 0) {
      plat.style.display = 'block';
      const px = Math.max(-1, Math.min(1, off / 100));
      $('platdot').style.left = 50 - px * 50 + '%';
      $('platlbl').textContent = Math.abs(off) <= 9
        ? (h[H.SPEED] < 0.5 ? 'STOPPED ON THE MARK' : 'IN ZONE — STOP NOW')
        : 'ALIGN WITH PLATFORM · ' + Math.round(off) + ' m';
    } else {
      plat.style.display = 'none';
    }

    // doors
    const doors = $('doors');
    if (h[H.DOOR_T] > 0) {
      doors.style.display = 'block';
      $('doort').textContent = h[H.DOOR_T].toFixed(1);
    } else {
      doors.style.display = 'none';
    }

    $('paused').style.display = h[H.PAUSED] > 0.5 ? 'flex' : 'none';

    // messages
    if (h[H.MSG_GEN] !== lastGen) {
      lastGen = h[H.MSG_GEN];
      const n = h[H.MSG_LEN] | 0;
      const txt = new TextDecoder().decode(new Uint8Array(mem(), wasm.msg_ptr(), n));
      toast(txt, h[H.MSG_SEV] | 0);
    }

    // sounds
    sound.update(h[H.SPEED_MS]);
    const trig = (key, idx, fn) => {
      if (h[idx] > prevCt[key]) fn.call(sound);
      prevCt[key] = h[idx];
    };
    trig('horn', H.HORN_CT, sound.horn);
    trig('chime', H.CHIME_CT, sound.chime);
    trig('spad', H.SPAD_CT, sound.spad);
    trig('click', H.CLICK_CT, sound.click);
    trig('buzz', H.BUZZ_CT, sound.buzz);
  }

  // ---------------- main loop ----------------
  let last = performance.now();
  let frames = 0;
  let started = false;

  // adaptive render resolution: hold ~60 fps by stepping the render scale
  // down quickly and back up cautiously (longer cooldown after a down-step)
  const SCALE_MAX = scaleMax;
  if (hasFixedScale) gpu.setScale(fixedScale);
  let emaDt = 16.7; // ms
  let lastAdjust = 0;
  let upCooldown = 0;

  function adaptScale(now) {
    if (hasFixedScale || now - lastAdjust < 2000) return;
    const s = gpu.getScale();
    if (emaDt > 19 && s > 0.55) {
      // under ~53 fps: drop resolution 18%
      gpu.setScale(s * 0.82);
      lastAdjust = now;
      upCooldown = now + 10000;
    } else if (emaDt < 17.0 && s < SCALE_MAX && now > upCooldown) {
      gpu.setScale(Math.min(SCALE_MAX, s * 1.1));
      lastAdjust = now;
    }
  }

  function loop(now) {
    const rawDt = now - last;
    const dt = Math.min(0.05, Math.max(0.0001, rawDt / 1000));
    last = now;
    emaDt = emaDt * 0.93 + Math.min(rawDt, 100) * 0.07;
    adaptScale(now);

    if (TEST && frames >= 30 && frames <= 33 && !qs.has('auto')) events |= EV.NOTCH_UP;
    if (frames === 25 && qs.has('auto')) events |= EV.AUTO;
    if (TEST && frames === 40 && qs.has('cam')) events |= EV.CAM0 << Number(qs.get('cam'));
    const aspect = canvas.clientWidth / Math.max(1, canvas.clientHeight);
    wasm.tick(dt, events, mdx, mdy, wheel, aspect);
    events = 0; mdx = 0; mdy = 0; wheel = 0;
    gpu.frame();
    // DOM and minimap are throttled — the 3D view runs every frame
    if (frames % 2 === 0) updateHud(hud());
    if (frames % 3 === 0) drawMap(hud());
    if (frames % 30 === 0) {
      $('fps').textContent =
        Math.round(1000 / Math.max(1, emaDt)) + ' fps · render ' + gpu.getScale().toFixed(2) + 'x';
    }
    frames++;
    window.__frames = frames;
    if (TEST && frames === 150) document.title = 'METRO_OK';
    requestAnimationFrame(loop);
  }

  function start() {
    if (started) return;
    started = true;
    $('start').style.display = 'none';
    sound.start();
    requestAnimationFrame((t) => { last = t; loop(t); });
  }

  // mini control guide: visible until the user hides it (remembered)
  const guide = $('guide');
  if (localStorage.getItem('sm-guide') === 'hidden') guide.classList.add('hidden');
  $('guidehide').onclick = () => {
    guide.classList.add('hidden');
    localStorage.setItem('sm-guide', 'hidden');
  };
  $('guideshow').onclick = () => {
    guide.classList.remove('hidden');
    localStorage.setItem('sm-guide', 'shown');
  };

  $('loading').textContent = 'ready';
  $('startbtn').onclick = start;
  if (TEST) start();
}

boot().catch((e) => fatal(e.message || String(e)));
