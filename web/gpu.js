// Thin WebGPU presentation layer. All geometry, transforms and uniforms are
// produced by the Rust/WASM simulation; this file only uploads and draws.
//
// Passes per frame:
//   1. sun shadow map (depth-only ortho pass over land + dynamic objects)
//   2. main pass: land/objects (shadowed, ACES tonemapped), animated water, sky

const DEFAULT_SCALE_MAX = 2.0;
const DEFAULT_SHADOW_SIZE = 3072;
const MAX_SHADOW_SIZE = 4096;
const SHADOW_SIZE_STEP = 256;
const clamp = (x, lo, hi) => Math.max(lo, Math.min(x, hi));
const snapShadowSize = (x) => {
  if (!Number.isFinite(x)) return DEFAULT_SHADOW_SIZE;
  return Math.round(clamp(x, 1024, MAX_SHADOW_SIZE) / SHADOW_SIZE_STEP) * SHADOW_SIZE_STEP;
};

const makeShader = (shadowSize) => {
  const shadowTexel = (1 / shadowSize).toFixed(10);
  return /* wgsl */ `
struct U {
  viewProj : mat4x4f,
  camPos   : vec4f, // xyz, w = time
  camRight : vec4f, // xyz, w = tan(fov/2)
  camUp    : vec4f, // xyz, w = aspect
  camFwd   : vec4f, // xyz, w = night factor
  sunDir   : vec4f,
  sunCol   : vec4f,
  ambient  : vec4f,
  fog      : vec4f, // rgb, w = density
  skyTop   : vec4f,
  lightVP  : mat4x4f,
  shadowP  : vec4f, // x = world texel, y = strength
};
@group(0) @binding(0) var<uniform> u : U;
@group(0) @binding(1) var shadowTex : texture_depth_2d;
@group(0) @binding(2) var shadowSamp : sampler_comparison;

struct VOut {
  @builtin(position) cp : vec4f,
  @location(0) wp   : vec3f,
  @location(1) nrm  : vec3f,
  @location(2) col  : vec3f,
  @location(3) emis : f32,
};

fn modelOf(m0 : vec4f, m1 : vec4f, m2 : vec4f, m3 : vec4f) -> mat4x4f {
  return mat4x4f(m0, m1, m2, m3);
}

@vertex
fn vs(
  @location(0) pos : vec3f, @location(1) nrm : vec3f, @location(2) col : vec4f,
  @location(3) m0 : vec4f, @location(4) m1 : vec4f,
  @location(5) m2 : vec4f, @location(6) m3 : vec4f,
  @location(7) icol : vec4f,
) -> VOut {
  let wp = (modelOf(m0, m1, m2, m3) * vec4f(pos, 1.0)).xyz;
  var o : VOut;
  o.cp = u.viewProj * vec4f(wp, 1.0);
  o.wp = wp;
  o.nrm = (modelOf(m0, m1, m2, m3) * vec4f(nrm, 0.0)).xyz;
  o.col = col.rgb * icol.rgb;
  o.emis = col.a * icol.a;
  return o;
}

// depth-only pass into the shadow map
@vertex
fn vs_depth(
  @location(0) pos : vec3f, @location(1) nrm : vec3f, @location(2) col : vec4f,
  @location(3) m0 : vec4f, @location(4) m1 : vec4f,
  @location(5) m2 : vec4f, @location(6) m3 : vec4f,
  @location(7) icol : vec4f,
) -> @builtin(position) vec4f {
  let wp = (modelOf(m0, m1, m2, m3) * vec4f(pos, 1.0)).xyz;
  return u.lightVP * vec4f(wp, 1.0);
}

fn shadowFactor(wp : vec3f, n : vec3f) -> f32 {
  let sp = u.lightVP * vec4f(wp + n * u.shadowP.x * 2.2, 1.0);
  let uv = sp.xy * vec2f(0.5, -0.5) + vec2f(0.5, 0.5);
  let inMap = step(0.001, uv.x) * step(uv.x, 0.999) * step(0.001, uv.y) * step(uv.y, 0.999);
  let z = sp.z - 0.002;
  let t = ${shadowTexel};
  var s = 0.0;
  s += textureSampleCompareLevel(shadowTex, shadowSamp, uv + vec2f(-t, -t) * 0.7, z);
  s += textureSampleCompareLevel(shadowTex, shadowSamp, uv + vec2f( t, -t) * 0.7, z);
  s += textureSampleCompareLevel(shadowTex, shadowSamp, uv + vec2f(-t,  t) * 0.7, z);
  s += textureSampleCompareLevel(shadowTex, shadowSamp, uv + vec2f( t,  t) * 0.7, z);
  s *= 0.25;
  // fade to lit at the edge of the shadow box
  let edge = smoothstep(0.0, 0.07, min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y)));
  return mix(1.0, mix(1.0, s, u.shadowP.y), edge * inMap);
}

fn aces(c : vec3f) -> vec3f {
  // exposure + saturation lift to counter the filmic curve's flattening
  var x = max(c, vec3f(0.0)) * 1.26;
  let lum = dot(x, vec3f(0.299, 0.587, 0.114));
  x = max(mix(vec3f(lum), x, 1.18), vec3f(0.0));
  let m = x * (2.51 * x + 0.03) / (x * (2.43 * x + 0.59) + 0.14);
  return pow(clamp(m, vec3f(0.0), vec3f(1.0)), vec3f(1.0 / 2.2));
}

fn applyFog(c : vec3f, wp : vec3f) -> vec3f {
  let toP = wp - u.camPos.xyz;
  let d = length(toP);
  // height fog: thicker near the ground
  let hf = 0.55 + 0.45 * exp(-max(wp.y, 0.0) * 0.004);
  let f = 1.0 - exp(-pow(d * u.fog.w * hf, 1.5));
  // in-scattering: fog glows toward the sun
  let sunAmt = pow(max(dot(toP / d, normalize(u.sunDir.xyz)), 0.0), 6.0);
  let fogCol = mix(u.fog.rgb, u.sunCol.rgb * 0.75 + u.fog.rgb * 0.35, sunAmt * 0.55);
  return mix(c, fogCol, f);
}

@fragment
fn fs(v : VOut) -> @location(0) vec4f {
  let n = normalize(v.nrm);
  let l = normalize(u.sunDir.xyz);
  let vd = normalize(u.camPos.xyz - v.wp);
  let sh = shadowFactor(v.wp, n);
  let diff = max(dot(n, l), 0.0) * sh;
  let h = normalize(l + vd);
  let spec = pow(max(dot(n, h), 0.0), 42.0) * 0.16 * sh;
  let hemi = u.ambient.rgb * (0.55 + 0.45 * (n.y * 0.5 + 0.5));
  var c = v.col * (hemi + u.sunCol.rgb * diff) + u.sunCol.rgb * spec;
  let night = u.camFwd.w;
  let boost = select(0.08 + 1.0 * night, 1.0, v.emis >= 0.95);
  c += v.col * v.emis * boost * 1.5;
  c = applyFog(c, v.wp);
  return vec4f(aces(c), 1.0);
}

// ---- animated water ----
fn waveH(p : vec2f, t : f32) -> f32 {
  return sin(p.x * 0.024 + t * 0.8) * 0.42
       + sin(p.y * 0.031 - t * 0.6) * 0.34
       + sin((p.x + p.y) * 0.017 + t * 0.45) * 0.3;
}

@vertex
fn vs_water(
  @location(0) pos : vec3f, @location(1) nrm : vec3f, @location(2) col : vec4f,
  @location(3) m0 : vec4f, @location(4) m1 : vec4f,
  @location(5) m2 : vec4f, @location(6) m3 : vec4f,
  @location(7) icol : vec4f,
) -> VOut {
  let t = u.camPos.w;
  var wp = pos;
  wp.y += waveH(pos.xz, t);
  var o : VOut;
  o.cp = u.viewProj * vec4f(wp, 1.0);
  o.wp = wp;
  o.nrm = vec3f(0.0, 1.0, 0.0);
  o.col = col.rgb;
  o.emis = 0.0;
  return o;
}

@fragment
fn fs_water(v : VOut) -> @location(0) vec4f {
  let t = u.camPos.w;
  let p = v.wp.xz;
  // fine ripple normal (independent of the coarse vertex swell)
  let e = 1.5;
  let h0 = sin(p.x * 0.21 + t * 1.7) * 0.18 + sin((p.x * 0.7 + p.y) * 0.13 - t * 1.1) * 0.14
         + sin(p.y * 0.17 + t * 1.3) * 0.16;
  let hx = sin((p.x + e) * 0.21 + t * 1.7) * 0.18 + sin(((p.x + e) * 0.7 + p.y) * 0.13 - t * 1.1) * 0.14
         + sin(p.y * 0.17 + t * 1.3) * 0.16;
  let hy = sin(p.x * 0.21 + t * 1.7) * 0.18 + sin((p.x * 0.7 + (p.y + e)) * 0.13 - t * 1.1) * 0.14
         + sin((p.y + e) * 0.17 + t * 1.3) * 0.16;
  let n = normalize(vec3f((h0 - hx) / e, 1.0, (h0 - hy) / e));
  let l = normalize(u.sunDir.xyz);
  let vd = normalize(u.camPos.xyz - v.wp);
  let sh = shadowFactor(v.wp, vec3f(0.0, 1.0, 0.0));
  // fresnel between deep water and sky/horizon colour
  let fres = pow(1.0 - max(dot(n, vd), 0.0), 3.0);
  let skyMix = mix(u.fog.rgb, u.skyTop.rgb, 0.4);
  var c = mix(v.col * (u.ambient.rgb * 0.9 + u.sunCol.rgb * 0.55 * sh), skyMix, 0.22 + 0.6 * fres);
  // sun glitter
  let hv = normalize(l + vd);
  c += u.sunCol.rgb * pow(max(dot(n, hv), 0.0), 180.0) * 1.6 * sh;
  c = applyFog(c, v.wp);
  return vec4f(aces(c), 1.0);
}

struct SkyOut {
  @builtin(position) cp : vec4f,
  @location(0) ndc : vec2f,
};

@vertex
fn vs_sky(@builtin(vertex_index) vi : u32) -> SkyOut {
  var p = array<vec2f, 3>(vec2f(-1.0, -3.0), vec2f(3.0, 1.0), vec2f(-1.0, 1.0));
  var o : SkyOut;
  o.cp = vec4f(p[vi], 0.9999, 1.0);
  o.ndc = p[vi];
  return o;
}

@fragment
fn fs_sky(v : SkyOut) -> @location(0) vec4f {
  let th = u.camRight.w;
  let asp = u.camUp.w;
  let dir = normalize(
    u.camFwd.xyz + u.camRight.xyz * (v.ndc.x * th * asp) + u.camUp.xyz * (v.ndc.y * th));
  let t = clamp(dir.y * 1.8 + 0.16, 0.0, 1.0);
  var c = mix(u.fog.rgb, u.skyTop.rgb, t);
  let l = normalize(u.sunDir.xyz);
  let sd = max(dot(dir, l), 0.0);
  c += u.sunCol.rgb * (pow(sd, 1400.0) * 2.4 + pow(sd, 14.0) * 0.11);
  let night = u.camFwd.w;
  if (night > 0.35 && dir.y > 0.01) {
    let sp = floor(dir * 290.0);
    let h = fract(sin(dot(sp, vec3f(12.9898, 78.233, 37.719))) * 43758.5453);
    if (h > 0.9974) {
      c += vec3f(0.9, 0.95, 1.0) * (night - 0.3) * 1.4 * fract(h * 91.7);
    }
  }
  return vec4f(aces(c), 1.0);
}
`;
};

const VTX_STRIDE = 40; // 10 floats
const INST_STRIDE = 80; // 20 floats
const INST_CAP = 512;
const UNI_BYTES = 288; // 72 floats
const SHADOW_KIND = 5;

export async function initGPU(canvas, wasm, opts = {}) {
  if (!navigator.gpu) {
    throw new Error('WebGPU is not available. Use Chrome 113+ (or enable chrome://flags/#enable-unsafe-webgpu).');
  }
  const adapter = await navigator.gpu.requestAdapter();
  if (!adapter) throw new Error('No WebGPU adapter found.');
  const device = await adapter.requestDevice();
  device.lost.then((info) => {
    if (info.reason !== 'destroyed') {
      document.getElementById('fatal').textContent = 'GPU device lost: ' + info.message;
      document.getElementById('fatal').style.display = 'block';
    }
  });

  const context = canvas.getContext('webgpu');
  const format = navigator.gpu.getPreferredCanvasFormat();
  context.configure({ device, format, alphaMode: 'opaque' });

  const dpr = window.devicePixelRatio || 1;
  const defaultScale = clamp(
    Number.isFinite(opts.initialScale) ? opts.initialScale : Math.min(dpr, DEFAULT_SCALE_MAX),
    0.5,
    dpr,
  );
  const shadowSize = snapShadowSize(opts.shadowSize ?? DEFAULT_SHADOW_SIZE);

  const mem = () => wasm.memory.buffer;
  const f32 = (p, n) => new Float32Array(mem(), p, n);
  const u32 = (p, n) => new Uint32Array(mem(), p, n);

  const mkBuf = (data, usage) => {
    const buf = device.createBuffer({ size: (data.byteLength + 3) & ~3, usage, mappedAtCreation: true });
    new data.constructor(buf.getMappedRange()).set(data);
    buf.unmap();
    return buf;
  };

  const staticVB = mkBuf(f32(wasm.svtx_ptr(), wasm.svtx_len()), GPUBufferUsage.VERTEX);
  const staticIB = mkBuf(u32(wasm.sidx_ptr(), wasm.sidx_len()), GPUBufferUsage.INDEX);
  const staticIdxCount = wasm.sidx_len();
  const waterStart = wasm.water_idx_start();
  const dynVB = mkBuf(f32(wasm.dvtx_ptr(), wasm.dvtx_len()), GPUBufferUsage.VERTEX);
  const dynIB = mkBuf(u32(wasm.didx_ptr(), wasm.didx_len()), GPUBufferUsage.INDEX);
  const kinds = Array.from(u32(wasm.kinds_ptr(), wasm.kinds_len())); // pairs: firstIdx, idxCount

  const ident = new Float32Array(20);
  ident[0] = ident[5] = ident[10] = ident[15] = 1;
  ident.set([1, 1, 1, 1], 16);
  const identBuf = mkBuf(ident, GPUBufferUsage.VERTEX);

  const instBuf = device.createBuffer({
    size: INST_CAP * INST_STRIDE,
    usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST,
  });
  const uniBuf = device.createBuffer({
    size: UNI_BYTES,
    usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
  });

  const shadowTex = device.createTexture({
    size: [shadowSize, shadowSize],
    format: 'depth24plus',
    usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING,
  });
  const shadowView = shadowTex.createView();
  const shadowSampler = device.createSampler({
    compare: 'less',
    magFilter: 'linear',
    minFilter: 'linear',
  });

  const module = device.createShaderModule({ code: makeShader(shadowSize) });
  const bgl = device.createBindGroupLayout({
    entries: [
      { binding: 0, visibility: GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT, buffer: {} },
      { binding: 1, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: 'depth' } },
      { binding: 2, visibility: GPUShaderStage.FRAGMENT, sampler: { type: 'comparison' } },
    ],
  });
  const layout = device.createPipelineLayout({ bindGroupLayouts: [bgl] });
  const bindGroup = device.createBindGroup({
    layout: bgl,
    entries: [
      { binding: 0, resource: { buffer: uniBuf } },
      { binding: 1, resource: shadowView },
      { binding: 2, resource: shadowSampler },
    ],
  });

  // the depth pass renders INTO the shadow texture, so it must not have it
  // bound for sampling — separate uniform-only bind group
  const bglDepth = device.createBindGroupLayout({
    entries: [{ binding: 0, visibility: GPUShaderStage.VERTEX, buffer: {} }],
  });
  const depthLayout = device.createPipelineLayout({ bindGroupLayouts: [bglDepth] });
  const depthBindGroup = device.createBindGroup({
    layout: bglDepth,
    entries: [{ binding: 0, resource: { buffer: uniBuf } }],
  });

  const vertexBuffers = [
    {
      arrayStride: VTX_STRIDE,
      attributes: [
        { shaderLocation: 0, offset: 0, format: 'float32x3' },
        { shaderLocation: 1, offset: 12, format: 'float32x3' },
        { shaderLocation: 2, offset: 24, format: 'float32x4' },
      ],
    },
    {
      arrayStride: INST_STRIDE,
      stepMode: 'instance',
      attributes: [
        { shaderLocation: 3, offset: 0, format: 'float32x4' },
        { shaderLocation: 4, offset: 16, format: 'float32x4' },
        { shaderLocation: 5, offset: 32, format: 'float32x4' },
        { shaderLocation: 6, offset: 48, format: 'float32x4' },
        { shaderLocation: 7, offset: 64, format: 'float32x4' },
      ],
    },
  ];

  const scenePipe = device.createRenderPipeline({
    layout,
    vertex: { module, entryPoint: 'vs', buffers: vertexBuffers },
    fragment: { module, entryPoint: 'fs', targets: [{ format }] },
    primitive: { topology: 'triangle-list', cullMode: 'none' },
    depthStencil: { format: 'depth24plus', depthWriteEnabled: true, depthCompare: 'less' },
    multisample: { count: 4 },
  });

  const waterPipe = device.createRenderPipeline({
    layout,
    vertex: { module, entryPoint: 'vs_water', buffers: vertexBuffers },
    fragment: { module, entryPoint: 'fs_water', targets: [{ format }] },
    primitive: { topology: 'triangle-list', cullMode: 'none' },
    depthStencil: { format: 'depth24plus', depthWriteEnabled: true, depthCompare: 'less' },
    multisample: { count: 4 },
  });

  const skyPipe = device.createRenderPipeline({
    layout,
    vertex: { module, entryPoint: 'vs_sky' },
    fragment: { module, entryPoint: 'fs_sky', targets: [{ format }] },
    primitive: { topology: 'triangle-list' },
    depthStencil: { format: 'depth24plus', depthWriteEnabled: false, depthCompare: 'less-equal' },
    multisample: { count: 4 },
  });

  const depthPipe = device.createRenderPipeline({
    layout: depthLayout,
    vertex: { module, entryPoint: 'vs_depth', buffers: vertexBuffers },
    primitive: { topology: 'triangle-list', cullMode: 'none' },
    depthStencil: { format: 'depth24plus', depthWriteEnabled: true, depthCompare: 'less' },
  });

  let msaaTex = null;
  let depthTex = null;
  let w = 0;
  let h = 0;
  // render-resolution multiplier (device pixels per CSS pixel); adapted at
  // runtime by main.js to hold the frame-rate floor
  let renderScale = defaultScale;

  function resize() {
    const nw = Math.max(1, Math.floor(canvas.clientWidth * renderScale));
    const nh = Math.max(1, Math.floor(canvas.clientHeight * renderScale));
    if (nw === w && nh === h) return;
    w = nw;
    h = nh;
    canvas.width = w;
    canvas.height = h;
    msaaTex?.destroy();
    depthTex?.destroy();
    msaaTex = device.createTexture({
      size: [w, h],
      sampleCount: 4,
      format,
      usage: GPUTextureUsage.RENDER_ATTACHMENT,
    });
    depthTex = device.createTexture({
      size: [w, h],
      sampleCount: 4,
      format: 'depth24plus',
      usage: GPUTextureUsage.RENDER_ATTACHMENT,
    });
  }

  function drawDynamics(pass, cmds, skipShadowKind) {
    for (let i = 0; i + 2 < cmds.length; i += 3) {
      const kind = cmds[i];
      if (skipShadowKind && kind === SHADOW_KIND) continue;
      const count = cmds[i + 2];
      if (count === 0) continue;
      pass.drawIndexed(kinds[kind * 2 + 1], count, kinds[kind * 2], 0, cmds[i + 1]);
    }
  }

  function frame() {
    resize();
    device.queue.writeBuffer(uniBuf, 0, mem(), wasm.uni_ptr(), UNI_BYTES);
    const instLen = wasm.inst_len();
    if (instLen > 0) {
      device.queue.writeBuffer(instBuf, 0, mem(), wasm.inst_ptr(), Math.min(instLen, INST_CAP * 20) * 4);
    }
    const cmds = u32(wasm.cmds_ptr(), wasm.cmds_len());

    const enc = device.createCommandEncoder();

    // ---- pass 1: shadow map ----
    {
      const pass = enc.beginRenderPass({
        colorAttachments: [],
        depthStencilAttachment: {
          view: shadowView,
          depthLoadOp: 'clear',
          depthStoreOp: 'store',
          depthClearValue: 1.0,
        },
      });
      pass.setPipeline(depthPipe);
      pass.setBindGroup(0, depthBindGroup);
      pass.setVertexBuffer(0, staticVB);
      pass.setVertexBuffer(1, identBuf);
      pass.setIndexBuffer(staticIB, 'uint32');
      pass.drawIndexed(waterStart); // land only — water casts no shadow
      pass.setVertexBuffer(0, dynVB);
      pass.setVertexBuffer(1, instBuf);
      pass.setIndexBuffer(dynIB, 'uint32');
      drawDynamics(pass, cmds, true);
      pass.end();
    }

    // ---- pass 2: scene ----
    const pass = enc.beginRenderPass({
      colorAttachments: [
        {
          view: msaaTex.createView(),
          resolveTarget: context.getCurrentTexture().createView(),
          loadOp: 'clear',
          storeOp: 'discard',
          clearValue: { r: 0, g: 0, b: 0, a: 1 },
        },
      ],
      depthStencilAttachment: {
        view: depthTex.createView(),
        depthLoadOp: 'clear',
        depthStoreOp: 'discard',
        depthClearValue: 1.0,
      },
    });

    pass.setBindGroup(0, bindGroup);
    // static land
    pass.setPipeline(scenePipe);
    pass.setVertexBuffer(0, staticVB);
    pass.setVertexBuffer(1, identBuf);
    pass.setIndexBuffer(staticIB, 'uint32');
    pass.drawIndexed(waterStart);
    // dynamic instances
    pass.setVertexBuffer(0, dynVB);
    pass.setVertexBuffer(1, instBuf);
    pass.setIndexBuffer(dynIB, 'uint32');
    drawDynamics(pass, cmds, true);
    // animated water
    pass.setPipeline(waterPipe);
    pass.setVertexBuffer(0, staticVB);
    pass.setVertexBuffer(1, identBuf);
    pass.setIndexBuffer(staticIB, 'uint32');
    pass.drawIndexed(staticIdxCount - waterStart, 1, waterStart, 0, 0);
    // sky last
    pass.setPipeline(skyPipe);
    pass.draw(3);
    pass.end();
    device.queue.submit([enc.finish()]);
  }

  function setScale(s) {
    if (!Number.isFinite(s)) return;
    renderScale = clamp(s, 0.5, window.devicePixelRatio || 1);
  }

  return { frame, setScale, getScale: () => renderScale };
}
