// The road as a real 3D scene (three.js). What is on it and where comes from motion.js; the colours are written to the screen as they are. Words,
// cards, badges and the traffic light are drawn over it on the 2D canvas (screen.js).
//
// World: x to the right, y up, z backward (three.js), in metres; the comma camera is at the middle of it on the road.
import * as THREE from 'three';
import * as M from './model.js';
import { EGO_MIDDLE_M, carShare, hushed } from './camera.js';
import { CAR_SCALE, CLEAR_M, DASH, EDGE_LINE_M, EDGE_RISE, EDGE_WIDE_M, EGO_LENGTH_M, LEAST, NOSE_M, PATH_HALF_M, TURN_M, WIDTH } from './look.js';
import { DASH_GLSL, SHUTTER_S, dashSoft, tailOf } from './blur.js';
import { rounded } from './lines.js';
import { readMesh, rolled } from './mesh.js';

export const BEHIND_M = -46;                                // how far behind us the road is drawn
const SMEAR_MOST_M = 0.8, SMEAR_LEAST = 0.45;       // how far a line is drawn out sideways (one that runs aside keeps its colour), and what is left of it then at least
const TAIL = [[1 / 3, 0.5], [2 / 3, 0.33], [1, 0.17]], NIGHT = 0.86;
const OURS = 'ego_ioniq5', THEIRS = 'clay_car';      // our car, and every other one: the radar does not tell what it is
const WARN_FROM_M = -13, WARN_TO_M = 14;
/** How strong the blind spot's colour is on the line between our lane and that car's: whole beside our car, gone at both ends. */
const warnAt = (forward) => M.smooth(forward, WARN_FROM_M, -6) * (1 - M.smooth(forward, 1, WARN_TO_M));

// ---------- shaders: each writes the palette's own colour values, no lights, no colour conversion ----------
const COMMON = `
precision highp float;
uniform vec3 uSide;      // the picture's left and right end and how far the road melts away toward them, in the screen's pixels
uniform vec3 uQuiet; uniform float uHush; uniform vec2 uTop;    // the corner with the words (its right end, its lower end from below, how soft) and how much of the road goes there; where the road is gone at the top and where it is whole
uniform vec4 uCard; uniform float uCardShow;      // the next turn's card beside them (its left, right, lower and upper end), and whether it is there
float soft(float t) { t = clamp(t, 0.0, 1.0); return t * t * (3.0 - 2.0 * t); }
float words() {
  vec2 p = gl_FragCoord.xy; float s = 0.5 * uQuiet.z;
  return (1.0 - uHush * soft((uQuiet.x + uQuiet.z - p.x) / uQuiet.z) * soft((p.y - uQuiet.y + uQuiet.z) / uQuiet.z))
    * (1.0 - uHush * uCardShow * soft((p.x - uCard.x) / s + 1.0) * soft((uCard.y - p.x) / s + 1.0) * soft((p.y - uCard.z) / s + 1.0) * soft((uCard.w - p.y) / s + 1.0));
}
float sides() {
  vec2 p = gl_FragCoord.xy;
  return soft(min(p.x - uSide.x, uSide.y - p.x) / uSide.z) * soft((uTop.x - p.y) / (uTop.x - uTop.y)) * words();
}
float away(float f) { return 1.0 - soft((f - ${CLEAR_M.toFixed(1)}) / ${(M.SCENE_FAR_M - CLEAR_M).toFixed(1)}); }
float behind(float f) { return soft((f + ${(-BEHIND_M).toFixed(1)}) / 30.0); }
`;
const FLAT = `
attribute vec2 at;
varying vec2 vAt;
void main() { vAt = at; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const GROUND = `
uniform vec3 uFar, uNear, uGround;
varying vec2 vAt;
void main() {
  gl_FragColor = vec4(mix(uNear, uFar, soft((length(vAt - vec2(0.0, uGround.z)) - uGround.x) / uGround.y)), 1.0);
}`;
const AREA_VERTEX = `
attribute vec2 at; attribute vec3 look;    // look: metres (or share) across, what it is, strength
varying float vF; varying vec3 vLook;
void main() { vF = at.y; vLook = look; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const AREA = `
uniform vec4 uRoad, uEdge, uRise;       // uRise: metres outside of the road where the band begins, is whole, begins to go and is gone
varying float vF; varying vec3 vLook;
float glow(float d) {       // too thin to be a band it goes before the line beside it does
  return soft((d - uRise.x) / (uRise.y - uRise.x)) * (1.0 - soft((d - uRise.z) / (uRise.w - uRise.z))) * soft((${EDGE_WIDE_M.toFixed(2)} / max(fwidth(d), 0.001) - 1.5) / 5.0);
}
void main() {
  vec3 c = uRoad.rgb; float a = uRoad.a, fade = away(vF) * behind(vF);
  if (vLook.y > 1.5) { c = uEdge.rgb; a = uEdge.a * glow(vLook.x); }
  else if (vLook.y > 0.5) a = 1.0 - pow(1.0 - uRoad.a, 1.0 - vLook.x);
  gl_FragColor = vec4(c, a * vLook.z * fade * sides());
}`;
// A painted line: as wide as it is on the road, but never thinner on the screen than a hair, with soft sides, from any direction; a dashed one
// thins out toward the ends of its dashes, and what moves sideways is drawn out that way (blur.js).
const FEATHER = `float feather(float h) { return max(min(1.5, 2.0 * h), 0.5 * h); }`;       // how much of its sides is soft, in pixels
const LINE_VERTEX = `
uniform vec2 uScreen; uniform float uHair;      // the screen's pixels; the least half width
attribute vec2 at, across; attribute vec2 half_; attribute vec4 tint; attribute vec3 flow;       // half_: which side of its middle (-1, 1), half its width (m); flow: metres along the road, whether it is dashed, metres it moves sideways
varying float vF, vEdge, vHalf, vSide, vSmear; varying vec4 vTint; varying vec2 vFlow;
${FEATHER}
void main() {
  mat4 pv = projectionMatrix * viewMatrix;
  vec4 c = pv * vec4(at.x, 0.0, -at.y, 1.0);
  float wide = half_.y, edge = wide;
  vF = at.y; vTint = tint; vFlow = flow.xy; vHalf = 1.0; vEdge = half_.x; vSide = half_.x * wide; vSmear = 0.0;
  if (c.w > 0.5) {
    vec4 a = pv * vec4(across.x, 0.0, -across.y, 0.0), t = pv * vec4(-across.y, 0.0, -across.x, 0.0);
    vec2 da = (a.xy * c.w - c.xy * a.w) / (c.w * c.w) * uScreen * 0.5, dt = (t.xy * c.w - c.xy * t.w) / (c.w * c.w) * uScreen * 0.5;
    float la = max(length(da), 1e-4), lt = max(length(dt), 1e-4), lean = max(0.125, abs(da.x * dt.y - da.y * dt.x) / (la * lt)), px = la * lean;   // pixels to a metre across it
    vHalf = max(wide * px, uHair); vSmear = flow.z * px;
    float out_ = vHalf + 0.6 + 0.5 * max(feather(vHalf), vSmear);
    edge = out_ / px;
    vEdge = half_.x * out_;
    vSide = half_.x * edge;
  }
  vec2 p = at + across * half_.x * edge;
  gl_Position = pv * vec4(p.x, 0.0, -p.y, 1.0);
}`;
const LINE = `
uniform float uSoft;     // metres from nothing to whole at the ends of a dash
varying float vF, vEdge, vHalf, vSide, vSmear; varying vec4 vTint; varying vec2 vFlow;
${FEATHER}
${DASH_GLSL(DASH.length, DASH.period)}
void main() {
  float a = 1.0, h = vHalf;
  if (vFlow.y > 0.5) { float p = 1.5 * length(vec2(dFdx(vFlow.x), dFdy(vFlow.x))); a = dashAlpha(vFlow.x, sqrt(uSoft * uSoft + p * p)); h *= dashWide(a); }
  float r = max(feather(h), vSmear), most = min(1.0, 2.0 * h / r);
  a *= clamp((h + 0.5 * r - abs(vEdge)) / r, 0.0, most) * max(1.0, ${SMEAR_LEAST.toFixed(2)} / most);
  gl_FragColor = vec4(vTint.rgb, vTint.a * a * away(vF) * behind(vF) * sides());
}
`;
const PATH = `
uniform vec3 uPath, uPathFar, uWay;     // uWay: where it begins and ends, its strength
varying float vF, vSide;
void main() {
  float long_ = uWay.y - uWay.x, t = (vF - uWay.x) / long_;
  float ahead = vF - ${NOSE_M.toFixed(2)};
  vec3 c = mix(mix(uPath, uPathFar, soft((ahead - ${TURN_M[0].toFixed(1)}) / ${(TURN_M[1] - TURN_M[0]).toFixed(1)})), vec3(1.0), 0.3 * (1.0 - soft(ahead / 1.8)));       // brightest at our bumper
  float a = 0.96 * (1.0 - soft((t - 0.62) / 0.38)) * soft((vF - uWay.x + 0.1) / 1.1);
  float grain = max(length(vec2(dFdx(vSide), dFdy(vSide))), 1e-5);       // metres to a pixel across it, everywhere on it: it is wide
  gl_FragColor = vec4(c, a * uWay.z * sides() * clamp((${PATH_HALF_M.toFixed(4)} - abs(vSide)) / (1.5 * grain) + 0.5, 0.0, 1.0));
}`;
// Soft patches on the road: shadows, and the glow under a car the blind spot radar means.
const PATCH_VERTEX = `
attribute vec2 at; attribute vec4 box; attribute vec2 blur; attribute vec4 tint;      // box: place in it, half its size; blur: how soft inside and outside of it
varying vec4 vBox, vTint; varying vec2 vBlur;
void main() { vBox = box; vBlur = blur; vTint = tint; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const PATCH = `
varying vec4 vBox, vTint; varying vec2 vBlur;
void main() {
  float r = min(0.6, min(vBox.z, vBox.w));
  vec2 q = abs(vBox.xy) - vBox.zw + r;
  float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
  gl_FragColor = vec4(vTint.rgb, vTint.a * (1.0 - soft((d + vBlur.x) / (vBlur.x + vBlur.y))) * sides());
}`;
const CLAY_VERTEX = `
attribute float light;
varying float vLight;
void main() { vLight = light; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`;
const CLAY = `
uniform vec4 uTone; uniform float uOpacity;
varying float vLight;
void main() { gl_FragColor = vec4(mix(uTone.rgb * pow(vLight, 1.45), vec3(1.0), uTone.a), uOpacity * words()); }      // (only what is under the words goes)
`;
// Our own car: its skin has the light and the shade in it already, the lamps' light is added over it.
const SKIN_VERTEX = `
uniform float uUnit;
attribute float shine;
varying vec3 vNormal_, vPlace; varying vec2 vUv_; varying float vShine;
void main() {
  vNormal_ = normal; vPlace = position * uUnit; vUv_ = uv; vShine = shine;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}`;
const SKIN = `
uniform sampler2D uSkin; uniform vec3 uEye; uniform float uGain;
uniform vec4 uQuick;         // how much of a wheel's blur there is, and where: the scale and the way from its place
varying vec3 vNormal_, vPlace; varying vec2 vUv_; varying float vShine;
void main() {
  vec3 n = normalize(vNormal_), eye = normalize(uEye - vPlace), h = normalize(eye + normalize(vec3(-0.35, 0.25, 0.9)));
  float shine = vShine * (0.22 * pow(max(dot(n, h), 0.0), 24.0) + 0.12 * pow(1.0 - max(dot(n, eye), 0.0), 4.0));
  vec3 paint = texture2D(uSkin, vUv_).rgb;
  if (uQuick.x > 0.0) paint = mix(paint, texture2D(uSkin, vUv_ * uQuick.y + uQuick.zw).rgb, uQuick.x);
  gl_FragColor = vec4(uGain * pow(pow(paint, vec3(2.2)) + shine, vec3(1.0 / 2.2)), 1.0);
}`;
const LIT_VERTEX = `
attribute float lamp;
varying vec2 vUv_; varying float vLamp;
void main() { vUv_ = uv; vLamp = lamp; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`;
const LIT = `
uniform sampler2D uGlow; uniform vec4 uLamps, uMore;        // uLamps: left, right, high stop lamp; uMore: reversing light, turn signals left and right
varying vec2 vUv_; varying float vLamp;
void main() {
  float on = vLamp < 1.5 ? uLamps.x : vLamp < 2.5 ? uLamps.y : vLamp < 3.5 ? uLamps.z : vLamp < 5.5 ? 0.0 : vLamp < 6.5 ? uMore.x : vLamp < 7.5 ? uMore.y : uMore.z;
  gl_FragColor = vec4(on * texture2D(uGlow, vUv_).rgb, 1.0);
}`;

// ---------- triangles made anew for every frame ----------
class Sheet {
  /** parts: [[attribute, numbers], ...] in the order push() takes them. */
  constructor(parts, material, order) {
    this.parts = parts; this.stride = parts.reduce((n, [, k]) => n + k, 0);
    this.geometry = new THREE.BufferGeometry();
    this.mesh = new THREE.Mesh(this.geometry, material); this.mesh.frustumCulled = false; this.mesh.renderOrder = order;
    this.room(512, 1024); this.begin();
  }
  room(vertices, corners) {
    const data = new Float32Array(vertices * this.stride), index = new Uint32Array(corners);
    if (this.data) { data.set(this.data); index.set(this.index); this.geometry.dispose(); }
    this.data = data; this.index = index;
    this.buffer = new THREE.InterleavedBuffer(data, this.stride).setUsage(THREE.DynamicDrawUsage);
    let at = 0;
    for (const [name, k] of this.parts) { this.geometry.setAttribute(name, new THREE.InterleavedBufferAttribute(this.buffer, k, at)); at += k; }
    this.geometry.setIndex(new THREE.BufferAttribute(index, 1).setUsage(THREE.DynamicDrawUsage));
  }
  begin() { this.v = 0; this.i = 0; }
  /** The numbers of one vertex. (Thousands of them for every frame: straight into the buffer.) */
  push() {
    if ((this.v + 1) * this.stride > this.data.length) this.room(this.data.length / this.stride * 2, this.index.length);
    const { data } = this, n = arguments.length;
    for (let i = 0, at = this.v * this.stride; i < n; i++) data[at + i] = arguments[i];
    return this.v++;
  }
  corner(a, b, c) {
    if (this.i + 3 > this.index.length) this.room(this.data.length / this.stride, this.index.length * 2);
    this.index[this.i++] = a; this.index[this.i++] = b; this.index[this.i++] = c;
  }
  /** The last two vertices and the two before them, side by side along a strip. */
  join() { const v = this.v; this.corner(v - 4, v - 3, v - 2); this.corner(v - 3, v - 1, v - 2); }
  end() {
    this.geometry.setDrawRange(0, this.i);
    this.mesh.visible = this.i > 0;
    if (!this.i) return;
    this.buffer.clearUpdateRanges(); this.buffer.addUpdateRange(0, this.v * this.stride); this.buffer.needsUpdate = true;
    this.geometry.index.clearUpdateRanges(); this.geometry.index.addUpdateRange(0, this.i); this.geometry.index.needsUpdate = true;
  }
}

const set3 = (u, c) => u.value.set(c[0] / 255, c[1] / 255, c[2] / 255);
const set4 = (u, c, a = c[3]) => u.value.set(c[0] / 255, c[1] / 255, c[2] / 255, a);
/** Asked for anew each time ('no-cache': the comma says when it is still the same): a car and its pictures belong together. */
const load_ = async (target, url) => { const r = await target.fetch(url, { cache: 'no-cache' }); if (!r.ok) throw new Error(`${url} ${r.status}`); return r; };
const loadBinary = async (target, url) => (await load_(target, url)).arrayBuffer();
const loadPicture = async (target, doc, url) => {
  const { URL } = target, local = URL.createObjectURL(await (await load_(target, url)).blob()), image = doc.createElement('img');
  try { await new Promise((done, fail) => { image.onload = done; image.onerror = () => fail(new Error(`${url} is no picture`)); image.src = local; }); } finally { URL.revokeObjectURL(local); }
  return image;
};

/** The road's picture on its own canvas. Throws where WebGL is not to be had. */
export class Road3d {
  constructor({ canvas, target = globalThis, assetsBase = '/assets/drive3d/' }) {
    this.canvas = canvas; this.lost = false; this.checked = false;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false, powerPreference: 'high-performance', failIfMajorPerformanceCaveat: true });
    this.renderer.autoClear = true; this.renderer.setPixelRatio(1);
    this.listens = [['webglcontextlost', () => { this.lost = true; }], ['webglcontextrestored', () => { this.lost = false; }]];
    for (const [name, on] of this.listens) canvas.addEventListener(name, on);
    this.scene = new THREE.Scene(); this.scene.matrixWorldAutoUpdate = false;
    this.camera = new THREE.Camera(); this.camera.matrixAutoUpdate = this.camera.matrixWorldAutoUpdate = false;
    const v = (n) => ({ value: n === 1 ? 0 : n === 2 ? new THREE.Vector2() : n === 3 ? new THREE.Vector3() : new THREE.Vector4() }), U = this.uniforms = {
      uSide: v(3), uQuiet: v(3), uTop: v(2), uScreen: v(2), uHair: v(1), uFar: v(3), uNear: v(3), uGround: v(3), uRoad: v(4), uEdge: v(4), uRise: v(4),
      uPath: v(3), uPathFar: v(3), uWay: v(3), uSoft: v(1), uHush: v(1), uCard: v(4), uCardShow: v(1),
    };
    this.material = (vertexShader, fragmentShader, names, more = {}, own = {}) => new THREE.ShaderMaterial({ vertexShader, fragmentShader: COMMON + fragmentShader,
      uniforms: { uSide: U.uSide, uQuiet: U.uQuiet, uHush: U.uHush, uTop: U.uTop, uCard: U.uCard, uCardShow: U.uCardShow, ...Object.fromEntries(names.map((n) => [n, U[n]])), ...own }, transparent: true, depthTest: false, depthWrite: false, side: THREE.DoubleSide, ...more });
    const line = ['uScreen', 'uHair'];
    const sheet = (parts, material, order) => { const one = new Sheet(parts, material, order); this.scene.add(one.mesh); return one; }, lineParts = [['at', 2], ['across', 2], ['half_', 2], ['tint', 4], ['flow', 3]];
    this.ground = sheet([['at', 2]], this.material(FLAT, GROUND, ['uFar', 'uNear', 'uGround']), 0);
    for (const [x, f] of [[-700, -700], [700, -700], [-700, 700], [700, 700]]) this.ground.push(x, f);
    this.ground.join(); this.ground.end();
    this.area = sheet([['at', 2], ['look', 3]], this.material(AREA_VERTEX, AREA, ['uRoad', 'uEdge', 'uRise']), 1);
    this.lines = sheet(lineParts, this.material(LINE_VERTEX, LINE, [...line, 'uSoft']), 2);
    this.path = sheet(lineParts, this.material(LINE_VERTEX, PATH, [...line, 'uPath', 'uPathFar', 'uWay']), 3);
    this.patches = sheet([['at', 2], ['box', 4], ['blur', 2], ['tint', 4]], this.material(PATCH_VERTEX, PATCH, []), 4);
    this.sheets = [this.area, this.lines, this.path, this.patches];
    this.meshes = {}; this.cars = []; this.waiting = new Set(); this.failed = new Map();
    this.load = (name) => loadBinary(target, `${assetsBase}${name}_mesh.bin`); this.picture = (name) => loadPicture(target, canvas.ownerDocument, assetsBase + name);
    this.ego = null;
    this.want(OURS); this.want(THEIRS);
  }

  // --- vehicles ---
  /** The mesh of that name, or null while it is on its way (asked for once, and again after a failure). */
  want(name) {
    const have = this.meshes[name];
    if (have) return have;
    if (!this.waiting.has(name) && !(performance.now() - (this.failed.get(name) ?? -1e9) < 5000)) {
      this.waiting.add(name);
      this.load(name).then((buffer) => this.vehicle(readMesh(buffer))).then((mesh) => { if (this.gone) release(mesh); else this.meshes[name] = mesh; })
        .catch((error) => { this.failed.set(name, performance.now()); globalThis.console?.warn?.('[3d view] vehicle unavailable', name, error); })
        .finally(() => this.waiting.delete(name));
    }
    return null;
  }
  async vehicle(m) {
    const shape = (part) => {
      const g = new THREE.BufferGeometry(), put = (name, array, n, normalized) => g.setAttribute(name, new THREE.BufferAttribute(array, n, normalized));
      put('position', part.position, 4, false); put('light', part.light, 1, true);
      if (part.normal) put('normal', part.normal, 4, true);
      if (part.uv) { put('uv', part.uv, 2, true); put('shine', part.shine, 1, true); put('lamp', part.lamp, 1, false); }
      g.setIndex(new THREE.BufferAttribute(part.index, 1));
      return g;
    };
    const pictures = m.skin ? await Promise.all([m.skin, m.glow].map((name) => this.picture(`${name}?v=${m.stamp}`))) : [], [skin, glow] = this.gone ? [] : pictures.map((image) => this.texture(image));
    return { ...m, body: shape(m.body), over: m.over && shape(m.over), wheels: m.wheels.map((one) => ({ geometry: shape(one), hub: one.hub, radius: one.radius })), skin, glow };
  }
  /** A picture as it is, smaller ones of it for further away, and sharp where one looks along it. */
  texture(image) {
    const t = new THREE.Texture(image);
    t.flipY = false; t.colorSpace = THREE.NoColorSpace; t.generateMipmaps = true; t.minFilter = THREE.LinearMipmapLinearFilter; t.magFilter = THREE.LinearFilter;
    t.anisotropy = Math.min(8, this.renderer.capabilities.getMaxAnisotropy()); t.needsUpdate = true;
    this.renderer.initTexture(t);
    return t;
  }
  /** Its place: its near end at (lateral, forward), along the road's heading there; back to front if it comes toward us. */
  stand(matrix, mesh, lateral, forward, heading, oncoming) {
    const s = Math.sin(heading), c = Math.cos(heading), half = mesh.length / 2 * CAR_SCALE, up = mesh.scale * CAR_SCALE, k = oncoming ? -up : up;
    return matrix.set(s * k, -c * k, 0, lateral + s * half, 0, 0, up, 0, -c * k, -s * k, 0, -(forward + c * half), 0, 0, 0, 1);
  }
  drawCars(view, pal, sight, vp) {
    const mesh = this.want(THEIRS), length = (mesh?.length ?? 4.1) * CAR_SCALE, width = M.CAR_WIDTH_M * CAR_SCALE, seen = [];
    let used = 0;
    for (const car of view.cars) {
      const opacity = car.opacity * Math.sqrt(M.farFade(car.forward)) * carShare(sight, vp, car, car.forward, length, width);
      if (opacity > 0.01) seen.push([sight.at(car.lateral, car.forward + 2 * Math.cos(car.heading)).depth, car, opacity]);
    }
    seen.sort((a, b) => b[0] - a[0]);
    const put = (car, forward, opacity, trail) => {
      const one = this.cars[used] ||= this.carSlot(); one.show(mesh, 100 + used * 2, opacity, trail); used++;
      this.stand(one.body.matrixWorld, mesh, car.lateral, forward, car.heading, car.oncoming); one.first.matrixWorld.copy(one.body.matrixWorld);
      set4(one.tone, car.lead ? pal.lead : pal.car); one.opacity.value = opacity;
    };
    for (const [, car, opacity] of seen) {
      this.patch(car.lateral, car.forward, car.heading, length, width, [0, 0, 0], pal.shadow * opacity, 0.25, 0.42);
      if (car.glow > 0.01) this.patch(car.lateral, car.forward, car.heading, length, width, pal.bsm, 0.6 * car.glow * opacity, 0.2, 1.5);
      if (!mesh) continue;
      put(car, car.forward, opacity, false);
      const tail = tailOf(car.rush);       // one that goes by fast leaves a thin trail, where it is not itself
      if (tail.alpha * opacity > 0.02) for (const [at, part] of TAIL) put(car, car.forward - Math.sign(car.rush) * tail.long * at, tail.alpha * part * opacity, true);
    }
    for (let i = used; i < this.cars.length; i++) this.cars[i].hide();
  }
  carSlot() {
    const tone = { value: new THREE.Vector4() }, opacity = { value: 1 }, solid = { depthTest: true, depthWrite: true, side: THREE.FrontSide };
    // it is drawn into the depth first: where it fades, or goes for the words, only its outside shows then, not what is behind it in itself
    const body = new THREE.Mesh(undefined, this.material(CLAY_VERTEX, CLAY, [], solid, { uTone: tone, uOpacity: opacity }));
    const first = new THREE.Mesh(undefined, this.material(CLAY_VERTEX, CLAY, [], { ...solid, colorWrite: false }, { uTone: tone, uOpacity: opacity }));
    for (const m of [first, body]) { m.frustumCulled = false; this.scene.add(m); }
    return { body, first, tone, opacity,
      show(mesh, order, alpha, trail) {
        body.geometry = first.geometry = mesh.body; body.visible = true; first.visible = !trail; first.renderOrder = order; body.renderOrder = order + 1;
        body.material.depthWrite = !trail; body.material.polygonOffset = trail; body.material.polygonOffsetFactor = 1; body.material.polygonOffsetUnits = 8;      // (a trail lies in the car's own planes: under them)
      },
      hide() { body.visible = first.visible = false; } };
  }
  /** Our own car. ego: { brake, reverse, left, right: how bright its lamps are }. */
  drawEgo(view, pal, ego, sight) {
    const own = this.want(OURS), E = this.ego ||= this.egoSlot(), forward = M.REAR_M;
    this.patch(0, forward, 0, own ? own.length * CAR_SCALE : EGO_LENGTH_M, M.CAR_WIDTH_M * CAR_SCALE, [0, 0, 0], pal.shadow, 0.25, 0.5);
    for (const one of [E.skin, E.lit, ...E.wheels]) one.visible = !!own;
    if (!own) return;
    const place = this.stand(E.skin.matrixWorld, own, 0, forward, 0, false);
    E.skin.geometry = own.body; E.lit.geometry = own.over; E.lit.matrixWorld.copy(place);
    E.unit.value = own.scale; E.eye.value.set((sight.eye[2] - forward) / CAR_SCALE - own.length / 2, -sight.eye[0] / CAR_SCALE, sight.eye[1] / CAR_SCALE);
    E.picture.value = own.skin; E.light.value = own.glow; E.lamps.value.set(ego.brake, ego.brake, ego.brake, 0); E.more.value.set(ego.reverse, ego.left, ego.right, 0);
    // its wheels, turned as far as it has driven
    E.roll = rolled(E.roll, view.speed, Math.max(0, Math.min(0.1, view.now - (E.rolledAt ?? view.now))), own.wheels[0].radius); E.rolledAt = view.now;
    E.quick.value.set(E.roll.blur, ...own.quick);
    const c = Math.cos(E.roll.angle), s = Math.sin(E.roll.angle);
    for (const [i, { geometry, hub: [x, , z] }] of own.wheels.entries()) {
      E.wheels[i].geometry = geometry;
      E.wheels[i].matrixWorld.set(c, 0, s, x - c * x - s * z, 0, 1, 0, 0, -s, 0, c, z + s * x - c * z, 0, 0, 0, 1).premultiply(place);        // what is up goes ahead
    }
  }
  egoSlot() {
    const solid = { depthTest: true, depthWrite: true, side: THREE.FrontSide }, still = { value: new THREE.Vector4(0, 1, 0, 0) };
    const slot = { unit: { value: 1 }, eye: { value: new THREE.Vector3() }, picture: { value: null }, light: { value: null }, lamps: { value: new THREE.Vector4() }, more: { value: new THREE.Vector4() }, quick: { value: new THREE.Vector4(0, 1, 0, 0) } };
    const skin = (quick) => this.material(SKIN_VERTEX, SKIN, [], solid, { uUnit: slot.unit, uEye: slot.eye, uGain: { value: NIGHT }, uSkin: slot.picture, uQuick: quick }), turning = skin(slot.quick);
    slot.skin = new THREE.Mesh(undefined, skin(still)); slot.wheels = [0, 1, 2].map(() => new THREE.Mesh(undefined, turning));       // (the rear two are one)
    slot.lit = new THREE.Mesh(undefined, this.material(LIT_VERTEX, LIT, [], { ...solid, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -2, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor },
      { uLamps: slot.lamps, uMore: slot.more, uGlow: slot.light }));
    for (const m of [slot.skin, ...slot.wheels, slot.lit]) { m.renderOrder = m === slot.lit ? 410 : 400; m.frustumCulled = false; this.scene.add(m); }
    return slot;
  }
  /** A soft patch under something `length` long from (lateral, forward) on. */
  patch(lateral, forward, heading, length, width, color, alpha, inside, outside) {
    const s = Math.sin(heading), c = Math.cos(heading), hx = width / 2, hy = length / 2, x = lateral + s * hy, f = forward + c * hy, P = this.patches;
    for (const [i, j] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
      const a = i * (hx + outside), b = j * (hy + outside);
      P.push(x + c * a + s * b, f - s * a + c * b, a, b, hx, hy, inside, outside, color[0] / 255, color[1] / 255, color[2] / 255, alpha);
    }
    P.join();
  }

  // --- on the road ---
  /** A strip along the road between two offsets from the middle of our lane: d0, d1 and `strength` at station k of S (Lines.stations). */
  band({ m, x, y, s, c }, kind, strength, d0, d1, v0 = 0, v1 = 0) {
    for (let k = 0, last = 0; k < m; k++) {
      const a = d0(k), b = d1(k), w = strength(k);
      this.area.push(y[k] + c[k] * a, x[k] - s[k] * a, v0, kind, w); this.area.push(y[k] + c[k] * b, x[k] - s[k] * b, v1, kind, w);
      if (k && (w > 0 || last > 0)) this.area.join();
      last = w;
    }
  }
  /** The ground, with the soft band where it ends. roads: [{ lines, w, S }], those there are, the one there is most of first. */
  drawGround(roads) {
    for (const { w, S } of roads) this.band(S, 0, (k) => w * S.part[k], (k) => -S.rims[0].out[k], (k) => S.rims[1].out[k]);
    for (const { w, S } of roads) for (const { side, dist, out, shut, glow, most, open } of S.rims) {
      if (open >= 0.01) this.band(S, 1, (k) => w * S.part[k] * (1 - shut[k]), (k) => side * out[k], (k) => side * (out[k] + M.OPEN_SIDE_M), 0, 1);
      if (most >= 0.01) this.band(S, 2, (k) => w * glow[k], (k) => side * dist[k], (k) => side * (dist[k] + EDGE_WIDE_M), 0, EDGE_WIDE_M);
    }
  }
  /** A painted line through m places (x, y, s, c: ahead, to the right, sin and cos of the way it runs), off(k) metres to the right of them;
   * part(k): how much of it is there; way: metres along the road where it is dashed. */
  line(sheet, { m, x, y, s, c }, off, half, [r, g, b, a], part, way = null) {
    const { v, w } = this.flow, dashed = way ? 1 : 0, red = r / 255, green = g / 255, blue = b / 255;
    for (let k = 0, last = 0, alpha = 0, next = m ? a * part(0) : 0; k < m; k++, last = alpha) {
      alpha = next; next = k + 1 < m ? a * part(k + 1) : 0;
      if (!(alpha > 0 || last > 0 || next > 0)) continue;      // nothing of it on either side of here
      const d = off(k), px = x[k] - s[k] * d, py = y[k] + c[k] * d, run = way ? way[k] : 0;
      const aside = Math.min(SMEAR_MOST_M, Math.abs(s[k] * (v + w * py) + c[k] * w * px) * SHUTTER_S);       // how far it goes across its own way while the shutter is open
      sheet.push(py, px, c[k], -s[k], -1, half, red, green, blue, alpha, run, dashed, aside); sheet.push(py, px, c[k], -s[k], 1, half, red, green, blue, alpha, run, dashed, aside);
      if (k && (alpha > 0 || last > 0)) sheet.join();
    }
  }
  /** What is painted along the road, the kerbs beside it (a thin line, much fainter), and a car in the blind spot: the line between our lane and its own. */
  drawLines(view, roads, pal) {
    const { lines: sheet } = this;
    for (const { w, S } of roads) for (const { side, dist, glow, most } of S.rims) if (most >= 0.01) this.line(sheet, S, (k) => side * dist[k], EDGE_LINE_M / 2, pal.kerb, (k) => w * glow[k]);
    for (const { lines, w, S } of roads) for (const { off, color, alpha, dashed } of lines.paints()) {
      if (alpha * w > 0.004) this.line(sheet, S, () => off, WIDTH[dashed ? 'dashed' : 'solid'] / 2, pal.paint[color] || pal.paint.white, (k) => alpha * w * S.part[k], dashed ? S.way : null);
    }
    for (const { lines, w, S } of roads) view.bsm.forEach((warned, i) => { if (warned > 0.01) this.line(sheet, S, () => lines.offset(i), WIDTH.solid / 2, pal.red, (k) => warned * w * S.part[k] * warnAt(S.x[k])); });
  }
  drawPath(view, pal) {
    const U = this.uniforms, near = NOSE_M - 1, end = view.pathEnd;
    if (!(view.pathOpacity > 0) || view.path.length < 2 || end - near < 1) return;
    set3(U.uPath, pal.path); set3(U.uPathFar, pal.pathFar); U.uWay.value.set(near, end, view.pathOpacity);
    this.line(this.path, rounded(view.path, near, end), () => 0, PATH_HALF_M, [0, 0, 0, 1], () => 1);
  }

  // --- a frame ---
  /** w, h: CSS pixels. */
  resize(w, h, dpr) { this.renderer.setSize(Math.max(1, Math.round(w * dpr)), Math.max(1, Math.round(h * dpr)), false); }
  /** view: motion.js's; sight: camera.js Sight for the scene vp (layout.js); scale: the screen's pixels to one of its; card: the next turn's, { x, y, w, h, show, low: down to
   * where there are words at the left }. Returns false when nothing was drawn. */
  draw({ view, pal, ego, sight, vp, scale, card }) {
    if (this.lost) return false;
    const U = this.uniforms, { width, height } = this.renderer.domElement;
    const { view: seen, projection } = sight.matrices(), ox = (width - vp.w * scale) / 2;
    this.camera.projectionMatrix.fromArray(projection); this.camera.projectionMatrixInverse.copy(this.camera.projectionMatrix).invert();
    this.camera.matrixWorldInverse.fromArray(seen); this.camera.matrixWorld.copy(this.camera.matrixWorldInverse).invert();
    U.uSide.value.set(vp.left * scale + ox, vp.right * scale + ox, Math.max(1, vp.fade * scale)); U.uScreen.value.set(width, height);
    const q = vp.quiet, up = (y) => height - y * scale;        // the screen's pixels are counted from below
    U.uHush.value = hushed(sight); U.uQuiet.value.set(q.x * scale + ox, up(Math.min(q.y, card.low ?? q.y)), q.soft * scale); U.uTop.value.set(up(q.top), up(q.from));
    U.uCardShow.value = card.show; if (card.show) U.uCard.value.set(card.x * scale + ox, (card.x + card.w) * scale + ox, up(card.y + card.h), up(card.y));
    U.uHair.value = LEAST * Math.max(0.6, 0.9 * vp.scale * scale);
    set3(U.uFar, pal.bg0); set3(U.uNear, pal.bg1); U.uGround.value.set(50, 150, EGO_MIDDLE_M);
    set4(U.uRoad, pal.road); set4(U.uEdge, pal.edge); U.uRise.value.fromArray(EDGE_RISE);
    for (const sheet of this.sheets) sheet.begin();
    this.flow = { v: view.speed, w: view.turning }; U.uSoft.value = dashSoft(view.speed);
    // one road, or the one that goes and the one that comes
    const roads = view.roads.filter(({ w }) => w > 0.004).sort((a, b) => b.w - a.w).map(({ lines, w }) => ({ lines, w, S: lines.stations() }));
    this.drawGround(roads);
    this.drawLines(view, roads, pal);
    this.drawPath(view, pal);
    this.drawCars(view, pal, sight, vp);
    this.drawEgo(view, pal, ego, sight);
    for (const sheet of this.sheets) sheet.end();
    this.clear ||= new THREE.Color();
    this.renderer.setClearColor(this.clear.setRGB(pal.bg0[0] / 255, pal.bg0[1] / 255, pal.bg0[2] / 255, THREE.SRGBColorSpace), 1);
    this.renderer.render(this.scene, this.camera);
    if (!this.checked) {
      this.checked = true;
      if (this.renderer.info.programs?.some((p) => p.diagnostics && !p.diagnostics.runnable)) throw new Error('shaders do not work here');
    }
    return true;
  }
  dispose() {
    for (const [name, on] of this.listens) this.canvas.removeEventListener(name, on);
    this.lost = this.gone = true;
    for (const mesh of Object.values(this.meshes)) release(mesh);
    this.scene.traverse((o) => { o.geometry?.dispose?.(); o.material?.dispose?.(); });
    this.renderer.dispose(); this.renderer.forceContextLoss();
  }
}
const release = (mesh) => { for (const part of [mesh.body, mesh.over, mesh.skin, mesh.glow, ...mesh.wheels.map((wheel) => wheel.geometry)]) part?.dispose(); };
