// 기기, 맞출 자리, 시야 창만 그리는 WebGL2 장면. 외부 라이브러리와 3D 파일을 쓰지 않는다.
// 좌표: 기기가 원점, x 차 앞쪽, y 왼쪽, z 위.
import type { MountAxis, MountPose } from './model';

type Vec = number[];
type Mesh = [Vec, number[]];
type Loaded = [WebGLVertexArrayObject, number, WebGLBuffer];
export interface MountColors { bg: Vec; body: Vec; screen: Vec; guide: Vec; pad: Vec; good: Vec; bad: Vec; unknown: Vec }
export interface MountCamera { az: number; el: number; zoom: number }
/** side 좌우를 아는지, sure 값을 믿는지. 0..1 로 부드럽게 바뀐다 */
export interface MountWindow { up: number; down: number; yaw: number; best: number; side: number; sure: number }
export interface MountFrame {
  camera: MountCamera; pose: MountPose; window: MountWindow; tone: Vec;
  /** 한계 안인지, 셋 다 맞았는지. 0..1 */
  ok: number; fit: number;
  /** 장면을 놓을 자리의 아래 끝(px) */
  bottom: number;
  /** 이 화면에서 처음 보는 방향. 돌려 봐도 이때보다 커지지 않는다 */
  home: MountCamera;
}
export type MountSpots = Record<MountAxis, [number, number]>;
export interface MountScene {
  render(frame: MountFrame, colors: MountColors): MountSpots | null;
  /** 그래픽 메모리를 바로 돌려준다 */
  close(): void;
  handheld(box: { x: number; y: number; size: number }, pose: MountPose, colors: MountColors): void;
}

const rad = (d: number) => (d * Math.PI) / 180;
const VS = `#version 300 es
in vec3 p; in vec3 n; uniform mat4 vp; uniform mat3 m; uniform vec3 o; out vec3 N; out vec3 P;
void main(){ P = m * p + o; N = m * n; gl_Position = vp * vec4(P, 1.); }`;
// kind 0 단색(선·면), 1 물체, 2 바닥 눈금, 4 시야 틀: 창을 벗어난 곳만 짙다, 3 맞출 창: 좋은 자리에서 멀어질수록 초록이 옅어지고 빨강이 짙어진다
const FS = `#version 300 es
precision highp float; in vec3 N; in vec3 P; uniform vec3 color; uniform float alpha; uniform int kind; uniform vec3 eye; uniform vec3 mid; uniform vec4 win; uniform vec4 best; uniform vec3 worse; uniform float grid; out vec4 f;
void main(){
  vec3 c = color; float a = alpha;
  if (kind == 1) {
    vec3 n = normalize(N);
    c *= .62 + .2 * n.z + .3 * max(dot(n, normalize(vec3(-.6, .5, .6))), 0.);
  } else if (kind == 2) {
    vec2 g = P.xy / 8., w = fwidth(g), d = abs(fract(g - .5) - .5) / max(w, vec2(1e-4));
    float fade = 1. - smoothstep(18., 62., length(P.xy - mid.xy));
    a *= (1. - min(min(d.x, d.y), 1.)) * fade * (1. - smoothstep(.25, .8, max(w.x, w.y)));
  }
  if (kind == 3) {
    float dy = max(abs(P.y) - best.x, 0.) / (win.x - best.x), dz = P.z > best.z ? (P.z - best.z) / max(win.z - best.z, .01) : max(best.y - P.z, 0.) / max(best.y - win.y, .01);
    float far = win.w > .5 ? pow(pow(dy, 4.) + pow(dz, 4.), .25) : dz;
    vec2 g = vec2(P.y, P.z - best.w) / grid, w = fwidth(g), d = abs(fract(g - .5) - .5) / max(w, vec2(1e-4));
    float line = (1. - min(min(d.x, d.y), 1.)) * (1. - smoothstep(.2, .6, max(w.x, w.y)));
    c = mix(color, worse, smoothstep(.3, .75, far));
    a = alpha * (.14 * (1. - smoothstep(.1, .8, far)) + .2 * smoothstep(.35, 1., far) + .08 * line);
  }
  if (kind == 4 && (abs(P.y) > win.x || P.z < win.y || P.z > win.z)) a = alpha * 3.5;
  f = vec4(c * a, a);
}`;

const sub = (a: Vec, b: Vec) => a.map((x, i) => x - b[i]);
const cross = (a: Vec, b: Vec) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a: Vec, b: Vec) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const unit = (a: Vec) => { const l = Math.hypot(...a) || 1; return a.map((x) => x / l); };

// ---- 모양 ----
function outline(w: number, h: number, r: number, inset: number, n = 7) {
  const out: Vec[] = [];
  for (const [sy, sz, a0] of [[1, 1, 0], [-1, 1, 90], [-1, -1, 180], [1, -1, 270]])
    for (let i = 0; i <= n; i++) { const a = rad(a0 + (90 * i) / n), [c, s] = [Math.cos(a), Math.sin(a)]; out.push([sy * (w - r) + (r - inset) * c, sz * (h - r) + (r - inset) * s, c, s]); }
  return out;
}
function slab(w: number, h: number, r: number, x0: number, x1: number, bevel: number): Mesh {
  const v: Vec = [], idx: Vec = [], rings: Vec = [];
  const ring = (x: number, inset: number, nx: number) => { const k = Math.sqrt(Math.max(0, 1 - nx * nx)); rings.push(v.length / 6); for (const [y, z, c, s] of outline(w, h, r, inset)) v.push(x, y, z, nx, c * k, s * k); };
  for (let i = 0; i <= 4; i++) { const a = rad(90 - 22.5 * i); ring(x0 + bevel * (1 - Math.sin(a)), bevel * (1 - Math.cos(a)), -Math.sin(a)); }
  for (let i = 0; i <= 4; i++) { const a = rad(22.5 * i); ring(x1 - bevel * (1 - Math.sin(a)), bevel * (1 - Math.cos(a)), Math.sin(a)); }
  const n = outline(w, h, r, 0).length;
  for (let q = 0; q + 1 < rings.length; q++) for (let i = 0; i < n; i++) { const [a, b, j] = [rings[q], rings[q + 1], (i + 1) % n]; idx.push(a + i, a + j, b + i, a + j, b + j, b + i); }
  for (const [r0, x, nx] of [[rings[0], x0, -1], [rings[rings.length - 1], x1, 1]]) { const c = v.length / 6; v.push(x, 0, 0, nx, 0, 0); for (let i = 0; i < n; i++) idx.push(c, r0 + i, r0 + ((i + 1) % n)); }
  return [v, idx];
}
function rod(n = 8): Mesh { // x 로 길이 1, 반지름 1. 선을 그을 때 늘려 쓴다
  const v: Vec = [], idx: Vec = [];
  for (const x of [0, 1]) for (let k = 0; k < n; k++) { const a = (k / n) * 2 * Math.PI; v.push(x, Math.cos(a), Math.sin(a), 0, Math.cos(a), Math.sin(a)); }
  for (let k = 0; k < n; k++) { const j = (k + 1) % n; idx.push(k, n + k, j, j, n + k, n + j); }
  return [v, idx];
}

function rotation({ pitch = 0, roll = 0, yaw = 0 }: Partial<MountPose>) { // 열 우선. 위아래 + 아래, 돌아감 + 시계 방향, 좌우 + 왼쪽
  const [p, r, w] = [rad(pitch), rad(roll), rad(yaw)], [cp, sp, cr, sr, cw, sw] = [Math.cos(p), Math.sin(p), Math.cos(r), Math.sin(r), Math.cos(w), Math.sin(w)];
  const col = ([x, y, z]: Vec) => [x * cw - y * sw, x * sw + y * cw, z];
  return [...col([cp, 0, -sp]), ...col([sp * sr, cr, cp * sr]), ...col([sp * cr, -sr, cp * cr])];
}
const aim = (m: Vec, [x, y, z]: Vec) => [0, 1, 2].map((i) => m[i] * x + m[3 + i] * y + m[6 + i] * z);
// at 이 화면의 [가로, 세로](-1..1) 자리에 오는 카메라
function lens(eye: Vec, at: Vec, fov: number, aspect: number, [across, up] = [0, 0]) {
  const f = unit(sub(at, eye)), s = unit(cross(f, [0, 0, 1])), u = cross(s, f), k = 1 / Math.tan(fov / 2), far = Math.hypot(...sub(at, eye)) + 400, near = Math.max(4, far - 800);
  const V = [s[0], u[0], -f[0], 0, s[1], u[1], -f[1], 0, s[2], u[2], -f[2], 0, -dot(s, eye), -dot(u, eye), dot(f, eye), 1];
  const M = [k / aspect, 0, 0, 0, 0, k, 0, 0, -across, -up, (far + near) / (near - far), -1, 0, 0, (2 * far * near) / (near - far), 0];
  return V.map((_, i) => { const [c, r] = [i >> 2, i & 3]; return [0, 1, 2, 3].reduce((t, q) => t + M[q * 4 + r] * V[c * 4 + q], 0); });
}
const I = [1, 0, 0, 0, 1, 0, 0, 0, 1];
const mix = (a: Vec, b: Vec, t: number) => a.map((v, i) => v + (b[i] - v) * t);
const join = (list: [Mesh, Vec][]): Mesh => { const v: Vec = [], idx: Vec = []; for (const [[a, b], [x, y, z]] of list) { const k = v.length / 6; for (let i = 0; i < a.length; i += 6) v.push(a[i] + x, a[i + 1] + y, a[i + 2] + z, a[i + 3], a[i + 4], a[i + 5]); idx.push(...b.map((q) => q + k)); } return [v, idx]; };

// ---- 크기 ----
const [W, H, R] = [14, 7, 1.4]; // 기기 반너비, 반높이, 모서리
const FACE = 1.8, REACH = 48;   // 기기 앞면, 시야 틀까지의 거리
const PIVOT = [21, 0, 0], FOV = rad(13); // 이 점을 두고 돈다. 원근은 아주 약하게 둔다
const EDGE = 12, BIGGEST = 15; // 화면 가장자리 여백(px), 1 단위의 가장 큰 px
const CORNERS = [[1, 1], [-1, 1], [-1, -1], [1, -1]];
const NEAR = CORNERS.map(([y, z]) => [FACE, y * (W - 0.4), z * (H - 0.4)]);
const VIEW = CORNERS.map(([y, z]) => [REACH, y * 13.6, z * 7.6]);

// comma 3 / 3X 를 공식 사진의 비율로 단순하게 그린 몸통: 둥근 네모, 아래 가운데 카메라 턱
const SHAPE = (() => {
  const p: Vec[] = [], bell = 6.4, chin = 3.9;
  for (const [sy, sz, a0] of [[1, 1, 0], [-1, 1, 90], [-1, -1, 180]]) for (let i = 0; i <= 6; i++) { const a = rad(a0 + 15 * i); p.push([sy * (W - R) + R * Math.cos(a), sz * (H - R) + R * Math.sin(a)]); }
  for (let i = 0; i <= 28; i++) { const y = -bell + (2 * bell * i) / 28; p.push([y, -H - (chin * (1 + Math.cos((Math.PI * y) / bell))) / 2]); }
  for (let i = 0; i <= 6; i++) { const a = rad(270 + 15 * i); p.push([W - R + R * Math.cos(a), -(H - R) + R * Math.sin(a)]); }
  return p;
})();
function shell(shape: Vec[], x0: number, x1: number, soft = 0.4): Mesh {
  const v: Vec = [], idx: Vec = [], N = shape.length, out = shape.map((_, i) => { const [a, b] = [shape[(i + N - 1) % N], shape[(i + 1) % N]], d = unit([b[0] - a[0], b[1] - a[1], 0]); return [d[1], -d[0]]; });
  for (const [x, inset, nx] of [[x0, soft, -0.9], [x0 + soft, 0, -0.2], [x1 - soft, 0, 0.2], [x1, soft, 0.9]]) shape.forEach(([y, z], i) => { const [a, b] = out[i], k = Math.sqrt(1 - nx * nx); v.push(x, y - a * inset, z - b * inset, nx, a * k, b * k); });
  for (let q = 0; q < 3; q++) for (let i = 0; i < N; i++) { const [a, b, j] = [q * N, (q + 1) * N, (i + 1) % N]; idx.push(a + i, a + j, b + i, a + j, b + j, b + i); }
  for (const [x, nx] of [[x0, -1], [x1, 1]]) { const c = v.length / 6; v.push(x, 0, 0, nx, 0, 0); shape.forEach(([y, z], i) => v.push(x, y - out[i][0] * soft, z - out[i][1] * soft, nx, 0, 0)); for (let i = 0; i < N; i++) idx.push(c, c + 1 + i, c + 1 + ((i + 1) % N)); }
  return [v, idx];
}

const sight = ({ az, el }: { az: number; el: number }) => [-Math.cos(rad(az)) * Math.cos(rad(el)), Math.sin(rad(az)) * Math.cos(rad(el)), Math.sin(rad(el))];
/** points 가 [가로, 세로] 안에 꽉 차는 크기(1 단위의 px)와 그때 한가운데의 자리 */
function fitView(points: Vec[], view: { az: number; el: number }, [wide, high]: Vec, screen: number) {
  const back = sight(view), s = unit(cross(back.map((v) => -v), [0, 0, 1])), u = cross(back, s);
  let scale = 6, mid = [0, 0];
  for (let i = 0; i < 4; i++) { // 가까운 쪽이 조금 커 보이는 만큼을 몇 번 만에 맞춘다
    const dist = screen / 2 / scale / Math.tan(FOV / 2);
    const flat = points.map((p) => { const q = sub(p, PIVOT), near = dist / Math.max(dist * 0.2, dist - dot(q, back)); return [dot(q, s) * near, dot(q, u) * near]; });
    const [[x0, x1], [y0, y1]] = [0, 1].map((k) => [Math.min(...flat.map((q) => q[k])), Math.max(...flat.map((q) => q[k]))]);
    scale = Math.min(BIGGEST, wide / (x1 - x0), high / (y1 - y0));
    mid = [(x0 + x1) / 2, (y0 + y1) / 2];
  }
  return { scale, mid };
}

export function createMountScene(canvas: HTMLCanvasElement): MountScene | null {
  const context = canvas.getContext('webgl2', { alpha: false, antialias: true, stencil: true });
  if (!context) return null;
  const gl: WebGL2RenderingContext = context;
  const pr = gl.createProgram();
  for (const [type, src] of [[gl.VERTEX_SHADER, VS], [gl.FRAGMENT_SHADER, FS]] as const) { const s = gl.createShader(type)!; gl.shaderSource(s, src); gl.compileShader(s); gl.attachShader(pr, s); }
  gl.bindAttribLocation(pr, 0, 'p'); gl.bindAttribLocation(pr, 1, 'n');
  gl.linkProgram(pr); gl.useProgram(pr);
  const U: Record<string, WebGLUniformLocation | null> = Object.fromEntries(['vp', 'm', 'o', 'color', 'alpha', 'kind', 'eye', 'mid', 'win', 'best', 'worse', 'grid'].map((k) => [k, gl.getUniformLocation(pr, k)]));
  const mesh = ([v, idx]: Mesh): Loaded => {
    const a = gl.createVertexArray(), store = gl.createBuffer(); gl.bindVertexArray(a);
    gl.bindBuffer(gl.ARRAY_BUFFER, store); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(v), gl.STATIC_DRAW);
    [0, 12].forEach((o, i) => { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, 3, gl.FLOAT, false, 24, o); });
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(idx), gl.STATIC_DRAW);
    return [a, idx.length, store];
  };
  const quad = (q: Vec[]): Mesh => [q.flatMap((p) => [...p, -1, 0, 0]), [0, 1, 2, 0, 2, 3]];
  const P = {
    body: mesh(shell(SHAPE, -FACE, FACE)),
    dark: mesh(join([[slab(W - 0.9, H - 0.9, R - 0.6, -FACE - 0.05, -FACE + 0.1, 0.02), [0, 0, 0]], [slab(1.1, 1.1, 1.1, -FACE - 0.05, -FACE + 0.1, 0.02), [0, 0, -8.6]],
      [slab(1.7, 1.7, 1.7, FACE - 0.1, FACE + 0.3, 0.1), [0, -7.9, 3.4]], [slab(2.1, 2.1, 2.1, FACE - 0.1, FACE + 0.3, 0.1), [0, 7.7, 3.4]]])),
    seg: mesh(rod()), disc: mesh(slab(1, 1, 1, -0.01, 0, 0.001)), view: mesh(quad(VIEW)),
    plate: mesh(quad(CORNERS.map(([y, z]) => [0, y, z]))),
    floor: mesh([[-60, -90, -24, 0, 0, 1, 120, -90, -24, 0, 0, 1, 120, 90, -24, 0, 0, 1, -60, 90, -24, 0, 0, 1], [0, 1, 2, 0, 2, 3]]),
  };
  const draw = ([vao, n]: Loaded, color: Vec, { m = I, o = [0, 0, 0], alpha = 1, kind = 0 } = {}) => {
    gl.uniformMatrix3fv(U.m, false, m); gl.uniform3fv(U.o, o); gl.uniform3fv(U.color, color); gl.uniform1f(U.alpha, alpha); gl.uniform1i(U.kind, kind);
    gl.bindVertexArray(vao); gl.drawElements(gl.TRIANGLES, n, gl.UNSIGNED_SHORT, 0);
  };
  const device = (m: Vec, C: MountColors) => { draw(P.body, C.body, { m, kind: 1 }); draw(P.dark, C.screen, { m, kind: 1 }); };

  function render({ camera: view, pose, window: zone, tone, ok, fit, bottom, home }: MountFrame, C: MountColors): MountSpots | null {
    // 맞출 창: 시야 틀이 이 안에 있으면 맞는 각도다
    const tan = (d: number) => REACH * Math.tan(rad(d)), slack = 0.9;
    const [y1, z0, z1] = [tan(zone.yaw) + 13.6 + slack, -tan(zone.down) - 7.6 - slack, tan(zone.up) + 7.6 + slack];
    const WINDOW = [[REACH, y1, z1], [REACH, -y1, z1], [REACH, -y1, z0], [REACH, y1, z0]];
    const k = Math.min(devicePixelRatio || 1, 2), [cw, ch] = [canvas.clientWidth, canvas.clientHeight], w = Math.round(cw * k), h = Math.round(ch * k);
    if (!w || !h) return null;
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    // 틀은 창 위에 늘 반듯한 네모로 그린다. 좌우·위아래는 자리로, 수평은 기울기로만 나타나 어긋난 까닭이 그대로 보인다
    const onto = ({ pitch = 0, roll = 0, yaw = 0 }: Partial<MountPose>) => { const [c, q] = [Math.cos(rad(roll)), Math.sin(rad(roll))]; return VIEW.map(([, y, z]) => [REACH, tan(yaw) + y * c + z * q, z * c - y * q - tan(pitch)]); };
    const turn = rotation(pose), here = onto(pose), from = NEAR.map((p) => aim(turn, p));
    // 기기와 창이 화면에 꽉 차게 놓는다. 폰을 세우면 폭에, 눕히면 높이에 맞는다
    const holds = [...WINDOW, ...here, ...[-1, 1].flatMap((y) => [H, -H - 3.9].flatMap((z) => [[-FACE, y * (W + 1), z], aim(turn, [-FACE, y * W, z])]))];
    const area = [cw - 2 * EDGE, bottom - 2 * EDGE], now = fitView(holds, view, area, ch);
    const scale = Math.min(now.scale, fitView(holds, home, area, ch).scale) * view.zoom;
    const dist = ch / 2 / scale / Math.tan(FOV / 2), eye = sight(view).map((v, i) => PIVOT[i] + v * dist);
    const heavy = Math.min(1.5, Math.max(0.85, scale / 7)); // 크게 보일수록 선도 굵게
    const px = heavy / scale;
    gl.viewport(0, 0, w, h); gl.clearColor(C.bg[0], C.bg[1], C.bg[2], 1); gl.depthMask(true); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT | gl.STENCIL_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    const vp = lens(eye, PIVOT, FOV, w / h, [(-2 * now.mid[0] * scale) / cw, 1 - (bottom + 2 * now.mid[1] * scale) / ch]);
    gl.uniformMatrix4fv(U.vp, false, vp); gl.uniform3fv(U.eye, eye); gl.uniform3fv(U.mid, PIVOT);

    device(turn, C);
    const line = (a: Vec, b: Vec, color: Vec, width: number, alpha = 1) => {
      const d = sub(b, a), len = Math.hypot(...d); if (len < 0.01) return;
      const x = unit(d), u = unit(cross(x, Math.abs(x[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1])), v = cross(x, u), r = (width / 2) * px;
      draw(P.seg, color, { m: [...d, ...u.map((q) => q * r), ...v.map((q) => q * r)], o: a, alpha });
    };
    // 가장 좋은 자리: 틀의 네 모서리가 놓일 곳. 0.0° 에서 틀과 정확히 겹친다
    const bz = -tan(zone.best), BEST = onto({ pitch: zone.best }), calm = mix(C.guide, C.good, zone.sure);
    for (let i = 0; i < 4; i++) for (const j of [(i + 1) % 4, (i + 3) % 4]) line(BEST[i], BEST[i].map((v, k) => v + unit(sub(BEST[j], BEST[i]))[k] * 3), calm, 2);
    for (let i = 0; i < 4; i++) {
      const j = (i + 1) % 4;
      for (let k = 0; k < 14; k++) line(mix(NEAR[i], WINDOW[i], k / 14), mix(NEAR[i], WINDOW[i], (k + 0.5) / 14), C.guide, 1, 0.5); // 기기에서 창 모서리까지 옅은 점선
      line(WINDOW[i], WINDOW[j], C.guide, 1, 0.7);
      line(from[i], here[i], C.guide, 1, 0.45);
    }
    // 틀은 창보다 살짝 보는 쪽에 두어 창의 선이 틀을 가로지르지 않는다
    const front = here.map(([x, y, z]) => [x + (eye[0] < REACH ? -0.4 : 0.4), y, z]);
    gl.depthMask(false);
    draw(P.floor, C.guide, { alpha: 0.4 * Math.min(1, Math.max(0, view.el / 12)), kind: 2 });
    gl.uniform4f(U.win, y1, z0, z1, zone.side); gl.uniform4f(U.best, 13.6, bz - 7.6, bz + 7.6, bz); gl.uniform3fv(U.worse, mix(C.guide, C.bad, zone.sure)); gl.uniform1f(U.grid, tan(5));
    draw(P.plate, calm, { m: [1, 0, 0, 0, y1, 0, 0, 0, (z1 - z0) / 2], o: [REACH, 0, (z0 + z1) / 2], kind: 3 });
    gl.bindBuffer(gl.ARRAY_BUFFER, P.view[2]); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(front.flatMap((p) => [...p, -1, 0, 0])), gl.DYNAMIC_DRAW);
    draw(P.view, tone, { alpha: 0.1 + ok * 0.08, kind: 4 });
    gl.depthMask(true);
    front.forEach((p, i) => line(p, front[(i + 1) % 4], tone, 2.2));

    // 맞출 자리: 기기 위에 초록 테두리 하나만 얹는다. 안쪽 선과 가려진 선은 그리지 않아 기기와 헷갈리지 않는다.
    // 1° 는 화면에서 거의 안 보여 작은 차이일수록 벌려 그린다(1° 를 1.8°, 7° 를 9.5° 로).
    const wide = (d: number) => (d + (4 * d) / (4 + Math.abs(d))) * (1 - ok);
    const goal = rotation({ pitch: pose.pitch + wide(zone.best - pose.pitch), roll: pose.roll - wide(pose.roll), yaw: pose.yaw - wide(pose.yaw) * zone.side });
    const rear = dot(goal.slice(0, 3), eye) < 0, n = SHAPE.length;
    const at = (x: number, i: number) => aim(goal, [x, ...SHAPE[i % n]]);
    const face = Array.from({ length: n }, (_, i): [Vec, Vec] => [at(rear ? -FACE : FACE, i), at(rear ? -FACE : FACE, i + 1)]);
    const back = Array.from({ length: n }, (_, i): [Vec, Vec] => [at(rear ? FACE : -FACE, i), at(rear ? FACE : -FACE, i + 1)]);
    const sides = SHAPE.map((_, i): [Vec, Vec] => [at(-FACE, i), at(FACE, i)]);
    gl.disable(gl.DEPTH_TEST);
    gl.enable(gl.STENCIL_TEST); // 맞출 자리를 스텐실에 찍고 그 바깥에만 선을 그어, 어느 쪽에서 봐도 테두리 한 줄만 남긴다
    gl.stencilFunc(gl.ALWAYS, 1, 1); gl.stencilOp(gl.KEEP, gl.KEEP, gl.REPLACE); gl.colorMask(false, false, false, false);
    draw(P.body, calm, { m: goal });
    gl.colorMask(true, true, true, true); gl.stencilOp(gl.KEEP, gl.KEEP, gl.KEEP);
    gl.stencilFunc(gl.EQUAL, 1, 1);
    draw(P.body, calm, { m: goal, alpha: 0.12 * fit }); // 다 맞으면 초록으로 찬다
    for (const [a, b] of face) line(a, b, calm, 1.4);
    gl.stencilFunc(gl.EQUAL, 0, 1);
    for (const [color, width] of [[C.bg, 9], [calm, 6 + fit * 2]] as [Vec, number][]) for (const [a, b] of [...face, ...back, ...sides]) line(a, b, color, width); // 기기 색에 묻히지 않게 배경색을 한 겹 깐다
    gl.disable(gl.STENCIL_TEST);
    gl.enable(gl.DEPTH_TEST);

    // 숫자 자리: 위아래와 수평은 서로 반대편에 둔다
    const near = eye[1] >= 0 ? 1 : -1;
    const flat = (q: Vec) => { const c = [0, 1, 3].map((i) => vp[i] * q[0] + vp[4 + i] * q[1] + vp[8 + i] * q[2] + vp[12 + i]); return [((c[0] / c[2] + 1) / 2) * cw, ((1 - c[1] / c[2]) / 2) * ch]; };
    const spot = (p: Vec, away: Vec): [number, number] => { const [a, b] = [p, p.map((q, i) => q + away[i])].map((q) => flat(aim(turn, q))), e = unit(sub(b, a)); return [b[0] + e[0] * 22, b[1] + e[1] * 14]; };
    return { pitch: spot([0, near * W, 0], [3, near * 5, 0]), yaw: spot([0, near * 3, H], [2, 0, 3]), roll: spot([0, -near * W, H], [0, -near * 2, 4]) };
  }
  // 왼쪽 아래 조종용 더미: 늘 운전석에서 살짝 내려다본 모습이다
  function handheld({ x, y, size }: { x: number; y: number; size: number }, pose: MountPose, C: MountColors): void {
    const k = Math.min(devicePixelRatio || 1, 2), eye = [-150, 0, 56], q = rotation(pose);
    gl.viewport(Math.round(x * k), Math.round((canvas.clientHeight - y - size) * k), Math.round(size * k), Math.round(size * k));
    gl.uniformMatrix4fv(U.vp, false, lens(eye, [0, 0, 0], rad(16), 1)); gl.uniform3fv(U.eye, eye);
    gl.depthMask(true); gl.disable(gl.DEPTH_TEST); draw(P.disc, C.pad, { m: rotation({ pitch: 20.47 }).map((v) => v * 19.7) });
    gl.clear(gl.DEPTH_BUFFER_BIT); gl.enable(gl.DEPTH_TEST);
    device(q, C);
  }
  return { render, handheld, close: () => { gl.getExtension('WEBGL_lose_context')?.loseContext(); } };
}
