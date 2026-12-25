import { mountAxes, type MountAxis } from './model';
import { createMountScene, type MountColors } from './scene';
import type { MountSource } from './source';

interface Parts {
  stage: HTMLElement;
  canvas: HTMLCanvasElement;
  tags: Record<MountAxis, HTMLElement>;
  source: MountSource;
}
/** 처음 보는 방향. 세운 폰에서는 뒤에서 보아 기기가 폭을 채우고, 넓은 화면일수록 옆에서 낮게 본다. */
function homeView(wide: number, high: number) {
  const step = (low: number, top: number) => { const t = clamp((wide / Math.max(1, high) - low) / (top - low), 0, 1); return t * t * (3 - 2 * t); };
  const [open, flat] = [step(0.8, 1.4), step(1.4, 2.2)];
  return { az: 12 + 26 * open + 10 * flat, el: 42 - 12 * open - 8 * flat, zoom: 1 };
}
const PER_PX = 0.4; // 1px 끌 때 도는 각도
const clamp = (v: number, low: number, high: number) => Math.min(high, Math.max(low, v));

function readColors(stage: HTMLElement): MountColors {
  const style = getComputedStyle(stage);
  const pen = document.createElement('canvas').getContext('2d', { willReadFrequently: true });
  const pick = (name: string) => {
    if (!pen) return [0.5, 0.5, 0.5];
    pen.clearRect(0, 0, 1, 1);
    pen.fillStyle = style.getPropertyValue('--_mount-' + name).trim();
    pen.fillRect(0, 0, 1, 1);
    return [...pen.getImageData(0, 0, 1, 1).data].slice(0, 3).map((v) => v / 255);
  };
  return { bg: pick('bg'), body: pick('body'), screen: pick('screen'), guide: pick('guide'), pad: pick('pad'), unknown: pick('guide'), good: pick('good'), bad: pick('bad') };
}

export interface MountRun {
  wake: () => void;
  /** 예시 기기를 움직이는 조종기를 달거나 뗀다. 실제 기기에서는 달지 않는다. */
  control: (pad: SVGSVGElement | undefined) => void;
  stop: () => void;
}

/** 시점과 그리기. 바뀔 때만 그리고 멈추면 쉰다. */
export function runMountStage({ stage, canvas, tags, source }: Parts): MountRun | null {
  let scene = createMountScene(canvas);
  if (!scene) return null;
  const still = window.matchMedia('(prefers-reduced-motion: reduce)');
  const ending = new AbortController();
  const on = { signal: ending.signal };
  let colors = readColors(stage);

  let home = homeView(1, 1), moved = false; // 사람이 돌리기 전에는 화면 크기를 따라간다
  const camera = { ...home }, aim = { ...home }, speed = { az: 0, el: 0 };
  const touch = new Map<number, { x: number; y: number }>();
  let gliding = false, spread = 0, tapped = -1000;
  let trail: { t: number; dx: number; dy: number }[] = [];
  const spin = (dx: number, dy: number) => {
    moved = true;
    gliding = false;
    camera.az += dx;
    camera.el = clamp(camera.el + dy, -89, 89);
    wake();
  };
  const zoom = (by: number) => { camera.zoom = aim.zoom = clamp(camera.zoom * by, 0.85, 1.6); wake(); };
  const goHome = () => {
    speed.az = speed.el = 0;
    Object.assign(aim, home, { az: home.az + 360 * Math.round((camera.az - home.az) / 360) });
    moved = false;
    gliding = true;
    wake();
  };
  const apart = () => { const [a, b] = [...touch.values()]; return Math.hypot(a.x - b.x, a.y - b.y); };
  canvas.addEventListener('pointerdown', (event) => {
    canvas.setPointerCapture(event.pointerId);
    touch.set(event.pointerId, { x: event.clientX, y: event.clientY });
    speed.az = speed.el = 0;
    gliding = false;
    trail = [];
    if (touch.size === 2) spread = apart();
    else if (event.timeStamp - tapped < 280) goHome();
    tapped = event.timeStamp;
  }, on);
  canvas.addEventListener('pointermove', (event) => {
    const was = touch.get(event.pointerId);
    if (!was) return;
    const dx = event.clientX - was.x, dy = event.clientY - was.y;
    touch.set(event.pointerId, { x: event.clientX, y: event.clientY });
    if (touch.size === 2) { const now = apart(); zoom(now / Math.max(1, spread)); spread = now; return; }
    if (!dx && !dy) return;
    spin(dx * PER_PX, dy * PER_PX);
    trail = [...trail, { t: event.timeStamp, dx, dy }].filter((q) => event.timeStamp - q.t < 90);
  }, on);
  const release = (event: PointerEvent) => {
    if (!touch.delete(event.pointerId)) return;
    const recent = trail.filter((q) => event.timeStamp - q.t < 90);
    if (!touch.size && recent.length > 1 && !still.matches) {
      const time = Math.max(16, event.timeStamp - recent[0].t) / 1000;
      speed.az = clamp((recent.reduce((v, q) => v + q.dx, 0) * PER_PX) / time, -600, 600);
      speed.el = clamp((recent.reduce((v, q) => v + q.dy, 0) * PER_PX) / time, -400, 400);
    }
    trail = [];
    wake();
  };
  canvas.addEventListener('pointerup', release, on);
  canvas.addEventListener('pointercancel', release, on);
  canvas.addEventListener('wheel', (event) => { event.preventDefault(); zoom(Math.exp(-event.deltaY * 0.001)); }, { ...on, passive: false });
  canvas.addEventListener('keydown', (event) => {
    const by = ({ ArrowLeft: [-10, 0], ArrowRight: [10, 0], ArrowUp: [0, 8], ArrowDown: [0, -8] } as Record<string, number[]>)[event.key];
    if (by) { event.preventDefault(); spin(by[0], by[1]); }
  }, on);

  // 예시 기기: 가운데를 끌면 기울고 둘레를 돌리면 돌아간다. 콤마에서는 실제 기기가 대신한다.
  let pad: SVGSVGElement | undefined, held: AbortController | undefined;
  function control(next: SVGSVGElement | undefined) {
    if (next === pad) return;
    held?.abort();
    pad = next;
    wake();
    if (!next) return;
    held = new AbortController();
    const on = { signal: held.signal };
    let hold: { x: number; y: number; ring: boolean } | undefined;
    const around = (event: PointerEvent) => { const r = next.getBoundingClientRect(); return { x: event.clientX - r.left - r.width / 2, y: event.clientY - r.top - r.height / 2, half: r.width / 2 }; };
    const steer = (pitch: number, roll: number, yaw: number) => { source.move({ pitch, roll, yaw }); wake(); };
    next.addEventListener('pointerdown', (event) => {
      event.preventDefault();
      next.setPointerCapture(event.pointerId);
      const p = around(event);
      hold = { x: p.x, y: p.y, ring: Math.hypot(p.x, p.y) > p.half * 0.72 };
    }, on);
    next.addEventListener('pointermove', (event) => {
      if (!hold) return;
      const p = around(event);
      if (hold.ring) {
        const d = Math.atan2(p.y, p.x) - Math.atan2(hold.y, hold.x);
        steer(0, (Math.atan2(Math.sin(d), Math.cos(d)) * 180) / Math.PI, 0);
      } else steer((p.y - hold.y) * 0.3, 0, (p.x - hold.x) * -0.3);
      hold = { ...hold, x: p.x, y: p.y };
    }, on);
    const letGo = () => { hold = undefined; };
    next.addEventListener('pointerup', letGo, on);
    next.addEventListener('pointercancel', letGo, on);
    next.addEventListener('keydown', (event) => {
      const keys: Record<string, number[]> = event.shiftKey
        ? { ArrowLeft: [0, -0.5, 0], ArrowRight: [0, 0.5, 0] }
        : { ArrowLeft: [0, 0, 0.5], ArrowRight: [0, 0, -0.5], ArrowUp: [-0.5, 0, 0], ArrowDown: [0.5, 0, 0] };
      const by = keys[event.key];
      if (by) { event.preventDefault(); steer(by[0], by[1], by[2]); }
    }, on);
  }

  const first = source.latest();
  const pose = { pitch: first.seen.pitch ?? first.zone.best, roll: first.seen.roll ?? 0, yaw: first.seen.yaw ?? 0 };
  const window3 = { up: first.zone.up, down: first.zone.down, yaw: first.zone.yaw, best: first.zone.best, side: first.seen.yaw == null ? 0 : 1, sure: first.level === 'unknown' ? 0 : 1 };
  let tone = colors[first.level], ok = first.level === 'good' ? 1 : 0, fit = 0, last = 0, asked = 0;
  function wake() {
    if (asked || ending.signal.aborted) return;
    last = performance.now();
    asked = requestAnimationFrame(tick);
  }
  function tick(stamp: number) {
    asked = 0;
    const dt = clamp((stamp - last) / 1000, 0.001, 0.05);
    last = stamp;
    let busy = false;
    const ease = (from: number, to: number, rate: number, near: number) => {
      if (Math.abs(to - from) < near) return to;
      busy = true;
      return from + (to - from) * (1 - Math.exp(-rate * dt));
    };
    const now = source.latest();
    const box = canvas.getBoundingClientRect(), grip = pad?.getBoundingClientRect();
    const bottom = grip && box.height > box.width ? Math.max(grip.top - box.top, box.height * 0.6) : box.height;
    home = homeView(box.width, bottom);
    if (gliding) {
      for (const key of ['az', 'el', 'zoom'] as const) camera[key] = still.matches ? aim[key] : ease(camera[key], aim[key], 9, key === 'zoom' ? 0.001 : 0.02);
      gliding = camera.az !== aim.az || camera.el !== aim.el || camera.zoom !== aim.zoom;
    } else if (!moved) Object.assign(camera, { az: home.az, el: home.el });
    else if (Math.hypot(speed.az, speed.el) > 2) {
      busy = true;
      camera.az += speed.az * dt;
      camera.el = clamp(camera.el + speed.el * dt, -89, 89);
      const slow = Math.exp(-5 * dt);
      speed.az *= slow;
      speed.el *= slow;
    }
    for (const axis of mountAxes) pose[axis] = ease(pose[axis], now.seen[axis] ?? (axis === 'pitch' ? now.zone.best : 0), 14, 0.01);
    for (const key of ['up', 'down', 'yaw', 'best'] as const) window3[key] = ease(window3[key], now.zone[key], 10, 0.01);
    window3.side = now.seen.yaw == null ? 0 : 1;
    window3.sure = ease(window3.sure, now.level === 'unknown' ? 0 : 1, 12, 0.004);
    tone = tone.map((v, i) => ease(v, colors[now.level][i], 14, 0.004));
    ok = ease(ok, now.level === 'good' ? 1 : 0, 12, 0.004);
    fit = ease(fit, now.level === 'good' && now.checks.every((check) => check.close || check.level === 'unknown') ? 1 : 0, 14, 0.004);

    const spots = scene?.render({ camera, pose, window: window3, tone, ok, fit, bottom, home }, colors);
    if (spots) for (const axis of mountAxes) {
      const x = clamp(spots[axis][0], 36, box.width - 36), y = clamp(spots[axis][1], 14, box.height - 14);
      tags[axis].style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px) translate(-50%, -50%)`;
    }
    const hand = source.sample()?.pose;
    if (grip && hand) {
      scene?.handheld({ x: grip.left - box.left, y: grip.top - box.top, size: grip.width }, hand, colors);
      pad?.querySelector('.mount-pad__knob')?.setAttribute('transform', `rotate(${hand.roll.toFixed(1)})`);
    }
    if (busy && !asked) asked = requestAnimationFrame(tick);
  }

  canvas.addEventListener('webglcontextlost', (event) => { event.preventDefault(); scene = null; }, on);
  canvas.addEventListener('webglcontextrestored', () => { scene = createMountScene(canvas); wake(); }, on);
  const size = new ResizeObserver(wake);
  size.observe(canvas);
  const theme = new MutationObserver(() => { colors = readColors(stage); wake(); });
  theme.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  wake();
  return {
    wake,
    control,
    stop() {
      ending.abort();
      held?.abort();
      cancelAnimationFrame(asked);
      size.disconnect();
      theme.disconnect();
      scene?.close();
    },
  };
}
