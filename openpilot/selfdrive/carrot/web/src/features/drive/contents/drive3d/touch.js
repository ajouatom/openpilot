// Fingers and the mouse on the 3D road (camera.js Camera does the moving).
// One finger turns around our car and up and down, two zoom, turn and move along the road. The mouse: dragging turns, with the right button or Shift moves, the wheel zooms.
const SLOP_PX = 8, TAP_MS = 350, TRACE_MS = 90, TWIST_FROM = 0.1;
const OWN = 'button, a, input, select, textarea, label';       // what is pressed there is not for the camera
/** on: { camera, scale(): CSS pixels to a design pixel, tap(): one tap that moved nothing }. Returns a function that lets go of the page again. */
export function followFingers(view, { camera, scale, tap }) {
  const fingers = new Map();
  let moving = false, sliding = false, start = null, last = null, twisted = 0, trace = [];
  const sum = () => {
    const all = [...fingers.values()], n = all.length, x = all.reduce((s, p) => s + p.x, 0) / n, y = all.reduce((s, p) => s + p.y, 0) / n;
    return n < 2 ? { n, x, y } : { n, x, y, apart: Math.max(12, Math.hypot(all[0].x - all[1].x, all[0].y - all[1].y)), angle: Math.atan2(all[1].y - all[0].y, all[1].x - all[0].x) };
  };
  const clock = () => performance.now(), took = (what) => { const t = clock(); trace.push({ t, ...what }); while (trace.length && t - trace[0].t > TRACE_MS) trace.shift(); };
  /** How fast the fingers went just before they left. */
  const speed = () => {
    const t = clock(), out = {};
    trace = trace.filter((s) => t - s.t <= TRACE_MS);
    if (trace.length < 2) return null;
    const span = Math.max(0.03, (t - trace[0].t) / 1000);
    for (const { t: _, ...what } of trace) for (const [k, v] of Object.entries(what)) out[k] = (out[k] || 0) + v / span;
    return out;
  };
  function down(e) {
    if (e.target?.closest?.(OWN) || (e.pointerType === 'mouse' && e.button === 1)) return;
    e.stopPropagation();
    try { view.setPointerCapture?.(e.pointerId); } catch (_) { /* a pointer that is gone already */ }
    fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (fingers.size === 1) { start = { at: clock() }; moving = false; sliding = e.pointerType === 'mouse' && (e.button === 2 || e.shiftKey); }
    else start = null;        // two fingers are never a tap
    last = sum(); trace = []; twisted = 0;
    if (camera.touched) camera.grab();       // a finger stops it where it is
  }
  function move(e) {
    if (!fingers.has(e.pointerId)) return;
    e.stopPropagation();
    fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    const now = sum();
    if (!moving) {
      const far = Math.hypot(now.x - last.x, now.y - last.y), wider = now.n > 1 ? Math.abs(now.apart - last.apart) : 0, turned = now.n > 1 ? Math.abs(now.angle - last.angle) * now.apart / 2 : 0;
      if (Math.max(far, wider, turned) <= (now.n > 1 ? SLOP_PX / 2 : SLOP_PX)) return;
      if (!camera.grab()) return;
      moving = true; start = null; last = now;      // from here on, without a jump
      return;
    }
    const dx = now.x - last.x, dy = now.y - last.y, k = 1 / Math.max(0.05, scale());
    if (now.n < 2) {
      if (sliding) { camera.pan(dx * k, dy * k); took({ right: dx * k, down: dy * k }); } else { camera.orbit(dx, dy); took({ turn: dx, tilt: dy }); }
    } else {
      const times = now.apart / last.apart, turn = Math.atan2(Math.sin(now.angle - last.angle), Math.cos(now.angle - last.angle));
      camera.zoom(times); camera.pan(dx * k, dy * k);
      const twist = Math.abs(twisted) > TWIST_FROM ? turn : 0;       // a pinch is never quite straight: turning begins after a few degrees
      if (twist) camera.twist(twist); else twisted += turn;
      took({ ln: Math.log(times), right: dx * k, down: dy * k, twist });
    }
    last = now;
  }
  function up(e) {
    if (!fingers.delete(e.pointerId)) return;
    e.stopPropagation();
    const t = clock();
    if (fingers.size) { last = sum(); twisted = 0; return; }
    if (moving) { moving = false; camera.let(e.type === 'pointerup' ? speed() : null); }
    else if (camera.touched) camera.let();
    if (start && e.type === 'pointerup' && t - start.at <= TAP_MS) tap();
  }
  function wheel(e) {
    e.preventDefault(); e.stopPropagation();
    if (e.target?.closest?.(OWN) || !camera.grab()) return;
    camera.push(-e.deltaY * (e.deltaMode === 1 ? 0.05 : e.ctrlKey ? 0.01 : 0.0015));
  }
  const menu = (e) => e.preventDefault();
  const stop = (e) => e.stopPropagation();      // the page behind it does not scroll or swipe
  const on = [['pointerdown', down], ['pointermove', move], ['pointerup', up], ['pointercancel', up], ['wheel', wheel, { passive: false }], ['contextmenu', menu],
    ['touchstart', stop, { passive: true }], ['touchmove', stop, { passive: true }], ['touchend', stop, { passive: true }]];
  for (const [type, fn, how] of on) view.addEventListener(type, fn, how);
  return () => { for (const [type, fn, how] of on) view.removeEventListener(type, fn, how); };
}
