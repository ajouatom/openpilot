// The running 3D view: the comma's messages in, one picture a frame out. It is made when its slot is shown and goes with everything it holds when it is not (content.js).
import { Feed } from './feed.js';
import { listen } from './messages.js';
import { LiveState, STALE_S } from './state.js';
import { viewInput } from './input.js';
import { Motion } from './motion.js';
import { BEHIND_M, Road3d } from './road3d.js';
import { Screen } from './screen.js';
import { wordsOf } from './words.js';
import { followFingers } from './touch.js';

const LEAST_FRAME_MS = 1000 / 60 - 2, CAR_ON_S = 4, SETTLE_MS = 1000;      // the last word of the car or of the model counts so long for what is said while nothing comes

/** What the device keeps free (rounded corners, the camera, the home bar) at the view's own edges: nothing at an edge that is not the screen's. */
function insetsOf(target, root, probe) {
  const css = target.getComputedStyle(probe), at = root.getBoundingClientRect(), px = (name) => parseFloat(css[`padding${name}`]) || 0;
  return { top: Math.max(0, px('Top') - at.top), left: Math.max(0, px('Left') - at.left), right: Math.max(0, px('Right') - (target.innerWidth - at.right)), bottom: Math.max(0, px('Bottom') - (target.innerHeight - at.bottom)) };
}

/** Draws into root until destroy(). controls: where its own button goes; failed(error): it has stopped by itself. Throws where the browser has no WebGL. */
export function createView({ root, controls, failed, target = globalThis }) {
  const doc = root.ownerDocument, make = (tag, className) => { const e = doc.createElement(tag); e.className = className; return e; };
  const layer = make('div', 'drive-3d__view'), ground = make('canvas', 'drive-3d__canvas'), words = make('canvas', 'drive-3d__canvas'), probe = make('i', 'drive-3d__edges'), note = make('p', 'drive-3d__note'), home = make('button', 'carrot-stage__controlBtn');
  note.setAttribute('role', 'status'); home.type = 'button'; home.hidden = true;
  const say = wordsOf(target), road = new Road3d({ canvas: ground, target }), screen = new Screen(words, road, say), st = new LiveState(), motion = new Motion(BEHIND_M), memo = {};
  layer.append(ground, words, probe, note); root.append(layer); controls.prepend(home);
  const feed = new Feed({ target, hear: listen(st), changed() {} }), leave = followFingers(layer, { camera: screen.camera, scale: () => screen.layout.scale, tap: () => target.ToggleCarrotFullscreen?.({ quiet: false }) });
  home.addEventListener('click', () => screen.camera.release());

  let raf = 0, last = 0, settled = -Infinity, size = '', wasOpen = false, frames = 0;
  /** What does not change from one picture to the next: the slot's size, the edges, the language. */
  function settle(now) {
    settled = now; home.textContent = say('autoView');
    try { screen.reduced = target.matchMedia('(prefers-reduced-motion: reduce)').matches; } catch (_) { screen.reduced = false; }
    const { width, height } = layer.getBoundingClientRect(), dpr = Math.min(target.devicePixelRatio || 1, 2), insets = insetsOf(target, layer, probe), key = JSON.stringify([width, height, dpr, insets]);
    if (key === size) return;
    size = key; screen.insets = insets; screen.resize(Math.max(1, width), Math.max(1, height), dpr);
  }
  /** What there is to say while the road does not come. */
  function notice(t) {
    if (t - st.at.model < STALE_S) return '';
    if (!feed.open) return wasOpen ? 'lost' : 'connecting';
    if (t - st.at.model < CAR_ON_S) return '';
    return t - st.at.car < CAR_ON_S ? 'late' : 'carOff';
  }
  function frame(now) {
    raf = target.requestAnimationFrame(frame);
    if (now - last < LEAST_FRAME_MS) return;
    last = now;
    if (now - settled > SETTLE_MS) settle(now);
    const t = performance.now() / 1000, input = viewInput(st, t, memo), what = notice(t);
    wasOpen ||= feed.open;
    try { screen.draw(motion.update(input, st, t), input, t - st.at.car < STALE_S ? st.cs : null); } catch (error) { destroy(); failed(error); return; }
    frames++;
    const text = what && say(what);
    if (note.textContent !== text) { note.textContent = text; note.hidden = !text; }
    if (home.hidden === screen.camera.touched) home.hidden = !screen.camera.touched;
  }
  function destroy() {
    target.cancelAnimationFrame(raf); feed.stop(); leave(); road.dispose(); layer.remove(); home.remove();
  }
  feed.start(); raf = target.requestAnimationFrame(frame);
  return { resize() { settled = -Infinity; }, destroy, status: () => ({ open: feed.open, bytes: feed.bytes, frames, receiving: performance.now() / 1000 - st.at.model < STALE_S }) };
}
