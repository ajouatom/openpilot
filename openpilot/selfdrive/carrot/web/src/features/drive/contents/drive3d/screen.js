// What is written over the 3D road, on a 2D canvas of its own: the speed and the state at the top left, the next turn, the clock, the light we stop at, the distance
// to the car ahead, the turn signals, an alert and the way to go at the bottom. Places that lie on the road come from the camera's `sight`.
import * as M from './model.js';
import { CARD, layoutOf } from './layout.js';
import { stateWord, timeParts, turnWord } from './words.js';
import { Camera, bendAhead, curveAhead, roadWidth } from './camera.js';
import { CAR_SCALE } from './look.js';

const FAMILY = '"Pretendard","Noto Sans KR","Apple SD Gothic Neo",system-ui,sans-serif', WEIGHTS = { regular: 400, medium: 500, semibold: 600, bold: 700 };
const LIMIT_TEXT = [17, 17, 17, 1], WHITE = [255, 255, 255, 1];
const SIGNAL_LAMPS = [[255, 58, 48], [255, 190, 40], [44, 226, 118]];      // the traffic light: red, yellow, green
const SIGNAL_W_M = 2.9, SIGNAL_MIN_PX = 54, SIGNAL_MAX_PX = 80, SIGNAL_UP_M = 5.2;
// an alert: its title (a critical one's), least, what is under it; between the sign and the title, the title and the detail; the ground under it goes so far beyond the text and up
const ALERT = Object.freeze({ size: 28, critical: 33, least: 20, detail: 19, gap: 11, under: 7, beyond: 110, tall: 62 });
const ALERT_SHADE = [[0, [40, 8, 13], 0.95], [0.32, [50, 10, 15], 0.86], [0.55, [66, 12, 18], 0.54], [0.78, [84, 15, 21], 0.18], [1, [96, 16, 23], 0]], ALERT_SHADE_BEYOND = 230, ALERT_SHADE_TALL = 100;
const BESIDE_S = 0.3, CARD_S = 0.3;  // the distance over to another side of the car ahead; the road away from under the next turn's card

class Painter {
  constructor(ctx) { this.ctx = ctx; this.measures = new Map(); this.spacing = 'letterSpacing' in ctx; }
  font(size, weight, spacing) { this.ctx.font = `${WEIGHTS[weight]} ${size}px ${FAMILY}`; if (this.spacing) this.ctx.letterSpacing = `${spacing}px`; }
  measure(text, size, weight, spacing = 0) {
    if (!text) return 0;
    const key = `${size}|${weight}|${spacing}|${text}`;
    let w = this.measures.get(key);
    if (w === undefined) {
      this.font(size, weight, spacing);
      w = this.ctx.measureText(text).width + (this.spacing ? 0 : spacing * text.length);
      if (this.measures.size > 1000) this.measures.clear();
      this.measures.set(key, w);
    }
    return w;
  }
  /** Text vertically centred on y; returns its width. */
  text(text, x, y, size, color, weight = 'medium', anchor = 'left', spacing = 0, alpha = 1) {
    const { ctx } = this, w = this.measure(text, size, weight, spacing);
    if (!w) return 0;
    this.font(size, weight, spacing); ctx.textBaseline = 'middle'; ctx.textAlign = 'left'; ctx.fillStyle = M.css(color, alpha);
    ctx.fillText(text, anchor === 'center' ? x - w / 2 : anchor === 'right' ? x - w : x, y);
    return w;
  }
  ellipsize(text, size, weight, most) {
    if (this.measure(text, size, weight) <= most) return text;
    let lo = 0, hi = text.length;
    while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (this.measure(text.slice(0, mid) + '…', size, weight) <= most) lo = mid; else hi = mid - 1; }
    return text.slice(0, lo) + '…';
  }
  rounded(x, y, w, h, r, color) { const { ctx } = this; ctx.beginPath(); ctx.roundRect(x, y, w, h, Math.max(0, Math.min(r, w / 2, h / 2))); ctx.fillStyle = M.css(color); ctx.fill(); }
  circle(cx, cy, r, color) { const { ctx } = this; ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2); ctx.fillStyle = M.css(color); ctx.fill(); }
  polygon(points, color) { const { ctx } = this; ctx.beginPath(); points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.closePath(); ctx.fillStyle = M.css(color); ctx.fill(); }
  /** stops: [[where from the middle (0) to the edge (1), css colour]] */
  shade(cx, cy, rx, ry, stops) {
    const { ctx } = this, g = ctx.createRadialGradient(0, 0, 0, 0, 0, rx);
    for (const [at, color] of stops) g.addColorStop(at, color);
    ctx.save(); ctx.translate(cx, cy); ctx.scale(1, ry / rx); ctx.fillStyle = g; ctx.beginPath(); ctx.arc(0, 0, rx, 0, Math.PI * 2); ctx.fill(); ctx.restore();
  }
}

export class Screen {
  /** road: road3d.js Road3d; say: words.js. */
  constructor(canvas, road, say) { this.canvas = canvas; this.ctx = canvas.getContext('2d'); this.p = new Painter(this.ctx); this.road = road; this.say = say; this.camera = new Camera(); this.card = { show: 0 }; this.boxes = {}; this.before = {}; this.times = {}; this.beside = null; this.insets = {}; this.resize(1, 1, 1); }
  resize(w, h, dpr) {
    this.cssW = w; this.cssH = h; this.dpr = dpr; this.canvas.width = Math.max(1, Math.round(w * dpr)); this.canvas.height = Math.max(1, Math.round(h * dpr));
    this.place(); this.p.measures.clear(); this.road.resize(w, h, dpr);
  }
  place() { this.layout = layoutOf(this.cssW, this.cssH, { card: this.hasCard, insets: this.insets }); }
  /** view: motion.js's; input: input.js viewInput; cs: the last carState, where the car still tells. Returns whether the road could be drawn. */
  draw(view, input, cs, pal = M.PALETTE) {
    const g = input.guidance, way = !!g && (g.goalTime > 0 || g.goalDistance > 0);
    if (this.hasCard !== way) { this.hasCard = way; this.place(); }
    const { ctx } = this, L = this.layout, s = L.scale * this.dpr, alert = view.alertOpacity > 0.3;
    this.before = this.boxes; this.boxes = {};     // what was written where
    if (!this.drawRoad(view, cs, pal)) return false;
    ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
    ctx.setTransform(s, 0, 0, s, (this.cssW - L.W * L.scale) / 2 * this.dpr, (this.cssH - L.H * L.scale) / 2 * this.dpr);
    if (view.signal) this.drawTrafficLight(view.signal);
    this.drawSignals(view, pal);
    this.drawLead(view, pal);
    const beside = this.drawInstruments(input, cs, pal);
    this.drawClock(pal);
    if (g) this.drawTurn(beside, g, pal);
    if (way && L.card && !alert) this.drawWay(L.card, g, pal);
    this.drawAlert(view, pal, cs?.gear === 'R');
    return true;
  }

  // --- the 3D road (road3d.js), and the places on it ---
  drawRoad(view, cs, pal) {
    const vp = this.layout.scene, { card, before, camera } = this, { turn } = before;
    camera.update(vp, { kph: cs ? cs.shown * 3.6 : null, reverse: cs?.gear === 'R', width: roadWidth(view), bend: bendAhead(view), curve: curveAhead(view.way, view.speed, view.changing), speed: view.speed, reduced: this.reduced }, view.now);
    this.sight = camera.sight();
    // the words and the next turn's card as they were drawn last
    const dt = Math.max(0, view.now - (card.at ?? view.now)), low = Math.max(...['gears', 'speed', 'state', 'sign'].map((k) => (before[k] ? before[k].y + before[k].h : -Infinity)));
    Object.assign(card, turn, { show: M.approach(card.show, turn ? 1 : 0, dt, CARD_S), at: view.now });
    if (low > 0) card.low = low + (card.low === undefined ? 0 : (card.low - low) * Math.exp(-dt / CARD_S));
    const { signals: lamps } = view, [left, right] = M.signalSides(cs);
    const ego = { brake: Number(!!cs?.brake), reverse: Number(cs?.gear === 'R'), left: left ? lamps.left.lit : 0, right: right ? lamps.right.lit : 0 };
    return this.road.draw({ view, pal, ego, sight: this.sight, vp, scale: this.layout.scale * this.dpr, card });
  }
  /** What a box standing on the road covers of the screen: { x: its middle, top, ground: its lowest place, w, h, seen }. */
  boxOn(lateral, forward, heading, length, width, height) {
    const s = Math.sin(heading), c = Math.cos(heading);
    let left = Infinity, right = -Infinity, top = Infinity, ground = -Infinity, depth = Infinity;
    for (const ahead of [0, length]) for (const side of [-width / 2, width / 2]) for (const up of [0, height]) {
      const p = this.sight.at(lateral + s * ahead + c * side, forward + c * ahead - s * side, up);
      left = Math.min(left, p.x); right = Math.max(right, p.x); top = Math.min(top, p.y); ground = Math.max(ground, p.y); depth = Math.min(depth, p.depth);
    }
    return { x: (left + right) / 2, top, ground, w: right - left, h: ground - top, seen: depth > 0.5 };
  }
  carSpot(car) { return this.boxOn(car.lateral, car.forward, car.heading, 4.1 * CAR_SCALE, M.CAR_WIDTH_M * CAR_SCALE, M.CAR_HEIGHT_M * CAR_SCALE); }

  // --- the traffic light: a Korean one, red, yellow and green side by side, over the stop line ---
  /** { cx, cy, w } of its box: the same place over the road for any camera; seen from above it moves on. */
  signalBox({ lateral, forward }) {
    const vp = this.layout.scene, S = this.sight, s = vp.scale, p = S.at(lateral, forward + 9 * S.above, SIGNAL_UP_M * (1 - 0.8 * S.above));
    const w = Math.max(SIGNAL_MIN_PX * s, Math.min(SIGNAL_MAX_PX * s, SIGNAL_W_M * p.k)), sky = S.cy - S.focal * Math.tan(S.tilt);
    return { cx: Math.max(vp.left + 70 * s, Math.min(vp.right - 70 * s, p.x)), cy: Math.max(p.y, Math.max(sky, this.layout.top) + 5 * s + w * 0.2), w, seen: p.seen && p.x > vp.left - 20 && p.x < vp.right + 20 && p.y < this.layout.info };
  }
  drawTrafficLight(signal) {
    const s = this.layout.scene.scale, { ctx, p } = this, a = signal.show, { cx, cy, w, seen } = this.signalBox(signal);
    if (!seen || !(a > 0.01)) return;
    const h = w * 0.37, r = w * 0.125, deep = Math.max(1.5 * s, w * 0.05), box = (y, wide, high, round, color) => p.rounded(cx - wide / 2, y - high / 2, wide, high, round, color);
    const disc = (x, size, stops) => p.shade(x, cy, size, size, stops.map(([at, c, alpha]) => [at, `rgba(${c.map(Math.round).join(',')},${alpha})`]));
    ctx.save(); ctx.globalAlpha = a;
    // its body: the back a little higher and further off, then the face with a light upper edge
    box(cy - deep, w - deep * 1.2, h, h * 0.3, [30, 32, 36, 1]); box(cy, w, h, h * 0.3, [52, 55, 61, 1]); box(cy + 0.1 * s, w - 1.6 * s, h - 1.7 * s, h * 0.27, [20, 21, 24, 1]);
    SIGNAL_LAMPS.forEach((lamp, i) => {
      const x = cx + (i - 1) * w * 0.305, on = signal.lit[i], hot = lamp.map((v) => v + (255 - v) * 0.45), dim = lamp.map((v) => v * 0.16 + 14);
      ctx.globalAlpha = a;
      disc(x, r, [[0, dim, 1], [0.86, dim, 1], [1, dim, 0]]);
      if (on > 0) {
        ctx.globalAlpha = a * on;
        disc(x, r * 3.1, [[0, lamp, 0.59], [0.34, lamp, 0.36], [1, lamp, 0]]); disc(x, r, [[0, hot, 1], [0.5, lamp, 1], [0.88, lamp, 1], [1, lamp, 0]]);
      }
      // the hood over it
      ctx.globalAlpha = a * 0.92; ctx.lineWidth = r * 0.17; ctx.strokeStyle = 'rgb(8,9,11)';
      ctx.beginPath(); ctx.arc(x, cy - r * 0.2, r * 1.03, 188 * Math.PI / 180, 352 * Math.PI / 180); ctx.stroke();
    });
    ctx.restore();
  }

  // --- the distance to the car ahead: over it, or beside it where the light hangs over it ---
  drawLead(view, pal) {
    const L = this.layout, { scene: vp, ui: u } = L, car = view.lead && view.cars.find((c) => c.lead), box = car && this.carSpot(car);
    let fade = box?.seen && box.x > vp.left && box.x < vp.right ? M.sideFade(vp, box.x) * car.opacity : 0;
    const text = car ? `${view.lead.forward.toFixed(1)} m` : '', size = 24 * u, wide = this.p.measure(text, size, 'semibold'), at = car ? { x: box.x, y: box.top - 21 * u } : null;
    let aside = 0;
    if (fade > 0 && view.signal) {
      const { cx, cy, w } = this.signalBox(view.signal), free = Math.max(Math.abs(cx - box.x) - (w + wide) / 2, Math.abs(cy - at.y) - w * 0.185 - 13 * u);
      aside = view.signal.show * Math.max(0, Math.min(1, 1 - free / (12 * u)));
      if (aside > 0) {
        const y = box.ground - box.h * 0.45, far = box.w / 2 + 10 * u + wide / 2, side = this.sideOf(view, car, { x: box.x, y, far, wide, high: size });
        at.x += far * side * aside; at.y += (y - at.y) * Math.abs(side) * aside;
      }
    }
    if (!aside) this.beside = null;
    if (!(fade > 0)) return;
    // it makes way for what is written on the screen
    const w = 44, h = 16;
    let free = Math.min(at.y - h, L.info - h - at.y);
    for (const b of Object.values(this.before)) free = Math.min(free, Math.max(b.x - at.x - w, at.x - w - b.x - b.w, b.y - at.y - h, at.y - h - b.y - b.h));
    fade *= Math.max(0, Math.min(1, free / 10 + 1));
    this.p.text(text, at.x, at.y, size, pal.fg, 'semibold', 'center', 0, fade);
  }
  /** On which side of the car ahead it goes: 1 right if there is room, else -1 left: not over another car, nor over what is written on the screen; 0: there is none. */
  sideOf(view, car, { x, y, far, wide, high }) {
    const { scene: { left, right }, ui: u } = this.layout, dt = this.since('beside', view.now), taken = [];
    for (const c of view.cars) if (c !== car && c.opacity > 0.1) { const b = this.carSpot(c); if (b.seen) taken.push([b.x - b.w / 2, b.top, b.x + b.w / 2, b.ground]); }
    for (const b of Object.values(this.before)) taken.push([b.x, b.y, b.x + b.w, b.y + b.h]);
    const free = (side, more) => {
      const x0 = x + side * far - wide / 2 - more, x1 = x0 + wide + 2 * more, y0 = y - high / 2 - more, y1 = y + high / 2 + more;
      return x0 > left && x1 < right && taken.every(([a, b, c, d]) => c < x0 || a > x1 || d < y0 || b > y1);
    };
    const { side = 0, k = null } = this.beside || {}, to = side && free(side, 2 * u) ? side : free(1, 6 * u) ? 1 : free(-1, 6 * u) ? -1 : 0, now = k === null ? to : M.approach(k, to, dt, BESIDE_S);
    this.beside = { side: to, k: now };
    return Math.sign(now) * M.smooth(Math.abs(now), 0, 1);
  }
  /** Seconds since `name` was drawn last; Infinity where that is not known or long ago: then it is at once what it goes over to. */
  since(name, now) { const dt = now - this.times[name]; this.times[name] = now; return dt >= 0 && dt < 1 ? dt : Infinity; }

  // --- turn signals: green arrows either side of our car, flashing; hazards add a triangle over it ---
  drawSignals(view, pal) {
    const { left, right, hazard } = view.signals, S = this.sight;
    if (!(left.show > 0 || right.show > 0 || hazard > 0)) return;
    const back = M.REAR_M + 2.4 * S.above, h = M.CAR_HEIGHT_M * CAR_SCALE, k = S.at(0, back, h * 0.4).k, r = Math.max(18, Math.min(40, h * k * 0.36)), out = M.CAR_WIDTH_M * CAR_SCALE / 2 + 1.55 * r / k;
    for (const [lamp, dir] of [[left, -1], [right, 1]]) if (lamp.show > 0) {
      const { x, y } = S.at(dir * out, back, h * 0.4), s = r * 0.61;
      this.badge(x, y, r, lamp.show, lamp.lit, pal.signal, pal, (c) => this.p.polygon([[-0.9, -0.28], [0.05, -0.28], [0.05, -0.75], [0.95, 0], [0.05, 0.75], [0.05, 0.28], [-0.9, 0.28]].map(([a, b]) => [x + dir * a * s, y + b * s]), c));
    }
    if (hazard > 0) {
      const { x, y } = S.at(0, back, h * (0.8 + 0.6 * S.above)), s = r * 0.5, { ctx } = this;
      this.badge(x, y, r * 0.8, hazard, Math.max(left.lit, right.lit), pal.red, pal, (c) => {
        ctx.beginPath(); ctx.moveTo(x, y - s); ctx.lineTo(x + s * 0.95, y + s * 0.7); ctx.lineTo(x - s * 0.95, y + s * 0.7); ctx.closePath(); ctx.lineWidth = r * 0.14; ctx.lineJoin = 'round'; ctx.strokeStyle = M.css(c); ctx.stroke();
      });
    }
  }
  /** A tell-tale on a dark round badge (it sits on the road, over lane lines): a glow and a lit rim while the lamp
   * is on; between flashes the symbol stays, dimmed, so its place does not jump. */
  badge(x, y, r, show, lit, tone, pal, symbol) {
    const { p, ctx } = this, on = lit * show, of = (a) => [tone[0], tone[1], tone[2], a];
    if (on > 0.01) p.shade(x, y, r * 2.1, r * 2.1, [[0, M.css(of(0.34 * on))], [1, M.css(of(0))]]);
    p.circle(x, y, r, [...pal.pill.slice(0, 3), pal.pill[3] * show]);
    ctx.lineWidth = Math.max(1, r * 0.08); ctx.strokeStyle = M.css(of(show * (0.25 + 0.6 * lit))); ctx.stroke();
    symbol(of(show * (0.28 + 0.72 * lit)));
  }

  // --- words ---
  /** Top left: the gears, the speed, what openpilot does and holds, the limit. Returns where the speed ends. */
  drawInstruments(input, cs, pal) {
    const { p, say, layout: L } = this, C = L.column, x = L.left, { size } = C, gear = cs?.gear || '', pitch = C.gears * 0.55, word = stateWord(input.longActive, input.latActive), engaged = word !== 'manual';
    const room = (L.upright ? L.right : L.W / 2 - (L.small ? 24 : 60)) - x;
    let wide = 0, cx = x, y = L.top + C.gears * 0.55;
    for (const letter of 'PRND') cx += p.text(letter, cx, y, C.gears, letter !== gear ? pal.fg3 : engaged ? pal.accent : pal.fg, 'semibold') + pitch;
    this.boxes.gears = { x, y: L.top, w: cx - x, h: C.gears * 1.1 };
    const speed = cs ? String(M.wholeKph(cs.shown * 3.6)) : '--';
    y += C.gears + size * 0.42;
    p.text(speed, x - size * 0.045, y, size, cs ? pal.fg : pal.fg3, 'regular', 'left', -size * 0.045);
    const end = x + p.measure(speed.length >= 3 ? '188' : '88', size, 'regular', -size * 0.045);
    y += size * 0.42 + C.unit * 0.7;
    p.text('km/h', x, y, C.unit, pal.fg2, 'medium');
    let low = y + C.unit * 0.5;
    this.boxes.speed = { x, y: L.top + C.gears * 1.1, w: end - x, h: low - L.top - C.gears * 1.1 };
    const under = low, line = (text, px, color, weight, alpha = 1) => { wide = Math.max(wide, p.text(p.ellipsize(text, px, weight, room), x, y, px, color, weight, 'left', 0, alpha)); low = y + px * 0.5; };
    if (input.live) { y += C.unit * 0.5 + C.state * 1.5; line(say(word), C.state, engaged ? pal.accent : pal.fg2, 'semibold'); }
    const set = C.set && cs ? [cs.setKph ? say('set', { speed: M.wholeKph(cs.setKph) }) : '', input.gap ? say('gap', { level: input.gap }) : ''].filter(Boolean).join(' · ') : '';
    if (set) { y += 20; line(set, C.set, pal.fg2, 'medium', input.cruiseOn ? 1 : 0.6); }
    this.boxes.state = { x, y: under, w: wide, h: low - under };
    if (input.limitKph) {
      const cy = low + 10 + C.r;
      p.circle(x + C.r, cy, C.r, pal.red); p.circle(x + C.r, cy, C.r * 0.76, WHITE); p.text(String(input.limitKph), x + C.r, cy, C.digits, LIMIT_TEXT, 'bold', 'center', -1);
      this.boxes.sign = { x, y: low, w: Math.max(C.r * 2, 56), h: 10 + C.r * 2 };
    }
    return end;
  }
  /** Beside the speed: the next turn's arrow, how far it is, the road's name. */
  drawTurn(from, g, pal) {
    const { p, layout: L } = this, C = L.column, T = C.turn, x = from + C.gap, y = L.top + T.dy, { h } = T, [value, unit] = M.formatTurnDistance(g.turnDistance);
    const road = p.ellipsize(g.mainText || this.say(turnWord(g.turnInfo)), T.road, 'medium', Math.min(T.most, L.right - x - h * 1.28)), vw = p.measure(value, T.value, 'semibold', -0.3), us = T.value * 0.66;
    const w = h + Math.max(vw + 4 + p.measure(unit, us, 'medium'), p.measure(road, T.road, 'medium')) + h * 0.28;
    p.rounded(x, y, w, h, CARD.r, pal.hint);
    this.arrow(M.turnIcon(g.turnInfo), x + h * 0.52, y + h / 2, h * 0.005, pal.fg);
    p.text(value, x + h, y + h * 0.36, T.value, pal.fg, 'semibold', 'left', -0.3); p.text(unit, x + h + vw + 4, y + h * 0.4, us, pal.fg); p.text(road, x + h, y + h * 0.72, T.road, pal.fg2);
    this.boxes.turn = { x, y, w, h };
  }
  arrow(kind, cx, cy, scale, color) {
    const at = ([x, y]) => [cx + ((kind === 'left' ? 100 - x : x) - 50) * scale, cy + (y - 50) * scale], poly = (points) => this.p.polygon(points.map(at), color);
    const round = (x, y, r, from, to) => Array.from({ length: 13 }, (_, i) => { const a = (from + (to - from) * i / 12) * Math.PI / 180; return [x + r * Math.cos(a), y - r * Math.sin(a)]; });
    if (kind === 'left' || kind === 'right') { poly([[34, 94], ...round(58, 50, 24, 180, 90), [68, 26], [68, 44], ...round(58, 50, 6, 90, 180), [52, 94]]); poly([[68, 10], [94, 35], [68, 60]]); }
    else if (kind === 'uturn') { poly([[74, 94], ...round(50, 42, 24, 0, 180), [26, 60], [42, 60], ...round(50, 42, 8, 180, 0), [58, 94]]); poly([[14, 58], [54, 58], [34, 86]]); }
    else { poly([[42, 94], [42, 40], [58, 40], [58, 94]]); poly([[22, 44], [50, 8], [78, 44]]); }
  }
  drawClock(pal) {
    const { p, layout: L } = this, s = L.column.gears * 1.15, text = M.clock12(new Date()), w = p.text(text, L.right, L.top + L.column.gears * 0.55, s, pal.fg, 'medium', 'right');
    this.boxes.clock = { x: L.right - w, y: L.top, w, h: s };
  }
  /** The way to go: when we are there, how long and how far. */
  drawWay(r, g, pal) {
    const { p, say } = this, right = r.x + r.w - 16, y = r.y + r.h / 2;
    p.rounded(r.x, r.y, r.w, r.h, CARD.r, pal.panel); this.boxes.way = r;
    /** [[value, unit], ...] up to x; returns how wide. */
    const numbers = (pairs, x, size) => {
      const from = x;
      for (const [value, unit] of [...pairs].reverse()) { x -= p.text(unit, x, y + 2, 13, pal.fg2, 'medium', 'right') + 3; x -= p.text(value, x, y, size, pal.fg, 'semibold', 'right', -0.3) + 5; }
      return from - x;
    };
    if (g.goalTime > 0) { const at = M.clock12(new Date(Date.now() + g.goalTime * 1000)), w = p.text(at, r.x + 16, y, 21, pal.fg, 'semibold', 'left', -0.3); p.text(say('arrival'), r.x + 19 + w, y + 2, 13, pal.fg2); }
    const far = g.goalDistance > 0 ? numbers([[(g.goalDistance / 1000).toFixed(1), 'km']], right, 17) + 9 : 0;
    if (g.goalTime > 0) numbers(timeParts(g.goalTime, say), right - far, 17);
  }
  /** Without a box under our car, in the card's place, so that it hides nothing of the road ahead. A critical one is larger, on a red glow. In reverse, with the road
   * behind us there, it stands over the car. */
  drawAlert({ alert, alertOpacity: a }, pal, reverse) {
    if (!alert || !(a > 0)) return;
    const { p, ctx } = this, L = this.layout, u = L.ui, W = L.W / u, { text1, text2, status } = alert, critical = status >= 2, tone = [pal.accent, pal.warn, pal.red][Math.min(2, status)];
    let size = critical ? ALERT.critical : ALERT.size;
    const most = Math.min(700, W - 60) - ALERT.gap - size;
    while (size > ALERT.least && p.measure(text1 || text2, size, 'semibold') > most) size -= 1;
    const title = p.ellipsize(text1 || text2, size, 'semibold', most), detail = text1 && text2 ? p.ellipsize(text2, ALERT.detail, 'regular', most) : '';
    const icon = size * 0.94, wide = icon + ALERT.gap + p.measure(title, size, 'semibold'), half = Math.max(wide, p.measure(detail, ALERT.detail, 'regular')) / 2, high = size + (detail ? ALERT.under + ALERT.detail : 0);
    const row = (L.H - L.alert.top - L.alert.below) / u, cx = L.alert.cx / u, top = (reverse ? L.alert.over / u : L.alert.top / u + Math.max(0, row - high) / 2) + 10 * (1 - a), cy = top + size / 2, x = cx - wide / 2;
    ctx.save(); ctx.scale(u, u);
    const shade = critical ? ALERT_SHADE : [[0, pal.bg0, 0.95], [0.6, pal.bg0, 0.86], [1, pal.bg0, 0]];
    p.shade(cx, top + high / 2, half + (critical ? ALERT_SHADE_BEYOND : ALERT.beyond), critical ? ALERT_SHADE_TALL : ALERT.tall, shade.map(([at, color, much]) => [at, M.css([color[0], color[1], color[2], much * a])]));
    p.circle(x + icon / 2, cy, icon / 2, [tone[0], tone[1], tone[2], a]); p.text(status ? '!' : 'i', x + icon / 2, cy, icon * 0.66, pal.alertIconText, 'bold', 'center', 0, a);
    p.text(title, x + icon + ALERT.gap, cy, size, pal.fg, 'semibold', 'left', 0, a);
    p.text(detail, cx, top + size + ALERT.under + ALERT.detail / 2, ALERT.detail, pal.fg2, 'regular', 'center', 0, a);
    ctx.restore();
  }
}
