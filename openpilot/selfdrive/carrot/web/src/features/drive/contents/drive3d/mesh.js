// Vehicles as meshes: reads assets/drive3d/*_mesh.bin.
// 'HLM1', uint32 header length, JSON header, data; x ahead, y left, z up in steps of `unit`, from the middle of the car on the road.

const ROLL_MOST = 0.42, QUICK_MPS = [2.5, 8];      // rad a picture: with more the spokes would seem to turn back
const LAMPS = Object.freeze({ left: 1, right: 2, brake: 3, head: 4, tail: 5, reverse: 6, turnLeft: 7, turnRight: 8 });

/** Several parts as one: { position (Int16 x 4), normal (Int8 x 4) | null, light, shine (Uint8), paint (Uint8 x 4: colour, gloss),
 * uv (Uint16 x 2, from the picture's upper left corner) | null, lamp (Uint8: LAMPS), index }. */
function joined(buffer, from, parts) {
  const count = parts.reduce((n, p) => n + p.vertices, 0), corners = parts.reduce((n, p) => n + p.triangles * 3, 0), all = (name) => parts.every((p) => Number.isInteger(p[name]));
  const out = { count, position: new Int16Array(count * 4), normal: all('nrm') ? new Int8Array(count * 4) : null, uv: all('uv') ? new Uint16Array(count * 2) : null,
    light: new Uint8Array(count).fill(255), shine: new Uint8Array(count), paint: new Uint8Array(count * 4), lamp: new Uint8Array(count), index: new (count > 65535 ? Uint32Array : Uint16Array)(corners) };
  let v = 0, i = 0;
  for (const p of parts) {
    const n = p.vertices, faces = new Uint16Array(buffer, from + p.idx, p.triangles * 3);
    out.position.set(new Int16Array(buffer, from + p.pos, n * 4), v * 4);
    if (out.normal) out.normal.set(new Int8Array(buffer, from + p.nrm, n * 4), v * 4);
    if (out.uv) out.uv.set(new Uint16Array(buffer, from + p.uv, n * 2), v * 2);
    for (const name of ['light', 'shine']) if (Number.isInteger(p[name])) out[name].set(new Uint8Array(buffer, from + p[name], n), v);
    const paint = [...(p.color || [1, 1, 1]), p.gloss || 0].map((c) => Math.round(Math.max(0, Math.min(1, c)) * 255));
    for (let k = 0; k < n; k++) out.paint.set(paint, (v + k) * 4);
    out.lamp.fill(LAMPS[p.lamp] || 0, v, v + n);
    for (let k = 0; k < faces.length; k++) out.index[i + k] = faces[k] + v;
    v += n; i += faces.length;
  }
  return out;
}

/** How far wheels have turned { angle (rad), blur (0..1: one sees no spokes any more) } `dt` s later at `speed` m/s, backwards below 0. */
export function rolled({ angle = 0 } = {}, speed, dt, radius) {
  const turn = Math.max(-ROLL_MOST, Math.min(ROLL_MOST, speed * dt / radius)), t = Math.max(0, Math.min(1, (Math.abs(speed) - QUICK_MPS[0]) / (QUICK_MPS[1] - QUICK_MPS[0])));
  return { angle: (angle + turn) % (2 * Math.PI), blur: t * t * (3 - 2 * t) };
}

/** { scale (metres to a step), length, width, height, skin, glow (names of its pictures, or null), body, over (joined() of its parts; with a
 * skin the lamps are apart, to be drawn over the body in the light of `glow`), lamps: { left: [x, y, z], ... } in metres,
 * wheels: joined()s with their hub in steps of `scale` and their radius in metres, quick: from a place on them to that of them turning fast }. */
export function readMesh(buffer) {
  const head = new DataView(buffer);
  if (buffer.byteLength < 8 || head.getUint32(0, false) !== 0x484C4D31) throw new Error('not a vehicle mesh');
  const from = 8 + head.getUint32(4, true), info = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 8, from - 8))), skin = info.skin && info.glow ? info.skin : null, lamps = {};
  for (const p of info.parts) {
    if (!LAMPS[p.lamp] || !p.vertices) continue;
    const places = new Int16Array(buffer, from + p.pos, p.vertices * 4), sum = [0, 0, 0];
    for (let k = 0; k < p.vertices; k++) for (let a = 0; a < 3; a++) sum[a] += places[k * 4 + a];
    lamps[p.lamp] = sum.map((s) => s / p.vertices * info.unit);
  }
  const turns = (p) => !!skin && !!p.hub, wheels = info.parts.filter(turns).map((p) => ({ ...joined(buffer, from, [p]), hub: p.hub.map((v) => v / info.unit), radius: p.radius }));
  return { wheels, quick: info.quick || null, scale: info.unit, length: info.length, width: info.width, height: info.height, skin, glow: skin ? info.glow : null, stamp: info.stamp || "", lamps,
    body: joined(buffer, from, skin ? info.parts.filter((p) => !p.lamp && !turns(p)) : info.parts), over: skin ? joined(buffer, from, info.parts.filter((p) => p.lamp)) : null };
}
