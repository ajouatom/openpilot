// The comma's messages for the 3D view: the same /ws/raw_multiplex every page may use, open only while the view is. What is read of each
// message is listed here (slots as in js/realtime/raw_capnp.js); the rest of it is not decoded.
import "../../../../../js/realtime/raw_capnp.js";

const f32 = (offset) => ({ kind: "float32", offset }), i32 = (offset) => ({ kind: "int32", offset }), i16 = (offset) => ({ kind: "int16", offset });
const bool = (offset) => ({ kind: "bool", offset }), text = (offset) => ({ kind: "text", offset }), list = (offset) => ({ kind: "list<float32>", offset });
const number = (offset) => ({ kind: "enum", offset }), named = (offset, values) => ({ kind: "enum", offset, values });
const part = (offset, fields) => ({ kind: "struct", offset, schema: { fields } }), parts = (offset, fields) => ({ kind: "list<struct>", offset, schema: { fields } });
const XY = { x: list(0), y: list(1) };
const SCHEMAS = {
  carState: { fields: {
    vEgo: f32(0), aEgo: f32(7), vEgoCluster: f32(14), vCruiseCluster: f32(19), steeringAngleDeg: f32(4), brakePressed: bool(65), brakeLights: bool(68), leftBlinker: bool(69),
    rightBlinker: bool(70), canValid: bool(74), leftBlindspot: bool(352), rightBlindspot: bool(353), canTimeout: bool(358), pcmCruiseGap: i16(44), leftLaneLine: i16(61),
    rightLaneLine: i16(62), gearShifter: named(5, ["unknown", "park", "drive", "neutral", "reverse", "sport", "low", "brake", "eco", "manumatic"]), cruiseState: part(2, { enabled: bool(0) }),
    leftRearLongDist: f32(34), rightRearLongDist: f32(35), leftRearLatDist: f32(36), rightRearLatDist: f32(37),
  } },
  selfdriveState: { fields: { enabled: bool(16), personality: number(5), alertStatus: number(2), alertSize: number(3), alertText1: text(0), alertText2: text(1) } },
  carControl: { fields: { latActive: bool(2), longActive: bool(3) } },
  modelV2: { fields: {
    timestampEof: { kind: "uint64", offset: 2 }, position: part(0, XY), orientationRate: part(3, { z: list(2), t: list(3) }), laneLines: parts(4, XY), laneLineProbs: list(5),
    roadEdges: parts(6, XY), roadEdgeStds: list(10), leadsV3: parts(12, { prob: f32(0), x: list(1), y: list(3), v: list(5) }), meta: part(8, { laneChangeState: number(9), laneChangeDirection: number(10) }),
  } },
  radarState: { fields: { leadOne: part(1, { dRel: f32(0), yRel: f32(1), vRel: f32(2), vLead: f32(4), status: bool(321), radar: bool(322) }) } },
  liveTracks: { fields: { points: parts(1, { trackId: { kind: "uint64", offset: 0 }, dRel: f32(2), yRel: f32(3), vRel: f32(4), yvRel: f32(6), vLead: f32(8),
    radarSource: named(15, ["frontRadar", "scc", "corner235", "corner180", "corner430"]) }) } },
  carrotMan: { fields: { activeCarrot: i32(0), nRoadLimitSpeed: i32(1), xTurnInfo: i32(6), xDistToTurn: i32(7), szTBTMainText: text(3), nGoPosDist: i32(17), nGoPosTime: i32(18), vehicleNaviActive: bool(640),
    externalRouteActive: bool(646), externalNavigationConnected: bool(664) } },
  longitudinalPlan: { fields: { trafficState: i32(22), signalObservationColor: { kind: "int8", offset: 168 } } },
};
/** Nothing here changes faster than the picture can follow it: the comma sends each of them no more often than this. */
const LEAST_MS = 100, AGAIN_MS = 1000;
/** carrotMan comes 10 times a second even while the car is off. Nothing at all for so long: the comma has gone without closing (it was switched off, or the Wi-Fi broke). */
const SILENT_MS = 5000;
const names = new TextDecoder();

/** Event.logMonoTime, the first number of a capnp Event, in seconds; 0 where it cannot be read. */
function eventTime(bytes) {
  if (bytes.length < 24) return 0;
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength), segments = view.getUint32(0, true) + 1, root = 4 * (segments + 1 + (segments + 1) % 2);
  if (root + 8 > bytes.length) return 0;
  const low = view.getUint32(root, true);        // a struct pointer to where its numbers are, right after it in the same segment
  const at = root + 8 + 8 * (low >> 2), nanos = (low & 3) === 0 && at + 8 <= bytes.length ? Number(view.getBigUint64(at, true)) : 0;
  return nanos > 0 && nanos < 1e17 ? nanos * 1e-9 : 0;
}
/** One frame of the socket: { service, made: the comma's seconds, message }, or null. */
export function decodeFrame(bytes) {
  const end = 1 + bytes[0], service = names.decode(bytes.subarray(1, end)), event = bytes.subarray(end);
  try {
    const message = globalThis.CarrotRawCapnp.decodeEventFields(service, event, SCHEMAS);
    return message && { service, made: eventTime(event), message };
  } catch (_) { return null; }
}

export class Feed {
  /** hear(frame, t): a message (decodeFrame) that came at t (s, performance.now); changed(): the connection came or went. */
  constructor({ hear, changed, target = globalThis }) { this.hear = hear; this.changed = changed; this.target = target; this.socket = null; this.timer = this.silent = 0; this.open = false; this.bytes = 0; }
  start() {
    if (this.socket || this.timer) return;
    const { location, WebSocket } = this.target, services = Object.keys(SCHEMAS).join(",");
    const socket = this.socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/raw_multiplex?services=${services}&least_ms=${LEAST_MS}`);
    const listen = () => { clearTimeout(this.silent); this.silent = setTimeout(() => socket.onclose(), SILENT_MS); };
    socket.binaryType = "arraybuffer"; listen();
    socket.onopen = () => { this.open = true; this.changed(); };
    socket.onmessage = ({ data }) => {
      listen();
      if (typeof data === "string") return;      // hello
      this.bytes += data.byteLength;
      const frame = decodeFrame(new Uint8Array(data));
      if (frame) this.hear(frame, performance.now() / 1000);
    };
    socket.onclose = () => { this.leave(); this.timer = setTimeout(() => { this.timer = 0; this.start(); }, AGAIN_MS); this.changed(); };
  }
  leave() {
    const { socket } = this;
    clearTimeout(this.silent); this.socket = null; this.open = false;
    if (!socket) return;
    socket.onopen = socket.onmessage = socket.onclose = null;
    socket.close();
  }
  stop() { clearTimeout(this.timer); this.timer = 0; this.leave(); }
}
