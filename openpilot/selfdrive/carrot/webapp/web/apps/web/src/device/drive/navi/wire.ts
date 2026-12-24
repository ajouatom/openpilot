// One CNWB envelope per binary WebSocket message (server/features/carrot_navi).
const decoder = new TextDecoder('utf-8', { fatal: true });
const images = new Set([
  'tbt_current_compact', 'tbt_current_full', 'tbt_next', 'traffic_signal', 'lane_top', 'lane_bottom',
  'safety_primary', 'safety_secondary', 'safety_section', 'crossroad_minimized', 'crossroad_expanded',
  'center_tbt_icon', 'center_tbt_text', 'center_tbt_fee',
]);

function validPng(data: DataView) {
  if (data.byteLength < 33 || data.byteLength > 1024 * 1024 ||
      data.getUint32(0) !== 0x89504e47 || data.getUint32(4) !== 0x0d0a1a0a ||
      data.getUint32(8) !== 13 || data.getUint32(12) !== 0x49484452) return false;
  // Bound decoded pixels using the PNG's own IHDR, independent of the envelope.
  const pixels = data.getUint32(16) * data.getUint32(20);
  return pixels > 0 && pixels <= 4_194_304;
}

// The muxer emits ftyp + moov for initialization and moof + mdat per frame.
function boxPair(data: DataView, first: string, second: string) {
  if (data.byteLength < 16) return false;
  const offset = data.getUint32(0);
  if (offset < 8 || offset > data.byteLength - 8 || data.getUint32(offset) !== data.byteLength - offset) return false;
  const type = (at: number) => String.fromCharCode(...new Uint8Array(data.buffer, data.byteOffset + at + 4, 4));
  return type(0) === first && type(offset) === second;
}

export function decodeMedia(buffer: ArrayBuffer) {
  if (buffer.byteLength < 9) return;
  const view = new DataView(buffer);
  if (view.getUint32(0) !== 0x434e5742 || view.getUint8(4) !== 1) return;
  const size = view.getUint32(5);
  const offset = 9 + size;
  if (!size || size > 16_384 || offset > buffer.byteLength || buffer.byteLength - offset > 8 * 1024 * 1024) return;

  let header: Record<string, unknown>;
  try {
    header = JSON.parse(decoder.decode(new Uint8Array(buffer, 9, size)));
  } catch {
    return;
  }
  if (header?.version !== 1) return;
  const { type, sessionId, name, kind, sequence, messageType, present, mime, flags } = header;
  if (typeof sessionId !== 'string' || typeof name !== 'string' || typeof present !== 'boolean' ||
      typeof sequence !== 'number' || !Number.isSafeInteger(sequence) || sequence < 0) return;

  const image = kind === 'image' && type === 'carrotNaviMedia' && images.has(name);
  const map = kind === 'fmp4' && type === 'carrotNaviFmp4' && name === 'map_main';
  if (!image && !map) return;
  const data = new DataView(buffer, offset);
  if (!present || messageType === 4) {
    if (!data.byteLength) return { sessionId, name, sequence, kind: 'clear' as const };
    return;
  }
  const payload = new Uint8Array(buffer, offset);
  if (image) {
    if (messageType === 1 && header.formatOrReason === 1 && validPng(data)) {
      return { sessionId, name, sequence, kind: 'image' as const, payload };
    }
  } else if (messageType === 2 && typeof mime === 'string' && /^video\/mp4; codecs="avc1\.[0-9a-f]{6}"$/i.test(mime)
      && boxPair(data, 'ftyp', 'moov')) {
    return { sessionId, name, sequence, kind: 'init' as const, mime, payload };
  } else if (messageType === 3 && (flags === 0 || flags === 1) && boxPair(data, 'moof', 'mdat')) {
    return { sessionId, name, sequence, kind: 'segment' as const, keyframe: flags === 1, payload };
  }
}
