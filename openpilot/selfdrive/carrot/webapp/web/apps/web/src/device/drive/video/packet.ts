/** One camera moment: its picture, its values, or both. The number rises by one every 50 ms. */
export type Scene = {
  frame: number;
  /** The picture needs no earlier one. */
  key: boolean;
  /** Taken by the wide camera. */
  wide: boolean;
  values?: Uint8Array<ArrayBuffer>;
  picture?: Uint8Array<ArrayBuffer>;
};
export type Format = { mime: string; init: Uint8Array<ArrayBuffer> };

const text = new TextDecoder();

/** A binary message of the video socket. See vision/README.md. Nothing when it is damaged. */
export function readPacket(buffer: ArrayBuffer): Format | Scene | undefined {
  const bytes = new Uint8Array(buffer);
  const view = new DataView(buffer);
  if (bytes[0] === 1) {
    const start = 2 + bytes[1];
    return bytes.length > start ? { mime: text.decode(bytes.subarray(2, start)), init: bytes.subarray(start) } : undefined;
  }
  if (bytes.length < 6 || (bytes[0] !== 2 && bytes[0] !== 3)) return;
  const scene = { frame: view.getUint32(1, true), key: (bytes[5] & 1) !== 0, wide: (bytes[5] & 2) !== 0 };
  if (bytes[0] === 3) return { ...scene, values: bytes.subarray(6) };
  if (bytes.length < 10) return;
  const end = 10 + view.getUint32(6, true);
  if (bytes.length <= end) return;
  return { ...scene, values: end > 10 ? bytes.subarray(10, end) : undefined, picture: bytes.subarray(end) };
}
