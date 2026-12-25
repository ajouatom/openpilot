// A moving test picture, encoded like the vehicle's road camera. The small ffmpeg
// of the openpilot environment has no test source and writes MP4 only.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';

const start = Buffer.from([0, 0, 0, 1]);

function paint(width, height, pictures) {
  const size = width * height;
  const raw = Buffer.alloc(pictures * size * 3 / 2, 128);
  for (let frame = 0, at = 0; frame < pictures; frame++, at += size / 2) {
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) raw[at++] = (x + 6 * frame ^ y + 3 * frame) & 255;
    }
  }
  return raw;
}

function* boxes(bytes) {
  for (let at = 0; at < bytes.length;) {
    const size = bytes.readUInt32BE(at);
    yield [bytes.toString('latin1', at + 4, at + 8), bytes.subarray(at + 8, at + size)];
    at += size;
  }
}

function units(bytes, width, count = Infinity) {
  const found = [];
  let at = 0;
  while (at < bytes.length && found.length < count) {
    const size = bytes.readUIntBE(at, width);
    found.push(start, bytes.subarray(at += width, at += size));
  }
  return [found, at];
}

/** Decoder configuration (complete pictures only) and data of each picture, in Annex B. */
export function encodeRoad(width, height, seconds) {
  const count = seconds * 20;
  const file = execFileSync('ffmpeg', ['-v', 'error', '-f', 'rawvideo', '-pix_fmt', 'yuv420p', '-video_size', width + 'x' + height,
    '-framerate', '20', '-i', 'pipe:0', '-c:v', 'libx264', '-preset', 'veryfast', '-threads', '2', '-b:v', '1200k', '-maxrate', '1500k',
    '-bufsize', '600k', '-bf', '0', '-g', '15', '-keyint_min', '15', '-sc_threshold', '0', '-x264-params', 'slice-max-size=1200',
    '-f', 'mp4', '-movflags', 'frag_every_frame+empty_moov+default_base_moof', 'pipe:1'],
  { input: paint(width, height, count), maxBuffer: 64 * 1024 * 1024 });
  const record = file.subarray(file.indexOf('avcC') + 4);
  const [sps, end] = units(record.subarray(6), 2, 2 * (record[5] & 31));
  const [pps] = units(record.subarray(7 + end), 2, 2 * record[6 + end]);
  const config = Buffer.concat([...sps, ...pps]);
  const pictures = [...boxes(file)].filter(([name]) => name === 'mdat').map(([, data], i) => ({
    config: i % 15 ? Buffer.alloc(0) : config, data: Buffer.concat(units(data, 4)[0]),
  }));
  assert.equal(pictures.length, count);
  return pictures;
}
