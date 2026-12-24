import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import test from 'node:test';
import { decodeQr } from '../apps/web/src/shared/lib/backup-image/index.ts';

const qrcode = createRequire(new URL('../apps/web/package.json', import.meta.url))('qrcode-generator');

// A device backup is about 1,350 characters as shipped and under 2,000 with every setting changed.
function code(length) {
  const alphabet = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:';
  let seed = 7, text = 'CQR4:';
  while (text.length < length) {
    seed = (seed * 1103515245 + 12345) & 0x7fffffff;
    text += alphabet[(seed >> 8) % alphabet.length];
  }
  const qr = qrcode(0, 'L');
  qr.addData(text, 'Alphanumeric');
  qr.make();
  return { text, size: qr.getModuleCount(), dark: (row, column) => qr.isDark(row, column) };
}

const multiply = (a, b) => a.map(row => b[0].map((_, j) => row.reduce((sum, value, k) => sum + value * b[k][j], 0)));
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

/** A phone photo of a code on a screen: tilt in degrees, blur in pixels, shade across the frame, sensor noise. */
function photograph({ size, dark }, { width = 1600, height = 1200, fill = 0.8, roll = 8, tilt = 0, pan = 0, blur = 1.2, shade = 0.35, noise = 8 }) {
  const turn = angle => [Math.cos(angle * Math.PI / 180), Math.sin(angle * Math.PI / 180)];
  const [cr, sr] = turn(roll), [ct, st] = turn(tilt), [cp, sp] = turn(pan);
  const r = multiply([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]], multiply([[1, 0, 0], [0, ct, -st], [0, st, ct]], [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]));
  const focal = 1.1 * width, distance = focal / (fill * height);
  const [a, b, c] = multiply([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]], [[r[0][0], r[0][1], 0], [r[1][0], r[1][1], 0], [r[2][0], r[2][1], distance]]);
  // The adjugate is the inverse up to scale, which the division below removes.
  const rows = [cross(b, c), cross(c, a), cross(a, b)];
  const inverse = [0, 1, 2].map(i => rows.map(row => row[i]));
  const across = size + 8; // With the quiet zone.
  let gray = new Float32Array(width * height);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      let light = 0;
      for (const dy of [0.25, 0.75]) {
        for (const dx of [0.25, 0.75]) {
          const [u, v, w] = inverse.map(row => row[0] * (x + dx) + row[1] * (y + dy) + row[2]);
          const column = Math.floor((u / w + 0.5) * across - 4), line = Math.floor((v / w + 0.5) * across - 4);
          if (Math.min(column, line) < -4 || Math.max(column, line) >= size + 4) light += 95;
          else light += Math.min(column, line) >= 0 && Math.max(column, line) < size && dark(line, column) ? 30 : 225;
        }
      }
      gray[y * width + x] = light / 4 * (1 - shade * (0.7 * x / width + 0.3 * y / height));
    }
  }
  const radius = Math.ceil(blur * 3);
  const kernel = Array.from({ length: radius * 2 + 1 }, (_, i) => Math.exp(-((i - radius) ** 2) / 2 / (blur || 1) ** 2));
  const total = kernel.reduce((sum, value) => sum + value, 0);
  for (const [stepX, stepY] of blur ? [[1, 0], [0, 1]] : []) {
    const next = new Float32Array(gray.length);
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        let sum = 0;
        for (let i = -radius; i <= radius; i++) {
          const px = Math.min(width - 1, Math.max(0, x + i * stepX)), py = Math.min(height - 1, Math.max(0, y + i * stepY));
          sum += gray[py * width + px] * kernel[i + radius];
        }
        next[y * width + x] = sum / total;
      }
    }
    gray = next;
  }
  const data = new Uint8ClampedArray(gray.length * 4).fill(255);
  let seed = 1;
  const random = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 2 ** 32;
  gray.forEach((level, i) => data.fill(level + (random() + random() + random() - 1.5) * noise * 1.6, i * 4, i * 4 + 3));
  return { data, width, height };
}

/** The same area averaging a browser canvas applies when the photo is larger than asked for. */
function scaled(photo) {
  return side => {
    const ratio = Math.max(1, Math.max(photo.width, photo.height) / side);
    if (ratio === 1) return photo;
    const width = Math.round(photo.width / ratio), height = Math.round(photo.height / ratio);
    const data = new Uint8ClampedArray(width * height * 4).fill(255);
    for (let y = 0; y < height; y++) {
      for (let x = 0; x < width; x++) {
        let sum = 0, count = 0;
        for (let py = Math.floor(y * ratio); py < Math.min(photo.height, Math.ceil((y + 1) * ratio)); py++) {
          for (let px = Math.floor(x * ratio); px < Math.min(photo.width, Math.ceil((x + 1) * ratio)); px++) {
            sum += photo.data[(py * photo.width + px) * 4];
            count++;
          }
        }
        data.fill(sum / count, (y * width + x) * 4, (y * width + x) * 4 + 3);
      }
    }
    return { data, width, height };
  };
}

const flat = { roll: 0, blur: 0, shade: 0, noise: 0 };
const photos = {
  'a saved picture': flat,
  'a hand-held photo': { tilt: 15, pan: 10 },
  'a steep angle': { tilt: 30, pan: 18 },
  'a phone held sideways': { roll: 95, tilt: -20, pan: -20 },
  'an upside-down photo': { roll: 182 },
  'a shadow over half the code': { tilt: 10, shade: 0.7 },
  'a small code in the frame': { fill: 0.5, tilt: 20 },
  'a dark, noisy room': { tilt: 10, noise: 25 },
};

for (const [length, blur] of [[1350, 2.2], [2600, 1.6]]) {
  const backup = code(length);
  for (const [name, view] of Object.entries({ ...photos, 'a blurred photo': { tilt: 15, blur } })) {
    test(`${length} characters: reads ${name}`, async () => {
      assert.equal(await decodeQr(scaled(photograph(backup, view))), backup.text);
    });
  }
}

test('reads a small code and a full-resolution phone photo', async () => {
  const small = code(80), large = code(1350);
  assert.equal(await decodeQr(scaled(photograph(small, { tilt: 20 }))), small.text);
  assert.equal(await decodeQr(scaled(photograph(large, { width: 3200, height: 2400, blur: 3, tilt: 20 }))), large.text);
});

test('a picture without a code is refused', async () => {
  const blank = photograph({ size: 101, dark: () => false }, { tilt: 10 });
  await assert.rejects(decodeQr(scaled(blank)));
});
