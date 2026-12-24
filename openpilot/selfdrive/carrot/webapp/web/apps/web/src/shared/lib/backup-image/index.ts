export const maxBackupSize = 1024 * 1024;

async function drawQr(text: string, mode: 'Alphanumeric' | 'Byte' = 'Alphanumeric') {
  const { default: qrcode } = await import('qrcode-generator');
  const qr = qrcode(0, 'L');
  qr.addData(text, mode);
  qr.make();
  const count = qr.getModuleCount();
  const scale = 6;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = (count + 8) * scale;
  const ctx = canvas.getContext('2d');
  if (!ctx) throw new Error('backupImage');
  // Opaque black modules on a white quiet zone are part of the encoded image.
  const pixels = ctx.createImageData(canvas.width,canvas.height);
  pixels.data.fill(255);
  ctx.putImageData(pixels,0,0);
  for (let y=0; y<count; y++) {
    for (let x=0; x<count; x++) {
      if (qr.isDark(y,x)) ctx.fillRect((4+x)*scale,(4+y)*scale,scale,scale);
    }
  }
  return canvas;
}

export async function renderQr(text: string) {
  return (await drawQr(text)).toDataURL('image/png');
}

export async function renderQrBlob(text: string, mode?: 'Alphanumeric' | 'Byte') {
  const canvas = await drawQr(text, mode);
  return new Promise<Blob>((resolve, reject) =>
    canvas.toBlob(blob => blob ? resolve(blob) : reject(new Error('backupImage')), 'image/png'));
}

type Pixels = { data: Uint8ClampedArray; width: number; height: number };

/** Read the code in a picture. `at` gives its pixels with the longer side at most this long. */
export async function decodeQr(at: (side: number) => Pixels) {
  const [{ default: jsQR }, { flatten }] = await Promise.all([import('jsqr'), import('./photo.ts')]);
  const read = ({ data, width, height }: Pixels) => jsQR(data, width, height, { inversionAttempts: 'dontInvert' })?.data;
  // A saved QR picture reads at once. Photos need their perspective and lighting corrected first.
  let text = read(at(1000));
  let size = 0;
  for (const side of [1600, 2400, 1000]) {
    if (text) break;
    const photo = at(side);
    if (photo.width === size) continue;
    size = photo.width;
    for (const flat of flatten(photo)) {
      // Let the progress indicator move between attempts.
      await new Promise(resolve => setTimeout(resolve));
      text = read(flat);
      if (text) break;
    }
  }
  if (!text) {
    const { data, width, height } = at(1600);
    text = jsQR(data, width, height)?.data;
  }
  if (!text) throw new Error('backupImage');
  return text;
}

export async function readQr(file: File) {
  if ((file.type && !file.type.startsWith('image/')) || file.size > 40 * 1024 * 1024) throw new Error('backupImage');
  const bitmap = await createImageBitmap(file);
  const canvas = document.createElement('canvas');
  try {
    const ctx = canvas.getContext('2d', { willReadFrequently: true });
    if (!ctx) throw new Error('backupImage');
    return await decodeQr(side => {
      const scale = Math.min(1, side / Math.max(bitmap.width, bitmap.height));
      canvas.width = Math.max(1, Math.round(bitmap.width * scale));
      canvas.height = Math.max(1, Math.round(bitmap.height * scale));
      ctx.imageSmoothingQuality = 'high';
      ctx.drawImage(bitmap, 0, 0, canvas.width, canvas.height);
      return ctx.getImageData(0, 0, canvas.width, canvas.height);
    });
  } finally {
    bitmap.close();
  }
}
