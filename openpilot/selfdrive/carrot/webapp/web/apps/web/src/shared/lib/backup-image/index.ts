export const maxBackupSize = 1024 * 1024;

async function drawQr(text: string) {
  const { default: qrcode } = await import('qrcode-generator');
  const qr = qrcode(0, 'L');
  qr.addData(text, 'Alphanumeric');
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

export async function renderQrBlob(text: string) {
  const canvas = await drawQr(text);
  return new Promise<Blob>((resolve, reject) =>
    canvas.toBlob(blob => blob ? resolve(blob) : reject(new Error('backupImage')), 'image/png'));
}

export async function readQr(file: File) {
  if (!/^image\/(jpeg|png|webp)$/.test(file.type) || file.size > 12*1024*1024) throw new Error('backupImage');
  const { default: jsQR } = await import('jsqr');
  const bitmap = await createImageBitmap(file);
  const canvas = document.createElement('canvas');
  try {
    const scale = Math.min(1, 1600 / Math.max(bitmap.width,bitmap.height));
    canvas.width = Math.max(1,Math.round(bitmap.width*scale));
    canvas.height = Math.max(1,Math.round(bitmap.height*scale));
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('backupImage');
    ctx.drawImage(bitmap,0,0,canvas.width,canvas.height);
    const { data,width,height } = ctx.getImageData(0,0,canvas.width,canvas.height);
    const code = jsQR(data,width,height);
    if (!code?.data) throw new Error('backupImage');
    return code.data;
  } finally {
    bitmap.close();
  }
}
