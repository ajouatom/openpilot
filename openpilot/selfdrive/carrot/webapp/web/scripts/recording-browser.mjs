import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { zstdCompressSync } from 'node:zlib';
import { checkAccessibility } from './accessibility.mjs';

// Three cereal.log.Event qRoadEncodeIdx messages, frame 111..113, one second apart.
const raw = Buffer.from('AAAAAAoAAAAAAAAAAgABAADIF6gEAAAAWAAAAAAAAAAAAAAABgAAAG8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADnIaIEAAAAAEGEpAQAAAAAAAAAAAAAAAAAAAAKAAAAAAAAAAIAAQAAkrLjBAAAAFgAAAAAAAAAAAAAAAYAAABwAAAAAAAAAAAAAAAAAAAAAQAAAAAAAAAAsbzdBAAAAAALH+AEAAAAAAAAAAAAAAAAAAAACgAAAAAAAAACAAEAAFxNHwUAAABYAAAAAAAAAAAAAAAGAAAAcQAAAAAAAAAAAAAAAAAAAAIAAAAAAAAAAHtXGQUAAAAA1bkbBQAAAAAAAAAAAAAA', 'base64');
const bzip2 = Buffer.from('QlpoOTFBWSZTWcHjnq4AAAB3/3+YBKigACACAMQAAOAIBAAQABRAMCQAQAICSIAgAHQjVNGQAA00AZMnqDJTRiAANAAAZAFtK1qrLLnNCnISA8FyFRBDUKBIShIMqFKwgP4h138ol6MWJCKoogIcv6SavGoAY1DXOT6cJSPEz/F3JFOFCQweOerg', 'base64');
let samples;
function videos() {
  if (samples) return samples;
  const ffmpeg = process.env.CARROT_TEST_FFMPEG || 'ffmpeg';
  const make = args => execFileSync(ffmpeg, ['-loglevel', 'error', '-nostdin', '-f', 'lavfi', '-i',
    'testsrc2=s=320x180:r=20:d=4', '-an', '-c:v', 'libx264', '-threads', '1', '-g', '20', '-bf', '0', ...args, 'pipe:1']);
  samples = { mp4: make(['-movflags', 'frag_keyframe+empty_moov', '-f', 'mp4']), mpegts: make(['-f', 'mpegts']) };
  return samples;
}

export function playbackFixture(page, segment) {
  let video, log, format, logFormat, alternate;
  let reads = 0;
  let pause;
  const respond = (route, path) => {
    const prefix = 'segments/' + segment + '/sources';
    const files = [{ format, name: 'qcamera.' + (format === 'mp4' ? 'mp4' : 'ts'), size: video.length, kind: 'video' }];
    if (log) files.push({ format: logFormat, kind: 'rlog', size: log.length, name: 'rlog' });
    if (alternate) files.push({ format: 'raw', kind: 'qlog', size: raw.length, name: 'qlog' });
    if (path === prefix) return route.fulfill({ json: { segment, index: 0, files } });
    if (path === prefix + '/video') {
      const range = route.request().headers().range;
      const start = Number(range?.match(/^bytes=(\d+)-/)?.[1] || 0);
      return route.fulfill({ status: range ? 206 : 200, body: video.subarray(start),
        headers: { 'accept-ranges': 'bytes', 'content-length': String(video.length - start),
          ...(range && { 'content-range': 'bytes ' + start + '-' + (video.length - 1) + '/' + video.length }) },
        contentType: format === 'mp4' ? 'video/mp4' : 'video/mp2t' });
    }
    reads++;
    if (pause) {
      pause(route);
      return;
    }
    const body = path === prefix + '/qlog' ? raw : log;
    return route.fulfill({ body, contentType: 'application/octet-stream', headers: { 'content-length': String(body.length) } });
  };

  async function test(tile) {
    const small = page.viewportSize().width === 320;
    const player = page.locator('dialog.device-logs__player');
    const media = player.locator('video');
    const button = tile.locator('button.logs-segment-tile__main');
    const bad = Buffer.from('broken');
    for (const [type, encoding, bytes, fallback] of small
      ? [['mp4', 'zstd', zstdCompressSync(raw)], ['mp4', 'raw', bad, true], ['mp4', 'raw', bad]]
      : [['mpegts', 'bzip2', bzip2], ['mp4']]) {
      format = type;
      video = videos()[format];
      logFormat = encoding;
      log = bytes;
      alternate = fallback;
      reads = 0;
      await button.click();
      await media.evaluate(el => { el.muted = true; });
      await page.waitForFunction(() => document.querySelector('dialog video')?.readyState >= 2);
      const src = await media.evaluate(el => { el.pause(); el.currentTime = 1.4; return el.src; });
      assert.equal(src.startsWith('blob:'), type === 'mpegts');
      await page.waitForFunction(() => {
        const video = document.querySelector('dialog video');
        return !video.seeking && Math.abs(video.currentTime - 1.4) < 0.1;
      });
      assert.equal(reads, 0, 'video-only playback should not request logs');
      if (log) {
        await player.locator('summary').click();
        if (bytes === bad && !fallback) {
          await player.getByText('구간 기록을 읽을 수 없습니다.').waitFor();
          assert.ok(await media.evaluate(el => !el.error && el.readyState >= 2));
        } else {
          await player.getByText(/(?:프레임|Frame) 112/).waitFor();
          assert.equal(reads, fallback ? 2 : 1);
          await media.evaluate(el => { el.currentTime = 0.2; });
          await player.getByText(/(?:프레임|Frame) 111/).waitFor();
          if (!fallback) {
            await checkAccessibility(page);
            if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
              path: process.env.CARROT_SCREENSHOTS + '/player-' + type + '.png' });
          }
        }
      } else assert.equal(await player.locator('details').count(), 0);
      const element = await media.elementHandle();
      await page.keyboard.press('Escape');
      await player.waitFor({ state: 'detached' });
      assert.ok(await element.evaluate(el => el.paused && !el.hasAttribute('src')));
      await element.dispose();
      assert.ok(await button.evaluate(el => el === document.activeElement));
    }

    if (small) {
      // Close while the decoder is still waiting for the first network chunk.
      log = raw;
      logFormat = 'raw';
      const held = new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error('Timeline request did not start')), 8000);
        pause = route => { clearTimeout(timer); resolve(route); };
      });
      await button.click();
      const started = page.waitForEvent('worker', { predicate: worker => worker.url().includes('log.worker') });
      await player.locator('summary').click();
      const [worker, route] = await Promise.all([started, held]);
      const closed = worker.waitForEvent('close', { timeout: 5000 });
      await page.keyboard.press('Escape');
      await closed;
      await route.abort().catch(() => {});
      assert.equal(await player.count(), 0);
    }
  }
  return { test, respond };
}
