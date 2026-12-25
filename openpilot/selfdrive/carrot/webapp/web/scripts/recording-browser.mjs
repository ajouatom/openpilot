import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { zstdCompressSync } from 'node:zlib';
import { replayBzip2 } from './replay-fixture.mjs';
import { checkAccessibility } from './accessibility.mjs';

// Three cereal.log.Event qRoadEncodeIdx messages, frame 111..113, one second apart.
const raw = Buffer.from('AAAAAAoAAAAAAAAAAgABAADIF6gEAAAAWAAAAAAAAAAAAAAABgAAAG8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADnIaIEAAAAAEGEpAQAAAAAAAAAAAAAAAAAAAAKAAAAAAAAAAIAAQAAkrLjBAAAAFgAAAAAAAAAAAAAAAYAAABwAAAAAAAAAAAAAAAAAAAAAQAAAAAAAAAAsbzdBAAAAAALH+AEAAAAAAAAAAAAAAAAAAAACgAAAAAAAAACAAEAAFxNHwUAAABYAAAAAAAAAAAAAAAGAAAAcQAAAAAAAAAAAAAAAAAAAAIAAAAAAAAAAHtXGQUAAAAA1bkbBQAAAAAAAAAAAAAA', 'base64');
let samples;
export function videos() {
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
    if (!path.startsWith(prefix)) return route.fulfill({ status: 404 });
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
    const menu = player.locator('.log-player__menu button.cw-action-menu__trigger');
    const toggle = async index => {
      await menu.click();
      await page.getByRole('menuitemcheckbox').nth(index).click();
    };
    const tabs = player.locator('.replay-side__tabs button');
    const at = seconds => page.waitForFunction(time => {
      const video = document.querySelector('dialog video');
      return !video.seeking && Math.abs(video.currentTime - time) < 0.02;
    }, seconds);
    const button = tile.locator('button.logs-segment-tile__main');
    const bad = Buffer.from('broken');
    for (const [type, encoding, bytes, fallback] of small
      ? [['mp4', 'bzip2', replayBzip2], ['mp4', 'zstd', zstdCompressSync(raw)], ['mp4', 'raw', bad, true], ['mp4', 'raw', bad]]
      : [['mpegts', 'bzip2', replayBzip2], ['mp4']]) {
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
        await toggle(0);
        if (bytes === bad && !fallback) {
          await player.getByText('리플레이를 불러오지 못했습니다.').waitFor();
          assert.ok(await media.evaluate(el => !el.error && el.readyState >= 2));
        } else {
          await tabs.nth(3).click();
          await player.locator('.replay-analysis dl').waitFor();
          assert.equal(reads, fallback ? 2 : 1);
          if (bytes === replayBzip2) {
            await toggle(1);
            // The drawn screen follows every way to move in the video.
            const drawn = player.locator('.log-player__drawn[data-drawn] canvas');
            await drawn.waitFor();
            const picture = () => drawn.screenshot();
            const moved = async before => {
              for (let i = 0; i < 40 && (await picture()).equals(before); i++) await page.waitForTimeout(50);
              assert.ok(!(await picture()).equals(before), 'the drawn screen did not follow the video');
            };
            let before = await picture();
            await media.evaluate(el => { el.currentTime = 0.2; });
            await at(0.2);
            await moved(before);
            before = await picture();
            await tabs.nth(0).click();
            await player.locator('.replay-event__jump').click();
            await at(1);
            await tabs.nth(1).click();
            const graph = player.locator('.replay-graph__track input').first();
            await graph.press('ArrowRight');
            await at(2);
            await moved(before);
            await graph.press('Home');
            await at(0);
            await tabs.nth(2).click();
            await player.locator('.replay-forward__nearest').click();
            await at(2);
            await player.getByText('8.0 m', { exact: true }).waitFor();
            assert.ok(await player.evaluate(el => [el, ...el.querySelectorAll('.replay-side, .replay-side__body, .cw-media-controls')]
              .every(node => node.scrollWidth <= node.clientWidth + 1)), 'player horizontal overflow');
            assert.equal(reads, 1);
          }
          if (!fallback) {
            await checkAccessibility(page);
            if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
              path: process.env.CARROT_SCREENSHOTS + '/player-' + page.viewportSize().width + '-' + type + '-' + encoding + '.png' });
          }
          if (bytes === replayBzip2) {
            const expand = player.locator('.cw-media-controls button').last();
            await expand.click();
            await page.locator('.log-player--expanded').waitFor();
            // Wait for the video resize observer, which runs after the class change.
            await page.waitForFunction(() => {
              const el = document.querySelector('.log-player--expanded');
              const box = el.querySelector('.log-player__viewport').getBoundingClientRect();
              const drawn = el.querySelector('.log-player__drawn canvas').getBoundingClientRect();
              // As large as fits, in the shape of the device's screen.
              return Math.abs(drawn.width - Math.min(box.width, box.height * 2)) <= 2
                && drawn.top >= box.top - 1 && drawn.bottom <= box.bottom + 1;
            });
            assert.ok(await player.evaluate(el =>
              el.getBoundingClientRect().right <= document.documentElement.clientWidth + 1),
            'fullscreen controls must fit the visible width');
            await expand.click();
            await toggle(0);
            await toggle(1);
            assert.equal(await player.locator('.replay-side, .log-player__drawn').count(), 0);
            await toggle(0);
            await tabs.first().waitFor();
            assert.equal(reads, 1, 'reopening analysis should reuse the decoded recording');
            assert.equal(await media.evaluate(el => el.src), src);
            await at(2);
          }
        }
      } else {
        await menu.click();
        assert.equal(await page.locator('[role=menuitem], [role=menuitemcheckbox]').count(), 1, 'only continuous playback works without a log');
        await page.keyboard.press('Escape');
      }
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
      await toggle(0);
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
