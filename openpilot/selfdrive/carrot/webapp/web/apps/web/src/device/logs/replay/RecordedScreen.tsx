import { createSignal, onSettled } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { createOnroadCanvas } from '../../drive/screen';
import { followPicture, OnroadTrack, type OnroadRecord, type OnroadScreen } from '../../onroad';

/** The device's screen as it was during this recording, over the recorded video. */
export function RecordedScreen(props: { record: OnroadRecord; video: HTMLVideoElement; locale: Locale; label: string }) {
  const { record, video } = props;
  const [drawn, setDrawn] = createSignal(false);
  const track = new OnroadTrack(record);
  const canvas = createOnroadCanvas(() => props.locale);
  canvas.host.classList.add('log-player__screen');
  canvas.host.setAttribute('role', 'img');

  onSettled(() => {
    canvas.host.setAttribute('aria-label', props.label);
    const picture = followPicture(video);
    let last: { ms: number; screen: OnroadScreen } | undefined;
    let loop = 0;
    // Seeking, speed, pausing and a new canvas all end up here as another picture or another screen.
    function turn() {
      loop = requestAnimationFrame(turn);
      const seconds = picture.seconds();
      if (seconds === undefined) return;
      const ms = seconds * 1000;
      canvas.use(screen => {
        if (last?.screen === screen && last.ms === ms) return;
        last = { ms, screen };
        const shown = track.show(screen, ms, { wide: false, video: true });
        if (shown) screen.draw(video);
        setDrawn(shown);
      });
    }
    canvas.run(true);
    turn();
    return () => cancelAnimationFrame(loop);
  });
  // Until the first picture is drawn the plain video stays visible.
  return <div class="log-player__drawn" data-drawn={drawn() && canvas.state() === 'ready' ? 'true' : undefined}
    ref={element => element.appendChild(canvas.host)} />;
}
