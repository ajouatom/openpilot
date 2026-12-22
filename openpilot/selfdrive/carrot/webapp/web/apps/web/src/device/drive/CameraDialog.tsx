import { For, Show, createEffect, createMemo, createSignal } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, Dialog, IconButton, IconDownload, IconReset, IconSend, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { preferenceLabels } from '../preferences/labels';
import { createCameraDiagnostics } from './camera';
import { cameraLabels } from './camera-labels';
import type { Road } from './road';
import './camera.css';

export function CameraDialog(props: {
  locale: Locale; road: Road; features?: Capabilities; close: () => void;
}) {
  const t = () => cameraLabels[props.locale];
  const common = () => preferenceLabels[props.locale];
  const camera = createCameraDiagnostics(props.road, props.features);
  const { status, video, pending, delivery } = camera;
  const [downloadError, setDownloadError] = createSignal(false);
  const format = createMemo(() => new Intl.NumberFormat(props.locale).format);
  const seconds = (elapsed: number) => t().seconds.replace('{n}', format()(elapsed));
  const signaling = (reachable: boolean) => reachable ? t().reachable : t().unreachable;
  const preview = createMemo(() => JSON.stringify(camera.report()?.report, null, 2));
  let reportSection: HTMLElement | undefined;
  let receipt: HTMLParagraphElement | undefined;
  createEffect(preview, text => {
    if (text) reportSection?.scrollIntoView({ block: 'nearest' });
  });
  createEffect(delivery, result => {
    if (result) receipt?.scrollIntoView({ block: 'nearest' });
  });

  function download() {
    const text = preview();
    if (!text) return;
    setDownloadError(false);
    const file = document.createElement('a');
    try {
      file.href = URL.createObjectURL(new Blob([text], { type: 'application/json' }));
      file.download = 'carrot-vision.json';
      document.body.append(file);
      file.click();
    } catch {
      setDownloadError(true);
    } finally {
      file.remove();
      if (file.href) window.setTimeout(URL.revokeObjectURL, 1000, file.href);
    }
  }

  return (
    <Dialog open focusableBody class="drive-camera" title={t().title} closeLabel={common().close} onClose={props.close}
      headerActions={<IconButton label={t().refresh} size="sm" disabled={!!pending()} onClick={camera.refresh}>
        <IconReset class="cw-icon cw-icon--sm" />
      </IconButton>}>
      <Show when={status()} fallback={
        <Show when={camera.failure()} fallback={<p role="status"><Spinner size="sm" /> {common().loading}</p>}>
          {reason => <div class="app-prefs-group__actions">
            <p role="alert">{t()[reason()]}</p>
            <Button size="sm" onClick={camera.refresh}>{common().retry}</Button>
          </div>}
        </Show>
      }>{current => (
        <>
          <div class="app-prefs-group">
            <dl class="drive-camera__readings" data-camera-phase={current().phase}
              data-camera-signal={current().camera} data-camera-signaling={String(current().signaling)}>
              <dt>{t().phase}</dt>
              <dd><span role="status">{t()[current().phase]}</span> ({seconds(current().elapsed_s)})</dd>
              <dt>{t().camera}</dt><dd>{t()[current().camera]}</dd>
              <dt>{t().signaling}</dt><dd>{signaling(current().signaling)}</dd>
            </dl>
            <Show when={camera.canControl}>
              <div class="app-prefs-group__actions">
                <Button variant="primary" size="sm" disabled={!!pending()} onClick={camera.control}>
                  <Show when={pending() === 'start' || pending() === 'stop'}><Spinner size="sm" /></Show>
                  {current().phase === 'running' ? t().stop : t().start}
                </Button>
                <p class="cw-supporting-text">{t().duration}</p>
              </div>
            </Show>
          </div>
          <Show when={current().events.length > 0}>
            <details>
              <DisclosureRow label={t().history} count={format()(current().events.length)} />
              <ol class="drive-camera__events">
                <For each={current().events}>{event =>
                  <li>
                    <span>{seconds(event.elapsed_s)}</span>
                    <div>
                      <strong>{t()[event.phase]}</strong>
                      <p>{t().camera} {t()[event.camera]}</p>
                      <p>{t().signaling} {signaling(event.signaling)}</p>
                    </div>
                  </li>
                }</For>
              </ol>
            </details>
          </Show>
        </>
      )}</Show>
      <section class="app-prefs-group">
        <h3 class="cw-section-label">{t().browser}</h3>
        <Show when={video().width && video().height} fallback={<p class="cw-supporting-text">{t().noVideo}</p>}>
          <dl class="drive-camera__readings">
            <dt>{t().resolution}</dt><dd>{video().width} × {video().height}</dd>
            <dt>{t().frames}</dt><dd>{format()(video().frames)}</dd>
            <dt>{t().dropped}</dt><dd>{format()(video().dropped)}</dd>
          </dl>
        </Show>
      </section>
      <Show when={camera.canReport}>
        <div class="app-prefs-group">
          <p class="cw-supporting-text">{t().scope}</p>
          <div class="app-prefs-group__actions">
            <Button size="sm" disabled={!!pending()} onClick={() => { setDownloadError(false); void camera.create(); }}>
              <Show when={pending() === 'create'}><Spinner size="sm" /></Show>
              {t().create}
            </Button>
            <Show when={camera.reportError()}><p role="alert">{t().reportError}</p></Show>
          </div>
        </div>
        <Show when={preview()}>{text =>
          <section class="app-prefs-group" ref={el => { reportSection = el; }}>
            <h3 class="cw-section-label">{t().preview}</h3>
            <pre class="drive-camera__preview" tabindex={0} role="region" aria-label={t().preview}>{text()}</pre>
            <div class="app-prefs-group__actions">
              <Button size="sm" onClick={download}>
                <IconDownload class="cw-icon cw-icon--sm" />{t().download}
              </Button>
              <Show when={camera.canSend}>
                <Button size="sm" disabled={!camera.sendable()} onClick={camera.send}>
                  <IconSend class="cw-icon cw-icon--sm" />{t().send}
                </Button>
              </Show>
            </div>
            <Show when={downloadError()}><p role="alert">{t().downloadError}</p></Show>
            <Show when={delivery()}>{result =>
              <p ref={el => { receipt = el; }} role={result() === 'sent' || result() === 'sending' ? 'status' : 'alert'}>
                {t()[result()]}
              </p>
            }</Show>
          </section>
        }</Show>
      </Show>
    </Dialog>
  );
}
