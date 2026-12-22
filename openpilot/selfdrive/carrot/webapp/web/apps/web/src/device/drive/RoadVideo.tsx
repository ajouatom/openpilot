import { Show, createEffect } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, IconButton, IconCamera, IconClose } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import { roadCopy } from './road-copy';
import type { Road } from './road';

export function RoadVideo(props: { road: Road; name: string; locale: Locale; diagnostics: () => JSX.Element }) {
  const { road } = props;
  const t = () => roadCopy[props.locale];
  const live = () => road.status() === 'live';
  const busy = () => road.status() === 'busy';
  const idle = () => road.status() === 'idle';
  const action = () => road.active() ? t().cancel : busy() ? t().takeover : idle() ? t().start : t().retry;
  createEffect(() => t().live, label => road.video.setAttribute('aria-label', label));

  return (
    <>
      <div class="drive-road__media" ref={element => element.appendChild(road.video)} />
      <Show when={!live()} fallback={
        <div class="drive-road__controls">
          <IconButton label={t().stop} class="drive-road__stop" onClick={road.stop}>
            <IconClose class="cw-icon" />
          </IconButton>
          {props.diagnostics()}
        </div>
      }>
        <DriveBlank variant="stage" name={props.name} state={t()[road.status()]}
          tone={road.active() ? 'connecting' : idle() ? 'idle' : 'unavailable'}
          action={
            <Show when={road.status() !== 'unsupported'}>
              <Button size="sm" variant={road.active() ? 'secondary' : 'primary'}
                class={busy() ? 'drive-road__takeover' : idle() ? 'drive-road__start' : ''}
                onClick={() => road.active() ? road.stop() : road.start(busy())}>
                <Show when={idle()}><IconCamera class="cw-icon cw-icon--sm" /></Show>
                {action()}
              </Button>
            </Show>
          }>
          {props.diagnostics()}
        </DriveBlank>
      </Show>
    </>
  );
}
