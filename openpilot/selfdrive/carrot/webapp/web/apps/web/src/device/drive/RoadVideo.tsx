import { Show, createEffect } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, IconButton, IconCamera, IconClose, IconDisplay, IconReset } from '@carrot/ui';
import type { WebPreferences } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import { LiveHud } from './overlay/LiveHud';
import { RoadOverlay } from './overlay/RoadOverlay';
import type { RoadStyle } from './overlay/style';
import { roadCopy, visionName } from './road-copy';
import type { Road } from './road';

export type DisplayMode = WebPreferences['vision_display_mode'];
const nextDisplay = { normal: 'fit', fit: 'crop', crop: 'normal' } as const satisfies Record<DisplayMode, DisplayMode>;

export function RoadVideo(props: {
  road: Road;
  locale: Locale;
  style: RoadStyle;
  hud: boolean;
  display: DisplayMode;
  /** Absent while the choice cannot be saved. */
  onDisplay?: (mode: DisplayMode) => void;
  /** Shown before the first start, when the vehicle sends nothing either. */
  hint?: string;
  diagnostics: () => JSX.Element;
}) {
  const { road } = props;
  const t = () => roadCopy[props.locale];
  const live = () => road.status() === 'live';
  const busy = () => road.status() === 'busy';
  const idle = () => road.status() === 'idle';
  const failed = () => !road.active() && !idle() && !busy();
  // The device says what is missing. The connection stays open and continues by itself.
  const waits = () => {
    const status = road.status();
    return status === 'offroad' || status === 'disabled' || status === 'noCamera' ? status : undefined;
  };
  const hint = () => {
    const reason = waits();
    if (reason) return t()[`${reason}Hint`];
    return idle() ? props.hint : failed() && road.status() !== 'unsupported' ? t().hint : undefined;
  };
  const action = () => road.active() ? t().cancel : busy() ? t().takeover : idle() ? t().start : t().retry;
  createEffect(() => t().live, label => road.video.setAttribute('aria-label', label));

  return (
    <>
      <div class="drive-road__media">
        <div class="drive-road__picture" ref={element => element.appendChild(road.video)} />
        <Show when={live()}>
          <RoadOverlay video={road.video} readings={road.hud()} style={props.style} display={props.display} />
        </Show>
      </div>
      <Show when={live()} fallback={
        <DriveBlank variant="stage" name={visionName} state={t()[road.status()]}
          tone={waits() ? 'idle' : road.active() ? 'connecting' : idle() ? 'idle' : 'unavailable'}
          hint={hint()}
          action={
            <Show when={road.status() !== 'unsupported'}>
              <Button size="sm" variant={road.active() ? 'secondary' : 'primary'}
                class={'drive-empty-state__btn' + (busy() ? ' drive-road__takeover' : idle() ? ' drive-road__start' : '')} aria-label={action()}
                onClick={() => road.active() ? road.stop() : road.start(busy())}>
                <Show when={idle()}><IconCamera class="cw-icon cw-icon--sm" /></Show>
                <Show when={failed()}><IconReset class="cw-icon cw-icon--sm" /></Show>
                <span>{action()}</span>
              </Button>
            </Show>
          }>
          {props.diagnostics()}
        </DriveBlank>
      }>
        <Show when={props.hud}>
          <LiveHud readings={road.hud()} metric={props.style.metric} locale={props.locale} />
        </Show>
        <div class="drive-road__controls">
          <IconButton label={t().stop} class="drive-road__stop" onClick={road.stop}>
            <IconClose class="cw-icon" />
          </IconButton>
          <Show when={props.onDisplay}>{change =>
            <IconButton label={t()[props.display]} class="drive-road__display"
              onClick={() => change()(nextDisplay[props.display])}>
              <IconDisplay class="cw-icon" />
            </IconButton>
          }</Show>
          {props.diagnostics()}
        </div>
      </Show>
    </>
  );
}
