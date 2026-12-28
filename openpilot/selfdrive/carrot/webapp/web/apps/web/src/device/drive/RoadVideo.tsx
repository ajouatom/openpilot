import { Show, createEffect } from 'solid-js';
import { Button, IconButton, IconCamera, IconClose, IconDisplay, IconReset } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import { NooBadge } from './NooBadge';
import { roadCopy, visionName } from './road-copy';
import type { Road } from './road';
import type { DisplayMode } from './screen';

export type { DisplayMode };
const nextDisplay = { normal: 'crop', crop: 'fit', fit: 'normal' } as const satisfies Record<DisplayMode, DisplayMode>;

const hints = { offroad: 'offroadHint', disabled: 'disabledHint', noCamera: 'noCameraHint', noEncoder: 'noEncoderHint' } as const;

export function RoadVideo(props: {
  road: Road;
  locale: Locale;
  /** Off shows the camera alone. */
  hud: boolean;
  /** Absent while the choice cannot be saved. */
  onDisplay?: (mode: DisplayMode) => void;
  /** Shown before the first start, when the vehicle sends nothing either. */
  hint?: string;
}) {
  const { road } = props;
  const t = () => roadCopy[props.locale];
  const live = () => road.status() === 'live';
  const outdated = () => road.status() === 'outdated';
  // The device says what is missing. The connection stays open and continues by itself.
  const hint = () => {
    const status = road.status();
    return status in hints ? t()[hints[status as keyof typeof hints]] : road.active() ? undefined : props.hint;
  };
  const tone = () => outdated() || road.status() === 'unsupported' ? 'unavailable'
    : hint() || !road.active() || road.status() === 'touch' ? 'idle' : 'connecting';
  const action = () => outdated() ? t().reload : road.active() ? t().cancel : t().start;
  function act() {
    if (outdated()) location.reload();
    else if (road.active()) road.stop();
    else road.start();
  }
  createEffect(() => t().live, label => {
    road.video.setAttribute('aria-label', label);
    road.canvas.host.setAttribute('role', 'img');
    road.canvas.host.setAttribute('aria-label', label);
  });

  return (
    <>
      <div class="drive-road__media" data-view={road.bare() || (!props.hud && road.filmed()) ? 'camera' : 'screen'}
        data-display={road.display()}
        ref={element => element.append(road.video, road.canvas.host)} />
      <Show when={live()} fallback={
        <DriveBlank variant="stage" name={visionName} state={t()[road.status()]} tone={tone()} hint={hint()}
          action={
            <Show when={road.status() !== 'unsupported'}>
              <Button size="sm" variant={road.active() && !outdated() ? 'secondary' : 'primary'}
                class={'drive-empty-state__btn' + (road.active() ? '' : ' drive-road__start')} aria-label={action()} onClick={act}>
                <Show when={!road.active()}><IconCamera class="cw-icon cw-icon--sm" /></Show>
                <Show when={outdated()}><IconReset class="cw-icon cw-icon--sm" /></Show>
                <span>{action()}</span>
              </Button>
            </Show>
          } />
      }>
        <Show when={props.hud}><NooBadge locale={props.locale} guided={road.guided} /></Show>
        <div class="drive-road__controls">
          <IconButton label={t().stop} variant="floating" class="drive-road__stop" onClick={road.stop}>
            <IconClose class="cw-icon" />
          </IconButton>
          <Show when={props.onDisplay}>{change =>
            <IconButton label={t()[road.display()]} variant="floating" class="drive-road__display"
              onClick={() => change()(nextDisplay[road.display()])}>
              <IconDisplay class="cw-icon" />
            </IconButton>
          }</Show>
        </div>
      </Show>
    </>
  );
}
