import { createEffect } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import type { DeviceStream } from '../stream';
import { labels } from './labels';
import { MountReadings } from './MountReadings';
import { MountStage } from './MountStage';
import { createMountSource } from './source';
import './mount.css';

export function MountView(props: { locale: Locale; features: Capabilities; stream: DeviceStream; onStatus: (text?: string) => void }) {
  const t = () => labels[props.locale];
  const source = createMountSource(() => props.stream(), () => props.features);
  createEffect(() => t()[source.state().level], text => {
    props.onStatus(text);
    return () => props.onStatus(undefined);
  });
  return (
    <div class="mount-page" data-note={source.state().note}>
      <div class="mount-page__side">
        <MountReadings state={source.state()} t={t()} />
        <p class="cw-supporting-text" role="status">{t().notes[source.state().note]}</p>
      </div>
      <MountStage source={source} t={t()} />
    </div>
  );
}
