import { createSignal, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { TrackBatch } from '../settings/batch';
import { labels } from './labels';
import { QrDialog } from './QrDialog';
import { RestoreDialog } from './RestoreDialog';
import { downloadPath } from './source';
import { SteeringDialog } from './SteeringDialog';
import { ValuesDialog } from './ValuesDialog';
import './backup.css';

const features = {
  'backup-file': ['download_backup'],
  'restore-file': ['preview_backup'],
  'qr-backup': ['get_backup_qr'],
  'qr-restore': ['preview_backup'],
  'copy-values': ['download_backup'],
  'view-values': ['download_backup'],
  previous: ['previous_backup', 'preview_backup', 'restore_backup'],
  steering: ['export_steering_summary'],
} as const;
type Task = keyof typeof features;
const tasks = Object.keys(features) as Task[];

export function BackupView(props: { locale: Locale; features: Capabilities | undefined; trackRestore: TrackBatch }) {
  const t = () => labels[props.locale];
  const [task, setTask] = createSignal<Task>();
  const [requested, setRequested] = createSignal(false);
  const close = () => setTask(undefined);
  const available = (name: Task) => features[name].every(feature => supportsFeature(props.features, feature));
  const rows = () => tasks.filter(available);
  const restore = () => {
    const mode = task();
    return mode === 'restore-file' || mode === 'qr-restore' || mode === 'previous' ? mode : undefined;
  };
  return (
    <Show when={props.features}>
      <div class="device-backup">
        <Show when={rows().length} fallback={<p role="status" data-backup="unsupported">{t().unsupported}</p>}>
          <ul class="system-list">
            <For each={rows()}>{name =>
              <li class="system-row system-row--action" data-backup={name}>
                <span class="system-row__copy">
                  <strong class="system-row__title">{t().rows[name][0]}</strong>
                  <span class="cw-supporting-text system-row__desc">{t().rows[name][1]}</span>
                </span>
                <Show when={name === 'backup-file'} fallback={
                  <Button size="sm" aria-haspopup="dialog"
                    onClick={() => { setRequested(false); setTask(name); }}>{t().rows[name][2]}</Button>
                }>
                  <a class="cw-btn cw-btn--secondary cw-btn--sm" href={downloadPath} download="params_backup.json"
                    onClick={() => setRequested(true)}>{t().rows[name][2]}</a>
                </Show>
              </li>
            }</For>
          </ul>
          <span class="cw-supporting-text" role="status">{t()[requested() ? 'requested' : 'scope']}</span>
        </Show>
        <Show when={task() === 'qr-backup'}><QrDialog t={t()} close={close} /></Show>
        <Show when={task() === 'copy-values' || task() === 'view-values'}>
          <ValuesDialog t={t()} copy={task() === 'copy-values'} close={close} />
        </Show>
        <Show when={task() === 'steering'}>
          <SteeringDialog t={t()} saved={() => setRequested(true)} close={close} />
        </Show>
        <Show keyed when={restore()}>{mode =>
          <RestoreDialog t={t()} locale={props.locale} mode={mode} trackRestore={props.trackRestore}
            writable={supportsFeature(props.features, 'restore_backup')} close={close} />
        }</Show>
      </div>
    </Show>
  );
}
