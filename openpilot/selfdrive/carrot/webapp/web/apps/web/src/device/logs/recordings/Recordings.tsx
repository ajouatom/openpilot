import { For, Show, createMemo, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities, type ScreenRecording } from '@carrot/protocol';
import { type ActionMenuItem, Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { ScreenCard } from '@/shared/ui/screen-card';
import { PageStatus } from '../PageStatus';
import { fileSize } from '../file-size';
import { recordingUrl, type RecordingCatalog } from './catalog';
import { DeleteRecording, RecordingInfo } from './Dialogs';
import { downloadFile, duration, recordedTime } from './format';
import { recordingLabels } from './labels';
import { RecordingPlayer } from './RecordingPlayer';
import './recordings.css';

type Selection = { kind: 'play' | 'info' | 'delete'; item: ScreenRecording };

export function Recordings(props: {
  locale: Locale; features: Capabilities; catalog: RecordingCatalog;
}) {
  const { catalog, features } = props;
  const t = createMemo(() => recordingLabels(props.locale));
  const canPlay = supportsFeature(features, 'play_screen_recording');
  const canDownload = supportsFeature(features, 'download_screen_recording');
  const canDelete = supportsFeature(features, 'delete_screen_recording');
  const canRead = supportsFeature(features, 'read_screen_recording_info');
  const canPreview = supportsFeature(features, 'screen_recording_thumbnail');
  const toast = createToast();
  const [selection, setSelection] = createSignal<Selection>();
  const close = () => setSelection(undefined);
  let list!: HTMLUListElement;
  const remove = async (item: ScreenRecording) => {
    const index = catalog.items().findIndex(entry => entry.id === item.id);
    await catalog.remove(item.id);
    close();
    toast.show(t().deleted);
    requestAnimationFrame(() => {
      if (!list.isConnected) return;
      const next = list.children[index] ?? list.children[index - 1];
      const target = next?.querySelector<HTMLElement>('.cw-action-menu__trigger')
        ?? list.closest('.device-logs')?.querySelector<HTMLElement>('[data-action="refresh"] button');
      target?.focus();
    });
  };
  const menu = (item: ScreenRecording) => {
    const items: ActionMenuItem[] = [];
    if (canRead) items.push({ label: t().info, onSelect: () => setSelection({ kind: 'info', item }) });
    if (canDelete && !item.active) items.push({
      label: t().remove, tone: 'danger', separatorBefore: true, onSelect: () => setSelection({ kind: 'delete', item }),
    });
    return items;
  };
  return (
    <>
      <ul class="logs-records" ref={list}>
        <For each={catalog.items()}>{item =>
          <li>
            <ScreenCard id={item.id} name={item.name} time={recordedTime(item.name)}
              thumbnail={canPreview && !item.active ? recordingUrl(item.id, 'thumbnail') : undefined}
              description={fileSize(item.size, props.locale) + ' · ' + item.ext.toUpperCase()}
              duration={duration(item)} activeLabel={item.active ? t().active : undefined}
              play={canPlay && !item.active ? {
                label: t().play + ' · ' + item.name, open: () => setSelection({ kind: 'play', item }),
              } : undefined}
              download={canDownload && !item.active ? downloadFile(item, t().download) : undefined}
              menuLabel={t().menu + ' · ' + item.name} menuTitle={t().menu} items={menu(item)} />
          </li>
        }</For>
      </ul>
      <PageStatus kind="recordings" t={t()} errorLabel={t().listError} emptyLabel={t().empty} moreLabel={t().more}
        loading={catalog.loading()} failed={catalog.failed()} empty={!catalog.total()} more={catalog.more()} load={catalog.load} />
      <Show keyed when={selection()}>{({ kind, item }) => {
        if (kind === 'info') return <RecordingInfo item={item} locale={props.locale} t={t()} close={close} />;
        if (kind === 'delete') return <DeleteRecording item={item} t={t()} close={close} remove={() => remove(item)} />;
        return <RecordingPlayer item={item} queue={catalog.items().filter(file => !file.active)}
          canDownload={canDownload} t={t()} close={close} />;
      }}</Show>
      <Show when={toast.message()}><Toast message={toast.message()} /></Show>
    </>
  );
}
