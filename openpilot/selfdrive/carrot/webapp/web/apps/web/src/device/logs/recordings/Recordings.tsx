import { For, Show, createEffect, createMemo, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities, type ScreenRecording } from '@carrot/protocol';
import type { ActionMenuItem } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { createToast } from '@/shared/lib/toast';
import { ScreenCard } from '@/shared/ui/screen-card';
import type { Player } from '../LogsView';
import { RecordStatus } from '../PageStatus';
import { fileSize } from '../file-size';
import { recordingUrl, type RecordingCatalog } from './catalog';
import { DeleteRecording, RecordingInfo } from './Dialogs';
import { downloadFile, duration, recordedTime } from './format';
import { recordingLabels } from './labels';
import { RecordingPlayer } from './RecordingPlayer';
import './recordings.css';

type Selection = { kind: 'info' | 'delete'; item: ScreenRecording };

export function Recordings(props: {
  locale: Locale; features: Capabilities; catalog: RecordingCatalog; toast: ReturnType<typeof createToast>; title: string;
  player: Player;
}) {
  const { catalog, features, player, toast } = props;
  const t = createMemo(() => recordingLabels(props.locale));
  const canPlay = supportsFeature(features, 'play_screen_recording');
  const canDownload = supportsFeature(features, 'download_screen_recording');
  const canDelete = supportsFeature(features, 'delete_screen_recording');
  const canRead = supportsFeature(features, 'read_screen_recording_info');
  const canPreview = supportsFeature(features, 'screen_recording_thumbnail');
  const [selection, setSelection] = createSignal<Selection>();
  const close = () => setSelection(undefined);
  const queue = createMemo(() => catalog.items().filter(file => !file.active));
  const playing = createMemo(() => {
    const id = player.link().video;
    return id && canPlay ? queue().find(file => file.id === id) : undefined;
  });
  // A direct link can name a file further down the list.
  createEffect(() => !!player.link().video && !playing() && catalog.more() && !catalog.loading() && !catalog.failed(),
    search => { if (search) catalog.load(); });
  const missing = () => !!player.link().video && !playing() && !catalog.loading() && !catalog.failed()
    && catalog.loaded() && !catalog.more();
  let list!: HTMLUListElement;
  const remove = async (item: ScreenRecording) => {
    const index = catalog.items().findIndex(entry => entry.id === item.id);
    try {
      await catalog.remove(item.id);
    } catch (error) {
      catalog.refresh();
      throw error;
    }
    close();
    toast.show(t().deleted);
    requestAnimationFrame(() => {
      if (!list.isConnected) return;
      const next = list.children[index] ?? list.children[index - 1];
      const target = next?.querySelector<HTMLElement>('.cw-action-menu__trigger')
        ?? list.closest('.device-logs')?.querySelector<HTMLElement>('.logs-tools .cw-action-menu__trigger');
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
      <ul class="logs-records" aria-label={props.title} ref={list}>
        <For each={catalog.items()}>{item =>
          <li>
            <ScreenCard id={item.id} name={item.name} time={recordedTime(item.name)}
              thumbnail={canPreview && !item.active ? recordingUrl(item.id, 'thumbnail') : undefined}
              description={fileSize(item.size, props.locale) + ' · ' + item.ext.toUpperCase()}
              duration={duration(item)} activeLabel={item.active ? t().active : undefined}
              play={canPlay && !item.active ? {
                label: t().open(item.name), open: () => player.open(item.id),
              } : undefined}
              download={canDownload && !item.active ? downloadFile(item, t()) : undefined}
              menuLabel={t().more} menuTitle={t().actions} items={menu(item)} />
          </li>
        }</For>
      </ul>
      <RecordStatus kind="recordings" t={t()} loading={catalog.loading()} failed={catalog.failed()}
        shown={catalog.items().length} total={catalog.total()} load={catalog.load} />
      <Show keyed when={selection()}>{({ kind, item }) => {
        if (kind === 'info') return <RecordingInfo item={item} locale={props.locale} t={t()} close={close} />;
        return <DeleteRecording item={item} t={t()} close={close} remove={() => remove(item)} />;
      }}</Show>
      <Show when={missing()}><p class="logs-empty" role="status">{t().noPlayable}</p></Show>
      <Show when={playing()}>{item =>
        <RecordingPlayer item={item()} queue={queue()} player={player} canDownload={canDownload} posters={canPreview} t={t()} />
      }</Show>
    </>
  );
}
