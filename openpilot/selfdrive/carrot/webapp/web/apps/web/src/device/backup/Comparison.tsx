import { createMemo, createSignal, createUniqueId, For, onSettled, Show } from 'solid-js';
import type { ApplyResult, BackupPreview } from '@carrot/protocol';
import { Button, Checkbox, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { itemTitle } from '../settings/queries';
import type { Labels } from './labels';

type Change = BackupPreview['changes'][number];
type Copy = { t: Labels; locale: Locale };

function changeTitles(changes: Change[], locale: Locale) {
  const titles = changes.map(row => row.label ? itemTitle(row.label, row.key, locale) : row.key);
  const counts = new Map<string, number>();
  for (const name of titles) counts.set(name, (counts.get(name) ?? 0) + 1);
  return new Map(changes.map(({ key }, i) => [key, counts.get(titles[i]) === 1 ? titles[i] : titles[i] + ' · ' + key]));
}

export function Receipt(props: Copy & { result: ApplyResult; changes: Change[] }) {
  const titles = createMemo(() => changeTitles(props.changes, props.locale));
  return (
    <div role="status" data-backup="result" data-applied={props.result.applied.length} data-failed={props.result.failed.length}>
      <strong>{props.t.result.replace('{applied}', String(props.result.applied.length))
        .replace('{failed}', String(props.result.failed.length))}</strong>
      <Show when={props.result.failed.length}>
        <p class="cw-supporting-text">{props.t.failures} · {props.result.failed.map(key => titles().get(key) ?? key).join(', ')}</p>
      </Show>
      <Show when={props.result.history_failed}><p role="alert" data-backup="history-error">{props.t.historyFailed}</p></Show>
    </div>
  );
}

export function Comparison(props: Copy & {
  data: BackupPreview; writable: boolean; retry: boolean; preselect: boolean; submit: (keys: string[]) => void;
}) {
  let heading: HTMLElement | undefined;
  onSettled(() => heading?.scrollIntoView({ block: 'nearest' }));
  const summary = () => props.t.summary.replace('{changed}', String(props.data.changes.length))
    .replace('{same}', String(props.data.same)).replace('{skipped}', String(props.data.skipped.length));
  const changes = props.data.changes;
  const titles = createMemo(() => changeTitles(changes, props.locale));
  const title = (row: Change) => titles().get(row.key) ?? row.key;
  const all = changes.map(row => row.key);
  const [selected, setSelected] = createSignal(new Set(props.preselect ? all : []));
  const [confirm, setConfirm] = createSignal(false);
  const description = createUniqueId();
  const cancel = () => setConfirm(false);
  const checked = createMemo(() => changes.filter(row => selected().has(row.key)));
  function toggle(name: string, check: boolean) {
    const next = new Set(selected());
    if (check) next.add(name);
    else next.delete(name);
    setSelected(next);
  }
  return (
    <div class="app-prefs-group">
      <div ref={(el: HTMLDivElement) => { heading = el; }} role="status" data-backup="summary">
        <strong>{props.retry ? (changes.length ? props.t.retryHint : props.t.noRetry) : summary()}</strong>
      </div>
      <Show when={!props.retry && props.data.skipped.length}>
        <details data-backup="skipped">
          <DisclosureRow label={props.t.skipped} count={String(props.data.skipped.length)} />
          <p class="cw-supporting-text">{props.data.skipped.join(', ')}</p>
        </details>
      </Show>
      <Show when={changes.length}>
        <Show when={props.writable}>
          <div class="app-prefs-group__actions">
            <span data-backup="all">
              <Checkbox label={props.t.all} checked={checked().length === changes.length}
                indeterminate={checked().length > 0 && checked().length < changes.length}
                description={props.t.selected.replace('{n}', String(checked().length)).replace('{total}', String(changes.length))}
                onChange={check => setSelected(new Set(check ? all : []))} />
            </span>
            <span data-backup={props.retry ? 'retry' : 'restore'}>
              <Button size="sm" variant="primary" aria-haspopup="dialog" disabled={!checked().length}
                onClick={() => setConfirm(true)}>{props.retry ? props.t.retry : props.t.restore}</Button>
            </span>
          </div>
        </Show>
        <table aria-label={props.t.compare}>
          <thead><tr>
            <th scope="col">{props.t.key}</th>
            <th scope="col">{props.t.current}</th>
            <th scope="col">{props.t.backup}</th>
          </tr></thead>
          <tbody>
            <For each={changes}>{row =>
              <tr data-backup="change">
                <th scope="row" title={row.key}>
                  <Show when={props.writable} fallback={<bdi>{title(row)}</bdi>}>
                    <Checkbox label={title(row)} checked={selected().has(row.key)}
                      onChange={check => toggle(row.key, check)} />
                  </Show>
                </th>
                <td><bdi>{row.current || props.t.empty}</bdi></td>
                <td><bdi>{row.value || props.t.empty}</bdi></td>
              </tr>
            }</For>
          </tbody>
        </table>
      </Show>
      <Show when={confirm() && props.writable}>
        <Dialog open focusableBody title={props.t.confirm.replace('{n}', String(checked().length))}
          describedBy={description} closeLabel={props.t.close} onClose={cancel}
          footer={<>
            <Button size="sm" onClick={cancel}>{props.t.cancel}</Button>
            <span data-backup="confirm">
              <Button variant="primary" size="sm" onClick={() => {
                cancel();
                props.submit(checked().map(row => row.key));
              }}>{props.t.apply}</Button>
            </span>
          </>}>
          <div class="app-prefs-group">
            <p id={description}>{props.t.replace}</p>
            <For each={checked()}>{row =>
              <p>
                <strong><bdi>{title(row)}</bdi></strong>{' · '}
                <bdi>{row.current || props.t.empty}</bdi> → <bdi>{row.value || props.t.empty}</bdi>
              </p>
            }</For>
          </div>
        </Dialog>
      </Show>
    </div>
  );
}
