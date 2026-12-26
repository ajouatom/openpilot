import { For, Show, createEffect, createSignal, onCleanup } from 'solid-js';
import { Button, Checkbox, Dialog } from '@carrot/ui';
import { decodeBackup, encodeBackup, maxBackupSize, readQr, renderQr } from '@/entities/backup';
import { itemTitle, loadSettings, restoreSettings } from '@/entities/settings-catalog';
import { localizedLabel, type SystemBackupDetail } from '@/entities/system';
import { locale, t, type MessageKey } from '@/shared/i18n';
import { backupPreview, backupSnapshot } from './backupPreview';
import './backup.css';

function download(url: string, name: string) {
  const link = document.createElement('a');
  link.href = url;
  link.download = name;
  link.click();
}

export function BackupBody(props: { detail: SystemBackupDetail }) {
  const [mode, setMode] = createSignal('');
  const [busy, setBusy] = createSignal(false);
  const [notice, setNotice] = createSignal<MessageKey>();
  const [text, setText] = createSignal('');
  const [png, setPng] = createSignal('');
  const [count, setCount] = createSignal(0);
  const [preview, setPreview] = createSignal<ReturnType<typeof backupPreview>>();
  const [selected, setSelected] = createSignal(new Set<string>());
  const [review, setReview] = createSignal(false);
  const [result, setResult] = createSignal<ReturnType<typeof restoreSettings>>();
  const changes = () => preview()?.changes ?? [];
  const restoring = () => mode() === 'restore-file' || mode() === 'qr-restore';
  const qr = () => mode() === 'qr-restore';
  const title = () => props.detail.rows.find(row => row.id === mode())?.title;
  let field: HTMLTextAreaElement | undefined;
  let input: HTMLInputElement | undefined;
  let summary: HTMLElement | undefined;
  // A new step replaces the initiating control or changes its meaning to Restore.
  createEffect(() => [preview(), review(), result()], () => {
    if (summary?.isConnected) {
      summary.focus({ preventScroll: true });
      summary.scrollIntoView({ block: 'nearest' });
    }
  });
  let revision = 0;
  onCleanup(() => { revision++; });

  function reset(id = '') {
    revision++;
    setBusy(false);
    setText('');
    setNotice(undefined);
    setPng('');
    setReview(false);
    setPreview(undefined);
    setResult(undefined);
    setSelected(new Set<string>());
    setMode(id);
  }
  function copy() {
    if (!field) return;
    field.focus();
    field.select();
    try {
      if (document.execCommand('copy')) {
        setNotice('backupCopied');
        return;
      }
    } catch { /* Keep the full text selected on restricted HTTP origins. */ }
    setNotice('backupManual');
  }
  async function start(id: string) {
    reset(id === 'backup-file' ? '' : id);
    const token = revision;
    setBusy(true);
    try {
      await loadSettings();
      if (revision !== token) return;
      if (restoring()) return;
      const values = backupSnapshot();
      setCount(Object.keys(values).length);
      const json = JSON.stringify(values,null,2);
      if (id === 'backup-file') {
        const url = URL.createObjectURL(new Blob([json], { type: 'application/json' }));
        try { download(url,'params_backup.json'); }
        finally { window.setTimeout(() => URL.revokeObjectURL(url), 30000); }
        setNotice('backupSaved');
      } else if (id === 'qr-backup') {
        const payload = await encodeBackup(values);
        if (revision !== token) return;
        const image = await renderQr(payload);
        if (revision !== token) return;
        setText(payload);
        setPng(image);
      } else {
        setText(json);
        if (id === 'copy-values') requestAnimationFrame(() => {
          if (revision === token) copy();
        });
      }
    } catch {
      if (revision === token) setNotice(id === 'qr-backup' ? 'backupGenerating' : 'backupUnavailable');
    } finally {
      if (revision === token) setBusy(false);
    }
  }

  async function inspect(file?: File) {
    const token = ++revision;
    setBusy(true);
    setNotice(undefined);
    try {
      if (file && !qr() && file.size > maxBackupSize) throw new Error('backupInvalid');
      const source = file ? await (qr() ? readQr(file) : file.text()) : text();
      if (revision !== token) return;
      const values = await decodeBackup(source,Object.keys(backupSnapshot()));
      if (revision !== token) return;
      const diff = backupPreview(values);
      setPreview(diff);
      setSelected(new Set(diff.changes.map(row => row.item.name)));
    } catch (error) {
      if (revision !== token) return;
      const reason = error instanceof Error ? error.message : '';
      if (reason === 'backupChecksum' || reason === 'backupCompression' || reason === 'backupUnavailable') setNotice(reason);
      else setNotice(file && qr() ? 'backupImage' : 'backupInvalid');
    } finally {
      if (revision === token) setBusy(false);
    }
  }

  function apply() {
    const pairs = changes().filter(row => selected().has(row.item.name)).map(row => [row.item.name,row.next]);
    setResult(restoreSettings(Object.fromEntries(pairs)));
  }

  return (
    <>
      <ul class="system-list">
        <For each={props.detail.rows}>
          {row => (
            <li class="system-row system-row--action" data-backup={row.id}>
              <span class="system-row__copy">
                <strong class="system-row__title">{localizedLabel(row.title, locale())}</strong>
                <span class="cw-supporting-text system-row__desc">{localizedLabel(row.description, locale())}</span>
              </span>
              <Button variant="secondary" size="sm" disabled={busy() && !mode()}
                aria-haspopup={row.id === 'backup-file' ? undefined : 'dialog'} onClick={() => void start(row.id)}>
                {localizedLabel(row.action.label,locale())}
              </Button>
            </li>
          )}
        </For>
      </ul>
      <span class="cw-supporting-text" role="status">{!mode() && notice() ? t(notice()!) : t('backupScope')}</span>
      <Dialog open={!!mode()} title={title() ? localizedLabel(title()!,locale()) : ''} closeLabel={t('close')}
        onClose={() => reset()}
        footer={
          <>
            <Show when={preview() && !result()}>
              <Button size="sm" variant="secondary" onClick={() => review() ? setReview(false) : reset(mode())}>
                {review() ? t('backupBack') : t('backupRetry')}
              </Button>
              <Show when={changes().length}>
                <Button size="sm" variant="primary" disabled={!selected().size}
                  onClick={() => review() ? apply() : setReview(true)}>
                  {t(review() ? 'backupConfirm' : 'backupReview',{count:selected().size})}
                </Button>
              </Show>
            </Show>
            <Show when={!preview() || result()}>
              <Button size="sm" variant="secondary" onClick={() => reset()}>{t('close')}</Button>
            </Show>
          </>
        }
      >
        <div class="system-backup">
          <span role="status" class="cw-supporting-text">
            {busy() ? t('backupBusy') : notice() ? t(notice()!) : t('backupScope')}
          </span>
          <Show when={!restoring() && text()}>
            <strong>{t('backupCount',{count:count()})}</strong>
            <Show when={png()}>
              <img class="system-backup__qr" src={png()}
                onLoad={event => event.currentTarget.scrollIntoView({block:"nearest"})} alt={title() ? localizedLabel(title()!,locale()) : ''}/>
              <Button size="sm" variant="primary" onClick={() => download(png(),'params_backup.png')}>{t('backupDownload')}</Button>
            </Show>
            <label class="cw-manual-field">
              {png() ? 'CQR4' : 'JSON'}
              <textarea ref={(el: HTMLTextAreaElement) => { field = el; }} readonly rows={png() ? 3 : 12} value={text()}/>
            </label>
            <Button size="sm" variant="secondary" onClick={copy}>{t('backupCopy')}</Button>
          </Show>
          <Show when={restoring() && !preview()}>
            <input hidden type="file" aria-label={qr() ? t('backupImageFile') : t('backupFile')} ref={(el: HTMLInputElement) => { input = el; }}
              accept={qr() ? 'image/png,image/jpeg,image/webp' : '.json,application/json'}
              onChange={event => {
                const file = event.currentTarget.files?.[0];
                event.currentTarget.value = '';
                if (file) void inspect(file);
              }}/>
            <Button size="sm" variant="primary" data-autofocus="" disabled={busy()} onClick={() => input?.click()}>
              {qr() ? t('backupImageFile') : t('backupFile')}
            </Button>
            <label class="cw-manual-field">
              {t('backupText')}
              <textarea rows={4} disabled={busy()} value={text()} maxlength={maxBackupSize}
                onInput={event => { setText(event.currentTarget.value); setNotice(undefined); }}/>
            </label>
            <Button size="sm" variant="secondary" disabled={busy() || !text().trim()} onClick={() => void inspect()}>
              {t('backupPreview')}
            </Button>
          </Show>
          <Show when={preview() && !result()}>
            <strong ref={(el) => { summary = el; }} tabindex="-1" role="status">
              {review() ? t('backupReview', { count: selected().size }) :
                t('backupSummary', { changed: changes().length, same: preview()!.same, skipped: preview()!.skipped.length })}
            </strong>
            <Show when={preview()!.skipped.length && !review()}>
              <details><summary>{t('backupSkip')}</summary>{preview()!.skipped.join(', ')}</details>
            </Show>
            <Show when={!changes().length}>
              {t(preview()!.skipped.length ? 'backupNoChanges' : 'backupSame')}
            </Show>
            <Show when={changes().length && !review()}>
              <Checkbox checked={selected().size === changes().length} indeterminate={!!selected().size && selected().size < changes().length}
                label={t('backupSelect',{count:selected().size,total:changes().length})}
                onChange={checked => setSelected(new Set(checked ? changes().map(row => row.item.name) : []))}/>
            </Show>
            <For each={changes()}>
              {row => (
                <Show when={!review() || selected().has(row.item.name)}>
                  <Show when={!review()} fallback={
                    <div class="system-row__copy">
                      <strong class="system-row__title">{itemTitle(row.item,locale())}</strong>
                      <span class="cw-supporting-text">{row.item.name} · {row.before} → {row.next}</span>
                    </div>
                  }>
                  <Checkbox label={itemTitle(row.item,locale())} checked={selected().has(row.item.name)}
                    description={row.item.name + ' · ' + row.before + ' → ' + row.next}
                    onChange={checked => {
                      const updated = new Set(selected());
                      if (checked) updated.add(row.item.name);
                      else updated.delete(row.item.name);
                      setSelected(updated);
                    }}/>
                  </Show>
                </Show>
              )}
            </For>
          </Show>
          <Show when={result()}>
            <strong ref={(el) => { summary = el; }} tabindex="-1" role="status">{t('backupDone',{count:result()!.applied.length,failed:result()!.failed.length})}</strong>
            <Show when={result()!.applied.length}><span>{result()!.applied.join(', ')}</span></Show>
            <Show when={result()!.failed.length}><span>{result()!.failed.join(', ')}</span></Show>
          </Show>
        </div>
      </Dialog>
    </>
  );
}
