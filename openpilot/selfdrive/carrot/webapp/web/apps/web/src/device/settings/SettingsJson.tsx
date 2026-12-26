import { createEffect, createSignal, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { Button, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { copyField } from '../copy-field';
import { copy } from './labels';
import { catalogLinks } from './queries';

function settingsJson(snapshot: SettingsSnapshot) {
  // Follow the vehicle menu, including children and search-only settings. Never export unrelated Params.
  // Research consent belongs to this device, so it is not shared with the other values.
  const names = [...catalogLinks(snapshot).keys()].filter(name => name !== 'CarrotResearchMode');
  if (!names.length) throw new Error('Empty settings catalog');
  const values = Object.fromEntries(names.map(name => [name, snapshot.values[name] ?? '']));
  return {
    text: JSON.stringify(values, null, 2),
    count: names.length,
    missing: names.filter(name => !Object.hasOwn(snapshot.values, name)).length,
  };
}

export function SettingsJson(props: {
  recordCopy: (count: number) => void;
  locale: Locale; catalog: (signal: AbortSignal) => Promise<SettingsSnapshot>; busy: boolean;
}) {
  const t = () => copy[props.locale];
  const [expanded, setExpanded] = createSignal(false);
  const [data, setData] = createSignal<ReturnType<typeof settingsJson>>();
  const [failed, setFailed] = createSignal(false);
  const [feedback, setFeedback] = createSignal<'jsonCopied' | 'jsonManual'>();
  let field!: HTMLTextAreaElement;

  // Re-read on disclosure and after Refresh. Leave the editor's snapshot and any drafts alone.
  createEffect(() => expanded() && !props.busy, active => {
    setData(undefined);
    setFailed(false);
    setFeedback(undefined);
    if (!active) return;
    const request = new AbortController();
    void props.catalog(request.signal).then(snapshot => {
      if (!request.signal.aborted) setData(settingsJson(snapshot));
    }).catch(() => {
      if (!request.signal.aborted) setFailed(true);
    });
    return () => request.abort();
  });

  return (
    <details onToggle={event => setExpanded(event.currentTarget.open)}>
      <DisclosureRow label={t().json} count={data()?.count.toString()} />
      <Show when={data()} fallback={
        <Show when={failed()} fallback={<p role="status"><Spinner size="sm" /> {t().loading}</p>}>
          <p role="alert">{t().jsonFailed}</p>
        </Show>
      }>{result =>
        <div class="app-prefs-group">
          <div class="app-prefs-group__actions">
            <Button size="sm" onClick={() => {
              const copied = copyField(field, result().text);
              setFeedback(copied ? 'jsonCopied' : 'jsonManual');
              if (copied) props.recordCopy(result().count);
            }}>
              {t().copyJson}
            </Button>
          </div>
          <span class="cw-supporting-text" role="status" hidden={!feedback()}>
            {feedback() === 'jsonManual' ? t().jsonManual
              : feedback() === 'jsonCopied' ? t().jsonCopied.replace('{count}', String(result().count)) : ''}
          </span>
          <div class="cw-manual-field">
            <textarea ref={field} rows={6} readonly spellcheck={false} aria-label={t().json} value={result().text} />
          </div>
          <Show when={result().missing > 0}>
            <p class="cw-supporting-text">{t().jsonMissing.replace('{count}', String(result().missing))}</p>
          </Show>
        </div>
      }</Show>
    </details>
  );
}
