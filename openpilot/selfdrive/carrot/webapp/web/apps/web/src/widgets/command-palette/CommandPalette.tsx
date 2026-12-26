import { For, Show, createEffect, createMemo, createSignal } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { LoadingDelay } from '@/shared/ui/loading';
import { Button, Dialog, IconChevronRight, SearchField, Spinner } from '@carrot/ui';
import { loadLogs, logsSnapshot, logsStatus, reloadLogs } from '@/entities/logs';
import { catalogSignal, reloadSettings, settingsStatus } from '@/entities/settings-catalog';
import { reloadSystem, systemCatalog, systemStatus } from '@/entities/system';
import { t } from '@/shared/i18n';
import { categories, indexDestinations, menus, recordings, searchRecordings, settings } from './search';
import './command-palette.css';

export interface CommandPaletteProps {
  open: boolean;
  onClose: () => void;
}

export function CommandPalette(props: CommandPaletteProps) {
  const navigate = useNavigate();
  const location = useLocation();
  const [query, setQuery] = createSignal('');
  let results: HTMLDivElement | undefined;
  let input: HTMLInputElement | undefined;
  const term = createMemo(() => query().trim());
  const searching = createMemo(() => props.open && Boolean(term()));

  createEffect(
    () => props.open,
    (open) => { if (!open) setQuery(''); },
  );
  createEffect(
    searching,
    (active) => { if (active) void loadLogs(); },
  );

  const sources = [
    { status: settingsStatus, error: () => t('settingsLoadError'), retry: reloadSettings },
    { status: systemStatus, error: () => t('systemLoadErrorTitle'), retry: reloadSystem },
    { status: logsStatus, error: () => t('logsLoadErrorTitle'), retry: reloadLogs },
  ];
  const failed = () => sources.filter((source) => source.status() === 'error');
  const loading = () => sources.some((source) => ['idle', 'loading'].includes(source.status()));
  const records = createMemo(() => {
    const snapshot = searching() && logsStatus() === 'ready' && logsSnapshot();
    return snapshot ? recordings(snapshot) : null;
  });
  const menuIndex = createMemo(() => {
    if (!searching()) return null;
    return indexDestinations(menus(systemStatus() === 'ready' ? systemCatalog() : null));
  });
  const catalog = createMemo(() => searching() && settingsStatus() === 'ready' ? catalogSignal() : null);
  const categoryIndex = createMemo(() => {
    const source = catalog();
    return source && categories(source);
  });
  const settingIndex = createMemo(() => {
    const source = catalog();
    return source ? settings(source) : null;
  });

  // A delayed log response must not replace focused buttons in the other result groups.
  const menuSection = createMemo(() => {
    const index = menuIndex();
    return index ? { title: t('paletteMenu'), items: index(term()) } : null;
  });
  const recordSection = createMemo(() => {
    const index = records();
    return index ? { title: t('paletteRecords'), items: searchRecordings(index, term()) } : null;
  });
  const settingSections = createMemo(() => [
    { title: t('paletteCategories'), items: categoryIndex()?.(term()) ?? [] },
    { title: t('paletteResults'), items: settingIndex()?.(term()) ?? [] },
  ]);
  const sections = createMemo(() => [menuSection(), recordSection(), ...settingSections()]
    .filter((section): section is NonNullable<typeof section> => Boolean(section?.items.length)));
  const count = () => sections().reduce((total, section) => total + section.items.length, 0);
  const hasStatus = () => Boolean(term() && (count() || !loading()));

  const select = (path: string) => {
    props.onClose();
    navigate(path, { replace: location.pathname === '/drive' && path === '/drive?panel=layout' });
  };

  const onKey = (event: KeyboardEvent) => {
    if (!searching() || event.isComposing || event.defaultPrevented || !results) return;
    if (event.shiftKey || event.metaKey || event.altKey || event.ctrlKey) return;
    const target = event.target;
    if (target !== input && !(target instanceof HTMLElement && target.matches('.palette-item'))) return;
    const submit = event.key === 'Enter' && target === input;
    if (!submit && event.key !== 'ArrowDown' && event.key !== 'ArrowUp') return;
    const items = [...results.querySelectorAll<HTMLButtonElement>('.palette-item')];
    if (!items.length) return;
    if (submit) {
      event.preventDefault();
      items[0].click();
    } else {
      event.preventDefault();
      const index = items.findIndex((button) => button === target);
      const next = event.key === 'ArrowDown' ? index + 1 : index === -1 ? items.length - 1 : index - 1;
      (items[next] ?? input)?.focus();
    }
  };

  return (
    <Dialog open={props.open} title={t('paletteTitle')} closeLabel={t('close')} onClose={props.onClose} wide class="command-palette">
      <div class="palette-body" onKeyDown={onKey}>
        <div class="palette-query">
          <SearchField
            inputRef={(element) => { input = element; }}
            value={query()}
            onInput={(value) => {
              setQuery(value);
              if (results) results.scrollTop = 0;
            }}
            placeholder={t('palettePlaceholder')}
            ariaLabel={t('palettePlaceholder')}
            clearLabel={t('clear')}
            autofocus
          />
          <p role="status" aria-atomic="true" class={!hasStatus() ? 'cw-visually-hidden' : count() ? 'palette-hint' : 'palette-empty'}>
            {hasStatus() ? (count() ? t('paletteResultCount', { count: count() }) : t('paletteNoResults')) : ''}
          </p>
        </div>
        <Show when={searching()}>
          <div class="palette-results" ref={results}>
            <Show when={loading()}>
              <LoadingDelay>
                <p class="palette-status" role="status"><Spinner size="sm" />{t('paletteLoading')}</p>
              </LoadingDelay>
            </Show>
            <For each={failed()}>
              {(source) => (
                <div class="palette-status palette-status--error">
                  <span role="alert">{source.error()}</span>
                  <Button variant="secondary" size="sm" onClick={() => void source.retry()}>{t('retry')}</Button>
                </div>
              )}
            </For>
            <For each={sections()}>
              {(section) => (
                <section class="palette-section" aria-label={section.title}>
                  <h3 class="cw-section-label palette-section__title">{section.title}</h3>
                  <div class="palette-list">
                    <For each={section.items}>
                      {(item) => (
                        <button type="button" class="palette-item" onClick={() => select(item.path)}>
                          <span class="palette-item__copy">
                            <strong>{item.title}</strong>
                            <Show when={item.detail}><span>{item.detail}</span></Show>
                          </span>
                          <Show when={item.value} fallback={<IconChevronRight class="cw-icon cw-icon--sm" />}>
                            <span class="palette-item__value">{item.value}</span>
                          </Show>
                        </button>
                      )}
                    </For>
                  </div>
                </section>
              )}
            </For>
          </div>
        </Show>
      </div>
    </Dialog>
  );
}
